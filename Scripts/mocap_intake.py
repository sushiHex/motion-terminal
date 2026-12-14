"""The body-mocap intake as one operation: every stage of a batch revision, through stage_runner.

    python Scripts/mt.py mocap <batch> <revision>                 # receive, convert, import, retarget, evaluate
    python Scripts/mt.py mocap <batch> <revision> --resume        # keep the stages already done from the same inputs
    python Scripts/mt.py mocap <batch> <revision> --stage import  # that stage and every later one
    python Scripts/mt.py mocap <batch> <revision> --stage retarget --no-damp-whip   # the held props' whip left undamped

Design: docs/specs/2026-11-16-mocap-intake-design.md, sections 4 and 6. Each stage calls the module that owns it and
decides nothing itself: receive (mocap_receive), convert (acclaim, then mocap_fbx through Blender), import
(mocap_import, in the editor), retarget (mocap_retarget_run) and evaluate (mocap_evaluate_run). The record file is
<out_root>/<batch>/r<revision>/record.json (mocap_receive.ledger_path); a failed stage keeps the records before it
and --resume continues from it.

Per-batch config, <tests_root>/batches/<batch>.json (the delivery manifest is the one input nothing records):

    {"manifest": "<path to the delivery manifest, relative to the repository root or absolute>",
     "bodies": ["<HeroProfiles name>", ...]}                 # required: the cast, here and nowhere else (mocap_cast)

Everything else comes from the receipt receive freezes: the clips, their frozen ASF/AMC files, the frame rate and its
provenance. The labels are <tests_root>/labels/<batch>/<clip>.json and the bands <tests_root>/thresholds.json. This
slice takes one clip per batch (the retarget rows are written per body, not per clip).

Not run. A stage that cannot run here (convert without Blender, import, retarget and evaluate without a reachable
editor) raises NotRun: the record file marks it failed with a NotRun error, nothing after it runs, and the operation
reports it as "not run" with exit code 3, never as passed. Run it again once the tool is there; --resume keeps what
was done. A rejected clip is a finished evaluate stage: the record it writes is the product.

Failed import leaves nothing: the revision folder in the editor is cleared again before the stage fails.

The revision folder is the pipeline's only package by package: every package the import, the retarget runner and the
review make there goes on the revision's package record (<revision>/assets.json, assets_path), and
before anything clears the folder it is read whole; a package not on the record refuses the stage, clearing nothing,
unless --replace (asset_pipeline.claim_folder). A re-run of the same revision clears and remakes its recorded
packages. A revision made before the record existed is adopted onto it once, by name: only the packages named as the
pipeline names its outputs (revision_outputs); anything else there stays foreign.
"""
import argparse
import hashlib
import json
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import acclaim  # noqa: E402
import asset_pipeline as ap  # noqa: E402
import mocap_cast  # noqa: E402
import mocap_fbx  # noqa: E402
import mocap_import  # noqa: E402
import mocap_receive as mr  # noqa: E402
import stage_runner as sr  # noqa: E402

STAGE_NAMES = ('receive', 'convert', 'import', 'retarget', 'evaluate')
BASIS = [[0, 0, 1], [-1, 0, 0], [0, 1, 0]]       # CMU (x right, y up, z forward) to the canonical cm, Z-up frame
IMPORT_SCRIPT = os.path.join(HERE, 'mocap_import.py').replace('\\', '/')
NOT_RUN_EXIT = 3


class NotRun(RuntimeError):
    """The stage could not run here (no Blender, no editor). Not a pass and not a defect in the take."""


# --- context ----------------------------------------------------------------------------------------------------

load_config = mocap_cast.load_config


def context(batch, revision, tests_root=mr.TESTS_ROOT, out_root=mr.OUT_ROOT, config=None, damp_whip=True,
            swing_retime=True, floor_clear=True, heft=True, heft_hz=None, heft_frame=None, heft_aim=None,
            record_arms=False, heft_follow=True, record_legs=False, arm_facing=True, arm_shoulder=True, replace=False):
    """What every stage reads. `replace`: the import and the retarget may clear packages the pipeline did not record
    making (asset_pipeline.claim_folder; --replace). `manifest`, `tests_root`, `out_root`, `tool_versions` and `settings` are receive's;
    `damp_whip`, `swing_retime`, `floor_clear`, `heft`, `heft_follow`, `arm_facing` and `arm_shoulder` the retarget's
    (each on unless its --no-
    switch), with
    `heft_hz`, `heft_frame` and `heft_aim` its sweep overrides (mocap_retarget_run --heft-hz, --heft-frame,
    --heft-aim; None: carry.json's)."""
    config = config if config is not None else load_config(tests_root, batch)
    # one delivery per revision: {"manifests": {"1": ..., "2": ...}}; a batch with one delivery may name "manifest"
    manifest = (config.get('manifests') or {}).get(str(revision)) or config.get('manifest')
    if not manifest:
        raise SystemExit('batch %s names no delivery manifest for revision %d' % (batch, revision))
    if not os.path.isabs(manifest):
        manifest = os.path.join(mr.REPO, *manifest.split('/'))
    return {'batch': batch, 'revision': revision, 'tests_root': tests_root, 'out_root': out_root,
            'manifest': manifest, 'bodies': mocap_cast.bodies(config, batch, tests_root),
            'tool_versions': {}, 'settings': {'basis': BASIS},
            'invocation': time.strftime('run-%Y%m%d-%H%M%S'), 'damp_whip': bool(damp_whip),
            'swing_retime': bool(swing_retime), 'floor_clear': bool(floor_clear), 'heft': bool(heft),
            'heft_hz': None if heft_hz is None else float(heft_hz), 'heft_frame': heft_frame, 'heft_aim': heft_aim,
            'record_arms': bool(record_arms), 'heft_follow': bool(heft_follow), 'record_legs': bool(record_legs),
            'arm_facing': bool(arm_facing), 'arm_shoulder': bool(arm_shoulder), 'replace': bool(replace)}


def _rev_dir(ctx):
    return mr.revision_dir(ctx['out_root'], ctx['batch'], ctx['revision'])


def _dest(ctx):
    return '/Game/MT/Mocap/%s/r%d' % (ctx['batch'], ctx['revision'])


def assets_path(out_root, batch, revision):
    """The record of every package the pipeline made in the revision's editor folder (asset_pipeline.claim_folder),
    beside its stage record. (Not in mocap_receive: that file's own hash is the receiver digest every frozen
    delivery receipt records, so it is never edited.)"""
    return os.path.join(mr.revision_dir(out_root, batch, revision), 'assets.json')


def _assets(ctx):
    return assets_path(ctx['out_root'], ctx['batch'], ctx['revision'])


# Interchange names an FBX import's packages by the file's stem (mocap_import.editor_import; measured on cmu07 and
# cmu93 r2: 07_01, 07_01_Anim, 07_01_Skeleton, 07_01_PhysicsAsset); the take's FBX is <clip>.fbx (_paths)
IMPORT_SUFFIXES = ('', '_Anim', '_Skeleton', '_PhysicsAsset')


def _short(body):
    import dyn_hero
    return dyn_hero.resolve(body)['short']


def revision_outputs(dest, batch, clip, bodies):
    """Every package path the pipeline writes in the revision folder `dest` for `clip` and `bodies`, named by the
    writers' own naming: the import's (IMPORT_SUFFIXES), each body's two rigs, retargeter and bake
    (mocap_retarget_run.body_outputs), the bake's review lead-in (mocap_review.lead_in_path) and the review sequence
    (mocap_review.review_sequence). What a folder made before the package record may be adopted as
    (asset_pipeline.claim_folder adopt): nothing else there is taken as the pipeline's."""
    import mocap_retarget_run
    import mocap_review
    out = {'%s/%s%s' % (dest, clip, s) for s in IMPORT_SUFFIXES}
    for body in bodies:
        names = mocap_retarget_run.body_outputs(dest, batch, _short(body), '%s/%s_Anim' % (dest, clip))
        out |= set(names.values()) | {mocap_review.lead_in_path(names['bake'])}
    out.add(mocap_review.review_sequence(dest, clip))
    return out


def _the_clip(receipt):
    clips = receipt['clips']
    if len(clips) != 1:
        raise RuntimeError('this slice takes one clip per batch; r%d delivers %d' % (receipt['revision'], len(clips)))
    return clips[0]


def _paths(ctx, clip_id):
    folder = os.path.join(_rev_dir(ctx), 'convert')
    return {'canon': os.path.join(folder, clip_id + '.canon.json'), 'fbx': os.path.join(folder, clip_id + '.fbx'),
            'record': os.path.join(folder, clip_id + '.convert_record.json')}


def _read_json(path):
    with open(path, encoding='utf-8') as fh:
        return json.load(fh)


def _write_json(path, value):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w', encoding='utf-8') as fh:
        json.dump(value, fh, indent=1, sort_keys=True)


def _file_sha(path):
    return mr.sha256_file(path)


# --- the world outside (each one a seam the tests replace) --------------------------------------------------------

def _editor():
    """The shared editor connection, or NotRun when none is reachable."""
    import editor_ops
    import unreal_mcp
    try:
        return editor_ops.shared()
    except (unreal_mcp.NotReachable, OSError) as exc:
        raise NotRun('no editor reachable (%s); start it with: python Scripts/mt.py editor start' % exc) from None


def _blender():
    if mocap_fbx.find_blender() is None:
        raise NotRun('no Blender: set %s or put blender on PATH' % mocap_fbx.ENV)


def _export(canon, out_fbx):
    try:
        return mocap_fbx.export_fbx(canon, out_fbx)
    except mocap_fbx.FbxError as exc:
        if exc.state == 'not_run':
            raise NotRun(str(exc)) from None
        raise


def _retarget(args):
    import mocap_retarget_run
    return mocap_retarget_run.run(args)


def _evaluate(args):
    import mocap_evaluate_run
    return mocap_evaluate_run.run(args)


# --- stages -----------------------------------------------------------------------------------------------------

def convert(ctx, records):
    """The frozen ASF/AMC to the canonical take and, through Blender, the FBX with its read-back record."""
    receipt = records['receive']
    clip = _the_clip(receipt)
    _blender()
    raw = {k: os.path.join(ctx['out_root'], *clip['files'][k].split('/')) for k in mr.CLIP_FILES}
    with open(raw['asf'], encoding='utf-8') as fh:
        skel = acclaim.parse_asf(fh.read())
    with open(raw['amc'], encoding='utf-8') as fh:
        motion = acclaim.parse_amc(fh.read(), skel)
    canon = acclaim.to_canonical(skel, motion, BASIS, fps=clip['fps_source'], fps_provenance=clip['fps_provenance'],
                                 source_frames=clip['source_frames'], source_sha256=dict(clip['sha256']))
    paths = _paths(ctx, clip['id'])
    _write_json(paths['canon'], canon)
    record = _export(canon, paths['fbx'])
    _write_json(paths['record'], record)
    return {'clip': clip['id'], 'samples': record['take']['samples'], 'sha256': record['sha256'], 'paths': paths}


def import_take(ctx, records):
    """Clear the revision folder, import the FBX, compare the read-back with the canonical take, record the result.
    A failed comparison deletes what the import made before the stage fails: nothing is left behind (design section
    6). The folder's ownership rule (asset_pipeline.claim_folder, the runner's and the review's too) comes first: the
    folder is read whole, every package in it must be on the revision's package record (assets_path;
    a revision made before the record has its pipeline-named packages adopted once, revision_outputs) or the stage refuses, clearing nothing,
    unless ctx 'replace'. Clearing deletes the recorded packages one by one, never the directory; what the import
    makes goes on the record ('assets')."""
    made = records['convert']
    ops, dest = _editor(), _dest(ctx)
    canon, record = _read_json(made['paths']['canon']), _read_json(made['paths']['record'])
    owned = _assets(ctx)
    claim = ap.claim_folder(ops, dest, owned, replace=bool(ctx.get('replace')),
                            adopt=revision_outputs(dest, ctx['batch'], made['clip'], ctx.get('bodies') or ()))
    try:
        ap.clear_owned(ops, dest, owned, claim)
        measured = _check(ops.run_file(IMPORT_SCRIPT, timeout=1800, MOCAP_IMPORT_ACTION='import',
                                       FBX=made['paths']['fbx'], DEST=dest), 'import')
        assets = ap.folder_inventory(ops, dest)['assets']      # what this import made: the clear emptied the folder
        ap.add_owned(owned, dest, assets)
        result = mocap_import.compare(canon, measured, record['sha256']['canonical'])
        if result.get('passed') is not True:
            raise RuntimeError('the import does not equal the take: %s' % json.dumps(
                {k: result.get(k) for k in ('scale', 'rest', 'pose', 'timing', 'bounds', 'coverage', 'non_finite')},
                default=str)[:3000])
        updated = mocap_import.with_import(record, result)
    except BaseException:
        try:
            if claim.get('cleared'):        # the folder was emptied: anything in it now is this import's
                ap.record_made(ops, dest, owned, claim)
            ap.delete_recorded(ops, dest, owned)
        except Exception as exc:          # noqa: BLE001 - said, not hidden: the folder may still hold the import
            print('MOCAP could not delete the failed import from %s: %s: %s' % (dest, type(exc).__name__, exc),
                  flush=True)
        raise
    _write_json(made['paths']['record'], updated)
    return {'dest': dest, 'expectation': updated['unreal_expectation']['status'], 'assets': assets}


def retarget(ctx, records):
    made = records['convert']
    args =argparse.Namespace(fbx=made['paths']['fbx'], canon=made['paths']['canon'], record=made['paths']['record'],
                              bodies=ctx['bodies'], batch=ctx['batch'], revision=ctx['revision'],
                              zero_offsets=False, ungrounded=False, interpolated=False, no_ik=False, mocap_arms=False,
                              labels=_labels(ctx, made['clip']), no_pivot=False, no_stance=False, full_swing=False,
                              damp_whip=bool(ctx.get('damp_whip', True)),
                              swing_retime=bool(ctx.get('swing_retime', True)),
                              floor_clear=bool(ctx.get('floor_clear', True)), heft=bool(ctx.get('heft', True)),
                              heft_hz=ctx.get('heft_hz'), heft_frame=ctx.get('heft_frame'),
                              heft_aim=ctx.get('heft_aim'), heft_follow=bool(ctx.get('heft_follow', True)),
                              heft_follow_hz=None, arm_facing=bool(ctx.get('arm_facing', True)),
                              arm_shoulder=bool(ctx.get('arm_shoulder', True)),
                              record_arms=(os.path.join(_rev_dir(ctx), 'retarget', 'arms')
                                           if ctx.get('record_arms') else None),
                              record_legs=(os.path.join(_rev_dir(ctx), 'retarget', 'legs')
                                           if ctx.get('record_legs') else None),
                              out=os.path.join(_rev_dir(ctx), 'retarget'),
                              asset_record=_assets(ctx), replace=bool(ctx.get('replace')))
    _editor()
    _retarget_timing(reset=True)
    if not _retarget(args):
        raise RuntimeError('the retarget did not pass its motion check (rows under %s)' % args.out)
    out = {'bodies': ctx['bodies'], 'rows': args.out}
    timing = _retarget_timing()
    if timing:      # per hero per step wall clock and call counts (mocap_retarget_run.timed): the stage's total split
        out['timing'] = timing
    return out


def _retarget_timing(reset=False):
    import mocap_retarget_run
    rows = [dict(r) for r in mocap_retarget_run.TIMES]
    if reset:
        del mocap_retarget_run.TIMES[:]
    return rows


def evaluate(ctx, records):
    """A rejected clip finishes this stage: the evaluation record, and the vendor brief, are what it makes."""
    made = records['convert']
    clip = made['clip']
    args = argparse.Namespace(canon=made['paths']['canon'], labels=_labels(ctx, clip),
                              bands=_bands(ctx), bodies=ctx['bodies'], batch=ctx['batch'], revision=ctx['revision'],
                              retarget_rows=records['retarget']['rows'], inject_slide=None,
                              invocation=ctx['invocation'], out=os.path.join(_rev_dir(ctx), 'evaluate'))
    _editor()
    record = _evaluate(args)
    return {'decisions': record.get('decisions'), 'sign_off': record.get('sign_off'), 'brief': record.get('_brief'),
            'out': args.out}


def _check(reply, what):
    if not isinstance(reply, dict) or reply.get('error'):
        raise RuntimeError('%s: %s' % (what, (reply or {}).get('error', reply)))
    return reply


def _labels(ctx, clip):
    return os.path.join(ctx['tests_root'], 'labels', ctx['batch'], clip + '.json')


def _bands(ctx):
    return os.path.join(ctx['tests_root'], 'thresholds.json')


def _convert_inputs(ctx):
    return {'basis': BASIS, 'fbx_writer': mocap_fbx.module_digest(), 'acclaim': mocap_fbx.acclaim_digest()}


CARRY = os.path.join(mr.REPO, 'Plugins', 'MotionTerminal', 'Tests', 'Mocap', 'carry.json')
SCRIPTS = HERE                       # where the stage's code is read from (a test points it at a copy)
RETARGET_ENTRY = ('mocap_intake', 'retarget')     # the stage function: everything the retarget runs is reached from it
# Profile sections that are records of named fields (the intake writes them field by field), so the retarget reads
# one by its name: only the fields its code names are hashed (colliders.chain_links, the dense-hair links, is not
# read by the retarget). Every other section is hashed whole, keyed or not. test_retarget_profile_reads guards it.
FIELD_SECTIONS = ('colliders', 'secondary')


def _sha_or_absent(path):
    return _file_sha(path) if os.path.isfile(path) else None


def retarget_code(scripts_dir=None):
    """(digest, names): the retarget's code at the grain of definitions (code_reach from the stage function: what
    mocap_retarget_run, mocap_retarget and the editor files they run actually reach, not every module some unrelated
    function imports, plus the whole files it reads or runs elsewhere, dynamics_behaviours.json among them), and every
    string constant in it (the keys it can read from a profile). code_reach.Unfollowable when the source does not
    say what runs (_retarget_inputs then makes the stage run again). Kept per content of every file under the
    folder, so a run that asks for its key more than once reads the source once."""
    import code_reach
    where = os.path.abspath(scripts_dir or SCRIPTS)
    files = hashlib.sha256()
    for root, dirs, names in os.walk(where):
        dirs[:] = sorted(d for d in dirs if d not in ('__pycache__', '.pytest_cache'))
        for name in sorted(names):
            path = os.path.join(root, name)
            with open(path, 'rb') as fh:
                files.update(os.path.relpath(path, where).encode('utf-8') + b'\0' + hashlib.sha256(fh.read()).digest())
    at = (where, files.hexdigest())
    if at not in _CODE_SEEN:
        reach = code_reach.Reach(where).add(*RETARGET_ENTRY)
        _CODE_SEEN.clear()
        _CODE_SEEN[at] = (reach.digest(), frozenset(reach.strings()))
    return _CODE_SEEN[at]


_CODE_SEEN = {}


def profile_reads(doc, names):
    """The part of a hero profile the retarget reads: each top-level section its code names (a section no reached
    code names cannot be read), whole, except the FIELD_SECTIONS, which keep only the fields the code names."""
    out = {}
    for key in sorted(doc):
        if key not in names:
            continue
        value = doc[key]
        if key in FIELD_SECTIONS and isinstance(value, dict):
            value = {f: value[f] for f in sorted(value) if f in names}
        out[key] = value
    return out


def _profile_digest(path, names):
    if not os.path.isfile(path):
        return None
    with open(path, 'rb') as fh:
        doc = json.loads(fh.read().decode('utf-8-sig'))
    if not isinstance(doc, dict):
        return _file_sha(path)
    blob = json.dumps(profile_reads(doc, names), sort_keys=True, separators=(',', ':'), ensure_ascii=True)
    return hashlib.sha256(blob.encode('utf-8')).hexdigest()


def _retarget_inputs(ctx):
    """Everything the retarget stage reads, so a --resume re-runs it when any of it changes, and nothing it does not
    read: the code it runs (retarget_code: the definitions reached from the stage function), carry.json (the carry,
    heft and arm-swing settings), the part of each body's hero profile that code reads (profile_reads) and its
    dynamics extras (dyn_hero.resolve), the labels (their phases drive the contact pivot; an absent labels file is
    recorded as absent: the run then makes no pivot) and every switch passed to it, the record switches included (a
    resume asked to record re-runs to record).

    When code_reach cannot tell what the code runs (code_reach.Unfollowable), the inputs are a fresh token that no
    record carries: the stage always runs again, never resumes, and never fails for it; the line printed names the
    construct, so a rule for it can be added."""
    import code_reach
    try:
        return _retarget_inputs_read(ctx)
    except code_reach.Unfollowable as exc:
        print('STAGE retarget: its code cannot be read definition by definition (%s); it runs again on every '
              'resume until code_reach can follow it' % exc, flush=True)
        return {'unfollowable': str(exc), 'run': os.urandom(16).hex()}


def _retarget_inputs_read(ctx):
    labels_dir = os.path.join(ctx['tests_root'], 'labels', ctx['batch'])
    names = sorted(os.listdir(labels_dir)) if os.path.isdir(labels_dir) else []
    profiles = os.path.join(mr.REPO, 'HeroProfiles')
    out = _retarget_inputs_core(ctx, labels_dir, names, profiles)
    # a body with fitted twist helpers gets a report-only shoulder cap row read from the intake's mesh dump
    # (mocap_retarget_run.cap_rows): the dump is an input of the stage for that body, and only for it
    meshes = {}
    for b in ctx['bodies']:
        path = os.path.join(profiles, b + '.json')
        if os.path.isfile(path):
            with open(path, 'rb') as fh:
                doc = json.loads(fh.read().decode('utf-8-sig'))
            if any(e.get('retain') is not None for e in doc.get('twist_helpers') or []):
                meshes[b] = _sha_or_absent(os.path.join(mr.REPO, 'Saved', 'MotionTerminalTests', 'intake',
                                                        b + '_mesh.json'))
    if meshes:
        out['intake_meshes'] = meshes
    return out


def _retarget_inputs_core(ctx, labels_dir, names, profiles):
    code, named = retarget_code()
    return {'bodies': ctx['bodies'],
            'code': code,
            'carry': _sha_or_absent(CARRY),
            'profiles': {b: {'profile': _profile_digest(os.path.join(profiles, b + '.json'), named),
                             'extras': _sha_or_absent(os.path.join(profiles, 'dynamics', b + '.json'))}
                         for b in ctx['bodies']},
            'labels': {n: _file_sha(os.path.join(labels_dir, n)) for n in names},
            'record_arms': bool(ctx.get('record_arms', False)),
            'damp_whip': bool(ctx.get('damp_whip', True)),       # the switches: a resume re-runs the retarget when one changes
            'swing_retime': bool(ctx.get('swing_retime', True)), 'floor_clear': bool(ctx.get('floor_clear', True)),
            'heft': bool(ctx.get('heft', True)), 'heft_hz': ctx.get('heft_hz'), 'heft_frame': ctx.get('heft_frame'),
            'heft_aim': ctx.get('heft_aim'), 'heft_follow': bool(ctx.get('heft_follow', True)),
            'record_legs': bool(ctx.get('record_legs', False)),    # a resume asked to record re-runs to record
            'arm_facing': bool(ctx.get('arm_facing', True)), 'arm_shoulder': bool(ctx.get('arm_shoulder', True))}


def _evaluate_inputs(ctx):
    """The labels and bands the verdict is judged against; a run needs them, so an absent file is an error here."""
    names = sorted(os.listdir(os.path.join(ctx['tests_root'], 'labels', ctx['batch'])))
    return {'bodies': ctx['bodies'], 'bands': _file_sha(_bands(ctx)),
            'labels': {n: _file_sha(os.path.join(ctx['tests_root'], 'labels', ctx['batch'], n)) for n in names},
            'runner': _file_sha(os.path.join(HERE, 'mocap_evaluate_run.py'))}


def stages():
    return [mr.receive_stage(),
            sr.Stage('convert', convert, needs=['receive'], inputs=_convert_inputs),
            sr.Stage('import', import_take, needs=['convert']),            # needs: every record a stage reads
            sr.Stage('retarget', retarget, needs=['convert', 'import'], inputs=_retarget_inputs),
            sr.Stage('evaluate', evaluate, needs=['convert', 'retarget'], inputs=_evaluate_inputs)]


# --- the operation ----------------------------------------------------------------------------------------------

def operate(batch, revision, start=None, resume=False, ctx=None, log=print, damp_whip=True, swing_retime=True,
            floor_clear=True, heft=True, heft_hz=None, heft_frame=None, heft_aim=None, record_arms=False,
            heft_follow=True, record_legs=False, arm_facing=True, arm_shoulder=True, replace=False):
    """Run the stages; return (exit code, [(stage, state)]) with state done, failed, not run or pending. Exit 0 when
    every stage is done, 3 when the first stage that did not finish was not run, 1 when one failed."""
    ctx = ctx or context(batch, revision, damp_whip=damp_whip, swing_retime=swing_retime, floor_clear=floor_clear,
                         heft=heft, heft_hz=heft_hz, heft_frame=heft_frame, heft_aim=heft_aim,
                         record_arms=record_arms, heft_follow=heft_follow, record_legs=record_legs,
                         arm_facing=arm_facing, arm_shoulder=arm_shoulder, replace=replace)
    path =mr.ledger_path(ctx['out_root'], batch, revision)
    chain = stages()
    try:
        sr.run(chain, ctx, path, start=start, resume=resume, log=log)
    except sr.StageFailed as exc:
        log('MOCAP %s' % exc)
    ledger = sr.load(path)
    states = []
    for name, state in sr.status(chain, ledger):
        error = (ledger.get(name) or {}).get('error') or ''
        states.append((name, 'not run' if state == sr.FAILED and error.startswith('NotRun') else state))
    unfinished = [s for _, s in states if s != sr.DONE]
    code = 0 if not unfinished else (NOT_RUN_EXIT if unfinished[0] == 'not run' else 1)
    for name, state in states:
        log('MOCAP %-9s %s' % (name, state))
    return code, states


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('batch')
    p.add_argument('revision', type=int)
    p.add_argument('--resume', action='store_true', help='keep the stages already done from the same inputs')
    p.add_argument('--stage', choices=STAGE_NAMES, help='run this stage and every later one')
    p.add_argument('--no-damp-whip', dest='damp_whip', action='store_false',
                   help='the retarget leaves held props\' runs of fast reversals undamped (mocap_retarget.damp_whip is on by '
                        'default)')
    p.add_argument('--no-swing-retime', dest='swing_retime', action='store_false',
                   help='the retarget leaves a held prop\'s half swings with a speed dip as the arm plays them '
                        '(mocap_retarget.finish_held_props, on by default)')
    p.add_argument('--no-floor-clear', dest='floor_clear', action='store_false',
                   help='the retarget ignores carry.json floor_clear_cm (the held props\' floor clearance)')
    p.add_argument('--no-heft', dest='heft', action='store_false',
                   help='the retarget ignores carry.json heft_hz (the held props\' heft)')
    p.add_argument('--heft-hz', type=float, default=None,
                   help='the retarget hefts every armed body\'s held props at this frequency, over carry.json')
    p.add_argument('--heft-frame', choices=('chest', 'component'), default=None,
                   help='the frame the heft filters each held prop\'s turn in, over carry.json')
    p.add_argument('--record-arms', action='store_true',
                   help='the retarget writes each armed body\'s arm stage inputs and decisions under '
                        '<revision>/retarget/arms (mocap_retarget_run --record-arms) for arm_swing_replay.py')
    p.add_argument('--record-legs', action='store_true',
                   help='the retarget writes each body\'s leg stage inputs under <revision>/retarget/legs '
                        '(mocap_retarget_run --record-legs) for leg_replay.py')
    p.add_argument('--heft-aim', choices=('turn', 'tip'), default=None,
                   help='what the heft low-passes, over carry.json: the prop\'s turn or its far end\'s path')
    p.add_argument('--no-heft-follow', dest='heft_follow', action='store_false',
                   help='the retarget ignores carry.json heft_follow_hz (the held props\' follow)')
    p.add_argument('--no-arm-facing', dest='arm_facing', action='store_false',
                   help='the retarget leaves a free arm\'s rest in its own elbow plane (mocap_retarget_run '
                        '--no-arm-facing)')
    p.add_argument('--no-arm-shoulder', dest='arm_shoulder', action='store_false',
                   help='no free arm is pushed out at its shoulder, so none is swung onto its rest\'s aim '
                        '(mocap_retarget_run --no-arm-shoulder)')
    p.add_argument('--replace', action='store_true',
                   help='the import and the retarget may clear packages in the revision folder the pipeline did not '
                        'record making (without it they refuse and leave the folder as it is)')
    args = p.parse_args(argv)
    code, _ = operate(args.batch, args.revision, start=args.stage, resume=args.resume, damp_whip=args.damp_whip,
                      swing_retime=args.swing_retime, floor_clear=args.floor_clear, heft=args.heft,
                      heft_hz=args.heft_hz, heft_frame=args.heft_frame, heft_aim=args.heft_aim,
                      record_arms=args.record_arms, heft_follow=args.heft_follow, record_legs=args.record_legs,
                      arm_facing=args.arm_facing, arm_shoulder=args.arm_shoulder, replace=args.replace)
    return code


if __name__ == '__main__':
    sys.exit(main())
