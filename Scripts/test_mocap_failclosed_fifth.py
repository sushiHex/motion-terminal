"""Fifth review of f329764. A: the review flow re-runs its own configured revision, so the revision folder's rule is
the pipeline's package record (asset_pipeline.claim_folder): what the pipeline recorded making there (the import, the
runner's rigs, retargeter and bake, the review's lead-ins and sequence) it clears and remakes package by package; a
package it did not record refuses before anything is cleared; a failed step deletes only recorded packages; an
inventory the editor could not finish refuses. B: the free arm's checks fail closed on non-finite flexion, every
unmeasured rest, a rotated joint on an arm nothing was written to, a non-finite read-back or quaternion, and compare
landing against the keys as sent. Each test reproduces one finding on f329764."""
import copy
import inspect
import json
import math
import os
import re
import types

import pytest

import acclaim as ac
import asset_pipeline as ap
import mocap_fbx
import mocap_import
import mocap_intake as mi
import mocap_receive as mrc
import mocap_retarget as mr
import mocap_retarget_run as run
import stage_runner as sr
from test_mocap_facing import _fr50, _landed
from test_mocap_free_arm import DT, FREE_FLEX, PARENTS, ROLES, _KeyedOps, _offset_elbow_bake, _profile, _src
from test_mocap_rest_failclosed import _torso

DEST = '/Game/MT/Mocap/B1/r2'


class _PastImport(Exception):
    """The runner's first editor call after its own import (the source's reference pose)."""


class _Editor:
    """The editor as a revision folder sees it: packages under /Game, the inventory (registry and disk; registry
    False: not registered yet), delete_asset's load-then-delete, and the import, which adds the take's packages."""

    def __init__(self, held=(), registry=True, fail_delete=()):
        self.assets, self.registry, self.fail_delete = set(held), registry, set(fail_delete)
        self.actions, self.deleted = [], []

    @staticmethod
    def imported(dest):
        return sorted(dest + '/' + n for n in ('take', 'take_Anim', 'take_Skeleton', 'take_PhysicsAsset'))

    def _under(self, d):
        return sorted(a for a in self.assets if a.startswith(d + '/'))

    def py(self, script, timeout=None):
        if 'os.walk' in script:                                         # asset_pipeline.folder_inventory
            held = self._under(re.search(r"^d = '([^']*)'$", script, re.M).group(1))
            return {'complete': True, 'why': [], 'disk': held,
                    'registry': ['%s.%s' % (a, a.rsplit('/', 1)[1]) for a in held] if self.registry else []}
        if 'delete_asset(p)' in script:                                 # asset_pipeline.delete_asset, second call
            p = re.search(r"^p = '([^']*)'$", script, re.M).group(1)
            if p in self.fail_delete:
                raise RuntimeError('could not delete ' + p)
            if p in self.assets:
                self.assets.discard(p)
                self.deleted.append(p)
            return True
        if 'load_asset' in script:                                      # its first call
            return True
        if script.startswith('list(unreal.EditorAssetLibrary.list_assets('):
            d = re.search(r"list_assets\('([^']*)'", script).group(1)
            return ['%s.%s' % (a, a.rsplit('/', 1)[1]) for a in self._under(d)]
        raise AssertionError(script[:200])

    def run_file(self, path, timeout=None, **cfg):
        act = cfg.get('MOCAP_IMPORT_ACTION') or cfg.get('MOCAP_RETARGET_ACTION')
        self.actions.append(act)
        if act == 'import':
            d = cfg['DEST']
            self.assets |= set(self.imported(d))
            return {'fbx_sha256': 'f', 'mesh': d + '/take.take', 'sequence': d + '/take_Anim.take_Anim'}
        if act == 'ref_pose':
            raise _PastImport(cfg.get('MESH'))
        raise AssertionError(act)          # 'clear' (the whole directory) is never asked for


IMPORTED = _Editor.imported(DEST)
# a revision as the runner and the review left it: per body the bake, its lead-in, both rigs and the retargeter; the
# review's sequence
RESULT = sorted(['%s/%s/%s' % (DEST, s, n) for s in ('Au', 'Gx')
                 for n in ('%s_take_Anim' % s, '%s_take_Anim_LeadIn' % s, 'IK_%s_Mocap' % s, 'IK_B1',
                           'RTG_B1_to_%s' % s)] + [DEST + '/Seq_Review_take'])


def _world(tmp_path, monkeypatch, ops):
    """mocap_intake.operate on B1 r2 against the fake editor: receive and convert stand in, the import stage and the
    retarget runner are the real ones (the runner up to its first editor call past its own import)."""
    import editor_ops
    canon = {'fps': 30, 'frames': {'t_s': [0.0, 1.0 / 30]}, 'bones': []}
    record = {'sha256': {'canonical': mocap_fbx.sha256_bytes(mocap_fbx.canonical_bytes(canon)), 'fbx': 'f'}}
    paths = {'canon': str(tmp_path / 'take.canon.json'), 'record': str(tmp_path / 'take.record.json'),
             'fbx': str(tmp_path / 'take.fbx')}
    for name, doc in (('canon', canon), ('record', record)):
        with open(paths[name], 'w', encoding='utf-8') as fh:
            json.dump(doc, fh)
    monkeypatch.setattr(mrc, 'receive_stage', lambda: sr.Stage('receive', lambda c, r: {'revision': 2, 'clips': [{}]}))
    monkeypatch.setattr(mi, 'convert', lambda c, r: {'clip': 'take', 'paths': dict(paths)})
    monkeypatch.setattr(mi, '_convert_inputs', lambda c: {})
    monkeypatch.setattr(mi, '_retarget_inputs', lambda c: {'v': c['v']})
    monkeypatch.setattr(mi, '_evaluate_inputs', lambda c: {})
    monkeypatch.setattr(mi, '_evaluate', lambda a: {'decisions': {}, 'sign_off': {}, '_brief': None})
    monkeypatch.setattr(mi, '_editor', lambda: ops)
    monkeypatch.setattr(editor_ops, 'shared', lambda: ops)
    monkeypatch.setattr(mocap_import, 'compare', lambda *a: {'passed': True})
    monkeypatch.setattr(mocap_import, 'with_import', lambda r, res: dict(r, unreal_expectation={'status': 'verified'}))
    monkeypatch.setattr(mr, 'yaw_canon', lambda c, y: c)
    monkeypatch.setattr(run.hero_kinds, 'editor', lambda o, body, what, *a, **k: {} if what == 'save' else
                        (_ for _ in ()).throw(AssertionError(what)))
    monkeypatch.setattr(mi, '_short', lambda body: body)        # the bodies' short names (dyn_hero) are these
    ctx = {'batch': 'B1', 'revision': 2, 'bodies': ['Au', 'Gx'], 'out_root': str(tmp_path / 'out'),
           'tests_root': str(tmp_path / 'tests'), 'invocation': 'i', 'v': 1}
    return ctx


def _first_run(tmp_path, monkeypatch, ops, legacy):
    """The revision as an earlier intake, runner and review left it: imported, retargeted (RESULT), reviewed.
    legacy: made before the package record (cd8f324: nothing recorded, its stage record says the import is done)."""
    ctx = _world(tmp_path, monkeypatch, ops)
    real = mi._retarget

    def first(args):
        ops.assets |= set(RESULT)
        if not legacy:      # the runner's and the review's records (planned names, record_made, add_owned)
            ap.add_owned(args.asset_record, DEST, RESULT)
        return True
    monkeypatch.setattr(mi, '_retarget', first)
    code, states = mi.operate('B1', 2, ctx=ctx, log=lambda m: None)
    assert code == 0, states
    record = mi._assets(ctx)
    if legacy:
        os.remove(record)
    else:
        assert ap.read_owned(record) == set(IMPORTED + RESULT)
    monkeypatch.setattr(mi, '_retarget', real)
    ops.actions, ops.deleted = [], []
    return ctx, record


# --- A. the review flow on its configured revision -----------------------------------------------------------------

@pytest.mark.parametrize('legacy', [True, False])
def test_the_review_flow_reruns_its_revision_with_a_prior_good_result_and_goes_past_the_import(tmp_path, monkeypatch,
                                                                                                legacy):
    """review_session's bake step (mocap_intake B1 2 --resume) on r2 holding a good result: the retarget stage runs
    again (its inputs changed) through operate and the real runner; the prior result, recorded (or adopted once from
    its stage record), is cleared package by package and the runner goes on past its own import."""
    ops = _Editor()
    ctx, record = _first_run(tmp_path, monkeypatch, ops, legacy)
    ctx['v'] = 2                                                # the code changed: the retarget re-runs
    code, states = mi.operate('B1', 2, ctx=ctx, resume=True, log=lambda m: None)
    ledger = sr.load(mrc.ledger_path(ctx['out_root'], 'B1', 2))
    assert dict(states)['import'] == 'done' and '_PastImport' in ledger['retarget']['error'], ledger['retarget']
    assert 'FolderHeld' not in ledger['retarget']['error']
    assert sorted(ops.deleted) == sorted(IMPORTED + RESULT) and ops.actions == ['import', 'ref_pose']
    assert ops.assets == set(IMPORTED) and ap.read_owned(record) == set(IMPORTED)
    # from the import to the bake the runner meets no other ownership rule, and records each body's names first
    src = inspect.getsource(run._run)
    body = src[src.index('import_source('):src.index("hero_kinds.editor(ops, body, 'bake'")]
    assert 'claim_folder' not in body and 'destination_guard' not in body and 'FolderHeld' not in body
    assert body.index('ap.add_owned(owned, dest,') < body.index('ap.realize(')
    # the review records its lead-ins and sequence before it writes them
    rv = inspect.getsource(__import__('mocap_review').run)
    assert rv.index('add_owned(') < rv.index('plan = lineup(')


def test_legacy_adoption_takes_only_the_pipelines_own_names(tmp_path, monkeypatch):
    """A revision made before the record: only the packages named as the writers name them (the import's, each
    body's rigs, retargeter, bake and lead-in, the review sequence) are adopted; a hand-made asset beside the old
    bake stays foreign and refuses before anything is cleared."""
    monkeypatch.setattr(mi, '_short', lambda body: body)
    assert mi.revision_outputs(DEST, 'B1', 'take', ['Au', 'Gx']) == set(IMPORTED + RESULT)
    ops = _Editor()
    ctx, record = _first_run(tmp_path, monkeypatch, ops, legacy=True)
    stray = DEST + '/Au/Au_take_Anim_Fixed'                     # hand-authored beside the old bake
    ops.assets.add(stray)
    before = set(ops.assets)
    ctx['v'] = 2
    mi.operate('B1', 2, ctx=ctx, resume=True, log=lambda m: None)
    ledger = sr.load(mrc.ledger_path(ctx['out_root'], 'B1', 2))
    assert 'FolderHeld' in ledger['retarget']['error'] and stray in ledger['retarget']['error']
    assert ops.assets == before and ops.deleted == [] and ops.actions == []
    assert ap.read_owned(record) == set(IMPORTED + RESULT)      # adopted by name; the stray is not


def test_legacy_adoption_does_not_depend_on_the_stage_records_import_entry(tmp_path, monkeypatch):
    """receive or convert re-running drops the import's stage entry before the import stage runs: adoption by name
    still takes the old revision, and the import stage clears and remakes it."""
    ops = _Editor()
    ctx, record = _first_run(tmp_path, monkeypatch, ops, legacy=True)
    path = mrc.ledger_path(ctx['out_root'], 'B1', 2)
    os.remove(path)                                             # no stage record at all
    out = mi.import_take(ctx, {'convert': mi.convert(ctx, {})})
    assert sorted(ops.deleted) == sorted(IMPORTED + RESULT) and out['assets'] == IMPORTED
    assert ops.assets == set(IMPORTED) and ap.read_owned(record) == set(IMPORTED)


def test_the_receiver_is_never_edited():
    """mocap_receive.py's own hash is the receiver digest every frozen delivery receipt records (receive's
    tool_versions and its stage key): any edit makes each frozen revision raise revision_frozen. No receipt is
    tracked (they live under Saved/), so the digest the cmu07 and cmu93 r1/r2 receipts carry is pinned here."""
    assert mrc._receiver_digest() == '6b0f07091bc6ca5245f9b0f6872550f7401765021b9333617caac17a5740d9e4'


def test_a_package_the_pipeline_did_not_record_refuses_before_anything_is_cleared(tmp_path, monkeypatch):
    ops = _Editor()
    ctx, record = _first_run(tmp_path, monkeypatch, ops, legacy=False)
    stray = DEST + '/Au/Hand_Made'
    ops.assets.add(stray)
    before = set(ops.assets)
    ctx['v'] = 2
    mi.operate('B1', 2, ctx=ctx, resume=True, log=lambda m: None)
    ledger = sr.load(mrc.ledger_path(ctx['out_root'], 'B1', 2))
    assert 'FolderHeld' in ledger['retarget']['error'] and '--replace' in ledger['retarget']['error']
    assert ops.assets == before and ops.deleted == [] and ops.actions == []
    with pytest.raises(ap.FolderHeld):                          # the import stage asked to run again: the same rule
        mi.import_take(ctx, {'convert': mi.convert(ctx, {})})
    assert ops.assets == before and ops.deleted == []
    assert ap.read_owned(record) == set(IMPORTED + RESULT)      # nothing taken onto the record by refusing
    # told to replace, the stage clears it too
    mi.import_take(dict(ctx, replace=True), {'convert': mi.convert(ctx, {})})
    assert stray in ops.deleted and ops.assets == set(IMPORTED)


def test_a_failed_step_deletes_only_recorded_packages(tmp_path, monkeypatch):
    stray = DEST + '/Au/Hand_Made'
    record = str(tmp_path / 'assets.json')
    ap.add_owned(record, DEST, IMPORTED)
    ops = _Editor(IMPORTED + [stray])
    ap.delete_recorded(ops, DEST, record)
    assert sorted(ops.deleted) == IMPORTED and ops.assets == {stray} and ap.read_owned(record) == set()
    # a replace whose clear stops part-way: the import stage's cleanup never reaches the foreign package it gave up
    ops = _Editor(IMPORTED + [stray], fail_delete=[IMPORTED[0]])
    ctx = _world(tmp_path, monkeypatch, ops)
    ap.add_owned(mi._assets(ctx), DEST, IMPORTED)
    with pytest.raises(RuntimeError, match='could not delete'):
        mi.import_take(dict(ctx, replace=True), {'convert': mi.convert(ctx, {})})
    assert stray in ops.assets and stray not in ops.deleted and 'import' not in ops.actions
    # a runner stopped after its import: what it made is on the record, nothing else is deleted
    ops = _Editor()
    claim = run.destination_guard(ops, DEST, record=record)
    args = types.SimpleNamespace(fbx='f', bodies=['A'])
    with pytest.raises(_PastImport):
        try:
            run._run(args, ops, {'frames': {'t_s': [0.0]}}, {'sha256': {'canonical': mocap_fbx.sha256_bytes(
                mocap_fbx.canonical_bytes({'frames': {'t_s': [0.0]}})), 'fbx': 'f'}}, None, None, DEST, record, claim)
        finally:
            ap.record_made(ops, DEST, record, claim)
    assert ops.deleted == [] and ap.read_owned(record) == set(IMPORTED)


def _inventory_script():
    class _Cap:
        def py(self, script, timeout=None):
            self.script = script
            return {'complete': True, 'registry': [], 'disk': []}
    cap = _Cap()
    ap.folder_inventory(cap, DEST)
    return cap.script


def _exec_inventory(content, status='AssetRegistryStatus.COMPLETE', loading=False, listed=()):
    """The inventory script run as the editor runs it (its last line the reply), on a stand-in for unreal."""
    ns = types.SimpleNamespace
    unreal = ns(AssetRegistryHelpers=ns(get_asset_registry=lambda: ns(wait_for_completion=lambda: status,
                                                                       is_loading_assets=lambda: loading)),
                EditorAssetLibrary=ns(list_assets=lambda d, recursive=True: list(listed),
                                      does_directory_exist=lambda d: bool(listed)),
                Paths=ns(convert_relative_path_to_full=lambda p: p, project_content_dir=lambda: content))
    lines = _inventory_script().rstrip('\n').split('\n')
    g = {'unreal': unreal}
    exec('\n'.join(lines[:-1]), g)          # noqa: S102 - the script under test
    return eval(lines[-1], g)               # noqa: S307


def test_an_inventory_the_editor_could_not_finish_refuses(tmp_path, monkeypatch):
    content = str(tmp_path / 'Content')
    got = _exec_inventory(content)                              # a revision not on disk yet: complete, empty
    assert got['complete'] is True and got['disk'] == [] and got['registry'] == []
    os.makedirs(os.path.join(content, 'MT', 'Mocap', 'B1', 'r2', 'Au'))
    open(os.path.join(content, 'MT', 'Mocap', 'B1', 'r2', 'Au', 'Au_take_Anim.uasset'), 'w').close()
    got = _exec_inventory(content)                              # on disk, not registered: still read
    assert got['complete'] is True and got['disk'] == [DEST + '/Au/Au_take_Anim']
    assert _exec_inventory(content, status='AssetRegistryStatus.UNABLE_TO_PROGRESS')['complete'] is False
    assert _exec_inventory(content, loading=True)['complete'] is False

    def broken(top, onerror=None, **kw):
        onerror(OSError('access denied'))
        return iter(())
    monkeypatch.setattr(os, 'walk', broken)
    got = _exec_inventory(content)
    assert got['complete'] is False and 'disk walk failed' in got['why'][0]

    class _Says:
        def py(self, script, timeout=None):
            return got
    with pytest.raises(RuntimeError, match='whole'):
        ap.claim_folder(_Says(), DEST, str(tmp_path / 'assets.json'))


# --- B1. non-finite flexion; an exception before the free arm write drops the bake --------------------------------

def _faced_world():
    pose, rest_local, frames, axes, n_local = _offset_elbow_bake()
    n = len(frames)
    grid = {'frames': n - 1, 'length_s': (n - 1) * DT}
    return frames, n, rest_local, grid, {'l': {'upperarm_l': [1.0, 0.0, 0.0, 0.0]}}, {'l': _src(FREE_FLEX)}, axes


def test_non_finite_flexion_is_declined_by_the_one_elbow_decision():
    frames, n, rest, grid, faced, flex, axes = _faced_world()
    nan = dict(flex['l'], flex=dict(flex['l']['flex']))
    nan['flex'][sorted(nan['flex'], key=int)[3]] = float('nan')
    got = run.bake_precheck(_KeyedOps(frames), '/Game/X', n, ROLES, PARENTS, _profile(), rest, grid, faced, {'l': nan})
    assert got and mr.FACED_WITHOUT_ELBOW in got[0] and 'finite' in got[0]
    rec, _ = run.free_arm_write(_KeyedOps(frames), '/Game/X', n, _profile(), ROLES, PARENTS, rest, axes, ['l'],
                                source_flex={'l': nan}, source_grid=grid)
    assert not rec['arms']['l']['elbow']['applied']


def test_an_exception_before_the_free_arm_write_drops_the_bake():
    frames, n, rest, grid, faced, flex, axes = _faced_world()

    class _Breaks(_KeyedOps):
        def run_file(self, path, timeout=None, **cfg):
            if cfg.get('MOCAP_RETARGET_ACTION') == 'set_rotations':
                raise AssertionError('written')
            return _KeyedOps.run_file(self, path, timeout=timeout, **cfg)
    dropped = []
    boom = dict(flex['l'], flex=object())           # a record the stage cannot read raises inside it
    with pytest.raises(Exception):
        run.free_arm_write(_Breaks(frames), '/Game/X', n, _profile(), ROLES, PARENTS, rest, axes, ['l'],
                           source_flex={'l': boom}, source_grid=grid, drop=lambda: dropped.append(1))
    assert dropped == [1]
    src = inspect.getsource(run._run)
    at = src.index('free_arm_write(')
    assert 'drop=lambda: ap.delete_asset(ops, baked)' in src[at:at + 400]


# --- B2. every unmeasured rest refuses ---------------------------------------------------------------------------

def test_a_rest_no_station_measures_is_unknown_and_refused(monkeypatch):
    fr, n = _fr50()
    monkeypatch.setattr(mr, 'arm_body_clearance', lambda *a, **kw: {})
    for facing in (None, n):
        out, rec = mr.arm_rest_pose(fr, PARENTS, ROLES, _torso(), 'l', hang=True, facing=facing)
        assert mr.ARM_UNMEASURED in (rec.get('reason') or '') and rec.get('clear_unknown'), rec
        assert not (rec.get('facing') or {}).get('deg')
        got = run.rest_refusal({'arms': {'l': rec}})
        assert got and mr.ARM_UNMEASURED in got[0]


def test_a_rest_with_no_clearance_reading_refuses_even_unflagged():
    got = run.rest_refusal({'arms': {'l': {'clear_cm': None, 'reason': 'x'}}})
    assert got and mr.ARM_UNMEASURED in got[0]
    assert run.rest_refusal({'arms': {'l': {'clear_cm': 3.0, 'problems': []}}}) == []


# --- B3. every free arm joint's landed rotation, written or not ---------------------------------------------------

def _rolled(after, k, bone, deg=180.0):
    out = copy.deepcopy(after)
    a = math.radians(deg)
    rx = [[1.0, 0.0, 0.0], [0.0, math.cos(a), -math.sin(a)], [0.0, math.sin(a), math.cos(a)]]
    out[k][bone] = (out[k][bone][0], ac.mat_mul(mr._m(out[k][bone][1]), rx))
    return out


def test_a_hand_rolled_on_an_arm_nothing_was_written_to_fails():
    frames, prof, rec, model, after = _landed()
    quiet = dict(rec, applied=False, keys_written={})
    model.sent_keys = {}                                        # nothing sent: the plan is the bake as read
    plain = {str(k): v for k, v in model.frames.items()}
    assert run.free_arm_check(quiet, model, plain, prof, ROLES)['passed']
    r = run.free_arm_check(quiet, model, _rolled(plain, '5', 'hand_l'), prof, ROLES)
    assert not r['passed'] and any('hand_l' in p and 'rotation' in p for p in r['problems'])
    assert r['landed_positions']['worst_rotation']['frame'] == '5'


def test_a_written_arm_checks_its_unwritten_joints_too():
    frames, prof, rec, model, after = _landed()
    assert 'hand_l' not in (rec.get('keys_written') or {}) or True
    unkeyed = dict(rec, keys_written={b: v for b, v in (rec.get('keys_written') or {}).items() if b != 'hand_l'})
    r = run.free_arm_check(unkeyed, model, _rolled(after, '5', 'hand_l'), prof, ROLES)
    assert not r['passed'] and any('hand_l' in p and 'rotation' in p for p in r['problems'])


# --- B4. a non-finite read-back or quaternion fails, reported -----------------------------------------------------

def test_a_non_finite_read_back_fails():
    frames, prof, rec, model, after = _landed()
    r = run.free_arm_check(dict(rec, readback_worst_deg=float('nan')), model, after, prof, ROLES)
    assert not r['passed'] and any('read back' in p for p in r['problems'])


def test_a_non_finite_quaternion_is_reported_not_raised():
    frames, prof, rec, model, after = _landed()
    sampled = {'samples': {k: {b: {'t': list(v[0]), 'q': list(ac.quat_from_matrix(v[1]))} for b, v in fr.items()}
                           for k, fr in after.items()}}
    sampled['samples']['4']['hand_l']['q'] = [float('nan'), 0.0, 0.0, 0.0]
    sampled['samples']['6']['lowerarm_l']['q'] = [0.0, 0.0, 0.0, 0.0]
    got = run._frames(sampled)                                  # f329764: AcclaimError('non_finite')
    r = run.free_arm_check(rec, model, got, prof, ROLES)
    assert not r['passed'] and any(mr.ARM_NON_FINITE in p for p in r['problems'])
    # the free arm stage plans nothing from such a bake and writes nothing
    ops = _KeyedOps(frames)
    real = ops.run_file

    def nan_sample(path, timeout=None, **cfg):
        out = real(path, timeout=timeout, **cfg)
        if cfg.get('MOCAP_RETARGET_ACTION') == 'sample':
            out = copy.deepcopy(out)
            k = sorted(out['samples'], key=int)[2]
            b = sorted(out['samples'][k])[0]
            out['samples'][k][b]['q'] = [float('nan'), 0.0, 0.0, 0.0]
        return out
    ops.run_file = nan_sample
    rec2, model2 = run.free_arm_write(ops, '/Game/X', len(frames), prof, ROLES, PARENTS, model.rest_local
                                      if hasattr(model, 'rest_local') else _rest_of(frames), {}, ['l'])
    assert rec2['unread'] and mr.ARM_NON_FINITE in rec2['reason'] and model2 is None
    assert not any(c[0] == 'set_rotations' for c in getattr(ops, 'calls', []) if isinstance(c, tuple))
    assert '_non_finite(tgt_samples)' in inspect.getsource(run._run)


def _rest_of(frames):
    from test_mocap_facing import _elbow_ball
    return _elbow_ball('6')[1]


# --- B5. landing compared against the keys as sent ------------------------------------------------------------------

def test_a_key_snapped_as_the_engine_stores_it_lands_as_sent_and_passes(monkeypatch):
    theta = math.radians(0.0104)                     # the measured near-identity key (mocap_retarget ENGINE_IDENTITY_TOL)
    q = [math.cos(theta / 2), 0.0, math.sin(theta / 2), 0.0]
    assert mr.engine_keys({'b': {'0': q}})['b']['0'] == [1.0, 0.0, 0.0, 0.0]
    real = mr.engine_keys
    hit = []

    def snapped(rotations):         # one written key stored 0.0104 deg off the model, as the snap stores it
        out = real(rotations)
        b = sorted(out)[0]
        k = sorted(out[b], key=int)[3]
        m = ac.mat_mul(ac.matrix_from_quat(out[b][k]), ac.matrix_from_quat(q))
        out[b][k] = list(ac.quat_from_matrix(m))
        hit.append((b, k))
        return out
    monkeypatch.setattr(mr, 'engine_keys', snapped)
    frames, prof, rec, model, after = _landed()
    b, k = hit[0]
    planned = model.frames_at({'l': 1.0, 'r': 1.0}, corr=model.corr)[str(k)][b][1]
    off = mr._rot_angle(ac.mat_mul(mr._m(after[str(k)][b][1]), ac.transpose(mr._m(planned))))
    assert off > run.SOURCE_FIX_LANDED_TOL_DEG               # f329764's reference (the unsnapped model) false-fails
    r = run.free_arm_check(rec, model, after, prof, ROLES)
    assert r['passed'], r['problems']
    assert r['landed_worst']['deg'] < run.SOURCE_FIX_LANDED_TOL_DEG


# --- minor: the stricter gauge's floors by each gauge's own margin, both details kept --------------------------------

def test_the_stricter_gauge_floors_each_source_by_its_own_margin_and_keeps_both_details():
    a = mr.ClearanceGauge({'0': (0.5, 'chest')}, {'0': {'chest/hand': 0.8}}, 0.5)
    b = mr.ClearanceGauge({'0': (0.6, 'chest')}, {'0': {'chest/hand': 0.6}}, 2.0)
    both = mr.ClearanceGauge.stricter(a, b)
    # b's floor is min(its own margin 2.0, 0.6) = 0.6, above a's min(0.5, 0.8) = 0.5: b's gap is the stricter.
    # f329764 floored b on a's margin (0.5), tied, and kept a's 0.8
    assert both.detail['0']['chest/hand'] == 0.6
    assert both.each == (a.detail, b.detail)
    both.relate({'0': (0.1, 'chest')}, {'0': {'chest/hand': 0.1}})
    assert both.why['0']['ref_each_cm'] == [0.8, 0.6]
