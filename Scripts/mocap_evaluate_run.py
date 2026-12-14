"""The evaluate stage's editor reads and host assembly (issue #44; design sections 5 and 8). Needs the editor for the
reads; the decisions are mocap_evaluate's and the vendor brief mocap_feedback's.

    editor: run_file(Scripts/mocap_evaluate_run.py, MOCAP_EVAL_ACTION='landmarks', MESH=..., FEET={...})
            run_file(Scripts/mocap_evaluate_run.py, MOCAP_EVAL_ACTION='posed', MESH=..., SEQUENCE=..., BONES=[...],
                     FRAMES=[...])
    host:   source_take(canon, ...), body_take(sampled, ...), source_landmarks(canon), inject_slide(...)

Landmarks (design section 5): per foot, the heel is the lowest LOD0 vertex dominantly skinned to the foot bone behind
the ankle, the ball the lowest vertex dominantly skinned to the ball bone, or, on a body with no ball bone, the
lowest one dominantly skinned to the foot bone in front of the ankle; each in its bone's local frame, so it moves
with the animated bone. The bodies face +Y (measured, #43), which is what front and behind mean here.

Sampler parity (design section 8): the AnimPose sampler that reads every frame is compared, on chosen frames, with a
skeletal mesh component posed at that time in the editor world and read back through mt_drive.bone_transform.
"""
import copy
import math

try:
    import acclaim
    import mocap_evaluate as ev
    import mocap_import
except ImportError:                              # in the editor, which runs only the editor side
    acclaim = ev = mocap_import = None

DOMINANT = 0.5          # a vertex belongs to a bone when that bone carries at least this much of its weight
FORWARD = 1             # the bodies' forward axis in component space (+Y)
SOURCE_FEET = {'l': ('lfoot', 'ltoes'), 'r': ('rfoot', 'rtoes')}


# --- host side ---------------------------------------------------------------------------------------------------

def _q(rot):
    return acclaim.quat_from_matrix([list(r) for r in rot])


def source_landmarks(canon):
    """The source's heel and ball (design section 8: 'landmark approximation stated'). CMU has no mesh, so the heel
    is the point straight below the ankle and the ball the point straight below the toes joint, each at the rest
    pose's ground (the lowest rest joint, the hips lifted to standing), in its bone's frame so it moves with it."""
    rest = acclaim.forward_kinematics(mocap_import.rest_canon(canon), 0)
    ground = min(p[2] for p, _ in rest.values())
    out = {'mesh_sha256': None, 'approximation': 'below the ankle and the toes joint, at the rest ground'}
    for side, (foot, toes) in SOURCE_FEET.items():
        entry = {'foot_bone': foot, 'ball_bone': toes}
        for name, bone in (('heel', foot), ('ball', toes)):
            p, r = rest[bone]
            entry[name] = acclaim.mat_vec(acclaim.transpose([list(x) for x in r]), [0.0, 0.0, ground - p[2]])
        out[side] = entry
    return out


def _take(canon, subject, role, clip, frames_bones):
    sf = canon['frames']['source_frame']
    fps = canon['fps']
    return {'body': subject, 'clip': clip, 'role': role, 'fps': fps, 'fps_source': fps,
            'source_frame_first': sf[0], 'source_frame_last': sf[-1], 'ground': {'kind': 'flat', 'z_cm': 0.0},
            'samples': [{'t_s': (sf[k] - sf[0]) / fps, 'source_frame': sf[k], 'target_frame': k, 'bones': bones}
                        for k, bones in frames_bones]}


def source_take(canon, clip):
    """The canonical take as the source subject: its foot and toe joints at every sample, ground z = 0."""
    bones = [b for pair in SOURCE_FEET.values() for b in pair]
    rows = []
    for k in range(len(canon['frames']['source_frame'])):
        fk = acclaim.forward_kinematics(canon, k)
        rows.append((k, {b: {'t': list(fk[b][0]), 'q': _q(fk[b][1])} for b in bones}))
    return ev.attach_landmarks(_take(canon, 'source', 'source', clip, rows), source_landmarks(canon))


def body_take(canon, body, clip, sampled, landmarks, parity, checks):
    """A baked body clip as an evaluation subject: `sampled` {frame: {bone: {'t', 'q'}}} from the AnimPose sampler
    (frame k is source sample k: the bake keeps the take's rate), `landmarks` the body's (editor_landmarks), parity
    pairs and checks as mocap_evaluate.measure_take reads them."""
    rows = [(int(f), bones) for f, bones in sorted(sampled.items(), key=lambda kv: int(kv[0]))]
    take = ev.attach_landmarks(_take(canon, body, 'body', clip, rows), landmarks)
    take['parity'] = parity
    take['checks'] = checks
    return take


def parity_pairs(canon, sampled, posed, landmarks):
    """[{'source_frame', 'foot', 'landmark', 'sampled', 'posed'}]: each landmark at each posed frame, placed once from
    the sampler's bones and once from the posed component's."""
    sf = canon['frames']['source_frame']
    out = []
    for f, bones in posed.items():
        a = ev.attach_landmarks(_take(canon, 'x', 'body', None, [(int(f), sampled[f])]), landmarks)['samples'][0]
        b = ev.attach_landmarks(_take(canon, 'x', 'body', None, [(int(f), bones)]), landmarks)['samples'][0]
        for foot in ('l', 'r'):
            for lm in ('heel', 'ball'):
                pa, pb = a['landmarks'][foot][lm], b['landmarks'][foot][lm]
                out.append({'source_frame': sf[int(f)], 'foot': foot, 'landmark': lm,
                            'sampled': pa.get('position'), 'posed': pb.get('position')})
    return out


def row_problem(row, sequence, canon_sha):
    """Why a retarget row cannot vouch for this evaluation, or None: its checks pass to the evaluation only for the
    bake it made (its baked path) from this take (the canonical digest its turned import was compared against)."""
    if row.get('baked') != sequence:
        return 'the retarget row is for %s, not %s' % (row.get('baked'), sequence)
    got = (row.get('source_import') or {}).get('canon_sha256')
    if got != canon_sha:
        return 'the retarget row compared canonical %s, not this take %s' % (got, canon_sha)
    return None


def stale_pose(sampled, posed, moved_cm=1.0):
    """Why the posed probe may not have been re-evaluated, or None: wherever the sampler's bones move more than
    moved_cm between two posed frames, the posed ones must move too (a probe left at one pose would otherwise read
    the same pose at every frame and still agree with the sampler wherever the take holds still)."""
    frames = sorted(posed, key=int)
    for a, b in zip(frames, frames[1:]):
        for bone in posed[a]:
            if math.dist(sampled[a][bone]['t'], sampled[b][bone]['t']) > moved_cm and \
                    math.dist(posed[a][bone]['t'], posed[b][bone]['t']) < 1e-6:
                return '%s did not move between frames %s and %s on the posed mesh' % (bone, a, b)
    return None


def read_posed(ops, script, mesh, seq, bones, frames, sampled, body, sleep=None):
    """{frame (str): bones} read off the PIE posed probe, each frame set then read a second later; a read that has
    not caught up with the frame just set (stale_pose against the previous frame's read) is read again, up to
    POSED_READS times, and the last read is kept for stale_pose to judge: a probe that never moves still fails."""
    import time
    sleep = sleep or time.sleep
    posed, prev = {}, None
    for f in frames:
        ops.run_file(script, MOCAP_EVAL_ACTION='posed_set', MESH=mesh, SEQUENCE=seq, FRAME=f, PIE=True)
        for _ in range(POSED_READS):
            sleep(1.0)        # PIE ticks the probe between the two calls
            got = ops.run_file(script, MOCAP_EVAL_ACTION='posed_read', BONES=bones, PIE=True)
            if got.get('error'):
                raise RuntimeError('%s parity: %s' % (body, got['error']))
            if prev is None or stale_pose(sampled, {prev[0]: prev[1], str(f): got['bones']}) is None:
                break
        posed[str(f)] = got['bones']
        prev = (str(f), got['bones'])
    return posed


def time_state_note(ops):
    """The engine's time state as text for an error message (URenderSessionTools::GetEngineTimeState: a custom time
    step left installed by a render, the fixed time step, the delta and current time, #78). Never raises, so it
    cannot hide the error it annotates; says so when the binary predates the probe or the read fails."""
    try:
        got = ops.py("RS = unreal.RenderSessionTools\n"
                     "__import__('json').loads(RS.get_engine_time_state()) if hasattr(RS, 'get_engine_time_state') "
                     "else None", timeout=60)
    except Exception as e:
        return 'engine time state unreadable: %r' % (e,)
    return 'engine time state: %s' % (got if got is not None else 'not available (binary predates the probe)')


def inject_slide(canon, window, cm, axis=0):
    """The take with a slide injected (the proven-OFF): over source frames `window`, the whole body is moved `cm`
    along `axis`, ramped from 0 at the window's first frame to `cm` at its last and held after it, so a foot planted
    through the window slides `cm` and every other window is unchanged within itself."""
    out = copy.deepcopy(canon)
    a, b = window
    for k, sf in enumerate(out['frames']['source_frame']):
        u = 0.0 if sf <= a else 1.0 if sf >= b else (sf - a) / float(b - a)
        out['frames']['pelvis_t'][k][axis] += cm * u
    return out


# --- editor side -------------------------------------------------------------------------------------------------

def _lowest(points):
    return min(points, key=lambda p: p[2]) if points else None


def editor_landmarks(unreal, mesh_path, feet):
    """feet: {'l': {'foot_bone', 'ball_bone' or None}, 'r': ...}. Returns {'l': {'foot_bone', 'ball_bone', 'heel',
    'ball'}, ...} in bone-local cm, plus the vertex counts each came from."""
    mesh = unreal.load_asset(mesh_path)
    if mesh is None:
        return {'error': 'mesh %s does not load' % mesh_path}
    dm = unreal.DynamicMesh()
    unreal.GeometryScript_AssetUtils.copy_mesh_from_skeletal_mesh(
        mesh, dm, unreal.GeometryScriptCopyMeshFromAssetOptions(), unreal.GeometryScriptMeshReadLOD())
    bones = unreal.GeometryScript_BoneWeights.get_all_bones_info(dm)[1]
    names = {b.index: str(b.name) for b in bones}
    xf = {str(b.name): b.world_transform for b in bones}
    vlist = unreal.GeometryScript_MeshQueries.get_all_vertex_positions(dm, False)[1]
    positions = unreal.GeometryScript_List.convert_vector_list_to_array(vlist)
    wanted = {b for f in feet.values() for b in (f['foot_bone'], f.get('ball_bone')) if b}
    owned = {b: [] for b in wanted}
    for vid in range(len(positions)):
        weights, valid = unreal.GeometryScript_BoneWeights.get_vertex_bone_weights(dm, vid)[1:3]
        if not valid:
            continue
        for w in weights:
            b = names.get(w.bone_index)
            if b in owned and w.weight >= DOMINANT:
                p = positions[vid]
                owned[b].append([p.x, p.y, p.z])
    out = {}
    for side, f in feet.items():
        foot = f['foot_bone']
        if foot not in xf:
            return {'error': 'no bone %s on %s' % (foot, mesh_path)}
        ankle = xf[foot].translation
        behind = [p for p in owned[foot] if p[FORWARD] < [ankle.x, ankle.y, ankle.z][FORWARD]]
        ahead = [p for p in owned[foot] if p[FORWARD] > [ankle.x, ankle.y, ankle.z][FORWARD]]
        ball_bone = f.get('ball_bone')
        heel = _lowest(behind)
        ball = _lowest(owned[ball_bone]) if ball_bone else _lowest(ahead)
        if heel is None or ball is None:
            return {'error': '%s foot: no %s vertices' % (side, 'heel' if heel is None else 'ball')}
        local = lambda bone, p: _to_local(xf[bone], p)
        out[side] = {'foot_bone': foot, 'ball_bone': ball_bone, 'heel': local(foot, heel),
                     'ball': local(ball_bone or foot, ball), 'heel_cs': heel, 'ball_cs': ball,
                     'vertices': {'foot': len(owned[foot]), 'ball': len(owned[ball_bone]) if ball_bone else None}}
    return {'mesh': mesh.get_path_name(), 'feet': out}


def _to_local(transform, p):
    t, q = transform.translation, transform.rotation
    d = [p[0] - t.x, p[1] - t.y, p[2] - t.z]
    return _rotate([q.w, -q.x, -q.y, -q.z], d)


def _rotate(q, v):
    w, x, y, z = q
    cx, cy, cz = y * v[2] - z * v[1], z * v[0] - x * v[2], x * v[1] - y * v[0]
    ccx, ccy, ccz = y * cz - z * cy, z * cx - x * cz, x * cy - y * cx
    return [v[0] + 2 * (w * cx + ccx), v[1] + 2 * (w * cy + ccy), v[2] + 2 * (w * cz + ccz)]


PROBE = 'MT_ParityProbe'


def _probe(unreal, pie=False):
    sub = unreal.get_editor_subsystem(unreal.EditorActorSubsystem)
    if pie:
        world = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_game_world()
        actors = unreal.GameplayStatics.get_all_actors_of_class(world, unreal.SkeletalMeshActor) if world else []
    else:
        actors = sub.get_all_level_actors()
    return sub, [a for a in actors if a.get_actor_label() == PROBE]


def editor_posed_set(unreal, mesh_path, sequence, frame, pie=False):
    """Put a skeletal mesh component, at the origin and unrotated, at the frame's time, stopped. The pose is
    evaluated on a LATER tick (no Python call ticks a component, and the unattended editor world does not tick at
    all), so the probe is spawned in the editor level, PIE copies it, the copy is set here with pie=True and read by
    editor_posed_read in a later call. It always ticks its pose: an unrendered mesh skips its animation update."""
    sub, found = _probe(unreal, pie)
    if pie and not found:
        return {'error': 'no parity probe in the PIE world'}
    actor = found[0] if found else sub.spawn_actor_from_class(unreal.SkeletalMeshActor, unreal.Vector(0, 0, 0),
                                                              unreal.Rotator(0, 0, 0))
    if not pie:
        actor.set_actor_label(PROBE)
    seq = unreal.load_asset(sequence)
    comp = actor.skeletal_mesh_component
    if comp.get_skeletal_mesh_asset() is None or comp.get_skeletal_mesh_asset().get_path_name() != \
            unreal.load_asset(mesh_path).get_path_name():
        comp.set_skeletal_mesh_asset(unreal.load_asset(mesh_path))
    comp.set_editor_property('visibility_based_anim_tick_option',
                             unreal.VisibilityBasedAnimTickOption.ALWAYS_TICK_POSE_AND_REFRESH_BONES)
    comp.set_update_animation_in_editor(True)
    comp.set_animation_mode(unreal.AnimationMode.ANIMATION_SINGLE_NODE)
    comp.set_animation(seq)
    t = unreal.AnimationLibrary.get_time_at_frame(seq, int(frame))
    comp.stop()
    comp.set_position(t, False)
    return {'frame': frame, 't_s': t}


def editor_posed_read(unreal, bones, destroy=False, pie=False):
    """The probe's bones in component space, through mt_drive.bone_transform (a same-named socket is undone)."""
    import importlib
    mt = importlib.import_module('mt_drive')
    sub, found = _probe(unreal, pie)
    if not found:
        return {'error': 'no parity probe in the %s' % ('PIE world' if pie else 'level')}
    comp = found[0].skeletal_mesh_component
    out = {'position_s': comp.get_position(), 'bones': {}}
    for b in bones:
        tm = mt.bone_transform(comp, b, unreal.RelativeTransformSpace.RTS_COMPONENT)
        out['bones'][b] = {'t': [tm.translation.x, tm.translation.y, tm.translation.z],
                           'q': [tm.rotation.w, tm.rotation.x, tm.rotation.y, tm.rotation.z]}
    if destroy:
        for a in found:
            sub.destroy_actor(a)
        # the probe dirtied whatever level was open; when that is the editor's untitled temp level (nothing anyone
        # can save), a fresh blank one replaces it, so `mt.py editor stop` does not refuse on it
        world = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_editor_world()
        if world and world.get_path_name().startswith('/Temp/'):
            unreal.EditorLoadingAndSavingUtils.new_blank_map(False)
    return out


# --- the run (host, driving the editor) ----------------------------------------------------------------------------

PARITY_FRAMES = 4       # posed-component frames per body, spread over the take
# reads of the posed probe per frame, a second apart, before a read that still shows the last frame's pose is kept for
# stale_pose to judge: round 19 (r47, 07_01) Aurora's probe read frame 0's pose at frame 105 one second after the set,
# with the editor ticking at 9.5 fps (delta_time 0.105 s); the retarget had passed and the sampler moved
POSED_READS = 5


def _sha_file(path):
    import hashlib
    with open(path, 'rb') as fh:
        return hashlib.sha256(fh.read()).hexdigest()


def _evidence(root, rel, src_path):
    """Copy a run file into the revision-scoped evidence tree; return its {path, sha256} reference."""
    import os
    import shutil
    dst = os.path.join(root, rel)
    os.makedirs(os.path.dirname(dst), exist_ok=True)
    shutil.copyfile(src_path, dst)
    return {'path': rel.replace('\\', '/'), 'sha256': _sha_file(dst)}


def run(args):
    """Evaluate the take on the source and every body baked by mocap_retarget_run; write the record (and, on a
    rejection, the vendor brief) under args.out. Returns the record."""
    import json
    import os
    import time
    import dyn_hero
    import editor_ops
    import mocap_feedback
    here = os.path.dirname(os.path.abspath(__file__))
    me = os.path.join(here, 'mocap_evaluate_run.py').replace('\\', '/')
    rt = os.path.join(here, 'mocap_retarget.py').replace('\\', '/')
    with open(args.canon, encoding='utf-8') as fh:
        canon = json.load(fh)
    with open(args.labels, encoding='utf-8') as fh:
        labels = json.load(fh)
    with open(args.bands, encoding='utf-8') as fh:
        bands = json.load(fh)
    clip, batch, rev = labels['clip'], args.batch, args.revision
    scope = '%s/r%d' % (batch, rev)
    evidence_root = os.path.join(args.out, 'evidence')
    sf = canon['frames']['source_frame']
    n = len(sf)
    import mocap_fbx
    canon_sha = mocap_fbx.sha256_bytes(mocap_fbx.canonical_bytes(canon))      # the take as delivered, not injected
    if args.inject_slide:
        canon = inject_slide(canon, args.inject_slide[:2], args.inject_slide[2])
    ops = editor_ops.shared()
    bodies, slide_scale = {}, {}
    for body in args.bodies:
        h = dyn_hero.resolve(body)
        roles = h['profile']['roles']
        feet = {s: {'foot_bone': roles['foot_' + s], 'ball_bone': roles.get('ball_' + s)} for s in 'lr'}
        lm = ops.run_file(me, timeout=900, MOCAP_EVAL_ACTION='landmarks', MESH=h['mesh'], FEET=feet)
        if lm.get('error'):
            raise RuntimeError('%s landmarks: %s' % (body, lm['error']))
        landmarks = dict(lm['feet'], mesh_sha256=_sha_file(os.path.join(
            os.path.dirname(here), 'Content', h['mesh'][len('/Game/'):] + '.uasset')))
        seq = '%s/%s/%s_%s_Anim' % ('/Game/MT/Mocap/' + scope, h['short'], h['short'], clip)
        bones = sorted({b for f in feet.values() for b in f.values() if b})
        sampled = ops.run_file(rt, timeout=1800, MOCAP_RETARGET_ACTION='sample', SEQUENCE=seq, BONES=bones,
                               FRAMES=list(range(n)))
        if sampled.get('error'):
            raise RuntimeError('%s sample: %s' % (body, sampled['error']))
        if sampled.get('frames') != n - 1:
            raise RuntimeError('%s: %s has %s frame intervals, the take %d: not this take\'s bake'
                               % (body, seq, sampled.get('frames'), n - 1))
        frames = sorted({round(k * (n - 1) / (PARITY_FRAMES - 1)) for k in range(PARITY_FRAMES)})
        ops.run_file(me, MOCAP_EVAL_ACTION='posed_set', MESH=h['mesh'], SEQUENCE=seq, FRAME=frames[0])
        posed = {}
        ops.start_pie()
        try:
            posed = read_posed(ops, me, h['mesh'], seq, bones, frames, sampled['samples'], body)
        finally:
            ops.stop_pie()
            ops.run_file(me, MOCAP_EVAL_ACTION='posed_read', BONES=bones, DESTROY=True)
        row_path = os.path.join(args.retarget_rows, '%s_r%d_%s.json' % (batch, rev, body))
        with open(row_path, encoding='utf-8') as fh:
            row = json.load(fh)
        problem = row_problem(row, seq, canon_sha)
        if problem:
            raise RuntimeError('%s: %s' % (body, problem))
        stale = stale_pose(sampled['samples'], posed)
        if stale:
            raise RuntimeError('%s parity: %s (%s)' % (body, stale, time_state_note(ops)))
        # the slide band scales with the body's stride: its legs' ratio (round 19: the goals and the travel scale by
        # it); a row from before then has only the pelvis heights', which it scaled by; an older one is unscaled
        scale_of = row.get('leg_ratio', row.get('pelvis_height_ratio'))
        if scale_of is not None:
            slide_scale[body] = scale_of
        ref = _evidence(evidence_root, '%s/retarget_%s.json' % (scope, body), row_path)
        checks = {'boundary': {'passed': row['source_import']['passed'] is True, 'evidence': [ref]},
                  'static_bake': {'passed': not row['bake']['problems'], 'evidence': [ref]},
                  'target_pose': {'passed': row['motion']['passed'] is True, 'evidence': [ref]}}
        bodies[body] = body_take(canon, body, clip, sampled['samples'], landmarks,
                                 parity_pairs(canon, sampled['samples'], posed, landmarks), checks)
    record = ev.evaluate_clip(source_take(canon, clip), bodies, labels, bands, required_bodies=list(args.bodies),
                              batch=batch, revision=rev, invocation_id=args.invocation,
                              declared_source_frames=[sf[0], sf[-1]], slide_scale=slide_scale)
    os.makedirs(args.out, exist_ok=True)
    name = '%s_r%d_%s_%s.json' % (batch, rev, clip, args.invocation)     # one record per run, never overwritten
    with open(os.path.join(args.out, name), 'w', encoding='utf-8') as fh:
        json.dump(record, fh, indent=1, sort_keys=True, default=str)
    if 'rejected' in (record.get('decisions') or {}).values():
        try:
            brief = mocap_feedback.feedback([record])
            mocap_feedback.write_feedback(brief, feedback_root=os.path.join(args.out, 'feedback', args.invocation))
            record['_brief'] = 'written'
        except Exception as exc:          # noqa: BLE001 - reported with the record, never hidden
            record['_brief'] = 'not written: %s: %s' % (type(exc).__name__, exc)
    return record


def main(argv=None):
    import time
    import argparse
    import os
    here = os.path.dirname(os.path.abspath(__file__))
    saved = os.path.join(os.path.dirname(here), 'Saved', 'MotionTerminalTests', 'mocap')
    tests = os.path.join(os.path.dirname(here), 'Plugins', 'MotionTerminal', 'Tests', 'Mocap')
    p = argparse.ArgumentParser(description='Evaluate a retargeted mocap take on labelled foot contacts.')
    p.add_argument('--canon', required=True)
    p.add_argument('--labels', default=os.path.join(tests, 'labels', 'cmu07', '07_01.json'))
    p.add_argument('--bands', default=os.path.join(tests, 'thresholds.json'))
    p.add_argument('--bodies', nargs='+', default=None,
                   help='the bodies to evaluate (default: the batch config\'s "bodies", mocap_cast)')
    p.add_argument('--batch', default='cmu07')
    p.add_argument('--revision', type=int, default=1)
    p.add_argument('--retarget-rows', default=os.path.join(saved, 'retarget'))
    p.add_argument('--inject-slide', nargs=3, type=float, metavar=('FIRST', 'LAST', 'CM'),
                   help='the proven-OFF: slide the take CM over source frames FIRST..LAST (source subject only)')
    p.add_argument('--invocation', default=time.strftime('run-%Y%m%d-%H%M%S'))
    p.add_argument('--out', default=os.path.join(saved, 'evaluate'))
    args = p.parse_args(argv)
    import mocap_cast
    args.bodies = mocap_cast.resolve(args.bodies, args.batch)
    record = run(args)
    print(record.get('decisions'), record['sign_off'],
          record.get('_brief'))
    return 0


if __name__ == '__main__' and 'MOCAP_EVAL_ACTION' not in globals():
    import sys
    sys.exit(main())


if 'MOCAP_EVAL_ACTION' in globals():            # run_file(path, MOCAP_EVAL_ACTION=..., ...)
    import os
    import sys
    import unreal                                # noqa: E402  (editor only)
    _scripts = os.path.join(unreal.Paths.project_dir(), 'Scripts')
    if _scripts not in sys.path:
        sys.path.insert(0, _scripts)
    _g = globals()
    MT_RESULT = {'landmarks': lambda: editor_landmarks(unreal, _g['MESH'], _g['FEET']),
                 'posed_set': lambda: editor_posed_set(unreal, _g['MESH'], _g['SEQUENCE'], _g['FRAME'],
                                                       _g.get('PIE', False)),
                 'posed_read': lambda: editor_posed_read(unreal, _g['BONES'], _g.get('DESTROY', False),
                                                         _g.get('PIE', False)),
                 }[_g['MOCAP_EVAL_ACTION']]()
