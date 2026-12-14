"""The Unreal half of the mocap convert stage: import the Blender FBX through Interchange, read it back, compare.

    host:   result = compare(canon, measured, canon_sha256)    # every check, its maxima, passed or not
            record = with_import(convert_record, result)       # flips unreal_expectation only for its own files
    editor: run_file(Scripts/mocap_import.py, MOCAP_IMPORT_ACTION='clear', DEST=...)
            run_file(Scripts/mocap_import.py, MOCAP_IMPORT_ACTION='import', FBX=..., DEST=...)

Design: docs/specs/2026-11-16-mocap-intake-design.md section 6, "UE boundary checks" (item 4), "Scale gate
bootstrapping" and "Lifecycle". Host side is stdlib only; the editor side runs inside Unreal's Python.

What is compared, all against acclaim.forward_kinematics of the canonical take (the same reference the Blender
readback uses), so a converter error round-trips unseen here, as the design says:

    skeleton      the imported bone names and parents equal canonical's, in order; nothing added (an `Armature`
                  root), nothing dropped.
    scale         every bone's reference-pose local scale is 1 and its local translation length equals the
                  canonical rest offset's length, to TOL_CM. A bone 0 that carries the FBX Null's 100 fails here
                  even when component positions agree, because the scale then lives in the skeleton, not the
                  file, and every downstream tool (retarget, IK, physics) inherits it.
    rest          every bone's reference-pose component position and rotation, and its local rotation, equal
                  canonical rest's, to TOL_CM and TOL_DEG.
    pose          at EVERY sample of the take, every bone's component position and rotation, its local translation
                  and rotation, and its local scale (1, to TOL_SCALE) equal canonical's. Coverage is the take's
                  own sample count, never the caller's choice; a missing or extra sample fails.
    timing        the sequence holds N - 1 frame intervals, one frame lasts 1 / fps and the clip (N - 1) / fps, to
                  TOL_S: frame-index comparisons alone would pass a clip that plays at the wrong rate.
    bounds        the mesh bounds contain every rest joint and exceed them by at most the proxy's largest capsule
                  radius, per axis (the design's "rest bounds against the canonical extent"): correct joints with
                  an oversized proxy would otherwise seed a wrong ScaleBaselines height.

Every vector is checked for its length and for finite components before any reduction: a NaN is a failure, never a
value max() can skip. An editor refusal (not exactly one mesh and one sequence on one skeleton, a destination
outside /Game/MT/Mocap/<batch>/r<revision>, a bone missing from a pose) comes back as {'error': reason}; compare()
refuses it.

Not measured, and listed in the result's `scope`: compressed playback (the pose is read from raw data), root motion
and root lock, the effective Interchange options (offset scale and sample rate are left at their defaults), and
which FBX parser ran beyond the translator setting read after the import.
"""
import math
import re

try:
    import acclaim
except ImportError:                              # in the editor, which runs only the editor side
    acclaim = None

TOL_CM = 1e-2
TOL_DEG = 1e-2
TOL_SCALE = 1e-4
TOL_S = 1e-4
PROXY_PAD_CM = 4.0 + TOL_CM                      # the proxy's capsule radius clamp, 1 to 4 cm (mocap_fbx_blender)
SCHEMA = 2
DEST_PATTERN = re.compile(r'^/Game/MT/Mocap/[A-Za-z0-9_]+/r[0-9]+$')
SCOPE = ['compressed playback: poses are read from raw animation data',
         'root motion and root lock: evaluation incorporates root motion into the pose',
         'Interchange import options: offset scale and sample rate at the generic pipeline defaults, not read back',
         'parser: only the translator setting read after the import, not the translator that ran']


# --- vectors -----------------------------------------------------------------------------------------------------

def _vec(v, n):
    """v as n finite floats, or None."""
    if not isinstance(v, (list, tuple)) or len(v) != n:
        return None
    if not all(isinstance(c, (int, float)) and not isinstance(c, bool) and math.isfinite(c) for c in v):
        return None
    return [float(c) for c in v]


def _sub(a, b):
    return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]


def _norm(v):
    return math.sqrt(sum(c * c for c in v))


def _angle_deg(r_a, r_b):
    """Angle of the rotation taking r_b to r_a (3x3 row-major lists)."""
    r = [[sum(r_a[i][k] * r_b[j][k] for k in range(3)) for j in range(3)] for i in range(3)]      # r_a r_b^T
    s = math.sqrt((r[2][1] - r[1][2]) ** 2 + (r[0][2] - r[2][0]) ** 2 + (r[1][0] - r[0][1]) ** 2) / 2.0
    return math.degrees(math.atan2(s, (r[0][0] + r[1][1] + r[2][2] - 1.0) / 2.0))   # acos is ill-conditioned near 0


def _local(frame, parents):
    """{bone: (local translation, local rotation)} from a {bone: (component pos, component rot)} frame."""
    out = {}
    for name, (pos, rot) in frame.items():
        parent = parents[name]
        if parent is None:
            out[name] = (list(pos), [list(r) for r in rot])
            continue
        p_pos, p_rot = frame[parent]
        inv = acclaim.transpose([list(r) for r in p_rot])
        out[name] = (acclaim.mat_vec(inv, _sub(list(pos), list(p_pos))), acclaim.mat_mul(inv, [list(r) for r in rot]))
    return out


# --- the reference -----------------------------------------------------------------------------------------------

def rest_canon(canon):
    """The canonical take with one sample: the rest pose (root at its rest offset, every bone at rest rotation)."""
    return {'bones': canon['bones'],
            'frames': {'pelvis_t': [canon['bones'][0]['rest_offset']],
                       'local_q': {b['name']: [b['rest_rotation']] for b in canon['bones']}}}


def expected_pose(canon):
    """{'rest': {bone: (pos, rot)}, 'samples': [{bone: (pos, rot)}] for every sample}, UE component space, cm."""
    return {'rest': acclaim.forward_kinematics(rest_canon(canon), 0),
            'samples': [acclaim.forward_kinematics(canon, i) for i in range(len(canon['frames']['t_s']))]}


# --- the comparison ----------------------------------------------------------------------------------------------

class _Rows:
    """Maxima per check; a measurement that is missing or not finite is recorded in `bad`, never in a maximum."""

    def __init__(self):
        self.rows, self.bad = {}, []

    def add(self, key, value, where):
        if value is None or not math.isfinite(value):
            self.bad.append('%s: %s' % (key, where))
            return
        best = self.rows.get(key)
        if best is None or value > best[0]:
            self.rows[key] = (value, where)

    def part(self, key, tol):
        """No rows at all (nothing measurable was read) is a failure, never a maximum of zero."""
        value, where = self.rows.get(key, (None, None))
        return {'max': value, 'worst': where, 'passed': value is not None and value <= tol}


def _rot(q):
    q = _vec(q, 4)
    if q is None or abs(_norm(q) - 1.0) > 1e-3:
        return None
    return acclaim.matrix_from_quat(q)


def compare(canon, measured, canon_sha256):
    """Every check of the module docstring. `measured` is the editor action's result:
        {'fbx_sha256', 'mesh', 'sequence', 'skeleton', 'parser_setting', 'frames', 'frame_s', 'length_s',
         'bounds': {'origin', 'extent'},
         'bones': [{'name', 'parent', 'local_t', 'local_q', 'local_s', 'rest_t', 'rest_q'}],
         'samples': {str(index): {bone: {'t', 'q', 'lt', 'lq', 'ls'}}}}   (q as [w, x, y, z])"""
    if not isinstance(measured, dict) or measured.get('error'):
        return {'schema': SCHEMA, 'passed': False, 'refused': (measured or {}).get('error', 'no result from the editor')}
    n = len(canon['frames']['t_s'])
    fps = canon['fps']
    want = [(b['name'], b['parent']) for b in canon['bones']]
    got = [(b.get('name'), b.get('parent')) for b in measured.get('bones') or []]
    skeleton = {'passed': got == want, 'extra': [m for m, _ in got if m not in dict(want)],
                'missing': [m for m, _ in want if m not in dict(got)],
                'reparented': [m for m, p in got if m in dict(want) and dict(want)[m] != p]}
    result = {'schema': SCHEMA, 'canon_sha256': canon_sha256, 'fbx_sha256': measured.get('fbx_sha256'),
              'assets': {k: measured.get(k) for k in ('mesh', 'sequence', 'skeleton')},
              'parser_setting': measured.get('parser_setting'),
              'import_offset_rotation': measured.get('import_offset_rotation'), 'skeleton': skeleton, 'scope': SCOPE,
              'tolerances': {'cm': TOL_CM, 'deg': TOL_DEG, 'scale': TOL_SCALE, 's': TOL_S, 'proxy_pad_cm': PROXY_PAD_CM}}
    if not skeleton['passed']:
        result['passed'] = False
        return result

    parents = dict(want)
    expect = expected_pose(canon)
    rest_local = _local(expect['rest'], parents)
    offsets = {b['name']: b['rest_offset'] for b in canon['bones']}
    rows = _Rows()

    for m in measured['bones']:
        name = m['name']
        local_t, local_s, rest_t = _vec(m.get('local_t'), 3), _vec(m.get('local_s'), 3), _vec(m.get('rest_t'), 3)
        local_r, rest_r = _rot(m.get('local_q')), _rot(m.get('rest_q'))
        rows.add('local_scale', max(abs(c - 1.0) for c in local_s) if local_s else None, name)
        rows.add('bone_length_cm', (abs(_norm(local_t) - _norm(offsets[name])) if parents[name] is not None else 0.0)
                 if local_t else None, name)
        rows.add('rest_position_cm', _norm(_sub(rest_t, list(expect['rest'][name][0]))) if rest_t else None, name)
        rows.add('rest_angle_deg', _angle_deg(rest_r, [list(r) for r in expect['rest'][name][1]])
                 if rest_r else None, name)
        rows.add('rest_local_angle_deg', _angle_deg(local_r, rest_local[name][1]) if local_r else None, name)

    samples = measured.get('samples') if isinstance(measured.get('samples'), dict) else {}
    keys = set(samples)
    want_keys = {str(i) for i in range(n)}
    coverage = {'expected': n, 'read': len(keys & want_keys), 'missing': sorted(want_keys - keys, key=int),
                'extra': sorted(keys - want_keys)}
    for i in range(n):
        sample = samples.get(str(i))
        if not isinstance(sample, dict):
            continue
        local = _local(expect['samples'][i], parents)
        for name, _ in want:
            where = '%s @ %d' % (name, i)
            b = sample.get(name) if isinstance(sample.get(name), dict) else {}
            pos, rot = expect['samples'][i][name]
            t, r = _vec(b.get('t'), 3), _rot(b.get('q'))
            lt, lr, ls = _vec(b.get('lt'), 3), _rot(b.get('lq')), _vec(b.get('ls'), 3)
            rows.add('position_cm', _norm(_sub(t, list(pos))) if t else None, where)
            rows.add('angle_deg', _angle_deg(r, [list(x) for x in rot]) if r else None, where)
            rows.add('local_translation_cm', _norm(_sub(lt, local[name][0])) if lt else None, where)
            rows.add('local_angle_deg', _angle_deg(lr, local[name][1]) if lr else None, where)
            rows.add('local_scale_deviation', max(abs(c - 1.0) for c in ls) if ls else None, where)

    frame_s, length_s = measured.get('frame_s'), measured.get('length_s')
    timing = {'expected_intervals': n - 1, 'imported_intervals': measured.get('frames'),
              'frame_s': frame_s, 'expected_frame_s': 1.0 / fps,
              'length_s': length_s, 'expected_length_s': (n - 1) / fps}
    timing['passed'] = (measured.get('frames') == n - 1 and _vec([frame_s, length_s], 2) is not None
                        and abs(frame_s - 1.0 / fps) <= TOL_S and abs(length_s - (n - 1) / fps) <= TOL_S)

    bounds = {'passed': False}
    box = measured.get('bounds') or {}
    origin, extent = _vec(box.get('origin'), 3), _vec(box.get('extent'), 3)
    if origin and extent:
        joints = [list(p) for p, _ in expect['rest'].values()]
        lo = [min(j[k] for j in joints) for k in range(3)]
        hi = [max(j[k] for j in joints) for k in range(3)]
        m_lo = [origin[k] - extent[k] for k in range(3)]
        m_hi = [origin[k] + extent[k] for k in range(3)]
        below = [lo[k] - m_lo[k] for k in range(3)]                      # mesh margin past the lowest joint
        above = [m_hi[k] - hi[k] for k in range(3)]
        bounds = {'joint_extent_cm': [hi[k] - lo[k] for k in range(3)], 'mesh_extent_cm': [2 * e for e in extent],
                  'margin_below_cm': below, 'margin_above_cm': above,
                  'passed': all(-TOL_CM <= v <= PROXY_PAD_CM for v in below + above)}

    result.update({
        'scale': {'local_scale': rows.part('local_scale', TOL_SCALE),
                  'bone_length_cm': rows.part('bone_length_cm', TOL_CM)},
        'rest': {'position_cm': rows.part('rest_position_cm', TOL_CM), 'angle_deg': rows.part('rest_angle_deg', TOL_DEG),
                 'local_angle_deg': rows.part('rest_local_angle_deg', TOL_DEG)},
        'pose': {'position_cm': rows.part('position_cm', TOL_CM), 'angle_deg': rows.part('angle_deg', TOL_DEG),
                 'local_translation_cm': rows.part('local_translation_cm', TOL_CM),
                 'local_angle_deg': rows.part('local_angle_deg', TOL_DEG),
                 'local_scale_deviation': rows.part('local_scale_deviation', TOL_SCALE)},
        'coverage': dict(coverage, passed=coverage['read'] == n and not coverage['extra']),
        'timing': timing, 'bounds': bounds, 'non_finite': rows.bad,
    })
    for group in ('scale', 'rest', 'pose'):
        result[group]['passed'] = all(p['passed'] for p in result[group].values())
    result['passed'] = (not rows.bad and all(result[k]['passed'] for k in
                                             ('scale', 'rest', 'pose', 'coverage', 'timing', 'bounds')))
    return result


def expectation(result):
    """mocap_fbx.UNREAL_EXPECTATION's successor: 'verified' only when every check passed, else 'refuted'."""
    return {'status': 'verified' if result.get('passed') is True else 'refuted',
            'parser_setting': result.get('parser_setting'), 'scope': result.get('scope', SCOPE),
            'verified_by': 'Scripts/mocap_import.py compare(), the editor boundary check'}


def with_import(convert_record, result):
    """The convert record with the Unreal half filled in. The result must be this module's, for this record's FBX
    (the digest the editor read from the file it imported) and canonical take, at this record's sample count."""
    sha = convert_record['sha256']
    problems = []
    rot = result.get('import_offset_rotation')
    if not (isinstance(rot, list) and len(rot) == 3 and all(abs(c) <= 1e-6 for c in rot)):
        problems.append('an import turned by %s is a retarget source, not the take the record names' % (rot,))
    if result.get('schema') != SCHEMA:
        problems.append('result schema %r is not %d' % (result.get('schema'), SCHEMA))
    if result.get('fbx_sha256') != sha['fbx']:
        problems.append('the imported FBX %s is not the record\'s %s' % (result.get('fbx_sha256'), sha['fbx']))
    if result.get('canon_sha256') != sha['canonical']:
        problems.append('compared against canonical %s, not the record\'s %s'
                        % (result.get('canon_sha256'), sha['canonical']))
    if result.get('passed') is True and (result.get('coverage') or {}).get('read') != convert_record['take']['samples']:
        problems.append('a pass covering %r samples, not the take\'s %d'
                        % ((result.get('coverage') or {}).get('read'), convert_record['take']['samples']))
    if problems:
        raise ValueError('; '.join(problems))
    out = dict(convert_record)
    out['unreal_import'] = result
    out['unreal_expectation'] = dict(convert_record['unreal_expectation'], **expectation(result))
    return out


# --- editor side -------------------------------------------------------------------------------------------------

def _t(v):
    return [v.x, v.y, v.z]


def _q(q):
    return [q.w, q.x, q.y, q.z]


def _dest_problem(dest):
    if not DEST_PATTERN.match(dest or ''):
        return 'destination %r is not /Game/MT/Mocap/<batch>/r<revision>' % (dest,)
    return None


def editor_clear(unreal, dest):
    """Delete the revision folder (a call of its own: a package loaded in the same call can be kept)."""
    problem = _dest_problem(dest)
    if problem:
        return {'error': problem}
    lib = unreal.EditorAssetLibrary
    existed = lib.does_directory_exist(dest)
    if existed:
        lib.delete_directory(dest)
    return {'dest': dest, 'existed': existed, 'exists': lib.does_directory_exist(dest)}


def _sha256(path):
    import hashlib
    h = hashlib.sha256()
    with open(path, 'rb') as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def _parser_setting(unreal):
    """The FBX translator's parser setting as left after the import (SetSettings copies it to the defaults)."""
    try:
        cdo = unreal.get_default_object(unreal.InterchangeFbxTranslatorSettings)
        return 'ufbx' if cdo.get_editor_property('use_ufbx_parser') else 'fbx_sdk'
    except Exception as exc:                     # noqa: BLE001  (a missing class or property is recorded, not fatal)
        return 'unread: %s' % exc


def editor_import(unreal, fbx, dest, yaw_deg=0.0):
    """Interchange import of `fbx` into the empty revision folder `dest` (default generic pipeline), then the
    read-back of every sample. `yaw_deg` sets the pipeline's ImportOffsetRotation (the retarget source, turned to the
    bodies' facing; InterchangeGenericAssetsPipeline.cpp:1309): compare it against the take turned the same way
    (mocap_retarget.yaw_canon). The intake record accepts only an unturned import (with_import)."""
    problem = _dest_problem(dest)
    if problem:
        return {'error': problem}
    lib = unreal.EditorAssetLibrary
    if lib.does_directory_exist(dest) and lib.list_assets(dest, recursive=True):
        return {'error': 'destination %s is not empty: clear it first' % dest}
    fbx_sha256 = _sha256(fbx)
    pipeline = unreal.InterchangeGenericAssetsPipeline()
    if yaw_deg:
        pipeline.set_editor_property('import_offset_rotation', unreal.Rotator(roll=0.0, pitch=0.0, yaw=float(yaw_deg)))
    applied = pipeline.get_editor_property('import_offset_rotation')
    override = unreal.InterchangePipelineStackOverride()
    override.add_pipeline(pipeline)
    task = unreal.AssetImportTask()
    for key, value in (('filename', fbx), ('destination_path', dest), ('automated', True),
                       ('replace_existing', False), ('save', False), ('options', override)):
        task.set_editor_property(key, value)
    unreal.AssetToolsHelpers.get_asset_tools().import_asset_tasks([task])
    objs = list(task.get_objects())
    meshes = [o for o in objs if isinstance(o, unreal.SkeletalMesh)]
    seqs = [o for o in objs if isinstance(o, unreal.AnimSequence)]
    if len(meshes) != 1 or len(seqs) != 1:
        return {'error': 'import produced %s' % sorted(o.get_class().get_name() for o in objs)}
    mesh, seq = meshes[0], seqs[0]
    skeleton = mesh.get_editor_property('skeleton')
    if skeleton is None or seq.get_editor_property('skeleton') != skeleton:
        return {'error': 'the mesh and the sequence are not on one skeleton'}

    ape, space = unreal.AnimPoseExtensions, unreal.AnimPoseSpaces
    ref = ape.get_reference_pose(skeleton)
    names = [str(x) for x in ape.get_bone_names(ref)]
    bones = []
    for name in names:
        parent = str(mesh.get_bone_parent(name))
        local = ape.get_ref_bone_pose(ref, name, space.LOCAL)
        world = ape.get_ref_bone_pose(ref, name, space.WORLD)
        bones.append({'name': name, 'parent': None if parent in ('None', '') else parent,
                      'local_t': _t(local.translation), 'local_q': _q(local.rotation), 'local_s': _t(local.scale3d),
                      'rest_t': _t(world.translation), 'rest_q': _q(world.rotation)})
    anim = unreal.AnimationLibrary
    frames = anim.get_num_frames(seq)
    options = unreal.AnimPoseEvaluationOptions()
    samples = {}
    for i in range(frames + 1):                  # get_num_frames counts intervals: frames + 1 keys
        pose = ape.get_anim_pose_at_frame(seq, i, options)
        posed = {str(x) for x in ape.get_bone_names(pose)}
        if not set(names) <= posed:
            return {'error': 'frame %d lacks bones %s' % (i, sorted(set(names) - posed))}
        samples[str(i)] = {}
        for name in names:
            w = ape.get_bone_pose(pose, name, space.WORLD)
            lo = ape.get_bone_pose(pose, name, space.LOCAL)
            samples[str(i)][name] = {'t': _t(w.translation), 'q': _q(w.rotation), 'lt': _t(lo.translation),
                                     'lq': _q(lo.rotation), 'ls': _t(lo.scale3d)}
    b = mesh.get_bounds()
    return {'fbx_sha256': fbx_sha256, 'parser_setting': _parser_setting(unreal),
            'import_offset_rotation': [applied.roll, applied.pitch, applied.yaw],
            'mesh': mesh.get_path_name(), 'sequence': seq.get_path_name(), 'skeleton': skeleton.get_path_name(),
            'frames': frames, 'frame_s': anim.get_time_at_frame(seq, 1), 'length_s': anim.get_sequence_length(seq),
            'bounds': {'origin': _t(b.origin), 'extent': _t(b.box_extent)}, 'bones': bones, 'samples': samples}


if 'MOCAP_IMPORT_ACTION' in globals():          # run_file(path, MOCAP_IMPORT_ACTION=..., ...)
    import unreal                                # noqa: E402  (editor only)
    _g = globals()
    MT_RESULT = (editor_clear(unreal, _g['DEST']) if _g['MOCAP_IMPORT_ACTION'] == 'clear'
                 else editor_import(unreal, _g['FBX'], _g['DEST'], _g.get('YAW_DEG', 0.0)))
