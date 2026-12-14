"""Stage 2 of the body-mocap intake, the Blender half of convert: canonical tracks -> FBX, read back in Blender.

    exe    = find_blender()                            # MT_BLENDER, else `blender` on PATH; None when absent
    info   = blender_version(exe)                      # {'version': '5.2.4', 'label': '5.2.4 LTS', 'build_hash'}
    record = export_fbx(canon, out_fbx)                # FBX + proxy mesh, Blender readback, the record (below)
    keyed  = key_inputs(canon, info)                   # what decides the result, for a later convert stage's key

Design: docs/specs/2026-11-16-mocap-intake-design.md, sections 4 (hosts), 5 (canonical tracks, the Blender hop),
6 (convert and import) and 10 (Blender rows are skipped without Blender; a skip is "not run", never green). Host
Python, stdlib only. Blender runs headless, `--background --factory-startup --python-exit-code 1`, the script
Scripts/blender/mocap_fbx_blender.py, which builds the armature and proxy, keys the take, exports, reimports into an
empty scene and compares. Unreal's import of the file is the other half of convert and is not done here.

Every refusal raises FbxError. `reason` names it; `state` is 'not_run' when no Blender was found (the spec's skip),
'unsupported' for a take outside this slice (an fps that is not a whole number, samples off the k / fps grid), and
'refused' for everything else: non-finite numbers, a malformed take, a Blender that is not the pinned version or that
exits non-zero, or a readback outside tolerance. An output folder that cannot be written raises OSError, an
infrastructure fault rather than a refusal (as in Scripts/mocap_receive.py).

The canonical -> Blender matrix (MAPPING, keyed). Canonical is Unreal's frame: left-handed, +X forward, +Y right,
+Z up, cm. Blender is right-handed, +Z up, and its scene is set to centimetres (metric, scale_length 0.01, so one
Blender unit is 1 cm). Derivation:

    Keep up as up and forward as forward: canonical +Z -> Blender +Z, canonical +X -> Blender +X.
    Right then has to flip sign. A subject facing +X with +Z up has its right side at forward x up = (1,0,0) x
    (0,0,1) = (0,-1,0) in a right-handed frame, but at up x forward = (0,1,0) in a left-handed one (Unreal's +Y is
    right). So canonical +Y (right) -> Blender -Y (right). The same physical side, described in the other
    handedness: this is a change of description, not a mirror of the body.
    Units: none to convert, both sides count in cm.

        M = S = [[1, 0, 0], [0, -1, 0], [0, 0, 1]],   det M = -1 (the handedness change)

    Mapping version 1 kept Blender in metres (M = 0.01 S). Unreal then imported the FBX Null `Armature`'s scale of
    100 as a scale on the root bone with every bone below it in metres: component positions within 7e-5 cm, the skeleton
    scaled (measured 2026-11-17, Scripts/mocap_import.py). A centimetre scene removes the 100 at its source.

    Positions: p_blender = M p_canonical. Rotations: R_blender = S R_canonical S^-1, a proper rotation because S
    appears twice; as quaternions [w, x, y, z] -> [w, -x, y, -z] (a reflection through the XZ plane keeps the
    component along Y of a rotation axis and flips the other two, with the angle's sign flipped by det S = -1).
    Blender's own "front" convention (characters facing -Y) is deliberately not used: the subject faces +X in
    Blender, as it does in canonical.

The FBX settings (FBX_EXPORT_SETTINGS, keyed), checked against Blender 5.2.4's io_scene_fbx/export_fbx_bin.py:

    axis_forward 'Y', axis_up 'Z'    Blender's own axes: RIGHT_HAND_AXES[('Z', 'Y')] in fbx_utils.py, so the global
                                     axis matrix is the identity and no node gets an axis rotation. The header then
                                     says Up +Z, Front -Y, Coord +X (UpAxis 2/+1, FrontAxis 1/-1, CoordAxis 0/+1).
    apply_unit_scale True, global_scale 1.0, apply_scale_options 'FBX_SCALE_NONE', scene metric at scale_length 0.01
                                     save_single (export_fbx_bin.py, "unit_scale = units_blender_to_fbx_factor",
                                     fbx_utils.py: 100 * scale_length = 1.0) puts a factor of 1 into the global
                                     matrix and writes UnitScaleFactor 1.0 (the file declares cm). So the Null node
                                     `Armature` carries scale 1 and every bone's local translation is in cm; the
                                     proxy, written unparented ("parented_to_armature"), gets the same identity.
                                     FBX_SCALE_ALL in a metre scene would instead write a file in metres
                                     (UnitScaleFactor 100), leaving the conversion to the importer.
    bake_anim True, bake_anim_simplify_factor 0.0, bake_anim_step 1.0, force start/end keying, no NLA strips, only
    the active action                one key per sample at frame k = sample k (time k / fps), nothing simplified.
    add_leaf_bones False             no extra '_end' bones; the skeleton is the canonical bones exactly.
    primary/secondary bone axis Y/X  no bone correction matrix: bone transforms are written as Blender holds them.
    use_selection, object_types {ARMATURE, MESH}
                                     the armature and the proxy only.
    The CreationTimeStamp is written from FIXED_CREATION_TIME, so the bytes depend on the take and settings only.

The readback (the Blender script's header has the full list) reimports with the importer forced to read the file as
Blender-native axes and compares every bone's local translation and rotation and every bone's world position and
rotation, on the readback frames, plus the rest pose, against canonical mapped through MAPPING: TOLERANCES are
1e-2 cm, and 1e-2 degrees, the angle that moves a point 57 cm away by 1e-2 cm, so at body scale the two bound the
same error, and 1e-4 on each bone's world scale (float32 round-off measured about 1e-6). It catches the Blender
hop only: a converter error round-trips faithfully.

Unreal (UNREAL_EXPECTATION). Each record leaves here 'unverified': the editor boundary check (item 4 of the design's
section 6, Scripts/mocap_import.py) imports that file and flips it with with_import() only on a pass. Measured
2026-11-17 on CMU 07_01 (Plugins/MotionTerminal/Tests/Mocap/import_evidence_07_01.json): the FBX SDK parser ran,
the Null node `Armature` was dropped, and at all 316 samples component and local transforms equalled canonical
to 1e-4 cm and 1e-4 degrees, with timing and mesh bounds as expected; the
mapping-1 metre scene had put the Null's scale of 100 on the root bone, hence mapping 2. What follows was read from
the 5.9 engine source before that run: Interchange's FBX SDK path (Engine/Plugins/Interchange/Runtime/Source/
Parsers/Fbx/Private/FbxConvert.cpp, ConvertScene), with Force Front X Axis off, converts the scene only when the
file's axis system differs from Z up, front -ParityOdd (-Y), right-handed (the SDK's MayaZUp), which is what this
header declares, and converts units only when the file is not cm, which it declares; FbxConvert.h ConvertPos then
maps (x, y, z) -> (x, -y, z). In world terms the file holds p_blender = S p_canonical, so Unreal should read
S S p_canonical = p_canonical: canonical comes back unchanged, the subject facing +X. The ufbx path
(Ufbx/UfbxParser.cpp) targets left-handed Z up with a Y mirror, expected to agree. Not known: which parser a 5.9
import uses; what happens to the Null node `Armature` and its scale of 100 (dropped with the scale folded into the
bones, kept as an extra root bone, or a scaled root); how per-bone rotations are converted. None of this is claimed.

The guarantee is at the samples: the FBX holds XYZ Euler keys, every check reads whole frames, and nothing measures
an importer's interpolation between keys.

Files. export_fbx writes, next to `out_fbx`: `<stem>.job.json` (the input to Blender), `<stem>.readback.json`
(Blender's comparison, kept also when it fails, as evidence) and the FBX, first as `<stem>.partial.fbx`, moved to
`out_fbx` only after the readback passed; a failure leaves no FBX at `out_fbx` from this run.
"""
import hashlib
import json
import math
import os
import re
import shutil
import sys

import acclaim
import quiet_subprocess

SCHEMA = 1
ENV = 'MT_BLENDER'
SUPPORTED_BLENDER = ('5.2',)       # major.minor whose bpy and io_scene_fbx names this module was checked against
BLENDER_TIMEOUT_S = 1800
FIXED_CREATION_TIME = '1970-01-01T00:00:00'
SCRIPT = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'blender', 'mocap_fbx_blender.py')

MAPPING = {
    'id': 'canonical_cm_left_to_blender_cm_right', 'version': 2,
    'from': {'handedness': 'left', 'up': '+Z', 'forward': '+X', 'right': '+Y', 'units': 'cm'},
    'to': {'handedness': 'right', 'up': '+Z', 'forward': '+X', 'right': '-Y', 'units': 'cm'},
    'blender_scene': {'system': 'METRIC', 'scale_length': 0.01},      # one Blender unit = 1 cm
    'matrix': [[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, 1.0]],
    'scale': 1.0,
    'sign': [[1, 0, 0], [0, -1, 0], [0, 0, 1]],
    'det': -1.0,
    'positions': 'p_blender = M p_canonical',
    'rotations': 'R_blender = S R_canonical S^-1',
    'quaternions': '[w, x, y, z] -> [w, -x, y, -z]',
}

FBX_EXPORT_SETTINGS = {
    'check_existing': False, 'use_selection': True, 'use_visible': False, 'use_active_collection': False,
    'object_types': ['ARMATURE', 'MESH'],
    'global_scale': 1.0, 'apply_unit_scale': True, 'apply_scale_options': 'FBX_SCALE_NONE',
    'use_space_transform': True, 'bake_space_transform': False, 'axis_forward': 'Y', 'axis_up': 'Z',
    'use_mesh_modifiers': False, 'mesh_smooth_type': 'FACE', 'use_subsurf': False, 'use_mesh_edges': False,
    'use_tspace': False, 'use_triangles': False, 'use_custom_props': False, 'colors_type': 'NONE',
    'add_leaf_bones': False, 'primary_bone_axis': 'Y', 'secondary_bone_axis': 'X',
    'use_armature_deform_only': False, 'armature_nodetype': 'NULL',
    'bake_anim': True, 'bake_anim_use_all_bones': True, 'bake_anim_use_nla_strips': False,
    'bake_anim_use_all_actions': False, 'bake_anim_force_startend_keying': True, 'bake_anim_step': 1.0,
    'bake_anim_simplify_factor': 0.0,
    'path_mode': 'STRIP', 'embed_textures': False, 'batch_mode': 'OFF', 'use_metadata': True,
}

READBACK_IMPORT_SETTINGS = {
    'use_manual_orientation': True, 'axis_forward': 'Y', 'axis_up': 'Z', 'global_scale': 1.0,
    'bake_space_transform': False, 'use_anim': True, 'anim_offset': 0.0, 'use_custom_props': False,
    'ignore_leaf_bones': False, 'force_connect_children': False, 'automatic_bone_orientation': False,
    'primary_bone_axis': 'Y', 'secondary_bone_axis': 'X', 'use_prepost_rot': True, 'use_image_search': False,
}

# what the header must say for UNREAL_EXPECTATION to apply (axis fields per fbx_utils.RIGHT_HAND_AXES[('Z', 'Y')])
EXPECTED_HEADER = {'UpAxis': 2, 'UpAxisSign': 1, 'FrontAxis': 1, 'FrontAxisSign': -1, 'CoordAxis': 0,
                   'CoordAxisSign': 1, 'UnitScaleFactor': 1.0}

TOLERANCES = {'position_cm': 1e-2, 'angle_deg': 1e-2, 'scale': 1e-4}

UNREAL_EXPECTATION = {
    'status': 'unverified',
    'verified_by': 'the editor boundary check, docs/specs/2026-11-16-mocap-intake-design.md section 6 item 4',
    'expected': 'Unreal component space equals canonical: no axis or unit conversion of the scene (the header is '
                'Z up, front -Y, right-handed, cm), then (x, y, z) -> (x, -y, z) per vector, undoing S',
    'read_from': ['Engine/Plugins/Interchange/Runtime/Source/Parsers/Fbx/Private/FbxConvert.cpp ConvertScene',
                  'Engine/Plugins/Interchange/Runtime/Source/Parsers/Fbx/Private/FbxConvert.h ConvertPos',
                  'Engine/Plugins/Interchange/Runtime/Source/Parsers/Fbx/Private/Ufbx/UfbxParser.cpp'],
    'assumes': ['Force Front X Axis off'],
    'measured_once': 'CMU 07_01, 2026-11-17: FBX SDK parser, `Armature` dropped, every sample = canonical '
                     '(Plugins/MotionTerminal/Tests/Mocap/import_evidence_07_01.json); this file is not yet imported',
    'unknown': ['interpolation between keys'],
}

_VERSION_LINE = re.compile(r'^Blender (\d+)\.(\d+)\.(\d+)(?: ([A-Za-z][\w ]*?))?\s*$')
_BUILD_HASH = re.compile(r'^\s*build hash:\s*([0-9a-f]+)\s*$', re.M)


class FbxError(RuntimeError):
    """A refused export. `reason` names it; `state` is 'not_run', 'unsupported' or 'refused'. A readback refusal
    carries the Blender comparison as `readback`."""

    def __init__(self, reason, message, state='refused', readback=None):
        super().__init__('%s: %s' % (reason, message))
        self.reason, self.state, self.readback = reason, state, readback


def _need(cond, reason, message, state='refused'):
    if not cond:
        raise FbxError(reason, message, state)


# ------------------------------------------------------------------------------------------------------------ hashing
def sha256_bytes(data):
    return hashlib.sha256(data).hexdigest()


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, 'rb') as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def canonical_bytes(canon):
    """The take as hashed and as handed to Blender: acclaim.dumps (sorted keys), refusing any non-finite number."""
    try:
        return acclaim.dumps(canon).encode('utf-8')
    except ValueError as exc:
        raise FbxError('non_finite', 'the canonical take holds a non-finite number (%s)' % exc) from None


def script_digest():
    return sha256_file(SCRIPT)


def module_digest():
    return sha256_file(os.path.abspath(__file__))


def acclaim_digest():
    return sha256_file(os.path.abspath(acclaim.__file__))


# ------------------------------------------------------------------------------------------------------------ mapping
def map_position(p_cm, mapping=MAPPING):
    m = mapping['matrix']
    return [sum(m[i][k] * p_cm[k] for k in range(3)) for i in range(3)]


def map_rotation(r, mapping=MAPPING):
    s = mapping['sign']
    st = [[s[j][i] for j in range(3)] for i in range(3)]
    return [list(row) for row in acclaim.mat_mul(acclaim.mat_mul(s, r), st)]


def map_quaternion(q):
    """[w, x, y, z] in canonical -> Blender, for MAPPING's S = diag(1, -1, 1)."""
    w, x, y, z = q
    return [w, -x, y, -z]


def matrix_det(m):
    return (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))


# ------------------------------------------------------------------------------------------------------------ Blender
def find_blender():
    """MT_BLENDER when it is set (and only it: a set but wrong path is absent, never a fallback to PATH), else
    `blender` on PATH, else None."""
    named = os.environ.get(ENV)
    if named:
        return named if os.path.isfile(named) else None
    return shutil.which('blender')


def parse_blender_version(text):
    """{'version', 'label', 'build_hash'} from `blender --version` output; FbxError when it is not Blender's."""
    lines = [ln.strip() for ln in text.splitlines() if ln.strip()]
    match = _VERSION_LINE.match(lines[0]) if lines else None
    _need(match is not None, 'blender_version', 'not a Blender --version output: %r' % (text[:200],))
    version = '%s.%s.%s' % match.group(1, 2, 3)
    label = version + (' ' + match.group(4) if match.group(4) else '')
    build = _BUILD_HASH.search(text)
    return {'version': version, 'label': label, 'build_hash': build.group(1) if build else None}


def blender_version(exe):
    try:
        out = quiet_subprocess.run([exe, '--factory-startup', '--version'], capture_output=True, text=True,
                                   timeout=120)
    except (OSError, quiet_subprocess.TimeoutExpired) as exc:
        raise FbxError('blender_version', 'could not run %s --version: %s' % (os.path.basename(exe), exc)) from None
    _need(out.returncode == 0, 'blender_version', '--version exited %d' % out.returncode)
    return parse_blender_version(out.stdout)


def _check_pinned(info):
    minor = '.'.join(info['version'].split('.')[:2])
    _need(minor in SUPPORTED_BLENDER, 'blender_version', 'Blender %s is not a pinned version (%s): the bpy and FBX '
          'operator names were checked against those only' % (info['label'], ', '.join(SUPPORTED_BLENDER)))


# ---------------------------------------------------------------------------------------------------------- the take
def _finite(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def validate_canonical(canon):
    """Raise FbxError unless `canon` is a schema-2 take this exporter can key exactly; return its sample count.
    A shape the checks below do not expect (a list where an object belongs, a missing key) is refused too."""
    canonical_bytes(canon)
    try:
        return _validate(canon)
    except (AttributeError, TypeError, KeyError, IndexError) as exc:
        raise FbxError('canonical', 'malformed take: %s: %s' % (type(exc).__name__, exc)) from None


def _validate(canon):
    _need(isinstance(canon, dict) and canon.get('schema') == acclaim.SCHEMA, 'canonical',
          'not a schema %d canonical take' % acclaim.SCHEMA)
    _need(canon.get('units') == 'cm' and canon.get('space') == acclaim.SPACE, 'canonical',
          'the take is not in cm and %r' % (acclaim.SPACE,))
    fps = canon.get('fps')
    _need(_finite(fps) and fps > 0, 'canonical', 'fps must be a positive number (got %r)' % (fps,))
    _need(float(fps).is_integer(), 'fps', 'fps %r is not a whole number; Blender keys whole frame rates only' % fps,
          'unsupported')
    bones, frames = canon.get('bones'), canon.get('frames')
    _need(isinstance(bones, list) and bones and isinstance(frames, dict), 'canonical', 'no bones or frames')
    seen = set()
    for i, bone in enumerate(bones):
        name, parent = bone.get('name'), bone.get('parent')
        _need(isinstance(name, str) and name and name not in seen, 'canonical', 'bone %d name %r' % (i, name))
        _need((parent is None) == (i == 0), 'canonical', 'only the first bone is the root (bone %r)' % name)
        _need(parent is None or parent in seen, 'canonical', 'bone %r comes before its parent %r' % (name, parent))
        _need(len(bone.get('rest_offset') or []) == 3 and len(bone.get('rest_rotation') or []) == 4, 'canonical',
              'bone %r rest offset or rotation' % name)
        seen.add(name)
    t = frames.get('t_s') or []
    n = len(t)
    _need(n >= 1, 'canonical', 'the take has no samples')
    for k, tk in enumerate(t):
        _need(abs(tk - k / fps) <= 1e-9, 'off_grid', 'sample %d is at %r s, not %d / %r: a resampled end sample '
              'cannot be keyed on a whole frame' % (k, tk, k, fps), 'unsupported')
    _need(len(frames.get('pelvis_t') or []) == n and all(len(p) == 3 for p in frames['pelvis_t']), 'canonical',
          'pelvis_t has a different sample count or a point that is not 3 numbers')
    _need(len(frames.get('source_frame') or []) == n, 'canonical', 'source_frame has a different sample count')
    local_q = frames.get('local_q') or {}
    _need(set(local_q) == seen, 'canonical', 'local_q does not cover exactly the bones')
    for name, track in local_q.items():
        _need(len(track) == n and all(_unit_quat(q) for q in track), 'canonical',
              'local_q[%r]: a sample count other than %d, or a sample that is not a unit quaternion' % (name, n))
    for bone in bones:
        _need(_unit_quat(bone['rest_rotation']), 'canonical', 'bone %r rest_rotation is not a unit quaternion'
              % bone['name'])
    return n


def _unit_quat(q):
    """Four finite numbers of norm 1 (within 1e-6): acclaim writes normalised quaternions, and a zero one would
    otherwise reach Blender as a division by zero."""
    return (isinstance(q, (list, tuple)) and len(q) == 4 and all(_finite(c) for c in q)
            and abs(math.sqrt(sum(c * c for c in q)) - 1.0) <= 1e-6)


def _frames(readback_frames, n):
    if readback_frames is None:
        return list(range(n))
    frames = sorted(set(readback_frames))
    _need(frames and all(isinstance(k, int) and not isinstance(k, bool) and 0 <= k < n for k in frames),
          'readback_frames', 'readback frames must be sample indices in [0, %d) (got %r)' % (n, readback_frames))
    return frames


def key_inputs(canon, info, readback_frames=None):
    """Everything that decides export_fbx's result, for a convert stage's key (stage_runner.Stage inputs): the take,
    Blender, every setting, the readback coverage, and the digests of this module, the Blender script and acclaim
    (whose forward_kinematics the checker trusts as the canonical expectation)."""
    return {'canonical': sha256_bytes(canonical_bytes(canon)), 'blender': info, 'mapping': MAPPING,
            'export_settings': FBX_EXPORT_SETTINGS, 'import_settings': READBACK_IMPORT_SETTINGS,
            'expected_header': EXPECTED_HEADER, 'tolerances': TOLERANCES, 'creation_time': FIXED_CREATION_TIME,
            'readback_frames': _frames(readback_frames, validate_canonical(canon)),
            'script': script_digest(), 'module': module_digest(), 'acclaim': acclaim_digest()}


# ------------------------------------------------------------------------------------------------------------ export
def _run_blender(exe, job_path, result_path):
    cmd = [exe, '--background', '--factory-startup', '--python-exit-code', '1', '--python', SCRIPT, '--',
           job_path, result_path]
    try:
        return quiet_subprocess.run(cmd, capture_output=True, text=True, timeout=BLENDER_TIMEOUT_S)
    except quiet_subprocess.TimeoutExpired:
        raise FbxError('blender_failed', 'Blender did not finish in %d s' % BLENDER_TIMEOUT_S) from None
    except OSError as exc:
        raise FbxError('blender_failed', 'could not start Blender: %s' % exc) from None


def _tail(text, lines=15):
    return '\n'.join((text or '').strip().splitlines()[-lines:])


def _paths(out_fbx):
    out_fbx = os.path.abspath(out_fbx)
    stem = os.path.splitext(out_fbx)[0]
    return out_fbx, stem + '.partial.fbx', stem + '.job.json', stem + '.readback.json'


def export_fbx(canon, out_fbx, *, blender=None, readback_frames=None, fault=None):
    """Export `canon` to `out_fbx` through headless Blender and read it back; return the record.

    blender: the executable (default find_blender()). readback_frames: sample indices to compare (default all).
    fault: tests only, handed to the Blender script to prove the readback can fail (its header lists them); with a
    fault this never returns: it raises 'readback' when the fault was caught and 'fault_undetected' when not, and it
    never leaves an FBX at out_fbx.

    Any refusal, including one before Blender runs (a malformed take, no Blender, an unpinned version), leaves no
    FBX at out_fbx, an earlier run's included. One export per destination at a time: the working files next to
    out_fbx have fixed names, so two concurrent exports to the same path would overwrite each other's."""
    _need(str(out_fbx).lower().endswith('.fbx'), 'out_fbx', 'the output must be a .fbx path (got %r)' % (out_fbx,))
    out_fbx, partial, job_path, result_path = _paths(out_fbx)
    for stale in (out_fbx, partial, result_path):      # a run that fails leaves no earlier run's FBX standing
        if os.path.exists(stale):
            os.remove(stale)
    canon_bytes = canonical_bytes(canon)
    n = validate_canonical(canon)
    frames = _frames(readback_frames, n)
    exe = blender or find_blender()
    _need(exe is not None, 'blender_missing', 'no Blender: set %s or put blender on PATH' % ENV, 'not_run')
    info = blender_version(exe)
    _check_pinned(info)
    os.makedirs(os.path.dirname(out_fbx), exist_ok=True)
    job = {'schema': SCHEMA, 'canonical': json.loads(canon_bytes.decode('utf-8')), 'mapping_matrix': MAPPING['matrix'],
           'scene_scale_length': MAPPING['blender_scene']['scale_length'],
           'export_settings': FBX_EXPORT_SETTINGS, 'import_settings': READBACK_IMPORT_SETTINGS,
           'expected_header': EXPECTED_HEADER, 'tolerances': TOLERANCES, 'readback_frames': frames,
           'creation_time': FIXED_CREATION_TIME, 'fbx_path': partial, 'fault': fault}
    with open(job_path, 'w', encoding='utf-8') as fh:
        json.dump(job, fh, sort_keys=True, allow_nan=False)

    try:
        proc = _run_blender(exe, job_path, result_path)
        _need(proc.returncode == 0, 'blender_failed', 'Blender exited %d:\n%s\n%s'
              % (proc.returncode, _tail(proc.stdout), _tail(proc.stderr)))
        _need(os.path.isfile(result_path) and os.path.isfile(partial), 'blender_failed',
              'Blender exited 0 without writing the FBX and the readback:\n%s' % _tail(proc.stdout))
        try:
            with open(result_path, encoding='utf-8') as fh:
                result = acclaim.loads(fh.read())
        except (ValueError, acclaim.AcclaimError) as exc:
            raise FbxError('blender_failed', 'the readback file is not finite JSON: %s' % exc) from None
        _need(isinstance(result, dict) and isinstance(result.get('blender'), dict), 'blender_failed',
              'the readback file is not a result object')
        _need(str(result['blender'].get('version', '')).split(' ')[0] == info['version'], 'blender_version',
              'the script ran in Blender %r, --version said %r' % (result.get('blender'), info['label']))
        if not _passed(result):
            raise FbxError('readback', _failure_summary(result), readback=result)
        _need(fault is None, 'fault_undetected', 'the readback passed with the fault %r in place' % (fault,))
        record = _record(canon, canon_bytes, n, frames, info, result, sha256_file(partial), out_fbx, job_path,
                         result_path)
        os.replace(partial, out_fbx)        # published last: nothing after this can fail on the record
    finally:
        if os.path.exists(partial):
            os.remove(partial)
    return record


# each measured maximum the Blender script reports, and the tolerance the host holds it to
_MAX_TOLERANCE = {'position_cm': 'position_cm', 'local_translation_cm': 'position_cm', 'angle_deg': 'angle_deg',
                  'local_angle_deg': 'angle_deg', 'scale_deviation': 'scale'}


def _within(part):
    """The part's measured maxima, every one present, finite and within TOLERANCES: the host re-judges the numbers
    rather than trusting the script's own flag."""
    m = part.get('max')
    return isinstance(m, dict) and all(_finite(m.get(k)) and m[k] <= TOLERANCES[t] for k, t in _MAX_TOLERANCE.items())


def _passed(result):
    """Every part passed, not only the top-level flag: the host does not trust one boolean, and re-checks each
    part's measured maxima against its own TOLERANCES."""
    parts = [result.get('scene_check'), result.get('readback')]
    return (result.get('passed') is True and not result.get('header_problems') and not result.get('structure_problems')
            and all(isinstance(p, dict) and p.get('passed') is True for p in parts)
            and all(isinstance(p.get(k), dict) and p[k].get('passed') is True and not p[k].get('non_finite')
                    and _within(p[k]) for p in parts for k in ('rest', 'pose')))


def _record(canon, canon_bytes, n, frames, info, result, fbx_sha, out_fbx, job_path, result_path):
    readback = result['readback']
    return {
        'schema': SCHEMA, 'stage': 'convert', 'step': 'blender_fbx',
        'blender': {'version': info['version'], 'label': info['label'], 'build_hash': info['build_hash']},
        'mapping': MAPPING, 'fbx_export_settings': FBX_EXPORT_SETTINGS,
        'readback_import_settings': READBACK_IMPORT_SETTINGS, 'creation_time': FIXED_CREATION_TIME,
        'sha256': {'canonical': sha256_bytes(canon_bytes), 'fbx': fbx_sha, 'blender_script': script_digest(),
                   'host_module': module_digest(), 'acclaim': acclaim_digest()},
        'files': {'fbx': os.path.basename(out_fbx), 'job': os.path.basename(job_path),
                  'readback': os.path.basename(result_path)},
        'take': {'samples': n, 'fps': canon['fps'], 'fps_provenance': canon.get('fps_provenance'),
                 'bones': len(canon['bones']), 'source_frames': [canon['frames']['source_frame'][0],
                                                                 canon['frames']['source_frame'][-1]]},
        'readback': {'passed': True, 'tolerances': TOLERANCES, 'frames': len(frames),
                     'max': readback['pose']['max'], 'worst': readback['pose']['worst'],
                     'rest_max': readback['rest']['max'], 'scene_check_max': result['scene_check']['pose']['max'],
                     'header': result['header'], 'timing': result['timing'],
                     'catches': 'the Blender hop only, at the samples'},
        'unreal_expectation': UNREAL_EXPECTATION,
    }


def _failure_summary(result):
    parts = []
    for name in ('scene_check', 'readback'):
        for kind in ('rest', 'pose'):
            part = (result.get(name) or {}).get(kind)
            if not isinstance(part, dict) or part.get('passed'):
                continue
            m = part.get('max') or {}
            parts.append('%s %s over tolerance: %s cm, local translation %s cm, angle %s deg, local angle %s deg, '
                         'scale deviation %s, non-finite %d (tolerances %s)'
                         % (name, kind, m.get('position_cm'), m.get('local_translation_cm'), m.get('angle_deg'),
                            m.get('local_angle_deg'), m.get('scale_deviation'), len(part.get('non_finite') or []),
                            result.get('tolerances')))
    parts.extend(result.get('header_problems') or [])
    parts.extend(result.get('structure_problems') or [])
    return '; '.join(parts) or 'the readback did not pass'


if __name__ == '__main__':
    sys.exit('mocap_fbx is a module: a convert stage calls export_fbx()')
