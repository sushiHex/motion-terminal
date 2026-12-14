"""BVH reader and the conversion to the canonical take (schema 2) that Scripts/acclaim.py produces from ASF/AMC.

    bvh   = parse_bvh(text)                                    # joints, frames, frame_time; refuses what it cannot take
    canon = to_canonical(bvh, B, units_cm_per_unit=1.0)        # cm, Z-up, left-handed; same contract as acclaim
    world = acclaim.forward_kinematics(canon, i)               # the canonical helpers all apply unchanged

Host Python, stdlib only. Every refusal raises BvhError (an acclaim.AcclaimError, so `state` is 'unsupported').
The linear algebra, quaternion helpers, basis check and sign continuity are acclaim's, imported, not copied.

Conventions. Column vectors, as in acclaim. A joint's channels apply as INTRINSIC rotations in the order listed, the
BVH convention: `Zrotation Xrotation Yrotation` gives M = Rz . Rx . Ry (the first listed channel is the outermost
factor). That is the reverse composition of acclaim's AMC dof order, which applies about fixed axes.
Rest pose: the HIERARCHY offsets with identity rotations (rest_rotation is the identity for every joint, as acclaim
represents rest). A joint without position channels keeps its offset. The root's translation is its OFFSET plus its
position channels (zero for an absent channel), the same `position + T` acclaim uses. End Sites are not bones.
Bone names are the BVH joint names (the root keeps its own name, it is not renamed 'root').

The basis B maps BVH source axes to canonical axes and goes through acclaim.check_basis exactly as acclaim's does:
B must be a signed permutation of determinant -1 (BVH is right-handed, the canonical frame left-handed).
NVIDIA Kimodo BVH exports: y-up, +z forward, centimetres (units_cm_per_unit=1.0), typically 30 fps, SOMA 77-joint
skeleton. Facing +z with +y up in a right-handed frame, source +X is to the left, so B = [[0,0,1],[-1,0,0],[0,1,0]]
(B p = (p.z, -p.x, p.y)). That is a statement about Kimodo, not behaviour of this module: the caller passes B.
"""
import hashlib
import math
import os

from acclaim import (IDENTITY, SCHEMA, SPACE, AcclaimError, _check_finite, _check_fps, _sign_continuous,
                     axis_rotation, check_basis, mat_mul, mat_vec, quat_from_matrix, transpose)

POSITION_CHANNELS = ('Xposition', 'Yposition', 'Zposition')
ROTATION_CHANNELS = ('Xrotation', 'Yrotation', 'Zrotation')


class BvhError(AcclaimError):
    """A refused BVH input; `reason` names the refusal."""


# ----------------------------------------------------------------------------------------------------------- parsing
def _num(token, where):
    try:
        value = float(token)
    except ValueError:
        raise BvhError('syntax', '%s: %r is not a number' % (where, token)) from None
    if not math.isfinite(value):
        raise BvhError('non_finite', '%s: %r' % (where, token))
    return value


def parse_bvh(text):
    """{'joints': [{'name', 'parent', 'offset', 'channels'}] (parent-first), 'frames': [[float]], 'frame_time': float}."""
    lines = [(n, raw.strip()) for n, raw in enumerate(text.splitlines(), 1)]
    lines = [(n, line) for n, line in lines if line]
    if not lines or lines[0][1].upper() != 'HIERARCHY':
        raise BvhError('syntax', 'BVH must start with HIERARCHY')
    i = 1
    joints, names, stack = [], set(), []          # stack of open blocks: joint index or None (End Site)
    pending = None                                # a joint / end site whose '{' has not been seen
    closed_root = False
    while i < len(lines):
        n, line = lines[i]
        where = 'BVH line %d' % n
        tokens = line.split()
        key = tokens[0].upper()
        if key == 'MOTION' and len(tokens) == 1:
            break
        i += 1
        if key in ('ROOT', 'JOINT'):
            if pending is not None or len(tokens) != 2:
                raise BvhError('syntax', '%s: malformed %s line' % (where, tokens[0]))
            if key == 'ROOT':
                if joints or closed_root:
                    raise BvhError('syntax', '%s: more than one ROOT is not supported' % where)
                parent = None
            else:
                if not stack or stack[-1] is None:
                    raise BvhError('syntax', '%s: JOINT outside a joint block' % where)
                parent = joints[stack[-1]]['name']
            if tokens[1] in names:
                raise BvhError('duplicate', '%s: joint name %r is already taken' % (where, tokens[1]))
            names.add(tokens[1])
            joints.append({'name': tokens[1], 'parent': parent, 'offset': None, 'channels': None})
            pending = len(joints) - 1
        elif key == 'END':
            if pending is not None or len(tokens) != 2 or tokens[1].upper() != 'SITE' \
                    or not stack or stack[-1] is None:
                raise BvhError('syntax', '%s: malformed End Site' % where)
            pending = None
            stack.append(None)
            if i >= len(lines) or lines[i][1] != '{':
                raise BvhError('syntax', '%s: End Site without {' % where)
            i += 1
        elif line == '{':
            if pending is None:
                raise BvhError('syntax', '%s: unexpected {' % where)
            stack.append(pending)
            pending = None
        elif line == '}':
            if not stack:
                raise BvhError('syntax', '%s: unbalanced }' % where)
            stack.pop()
            if not stack:
                closed_root = True
        elif key == 'OFFSET':
            if not stack:
                raise BvhError('syntax', '%s: OFFSET outside a block' % where)
            if len(tokens) != 4:
                raise BvhError('syntax', '%s: OFFSET takes three numbers' % where)
            offset = [_num(t, where) for t in tokens[1:]]
            if stack[-1] is not None:
                if joints[stack[-1]]['offset'] is not None:
                    raise BvhError('syntax', '%s: OFFSET given twice' % where)
                joints[stack[-1]]['offset'] = offset
        elif key == 'CHANNELS':
            if not stack or stack[-1] is None:
                raise BvhError('syntax', '%s: CHANNELS outside a joint block' % where)
            joint = joints[stack[-1]]
            if joint['channels'] is not None:
                raise BvhError('syntax', '%s: CHANNELS given twice' % where)
            try:
                count = int(tokens[1])
            except (IndexError, ValueError):
                raise BvhError('syntax', '%s: CHANNELS needs a count' % where) from None
            names_ = tokens[2:]
            if count != len(names_):
                raise BvhError('channel_count', '%s: CHANNELS says %d but lists %d' % (where, count, len(names_)))
            for ch in names_:
                if ch not in POSITION_CHANNELS + ROTATION_CHANNELS:
                    raise BvhError('syntax', '%s: unknown channel %r' % (where, ch))
            if len(set(names_)) != len(names_):
                raise BvhError('duplicate', '%s: a channel is listed twice' % where)
            joint['channels'] = names_
        else:
            raise BvhError('syntax', '%s: unexpected %r in HIERARCHY' % (where, line))
    else:
        raise BvhError('syntax', 'BVH has no MOTION section')
    if stack or pending is not None or not joints:
        raise BvhError('syntax', 'BVH HIERARCHY is not closed')
    for joint in joints:
        if joint['offset'] is None:
            raise BvhError('syntax', 'joint %r has no OFFSET' % joint['name'])
        if joint['channels'] is None:
            raise BvhError('syntax', 'joint %r has no CHANNELS' % joint['name'])
    i += 1                                        # MOTION
    header = {}
    for key in ('frames', 'frame time'):
        if i >= len(lines):
            raise BvhError('syntax', 'BVH MOTION lacks %s' % key)
        n, line = lines[i]
        i += 1
        label, sep, value = line.partition(':')
        if not sep or ' '.join(label.lower().split()) != key or len(value.split()) != 1:
            raise BvhError('syntax', 'BVH line %d: expected "%s:" and one value' % (n, key.title()))
        header[key] = value.strip()
    try:
        count = int(header['frames'])
    except ValueError:
        raise BvhError('syntax', 'Frames: %r is not an integer' % header['frames']) from None
    frame_time = _num(header['frame time'], 'Frame Time')
    if count < 1:
        raise BvhError('frames', 'BVH has no frames')
    if frame_time <= 0:
        raise BvhError('time', 'Frame Time must be positive, got %r' % frame_time)
    width = sum(len(j['channels']) for j in joints)
    frames = []
    for n, line in lines[i:]:
        values = line.split()
        if len(values) != width:
            raise BvhError('channel_count', 'BVH line %d: %d values for %d channels' % (n, len(values), width))
        frames.append([_num(v, 'BVH line %d' % n) for v in values])
    if len(frames) != count:
        raise BvhError('frames', 'Frames: says %d but %d lines follow' % (count, len(frames)))
    return {'joints': joints, 'frames': frames, 'frame_time': frame_time}


# ----------------------------------------------------------------------------------------------------------- canonical
def _converter_digest():
    with open(os.path.abspath(__file__), 'rb') as f:
        return hashlib.sha256(f.read()).hexdigest()


def _joint_pose(joint, values, cursor):
    """(rotation matrix, translation addition, next cursor) for one joint's slice of a frame."""
    m, t = IDENTITY, [0.0, 0.0, 0.0]
    for ch in joint['channels']:
        v = values[cursor]
        cursor += 1
        if ch in POSITION_CHANNELS:
            t['XYZ'.index(ch[0])] = v
        else:
            m = mat_mul(m, axis_rotation(ch[0].lower(), v))      # intrinsic: later channels on the right
    return m, t, cursor


def to_canonical(bvh, basis, *, units_cm_per_unit, fps=None, fps_provenance='unverified', source_frames=None,
                 source_sha256=None, allow_any_handedness=False):
    """Canonical tracks (schema 2) for the BVH frames, or the inclusive `source_frames` [a, b] trim (0-based)."""
    b, det = check_basis(basis, allow_any_handedness)
    if (not isinstance(units_cm_per_unit, (int, float)) or not math.isfinite(units_cm_per_unit)
            or units_cm_per_unit <= 0):
        raise BvhError('units', 'units_cm_per_unit must be a positive finite number, got %r' % (units_cm_per_unit,))
    if fps is None:
        fps = 1.0 / bvh['frame_time']
    _check_fps(fps)
    frames = list(enumerate(bvh['frames']))
    if source_frames is not None:
        lo, hi = source_frames
        if not (isinstance(lo, int) and isinstance(hi, int) and 0 <= lo <= hi < len(frames)):
            raise BvhError('time', 'source_frames %r outside the take [0, %d]' % (source_frames, len(frames) - 1))
        frames = frames[lo:hi + 1]
    s, bt, joints = float(units_cm_per_unit), transpose(b), bvh['joints']

    def pos(p):
        return [s * c for c in mat_vec(b, p)]

    def rot(r):
        return quat_from_matrix(mat_mul(mat_mul(b, r), bt))

    bones = [{'name': j['name'], 'parent': j['parent'], 'rest_offset': pos(j['offset']),
              'rest_rotation': rot(IDENTITY)} for j in joints]
    pelvis, local_q = [], {j['name']: [] for j in joints}
    root_offset = joints[0]['offset']
    for _, values in frames:
        cursor = 0
        for k, joint in enumerate(joints):
            m, t, cursor = _joint_pose(joint, values, cursor)
            local_q[joint['name']].append(rot(m))
            if k == 0:
                pelvis.append(pos([o + d for o, d in zip(root_offset, t)]))
    numbers = [n for n, _ in frames]
    canon = {
        'schema': SCHEMA, 'units': 'cm', 'space': dict(SPACE),
        'basis': {'B': [[int(c) for c in row] for row in b], 'det': det, 'scale_cm_per_unit': s},
        'fps': fps, 'fps_provenance': fps_provenance,
        'bones': bones,
        'frames': {'source_frame': numbers,
                   't_s': [(n - numbers[0]) / fps for n in numbers],
                   'pelvis_t': pelvis,
                   'local_q': {name: _sign_continuous(track) for name, track in local_q.items()}},
        'provenance': {'source_sha256': dict(source_sha256 or {}), 'converter': _converter_digest(),
                       'bvh_frame_time': bvh['frame_time']},
    }
    _check_finite(canon, 'canonical')
    return canon
