"""Inside Blender: canonical tracks -> an armature, a proxy mesh and an FBX, then that FBX read back and compared.

    blender --background --factory-startup --python-exit-code 1 --python mocap_fbx_blender.py -- <job.json> <result.json>

Started only by Scripts/mocap_fbx.py, which writes the job (the canonical take, the declared canonical-to-Blender
matrix, the fixed FBX export and import settings, the readback frames and the tolerances) and reads the result.
Design: docs/specs/2026-11-16-mocap-intake-design.md, sections 4 (Blender headless), 5 (the Blender hop) and 6.
Written and checked against Blender 5.2.4 LTS: every operator argument and bpy name here was read from that build
(the io_scene_fbx operator's RNA properties and its export_fbx_bin.py), not from memory.

What happens, in order:

1. An empty scene (read_factory_settings(use_empty=True)): metric at the job's scale_length (0.01: one Blender unit
   is 1 cm, so no node of the FBX carries a unit scale), render fps = canonical fps,
   frame_start 0, frame_end N - 1, so Blender frame k is canonical sample k at t = k / fps.
2. WRITER. An armature object named `Armature` at identity. Each canonical bone becomes an edit bone whose matrix is
   its canonical rest frame mapped through M (positions p_b = M p, rotations S R S^-1 with S = M / |M|): rest
   frames compose parent-first from `rest_offset` and `rest_rotation`. Bone length is fixed (LENGTH_M); a bone's
   length carries no transform.
3. A proxy mesh `Proxy`: one capsule per bone, from the bone's head to its children's rest joint (a sphere where
   that segment is empty), skinned 1:1 (each vertex in its own bone's group, weight 1.0), an Armature modifier, the
   armature as parent. It exists so the FBX is a skinned mesh an importer can take; it is never shown or retargeted.
4. Keys, at every sample: the pose basis of each bone is rest_rel^-1 . L, where L is the canonical local transform
   (pelvis_t for the root's translation, rest_offset for every other bone's, local_q for every bone's rotation)
   mapped through M, and rest_rel is the bone's ACTUAL rest relative to its parent as Blender stored it after edit
   mode, so edit-bone round-off is not baked into the motion. Root location and every rotation_quaternion are keyed
   by writing F-curve points directly (keyframe_points.add + foreach_set), one key per sample.
5. A scene check (the CHECKER, below) on the readback frames, before anything is exported: it separates a keying
   error from an FBX error.
6. Export of the armature and the proxy only, with the job's settings verbatim. The FBX header's CreationTimeStamp
   is written from the job's fixed time instead of now(), and object ids from a sha256 of their key instead of
   hash() (see export()), so the same take and settings give the same bytes.
7. The FBX header is parsed (io_scene_fbx.parse_fbx) and its axis and unit fields recorded and compared with the
   job's expected header.
8. A fresh empty scene, the FBX imported with the job's import settings. Those force the importer to read the file
   as Blender-native axes (use_manual_orientation, forward Y, up Z) rather than undo whatever axes the file declares:
   otherwise a file written with other axes would round-trip perfectly and prove nothing about the file.
9. CHECKER, on the reimported armature: structure (one armature, one mesh, the same bones and parents, every proxy
   vertex in exactly one bone group at weight 1.0), time (scene fps, action frame range [0, N - 1]), the REST pose
   (each bone's matrix_local: the writer compensates its actual rest in the keys, so a wrong rest would otherwise
   hide behind correct animated transforms) and, on every readback frame, each bone's world position and rotation
   and its local translation and rotation (in its parent's world frame), against canonical. Each also measures the
   bone's world scale (|column norm - 1|), which joint positions alone cannot see. The canonical expectation is
   acclaim.forward_kinematics (the contract's own FK, Scripts/acclaim.py) mapped through the DECLARED matrix; the
   writer never calls it, so writer and checker share no posing code. Errors are reported in canonical units: cm
   and degrees. A non-finite measurement fails the check (a NaN would vanish from a running maximum). All
   comparison math is float64 Python on numbers copied out of Blender (mathutils is single precision: an acos of a
   float32 dot product has a floor near 0.02 degrees, larger than the tolerance).

The guarantee is at the samples only. The FBX holds XYZ Euler keys (fbx_utils fbx_object_tx) and every check reads
whole frames, where the keys are; a consumer that interpolates between keys in Euler space can differ from a
quaternion interpolation of the same take by degrees on large rotations. Nothing here measures between samples.

This catches the Blender hop only (item 4 of the design's section 6): a wrong canonical take round-trips faithfully, and so
does a wrong FBX axis convention as far as Blender's own importer is concerned unless the import is forced to
native axes (step 8). What Unreal does with the file is not measured here.

The job may carry a `fault` (tests only, to prove the check can fail): {'keyframe': {'bone', 'sample', 'degrees'}}
turns one key after keying; {'rest': {'bone', 'degrees'}} turns one bone's rest (the keys compensate its rotation,
so on a leaf only the rest check can see it); {'writer_matrix': M'} builds the scene through M' while the checker keeps the declared
M; {'fbx_axes': [forward, up]} exports with other axes. The result records the fault.

Exit code: 0 when a result was written, whatever it says (a failed comparison is a measurement, and the host
refuses it); anything that raises exits 1 through --python-exit-code.
"""
import datetime
import hashlib
import json
import math
import os
import sys

import bpy

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))          # Scripts/, for acclaim (stdlib only)
import acclaim  # noqa: E402

SCHEMA = 1
LENGTH_M = 0.05                 # every bone's length, in metres (Blender units: / scale_length); carries no transform
ARMATURE = 'Armature'
PROXY = 'Proxy'
CAPSULE_SEGMENTS = 8
NEAR_M = 1e-6                   # a child segment or capsule body shorter than this (metres) counts as none
HEADER_KEYS = ('UpAxis', 'UpAxisSign', 'FrontAxis', 'FrontAxisSign', 'CoordAxis', 'CoordAxisSign',
               'UnitScaleFactor', 'OriginalUnitScaleFactor', 'TimeMode', 'CustomFrameRate')


# ------------------------------------------------------------------------------------------- float64 linear algebra
def mmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def mvec(m, v):
    return [sum(m[i][k] * v[k] for k in range(3)) for i in range(3)]


def tr(m):
    return [[m[j][i] for j in range(3)] for i in range(3)]


def add(a, b):
    return [x + y for x, y in zip(a, b)]


def sub(a, b):
    return [x - y for x, y in zip(a, b)]


def norm(v):
    return math.sqrt(sum(c * c for c in v))


def det(m):
    return (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))


def quat_to_matrix(q):
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]]


def matrix_to_quat(m):
    t = m[0][0] + m[1][1] + m[2][2]
    if t > 0:
        k = 2.0 * math.sqrt(1.0 + t)
        q = [0.25 * k, (m[2][1] - m[1][2]) / k, (m[0][2] - m[2][0]) / k, (m[1][0] - m[0][1]) / k]
    elif m[0][0] >= m[1][1] and m[0][0] >= m[2][2]:
        k = 2.0 * math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2])
        q = [(m[2][1] - m[1][2]) / k, 0.25 * k, (m[0][1] + m[1][0]) / k, (m[0][2] + m[2][0]) / k]
    elif m[1][1] >= m[2][2]:
        k = 2.0 * math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2])
        q = [(m[0][2] - m[2][0]) / k, (m[0][1] + m[1][0]) / k, 0.25 * k, (m[1][2] + m[2][1]) / k]
    else:
        k = 2.0 * math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1])
        q = [(m[1][0] - m[0][1]) / k, (m[0][2] + m[2][0]) / k, (m[1][2] + m[2][1]) / k, 0.25 * k]
    n = norm(q)
    return [c / n for c in q]


def angle_deg(a, b):
    """The angle of the rotation taking a to b, robust near zero: 2 atan2(|v|, |w|) of quat(a^T b)."""
    q = matrix_to_quat(mmul(tr(a), b))
    return math.degrees(2.0 * math.atan2(norm(q[1:]), abs(q[0])))


def orthonormalise(m):
    """(rotation, deviation): a Blender world matrix's 3x3 with its scale divided out. The deviation is the largest
    of |column norm - 1|, |R^T R - I| and |det R - 1|, so a sheared or reflected frame (det -1, which column norms
    and the angle metric alone cannot see) fails the scale tolerance instead of passing as a rotation."""
    cols = [[m[r][c] for r in range(3)] for c in range(3)]
    norms = [norm(c) for c in cols]
    if min(norms) == 0.0:
        return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], 1.0     # a collapsed axis: finite, far over
    rot = [[cols[c][r] / norms[c] for c in range(3)] for r in range(3)]
    gram = mmul(tr(rot), rot)
    ortho = max(abs(gram[i][j] - (1.0 if i == j else 0.0)) for i in range(3) for j in range(3))
    return rot, max(max(abs(n - 1.0) for n in norms), ortho, abs(det(rot) - 1.0))


def rigid_inverse(rot, pos):
    rt = tr(rot)
    return rt, [-c for c in mvec(rt, pos)]


def compose(a, b):
    """(R, p) . (R', p') = (R R', R p' + p)."""
    return mmul(a[0], b[0]), add(mvec(a[0], b[1]), a[1])


class Mapping:
    """p -> M p; R -> S R S^-1 with S = M / s, s = |det M|^(1/3). M must be s times an orthogonal matrix."""

    def __init__(self, m):
        self.m = [[float(c) for c in row] for row in m]
        d = det(self.m)
        if not math.isfinite(d) or d == 0:
            raise ValueError('the mapping matrix is singular: det %r' % d)
        self.s = abs(d) ** (1.0 / 3.0)
        self.sign = [[c / self.s for c in row] for row in self.m]
        gram = mmul(tr(self.sign), self.sign)
        if any(abs(gram[i][j] - (1.0 if i == j else 0.0)) > 1e-12 for i in range(3) for j in range(3)):
            raise ValueError('the mapping matrix is not a uniform scale of an orthogonal matrix: %r' % m)

    def pos(self, p):
        return mvec(self.m, p)

    def rot(self, r):
        return mmul(mmul(self.sign, r), tr(self.sign))

    def frame(self, rot, pos):
        return self.rot(rot), self.pos(pos)


def blender_matrix(m4):
    """(rotation 3x3, translation, max scale deviation) from a mathutils 4x4, copied into Python floats."""
    rows = [[float(m4[r][c]) for c in range(4)] for r in range(4)]
    rot, scale_dev = orthonormalise([row[:3] for row in rows[:3]])
    return rot, [rows[0][3], rows[1][3], rows[2][3]], scale_dev


def to_matrix4(rot, pos):
    from mathutils import Matrix
    return Matrix(((rot[0][0], rot[0][1], rot[0][2], pos[0]), (rot[1][0], rot[1][1], rot[1][2], pos[1]),
                   (rot[2][0], rot[2][1], rot[2][2], pos[2]), (0.0, 0.0, 0.0, 1.0)))


# --------------------------------------------------------------------------------------------------------- the scene
def set_units(scene, scale_length):
    """Metric at `scale_length` metres per Blender unit (0.01: one unit is 1 cm, the job's mapping)."""
    scene.unit_settings.system = 'METRIC'
    scene.unit_settings.scale_length = float(scale_length)


def unit(scene):
    """Blender units per metre in this scene."""
    return 1.0 / scene.unit_settings.scale_length


def empty_scene(fps, n, scale_length):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    set_units(scene, scale_length)
    scene.render.fps = int(fps)
    scene.render.fps_base = 1.0
    scene.frame_start = 0
    scene.frame_end = n - 1
    scene.frame_current = 0
    return scene


def rest_frames(canon):
    """Canonical rest frames in component space, parent-first: {bone: (R, p cm)} (writer's own composition)."""
    out = {}
    for bone in canon['bones']:
        local = (quat_to_matrix(bone['rest_rotation']), [float(c) for c in bone['rest_offset']])
        out[bone['name']] = local if bone['parent'] is None else compose(out[bone['parent']], local)
    return out


def build_armature(canon, mapping, fault=None):
    arm = bpy.data.armatures.new(ARMATURE)
    ob = bpy.data.objects.new(ARMATURE, arm)
    bpy.context.scene.collection.objects.link(ob)
    bpy.context.view_layer.objects.active = ob
    ob.select_set(True)
    rest = rest_frames(canon)
    if fault and 'rest' in fault:
        name, a = fault['rest']['bone'], math.radians(fault['rest']['degrees'])
        turn = [[1, 0, 0], [0, math.cos(a), -math.sin(a)], [0, math.sin(a), math.cos(a)]]
        rest[name] = (mmul(rest[name][0], turn), rest[name][1])
    bpy.ops.object.mode_set(mode='EDIT')
    for bone in canon['bones']:
        eb = arm.edit_bones.new(bone['name'])
        eb.head = (0.0, 0.0, 0.0)
        eb.tail = (0.0, LENGTH_M * unit(bpy.context.scene), 0.0)
        eb.use_connect = False
        if bone['parent'] is not None:
            eb.parent = arm.edit_bones[bone['parent']]
        eb.matrix = to_matrix4(*mapping.frame(*rest[bone['name']]))
    bpy.ops.object.mode_set(mode='OBJECT')
    return ob


def actual_rest(ob):
    """{bone: (R, p scene units)} as Blender stored the rest after edit mode, armature space."""
    out = {}
    for b in ob.data.bones:
        rot, pos, _ = blender_matrix(b.matrix_local)
        out[b.name] = (rot, pos)
    return out


def capsule(head, axis, length, radius, segments=CAPSULE_SEGMENTS):
    """Vertices and faces of a capsule from `head` along unit `axis` (a sphere when length is ~0)."""
    helper = [1.0, 0.0, 0.0] if abs(axis[0]) < 0.9 else [0.0, 1.0, 0.0]
    u = [axis[1] * helper[2] - axis[2] * helper[1], axis[2] * helper[0] - axis[0] * helper[2],
         axis[0] * helper[1] - axis[1] * helper[0]]
    un = norm(u)
    u = [c / un for c in u]
    v = [axis[1] * u[2] - axis[2] * u[1], axis[2] * u[0] - axis[0] * u[2], axis[0] * u[1] - axis[1] * u[0]]
    lats = [(-60, 0.0), (-30, 0.0), (0, 0.0)] + ([(0, length)] if length > NEAR_M * unit(bpy.context.scene) else []) + [(30, length),
                                                                                           (60, length)]
    verts = [add(head, [-radius * c for c in axis])]
    for lat, along in lats:
        r = radius * math.cos(math.radians(lat))
        h = along + radius * math.sin(math.radians(lat))
        for k in range(segments):
            t = 2 * math.pi * k / segments
            verts.append([head[i] + h * axis[i] + r * (math.cos(t) * u[i] + math.sin(t) * v[i]) for i in range(3)])
    verts.append(add(head, [(length + radius) * c for c in axis]))
    faces, top = [], len(verts) - 1
    for k in range(segments):
        faces.append((0, 1 + (k + 1) % segments, 1 + k))
    for ring in range(len(lats) - 1):
        a, b = 1 + ring * segments, 1 + (ring + 1) * segments
        for k in range(segments):
            k1 = (k + 1) % segments
            faces.append((a + k, a + k1, b + k1, b + k))
    last = 1 + (len(lats) - 1) * segments
    for k in range(segments):
        faces.append((last + k, last + (k + 1) % segments, top))
    return verts, faces


def build_proxy(canon, arm_ob, mapping):
    rest = actual_rest(arm_ob)
    children = {}
    for bone in canon['bones']:
        if bone['parent'] is not None:
            children.setdefault(bone['parent'], []).append(bone['name'])
    verts, faces, groups = [], [], []
    for bone in canon['bones']:
        name = bone['name']
        head = rest[name][1]
        seg = None
        for child in children.get(name, []):
            d = sub(rest[child][1], head)
            if norm(d) > NEAR_M * unit(bpy.context.scene):
                seg = d
                break
        length = norm(seg) if seg else 0.0
        axis = [c / length for c in seg] if seg else [0.0, 0.0, 1.0]
        per_m = unit(bpy.context.scene)
        radius = min(max(0.2 * length, 0.01 * per_m), 0.04 * per_m)     # 1 to 4 cm
        cv, cf = capsule(head, axis, length, radius)
        base = len(verts)
        verts.extend(cv)
        faces.extend(tuple(base + i for i in f) for f in cf)
        groups.append((name, list(range(base, base + len(cv)))))
    mesh = bpy.data.meshes.new(PROXY)
    mesh.from_pydata([tuple(v) for v in verts], [], faces)
    mesh.update()
    ob = bpy.data.objects.new(PROXY, mesh)
    bpy.context.scene.collection.objects.link(ob)
    for name, indices in groups:
        vg = ob.vertex_groups.new(name=name)
        vg.add(indices, 1.0, 'REPLACE')
    ob.parent = arm_ob
    mod = ob.modifiers.new('Armature', 'ARMATURE')
    mod.object = arm_ob
    return ob


def key_take(canon, arm_ob, mapping, fault):
    """Writes one key per sample: root location and every bone's rotation_quaternion. Returns the max |basis
    translation| left unkeyed on non-root bones (edit-bone round-off), in scene units."""
    rest = actual_rest(arm_ob)
    frames = canon['frames']
    n = len(frames['t_s'])
    parents = {b['name']: b['parent'] for b in canon['bones']}
    offsets = {b['name']: [float(c) for c in b['rest_offset']] for b in canon['bones']}
    action = bpy.data.actions.new('take')
    arm_ob.animation_data_create()
    arm_ob.animation_data.action = action
    for pb in arm_ob.pose.bones:
        pb.rotation_mode = 'QUATERNION'
    unkeyed = 0.0
    turn = None
    if fault and 'keyframe' in fault:
        f = fault['keyframe']
        a = math.radians(f['degrees'])
        turn = (f['bone'], f['sample'], [[1, 0, 0], [0, math.cos(a), -math.sin(a)], [0, math.sin(a), math.cos(a)]])
    for bone in canon['bones']:
        name, parent = bone['name'], parents[bone['name']]
        rel = rest[name] if parent is None else compose(rigid_inverse(*rest[parent]), rest[name])
        rel_inv = rigid_inverse(*rel)
        quats, locs, prev = [], [], None
        for i in range(n):
            t = frames['pelvis_t'][i] if parent is None else offsets[name]
            local = mapping.frame(quat_to_matrix(frames['local_q'][name][i]), [float(c) for c in t])
            basis = compose(rel_inv, local)
            rot = basis[0]
            if turn and turn[0] == name and turn[1] == i:
                rot = mmul(rot, turn[2])
            q = matrix_to_quat(rot)
            if prev is not None and sum(a * b for a, b in zip(prev, q)) < 0:
                q = [-c for c in q]
            prev = q
            quats.append(q)
            locs.append(basis[1])
            if parent is not None:
                unkeyed = max(unkeyed, norm(basis[1]))
        path = 'pose.bones["%s"]' % bpy.utils.escape_identifier(name)
        _curves(action, arm_ob, path + '.rotation_quaternion', quats, name)
        if parent is None:
            _curves(action, arm_ob, path + '.location', locs, name)
    return unkeyed


def _curves(action, ob, data_path, values, group):
    for index in range(len(values[0])):
        fc = action.fcurve_ensure_for_datablock(ob, data_path, index=index, group_name=group)
        fc.keyframe_points.add(len(values))
        co = []
        for frame, v in enumerate(values):
            co.extend((float(frame), float(v[index])))
        fc.keyframe_points.foreach_set('co', co)
        for kp in fc.keyframe_points:
            kp.interpolation = 'LINEAR'
        fc.update()


# ------------------------------------------------------------------------------------------------------- the checker
def expected_world(canon, mapping, index):
    """{bone: (R, p scene units)}: acclaim's FK of the canonical sample, mapped through the declared matrix."""
    return {name: mapping.frame([list(r) for r in rot], list(pos))
            for name, (pos, rot) in acclaim.forward_kinematics(canon, index).items()}


def expected_rest(canon, mapping):
    """{bone: (R, p scene units)}: the canonical rest pose (every local_q at its rest_rotation, the root at its
    rest_offset) through acclaim.forward_kinematics, mapped through the declared matrix."""
    rest = {'bones': canon['bones'],
            'frames': {'pelvis_t': [canon['bones'][0]['rest_offset']],
                       'local_q': {b['name']: [b['rest_rotation']] for b in canon['bones']}}}
    return {name: mapping.frame([list(r) for r in rot], list(pos))
            for name, (pos, rot) in acclaim.forward_kinematics(rest, 0).items()}


def compare(expect, read_world, frames_to_check, parents, s):
    """Per frame and overall maxima of the world and local errors, in cm and degrees. expect(k) gives
    {bone: (R, p scene units)}, read_world(k) gives {bone: (R, p scene units, scale deviation)}. A non-finite measurement is
    counted in `non_finite` (and fails `within`), never folded into a maximum, where a NaN would vanish."""
    worst = {}
    per_frame = []
    non_finite = []

    def note(metric, value, frame, bone):
        if not math.isfinite(value):
            non_finite.append({'metric': metric, 'frame': frame, 'bone': bone})
            return False
        if metric not in worst or value > worst[metric]['value']:
            worst[metric] = {'value': value, 'frame': frame, 'bone': bone}
        return True

    for k in frames_to_check:
        exp, got = expect(k), read_world(k)
        row = {'frame': k, 'position_cm': 0.0, 'angle_deg': 0.0, 'local_translation_cm': 0.0, 'local_angle_deg': 0.0}
        for name, parent in parents.items():
            er, ep = exp[name]
            gr, gp, scale_dev = got[name]
            checks = {'position_cm': norm(sub(gp, ep)) / s, 'angle_deg': angle_deg(gr, er), 'scale_deviation': scale_dev}
            if parent is None:
                checks['local_translation_cm'], checks['local_angle_deg'] = checks['position_cm'], checks['angle_deg']
            else:
                pr, pp = exp[parent]
                qr, qp, _ = got[parent]
                checks['local_translation_cm'] = norm(sub(mvec(tr(qr), sub(gp, qp)), mvec(tr(pr), sub(ep, pp)))) / s
                checks['local_angle_deg'] = angle_deg(mmul(tr(qr), gr), mmul(tr(pr), er))
            for metric, value in checks.items():
                if note(metric, value, k, name) and metric in row:
                    row[metric] = max(row[metric], value)
        per_frame.append(row)
    return {'frames': list(frames_to_check), 'worst': worst, 'per_frame': per_frame, 'non_finite': non_finite,
            'max': {m: w['value'] for m, w in worst.items()}}


METRICS = (('position_cm', 'position_cm'), ('local_translation_cm', 'position_cm'), ('angle_deg', 'angle_deg'),
           ('local_angle_deg', 'angle_deg'), ('scale_deviation', 'scale'))


def within(result, tol):
    """Every metric present and within its tolerance, and no non-finite measurement."""
    m = result['max']
    return not result['non_finite'] and all(metric in m and m[metric] <= tol[key] for metric, key in METRICS)


def reader(ob):
    def read(k):
        bpy.context.scene.frame_set(k)
        depsgraph = bpy.context.evaluated_depsgraph_get()
        ev = ob.evaluated_get(depsgraph)
        world = ev.matrix_world
        return {pb.name: blender_matrix(world @ pb.matrix) for pb in ev.pose.bones}
    return read


def rest_reader(ob):
    """The rest (bind) pose: each bone's matrix_local in the object's world, so a writer that compensated a wrong
    rest in its keys cannot hide it: the rest itself is compared."""
    def read(_):
        world = ob.matrix_world
        return {b.name: blender_matrix(world @ b.matrix_local) for b in ob.data.bones}
    return read


def check(canon, declared, ob, frames_to_check, parents, tol):
    """The rest pose and the animated pose on the readback frames, against canonical through the declared matrix."""
    rest = expected_rest(canon, declared)
    out = {'rest': compare(lambda _: rest, rest_reader(ob), ['rest'], parents, declared.s),
           'pose': compare(lambda k: expected_world(canon, declared, k), reader(ob), frames_to_check, parents,
                           declared.s)}
    out['rest']['passed'] = within(out['rest'], tol)
    out['pose']['passed'] = within(out['pose'], tol)
    out['passed'] = out['rest']['passed'] and out['pose']['passed']
    out['max'] = out['pose']['max']
    out['worst'] = out['pose']['worst']
    return out


# ------------------------------------------------------------------------------------------------------- the export
def export(path, settings, creation_time, axes_fault):
    """The FBX operator with the job's settings, made reproducible by two substitutions inside io_scene_fbx for the
    length of the call: fbx_header_elements gets the fixed time instead of now(), and fbx_utils._key_to_uuid gets a
    sha256-derived integer instead of hash(key). Blender's Python ignores PYTHONHASHSEED (sys.flags
    ignore_environment), so hash() of a string differs per process and every object id in the file would too."""
    from io_scene_fbx import export_fbx_bin, fbx_utils
    original_header, original_uuid = export_fbx_bin.fbx_header_elements, fbx_utils._key_to_uuid
    fixed = datetime.datetime.fromisoformat(creation_time)

    def header(root, scene_data, time=None):
        return original_header(root, scene_data, time=fixed)

    def key_to_uuid(uuids, key):
        if isinstance(key, int) and 0 <= key < 2 ** 63:
            return original_uuid(uuids, key)
        stable = int.from_bytes(hashlib.sha256(repr(key).encode('utf-8')).digest()[:8], 'big') >> 1
        return original_uuid(uuids, stable)

    kw = dict(settings)
    kw['object_types'] = set(kw['object_types'])
    if axes_fault:
        kw['axis_forward'], kw['axis_up'] = axes_fault
    export_fbx_bin.fbx_header_elements, fbx_utils._key_to_uuid = header, key_to_uuid
    try:
        out = bpy.ops.export_scene.fbx(filepath=path, **kw)
    finally:
        export_fbx_bin.fbx_header_elements, fbx_utils._key_to_uuid = original_header, original_uuid
    if out != {'FINISHED'}:
        raise RuntimeError('FBX export returned %r' % (out,))


def read_header(path):
    from io_scene_fbx import parse_fbx
    root, version = parse_fbx.parse(path)
    out = {'fbx_version': version}
    for elem in root.elems:
        if elem.id != b'GlobalSettings':
            continue
        for sub_elem in elem.elems:
            if sub_elem.id != b'Properties70':
                continue
            for p in sub_elem.elems:
                name = p.props[0].decode('utf-8', 'replace')
                if name in HEADER_KEYS:
                    out[name] = p.props[4]
    return out


def reimport(path, settings, scale_length):
    """Into an empty scene at the writer's units: the importer scales by UnitScaleFactor / (100 * scale_length)
    (import_fbx.py, units_blender_to_fbx_factor), 1 for a cm file read into a cm scene."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    set_units(bpy.context.scene, scale_length)
    out = bpy.ops.import_scene.fbx(filepath=path, **settings)
    if out != {'FINISHED'}:
        raise RuntimeError('FBX import returned %r' % (out,))
    arms = [o for o in bpy.data.objects if o.type == 'ARMATURE']
    meshes = [o for o in bpy.data.objects if o.type == 'MESH']
    others = sorted(o.name for o in bpy.data.objects if o.type not in ('ARMATURE', 'MESH'))
    return arms, meshes, others


def structure(canon, arms, meshes, others):
    problems = []
    if len(arms) != 1:
        problems.append('expected one armature, found %d' % len(arms))
    if len(meshes) != 1:
        problems.append('expected one proxy mesh, found %d' % len(meshes))
    if others:
        problems.append('unexpected objects: %s' % others)
    if problems:
        return problems
    arm, mesh = arms[0], meshes[0]
    want = {b['name']: b['parent'] for b in canon['bones']}
    got = {b.name: (b.parent.name if b.parent else None) for b in arm.data.bones}
    if set(got) != set(want):
        problems.append('bones differ: missing %s, extra %s' % (sorted(set(want) - set(got)), sorted(set(got) - set(want))))
    else:
        wrong = sorted(n for n in want if want[n] != got[n])
        if wrong:
            problems.append('parents differ for %s' % wrong)
    names = {vg.index: vg.name for vg in mesh.vertex_groups}
    if set(names.values()) != set(want):
        problems.append('proxy vertex groups are not the bones')
    for v in mesh.data.vertices:
        groups = [(names[g.group], g.weight) for g in v.groups if g.weight > 0]
        if len(groups) != 1 or abs(groups[0][1] - 1.0) > 1e-6:
            problems.append('proxy vertex %d is not skinned 1:1 (%r)' % (v.index, groups))
            break
    return problems


# ----------------------------------------------------------------------------------------------------------- main
def main():
    argv = sys.argv[sys.argv.index('--') + 1:]
    job_path, result_path = argv
    with open(job_path, encoding='utf-8') as fh:
        job = json.load(fh)
    canon, fault = job['canonical'], job.get('fault')
    declared = Mapping(job['mapping_matrix'])
    writer = Mapping(fault['writer_matrix']) if fault and 'writer_matrix' in fault else declared
    tol, frames_to_check = job['tolerances'], job['readback_frames']
    n, fps = len(canon['frames']['t_s']), canon['fps']
    parents = {b['name']: b['parent'] for b in canon['bones']}

    scene = empty_scene(fps, n, job['scene_scale_length'])
    arm_ob = build_armature(canon, writer, fault)
    proxy = build_proxy(canon, arm_ob, writer)
    unkeyed = key_take(canon, arm_ob, writer, fault)
    scene_check = check(canon, declared, arm_ob, frames_to_check, parents, tol)
    scene_check['unkeyed_translation_cm'] = unkeyed / declared.s

    bpy.ops.object.select_all(action='DESELECT')
    arm_ob.select_set(True)
    proxy.select_set(True)
    bpy.context.view_layer.objects.active = arm_ob
    scene.frame_set(0)
    export(job['fbx_path'], job['export_settings'], job['creation_time'], fault.get('fbx_axes') if fault else None)

    header = read_header(job['fbx_path'])
    header_problems = sorted('%s is %r, expected %r' % (k, header.get(k), v)
                             for k, v in job['expected_header'].items() if header.get(k) != v)

    arms, meshes, others = reimport(job['fbx_path'], job['import_settings'], job['scene_scale_length'])
    problems = structure(canon, arms, meshes, others)
    timing = {}
    readback = None
    if not problems:
        arm = arms[0]
        sc = bpy.context.scene
        action = arm.animation_data.action if arm.animation_data else None
        timing = {'scene_fps': sc.render.fps / sc.render.fps_base,
                  'action_frame_range': list(action.frame_range) if action else None}
        if abs(timing['scene_fps'] - fps) > 1e-9:
            problems.append('reimported scene fps %r, canonical %r' % (timing['scene_fps'], fps))
        if timing['action_frame_range'] != [0.0, float(n - 1)]:
            problems.append('reimported action frames %r, canonical [0, %d]' % (timing['action_frame_range'], n - 1))
        readback = check(canon, declared, arm, frames_to_check, parents, tol)

    passed = bool(scene_check['passed'] and not header_problems and not problems and readback and readback['passed'])
    result = {'schema': SCHEMA, 'blender': {'version': bpy.app.version_string,
                                            'build_hash': bpy.app.build_hash.decode('ascii', 'replace')},
              'fault': fault, 'tolerances': tol, 'samples': n, 'bones': len(parents),
              'header': header, 'header_problems': header_problems, 'structure_problems': problems,
              'timing': timing, 'scene_check': scene_check, 'readback': readback, 'passed': passed}
    with open(result_path, 'w', encoding='utf-8') as fh:
        json.dump(result, fh, sort_keys=True, indent=1, allow_nan=False)


if __name__ == '__main__':      # Blender's --python runs the file as __main__; the host tests import its helpers
    main()
