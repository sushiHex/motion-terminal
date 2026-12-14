"""A chain that rests on one side of the body's mid-plane stays on that side: the side confiners of a Dynamics chain.

Pure Python (no editor); dynamics_rig authors what plan() returns. A Dynamics chain's strips stand in for flaps and
panels that cannot pass between the legs, but nothing in the rig said so: below the knees no collider separates the
legs, and Grux's front strips crossed the legs' mid-plane on 61 of 79 walk frames and 59 of 111 Charleston frames
(round 7, the strip tips against the bake; the bake itself never does). A cone limit or a spring is isotropic, so
holding them on their side that way also held back their fore-and-aft swing (the round-3 "too stiff").

The rig's own constraint for this is a confiner (RigUnit_SpawnDynamicsConfiner, ControlRigDynamics): a plane shape is
an infinite +Z half-space every opted-in particle centre is pushed back into, softly, at the confiner's Strength (Hz;
RigParticleSimulation.cpp:832-919). One confiner per side, on the pelvis: the plane is fixed in pelvis space, so it
turns, sways and leans with the hips, including their roll and pitch. It lies on the legs' mid-plane of the reference
pose (through the midpoint of the two thigh bones, normal along thigh_l -> thigh_r flattened to the horizontal),
its +Z toward the side the particles rest on. It limits motion sideways in pelvis space only; fore-and-aft and
vertical motion in pelvis space are untouched (while the pelvis leans, pelvis-space sideways is not world-horizontal).

Who is confined (the policy, by part: a part is the particles under one spawn root, e.g. one strip):
- a part every one of whose particles rests at least `clear_cm` to the same side of the mid-plane (its particle
  radius: its surface clears the plane at rest, so the confiner never acts on the rest pose) is held on that side;
- a part with any particle nearer the mid-plane than that, or with particles on both sides (a strip hung across
  the middle), is not confined at all: it may swing to either side, and no part is ever split between two opposing
  planes;
- a chain with no part clear on either side gets no confiner.

Where each side's plane lies ("at"):
- "mid" (the default): on the mid-plane itself. A strip may still slide inward to the middle: on Grux the legs push
  a front strip hanging on the leg's line inward, and the mid-plane plane parks it in the slot between the legs.
- "rest": offset toward its side, to the least rest distance of that side's confined particles less `clear_cm`, so no
  particle comes nearer the middle than the side's innermost one rests (less its radius). Every confined particle
  still rests at least `clear_cm` inside its half-space, so the confiner never acts on the rest pose. Grux's build
  (round 10): 11.94 cm each side.

A behaviour opts in with an entry "confine": {"strength_hz": <Hz>[, "at": "mid" | "rest"]}
(dynamics_behaviours.json). The plane is soft: within each constraint pass of a step (NumConstraintSubIterations)
the solver resolves collider contacts, then confiners, then lengths (RigParticleSimulation.cpp:1220-1254), each
confiner pass moving the particle centre (its radius ignored) back by pass_alpha() of its penetration. So per step
the plane corrects 1 - (1 - alpha)^passes of a penetration, while where a leg itself pushes a particle d past the
plane (the legs crossing the middle, as on a Charleston), the plane, solved after the leg, puts it back alpha x d
into the leg on the last pass: leg_overlap_cm(). The strength is chosen so the leg wins (test_dyn_behaviours).
"""
import math


def _sub(a, b):
    return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def _norm(a):
    return math.sqrt(_dot(a, a))


def qconj(q):
    return [-q[0], -q[1], -q[2], q[3]]


def qrot(q, v):
    """Rotate v by the unit quaternion q = [x, y, z, w]."""
    u, w = q[:3], q[3]
    c = _cross(u, v)
    c2 = _cross(u, c)
    return [v[i] + 2.0 * (w * c[i] + c2[i]) for i in range(3)]


def q_z_to(d):
    """The shortest rotation taking +Z onto the unit vector d, as [x, y, z, w]."""
    z = [0.0, 0.0, 1.0]
    c = _dot(z, d)
    if c < -1.0 + 1e-9:
        return [1.0, 0.0, 0.0, 0.0]                 # half turn about X
    axis = _cross(z, d)
    w = 1.0 + c
    n = math.sqrt(_dot(axis, axis) + w * w)
    return [axis[0] / n, axis[1] / n, axis[2] / n, w / n]


def mid_plane(thigh_l, thigh_r):
    """(point, lateral unit) of the legs' mid-plane from the thighs' reference positions: lateral points from the left
    thigh to the right, flattened to the horizontal. None when the thighs coincide in plan."""
    lat = _sub(thigh_r, thigh_l)
    lat[2] = 0.0
    n = _norm(lat)
    if n < 1e-6:
        return None
    return [(thigh_l[i] + thigh_r[i]) / 2.0 for i in range(3)], [lat[0] / n, lat[1] / n, 0.0]


def sides(rest, point, lateral, clear_cm, parts=None):
    """{'l': [particles], 'r': [particles]} by the module's policy: rest = {name: component-space position}; parts =
    {name: part id} (None: every particle is its own part). A part is listed on a side only when every particle of it
    rests at least clear_cm to that side of the mid-plane; a part nearer, or on both sides, is on neither list."""
    parts = parts or {}
    side_of = {}
    for name, p in rest.items():
        d = _dot(_sub(p, point), lateral)
        side_of[name] = 'r' if d >= clear_cm else ('l' if d <= -clear_cm else None)
    by_part = {}
    for name, s in side_of.items():
        by_part.setdefault(parts.get(name, name), set()).add(s)
    out = {'l': [], 'r': []}
    for name in sorted(rest):
        got = by_part[parts.get(name, name)]
        if len(got) == 1 and None not in got:
            out[next(iter(got))].append(name)
    return out


def pass_alpha(strength_hz, dt):
    """The share of a penetration one confiner pass corrects: 1 / (1 + (1 / (2 pi strength dt))^2)
    (RigParticleSimulation.cpp:882-892)."""
    ratio = 1.0 / (2.0 * math.pi * strength_hz * dt)
    return 1.0 / (1.0 + ratio * ratio)


def step_share(strength_hz, dt, passes):
    """The share of a penetration the plane corrects over one step of `passes` constraint passes."""
    return 1.0 - (1.0 - pass_alpha(strength_hz, dt)) ** passes


def leg_overlap_cm(strength_hz, dt, past_cm):
    """How far into a leg the plane leaves a particle the leg has pushed `past_cm` beyond the plane: within each pass
    the leg is solved first, then the plane (RigParticleSimulation.cpp:1220-1237), so the last pass ends with the
    plane's correction, alpha x past_cm, into the leg."""
    return pass_alpha(strength_hz, dt) * past_cm


def plane_local(bone_tm, point, normal):
    """The plane (a point on it and its +Z = normal, component space) in the frame of the bone it hangs on: (translation,
    rotation [x, y, z, w]). bone_tm = (translation, rotation) of that bone, component space, reference pose."""
    t, q = bone_tm
    inv = qconj(q)
    return qrot(inv, _sub(point, t)), q_z_to(qrot(inv, normal))


AT = ('mid', 'rest')


def plan(rest, bone, bone_tm, thigh_l, thigh_r, clear_cm, strength_hz, chain, at='mid', groups=None):
    """The side confiners of one chain: [{'name', 'bone', 'side', 'offset_cm', 'translation', 'rotation_xyzw',
    'strength_hz', 'particles'}], a side with no particle left out; [] when the mid-plane cannot be found or no part
    is clear on either side. at: where each side's plane lies (module doc); offset_cm is its distance from the
    mid-plane toward its side. groups: {particle: part id} for the by-part policy (sides)."""
    if at not in AT:
        raise ValueError('confine at must be one of %s, got %r' % (AT, at))
    mp = mid_plane(thigh_l, thigh_r)
    if mp is None:
        return []
    point, lat = mp
    out = []
    for side, parts in sorted(sides(rest, point, lat, clear_cm, groups).items()):
        if not parts:
            continue
        normal = lat if side == 'r' else [-c for c in lat]
        offset = 0.0
        if at == 'rest':
            offset = max(0.0, min(_dot(_sub(rest[p], point), normal) for p in parts) - clear_cm)
        tr, rot = plane_local(bone_tm, [point[i] + normal[i] * offset for i in range(3)], normal)
        out.append({'name': 'confine_%s_%s' % (chain, side), 'bone': bone, 'side': side,
                    'offset_cm': round(offset, 2),
                    'translation': [round(v, 4) for v in tr], 'rotation_xyzw': [round(v, 6) for v in rot],
                    'strength_hz': float(strength_hz), 'particles': parts})
    return out


def check(spec):
    """A behaviour's confine entry: {'strength_hz': > 0[, 'at': 'mid' | 'rest']}. Raises ValueError otherwise."""
    if 'strength_hz' not in spec or not set(spec) <= {'strength_hz', 'at'}:
        raise ValueError('confine needs strength_hz and optionally at, has %s' % sorted(spec))
    v = spec['strength_hz']
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or v <= 0.0:
        raise ValueError('confine strength_hz must be a positive number, got %r' % (v,))
    if spec.get('at', 'mid') not in AT:
        raise ValueError('confine at must be one of %s, got %r' % (AT, spec.get('at')))
