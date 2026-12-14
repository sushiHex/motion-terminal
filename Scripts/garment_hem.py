"""A skinned garment kept over the limbs it covers when they swing: a pose-driven corrective, drawn only.

Issue #107. A garment that is plain skin (no cloth, no garment bones) rides a blend of the bones under it; shorts ride
both thighs' twist bones, the crotch of the panels about half on each. When the legs split in a walk (one thigh forward,
the other back), the cloth between them is drawn at the average of two thighs that went opposite ways, and the skin of
each inner thigh, which follows its own thigh, comes out through it, front and back; the hem cuts across the forward
thigh. Neither limb's angle alone shows it (each thigh swung by itself, the other at reference, stays covered). Hiding
the covered skin cannot fix it (the skin that comes through includes skin no garment covers at rest), and one set of
skin weights cannot be right at every split. This draws the garment pushed clear of the skin as a function of the limbs'
angles, the way a pose-driven corrective blend shape does, with nothing in any asset edited: one shape per node of a
grid over the limbs' swing angles (an external morph set, UHeroDynamicsTools.SetVertexOffsets, as the belt flare and the
plate yield are drawn), and every tick the nodes around the pose's angles weighed (SetVertexOffsetWeights, multilinear).

    python Scripts/garment_hem.py --hero <Rig> --build       # editor up (PowerShell: no Git Bash path mangling):
                                                             # probe the mesh, then plan; read-only on the asset
    python Scripts/garment_hem.py --hero <Rig> --plan        # no editor: plan from the probe's record
    python Scripts/garment_hem.py --hero <Rig> --measure <review dir> [...]   # no editor: the take's poke-through
                                                             # before and after, from its samples

The profile says which body has it and how (secondary.garment_hem; absent: nothing is drawn, nothing changes):
    {"garment_slots": [the garment's material slots], "clear_cm": 0.3, "min_deg": -30, "max_deg": 60, "step_deg": 15,
     "falloff_cm": 4.0, "why": "..."}
The limbs are the profile's thigh roles, each swung about its parent (the pelvis role) toward the body's front (the
foot role to the ball role); a limb's axis runs from its bone to its calf role. The sections the garment covers (cast
from a limb's axis, within COVER_CM outside their limb-weighted vertices at rest) are the skin it keeps covered.

The record (the probe, Saved/MotionTerminalTests/hem_<Rig>.json): the mesh's vertices around the limbs, LOD 0 as the
imported model holds them (UHeroDynamicsTools.SectionSkin, one read per bone for each vertex's exact weights), their
sections, material slots and triangles, the reference pose and the skeleton's parents. The plan (hem_spec_<Rig>.json,
keyed by a digest of the record and the profile entry): per grid node, each garment vertex's offset in the reference
pose. A node's pose: each limb (and every bone under it) turned by its node angle about the axis square to its
reference direction and the body's front, at its joint, the rest of the skeleton at reference. Skinned there, every
under vertex is cast outward from its limb's axis; where the ray meets a garment triangle closer than the vertex plus
clear_cm (never asking more than the vertex had at rest), the triangle's corners are pushed out along the ray by the
shortfall (carried to the reference pose through the corner's own skinning matrix: a morph is added before skinning),
repeated until nothing is short; the push is spread over the garment within falloff_cm (linear) so it bulges instead of
folding, and each grid cell's centre is checked with the blend the driver draws there (any shortfall added to the
cell's corners).
"""
import hashlib
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

ENTRY = 'garment_hem'
DEFAULTS = {'clear_cm': 0.3, 'min_deg': -30.0, 'max_deg': 60.0, 'step_deg': 15.0, 'falloff_cm': 4.0}
LIMIT_DEG = 150.0          # no rung reaches past this either way
MAX_SETS = 128             # grid nodes (each a morph set on the component)
PUSH_MAX_CM = 8.0          # no garment vertex is drawn farther than this from where it is skinned
RAY_REACH_CM = 6.0         # a garment surface farther than this from an under vertex along its ray is not over it
COVER_CM = 3.0             # at rest, a garment surface this close outside a vertex covers it
COVER_MIN = 20             # a section covers another when it covers at least this many of its limb vertices
LIMB_SHARE = 0.5           # a vertex is the limb's when at least this share of its weight is on the limb's bones (skin
                           # riding mostly the parent moves with a garment that rides it too)
AMPLIFY_MAX = 2.0          # a corner whose skinning shrinks a push more than this (a blend of bones turned apart) is
                           # pushed no farther in the reference pose than this times the push asked
TOL_CM = 0.02              # shortfalls under this are met
ITERATIONS = 8
H_BIN_CM = 2.0
PHI_BIN_DEG = 10.0
SET_BASE = 0x4800          # the external morph sets: SET_BASE + the node's index in the grid
MIN_SET_CM = 0.05          # a node whose offsets are all shorter than this draws nothing (no set)
MATCH_CM = 0.01            # a render vertex this near a recorded position is that vertex (the record rounds to 0.001)
REACH_ABOVE_CM = 15.0      # the probe's box: above the limb's joint,
REACH_PAD_CM = 25.0        # and this far around the limb's segment




# ---- transforms: [x, y, z, qx, qy, qz, qw], component space -------------------------------------------------------

def _sub(a, b):
    return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]


def _add(a, b):
    return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]


def _scale(a, s):
    return [a[0] * s, a[1] * s, a[2] * s]


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def _norm(a):
    n = math.sqrt(_dot(a, a))
    return [x / n for x in a] if n > 1e-12 else [0.0, 0.0, 0.0]


def _qmul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return [aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz]


def _conj(q):
    return [-q[0], -q[1], -q[2], q[3]]


def _qrot(q, v):
    x, y, z, w = q
    t = [2.0 * (y * v[2] - z * v[1]), 2.0 * (z * v[0] - x * v[2]), 2.0 * (x * v[1] - y * v[0])]
    return [v[0] + w * t[0] + (y * t[2] - z * t[1]), v[1] + w * t[1] + (z * t[0] - x * t[2]),
            v[2] + w * t[2] + (x * t[1] - y * t[0])]


def _axis_angle(axis, rad):
    s = math.sin(rad / 2.0)
    a = _norm(axis)
    return [a[0] * s, a[1] * s, a[2] * s, math.cos(rad / 2.0)]


def _qnorm(q):
    n = math.sqrt(sum(x * x for x in q))
    return [x / n for x in q]


def compose(a, b):
    """a then b in a's frame: the transform of a child whose local transform is b under a parent at a."""
    return _add(a[:3], _qrot(a[3:], b[:3])) + _qnorm(_qmul(a[3:], b[3:]))


def inverse(a):
    qi = _conj(a[3:])
    return _scale(_qrot(qi, a[:3]), -1.0) + qi


def _qmat(q):
    x, y, z, w = q
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]


def _mv(m, v):
    return [m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2], m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
            m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2]]


def _minv(m):
    a, b, c = m
    det = a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) + a[2] * (b[0] * c[1] - b[1] * c[0])
    if abs(det) < 1e-9:
        raise ValueError('a skinning matrix is singular (det %.3g)' % det)
    inv = [[(b[1] * c[2] - b[2] * c[1]), -(a[1] * c[2] - a[2] * c[1]), (a[1] * b[2] - a[2] * b[1])],
           [-(b[0] * c[2] - b[2] * c[0]), (a[0] * c[2] - a[2] * c[0]), -(a[0] * b[2] - a[2] * b[0])],
           [(b[0] * c[1] - b[1] * c[0]), -(a[0] * c[1] - a[1] * c[0]), (a[0] * b[1] - a[1] * b[0])]]
    return [[x / det for x in row] for row in inv]


def fill_tms(tms, ref_tms, parents, bones):
    """tms with every bone of `bones` it lacks posed from its nearest posed ancestor, carried as at reference (a bone
    the samples did not record, a twist bone under the thigh: its own animation, if any, is not known). Returns (tms,
    [bones so carried]). Raises for a bone with no posed ancestor."""
    out, carried = dict(tms), []

    def get(b):
        if b in out:
            return out[b]
        p = parents.get(b)
        if p is None:
            raise ValueError('bone %s: no posed ancestor in the frame' % b)
        pt = get(p)
        out[b] = compose(pt, compose(inverse(ref_tms[p]), ref_tms[b]))
        carried.append(b)
        return out[b]

    for b in bones:
        get(b)
    return out, sorted(set(carried))


def bone_motion(b, ref_tms, tms):
    """(R, t): bone b carries a point at p in the reference pose to R p + t."""
    r = _qmat(_qmul(tms[b][3:], _conj(ref_tms[b][3:])))
    return r, _sub(tms[b][:3], _mv(r, ref_tms[b][:3]))


def skin_matrix(weights, ref_tms, tms, cache=None):
    """(M, t): a vertex at p in the reference pose is drawn at M p + t (linear blend skinning). cache: {bone: (R, t)}
    of this pose, filled as read."""
    m = [[0.0] * 3 for _ in range(3)]
    t = [0.0, 0.0, 0.0]
    for b, w in weights.items():
        got = cache.get(b) if cache is not None else None
        if got is None:
            got = bone_motion(b, ref_tms, tms)
            if cache is not None:
                cache[b] = got
        r, tb = got
        for i in range(3):
            for j in range(3):
                m[i][j] += w * r[i][j]
            t[i] += w * tb[i]
    return m, t


# ---- the limbs ------------------------------------------------------------------------------------------------------

def entry_of(profile):
    """The profile's secondary.garment_hem with the defaults filled, checked; None without one."""
    got = ((profile or {}).get('secondary') or {}).get(ENTRY)
    if not got:
        return None
    e = dict(DEFAULTS, **got)
    for k in DEFAULTS:
        v = e[k]
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
            raise ValueError('secondary.%s.%s must be a finite number, got %r' % (ENTRY, k, v))
    if not (e['step_deg'] > 0 and -LIMIT_DEG <= e['min_deg'] <= 0.0 <= e['max_deg'] <= LIMIT_DEG
            and e['clear_cm'] >= 0 and e['falloff_cm'] >= 0):
        raise ValueError('secondary.%s: want step_deg > 0, -%s <= min_deg <= 0 <= max_deg <= %s, clear_cm and '
                         'falloff_cm >= 0: %r' % (ENTRY, LIMIT_DEG, LIMIT_DEG, got))
    if len(rung_degs(e)) ** 2 > MAX_SETS:
        raise ValueError('secondary.%s: %d rungs per thigh make more than %d grid nodes' % (
            ENTRY, len(rung_degs(e)), MAX_SETS))
    slots = e.get('garment_slots')
    if not slots or not isinstance(slots, list) or not all(isinstance(s, str) and s for s in slots):
        raise ValueError('secondary.%s.garment_slots must be a list of the garment\'s material slot names, got %r'
                         % (ENTRY, slots))
    return e


def rung_degs(entry):
    """The rung angles from min_deg to max_deg by step_deg, 0 among them."""
    lo, hi, st = float(entry['min_deg']), float(entry['max_deg']), float(entry['step_deg'])
    neg = []
    d = 0.0
    while d - st >= lo - 1e-9:
        d -= st
        neg.append(round(d, 6))
    pos = []
    d = 0.0
    while d + st <= hi + 1e-9:
        d += st
        pos.append(round(d, 6))
    return sorted(neg) + [0.0] + pos


def limbs(profile):
    """[{'side', 'limb', 'child', 'parent', 'foot', 'ball'}] from the profile's roles: each thigh, its calf, the pelvis,
    and the foot and ball that say where the front is. Raises for a role missing."""
    roles = profile.get('roles') or {}
    out = []
    for s in ('l', 'r'):
        want = {'limb': 'thigh_' + s, 'child': 'calf_' + s, 'parent': 'pelvis', 'foot': 'foot_' + s,
                'ball': 'ball_' + s}
        got = {k: roles.get(r) for k, r in want.items()}
        missing = [want[k] for k, v in got.items() if not v]
        if missing:
            raise ValueError('%s: the garment hem needs the roles %s' % (profile.get('rig'), missing))
        out.append(dict(got, side=s))
    return out


def subtree(parents, root):
    """root and every bone under it."""
    kids = {}
    for b, p in parents.items():
        kids.setdefault(p, []).append(b)
    out, todo = [], [root]
    while todo:
        b = todo.pop()
        out.append(b)
        todo += sorted(kids.get(b, ()))
    return sorted(out)


def limb_frame(limb, ref_tms):
    """The limb's swing in its parent's frame: {'axis' (the swing axis, square to the limb's reference direction and
    the body's front, parent-local), 'a0' (the limb's reference direction, parent-local), 'axis_cs' (the axis in
    component space at reference)}. A positive angle swings the limb toward the front (flexion)."""
    a0 = _norm(_sub(ref_tms[limb['child']][:3], ref_tms[limb['limb']][:3]))
    fwd = _sub(ref_tms[limb['ball']][:3], ref_tms[limb['foot']][:3])
    fwd = _norm(_sub(fwd, _scale(a0, _dot(fwd, a0))))
    axis = _norm(_cross(a0, fwd))
    if _dot(axis, axis) < 0.5:
        raise ValueError('%s: the front (foot to ball) runs along the limb: no swing axis' % limb['limb'])
    pq = ref_tms[limb['parent']][3:]
    return {'axis': _qrot(_conj(pq), axis), 'a0': _qrot(_conj(pq), a0), 'axis_cs': axis}


def limb_angle(frame, limb, tms):
    """The limb's signed swing (deg) this frame: its direction in the parent's frame, about the frame's axis, from its
    reference direction (positive toward the front); None when a bone is not in tms."""
    if any(limb[k] not in tms for k in ('limb', 'child', 'parent')):
        return None
    a = _qrot(_conj(tms[limb['parent']][3:]), _sub(tms[limb['child']][:3], tms[limb['limb']][:3]))
    e = frame['axis']
    a0 = frame['a0']
    a0p = _sub(a0, _scale(e, _dot(a0, e)))
    ap = _sub(a, _scale(e, _dot(a, e)))
    return math.degrees(math.atan2(_dot(e, _cross(a0p, ap)), _dot(a0p, ap)))


def canonical_tms(ref_tms, parents, lims, frames, degs):
    """The reference pose with each limb and every bone under it turned by its angle (deg) about its swing axis at its
    joint (a grid node's pose). The limbs' subtrees must not overlap."""
    out = dict(ref_tms)
    for limb, frame, deg in zip(lims, frames, degs):
        q = _axis_angle(frame['axis_cs'], math.radians(deg))
        pivot = ref_tms[limb['limb']][:3]
        for b in subtree(parents, limb['limb']):
            if b in ref_tms:
                t = ref_tms[b]
                out[b] = _add(pivot, _qrot(q, _sub(t[:3], pivot))) + _qnorm(_qmul(q, t[3:]))
    return out


def rung_weights(degs, deg):
    """{rung index: weight} drawing angle deg: the two rungs either side, linearly (clamped to the ends)."""
    if deg <= degs[0]:
        return {0: 1.0}
    if deg >= degs[-1]:
        return {len(degs) - 1: 1.0}
    for k in range(len(degs) - 1):
        if degs[k] <= deg <= degs[k + 1]:
            t = (deg - degs[k]) / (degs[k + 1] - degs[k])
            return {k: 1.0 - t, k + 1: t}
    raise ValueError('angle %r not within the rungs' % deg)


# ---- the mesh around the limbs ------------------------------------------------------------------------------------

def vertices(record):
    """[{'id': (section index in the record, vertex), 'section', 'slot', 'p', 'w'}] and [(id, id, id)] triangles."""
    verts, tris = [], []
    for si, s in enumerate(record['sections']):
        for i, (p, w) in enumerate(zip(s['xyz'], s['w'])):
            verts.append({'id': (si, i), 'section': s['section'], 'slot': s.get('slot', ''), 'p': list(p),
                          'w': dict(w)})
        tris += [tuple((si, i) for i in t) for t in s['tris']]
    return verts, tris


def share(w, bones):
    return sum(v for b, v in w.items() if b in bones)


class Posed:
    """The record's vertices drawn at one pose, with optional reference-pose offsets on some of them."""

    def __init__(self, verts, ref_tms, tms, offsets=None):
        self.p, self.m = {}, {}
        cache = {}
        for v in verts:
            m, t = skin_matrix(v['w'], ref_tms, tms, cache)
            d = (offsets or {}).get(v['id'])
            q = _add(v['p'], d) if d else v['p']
            self.p[v['id']] = _add(_mv(m, q), t)
            self.m[v['id']] = m


def _axis_coords(p, o, d, u, w):
    r = _sub(p, o)
    h = _dot(r, d)
    rad = _sub(r, _scale(d, h))
    return h, math.atan2(_dot(rad, w), _dot(rad, u)), math.sqrt(_dot(rad, rad))


def _basis(d):
    u = _norm(_cross(d, [0.0, 0.0, 1.0] if abs(d[2]) < 0.9 else [1.0, 0.0, 0.0]))
    return u, _cross(d, u)


def _ray_tri(o, d, a, b, c):
    e1, e2 = _sub(b, a), _sub(c, a)
    pv = _cross(d, e2)
    det = _dot(e1, pv)
    if abs(det) < 1e-12:
        return None
    inv = 1.0 / det
    tv = _sub(o, a)
    u = _dot(tv, pv) * inv
    if u < -1e-6 or u > 1 + 1e-6:
        return None
    qv = _cross(tv, e1)
    v = _dot(d, qv) * inv
    if v < -1e-6 or u + v > 1 + 1e-6:
        return None
    t = _dot(e2, qv) * inv
    return t if t > 0 else None


class Cover:
    """Garment triangles at one pose, binned around the limb's axis (o, d), for radial casts."""

    def __init__(self, tris, pos, o, d):
        self.o, self.d = o, d
        self.u, self.w = _basis(d)
        self.tris, self.pos = tris, pos
        self.bins = {}
        pb = math.radians(PHI_BIN_DEG)
        for k, t in enumerate(tris):
            cs = [_axis_coords(pos[i], o, d, self.u, self.w) for i in t]
            if min(c[2] for c in cs) < 0.5:
                continue
            phis = [cs[0][1]]
            for c in cs[1:]:
                f = c[1]
                while f - phis[0] > math.pi:
                    f -= 2 * math.pi
                while f - phis[0] < -math.pi:
                    f += 2 * math.pi
                phis.append(f)
            for hb in range(int(math.floor(min(c[0] for c in cs) / H_BIN_CM)),
                            int(math.floor(max(c[0] for c in cs) / H_BIN_CM)) + 1):
                for fb in range(int(math.floor(min(phis) / pb)), int(math.floor(max(phis) / pb)) + 1):
                    key = (hb, (fb % int(round(360.0 / PHI_BIN_DEG))))
                    self.bins.setdefault(key, []).append(k)

    def cast(self, p, reach=RAY_REACH_CM):
        """(gap, triangle index, ray direction) for a point: its ray from the axis outward meets the garment at its
        radius plus gap (gap < 0: the point is outside the garment), the outermost meeting within reach; None when the
        ray meets no garment there."""
        h, phi, r = _axis_coords(p, self.o, self.d, self.u, self.w)
        if r < 0.5:
            return None
        o = _add(self.o, _scale(self.d, h))
        ray = _norm(_sub(p, o))
        pb = math.radians(PHI_BIN_DEG)
        key = (int(math.floor(h / H_BIN_CM)), int(math.floor(phi / pb)) % int(round(360.0 / PHI_BIN_DEG)))
        best = None
        for k in self.bins.get(key, ()):
            a, b, c = (self.pos[i] for i in self.tris[k])
            t = _ray_tri(o, ray, a, b, c)
            if t is None or abs(t - r) > reach:
                continue
            if best is None or t > best[0]:
                best = (t, k)
        if best is None:
            return None
        return best[0] - r, best[1], ray


def axis_at(limb, tms):
    o = tms[limb['limb']][:3]
    return o, _norm(_sub(tms[limb['child']][:3], o))


def classify(record, profile_limbs, ref_tms, parents, slots):
    """Which sections are the garment (those of the profile's garment_slots) and which the limbs' skin under it: the
    sections the garment covers at rest, i.e. cast from a limb's axis at least COVER_MIN of their limb vertices meet the
    garment within COVER_CM outside them. Returns {'garment': [section], 'under': [section], 'covers': {'a>b':
    count}}."""
    verts, tris = vertices(record)
    by_id = {v['id']: v for v in verts}
    garment = sorted({v['section'] for v in verts if v['slot'] in set(slots)})
    if not garment:
        raise ValueError('no section of the record is in the garment slots %s (slots: %s)'
                         % (slots, sorted({v['slot'] for v in verts})))
    covers = {}
    for limb in profile_limbs:
        lb = set(subtree(parents, limb['limb']))
        o, d = axis_at(limb, ref_tms)
        pos = {v['id']: v['p'] for v in verts}
        for a in garment:
            ta = [t for t in tris if by_id[t[0]]['section'] == a]
            if not ta:
                continue
            cov = Cover(ta, pos, o, d)
            for v in verts:
                if v['section'] in garment or share(v['w'], lb) < LIMB_SHARE:
                    continue
                got = cov.cast(v['p'], COVER_CM)
                if got and 0.0 <= got[0] <= COVER_CM:
                    covers[(a, v['section'])] = covers.get((a, v['section']), 0) + 1
    under = sorted({b for (a, b), n in covers.items() if n >= COVER_MIN})
    return {'garment': garment, 'under': under, 'covers': {'%s>%s' % k: n for k, n in sorted(covers.items())}}


# ---- the shortfall and the push -------------------------------------------------------------------------------------

class Scene:
    """What the plan and the measure test: the garment's vertices and triangles, and per limb its under vertices (the
    covered sections' vertices weighted on the limb) with their gaps at rest."""

    def __init__(self, record, cls, lims, ref_tms, parents):
        verts, tris = vertices(record)
        gsec, usec = set(cls['garment']), set(cls['under'])
        self.garment = {v['id'] for v in verts if v['section'] in gsec}
        self.tris = [t for t in tris if t[0] in self.garment]
        self.ref_tms = ref_tms
        self.limbs = []
        keep = set(self.garment)
        for limb in lims:
            lb = set(subtree(parents, limb['limb']))
            under = [v for v in verts if v['section'] in usec and share(v['w'], lb) >= LIMB_SHARE]
            keep |= {v['id'] for v in under}
            self.limbs.append({'limb': limb, 'under': under})
        self.verts = [v for v in verts if v['id'] in keep]
        rest = {v['id']: v['p'] for v in self.verts}
        for lm in self.limbs:
            o, d = axis_at(lm['limb'], ref_tms)
            cov = Cover(self.tris, rest, o, d)
            lm['rest'] = {}
            for v in lm['under']:
                got = cov.cast(v['p'])
                if got is not None:
                    lm['rest'][v['id']] = got[0]

    def shortfalls(self, tms, clear_cm, offsets=None):
        """At one pose, the garment drawn with `offsets`: per limb [(under id, shortfall cm, triangle, ray, depth)] for
        every under vertex whose ray from the limb's axis meets the garment less than its target outside it (target:
        clear_cm, or its own gap at rest when that was less). depth > 0: the vertex is drawn through the garment.
        Returns ([per limb list], posed)."""
        posed = Posed(self.verts, self.ref_tms, tms, offsets)
        out = []
        for lm in self.limbs:
            o, d = axis_at(lm['limb'], tms)
            cov = Cover(self.tris, posed.p, o, d)
            got = []
            for v in lm['under']:
                hit = cov.cast(posed.p[v['id']])
                if hit is None:
                    continue
                gap, k, ray = hit
                want = min(clear_cm, lm['rest'].get(v['id'], clear_cm))
                if gap < want - TOL_CM:
                    got.append((v['id'], want - gap, self.tris[k], ray, -gap))
            out.append(got)
        return out, posed


def push(offsets, short, posed):
    """Offsets with each shortfall's triangle corners pushed out along its ray by the shortfall (posed space, carried
    to the reference pose through each corner's skinning matrix: a morph is added before skinning), the largest push
    per corner kept, no offset longer than PUSH_MAX_CM. In place."""
    want = {}
    for _v, amount, tri, ray, _depth in short:
        for g in tri:
            if g not in want or amount > want[g][0]:
                want[g] = (amount, ray)
    for g, (amount, ray) in want.items():
        d = _mv(_minv(posed.m[g]), _scale(ray, amount))
        n = math.sqrt(_dot(d, d))
        if n > AMPLIFY_MAX * amount:
            d = _scale(d, AMPLIFY_MAX * amount / n)
        offsets[g] = _cap(_add(offsets.get(g, [0.0, 0.0, 0.0]), d))
    return offsets


def _cap(d):
    n = math.sqrt(_dot(d, d))
    return _scale(d, PUSH_MAX_CM / n) if n > PUSH_MAX_CM else d


def spread(offsets, verts, tris, falloff_cm):
    """Each pushed garment vertex's offset spread to the garment vertices around it (shortest path over the triangles'
    edges at rest, linear to nothing at falloff_cm), the largest kept per vertex: a bulge, not a fold."""
    if falloff_cm <= 0 or not offsets:
        return dict(offsets)
    import heapq
    pos = {v['id']: v['p'] for v in verts}
    nbr = {}
    for t in tris:
        for a, b in ((t[0], t[1]), (t[1], t[2]), (t[2], t[0])):
            dist = math.dist(pos[a], pos[b])
            nbr.setdefault(a, []).append((b, dist))
            nbr.setdefault(b, []).append((a, dist))
    out = dict(offsets)
    for g, off in offsets.items():
        if _dot(off, off) <= 0:
            continue
        seen = {g: 0.0}
        heap = [(0.0, g)]
        while heap:
            s, a = heapq.heappop(heap)
            if s > seen.get(a, 1e9):
                continue
            for b, dl in nbr.get(a, ()):
                ns = s + dl
                if ns < falloff_cm and ns < seen.get(b, 1e9):
                    seen[b] = ns
                    heapq.heappush(heap, (ns, b))
        for b, s in seen.items():
            if b == g:
                continue
            cand = _scale(off, 1.0 - s / falloff_cm)
            cur = out.get(b)
            if cur is None or _dot(cand, cand) > _dot(cur, cur):
                out[b] = cand
    return out


def _blend(nodes, weights):
    out = {}
    for k, w in weights.items():
        if w <= 0:
            continue
        for g, d in nodes[k].items():
            out[g] = _add(out.get(g, [0.0, 0.0, 0.0]), _scale(d, w))
    return out


def _flat(short):
    return [s for per in short for s in per]


def _depths(short):
    """{'poking': under vertices drawn through the garment, 'max_cm': the deepest, 'short': vertices short of their
    clearance}."""
    deep = [s[4] for s in short if s[4] > 0]
    return {'poking': len(deep), 'max_cm': round(max(deep), 3) if deep else 0.0, 'short': len(short)}


def grid(degs_per_limb):
    """Every node of the grid over the limbs' rungs: [tuple of rung indices], the first limb slowest."""
    out = [()]
    for degs in degs_per_limb:
        out = [n + (i,) for n in out for i in range(len(degs))]
    return out


def node_weights(degs_per_limb, angles):
    """{node: weight} drawing the limbs' angles: the product of each limb's two neighbouring rungs' linear weights
    (multilinear over the grid; clamped at its ends)."""
    out = {(): 1.0}
    for degs, a in zip(degs_per_limb, angles):
        w = rung_weights(degs, a)
        out = {n + (i,): wn * wi for n, wn in out.items() for i, wi in w.items()}
    return out


def plan_grid(scene, frames, degs_per_limb, entry, parents, log=None):
    """The offsets at every grid node: the pose with each limb turned by its node angle, the garment pushed until no
    under vertex is short of its clearance, spread; then each cell's centre checked with the blend the driver draws
    there, any shortfall added to the cell's corners. Returns {'nodes': {node: {id: offset}}, 'table': [rows]}."""
    lims = [lm['limb'] for lm in scene.limbs]
    ref = scene.ref_tms
    clear = entry['clear_cm']

    def pose(angles):
        return canonical_tms(ref, parents, lims, frames, angles)

    nodes, table = {}, []
    for n in grid(degs_per_limb):
        angles = [degs_per_limb[i][k] for i, k in enumerate(n)]
        tms = pose(angles)
        offs = {}
        short, posed = scene.shortfalls(tms, clear)
        before = _depths(_flat(short))
        for _ in range(ITERATIONS):
            if not _flat(short):
                break
            push(offs, _flat(short), posed)
            short, posed = scene.shortfalls(tms, clear, offs)
        nodes[n] = spread(offs, scene.verts, scene.tris, entry['falloff_cm'])
        table.append({'node': list(n), 'degs': angles, 'before': before})
    cells = [n for n in grid([d[:-1] for d in degs_per_limb])] if all(len(d) > 1 for d in degs_per_limb) else []
    for _ in range(2):
        for c in cells:
            corners = grid([[0, 1]] * len(c))
            corners = [tuple(ci + di for ci, di in zip(c, d)) for d in corners]
            angles = [(degs_per_limb[i][c[i]] + degs_per_limb[i][c[i] + 1]) / 2.0 for i in range(len(c))]
            tms = pose(angles)
            short, posed = scene.shortfalls(tms, clear, _blend(nodes, {k: 1.0 / len(corners) for k in corners}))
            if _flat(short):
                extra = push({}, _flat(short), posed)
                for k in corners:
                    for g, dv in extra.items():
                        nodes[k][g] = _cap(_add(nodes[k].get(g, [0.0, 0.0, 0.0]), dv))
    for row in table:
        n = tuple(row['node'])
        short, _p = scene.shortfalls(pose(row['degs']), clear, nodes[n])
        row['after'] = _depths(_flat(short))
        row['pushed'] = len(nodes[n])
        row['max_offset_cm'] = round(max((math.sqrt(_dot(o, o)) for o in nodes[n].values()), default=0.0), 3)
        if log:
            log(row)
    centres = []
    for c in cells:
        corners = [tuple(ci + di for ci, di in zip(c, d)) for d in grid([[0, 1]] * len(c))]
        angles = [(degs_per_limb[i][c[i]] + degs_per_limb[i][c[i] + 1]) / 2.0 for i in range(len(c))]
        short, _p = scene.shortfalls(pose(angles), clear, _blend(nodes, {k: 1.0 / len(corners) for k in corners}))
        centres.append({'degs': angles, 'after': _depths(_flat(short))})
    return {'nodes': nodes, 'table': table, 'centres': centres}


# ---- the plan as the drivers draw it ------------------------------------------------------------------------------

def digest(record, entry):
    h = hashlib.sha256()
    h.update(json.dumps({'record': record, 'entry': {k: entry[k] for k in sorted(entry) if k != 'why'}},
                        sort_keys=True).encode('utf-8'))
    return h.hexdigest()[:16]


def plan(record, profile, log=None):
    """The corrective for a body: the grid over its limbs' angles (every limb's rungs), the offsets at each node, as a
    spec the drivers draw: {'digest', 'match_cm', 'garment', 'under', 'covers', 'limbs': [{'side', 'limb', 'child',
    'parent', 'axis', 'a0', 'degs'}], 'ids', 'positions', 'sets': [{'node', 'degs', 'set', 'offsets'}], 'bones',
    'table', 'centres'}. The limbs share one grid because a garment over both (shorts) is skinned on both: one swung
    forward and the other back pull the garment between them apart, which neither limb's angle alone shows."""
    entry = entry_of(profile)
    if entry is None:
        raise ValueError('%s: no secondary.%s in the profile' % (profile.get('rig'), ENTRY))
    ref_tms, parents = record['ref_tms'], record['parents']
    ls = limbs(profile)
    cls = classify(record, ls, ref_tms, parents, entry['garment_slots'])
    if not cls['under']:
        raise ValueError('%s: the garment slots %s cover none of the limbs\' skin at rest (covers %s)'
                         % (profile.get('rig'), entry['garment_slots'], cls['covers']))
    scene = Scene(record, cls, ls, ref_tms, parents)
    frames = [limb_frame(lm, ref_tms) for lm in ls]
    degs = [rung_degs(entry) for _ in ls]
    got = plan_grid(scene, frames, degs, entry, parents, log)
    by_id = {v['id']: v for v in scene.verts}
    # one id per position: SetVertexOffsets moves every render vertex at a position (a seam's copies alike) and the
    # first request there takes them all, a second at the same place would find nothing (and fail the set-up)
    ids, seen = [], {}
    for g in sorted({g for offs in got['nodes'].values() for g in offs}):
        key = tuple(round(x, 4) for x in by_id[g]['p'])
        if key in seen:
            continue
        seen[key] = g
        ids.append(g)
    sets = []
    for k, n in enumerate(grid(degs)):
        offs = got['nodes'][n]
        if not any(_dot(o, o) >= MIN_SET_CM ** 2 for o in offs.values()):
            continue                    # nothing worth drawing (and a set all under the morph precision is refused)
        sets.append({'node': list(n), 'degs': [degs[i][j] for i, j in enumerate(n)], 'set': SET_BASE + k,
                     'offsets': [[round(x, 4) for x in offs.get(g, [0.0, 0.0, 0.0])] for g in ids]})
    out = {'digest': digest(record, entry), 'match_cm': MATCH_CM, 'garment': cls['garment'], 'under': cls['under'],
           'covers': cls['covers'], 'ids': [list(g) for g in ids],
           'positions': [[round(x, 4) for x in by_id[g]['p']] for g in ids], 'sets': sets,
           'limbs': [dict({k: lm[k] for k in ('side', 'limb', 'child', 'parent')}, axis=f['axis'], a0=f['a0'],
                          degs=d) for lm, f, d in zip(ls, frames, degs)],
           'bones': sorted({lm[k] for lm in ls for k in ('limb', 'child', 'parent')}),
           'table': got['table'], 'centres': got['centres']}
    if not sets:
        raise ValueError('%s: no grid node draws anything (the garment covers the skin at every node): nothing to set; '
                         'drop secondary.%s' % (profile.get('rig'), ENTRY))
    verts, _tris = vertices(record)
    clash = matched_elsewhere(out, verts)
    if clash:
        raise ValueError('a drawn position matches a vertex of another section within %.3f cm (it would move too): %s'
                         % (MATCH_CM, clash[:5]))
    return out


def matched_elsewhere(spec, verts):
    """Positions of the spec a vertex outside the garment sections may lie within MATCH_CM of (SetVertexOffsets moves
    every render vertex at a position; the record rounds positions to 0.001, so the check reaches that much farther):
    [(position, section)]."""
    reach = MATCH_CM + 0.001 * math.sqrt(3.0)
    cells = {}
    for v in verts:
        if v['section'] in spec['garment']:
            continue
        cells.setdefault(tuple(int(math.floor(c / 0.5)) for c in v['p']), []).append(v)
    out = []
    for p in spec['positions']:
        key = tuple(int(math.floor(c / 0.5)) for c in p)
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for dz in (-1, 0, 1):
                    for v in cells.get((key[0] + dx, key[1] + dy, key[2] + dz), ()):
                        if math.dist(v['p'], p) <= reach:
                            out.append((p, v['section']))
    return out


def frame_weights(spec, tms):
    """This frame's drawing: {'degs': {side: angle}, 'sets': [set ids], 'weights': [...]} (every set of the spec, the
    nodes around the limbs' angles weighed, the rest at 0); None when a bone is not in tms."""
    angles = []
    for lm in spec['limbs']:
        a = limb_angle({'axis': lm['axis'], 'a0': lm['a0']}, lm, tms)
        if a is None:
            return None
        angles.append(a)
    w = node_weights([lm['degs'] for lm in spec['limbs']], angles)
    return {'degs': {lm['side']: round(a, 3) for lm, a in zip(spec['limbs'], angles)},
            'sets': [s['set'] for s in spec['sets']],
            'weights': [round(w.get(tuple(s['node']), 0.0), 6) for s in spec['sets']]}


def drawn_offsets(spec, weights):
    """{id: offset} the sets draw at the weights frame_weights gave."""
    out = {}
    for s, w in zip(spec['sets'], weights):
        if w <= 0:
            continue
        for g, o in zip(spec['ids'], s['offsets']):
            out[tuple(g)] = _add(out.get(tuple(g), [0.0, 0.0, 0.0]), _scale(o, w))
    return out


# ---- the measure on a take -----------------------------------------------------------------------------------------

def measure_frames(record, spec, profile, frames):
    """Per frame [(k, tms)]: the limbs' angles, and per limb the under vertices drawn through the garment as skinned
    (before) and as the spec draws them (after). [{'k', 'carried', 'degs', side: {'before', 'after'}}]."""
    ref_tms, parents = record['ref_tms'], record['parents']
    ls = limbs(profile)
    scene = Scene(record, {'garment': spec['garment'], 'under': spec['under']}, ls, ref_tms, parents)
    needed = sorted({b for v in scene.verts for b in v['w']} | set(spec['bones']))
    out = []
    for k, tms0 in frames:
        tms, carried = fill_tms(tms0, ref_tms, parents, needed)
        fw = frame_weights(spec, tms)
        before, _p = scene.shortfalls(tms, 0.0)
        after, _p = scene.shortfalls(tms, 0.0, drawn_offsets(spec, fw['weights']))
        row = {'k': k, 'carried': carried, 'degs': fw['degs']}
        for lm, b, a in zip(ls, before, after):
            row[lm['side']] = {'before': _depths(b), 'after': _depths(a)}
        out.append(row)
    return out


# ---- files ------------------------------------------------------------------------------------------------------

def record_path(rig):
    import dyn_hero
    return os.path.join(dyn_hero.RECORDS, 'hem_%s.json' % rig)


def spec_path(rig):
    import dyn_hero
    return os.path.join(dyn_hero.RECORDS, 'hem_spec_%s.json' % rig)


def _load(path):
    if not os.path.isfile(path):
        return None
    with open(path, encoding='utf-8') as f:
        return json.load(f)


def spec_for(hero):
    """The spec a review draws for a hero, or None without secondary.garment_hem. Raises (with the command to run) when
    the profile asks for it and the plan is missing or not of this record and entry."""
    entry = entry_of(hero['profile'])
    if entry is None:
        return None
    rig = hero['rig']
    rec = _load(record_path(rig))
    spec = _load(spec_path(rig))
    if rec is None or spec is None or spec.get('digest') != digest(rec, entry) or rec.get('mesh') != hero['mesh']:
        raise ValueError('%s: secondary.%s asks for the hem corrective, but its plan is missing or stale: run python '
                         'Scripts/garment_hem.py --hero %s --build (editor up, PowerShell)' % (rig, ENTRY, rig))
    return spec


# ---- the probe (editor) ----------------------------------------------------------------------------------------------

# No comprehension or lambda in an editor script: the server may run it with separate globals and locals.
EDITOR = (
    "import json\n"
    "mesh = unreal.load_asset(%(mesh)r)\n"
    "bones = %(bones)r\n"
    "boxes = %(boxes)r\n"
    "found = {}\n"
    "for b in bones:\n"
    "    got = json.loads(unreal.HeroDynamicsTools.section_skin(mesh, [unreal.Name(b)], 0.001))\n"
    "    if not got.get('ok'):\n"
    "        raise RuntimeError('section_skin %%s: %%s' %% (b, got.get('error')))\n"
    "    for s in got['sections']:\n"
    "        if not s.get('picked'):\n"
    "            continue\n"
    "        key = str(s['section'])\n"
    "        sec = found.get(key)\n"
    "        if sec is None:\n"
    "            sec = {'section': s['section'], 'slot': s['material_slot'], 'material': s['material'],\n"
    "                   'cloth_asset': s['cloth_asset'], 'disabled': s['disabled'], 'v': {}, 'tris': {}}\n"
    "            found[key] = sec\n"
    "        xyz = s['xyz']\n"
    "        inside = {}\n"
    "        j = 0\n"
    "        for v in s['verts']:\n"
    "            x = xyz[3 * j]\n"
    "            y = xyz[3 * j + 1]\n"
    "            z = xyz[3 * j + 2]\n"
    "            for box in boxes:\n"
    "                if box[0] <= x <= box[3] and box[1] <= y <= box[4] and box[2] <= z <= box[5]:\n"
    "                    inside[v] = True\n"
    "                    rec = sec['v'].get(v)\n"
    "                    if rec is None:\n"
    "                        rec = {'p': [x, y, z], 'w': {}, 'top': s['top_bone'][j]}\n"
    "                        sec['v'][v] = rec\n"
    "                    if s['share'][j] > 0:\n"
    "                        rec['w'][b] = s['share'][j]\n"
    "                    break\n"
    "            j += 1\n"
    "        t = s['tris']\n"
    "        k = 0\n"
    "        while k + 2 < len(t):\n"
    "            if t[k] in inside and t[k + 1] in inside and t[k + 2] in inside:\n"
    "                sec['tris'][str(t[k]) + ',' + str(t[k + 1]) + ',' + str(t[k + 2])] = True\n"
    "            k += 3\n"
    "out = []\n"
    "for key in found:\n"
    "    sec = found[key]\n"
    "    vs = sorted(sec['v'])\n"
    "    rows = []\n"
    "    for v in vs:\n"
    "        rows.append([v, sec['v'][v]['p'], sec['v'][v]['w'], sec['v'][v]['top']])\n"
    "    out.append({'section': sec['section'], 'slot': sec['slot'], 'material': sec['material'],\n"
    "                'cloth_asset': sec['cloth_asset'], 'disabled': sec['disabled'], 'verts': rows,\n"
    "                'tris': sorted(sec['tris'])})\n"
    "json.dumps({'ok': True, 'sections': out})\n")


def probe_boxes(profile, ref_tms):
    """The boxes [xmin, ymin, zmin, xmax, ymax, zmax] the probe reads: around each limb's segment, from REACH_ABOVE_CM
    above its joint to its child, padded REACH_PAD_CM."""
    out = []
    for lm in limbs(profile):
        a, c = ref_tms[lm['limb']][:3], ref_tms[lm['child']][:3]
        up = list(a)
        up[2] += REACH_ABOVE_CM
        pts = [a, c, up]
        out.append([min(p[i] for p in pts) - REACH_PAD_CM for i in range(3)] +
                   [max(p[i] for p in pts) + REACH_PAD_CM for i in range(3)])
    return out


def probe_bones(parents):
    """Every bone the probe reads weights on: all of the skeleton's, so every vertex in the boxes has its whole weight
    (a bone far away can still weight a vertex there: a bag strap, a bone placed at the root)."""
    return sorted(parents)


WEIGHT_SUM_TOL = 0.02


def build_record(got, rig, mesh, ref_tms, parents):
    """The record from the editor read: sections with their vertices (exact weights over the probed bones, which must
    account for every vertex's whole weight) and triangles, re-indexed to the record."""
    secs, bad = [], []
    for s in sorted(got['sections'], key=lambda s: s['section']):
        rows = s['verts']
        index = {int(r[0]): i for i, r in enumerate(rows)}
        for r in rows:
            total = sum(r[2].values())
            if abs(total - 1.0) > WEIGHT_SUM_TOL:
                bad.append((s['section'], r[0], round(total, 3), r[3]))
        tris = []
        for key in s['tris']:
            a, b, c = (int(x) for x in key.split(','))
            tris.append([index[a], index[b], index[c]])
        secs.append({'section': s['section'], 'slot': s['slot'], 'material': s['material'],
                     'cloth_asset': s.get('cloth_asset', ''), 'vertex': [int(r[0]) for r in rows],
                     'xyz': [r[1] for r in rows],
                     'w': [{b: w / sum(r[2].values()) for b, w in r[2].items()} for r in rows], 'tris': tris})
    if bad:
        raise ValueError('%d vertices whose weight is not all on the probed bones (section, vertex, sum, top bone): %s'
                         % (len(bad), bad[:8]))
    return {'rig': rig, 'mesh': mesh, 'ref_tms': {b: list(t) for b, t in ref_tms.items()},
            'parents': dict(parents), 'sections': secs}


def probe(h):
    """Read the mesh around the limbs in the editor (read-only) and write the record."""
    import hero_onboard
    ref = hero_onboard._ref_tms(h)
    parents = hero_onboard._skeleton(h)
    boxes = probe_boxes(h['profile'], ref)
    bones = probe_bones(parents)
    got = hero_onboard._ops().py(EDITOR % {'mesh': h['mesh'], 'bones': bones, 'boxes': boxes}, timeout=1800)
    got = json.loads(got) if isinstance(got, str) else got
    if not isinstance(got, dict) or not got.get('ok'):
        raise SystemExit('GARMENT_HEM %s: the probe failed: %s' % (h['rig'], str(got)[:400]))
    clothed = [s['section'] for s in got['sections'] if s.get('cloth_asset')]
    if clothed:
        print('GARMENT_HEM %s: sections %s carry cloth: the offsets never move a cloth section\'s vertices'
              % (h['rig'], clothed))
    rec = build_record(got, h['rig'], h['mesh'], ref, parents)
    with open(record_path(h['rig']), 'w', encoding='utf-8') as f:
        json.dump(rec, f)
    print('GARMENT_HEM %s: probed %d bones, %s; wrote %s' % (
        h['rig'], len(bones), ', '.join('section %s (%s) %d vertices %d triangles' % (
            s['section'], s['slot'], len(s['xyz']), len(s['tris'])) for s in rec['sections']), record_path(h['rig'])))
    return rec


def plan_lines(rig, spec):
    sides = '/'.join(lm['side'] for lm in spec['limbs'])
    out = ['GARMENT_HEM %s: garment sections %s over sections %s (covers %s); %d of %d grid nodes drawn, %d garment '
           'vertices' % (rig, spec['garment'], spec['under'], spec['covers'], len(spec['sets']), len(spec['table']),
                         len(spec['ids']))]
    for r in spec['table']:
        if not r['before']['short'] and not r['pushed']:
            continue
        out.append('GARMENT_HEM %s %s %s deg: through the garment %d vertices, deepest %.2f cm -> after %d vertices '
                   '%.2f cm (short of clearance %d); %d garment vertices drawn, at most %.2f cm' % (
                       rig, sides, '/'.join('%+.0f' % d for d in r['degs']), r['before']['poking'],
                       r['before']['max_cm'], r['after']['poking'], r['after']['max_cm'], r['after']['short'],
                       r['pushed'], r['max_offset_cm']))
    worst = max(spec['centres'], key=lambda c: c['after']['max_cm'], default=None)
    if worst:
        out.append('GARMENT_HEM %s: cell centres (the blend between nodes): %d of %d with skin through, deepest %.2f cm '
                   'at %s deg' % (rig, sum(1 for c in spec['centres'] if c['after']['poking']), len(spec['centres']),
                                  worst['after']['max_cm'], '/'.join('%+.1f' % d for d in worst['degs'])))
    return out


def plan_cli(h):
    rec = _load(record_path(h['rig']))
    if rec is None:
        raise SystemExit('GARMENT_HEM %s: no record: python Scripts/garment_hem.py --hero %s --build (editor up)'
                         % (h['rig'], h['rig']))
    if rec.get('mesh') != h['mesh']:
        raise SystemExit('GARMENT_HEM %s: the record is of %s, the hero renders %s: --build again'
                         % (h['rig'], rec.get('mesh'), h['mesh']))
    spec = plan(rec, h['profile'])
    with open(spec_path(h['rig']), 'w', encoding='utf-8') as f:
        json.dump(spec, f)
    for line in plan_lines(h['rig'], spec):
        print(line)
    print('GARMENT_HEM %s: wrote %s (digest %s)' % (h['rig'], spec_path(h['rig']), spec['digest']))
    return spec


def measure_cli(h, dirs):
    import mocap_review as mv
    rec = _load(record_path(h['rig']))
    spec = spec_for(h)
    if rec is None or spec is None:
        raise SystemExit('GARMENT_HEM %s: no plan to measure against' % h['rig'])
    for d in dirs:
        with open(os.path.join(d, 'samples.json')) as f:
            doc = json.load(f)
        rows = mv.last_per_frame(doc.get(h['short']) or [])
        got = measure_frames(rec, spec, h['profile'], [(r['k'], r['tm']) for r in rows])
        for line in measure_lines(h['rig'], os.path.basename(d.rstrip('/\\')), got):
            print(line)


def measure_lines(rig, name, rows):
    out = []
    for side in sorted({s for r in rows for s in r['degs']}):
        b = [r[side]['before']['max_cm'] for r in rows if side in r]
        a = [r[side]['after']['max_cm'] for r in rows if side in r]
        nb = sum(1 for r in rows if side in r and r[side]['before']['poking'])
        na = sum(1 for r in rows if side in r and r[side]['after']['poking'])
        out.append('GARMENT_HEM %s %s %s: skin through the garment on %d of %d frames, deepest %.2f cm; as drawn %d '
                   'frames, deepest %.2f cm' % (rig, name, side, nb, len(rows), max(b, default=0.0), na,
                                                max(a, default=0.0)))
    carried = sorted({b for r in rows for b in r['carried']})
    if carried:
        out.append('GARMENT_HEM %s %s: bones not in the samples, carried from their parent as at reference: %s'
                   % (rig, name, carried))
    return out


def main(argv):
    import dyn_hero
    rig, rest = dyn_hero.hero_arg(argv)
    h = dyn_hero.resolve(rig)
    if entry_of(h['profile']) is None:
        raise SystemExit('GARMENT_HEM %s: no secondary.%s in the profile: nothing to do' % (rig, ENTRY))
    if rest[:1] == ['--build']:
        probe(h)
        plan_cli(h)
        return 0
    if rest[:1] == ['--plan']:
        plan_cli(h)
        return 0
    if rest[:1] == ['--measure'] and rest[1:]:
        measure_cli(h, rest[1:])
        return 0
    raise SystemExit(__doc__)


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
