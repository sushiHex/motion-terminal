"""Collider autofit, the decisions: pure Python over hero_intake_fit.py's measurements. Builds every dynamics collider a
rig's secondary chains can reach, fitted to the mesh, and decides per chain which ones it collides with. No editor
import; unit-tested in Scripts/test_collider_autofit.py.

Visual checks found the loincloth cutting through the thighs, then the chest strips cutting into the torso. Hand-placed
colliders cover only what someone thought of, so this derives them for every body part a chain can reach.

  body_segments(roles, hierarchy, chains)  the body as segments (hips, spine, neck, head, arms, legs) + their regions
  fit_specs(doc, mesh)                      what hero_intake_fit.py measures
  build(doc, fit)                           doc['colliders']: shapes in owner-local space, per-chain collision lists

Rules (each one a number, stated where it is defined):
  * a capsule per segment, radius = fitted 90th percentile + MARGIN; core length = the joint-to-joint length, so the
    hemispherical caps overlap the neighbours instead of leaving the joints bare
  * a torso segment whose single-capsule radius exceeds SPLIT_RATIO x its halves' becomes two capsules, left and
    right: a wide, flat chest is not a cylinder
  * paired limbs whose medians differ by more than SYMMETRY_TOL take the smaller side's fit (something non-leg is
    skinned to the larger side)
  * a shape enters the rig only if some chain can reach it (root distance <= chain length + half-width)
  * a chain whose rest pose already touches a shape (closer than particle radius + REST_MARGIN) does not collide with
    it; it gets its own REST SHAPE instead: the same capsule on the same bone, shrunk until its rest pose clears it,
    so it can swing away from the body but not into it (the hand-placed rest box, generalised and kept round)
"""
import math

import dyn_behaviours

MARGIN_CM = 1.0
SPLIT_RATIO = 1.25
SYMMETRY_TOL = 0.25
PARTICLE_RADIUS_CM = 5.0    # chain particle radius (engine default, RigDynamicsData.h:16)
REST_MARGIN_CM = 1.0
# A rest shape thinner than this is not made (reported) and the chain keeps the original. It was a FRACTION (0.3) of the
# fitted shape, which kept full-size colliders around parts that start INSIDE them: a body shape a part rests inside
# ejects it on the first frame (Aurora's hair flared at a stand, 2026-10-29). A thin rest copy still blocks the
# way to the axis; only a degenerate one is refused.
MIN_REST_RADIUS_CM = 1.0
LIMBS = ('upperarm_', 'lowerarm_', 'thigh_', 'calf_')   # segment-name prefixes of shapes that swing about a joint
# THE HANDS (round 28, Charleston review frames 97-101: Phase's left hand ran up to ~4 cm into her hair, which collides
# with her arms). A box along the hand bone -> its middle finger's first bone (hand_tip), fitted to the vertices the
# hand carries (hand_box: palm width and thickness, length to the fingertips). Not a LIMBS shape: the hand takes no part in a dense chain's link gap
# (dyn_dense.limb_bones) or the soft links between strands, and it is reached through its forearm (build), not swept.
# Its role is HAND_ROLE, not 'body': the retarget's arm pieces (mocap_retarget.arm_parts) and the hit reaction's
# hand body (hit_reaction_core) keep their own hand models.
HAND_ROLE = 'hand'
HAND_SIDES = 'lr'
# THE OPPOSITE LIMB (round 34, Phase's boot zipper pulls on the Charleston). The body's own shapes are kinematic and
# never kept apart: the animation moves the two legs (and the two arms) through each other's capsules freely (her calf_l
# and thigh_r capsules overlap on 76 of 111 Charleston frames, 19 of 79 walk frames). A part CARRIED by a limb therefore
# meets the opposite limb's shapes only where they already overlap its host, and there the solver throws it out of a
# shape its host sits in: each pull flipped for one frame (63 / 51 / 31 deg off its pose against a 9.8 deg cone) on
# exactly the frames the other thigh's capsule took in its animated tip. Such a part, when it is a short flap, does not
# collide with the opposite limb's shapes, rest copies included (opposite_limb_owners); a chain keeps them. The same
# eligible shapes decide whether a hanging part lies inside the body (build). Role names per limb, without the side.
LIMB_ROLES = (('thigh', 'calf', 'foot', 'ball'), ('upperarm', 'lowerarm', 'hand'))
TAIL_MIN_CM = PARTICLE_RADIUS_CM   # a shorter tail is already inside the leaf bone's own particle
FLAP_RADIUS_SHARE = 0.25           # a flap's particle radius: this share of its tip length...
FLAP_MIN_RADIUS_CM = 1.0           # ...at least this, at most PARTICLE_RADIUS_CM
CHAIN_RADIUS_LINK_SHARE = 0.5      # a chain's particle radius: at most this share of its shortest joint-to-joint link
PAINTED_SHARE = 0.1                # a flap with under this share of its dominated vertices free is painted on (build)
FLAP_REST_GROUP = 'flaps'          # flaps of one behaviour share one rest copy per body shape: rest_flaps_<b>_<shape>
# A flap's FREE geometry is used for its tip only when it is most of the flap (a pendant is 75% free). A small free
# ornament on a flap whose hanging mass is blended must not steer the tip (reproduced: a 10%
# ornament turned a 20 cm downward tip into a 2 cm sideways one).
FREE_MAJORITY = 0.5
FREE_WEIGHT = 0.999                # a vertex is the flap's own when the flap bone and its descendants carry all of it
TAIL_PREFIX = 'MT_tail_'           # the rig's Null at a tail's end, under the leaf bone
REST_GAP_CM = 2.0           # a rest box's face sits this far behind particle contact at the rest line: the runtime
#                             idle pose differs a little from the reference pose the box is fitted in (measured: front
#                             strips 2.1 cm inside their hip boxes at 0.5 cm, while standing)

# ---------------------------------------------------------------- vectors and quaternions (UE FQuat: x, y, z, w)


def sub(a, b):
    return [x - y for x, y in zip(a, b)]


def add(a, b):
    return [x + y for x, y in zip(a, b)]


def scale(a, s):
    return [x * s for x in a]


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def norm(a):
    return math.sqrt(dot(a, a))


def unit(a):
    n = norm(a)
    return scale(a, 1.0 / n) if n > 1e-9 else None


def qmul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return [aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz]


def qconj(q):
    return [-q[0], -q[1], -q[2], q[3]]


def qrot(q, v):
    return qmul(qmul(q, v + [0.0]), qconj(q))[:3]


def q_from_axes(x, y, z):
    """Rotation whose local X/Y/Z map to the given orthonormal axes (component space)."""
    m00, m11, m22 = x[0], y[1], z[2]
    tr = m00 + m11 + m22
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        return [(y[2] - z[1]) / s, (z[0] - x[2]) / s, (x[1] - y[0]) / s, 0.25 * s]
    if m00 > m11 and m00 > m22:
        s = math.sqrt(1.0 + m00 - m11 - m22) * 2
        return [0.25 * s, (y[0] + x[1]) / s, (z[0] + x[2]) / s, (y[2] - z[1]) / s]
    if m11 > m22:
        s = math.sqrt(1.0 + m11 - m00 - m22) * 2
        return [(y[0] + x[1]) / s, 0.25 * s, (z[1] + y[2]) / s, (z[0] - x[2]) / s]
    s = math.sqrt(1.0 + m22 - m00 - m11) * 2
    return [(z[0] + x[2]) / s, (z[1] + y[2]) / s, 0.25 * s, (x[1] - y[0]) / s]


def q_z_to(d):
    """A rotation taking local +Z onto direction d (any roll)."""
    z = unit(d)
    helper = [1.0, 0.0, 0.0] if abs(z[0]) < 0.9 else [0.0, 1.0, 0.0]
    x = unit(cross(helper, z))
    return q_from_axes(x, cross(z, x), z)


def to_local(owner_tm, pos, rot):
    """Component-space (pos, rot) -> the owning bone's local space, given that bone's reference transform."""
    qo, to = owner_tm['rotation_xyzw'], owner_tm['translation']
    return qrot(qconj(qo), sub(pos, to)), qmul(qconj(qo), rot)


def seg_closest(p, a, b):
    ab = sub(b, a)
    t = max(0.0, min(1.0, dot(sub(p, a), ab) / (dot(ab, ab) or 1e-9)))
    return t, add(a, scale(ab, t))


# A chain link's radius: how far the mesh its bone moves lies from the link (the bone to the next joint, or to its
# tail's end), the same percentile as a chain's half-width (hero_intake_fit WIDTH_PCT). A dense chain's probes take it
# against the limbs (dyn_dense), so a forearm meets the hair's surface, not its centre line: Phase's strands are a
# sheet 18 cm wide whose vertices under the sleeve lay a median 6-7 cm off it (research/dense-hair-chain.md).
LINK_PCT = 80


def link_radius(a, b, points):
    """{'radius_cm', 'samples'}: the LINK_PCT distance (nearest rank) of `points` from the segment a -> b; radius None
    without points."""
    d = sorted(math.dist(p, seg_closest(p, a, b)[1]) for p in points)
    r = d[min(len(d) - 1, int(round(LINK_PCT / 100.0 * (len(d) - 1))))] if d else None
    return {'radius_cm': round(r, 2) if r is not None else None, 'samples': len(d)}


# THE TRUNK THE ARMS PASS (#120). A torso segment's collider radius is the 90th percentile of its vertices' distance
# from the segment all round, so it is as wide as the body is in its widest direction or wherever something hangs on
# it (Phase's chest: 25.1 cm, a backpack and a hood skinned to spine_03; her hips capsule's ends, centred on the hip
# joints, take the 13.2 cm measured below and in front of the pelvis out sideways). Those are the colliders the
# secondary chains need. A hanging arm passes the trunk at its SIDES: measured on her mesh (reference pose, every
# section but the hair and the parts that swing), the hips capsule reaches 22.2 cm out at hip height where her outline
# is 16.2, the chest 26 cm out below the armpit where it is 11-15. A percentile is no bound: it trims a one-sided flare
# or a belt (under a tenth of the points) and a hand reaching it would be measured clear. So intake records the trunk's
# own surface around each torso segment (UHeroDynamicsTools.SkinPoints: never a cloth section; over the bone and its
# helpers by the hierarchy alone, trunk_region, whatever the chains are), and build() accepts a narrower shape only
# where it CONTAINS that surface (THE BODY'S OWN SHAPES): the points whose offset from the segment lies within
# TRUNK_SECTOR_DEG of the body's left-right (from the thighs), each side on its own, counted in TRUNK_BINS bins along
# the segment so a flare at one height is a count of its own. Fewer than TRUNK_MIN_SAMPLES on a side is no
# measurement. The candidates are searched on a TRUNK_STEP_CM grid.
# What the body CARRIES is not its surface. SkinPoints leaves out cloth sections only, and a toy, a pendant or a pouch
# skinned to helper bones under a spine bone is no cloth section: Phase's spine_03 region held a plush bear on her back
# (teddy_bear_root and everything under it, 5,300 vertices 18-38 cm behind the bone), so the "trunk" reached 37.7 cm
# back, the fitted 26.1 cm capsule held most of it, and every narrower shape lost bear points the fitted one held (the
# 'nothing lost in front or behind' rule) and was refused: her chest stayed 26.1 cm, swallowing the shoulder. So
# trunk_region leaves out every helper BRANCH (a child of the bone, with all under it) that holds a bone of a carried
# part (carried_bones: a secondary part whose behaviour does not deform its host, i.e. anything but soft tissue). The
# branch goes whole: the bear's head and body are not parts themselves, its limbs and tail are. Soft tissue (breasts)
# is the body and stays; a helper branch holding no part stays whatever its name.
TRUNK_SECTOR_DEG = 45.0
TRUNK_MIN_SAMPLES = 20
TRUNK_BINS = 4
TRUNK_STEP_CM = 0.25
TRUNK_THINNER_CM = 0.25     # a replacement is narrower by at least this on one side, or not made


def trunk_region(roles, hierarchy, bone, carried=()):
    """The bones whose surface is the trunk around `bone` for the arms (#120): the bone and its helpers by the
    hierarchy (segment_region with no chains, so how the parts are grouped into chains does not move it), less every
    helper branch holding a bone of `carried` (carried_bones: what the body carries, above)."""
    region = segment_region(roles, hierarchy, [], bone)
    parents, carried = hierarchy['parents'], set(carried)

    def branch(h):
        while h is not None and parents.get(h) != bone:
            h = parents.get(h)
        return h
    held = {branch(h) for h in region[1:] if h in carried}
    return [h for h in region if h == bone or branch(h) not in held]


def carried_bones(doc):
    """The bones of the profile's secondary parts the body carries rather than is (trunk_region): every part whose
    behaviour (dyn_behaviours, the profile's pick included) does not deform its host; soft tissue does."""
    lib = dyn_behaviours.load()
    chosen = doc.get('secondary', {}).get('behaviours', {})
    out = set()
    for c in sim_parts(doc):
        if not lib['behaviours'][dyn_behaviours.resolve(dict(c, id=c.get('id', c['root'])), lib, chosen)].get(
                'deforms_host'):
            out.update(c['bones'])
    return out


def trunk_record(points):
    """What intake records for a torso segment's trunk (THE TRUNK THE ARMS PASS): its surface points, component space,
    rounded to 0.01 cm (build() reads exactly these)."""
    return [[round(c, 2) for c in p] for p in points]


# The skin around a body segment, for the colliders a garment rests on (the cloth collision source): a tapered capsule
# that COVERS the limb's surface. The points are the body's own surface only (UHeroDynamicsTools.SkinPoints: never a
# cloth section), so a dress no longer inflates a side and no left/right minimum is needed (it shrank Aurora's right
# thigh 10.65 -> 8.82 cm and her dress sank 6.3 cm into it, measured by dyn_contact 2026-10-31). The limb is not centred
# on its bone (a reproduction: a 10 cm thigh 3 cm off the bone read 9.6 cm about the bone; covering it about the
# bone takes 13), so per band along the segment the outline is each angular sector's SKIN_PCT distance, the band's
# centre is the outline's mean and its radius the outline's farthest point from that centre; the capsule's axis is the
# line through the band centres, its radii a line over the bands raised until every band is covered.
SKIN_BANDS = 6
SKIN_SPAN = (0.05, 0.95)    # of bone -> end: the joints' own blend regions left out
SKIN_SECTORS = 12
SKIN_MIN_SECTORS = 8    # a band seen from fewer directions is no measurement (one stray point read as a 30 cm limb)
SKIN_PCT = 75           # of a sector's distances: its outline, past the band's taper and seam noise


def _lerp(a, b, t):
    return [x + (y - x) * t for x, y in zip(a, b)]


def _line_fit(ts, ys):
    """Least-squares (y at t = 0, y at t = 1) through (t, y); one sample: flat."""
    n = len(ts)
    mt, my = sum(ts) / n, sum(ys) / n
    st = sum((t - mt) ** 2 for t in ts)
    slope = sum((t - mt) * (y - my) for t, y in zip(ts, ys)) / st if st > 1e-9 else 0.0
    return my - slope * mt, my + slope * (1.0 - mt)


def _circle_fit(xy):
    """Least-squares circle centre (x, y) through 2D points (Kasa: x^2 + y^2 + Dx + Ey + F = 0), or None."""
    s = [[0.0] * 3 for _ in range(3)]
    r = [0.0] * 3
    for x, y in xy:
        row = (x, y, 1.0)
        z = -(x * x + y * y)
        for i in range(3):
            r[i] += row[i] * z
            for j in range(3):
                s[i][j] += row[i] * row[j]
    det = lambda m: (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                     + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))   # noqa: E731
    d = det(s)
    if abs(d) < 1e-9:
        return None
    sol = [det([[r[k] if j == i else s[k][j] for j in range(3)] for k in range(3)]) / d for i in range(3)]   # Cramer
    return -sol[0] / 2.0, -sol[1] / 2.0


def skin_capsule(points, a, b, bands=SKIN_BANDS, sectors=SKIN_SECTORS, garment=None):
    """The tapered capsule covering the skin around segment a -> b, from component-space surface points: {'near',
    'far' (its axis ends, component space, at the joints), 'radius_cm': [near, far], 'bands': measured}, or None with
    fewer than two measured bands. garment ([(xyz, thickness)]: the movable cloth particles at rest, garment_points): it
    is then also held clear of it (garment_clear), and says by how much it was lowered ('garment')."""
    axis = unit(sub(b, a))
    ref = [1.0, 0.0, 0.0] if abs(axis[0]) < 0.9 else [0.0, 1.0, 0.0]
    u = unit(cross(axis, ref))
    v = cross(axis, u)
    lo, hi = SKIN_SPAN
    found = [dict() for _ in range(bands)]
    for p in points:
        t, q = seg_closest(p, a, b)
        if lo <= t < hi:
            d = sub(p, q)
            k = int((math.atan2(dot(d, v), dot(d, u)) + math.pi) / (2.0 * math.pi) * sectors) % sectors
            found[int((t - lo) / (hi - lo) * bands)].setdefault(k, []).append(norm(d))
    fits, skin = [], []         # skin: every band's outline, component space (what the collider should cover)
    for i, m in enumerate(found):
        if len(m) < SKIN_MIN_SECTORS:
            continue
        t = lo + (i + 0.5) / bands * (hi - lo)
        q = _lerp(a, b, t)
        outline = []                                    # (u, v) in the band's plane, about the bone
        for k, rs in m.items():
            ang = (k + 0.5) / sectors * 2.0 * math.pi - math.pi
            r = sorted(rs)[min(len(rs) - 1, int(round(SKIN_PCT / 100.0 * (len(rs) - 1))))]
            outline.append((r * math.cos(ang), r * math.sin(ang)))
        # the outline's circle centre (its mean leans to the bone's side: the sectors are even about the bone, not it)
        cu, cv = _circle_fit(outline) or (sum(o[0] for o in outline) / len(outline),
                                          sum(o[1] for o in outline) / len(outline))
        c = add(q, add(scale(u, cu), scale(v, cv)))
        spread = [math.hypot(x - cu, y - cv) for x, y in outline]
        fits.append((t, c, max(spread), min(spread)))
        skin += [(add(q, add(scale(u, x), scale(v, y))), q) for x, y in outline]
    if len(fits) < 2:
        return None
    ts = [f[0] for f in fits]
    near, far = ([_line_fit(ts, [f[1][j] for f in fits])[e] for j in range(3)] for e in (0, 1))
    # each band's radius about the fitted axis (its centre is off the line by the fit's residual)
    off = [math.dist(c, _lerp(near, far, t)) for t, c, _r, _i in fits]
    need = [r + o for (_t, _c, r, _i), o in zip(fits, off)]
    rn, rf = _line_fit(ts, need)
    lift = max(0.0, max(n - (rn + (rf - rn) * t) for t, n in zip(ts, need)))
    out = {'near': [round(x, 3) for x in near], 'far': [round(x, 3) for x in far],
           'radius_cm': [round(rn + lift, 2), round(rf + lift, 2)], 'bands': len(fits)}
    if garment:
        # the skin's core: each band's nearest outline point about the fitted axis, as a line (never above the cover)
        inner = _line_fit(ts, [max(0.0, i - o) for (_t, _c, _r, i), o in zip(fits, off)])
        out = dict(out, **garment_clear(out, inner, garment, skin))
    return out


# A collider that COVERS an oval limb overshoots its skin on the narrow sides (Aurora's hip: 13.2 cm about the thigh
# axis), and where the garment hangs inside it at rest the simulation shoves the cloth out by the overshoot the moment
# it starts: a shelf at the edge of the simulated region (cloth_rest measured 63 of her dress's
# movable particles inside the right thigh's, 4.67 cm deep). A collider that gives way bares skin the cloth then sinks
# into in motion: clearing five hem particles at her knee took the calf's knee end 10.1 -> 5.8 cm and the dress sank
# 1.7 cm into the back of her calf at a run (dynamics gate 2026-11-05). Two errors, one each way, so the fit makes the
# worse of them as small as it can: how far a rest particle is inside the collider (pushed past the thickness Chaos
# holds it off) against how far the skin's outline is outside it; each within the cloth's thickness, the contact
# model's own resolution and the dynamics gate's limit on the sink. The axis may move too, within the skin's core and
# never standing further off the skin than the cover did. A particle inside the skin's core is the art's own overlap
# and bounds nothing (counted).
GARMENT_ITERS = 40              # bisection and ternary steps for the radii (the interval < 40 cm: < 1e-5 cm)
GARMENT_BALANCE_ITERS = 8       # bisection steps balancing the two errors (within the thickness: < 0.01 cm)
GARMENT_STEP_CM = (2.0, 0.05)   # the axis search's first and last step, each end moved across the axis


def _tapered_out(p, near, far, rn, rf):
    """How far p is outside tapered capsule near -> far (radii rn, rf), cm (< 0: inside); TaperedCapsule.h:113."""
    t, q = seg_closest(p, near, far)
    return math.dist(p, q) - (rn + (rf - rn) * t)


def garment_clear(cap, inner, garment, skin=()):
    """Tapered capsule cap ({'near', 'far', 'radius_cm'}) given way to the garment at rest ([(xyz, thickness cm)], the
    movable particles) as little as the skin allows. For an allowed depth e (how far a particle outside the skin's core,
    inner: [near, far] radii about cap's axis, may sit inside the collider) the radii of an axis are solved exactly
    (radii) and the axis ends searched, each within the core, to the least skin exposed (worst, then mean) by a
    collider no further off the skin anywhere than the cover; e is then the least for which the skin is exposed by no
    more than e, at most the thinnest thickness. {'near', 'far', 'radius_cm', 'garment': {'points' (constraining it),
    'in_core' (inside the skin: constrain nothing), 'inside_cm' (e: the most a particle is inside it), 'unmet_cm' (how
    far past e any particle still is: > 0 only where the core forbids clearing it), 'exposed_cm' (the most any skin
    outline point is outside it), 'lowered_cm': [near, far], 'moved_cm': [near, far]}}. Radii round down."""
    near, far = cap['near'], cap['far']
    rn0, rf0 = cap['radius_cm']
    cn, cf = min(inner[0], rn0), min(inner[1], rf0)
    budget = min((th for _p, th in garment), default=0.0)
    fn, ff = cn, cf
    reach = max(rn0, rf0) + max(cn, cf) + budget        # the most any collider this fit can make reaches
    rows, in_core = [], 0
    for p, _th in garment:
        t, q = seg_closest(p, near, far)
        d = math.dist(p, q)
        if d >= reach:
            continue
        if d < cn + (cf - cn) * t:
            in_core += 1                                # inside the skin itself: the art's overlap, not the collider's
        else:
            rows.append(p)                              # outside the skin: every collider must give way to it
    if not any(_tapered_out(p, near, far, rn0, rf0) < 0.0 for p in rows):
        return {'garment': {'points': 0, 'in_core': in_core, 'inside_cm': 0.0, 'unmet_cm': 0.0, 'exposed_cm': 0.0,
                            'lowered_cm': [0.0, 0.0], 'moved_cm': [0.0, 0.0]}}

    def radii(nr, fr, e):
        """The largest radii (near + far) on axis nr -> fr leaving no particle more than e inside, each no higher than
        the cover about it (the cover plus how far that end moved) and no lower than the core, or None when none does.
        rn + far(rn) is concave (a min of lines) and far(rn) falls, so the feasible near radii are an interval
        [core, top]: top by bisection, the best by ternary search."""
        hn, hf = rn0 + math.dist(nr, near), rf0 + math.dist(fr, far)
        on = []
        for p in rows:
            t, q = seg_closest(p, nr, fr)
            on.append((t, math.dist(p, q) + e))

        def far_for(rn):
            rf = hf
            for t, room in on:
                if t > 1e-6:
                    rf = min(rf, (room - rn * (1.0 - t)) / t)
                elif rn > room:
                    return None
            return rf if rf >= ff else None

        if far_for(fn) is None:
            return None
        top = hn
        if far_for(top) is None:
            lo, hi = fn, hn
            for _ in range(GARMENT_ITERS):
                mid = (lo + hi) / 2.0
                lo, hi = (mid, hi) if far_for(mid) is not None else (lo, mid)
            top = lo
        a, b = fn, top
        for _ in range(GARMENT_ITERS):
            m1, m2 = a + (b - a) / 3.0, b - (b - a) / 3.0
            if m1 + far_for(m1) < m2 + far_for(m2):
                a = m1
            else:
                b = m2
        return a, far_for(a)

    def surface(nr, fr, rr):
        """Per skin outline point (s, q: the bone point it was read from), how far the collider's surface stands
        beyond it along the ray q -> s (< 0: the skin is exposed by that much)."""
        out = []
        for s, q in skin:
            n = math.dist(s, q)
            w = scale(sub(s, q), 1.0 / n)
            lo, hi = 0.0, n + reach
            if _tapered_out(q, nr, fr, *rr) >= 0.0:
                out.append(-n)                          # the bone point itself is outside: the whole ray exposed
                continue
            for _ in range(GARMENT_ITERS // 2):
                mid = (lo + hi) / 2.0
                lo, hi = (mid, hi) if _tapered_out(add(q, scale(w, mid)), nr, fr, *rr) < 0.0 else (lo, mid)
            out.append(lo - n)
        return out

    def exposure(nr, fr, rr):
        """(cost: worst and mean exposed skin, ok: no further off the skin anywhere than the cover)."""
        x = surface(nr, fr, rr)
        gaps = [max(0.0, -v) for v in x]
        return (max(gaps), sum(gaps) / len(gaps)), max(x) <= stand_off + 1e-6

    stand_off = max(surface(near, far, (rn0, rf0))) if skin else 0.0
    axis = unit(sub(far, near))
    u = unit(cross(axis, [1.0, 0.0, 0.0] if abs(axis[0]) < 0.9 else [0.0, 1.0, 0.0]))
    v = cross(axis, u)
    moves = [(k, [c * s for c in d]) for k in (0, 1) for d in (u, v) for s in (1.0, -1.0)]

    def fit(e):
        """(near, far, radii, exposure cost) for allowed depth e: the axis searched, its radii solved."""
        nr, fr = list(near), list(far)
        rr = radii(nr, fr, e)
        if rr is None:
            return nr, fr, (fn, ff), None
        if not skin:
            return nr, fr, rr, (0.0, 0.0)
        cost, step = exposure(nr, fr, rr)[0], GARMENT_STEP_CM[0]
        while step >= GARMENT_STEP_CM[1]:
            for k, d in moves:
                ends = [nr, fr]
                ends[k] = add(ends[k], scale(d, step))
                if math.dist(ends[k], (near, far)[k]) > (cn, cf)[k]:
                    continue                            # the axis stays inside the limb
                got = radii(ends[0], ends[1], e)
                c, ok = exposure(ends[0], ends[1], got) if got else (None, False)
                if ok and c < cost:
                    (nr, fr), rr, cost = ends, got, c
                    break
            else:
                step /= 2.0
        return nr, fr, rr, cost

    # the least e whose fit exposes no more than e (exposure falls as e grows): bisection over [0, budget]
    best = fit(budget)
    if best[3] is not None and best[3][0] <= budget:
        lo, hi = 0.0, budget
        for _ in range(GARMENT_BALANCE_ITERS):
            mid = (lo + hi) / 2.0
            got = fit(mid)
            if got[3] is not None and got[3][0] <= mid:
                hi, best = mid, got
            else:
                lo = mid
        e = hi
    else:
        e = budget
    nr, fr, rr, _cost = best
    near2, far2 = [round(c, 3) for c in nr], [round(c, 3) for c in fr]
    rn, rf = (math.floor(r * 100.0) / 100.0 for r in rr)
    inside = max((-_tapered_out(p, near2, far2, rn, rf) for p in rows), default=0.0)
    shown = -min(surface(near2, far2, (rn, rf)), default=0.0)
    return {'near': near2, 'far': far2, 'radius_cm': [rn, rf],
            'garment': {'points': len(rows), 'in_core': in_core, 'inside_cm': round(max(0.0, inside), 2),
                        'unmet_cm': round(max(0.0, inside - e), 2), 'exposed_cm': round(max(0.0, shown), 2),
                        'lowered_cm': [round(rn0 - rn, 2), round(rf0 - rf, 2)],
                        'moved_cm': [round(math.dist(near, near2), 2), round(math.dist(far, far2), 2)]}}


# The skin as SEVERAL tapered capsules, for the cloth collision source. One capsule per limb (skin_capsule) has one
# circle per cross-section and one straight taper: at Grux's hip the thigh's band takes in the glute, its cover is the
# oval's long half-axis, and the line through the bands is lifted to it, so the thigh collider is 24.48 cm at the hip
# end where the skin's typical (median) radius is 14.73 cm and the loincloth's pinned top row sits 5-12 cm inside it
# in motion (review round 12). Chaos takes any number of spheres, capsules and tapered capsules per body from an added
# collision source (SkeletalMeshComponentPhysics.cpp, the source cache: sphere, sphyl and tapered capsule elements, no
# boxes or convexes), so a limb is covered by BODY_PIECES pieces along its length (each band's radius counts only in
# its own piece) and, where its cross-section is an oval (long / short axis >= SPLIT_RATIO), by two capsules across it,
# one per half along the long axis. Each capsule then gives way to the garment (garment_clear) on its own.
BODY_PIECES = 2
BODY_VOXEL_CM = 2.0         # garment points in one such cube are one constraint (the rows hung from the pins repeat
#                             over a take: 1185-1665 points per thigh on Grux's round-12 takes; ~30 s a body at 2000)


def _band_outlines(points, a, b, bands, sectors):
    """Per measured band (seen from at least SKIN_MIN_SECTORS directions): {'t', 'q' (the bone point), 'u', 'v' (its
    plane), 'outline': [(x, y)] the sectors' SKIN_PCT distance about the bone}, as skin_capsule reads them."""
    axis = unit(sub(b, a))
    ref = [1.0, 0.0, 0.0] if abs(axis[0]) < 0.9 else [0.0, 1.0, 0.0]
    u = unit(cross(axis, ref))
    v = cross(axis, u)
    lo, hi = SKIN_SPAN
    found = [dict() for _ in range(bands)]
    for p in points:
        t, q = seg_closest(p, a, b)
        if lo <= t < hi:
            d = sub(p, q)
            k = int((math.atan2(dot(d, v), dot(d, u)) + math.pi) / (2.0 * math.pi) * sectors) % sectors
            found[int((t - lo) / (hi - lo) * bands)].setdefault(k, []).append(norm(d))
    out = []
    for i, m in enumerate(found):
        if len(m) < SKIN_MIN_SECTORS:
            continue
        t = lo + (i + 0.5) / bands * (hi - lo)
        outline = []
        for k, rs in m.items():
            ang = (k + 0.5) / sectors * 2.0 * math.pi - math.pi
            r = sorted(rs)[min(len(rs) - 1, int(round(SKIN_PCT / 100.0 * (len(rs) - 1))))]
            outline.append((r * math.cos(ang), r * math.sin(ang)))
        out.append({'t': t, 'q': _lerp(a, b, t), 'u': u, 'v': v, 'outline': outline})
    return out


def _major(xy):
    """(long / short axis ratio, unit long axis (x, y), centre) of 2D points, from their second moments."""
    cx, cy = sum(p[0] for p in xy) / len(xy), sum(p[1] for p in xy) / len(xy)
    sxx = sum((p[0] - cx) ** 2 for p in xy)
    syy = sum((p[1] - cy) ** 2 for p in xy)
    sxy = sum((p[0] - cx) * (p[1] - cy) for p in xy)
    th = 0.5 * math.atan2(2.0 * sxy, sxx - syy)
    m = (math.cos(th), math.sin(th))
    l1 = sum(((p[0] - cx) * m[0] + (p[1] - cy) * m[1]) ** 2 for p in xy)
    l2 = sum(((p[0] - cx) * -m[1] + (p[1] - cy) * m[0]) ** 2 for p in xy)
    return math.sqrt(l1 / l2) if l2 > 1e-9 else float('inf'), m, (cx, cy)


SKIN_REACH_T = 0.15         # a point projecting this far (of the segment) past the first or last band is off the limb


def _outline_r(outline, ang):
    """The outline's radius toward angle ang: the larger of the ray's meeting with the chord between the two sector
    points either side of it and their radii blended by angle. With 12 sectors each reads an oval up to ~1 cm off (the
    chord inside its wide ends, the blend outside its narrow sides); the larger errs toward skin, which keeps a body."""
    pts = sorted((math.atan2(y, x), (x, y)) for x, y in outline)
    d = (math.cos(ang), math.sin(ang))
    for (a0, p0), (a1, p1) in zip(pts, pts[1:] + [(pts[0][0] + 2.0 * math.pi, pts[0][1])]):
        x = ang if ang >= a0 else ang + 2.0 * math.pi
        if a0 <= x <= a1:
            r0, r1 = math.hypot(*p0), math.hypot(*p1)
            blend = r0 + (r1 - r0) * ((x - a0) / (a1 - a0) if a1 > a0 else 0.0)
            e = (p1[0] - p0[0], p1[1] - p0[1])
            den = d[0] * e[1] - d[1] * e[0]
            chord = (p0[0] * e[1] - p0[1] * e[0]) / den if abs(den) > 1e-9 else r0
            return max(chord, blend)
    return math.hypot(*pts[0][1])


def skin_depth(p, outs, a, b):
    """How far p is inside the skin of segment a -> b (cm, < 0 outside; -inf off the limb's measured length): the band
    outlines (_band_outlines) read at p's angle, interpolated between the two bands either side of it."""
    ax = sub(b, a)
    t = dot(sub(p, a), ax) / dot(ax, ax)
    if not outs or t < outs[0]['t'] - SKIN_REACH_T or t > outs[-1]['t'] + SKIN_REACH_T:
        return -math.inf
    q = _lerp(a, b, t)
    d = sub(p, q)
    o0 = outs[0]
    ang = math.atan2(dot(d, o0['v']), dot(d, o0['u']))
    rad = math.hypot(dot(d, o0['u']), dot(d, o0['v']))
    if t <= outs[0]['t']:
        r = _outline_r(outs[0]['outline'], ang)
    elif t >= outs[-1]['t']:
        r = _outline_r(outs[-1]['outline'], ang)
    else:
        lo = max(i for i, o in enumerate(outs) if o['t'] <= t)
        hi = min(lo + 1, len(outs) - 1)
        f = (t - outs[lo]['t']) / (outs[hi]['t'] - outs[lo]['t']) if hi != lo else 0.0
        r = _outline_r(outs[lo]['outline'], ang) * (1.0 - f) + _outline_r(outs[hi]['outline'], ang) * f
    return r - rad


def _thin(garment, voxel=BODY_VOXEL_CM):
    """The garment points with one kept per voxel (the thinnest thickness of those in it)."""
    keep = {}
    for p, th in garment:
        key = tuple(int(math.floor(c / voxel)) for c in p)
        if key not in keep or th < keep[key][1]:
            keep[key] = (p, th)
    return list(keep.values())


def skin_bodies(points, a, b, bands=SKIN_BANDS, sectors=SKIN_SECTORS, pieces=BODY_PIECES, garment=None,
                split_ratio=SPLIT_RATIO):
    """The skin around segment a -> b covered by tapered capsules (see BODY_PIECES): {'capsules': [{'near', 'far',
    'radius_cm': [near, far], 'piece', 'lobe' (0 for a round limb, -1 / +1 the two halves of an oval), 'bands',
    'garment'?}], 'split': any piece split, 'oval': the largest piece's median long / short ratio, 'uncovered':
    coverage(...) of every band's outline by all the capsules together}, or None with fewer
    than two measured bands. garment ([(xyz, thickness)]: the movable rest particles and the attach line's path, every
    point the colliders must leave room for): each capsule gives way to it (garment_clear)."""
    outs = _band_outlines(points, a, b, bands, sectors)
    if len(outs) < 2:
        return None
    majors = [_major(o['outline']) for o in outs]
    # the long axis in 3D, each band's turned to agree with the first's
    ref_m = None
    for o, (_r, m, _c) in zip(outs, majors):
        m3 = add(scale(o['u'], m[0]), scale(o['v'], m[1]))
        if ref_m is not None and dot(m3, ref_m) < 0.0:
            m, m3 = (-m[0], -m[1]), scale(m3, -1.0)
        ref_m = ref_m or m3
        o['major'] = m
    per = max(2, int(math.ceil(len(outs) / float(max(1, pieces)))))
    groups = [list(range(i, min(len(outs), i + per))) for i in range(0, len(outs), per)]
    if len(groups) > 1 and len(groups[-1]) < 2:
        groups[-2] += groups.pop()
    caps, raw, skin_all, splits, oval = [], [], [], [], 0.0
    for o in outs:
        skin_all += [add(o['q'], add(scale(o['u'], x), scale(o['v'], y))) for x, y in o['outline']]
    for gi, g in enumerate(groups):
        t_lo = 0.0 if gi == 0 else (outs[groups[gi - 1][-1]]['t'] + outs[g[0]]['t']) / 2.0
        t_hi = 1.0 if gi == len(groups) - 1 else (outs[g[-1]]['t'] + outs[groups[gi + 1][0]]['t']) / 2.0
        ratios = sorted(majors[i][0] for i in g)
        oval = max(oval, ratios[len(ratios) // 2])
        split = ratios[len(ratios) // 2] >= split_ratio
        splits.append(split)
        for lobe in ((-1, 1) if split else (0,)):
            rows = []           # (t, centre 3D, cover radius, core radius, [(skin point, centre)])
            for i in g:
                o = outs[i]
                cx, cy = _major(o['outline'])[2] if lobe else (0.0, 0.0)
                pts = [p for p in o['outline'] if not lobe or lobe * ((p[0] - cx) * o['major'][0]
                                                                       + (p[1] - cy) * o['major'][1]) >= 0.0]
                if len(pts) < 3:
                    continue
                c2 = _circle_fit(pts) or (sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts))
                c = add(o['q'], add(scale(o['u'], c2[0]), scale(o['v'], c2[1])))
                cover = max(math.hypot(p[0] - c2[0], p[1] - c2[1]) for p in pts)
                core = min(math.hypot(p[0] - c2[0], p[1] - c2[1]) for p in o['outline'])
                rows.append((o['t'], c, cover, core,
                             [(add(o['q'], add(scale(o['u'], x), scale(o['v'], y))), c) for x, y in pts]))
            if not rows:
                continue
            ts = [r[0] for r in rows]
            c0 = [_line_fit(ts, [r[1][j] for r in rows]) for j in range(3)] if len(rows) > 1 else None
            line = (lambda t: [c0[j][0] + (c0[j][1] - c0[j][0]) * t for j in range(3)]) if c0 else (lambda t: rows[0][1])
            off = [math.dist(r[1], line(r[0])) for r in rows]
            need = [r[2] + o_ for r, o_ in zip(rows, off)]
            rn, rf = _line_fit(ts, need) if len(rows) > 1 else (need[0], need[0])

            def rad(t):
                return rn + (rf - rn) * t
            lift = max(0.0, max(n - rad(t) for t, n in zip(ts, need)))
            core = [max(0.0, r[3] - o_) for r, o_ in zip(rows, off)]
            ci = _line_fit(ts, core) if len(rows) > 1 else (core[0], core[0])
            raw.append({'piece': gi, 'lobe': lobe, 'bands': len(rows), 'near': line(t_lo), 'far': line(t_hi),
                        'r': [rad(t_lo) + lift, rad(t_hi) + lift], 't': (t_lo, t_hi), 'need': list(zip(ts, need)),
                        'inner': [ci[0] + (ci[1] - ci[0]) * t_lo, ci[0] + (ci[1] - ci[0]) * t_hi],
                        'skin': [s for r in rows for s in r[4]]})
    _join(raw)
    # Skin the cloth lies against stays covered: a garment point inside the skin itself (read at its own angle from the
    # band outlines, not the core's thinnest radius) is where the leg is, and no collider can make room there; it only
    # bares that skin for the cloth to sink into. Round 13 cleared such points to the core: the thighs bared up to 4.5 cm
    # of skin, the row below the pinned one lay on the slimmer body inside the real thigh, and the cloth went 5.79 /
    # 4.19 cm into it (Charleston / walk) against 4.49 / 2.3 before. Those points are counted, not obeyed, and so is a
    # point within its thickness of the skin: cloth lying on the skin, which the body must hold off it.
    in_skin = []
    if garment:
        kept = []
        for p, th in garment:
            d = skin_depth(p, outs, a, b)
            (in_skin if d > -th else kept).append(d if d > -th else (p, th))
        garment = kept
    for e in raw:
        cap = {'near': [round(x, 3) for x in e['near']], 'far': [round(x, 3) for x in e['far']],
               'radius_cm': [round(max(0.5, e['r'][0]), 2), round(max(0.5, e['r'][1]), 2)],
               'piece': e['piece'], 'lobe': e['lobe'], 'bands': e['bands']}
        if garment:
            cap = dict(cap, **garment_clear(cap, e['inner'], _thin(garment), e['skin']))
        caps.append(cap)
    return {'capsules': caps, 'split': any(splits), 'oval': round(oval, 3), 'uncovered': coverage(skin_all, caps),
            'in_skin': {'points': len(in_skin), 'max_cm': round(max(in_skin), 2) if in_skin else 0.0}}


def _join(raw):
    """Pieces of one lobe meet end to end at one axis point (their two fitted lines' mean there), each keeping the
    radii that cover its own bands. Forcing one radius at the joint was tried: a thick piece then had to widen its
    other end to cover the bands next to the joint (a 16 / 10 cm step gave a 39 cm end), so a thick piece's round end
    may stand past the joint over a thinner neighbour, as a single capsule's ends always did."""
    by = {}
    for e in raw:
        by.setdefault(e['lobe'], []).append(e)
    for es in by.values():
        es.sort(key=lambda e: e['piece'])
        for a_, b_ in zip(es, es[1:]):
            if b_['piece'] == a_['piece'] + 1:
                joint = _lerp(a_['far'], b_['near'], 0.5)
                a_['far'], b_['near'] = joint, list(joint)


def coverage(skin, caps):
    """How the capsules together cover the skin's outline points: {'max_cm' (the most any point is outside every one),
    'mean_cm' (over the points outside), 'share_over_1cm' (of all points), 'points'}."""
    outs = []
    for p in skin:
        outs.append(min((_tapered_out(p, c['near'], c['far'], *c['radius_cm']) for c in caps), default=float('inf')))
    bare = [o for o in outs if o > 0.0]
    return {'max_cm': round(max(bare), 2) if bare else 0.0, 'mean_cm': round(sum(bare) / len(bare), 2) if bare else 0.0,
            'share_over_1cm': round(sum(1 for o in outs if o > 1.0) / float(len(outs)), 3) if outs else 0.0,
            'points': len(outs)}


def principal_segment(points, pct=5):
    """(a, b): a segment along the points' principal axis between their pct and 100 - pct percentile projections
    (a body part with no aim bone, a foot: heel to toes)."""
    n = len(points)
    c = [sum(p[k] for p in points) / n for k in range(3)]
    cov = [[sum((p[i] - c[i]) * (p[j] - c[j]) for p in points) / n for j in range(3)] for i in range(3)]
    ax = sym3_eigen(cov)[1][2]
    ts = sorted(dot(sub(p, c), ax) for p in points)
    lo, hi = ts[int(pct / 100.0 * (n - 1))], ts[int((100 - pct) / 100.0 * (n - 1))]
    return add(c, scale(ax, lo)), add(c, scale(ax, hi))

# ---------------------------------------------------------------- body model


def _descendants(parents, bones, b):
    kids = {}
    for c in bones:
        kids.setdefault(parents.get(c), []).append(c)
    out, stack = [], list(kids.get(b, []))
    while stack:
        c = stack.pop()
        out.append(c)
        stack.extend(kids.get(c, []))
    return out


def _ancestors(parents, b):
    out, a = [], parents.get(b)
    while a is not None and a not in out:
        out.append(a)
        a = parents.get(a)
    return out


def segment_region(roles, hierarchy, chains, b):
    """A body bone's region: the bone plus the helper bones under it (twist, corrective, toes...) that are neither a
    body role nor part of a chain nor under another role bone."""
    parents, bones = hierarchy['parents'], hierarchy['bones']
    body = {v for v in roles.values() if isinstance(v, str)} | set(roles.get('spine') or [])
    chain_bones = {x for c in chains for x in c['bones']}
    out = [b]
    for d in _descendants(parents, bones, b):
        a = parents.get(d)
        while a not in body and a is not None:
            a = parents.get(a)
        if d not in body and d not in chain_bones and a == b:
            out.append(d)
    return out


def hand_tip(parents, hand):
    """The first bone of the hand's middle finger, the hand capsule's far end, or None: the hand's child whose name
    starts with 'middle' (mocap_retarget.hand_tip's rule), and past it to its own 'middle' child when that child is a
    metacarpal (two rigs put one between the hand and the finger, starting at the wrist: the knuckle is the next
    bone)."""
    return _hand_tip(parents, hand)[0]


def _hand_tip(parents, hand):
    """(tip, None) or (None, why there is none)."""
    def middle_child(b):
        kids = sorted(c for c, p in parents.items() if p == b and c.lower().startswith('middle'))
        return kids[0] if kids else None
    first = middle_child(hand) if hand else None
    if first is None:
        return None, "no bone under %s whose name starts with 'middle'" % hand
    if 'metacarpal' not in first.lower():
        return first, None
    tip = middle_child(first)
    return (tip, None) if tip else (None, "its middle metacarpal %s has no 'middle' bone under it" % first)


def _no_hand(hand):
    return 'no hand collider on %s: ' % hand


# The hand's collider is a BOX: a round capsule over a flat hand stood 2-3 cm off the palm and the back and bulged
# 1.8 cm past the forearm at the wrist (Phase: 6.75 cm about a 4.65 cm thick palm). Its axes: along the hand bone ->
# middle knuckle, across it the palm's widest direction (the largest second moment of the palm's cross-section, the
# vertices between HAND_PALM_SPAN of the way to the knuckle: prop_section's width axis, hero_intake_fit), and the
# thickness at right angles. Each extent covers HAND_BOX_PCT of the hand's vertices along that axis from either side
# (the fingers included: the length runs to the fingertips), plus MARGIN_CM on every face. The thumb is part of the
# hand: on Phase it widens the palm (7.2 -> 9.0 cm) but leaves its thickness alone (4.59 -> 4.65 cm).
HAND_BOX_PCT = 95
HAND_PALM_SPAN = (0.1, 0.9)
HAND_MIN_SAMPLES = 20


def _pct_rank(vals, p):
    v = sorted(vals)
    return v[min(len(v) - 1, max(0, int(round(p / 100.0 * (len(v) - 1)))))]


def hand_box(points, a, b, pct=HAND_BOX_PCT):
    """The box around the hand's vertices `points` (component space; hand bone a, middle knuckle b), no margin:
    {'centre_cs', 'axes_cs': [along, width, thickness] (right-handed), 'extents_cm': full [length, width, thickness],
    'samples', 'palm_samples'}, or None with fewer than HAND_MIN_SAMPLES vertices in either set."""
    ax = unit(sub(b, a))
    span = norm(sub(b, a))
    if ax is None or len(points) < HAND_MIN_SAMPLES:
        return None
    along = [dot(sub(p, a), ax) for p in points]
    offs = [sub(sub(p, a), scale(ax, t)) for p, t in zip(points, along)]
    palm = [o for o, t in zip(offs, along) if HAND_PALM_SPAN[0] * span <= t <= HAND_PALM_SPAN[1] * span]
    if len(palm) < HAND_MIN_SAMPLES:
        return None
    n = float(len(palm))
    c = [sum(o[k] for o in palm) / n for k in range(3)]
    cov = [[sum((o[i] - c[i]) * (o[j] - c[j]) for o in palm) / n for j in range(3)] for i in range(3)]
    u = None
    for vec in reversed(sym3_eigen(cov)[1]):       # the widest direction across the axis
        u = unit(sub(vec, scale(ax, dot(vec, ax))))
        if u is not None:
            break
    w = cross(ax, u)
    lo_hi = []
    for vals in (along, [dot(o, u) for o in offs], [dot(o, w) for o in offs]):
        lo_hi.append((_pct_rank(vals, 100 - pct), _pct_rank(vals, pct)))
    mid = [(lo + hi) / 2.0 for lo, hi in lo_hi]
    centre = add(a, add(scale(ax, mid[0]), add(scale(u, mid[1]), scale(w, mid[2]))))
    return {'centre_cs': [round(x, 3) for x in centre], 'axes_cs': [[round(x, 6) for x in v] for v in (ax, u, w)],
            'extents_cm': [round(hi - lo, 2) for lo, hi in lo_hi], 'samples': len(points), 'palm_samples': len(palm)}


def _hand_shape(seg, m, ref, radius, reasons):
    """The hand's collider from its fit entry m (None: no shape; the reason was given): the measured box plus
    MARGIN_CM a face, else (too few vertices) a capsule hand -> knuckle with the forearm's radius, declared."""
    if not m:
        return None
    box = m.get('box')
    if box:
        return {'name': seg['name'], 'owner': seg['owner'], 'type': 'box', 'centre_cs': box['centre_cs'],
                'axes_cs': box['axes_cs'], 'extents_cm': [round(e + 2.0 * MARGIN_CM, 2) for e in box['extents_cm']],
                'role': HAND_ROLE}
    a, b = ref.get(m['bone']), ref.get(m['end'])
    if seg['forearm'] in radius and a is not None and b is not None:
        reasons.append('%s: a capsule with %s\'s radius (%.2f cm): the fit measured no hand box (under %d vertices)'
                       % (seg['name'], seg['forearm'], radius[seg['forearm']], HAND_MIN_SAMPLES))
        return _capsule(seg['name'], seg['owner'], a, b, radius[seg['forearm']] + MARGIN_CM, HAND_ROLE)
    reasons.append(_no_hand(seg['owner']) + 'no hand box measured and no forearm radius to stand in')
    return None


def hand_owned(shapes):
    """The names of the shapes on a hand bone (a HAND_ROLE shape's owner): the hand colliders and any copy of one.
    What the body-clearance measures leave out (dyn_analyze.collider_clearance), as the retarget does
    (mocap_retarget.swing_capsules)."""
    owners = {s['owner'] for s in shapes if s.get('role') == HAND_ROLE}
    return {s['name'] for s in shapes if s.get('owner') in owners}


def _hand_symmetry(shapes, reasons):
    """Each hand keeps its own box. Two boxes whose extents differ by more than SYMMETRY_TOL are named, not mirrored:
    the limbs' mirror guards against something skinned to one side, which the hand's region already leaves out (held
    props); a hand's hierarchy may differ by side (Aurora: metacarpals on the left only) while its skin does not."""
    box = {s['name']: s for s in shapes if s.get('role') == HAND_ROLE and s['type'] == 'box'}
    l, r = box.get('hand_l'), box.get('hand_r')
    if l and r and any(abs(x - y) > SYMMETRY_TOL * min(x, y) for x, y in zip(l['extents_cm'], r['extents_cm'])):
        reasons.append('asymmetric hand fit (extents %s vs %s cm): each hand keeps its own' % (
            l['extents_cm'], r['extents_cm']))


def body_segments(roles, hierarchy, chains, hand_tips=None):
    """[{'name', 'owner', 'bone', 'end', 'region', 'torso'}] and [{'name', 'owner', 'bone', 'region'}] (blobs).
    A segment's region is its bone plus the helper bones under it (twist, corrective...) that are neither a body role
    nor part of a chain nor under another role bone: the vertices the body itself moves with that bone.
    A hand's segment ('hand': True, 'forearm': its forearm's segment name) runs to hand_tip, from the hierarchy, or
    from hand_tips ({hand bone: tip}) when given; a hand without a tip has no segment."""
    def helpers(b):
        return segment_region(roles, hierarchy, chains, b)

    segs, blobs = [], []
    r = roles
    if r.get('pelvis') and r.get('thigh_l') and r.get('thigh_r'):
        segs.append({'name': 'hips', 'owner': r['pelvis'], 'bone': r['thigh_l'], 'end': r['thigh_r'],
                     'region': helpers(r['pelvis']), 'torso': False})
    spine = list(r.get('spine') or [])
    # The WAIST, pelvis -> first spine bone (a chest strip's end was seen sliding behind the belt at the stop). The
    # hips capsule runs across the hip joints, so its radius is the skirt below, and nothing was fitted at belt height;
    # measured on the pelvis's own vertices between the two joints, this one is the belt.
    if r.get('pelvis') and spine:
        segs.append({'name': 'waist', 'owner': r['pelvis'], 'bone': r['pelvis'], 'end': spine[0],
                     'region': helpers(r['pelvis']), 'torso': True})
    column = spine + ([r['neck']] if r.get('neck') else [])
    for a, b in zip(column, column[1:]):
        segs.append({'name': 'torso_' + a, 'owner': a, 'bone': a, 'end': b, 'region': helpers(a), 'torso': True})
    if r.get('neck') and r.get('head'):
        segs.append({'name': 'neck', 'owner': r['neck'], 'bone': r['neck'], 'end': r['head'],
                     'region': helpers(r['neck']), 'torso': False})
        blobs.append({'name': 'head', 'owner': r['head'], 'bone': r['head'], 'region': helpers(r['head'])})
    for s in 'lr':
        for a, b in (('upperarm', 'lowerarm'), ('lowerarm', 'hand'), ('hand', None), ('thigh', 'calf'),
                     ('calf', 'foot')):
            if b is None:
                hand = r.get('hand_' + s)
                tip = (hand_tips or {}).get(hand) if hand_tips is not None else \
                    hand_tip(hierarchy.get('parents') or {}, hand)
                if hand and tip:
                    segs.append({'name': 'hand_' + s, 'owner': hand, 'bone': hand, 'end': tip, 'region': helpers(hand),
                                 'torso': False, 'hand': True, 'forearm': 'lowerarm_' + s})
                continue
            ba, bb = r.get(a + '_' + s), r.get(b + '_' + s)
            if ba and bb:
                segs.append({'name': '%s_%s' % (a, s), 'owner': ba, 'bone': ba, 'end': bb, 'region': helpers(ba),
                             'torso': False})
    return segs, blobs


def _trunk_segment(seg, roles):
    """True for a body_segments segment on the trunk: carried by the pelvis or a spine bone (hips, waist, torso_*)."""
    spine = roles.get('spine') or []
    return seg['owner'] == roles.get('pelvis') or seg['owner'] in (spine if isinstance(spine, list) else [spine])


def frame(ref, roles):
    """(left-right, forward, up) from the reference pose, or None: left-right = horizontal thigh_l - thigh_r,
    forward = horizontal foot_l -> ball_l orthogonalised, up = +Z."""
    try:
        lr = unit([ref[roles['thigh_l']][0] - ref[roles['thigh_r']][0],
                   ref[roles['thigh_l']][1] - ref[roles['thigh_r']][1], 0.0])
        fw = [ref[roles['ball_l']][0] - ref[roles['foot_l']][0], ref[roles['ball_l']][1] - ref[roles['foot_l']][1], 0.0]
    except (KeyError, TypeError):
        return None
    if lr is None:
        return None
    fw = unit(sub(fw, scale(lr, dot(fw, lr))))
    return (lr, fw, [0.0, 0.0, 1.0]) if fw else None


def sim_parts(doc):
    """The parts a backend simulates (docs/specs/2026-10-27-secondary-motion-backends-design.md §3.1), each with 'root' and 'bones'. A profile from before the
    parts list (chains but no `secondary`) is an error, not zero parts: re-run hero_intake.py on it."""
    if 'secondary' not in doc:
        if doc.get('chains'):
            raise ValueError('profile %s has chains but no secondary.parts: re-run hero_intake.py' % doc.get('rig'))
        return []
    return doc['secondary']['parts']


def fit_specs(doc, mesh):
    """What hero_intake_fit.py measures. The torso's split axis should be the body's left-right, but that frame comes
    from reference positions the fit itself returns, so torso segments are measured split along component X and Y
    both and build() keeps the one nearer the body's left-right."""
    roles = doc.get('roles', {})
    segs, blobs = body_segments(roles, mesh['hierarchy'], sim_parts(doc))
    specs = {'segments': [], 'blobs': [], 'chains': [{'root': c['root'], 'bones': c['bones']}
                                                      for c in sim_parts(doc)]}
    parents = mesh['hierarchy'].get('parents') or {}
    props = {p['bone'] for p in doc.get('held_props') or []}
    carried = carried_bones(doc)
    for s in segs:
        spec = {k: s[k] for k in ('name', 'bone', 'end', 'region')}
        if s.get('hand'):
            # a held prop is not the hand: its vertices (a sword, an axe) would size the hand's box
            spec['region'] = [b for b in s['region'] if not ({b} | set(_ancestors(parents, b))) & props]
            spec['box'] = True                                  # hero_intake_fit measures hand_box over the region
        if _trunk_segment(s, roles):
            # also its trunk surface (THE TRUNK THE ARMS PASS), for body_shapes
            spec['trunk'] = {'region': trunk_region(roles, mesh['hierarchy'], s['owner'], carried)}
        specs['segments'].append(dict(spec))
        spec.pop('trunk', None)
        if s['torso']:
            for axis_name, axis in (('x', [1.0, 0.0, 0.0]), ('y', [0.0, 1.0, 0.0])):
                specs['segments'].append(dict(spec, name='%s@split%s' % (s['name'], axis_name), split_axis=axis))
    reasons = doc.setdefault('reasons', [])
    for side in HAND_SIDES:
        hand = roles.get('hand_' + side)
        why = _hand_tip(parents, hand)[1] if hand else None
        if hand and why and _no_hand(hand) + why not in reasons:
            reasons.append(_no_hand(hand) + why)           # fail closed, said (build adds nothing more)
    specs['blobs'] = [{k: b[k] for k in ('name', 'bone', 'region')} for b in blobs]
    ref = [v for v in roles.values() if isinstance(v, str)] + list(roles.get('spine') or [])
    ref += [b for c in sim_parts(doc) for b in c['bones']]
    ref += [s['end'] for s in segs if s.get('hand')]                # the hand capsules' far ends (build reads them)
    specs['ref_bones'] = sorted(set(ref))
    specs['props'] = sorted(p['bone'] for p in doc.get('held_props') or [])     # each held prop's extent (#65)
    return specs

# ---------------------------------------------------------------- build


def _capsule(name, owner, a, b, radius, role):
    return {'name': name, 'owner': owner, 'type': 'capsule', 'a_cs': [round(v, 3) for v in a],
            'b_cs': [round(v, 3) for v in b], 'radius_cm': round(radius, 2), 'role': role}


def _shape_distance(p, s):
    """Distance from point p to the shape's surface (negative inside), component space, reference pose."""
    if s['type'] == 'capsule':
        _, q = seg_closest(p, s['a_cs'], s['b_cs'])
        return math.dist(p, q) - s['radius_cm']
    c, ax = s['centre_cs'], s['axes_cs']
    loc = [dot(sub(p, c), a) for a in ax]
    half = [e / 2.0 for e in s['extents_cm']]
    out = [max(abs(l) - h, 0.0) for l, h in zip(loc, half)]
    inside = min(h - abs(l) for l, h in zip(loc, half))
    return norm(out) if any(out) else -inside


def posed_distance(p, s, tm):
    """Distance from p to a localized shape (negative inside) with its owner at component-space transform
    tm = [tx, ty, tz, qx, qy, qz, qw]: the shape TM is applied relative to its owner (RigParticleSimulation.cpp:620)."""
    t, q, loc = tm[:3], tm[3:], s['local']
    centre, rot = add(t, qrot(q, loc['translation'])), qmul(q, loc['rotation_xyzw'])
    if s['type'] == 'capsule':
        half = scale(qrot(rot, [0.0, 0.0, 1.0]), loc['length_cm'] / 2.0)
        _, c = seg_closest(p, sub(centre, half), add(centre, half))
        return math.dist(p, c) - loc['radius_cm']
    lp = qrot(qconj(rot), sub(p, centre))
    half = [e / 2.0 for e in loc['extents_cm']]
    out = [max(abs(l) - h, 0.0) for l, h in zip(lp, half)]
    return norm(out) if any(out) else -min(h - abs(l) for l, h in zip(lp, half))


def _localize(s, tms):
    """The shape's transform relative to its owner in the reference pose: what the rig spawns, and what places the
    shape on a recorded pose."""
    tm = tms.get(s['owner'])
    if tm is None:
        return
    if s['type'] == 'capsule':
        a, b = s['a_cs'], s['b_cs']
        rot = q_z_to(sub(b, a)) if norm(sub(b, a)) > 1e-6 else [0.0, 0.0, 0.0, 1.0]
        pos, q = to_local(tm, scale(add(a, b), 0.5), rot)
        s['local'] = {'translation': [round(v, 4) for v in pos], 'rotation_xyzw': [round(v, 6) for v in q],
                      'radius_cm': s['radius_cm'], 'length_cm': round(norm(sub(b, a)), 2)}
    else:
        pos, q = to_local(tm, s['centre_cs'], q_from_axes(*s['axes_cs']))
        s['local'] = {'translation': [round(v, 4) for v in pos], 'rotation_xyzw': [round(v, 6) for v in q],
                      'extents_cm': s['extents_cm']}


def _rest_shape(chain, shape, nearest, reasons, particle_radius=PARTICLE_RADIUS_CM):
    """The chain's own copy of a body shape it already rests against, shrunk until the chain's rest pose (its closest
    approach to the shape's axis, `nearest`) clears it by the particle radius + REST_GAP_CM. It stays round: a flat
    rest box riding a thigh acted as a paddle and flung the front loincloth to -73 deg (measured), where a capsule lets
    the cloth slide around the limb."""
    a, b = shape['a_cs'], shape['b_cs']
    radius = nearest - particle_radius - REST_GAP_CM
    if radius < MIN_REST_RADIUS_CM:
        reasons.append('rest shape skipped for %s on %s (kept the original): it rests %.1f cm from the axis (fitted %.1f)'
                       % (chain['root'], shape['name'], nearest, shape['radius_cm']))
        return None
    rest = _capsule('rest_%s_%s' % (chain['root'], shape['name']), shape['owner'], a, b, radius, 'rest')
    rest['for_chain'], rest['shrunk_from_cm'] = chain['root'], shape['radius_cm']
    return rest


def flap_vertex_sets(vweights, leaf, own_bones, dominant=0.5, min_samples=5):
    """(dominated, free, use_free) vertex indices of a single-bone flap. Dominated: the flap bone carries >= `dominant`
    of the weight. Free: dominated, and the flap bone plus its own descendants (`own_bones`: twist helpers, tails)
    carry all of it, i.e. nothing outside the flap moves it. use_free: the free set is the flap's mass (a majority, and
    enough samples), so its tip should follow that set rather than everything the bone dominates."""
    dom = [i for i, w in enumerate(vweights) if w.get(leaf, 0.0) >= dominant]
    free = [i for i in dom if sum(w for b, w in vweights[i].items() if b in own_bones) >= FREE_WEIGHT]
    return dom, free, len(free) >= min_samples and len(free) >= FREE_MAJORITY * len(dom)


def part_vertex_sets(vweights, bones, dominant=0.5):
    """(dominated, free) vertex indices of a part's bones together (a chain): dominated, they carry >= `dominant` of
    the weight; free, dominated and they carry all of it (FREE_WEIGHT), so nothing outside the part moves the vertex."""
    bones = set(bones)
    share = [sum(w for b, w in vw.items() if b in bones) for vw in vweights]
    dom = [i for i, s in enumerate(share) if s >= dominant]
    return dom, [i for i in dom if share[i] >= FREE_WEIGHT]


def hangs_free(part, skin, ref, tails):
    """None when the part hangs free, else why not (a behaviour with `hangs_free`, dynamics_behaviours.json: the small
    accessories, #108). Free: a piece of its own, FREE_MAJORITY of the vertices it dominates moved by it alone (the fit's
    `skin`; none measured is not free). Hangs: at the reference pose its point farthest from its root (a bone of it or
    a fitted tail's end) lies further below the root than to its side, within 45 deg of straight down: a part mounted
    sideways or upright, or lying along the body, keeps its animated pose."""
    if not skin or skin['dominant'] < 1 or skin['free'] < FREE_MAJORITY * skin['dominant']:
        return 'not a piece of its own (%s of %s vertices its own)' % (
            (skin or {}).get('free'), (skin or {}).get('dominant'))
    root = ref.get(part['root'])
    pts = [ref[b] for b in part['bones'][1:] if b in ref] + [t['end_cs'] for t in tails]
    if root is None or not pts:
        return 'no tip measured on its mesh'
    far = max(pts, key=lambda p: math.dist(p, root))
    drop, side = root[2] - far[2], math.hypot(far[0] - root[0], far[1] - root[1])
    if drop <= side:
        return 'does not hang below its pivot (tip %.0f deg from straight down)' % math.degrees(math.atan2(side, drop))
    return None


FACE_MIN_SAMPLES = 20      # a strip bone's face normal needs this many weighted vertices...
FACE_MIN_SPREAD = 0.05     # ...spread in two directions (lambda_mid / lambda_max at least this: not a line)...
FACE_MAX_FLAT = 0.35       # ...and flat (sqrt(lambda_min / lambda_mid) at most this: not a tube or a block)


def sym3_eigen(m, sweeps=50):
    """Eigenvalues (ascending) and unit eigenvectors of a symmetric 3x3 matrix (cyclic Jacobi)."""
    a = [row[:] for row in m]
    v = [[1.0 if i == j else 0.0 for j in range(3)] for i in range(3)]
    for _ in range(sweeps):
        off = a[0][1] ** 2 + a[0][2] ** 2 + a[1][2] ** 2
        if off < 1e-18:
            break
        for p, q in ((0, 1), (0, 2), (1, 2)):
            if abs(a[p][q]) < 1e-30:
                continue
            th = (a[q][q] - a[p][p]) / (2.0 * a[p][q])
            t = (1.0 if th >= 0 else -1.0) / (abs(th) + math.sqrt(th * th + 1.0))
            c = 1.0 / math.sqrt(t * t + 1.0)
            s = t * c
            for k in range(3):
                akp, akq = a[k][p], a[k][q]
                a[k][p], a[k][q] = c * akp - s * akq, s * akp + c * akq
            for k in range(3):
                apk, aqk = a[p][k], a[q][k]
                a[p][k], a[q][k] = c * apk - s * aqk, s * apk + c * aqk
            for k in range(3):
                vkp, vkq = v[k][p], v[k][q]
                v[k][p], v[k][q] = c * vkp - s * vkq, s * vkp + c * vkq
    pairs = sorted(((a[i][i], [v[0][i], v[1][i], v[2][i]]) for i in range(3)), key=lambda e: e[0])
    return [e[0] for e in pairs], [e[1] for e in pairs]


def face_normal(points, weights, bone, nxt, host):
    """A strip bone's face normal, component space, from the vertices it moves (`points`, influence `weights`), or
    (None, reason). The normal is the smallest-spread axis of the weighted covariance, taken perpendicular to the bone
    (bone -> nxt) and signed to point AWAY from the host body (`host`: a point inside it, e.g. the chain's parent
    bone), so mirrored strips get mirrored normals. Not flat enough, too few vertices, or spread along a line only:
    no normal (the part gets no twist)."""
    wsum = sum(weights)
    if len(points) < FACE_MIN_SAMPLES or wsum <= 0.0:
        return None, '%d vertices (need %d)' % (len(points), FACE_MIN_SAMPLES)
    c = [sum(w * p[k] for p, w in zip(points, weights)) / wsum for k in range(3)]
    cov = [[sum(w * (p[i] - c[i]) * (p[j] - c[j]) for p, w in zip(points, weights)) / wsum for j in range(3)]
           for i in range(3)]
    lam, vec = sym3_eigen(cov)
    if lam[2] <= 0.0 or lam[1] / lam[2] < FACE_MIN_SPREAD:
        return None, 'spread along a line (mid/max %.3f, need %.2f)' % (lam[1] / lam[2] if lam[2] > 0 else 0.0,
                                                                         FACE_MIN_SPREAD)
    flat = math.sqrt(max(lam[0], 0.0) / lam[1])
    if flat > FACE_MAX_FLAT:
        return None, 'not flat (thickness/width %.2f, max %.2f)' % (flat, FACE_MAX_FLAT)
    axis = unit(sub(nxt, bone))
    n = sub(vec[0], scale(axis, dot(vec[0], axis)))
    if norm(n) < 1e-6:
        return None, 'face normal along the bone'
    n = unit(n)
    out = sub(c, host)
    if dot(n, out) < 0.0:
        n = scale(n, -1.0)
    return n, round(flat, 3)


def _dense_why(spec, behaviour, bones, ref, tails, shapes, roles):
    """None when dyn_dense.select gives this chain a helper chain in the reference pose (its bones in order, then
    its kept tail's end), else why not. The rig applies the same rule to its own hierarchy."""
    import dyn_dense   # it imports this module
    pos = [ref.get(b) for b in bones] + [t['end_cs'] for t in tails]
    if any(p is None for p in pos):
        return 'not every bone is in the reference pose'
    lengths = [math.dist(a, b) for a, b in zip(pos, pos[1:])]
    # a limb collider with no owner-relative transform (its owner has no reference transform in the fit, _localize)
    # has no size the rule can read: said, never a crash, never measured as some other limb
    unplaced = sorted(s['name'] for s in dyn_dense._limbs(spec, shapes, dyn_dense.limb_bones(roles))
                      if 'local' not in s)
    if unplaced:
        return 'limb collider%s %s not localized: no reference transform of %s in the fit' % (
            's' if len(unplaced) > 1 else '', ', '.join(unplaced), ', '.join(sorted(
                {s['owner'] for s in shapes if s['name'] in unplaced})))
    _ns, why = dyn_dense.select(spec, behaviour, bones, dict(zip(bones[1:], bones)), shapes, lengths,
                                dyn_dense.limb_bones(roles))
    return why


def lost_link_radii(old, new):
    """The chains whose measured link radii (colliders.chains.<root>.link_radius_cm) the profile `old` carries and a
    regenerated `new` would drop, sorted. A chain that loses them leaves the dense solver for the main one (its
    passes, its limits, its probes' radii), so a regeneration must not drop them silently (hero_intake refuses)."""
    had = {r for r, s in ((old or {}).get('colliders') or {}).get('chains', {}).items() if s.get('link_radius_cm')}
    has = {r for r, s in ((new or {}).get('colliders') or {}).get('chains', {}).items() if s.get('link_radius_cm')}
    return sorted(had - has)


def link_reason(entry):
    """The profile reason for one colliders.chain_links entry."""
    a, b = entry['chains']
    text = ('%s and %s linked softly (%s Hz, damping ratio %s) at the joints whose link volumes touch in the reference '
            'pose (closest approach %.2f cm): %s' % (a, b, entry['strength_hz'], entry['damping_ratio'],
                                                     entry['clearance_cm'], entry['pairs']))
    c = entry.get('contact')
    if c:
        text += ('; kept from passing through each other by contact helpers of %s cm radius (%s per segment of %s, %s '
                 'of %s)' % (c['radius_cm'], c['helpers'][a], a, c['helpers'][b], b))
    return text


def lost_chain_links(old, new):
    """The chain pairs the profile `old` links softly (colliders.chain_links, dyn_dense.neighbour_links) and a
    regenerated `new` would not, while both chains are still dense in `new`, sorted ['a+b']. Losing them puts the
    strands back to crossing through each other without a word, so a regeneration must not drop them silently
    (hero_intake refuses, as for lost_link_radii). A pair lost because one of its chains left the dense solver or the
    parts is not named here: that change is named and gated where it happens (lost_link_radii, the parts change).
    A pair still linked whose contact helpers `new` drops is named too ('a+b contact'): its weak springs alone let the
    strands pass through each other (dyn_dense, LINK_STRENGTH_HZ)."""
    def pairs(doc, contact=False):
        return {tuple(e['chains']) for e in ((doc or {}).get('colliders') or {}).get('chain_links') or []
                if not contact or e.get('contact')}
    dense = {r for r, s in (((new or {}).get('colliders') or {}).get('chains') or {}).items()
             if s.get('link_radius_cm')}
    lost = ['%s+%s' % p for p in pairs(old) - pairs(new) if set(p) <= dense]
    lost += ['%s+%s contact' % p for p in (pairs(old, True) - pairs(new, True)) & pairs(new) if set(p) <= dense]
    return sorted(lost)


# THE BODY'S OWN SHAPES (#120): colliders.body_shapes. colliders.shapes is the solver's list: only the shapes some
# secondary chain collides with (build's `used`), so what a free arm was tested against hung on which hair, tail or
# flap chains a body has (Phase's chest capsule came and went with the flap grouping; a body whose chains collide with
# nothing has none). body_shapes is every body shape the fit made, whatever the chains: each segment's and the head's
# (role 'body', placed and localized as in shapes, each with its 'segment'), made before the `used` filter. A segment
# the fit could not place (no measurement, no reference position, no owner transform) is in colliders.body_missing
# {segment: why}, never just absent: the readers treat a body with one missing as incomplete, not as a smaller body,
# and hero_intake refuses a regeneration that loses one the profile had (lost_arm_body). The hands (THE HANDS) are
# not in it, nor in colliders.body_segments: their boxes are the chains' (shapes); a free arm's own hand is its piece
# (mocap_retarget.arm_parts), and the retarget's clearance leaves every hand-owned shape out (swing_capsules).
#
# A trunk segment (_trunk_segment) is also fitted to the trunk the arm passes (TRUNK THE ARMS PASS): its replacement
# is accepted only if it CONTAINS the measured surface where the arm reaches it, checked, not estimated. The
# postcondition, recorded per segment in colliders.body_fit with the evidence: every surface point in the lateral
# sector (per side, counted per bin along the segment) lies at least MARGIN_CM inside the replacement (zero misses);
# every surface point the fitted shape contained, in any direction, the replacement contains too (nothing lost in
# front or behind); on each side it reaches no further out than the fitted shape and on one side at least
# TRUNK_THINNER_CM less; and it reaches no further forward or back. The candidates, all built from those points:
#   'one'    one capsule on the segment, radius the farthest sector point + MARGIN_CM (convex: by construction);
#   'sides'  a segment along the body (a spine segment): one capsule per side, moved out along left-right, the radius
#            and offset the grid search's least reach that contains that side's points;
#   'ends'   a segment running left-right (the hips between the hip joints): the fitted radius, each end pulled in
#            toward the middle as far as containment allows.
# The narrowest valid one (sum of the two sides' reach) is kept, 'fit': 'trunk'; with none valid, too few points on a
# side, or no left-right from the thighs, the fitted shape(s) stay, 'fit': 'fitted', and body_fit says why with the
# fitted shape's own containment counts. Either way body_fit's 'rejected' {candidate: why} names every check each
# candidate failed (or why it could not be made, or that it was valid but not the narrowest), and 'carried_in_surface' the
# carried_bones a fit from before trunk_region left them out still measured the surface over. Read by the free arm's rest, ease and guard and the arm pose measure
# (mocap_retarget.arm_body_shapes); the dynamics rig never reads it (dyn_gate.solver_colliders).


def _left_right(ref, roles):
    """The body's horizontal left-right (thigh_l - thigh_r) from the reference pose, or None. Only the thighs: a rig
    without ball bones (Grux's fit has none) has no forward for frame() but still has its sides."""
    try:
        return unit([ref[roles['thigh_l']][0] - ref[roles['thigh_r']][0],
                     ref[roles['thigh_l']][1] - ref[roles['thigh_r']][1], 0.0])
    except (KeyError, TypeError):
        return None


def _caps_gap(p, caps):
    """How far p lies outside the capsules [(a, b, radius)] (negative: inside by that much)."""
    return min(math.dist(p, seg_closest(p, ca_, cb)[1]) - r for ca_, cb, r in caps)


def trunk_reach(caps, a, b, lr):
    """{'+1', '-1': how far out along left-right lr each side the capsules [(a, b, radius)] reach from the segment's
    middle; 'forward': how far forward or back (horizontal, across lr)}."""
    mid = scale(add(a, b), 0.5)
    fw = unit(cross([0.0, 0.0, 1.0], lr)) or [0.0, 1.0, 0.0]
    out = {'+1': -float('inf'), '-1': -float('inf'), 'forward': 0.0}
    for ca_, cb, r in caps:
        for e in (ca_, cb):
            off = sub(e, mid)
            out['+1'] = max(out['+1'], dot(off, lr) + r)
            out['-1'] = max(out['-1'], -dot(off, lr) + r)
            out['forward'] = max(out['forward'], abs(dot(off, fw)) + r)
    return {k: round(v, 2) for k, v in out.items()}


def trunk_sides(points, a, b, lr, sector_deg=TRUNK_SECTOR_DEG):
    """{+1: [...], -1: [...]}: the points in the lateral sector each side (their offset from the segment within
    sector_deg of left-right lr, the sign the side)."""
    c = math.cos(math.radians(sector_deg))
    out = {1: [], -1: []}
    for p in points:
        off = sub(p, seg_closest(p, a, b)[1])
        n, l = norm(off), dot(off, lr)
        if n > 1e-9 and abs(l) >= c * n:
            out[1 if l > 0 else -1].append(p)
    return out


def trunk_containment(caps, sides, a, b, bins=TRUNK_BINS):
    """The postcondition's evidence, per side ('+1', '-1'): {'samples', 'bins' (points per bin along a -> b),
    'outside' (points not at least MARGIN_CM inside the capsules), 'outside_bins', 'worst_outside_cm' (the farthest
    such point past that depth; 0 with none)}."""
    out = {}
    for s, pts in sides.items():
        rec = {'samples': len(pts), 'bins': [0] * bins, 'outside': 0, 'outside_bins': [0] * bins,
               'worst_outside_cm': 0.0}
        for p in pts:
            i = min(bins - 1, int(seg_closest(p, a, b)[0] * bins))
            rec['bins'][i] += 1
            g = _caps_gap(p, caps) + MARGIN_CM
            if g > 1e-6:
                rec['outside'] += 1
                rec['outside_bins'][i] += 1
                rec['worst_outside_cm'] = max(rec['worst_outside_cm'], round(g, 2))
        out['%+d' % s] = rec
    return out


def _contains(caps, sector, kept):
    return all(_caps_gap(p, caps) + MARGIN_CM <= 1e-6 for p in sector) and \
        all(_caps_gap(p, caps) <= 1e-6 for p in kept)


def _grid(lo, hi, step=TRUNK_STEP_CM):
    n = max(0, int(math.ceil((hi - lo) / step)))
    return [lo + i * step for i in range(n + 1)]


def _lost(caps, kept):
    return sum(1 for p in kept if _caps_gap(p, caps) > 1e-6)


def _trunk_candidates(a, b, fitted, sides, kept, lr, why=None):
    """{'one': caps, 'sides': caps, 'ends': caps} (THE BODY'S OWN SHAPES above), each [(a, b, radius)] containing the
    sector points (sides {+1, -1: [...]}) at MARGIN_CM depth and the points `kept` (what the fitted shape contains).
    why ({}): gains {kind: why it was not made} for each candidate of this segment's kind that could not be."""
    why = {} if why is None else why
    ax = unit(sub(b, a))
    sector = sides[1] + sides[-1]
    out = {}
    far = max(math.dist(p, seg_closest(p, a, b)[1]) for p in sector)
    one = [(a, b, far + MARGIN_CM)]
    if _contains(one, [], kept):
        out['one'] = one
    else:
        why['one'] = 'radius %.2f (farthest lateral point + margin) loses %d of the %d points the fitted shape holds' % (
            far + MARGIN_CM, _lost(one, kept), len(kept))
    if abs(dot(ax, lr)) < math.cos(math.radians(TRUNK_SECTOR_DEG)):
        # along the body: per side a capsule moved out along left-right; the least reach (offset + radius)
        pair = []
        for s in (1, -1):
            mine = sides[s]
            kept_s = [p for p in kept if s * dot(sub(p, seg_closest(p, a, b)[1]), lr) >= 0.0]
            best = None
            for r in _grid(MARGIN_CM + TRUNK_STEP_CM, far + MARGIN_CM):
                for o in _grid(0.0, far):
                    if best is not None and o + r >= best[0]:
                        break
                    sa, sb = add(a, scale(lr, s * o)), add(b, scale(lr, s * o))
                    if _contains([(sa, sb, r)], mine, kept_s):
                        best = (o + r, sa, sb, r)
                        break
            if best is None:
                why['sides'] = ('no offset and radius up to %.2f contains side %+d at margin depth and every point the '
                                'fitted shape holds on that side' % (far + MARGIN_CM, s))
                pair = None
                break
            pair.append(best[1:])
        if pair:
            out['sides'] = pair
    else:
        # running left-right: the fitted radius, each end pulled in toward the middle as far as containment allows
        r = max(c[2] for c in fitted)
        half = 0.5 * math.dist(a, b)
        ends = [list(a), list(b)]
        for i, (e, other) in enumerate(((a, b), (b, a))):
            d_best = 0.0
            for d in _grid(0.0, half):
                trial = list(ends)
                trial[i] = add(e, scale(unit(sub(other, e)), d))
                if not _contains([(trial[0], trial[1], r)], sector, kept):
                    break
                d_best = d
            ends[i] = add(e, scale(unit(sub(other, e)), d_best))
        out['ends'] = [(ends[0], ends[1], r)]
    return out


def _trunk_fit(s, mine, tr, ref, m, lr, carried=frozenset()):
    """(caps or None, body_fit record) for a trunk segment (THE BODY'S OWN SHAPES above). carried: carried_bones; a
    surface measured over one of them is named ('carried_in_surface')."""
    a, b = ref[m['bone']], ref[m['end']]
    fitted = [(x['a_cs'], x['b_cs'], x['radius_cm']) for x in mine]
    rec = {'fit': 'fitted', 'shape': None, 'reason': None, 'fitted_reach_cm': None, 'reach_cm': None,
           'containment': None, 'fitted_containment': None, 'rejected': {}, 'carried_in_surface': []}
    if lr is None:
        rec['reason'] = 'no left-right from the thighs'
        return None, rec
    rec['fitted_reach_cm'] = trunk_reach(fitted, a, b, lr)
    if not tr or not tr.get('points'):
        rec['reason'] = 'no trunk surface in the fit (fitted before #120: re-run hero_intake.py)'
        return None, rec
    # a fit measured before trunk_region left out what the body carries: its surface still holds it
    rec['carried_in_surface'] = sorted(set(tr.get('region') or []) & set(carried))
    pts = tr['points']
    sides = trunk_sides(pts, a, b, lr)
    rec['fitted_containment'] = trunk_containment(fitted, sides, a, b)
    short = ['%+d: %d' % (k, len(v)) for k, v in sides.items() if len(v) < TRUNK_MIN_SAMPLES]
    if short:
        rec['reason'] = 'too few surface points in the lateral sector (%s; need %d a side)' % (
            ', '.join(short), TRUNK_MIN_SAMPLES)
        return None, rec
    kept = [p for p in pts if _caps_gap(p, fitted) <= 1e-6]
    best, valid = None, {}
    f = rec['fitted_reach_cm']
    for kind, caps in _trunk_candidates(a, b, fitted, sides, kept, lr, rec['rejected']).items():
        reach = trunk_reach(caps, a, b, lr)
        cont = trunk_containment(caps, sides, a, b)
        why = []        # every check it fails, so a refusal says what to look at
        if any(c['outside'] for c in cont.values()):
            why.append('misses lateral points at margin depth (%s)' % ', '.join(
                '%s: %d' % (k, c['outside']) for k, c in sorted(cont.items())))
        if _lost(caps, kept):
            why.append('loses %d of the %d points the fitted shape holds' % (_lost(caps, kept), len(kept)))
        further = ['%s %.2f > %.2f' % (k, reach[k], f[k]) for k in ('+1', '-1', 'forward') if reach[k] > f[k] + 1e-6]
        if further:
            why.append('reaches further than the fitted shape (%s)' % ', '.join(further))
        if max(f[k] - reach[k] for k in ('+1', '-1')) < TRUNK_THINNER_CM - 1e-6:
            why.append('not %.2f cm narrower on either side' % TRUNK_THINNER_CM)
        if why:
            rec['rejected'][kind] = '; '.join(why)
            continue
        valid[kind] = reach
        if best is None or reach['+1'] + reach['-1'] < best[1]['+1'] + best[1]['-1']:
            best = (kind, reach, caps, cont)
    for kind, reach in valid.items():
        if kind != best[0]:
            rec['rejected'][kind] = 'valid, not chosen: %.2f cm side to side, %s %.2f' % (
                reach['+1'] + reach['-1'], best[0], best[1]['+1'] + best[1]['-1'])
    if best is None:
        rec['reason'] = ('no shape that contains its lateral surface and everything the fitted shape holds is '
                         'narrower than the fitted shape')
        if rec['carried_in_surface']:
            rec['reason'] += ('; the trunk surface was measured over carried parts (%s): re-run hero_intake.py'
                              % ', '.join(rec['carried_in_surface']))
        return None, rec
    rec.update(fit='trunk', shape=best[0], reach_cm=best[1], containment=best[3])
    return best[2], rec


def _body_shapes(parts, made, meas, ref, tms, lr, roles, missing, carried=frozenset()):
    """(body_shapes, body_fit): THE BODY'S OWN SHAPES above. missing {segment: why} gains every shape left with no
    owner transform. carried: carried_bones."""
    out, body_fit = [], {}
    for s in parts:
        mine = made.get(s['name'])
        if not mine:
            continue
        m = meas.get(s['name']) or {}
        if 'end' in s and _trunk_segment(s, roles):
            caps, body_fit[s['name']] = _trunk_fit(s, mine, m.get('trunk'), ref, m, lr, carried)
            if caps:
                for i, (a, b, r) in enumerate(caps):
                    name = s['name'] if len(caps) == 1 else '%s_%s' % (s['name'], 'p' if i == 0 else 'n')
                    cap = _capsule(name, s['owner'], a, b, r, 'body')
                    _localize(cap, tms)
                    out.append(dict(cap, fit='trunk', segment=s['name']))
                    if 'local' not in cap:
                        missing[s['name']] = 'no reference transform for %s' % s['owner']
                continue
        for x in mine:
            out.append(dict(x, local=dict(x['local']), fit='fitted', segment=s['name']) if 'local' in x else
                       dict(x, fit='fitted', segment=s['name']))
            if 'local' not in x:
                missing[s['name']] = 'no reference transform for %s' % s['owner']
    return out, body_fit


def arm_obstacles(doc):
    """{segment: [shape names]}: the shapes a free arm clears per anatomical segment, as mocap_retarget reads them
    (arm_body_shapes): body_shapes when the profile has them, else the solver's body shapes; only those placed on
    their bone (with 'local'). A shape from before body_shapes has no 'segment': its name says it (a split half
    '<segment>_p' / '_n')."""
    col = (doc or {}).get('colliders') or {}
    shapes = col['body_shapes'] if 'body_shapes' in col else [s for s in col.get('shapes', [])
                                                              if s.get('role') == 'body']
    out = {}
    for s in shapes:
        if 'local' not in s:
            continue
        seg = s.get('segment') or (s['name'][:-2] if s['name'][-2:] in ('_p', '_n') else s['name'])
        out.setdefault(seg, []).append(s['name'])
    return out


def lost_arm_body(old, new):
    """The segments the profile `old` gives a free arm an obstacle on (arm_obstacles) and a regenerated `new` does
    not, sorted. A body that loses its hips while keeping a spine capsule still looks like a body; hero_intake refuses
    it, as for lost_chain_links. A split pair becoming one capsule, or one becoming a pair, is the same segment."""
    return sorted(set(arm_obstacles(old)) - set(arm_obstacles(new)))


def opposite_limb_owners(part, roles):
    """The bones of the limb opposite the one that carries `part` (LIMB_ROLES: its parent is a role bone of one side's
    leg or arm), whose shapes it does not collide with (THE OPPOSITE LIMB); empty for a part the trunk carries. A part
    whose parent is a helper bone, not a role bone, is not placed on a limb here (the profile has no hierarchy). Only a
    short flap (kind 'flap', a single bone) is spared the opposite limb: a chain is long enough to swing across into
    the other leg or arm and must keep meeting it."""
    if part.get('kind') != 'flap':
        return set()
    parent = part.get('parent')
    for limb in LIMB_ROLES:
        for side, other in (('l', 'r'), ('r', 'l')):
            if parent and parent in {roles.get('%s_%s' % (r, side)) for r in limb}:
                return {roles['%s_%s' % (r, other)] for r in limb if roles.get('%s_%s' % (r, other))}
    return set()


def build(doc, fit):
    """doc['colliders'] from a fit: {'shapes': [...], 'body_shapes': [...] (THE BODY'S OWN SHAPES above), 'chains':
    {root: {'particle_radius_cm', 'collides_with'}}}."""
    roles = doc.get('roles', {})
    ref, tms = fit.get('ref_cs', {}), fit.get('ref_tm', {})
    reasons = doc.setdefault('reasons', [])
    fr = frame(ref, roles)
    meas = fit.get('segments', {})
    # names/owners only; each hand's far end is the one its fit measured
    tips = {meas[n]['bone']: meas[n]['end'] for n in ('hand_' + s for s in HAND_SIDES) if n in meas}
    segs, blobs = body_segments(roles, {'parents': {}, 'bones': []}, sim_parts(doc), hand_tips=tips)
    for s in HAND_SIDES:
        hand = roles.get('hand_' + s)
        if hand and 'hand_' + s not in meas and not any(r.startswith(_no_hand(hand)) for r in reasons):
            # fail closed, said: no measured far end, no hand collider (fit_specs names why when it saw the hierarchy)
            reasons.append(_no_hand(hand) + 'the fit measured no hand_%s segment (no middle finger under the hand, '
                           'collider_autofit.hand_tip; or a fit from before hand colliders: re-run the intake fit)' % s)
    # symmetry on paired limbs (not the hands: each is a box fitted on its own, hand_shapes)
    radius = {k: v['radius_cm'] for k, v in meas.items() if '@' not in k and v.get('radius_cm') is not None}
    for name in sorted(radius):
        if name.startswith('hand_'):
            continue
        if name.endswith('_l') and name[:-2] + '_r' in radius:
            l, r = meas[name], meas[name[:-2] + '_r']
            if abs(l['radius_p50_cm'] - r['radius_p50_cm']) > SYMMETRY_TOL * min(l['radius_p50_cm'], r['radius_p50_cm']):
                small, big = (name, name[:-2] + '_r') if l['radius_p50_cm'] < r['radius_p50_cm'] else \
                             (name[:-2] + '_r', name)
                radius[big] = radius[small]
                reasons.append('asymmetric %s fit (median %.1f vs %.1f cm): %s mirrored from %s'
                               % (name[:-2], meas[small]['radius_p50_cm'], meas[big]['radius_p50_cm'], big, small))
    shapes = []
    forearm_of = {}         # {hand shape: its forearm's shape}: a chain that reaches the forearm reaches the hand
    made = {}           # {segment or blob name: the shapes made for it}, for body_shapes
    body_missing = {}   # {segment or blob name: why no shape}, for body_shapes' readers
    body_empty = {}     # {segment: why}: measured, and no vertex on it (Aurora's 5.9 cm spine_02): no surface to miss
    for s in segs:
        m = meas.get(s['name'])
        if s.get('hand'):
            # the hand's box is the dynamics chains' (shapes) only, never in body_shapes: a free arm's hand is its
            # own piece (mocap_retarget.arm_parts), and swing_capsules leaves every hand-owned shape out (THE HANDS)
            got = _hand_shape(s, m, ref, radius, reasons)
            if got:
                shapes.append(got)
                forearm_of[s['name']] = s['forearm']
            continue
        if m and s['name'] not in radius and m.get('samples') == 0:
            body_empty[s['name']] = 'no vertex on it (0 samples)'
            continue
        if not m or s['name'] not in radius:
            body_missing[s['name']] = 'not measured' if not m else 'no radius measured'
            continue
        a, b = ref.get(m['bone']), ref.get(m['end'])
        if a is None or b is None:
            body_missing[s['name']] = 'no reference position for %s' % (m['bone'] if a is None else m['end'])
            continue
        first = len(shapes)
        whole = radius[s['name']] + MARGIN_CM
        split = None
        if s['torso'] and fr:
            axis_name = 'x' if abs(fr[0][0]) >= abs(fr[0][1]) else 'y'
            sm = meas.get('%s@split%s' % (s['name'], axis_name), {}).get('halves', {})
            if len(sm) == 2 and all(h.get('radius_cm') for h in sm.values()):
                if radius[s['name']] > SPLIT_RATIO * max(h['radius_cm'] for h in sm.values()):
                    split = (axis_name, sm)
        if split:
            axis = [1.0, 0.0, 0.0] if split[0] == 'x' else [0.0, 1.0, 0.0]
            for key, h in sorted(split[1].items()):
                off = scale(axis, h['offset_cm'])
                shapes.append(_capsule('%s_%s' % (s['name'], 'p' if key == '+1' else 'n'), s['owner'], add(a, off),
                                       add(b, off), h['radius_cm'] + MARGIN_CM, 'body'))
        else:
            shapes.append(_capsule(s['name'], s['owner'], a, b, whole, 'body'))
        made[s['name']] = shapes[first:]
    _hand_symmetry(shapes, reasons)
    for bl in blobs:
        m = fit.get('blobs', {}).get(bl['name'])
        if m and m.get('radius_cm'):
            c = m['centre_cs']
            shapes.append(_capsule(bl['name'], bl['owner'], c, c, m['radius_cm'] + MARGIN_CM, 'body'))
            made[bl['name']] = shapes[-1:]
        else:
            body_missing[bl['name']] = 'not measured' if not m else 'no radius measured'
    for s in shapes:
        _localize(s, tms)
    body_shapes, body_fit = _body_shapes(segs + blobs, made, meas, ref, tms, _left_right(ref, roles), roles,
                                         body_missing, carried_bones(doc))
    body_names = [x['name'] for x in segs + blobs if not x.get('hand')]     # the hands are not the arms' body
    for name, f in sorted(body_fit.items()):
        if f['fit'] == 'fitted':
            reasons.append('body shape %s keeps its fitted shape: %s' % (name, f['reason']))
    for name, why in sorted(body_missing.items()):
        reasons.append('body shape %s missing: %s' % (name, why))
    widths = {k: v['half_width_cm'] for k, v in fit.get('chains', {}).items()}
    # Each part's behaviour (dynamics_behaviours.json, or the profile's pick in secondary.behaviours), resolved HERE so
    # the collision groups below, the rig's spawners and the gate's profile digest all see one assignment.
    lib = dyn_behaviours.load()
    chosen = doc.get('secondary', {}).get('behaviours', {})
    known = {c.get('id', c['root']) for c in sim_parts(doc)}
    stray = sorted(k for k in set(chosen) - known if dyn_behaviours.attachment_key(k) is None)
    if stray:
        raise ValueError('secondary.behaviours names parts the intake did not find: %s' % ', '.join(stray))
    behaviour = {c['root']: dyn_behaviours.resolve(dict(c, id=c.get('id', c['root'])), lib, chosen)
                 for c in sim_parts(doc)}
    # one attachment of a rigid hub with its own particle properties ('<part id>/<bone>', dyn_behaviours)
    attachments = dyn_behaviours.attachment_picks(chosen, lib, sim_parts(doc), behaviour)
    chains_out = {}
    rest_shapes = []
    dropped = []
    barred = {}          # {root: the opposite limb's bones} (THE OPPOSITE LIMB), for the loop and flap_groups
    dense_points = {}    # {root: reference joints} of every chain given link radii
    for c in sim_parts(doc):
        # TAILS (a chest strip's fringe and feather were seen sinking into the belt at the stop). The mesh hangs past
        # a chain's leaf bone, and nothing there collides: the leaf's particle sits on the bone. A tail longer than the
        # particle radius gets its own particle at the measured end (the rig adds a Null there, which the chain search
        # picks up, RigDynamicsExecutionHelpers.cpp:173), and counts as one of the chain's points below.
        # A flap's tip only has to clear the smallest flap particle; a chain's leaf, the chain particle (the
        # chain threshold dropped short feathers as "no tip").
        # PAINTED flaps (2026-10-28, a necklace's side pieces; research/ue58-rigging-tools-assessment.md, 'Behaviours and the necklace'): a flap with almost no FREE geometry (vertices only
        # it and its own descendants move, flap_vertex_sets) is skinned INTO its host (every vertex shared with the
        # chest). It cannot move without stretching the host, so it is not simulated: the motion is the host's.
        # Measured: those pieces 0% free, feathers 100%. Chains are not tested (the fit measures skin per flap only).
        skin = fit.get('chains', {}).get(c['root'], {}).get('skin')
        if c.get('kind') == 'flap' and skin and skin['free'] < PAINTED_SHARE * max(skin['dominant'], 1) \
                and not lib['behaviours'][behaviour[c['root']]].get('deforms_host'):
            dropped.append(c['root'])
            reasons.append('flap %s dropped: painted onto its host (%d of %d vertices its own)'
                           % (c['root'], skin['free'], skin['dominant']))
            continue
        if lib['behaviours'][behaviour[c['root']]].get('hangs_free'):
            why = hangs_free(c, skin, ref, fit.get('chains', {}).get(c['root'], {}).get('tails', []))
            if why:
                dropped.append(c['root'])
                reasons.append('%s %s not simulated: %s' % (c.get('kind', 'chain'), c['root'], why))
                continue
        # A tail counts when it reaches past the leaf's OWN particle: a flap's smallest, or the chain's behaviour radius
        # (hair 1.5 cm kept 1.6-2.3 cm tails the 5 cm cloth threshold pruned).
        floor = FLAP_MIN_RADIUS_CM if c.get('kind') == 'flap' else \
            lib['behaviours'][behaviour[c['root']]].get('particle_radius_cm', TAIL_MIN_CM)
        tails = [t for t in fit.get('chains', {}).get(c['root'], {}).get('tails', [])
                 if t['length_cm'] > floor and t['bone'] in ref]
        pts = [ref[b] for b in c['bones'][1:] if b in ref]            # the root particle is kinematic
        pts += [t['end_cs'] for t in tails]
        root = ref.get(c['root'])
        if root is None or not pts:
            if c.get('kind') == 'flap':
                # A flap's only moving particle is its tip: without one it would be a kinematic point (no motion).
                dropped.append(c['root'])
                reasons.append('flap %s dropped: no tip measured on its mesh' % c['root'])
            continue
        # A flap is a thin piece (a feather): its particle is a quarter of its length, not the cloth chains' 5 cm,
        # or the head it grows from would push it away at rest.
        prad = (min(PARTICLE_RADIUS_CM, max(FLAP_MIN_RADIUS_CM, FLAP_RADIUS_SHARE * tails[0]['length_cm']))
                if c.get('kind') == 'flap' else
                lib['behaviours'][behaviour[c['root']]].get('particle_radius_cm', PARTICLE_RADIUS_CM))
        if c.get('kind') != 'flap':
            # A CHAIN's particle is at most half its shortest joint-to-joint link (CHAIN_RADIUS_LINK_SHARE): a fatter
            # one overlaps its neighbour's, and a 5 cm particle on a 3.5 cm link sits on collider surfaces on nearly
            # every frame and folds the chain at them (Phase's teddy bear tail, round 34). Tails do not count: the
            # leaf's own particle is not between two joints. An overlap within MARGIN_CM is not a fold and is left alone
            # (Khaimera's back loin cloth, 5 cm on a 9.84 cm link: capping it only pushed the cloth deeper into the hips).
            links = [math.dist(ref[x], ref[y]) for x, y in zip(c['bones'], c['bones'][1:]) if x in ref and y in ref]
            links = [d for d in links if d > 1e-6]
            if links and 2.0 * prad > min(links) + MARGIN_CM:
                prad = min(prad, CHAIN_RADIUS_LINK_SHARE * min(links))
        length = sum(math.dist(ref[x], ref[y]) for x, y in zip(c['bones'], c['bones'][1:]) if x in ref and y in ref)
        length += max([t['length_cm'] for t in tails] or [0.0])
        # Reach: the chain's length plus whichever is wider, the strip or the particle (a 1 cm-wide
        # chain's 5 cm particle still touches what its half-width says it cannot).
        reach = length + max(widths.get(c['root']) or 0.0, prad)
        collide = []
        # A behaviour that turns collision off (native bCollideWithColliders false: soft tissue rests inside its host)
        # gets no colliders, so the rig spawns none for it and the clearance analysis scores none against it.
        solid = (lib['behaviours'][behaviour[c['root']]].get('native') or {}).get('bCollideWithColliders', True)
        # the shapes this part may collide with, the same set for the 'lies inside' drop below and the reach loop:
        # an opposite-limb shape it never meets cannot drop it either (THE OPPOSITE LIMB)
        barred[c['root']] = opposite_limb_owners(c, roles)
        eligible = [s for s in shapes if s['owner'] not in barred[c['root']]] if solid else []
        if lib['behaviours'][behaviour[c['root']]].get('hangs_free'):
            # An accessory resting so deep in a body shape that no rest copy fits (_rest_shape below) lies on the body,
            # not free of it, and would be pushed out of it for good (#108: Phase's laces, their tail ends 2.1 cm from
            # the calf capsule's axis, were held 33.5 deg off the boot on every frame of the round-22 render). It keeps
            # its animated pose, as one that does not hang below its pivot does (hangs_free). Judged by its tip, the
            # part's end (its last tail, else its last bone: a folded chain's farthest joint is not its end), when that
            # lies INSIDE the shape (a tip just outside a thin shape gets no rest copy either, but it is not in the
            # body), and by the thinnest particle it could get: a flap's group may give it the smallest flap particle
            # (flap_groups), which a rest copy clears more easily. A shape that holds the tip is within the part's reach,
            # so it is one the part collides with (the loop below).
            tip = tails[-1]['end_cs'] if tails else ref.get(c['bones'][-1], pts[-1])
            thin = FLAP_MIN_RADIUS_CM if c.get('kind') == 'flap' else prad
            # (a box, a hand, has no rest copy: a tip inside it lies inside the body)
            inside = next(((s, d) for s in eligible for d in [_shape_distance(tip, s)]
                           if d < 0.0 and (s['type'] != 'capsule' or
                                           _rest_shape(c, s, d + s['radius_cm'], [], thin) is None)), None)
            if inside:
                dropped.append(c['root'])
                where = ('its tip %.1f cm from the axis' % (inside[1] + inside[0]['radius_cm'])
                         if inside[0]['type'] == 'capsule' else 'its tip %.1f cm inside' % -inside[1])
                reasons.append('%s %s not simulated: lies inside %s (%s, no rest copy fits)'
                               % (c.get('kind', 'chain'), c['root'], inside[0]['name'], where))
                continue
        reached = set()
        for s in eligible:
            # A limb sweeps its own length about its joint: an arm out of reach in the reference pose can still swing
            # into the cloth, so a limb shape counts as reachable by that much more. A hand goes where its forearm
            # goes (it comes after it in `shapes`): a chain that reaches the forearm reaches the hand.
            sweep = norm(sub(s['b_cs'], s['a_cs'])) if s['name'].startswith(LIMBS) else 0.0
            if _shape_distance(root, s) - sweep > reach and forearm_of.get(s['name']) not in reached:
                continue                                              # out of this chain's reach
            reached.add(s['name'])
            rest = min(_shape_distance(p, s) for p in pts)
            if rest < prad + REST_MARGIN_CM and s['type'] != 'capsule':
                # a hand box has no rest copy: a chain lying against the hand at rest would be thrown off it on the
                # first frame, so it does not collide with that hand, and says so
                reasons.append('%s does not collide with %s: it rests %.1f cm from it in the reference pose (a box has '
                               'no rest copy)' % (c['root'], s['name'], rest))
                continue
            if rest < prad + REST_MARGIN_CM:              # it rests against this part of the body
                rest = _rest_shape(c, s, rest + s['radius_cm'], reasons, prad)
                if rest:
                    # localized now, not only after the loop: a later chain's dense rule (_dense_why) reads this copy's
                    # owner-relative size when it collides with it (a rest copy of a limb is a limb, dyn_dense.limb_bones)
                    _localize(rest, tms)
                if rest and c.get('kind') == 'flap':
                    # Flaps of one behaviour SHARE one rest copy per body shape, as thin as the closest of them needs: a
                    # copy per feather (31 on Khaimera) made every part exclude every copy, and the rig build crawled
                    # (2026-10-27). Per behaviour, not across all flaps: one group's tip must not resize another's
                    # collider.
                    shared = rest_flap_name(behaviour[c['root']], s['name'])
                    have = next((r for r in rest_shapes if r['name'] == shared), None)
                    if have is None:
                        rest['name'], rest['for_chain'] = shared, '%s_%s' % (FLAP_REST_GROUP, behaviour[c['root']])
                        rest_shapes.append(rest)
                    else:
                        have['radius_cm'] = min(have['radius_cm'], rest['radius_cm'])
                        _localize(have, tms)
                    collide.append(shared)
                elif rest:
                    rest_shapes.append(rest)
                    collide.append(rest['name'])
                else:
                    # Too thin to shrink: keep the original rather than leave a hole the chain can pass through.
                    # The chain is pushed out of it at rest, and the reason above says so.
                    collide.append(s['name'])
            else:
                collide.append(s['name'])
        chains_out[c['root']] = {'kind': c.get('kind', 'chain'), 'behaviour': behaviour[c['root']],
                                 'particle_radius_cm': round(prad, 2),
                                 'reach_cm': round(reach, 2),
                                 'collides_with': sorted(collide),
                                 'tails': [{'bone': t['bone'], 'null': TAIL_PREFIX + t['bone'], 'local': t['local'],
                                            'length_cm': t['length_cm']} for t in tails]}
        if attachments.get(c['root']):
            chains_out[c['root']]['attachments'] = dict(sorted(attachments[c['root']].items()))
        # Its links' radii (link_radius), when the fit measured them: one per segment, each bone to the next particle
        # (a tail's end for the last bone when its tail is kept). Written for a chain that gets a helper chain only
        # (dyn_dense.select, the rig's own rule): the radii put it on the dense solver, so the profile alone says which
        # chains that solver carries (dyn_dense.expected_record, the gate).
        links = fit.get('chains', {}).get(c['root'], {}).get('links')
        if links and c.get('kind', 'chain') != 'flap':
            by_bone = {l['bone']: l for l in links}
            segs = c['bones'][:len(c['bones']) - 1 + min(len(tails), 1)]
            radii = [(by_bone.get(b) or {}).get('radius_cm') for b in segs]
            dense_why = _dense_why(chains_out[c['root']], lib['behaviours'][behaviour[c['root']]], c['bones'], ref,
                                   tails, shapes + rest_shapes, roles)
            if dense_why:
                reasons.append('%s link radii not used: %s' % (c['root'], dense_why))
            elif segs and all(r for r in radii):
                chains_out[c['root']]['link_radius_cm'] = radii
                # its joints in the reference pose, for the soft links between neighbouring dense chains
                joints = [ref.get(b) for b in c['bones']] + [t['end_cs'] for t in tails]
                if all(p is not None for p in joints):
                    dense_points[c['root']] = joints
                source = fit.get('links_source')
                reasons.append('%s link radii %s cm: the %dth percentile distance of the vertices each bone dominates '
                               'from its link%s' % (c['root'], radii, LINK_PCT, ' (%s)' % source if source else ''))
            else:
                reasons.append('%s link radii not used: measured %s for its segments %s' % (c['root'], radii, segs))
        # A strip's face normals (hero_intake_fit, face_normal), for a behaviour's twist modifier: only the bones the
        # solver rotates (one particle child), with a reason for each bone that got none.
        faces = dict(fit.get('chains', {}).get(c['root'], {}).get('faces') or {})
        # Eligibility follows the FINAL particle topology: a leaf whose tail was pruned above (too short) has no particle
        # child, so the rig could not twist it.
        kept = {t['bone'] for t in tails}
        for b, f in list(faces.items()):
            if 'normal_local' in f and f.get('next') == 'tail' and b not in kept:
                faces[b] = {'reason': 'its tail was pruned (no next particle)'}
        if faces:
            chains_out[c['root']]['faces'] = {b: {'normal_local': f['normal_local'], 'flat': f['flat']}
                                              for b, f in sorted(faces.items()) if 'normal_local' in f}
            if lib['behaviours'][behaviour[c['root']]].get('twist'):     # only where a twist would use it
                reasons.extend('no face normal for %s on %s: %s' % (b, c['root'], f['reason'])
                               for b, f in sorted(faces.items()) if 'normal_local' not in f)
    owners = {s['name']: s['owner'] for s in shapes + rest_shapes}
    flap_groups(chains_out, behaviour, {r: {n for n, o in owners.items() if o in b} for r, b in barred.items() if b})
    # The shapes emitted are those a chain collides with AFTER the groups: a group drops a full shape where its rest copy
    # is in the union, and that shape, collected per flap before, stayed with nothing colliding with it (round 22,
    # Phase's chest capsule).
    used = {n for spec in chains_out.values() for n in spec['collides_with']}
    if dropped:
        doc['secondary']['parts'] = [p for p in sim_parts(doc) if p['root'] not in dropped]
    final = [s for s in shapes + rest_shapes if s['name'] in used]
    for s in rest_shapes:
        _localize(s, tms)
    doc['colliders'] = {'shapes': final, 'body_shapes': body_shapes, 'chains': chains_out, 'margin_cm': MARGIN_CM,
                        'chain_half_width_cm': dict(sorted(widths.items())),
                        'fitted': {k: {'radius_cm': v.get('radius_cm'), 'radius_p50_cm': v.get('radius_p50_cm'),
                                       'skin': v.get('skin'), 'samples': v.get('samples')}
                                   for k, v in sorted(meas.items()) if '@' not in k},
                        'body_fit': body_fit, 'body_segments': body_names,
                        'body_missing': body_missing, 'body_empty': body_empty}
    # Dense chains whose link volumes touch in the reference pose are held together softly (dyn_dense.neighbour_links,
    # authored by dynamics_rig on the dense solver, checked by the gate). Written only when there are any, so a body
    # without neighbouring dense chains keeps the profile it had.
    import dyn_dense   # it imports this module
    chain_links = dyn_dense.neighbour_links(chains_out, dense_points)
    for l in chain_links:
        reasons.append(link_reason(l))
    if chain_links:
        doc['colliders']['chain_links'] = chain_links
    return doc


def rest_flap_name(behaviour, shape):
    """The rest copy of body `shape` shared by the flaps of one behaviour."""
    return 'rest_%s_%s_%s' % (FLAP_REST_GROUP, behaviour, shape)


def flap_groups(chains_out, groups_of, barred=None):
    """docs/specs/2026-10-27-secondary-motion-backends-design.md §3.7 step 2 (the rig and the analysis must share one collision model). Flaps of one group
    (their behaviour) share one spawner's properties: the group's smallest particle radius and the UNION of its
    members' colliders (reach only prunes what a flap cannot touch; where the group's rest copy of a shape is in the
    union, the full shape is dropped, so a flap resting on it is not pushed off), less the shapes a member must never
    meet (barred: {root: shape names}, the opposite limb's, THE OPPOSITE LIMB): a member whose list differs gets a
    spawner of its own (spawners). Written into every member's entry, so the profile states what the rig simulates and
    what the clearance check tests."""
    barred = barred or {}
    groups = {}
    for root, spec in chains_out.items():
        if spec.get('kind') == 'flap':
            groups.setdefault(groups_of.get(root), []).append(root)
    for group, roots in groups.items():
        union = {n for r in roots for n in chains_out[r]['collides_with']}
        union = sorted(n for n in union if rest_flap_name(group, n) not in union)
        radius = min(chains_out[r]['particle_radius_cm'] for r in roots)
        for r in roots:
            chains_out[r].update(collides_with=[n for n in union if n not in barred.get(r, ())],
                                 particle_radius_cm=radius, group=group)


def spawners(chains, lib=None):
    """[(node name, root bones, spec)]: one SpawnDynamicsChains per chain (its own radius and exclusions), and one per
    flap group (flap_groups already gave every member the group's settings; a member that disagrees is an error).
    One spawner per feather made the rig 39 spawners x ~70 exclusion pins, and its build ran for many minutes
    (2026-10-27). A flap group is its behaviour (flap_groups), so its one ParticleProperties is that behaviour's, except
    for members whose cone the behaviour scales by their length (dyn_behaviours.part_angle_limit, #108): one more spawner
    per such cone, '<group spawner>__limit<deg, p for the point>', its spec carrying 'angle_limit'. lib: the behaviour
    library the rig is built from (the file's when None)."""
    lib = lib or dyn_behaviours.load()
    out, groups = [], {}
    for root, spec in sorted(chains.items()):
        if spec.get('kind') == 'flap':
            groups.setdefault(spec.get('group'), []).append((root, spec))
        else:
            out.append(('Chain_%s' % root, [root], spec))
    for group, members in sorted(groups.items(), key=lambda kv: str(kv[0])):
        first = members[0][1]
        # The group's spawner carries ONE ParticleProperties, so its members must share the behaviour it comes from: a
        # flap whose behaviour changed without a refit would otherwise get its group's settings.
        key = lambda s: (s['particle_radius_cm'], s.get('behaviour'))
        for root, spec in members:
            if key(spec) != key(first):
                raise ValueError('flap %s disagrees with its group %s: re-run the intake fit' % (root, group))
        behaviour = lib['behaviours'].get(first.get('behaviour'))
        own = (behaviour or {}).get('native', {}).get('AngleLimit')
        cones = {}
        for root, spec in members:
            cones.setdefault(dyn_behaviours.part_angle_limit(behaviour, spec), []).append((root, spec))
        named = []
        if own in cones:
            named.append(('Flaps_%s' % group, own, cones.pop(own)))
        named += [('Flaps_%s__limit%s' % (group, ('%.1f' % cone).replace('.', 'p')), cone, ms)
                  for cone, ms in sorted(cones.items(), reverse=True)]
        for name, cone, ms in named:
            # One spawner per collider list too (flap_groups: a member on a limb leaves out the opposite limb's shapes):
            # the list most members share keeps the name, each other list adds its first member's name.
            lists = {}
            for root, spec in ms:
                lists.setdefault(tuple(spec['collides_with']), []).append((root, spec))
            ranked = sorted(lists.values(), key=lambda l: (-len(l), l[0][0]))
            for i, ls in enumerate(ranked):
                spec = dict(ls[0][1]) if cone == own else dict(ls[0][1], angle_limit=cone)
                out.append((name if i == 0 else '%s__%s' % (name, ls[0][0]), [r for r, _s in ls], spec))
    return out
