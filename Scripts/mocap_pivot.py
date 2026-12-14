"""Post-bake contact pivot for a leg whose foot rolls over a landmark (heel or ball).

A rigid foot with no ball bone pitches about its ankle when the source rolls over its ball, so the ball sinks
below the floor and slides back. Per contact phase this keeps the baked foot component rotation R(t), fixes a
ground anchor C for the planted landmark p (foot-local) at the phase's first frame (z = floor), wants the ankle at
A(t) = C - R(t) p, and re-solves thigh and calf with analytic two-bone IK in the baked knee's bend plane. Where the
baked R(t) would put the other end of the sole (heel or ball) below the floor, R(t) first turns about the planted
point by the smallest angle that lifts that end to the floor (the floor fix, see pivot_leg).

    plan = pivot_plan(labels, source_frames, samples, landmarks, roles, parents)   # the run's whole host side
    hold = pivot_hold(samples_after, plan, landmarks, roles, before=samples)        # the written bake, measured

Pure host-side functions. Matrices are 3x3 row tuples (see acclaim.py); frames are
{frame: {bone: (pos [x, y, z], rot 3x3)}} in component space.
"""
import math

from acclaim import mat_mul, mat_vec, matrix_from_quat, quat_from_matrix, rot_angle_deg, transpose

# The solve uses EACH FRAME'S OWN baked thigh and calf lengths: the pivot writes rotations only, so whatever lengths
# the bake has it keeps, and a constant-length contract is not the bake's (Aurora's 07_01 bake: 45.2614/44.1489 cm
# at frame 0, 45.3123/44.2010 at frame 3). Measured over that whole bake: her left thigh and calf are 1.17 and
# 1.19 cm SHORT of their medians (46.426 / 45.342) on 11 of 316 frames (0-3, 130-135, 262), the retarget's leg solve
# shortening the leg; every other bake is constant within 0.03 cm. That is the bake's own fault to report
# (bone_length_spread_cm), not a reason to leave the foot unpivoted. A bone further than this from its median is a
# broken bake (a translation key on the wrong bone, a bad scale): refused.
LENGTH_SANITY_CM = 3.0
_EPS = 1e-9
_IDENTITY = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


def _sub(a, b):
    return [a[i] - b[i] for i in range(3)]


def _add(a, b):
    return [a[i] + b[i] for i in range(3)]


def _scale(a, s):
    return [c * s for c in a]


def _dot(a, b):
    return sum(a[i] * b[i] for i in range(3))


def _cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def _norm(a):
    return math.sqrt(_dot(a, a))


def _unit(a):
    n = _norm(a)
    if n < _EPS:
        raise ValueError('zero-length direction')
    return [c / n for c in a]


def _min_rotation(a, b):
    """Smallest rotation matrix taking unit vector a to unit vector b."""
    c = _dot(a, b)
    v = _cross(a, b)
    s2 = _dot(v, v)
    if s2 < 1e-24:
        if c > 0:
            return ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
        # antiparallel: half turn about any axis perpendicular to a
        axis = _cross(a, [1.0, 0.0, 0.0] if abs(a[0]) < 0.9 else [0.0, 1.0, 0.0])
        x, y, z = _unit(axis)
        return ((2 * x * x - 1, 2 * x * y, 2 * x * z), (2 * x * y, 2 * y * y - 1, 2 * y * z),
                (2 * x * z, 2 * y * z, 2 * z * z - 1))
    k = (1.0 - c) / s2
    vx, vy, vz = v
    return ((c + k * vx * vx, k * vx * vy - vz, k * vx * vz + vy),
            (k * vx * vy + vz, c + k * vy * vy, k * vy * vz - vx),
            (k * vx * vz - vy, k * vy * vz + vx, c + k * vz * vz))


def _point(v, f):
    """A foot-local landmark: constant [x, y, z], or per frame {frame: [x, y, z]} (a ball riding a toe bone)."""
    if isinstance(v, dict):
        return list(v[f] if f in v else v[str(f)])
    return list(v)


def _landmark_offset(name, landmarks, f):
    if name == 'heel':
        return _point(landmarks['heel'], f)
    if name == 'ball':
        return _point(landmarks['ball'], f)
    if name == 'both':
        h, b = _point(landmarks['heel'], f), _point(landmarks['ball'], f)
        return [(h[i] + b[i]) / 2.0 for i in range(3)]
    raise ValueError('unknown landmark %r (heel, ball or both)' % (name,))


def _axis_angle(axis, theta):
    """Rotation matrix of a turn by theta (radians) about unit `axis` (Rodrigues)."""
    x, y, z = axis
    c, s = math.cos(theta), math.sin(theta)
    k = 1.0 - c
    return ((c + k * x * x, k * x * y - s * z, k * x * z + s * y),
            (k * x * y + s * z, c + k * y * y, k * y * z - s * x),
            (k * x * z - s * y, k * y * z + s * x, c + k * z * z))


def _floor_fix(want, rot, q, ends, floor_z):
    """The smallest foot turn that keeps the sole on or above the floor, about the pinned point.

    The foot at (ankle `want`, rotation `rot`) pins foot-local `q` (heel, ball or their midpoint) at
    P = want + rot q. If the lower of the sole's ends (`ends`: foot-local heel and ball) other than q lies below
    floor_z, the foot turns about P, about the horizontal axis perpendicular to P->end, by exactly the angle that lifts
    that end to the floor. A turn about an axis perpendicular to both P->end and the vertical changes that line's
    elevation by the turn's angle and its heading not at all, and no rotation by a smaller angle can change an
    elevation by as much: it is the minimum. With P on the floor and q on the segment, the end then lies on the floor
    and the other end on or above it. Returns (want, rot): the inputs themselves (the same objects) when nothing is
    below the floor."""
    pin = _add(want, mat_vec(rot, q))
    low, v_low = None, None
    for e in ends:
        v = mat_vec(rot, _sub(e, q))
        if _norm(v) < 1e-6:          # the pinned end itself
            continue
        if low is None or pin[2] + v[2] < low:
            low, v_low = pin[2] + v[2], v
    if low is None or not low < floor_z:
        return want, rot
    n = _norm(v_low)
    theta = (math.asin(max(-1.0, min(1.0, (floor_z - pin[2]) / n)))
             - math.asin(max(-1.0, min(1.0, v_low[2] / n))))
    if not theta > 0.0:
        return want, rot
    axis = _cross(v_low, [0.0, 0.0, 1.0])
    if _norm(axis) < 1e-9:           # the end straight below the pin: turn about the foot's own horizontal side axis
        side = mat_vec(rot, [0.0, 1.0, 0.0])
        axis = [side[0], side[1], 0.0] if math.hypot(side[0], side[1]) > 1e-9 else [1.0, 0.0, 0.0]
    m = _axis_angle(_unit(axis), theta)
    return _add(pin, mat_vec(m, _sub(want, pin))), mat_mul(m, rot)


def _slerp_rot(a, b, w):
    """The rotation w of the way from a to b (the shortest way); a itself when b is a."""
    if b is a:
        return a
    qa, qb = quat_from_matrix([list(r) for r in a]), quat_from_matrix([list(r) for r in b])
    d = sum(x * y for x, y in zip(qa, qb))
    if d < 0:
        qb, d = [-c for c in qb], -d
    if d > 1.0 - 1e-12:
        q = [qa[i] + w * (qb[i] - qa[i]) for i in range(4)]
    else:
        t = math.acos(min(1.0, d))
        sa, sb = math.sin((1.0 - w) * t) / math.sin(t), math.sin(w * t) / math.sin(t)
        q = [sa * qa[i] + sb * qb[i] for i in range(4)]
    return matrix_from_quat(q)


# Below this a switch frame's sole counts as on the floor (float noise of a blend whose ends both are): no lift.
_LIFT_EPS_CM = 1e-9


def _lift(want, rot, ends, floor_z):
    """(want, lift cm): the ankle raised until neither end of the sole is below floor_z (a switch frame's guard)."""
    low = min(want[2] + mat_vec(rot, e)[2] for e in ends)
    if not low < floor_z - _LIFT_EPS_CM:
        return want, 0.0
    return [want[0], want[1], want[2] + (floor_z - low)], floor_z - low


def _median(values):
    v = sorted(values)
    n = len(v)
    return v[n // 2] if n % 2 else 0.5 * (v[n // 2 - 1] + v[n // 2])


def _bone_lengths(frames, bones):
    """({frame: (thigh, calf) length}, [thigh spread, calf spread] cm): each frame's own lengths, which the solve
    uses. Refuses a bone that strays more than LENGTH_SANITY_CM from its median (a broken bake)."""
    out = {}
    for f, fr in frames.items():
        hip, knee, ankle = fr[bones['thigh']][0], fr[bones['calf']][0], fr[bones['foot']][0]
        out[f] = (_norm(_sub(knee, hip)), _norm(_sub(ankle, knee)))
    med = [_median([v[k] for v in out.values()]) for k in (0, 1)]
    for f in sorted(out):
        l1, l2 = out[f]
        if abs(l1 - med[0]) > LENGTH_SANITY_CM or abs(l2 - med[1]) > LENGTH_SANITY_CM:
            raise ValueError('bone length off its median by more than %g cm at frame %d: %.4f/%.4f vs %.4f/%.4f'
                             % (LENGTH_SANITY_CM, f, l1, l2, med[0], med[1]))
    spread = [max(v[k] for v in out.values()) - min(v[k] for v in out.values()) for k in (0, 1)]
    return out, spread


def bend_side(hip, knee0, hip_new, want, thigh_rot, hinge, ankle0=None):
    """The unit side a knee re-solved from hip_new (the baked hip, or lowered by the pelvis reach) to `want` bends
    to, square to hip_new -> want: the bake's own side. The bake's side is the baked knee's offset from the baked
    leg's line, hip -> ankle0 (hip -> want when no ankle0 is given), where it has one (BEND_MIN_CM or more), else that
    line x the knee's hinge (thigh-local `hinge`, mocap_stance.knee_hinge, turned by the thigh's rotation): a knee
    baked straight has no offset, and the axis fallback in _solve would pick a world axis, a sideways kick the moment
    the knee starts to bend; with no hinge, any offset _solve itself would take (_BEND_EPS_CM). Given ankle0, the side
    is carried onto the new line by the smallest turn between the two lines, so the re-solved leg keeps the bake's
    twist about its own axis (#102, Grux 07_01 right: solved in the plane of the hip, the baked knee and an ankle the
    approach moved sideways, the knee's side swung 10-13 deg in against the bake's and the source's over 0.1 s before
    each plant); without, it is projected square to the new line. With the hip and the ankle where the bake has them
    the side is the bake's own, the side _solve takes. None when neither gives a side."""
    u = _sub(want, hip_new)
    if _norm(u) < _EPS:
        return None
    u = _unit(u)
    line = _sub(want if ankle0 is None else ankle0, hip)
    side = None
    if _norm(line) > _EPS:
        u0 = _unit(line)
        old = _sub(knee0, hip)
        perp = _sub(old, _scale(u0, _dot(old, u0)))
        if _norm(perp) >= BEND_MIN_CM:
            side = perp
        elif hinge is not None:
            side = _cross(u0, mat_vec(thigh_rot, hinge))
        elif ankle0 is not None and _norm(perp) >= _BEND_EPS_CM:
            side = perp      # no hinge: the baked knee's own side however small, as _solve takes it (no jump at the cut)
    if side is None:
        return None
    if ankle0 is not None:
        side = mat_vec(_min_rotation(u0, u), side)
    side = _sub(side, _scale(u, _dot(side, u)))
    return _unit(side) if _norm(side) > 1e-9 else None


# A knee this far (cm) or further off its hip -> ankle line keeps its own bend side when re-solved (bend_side).
BEND_MIN_CM = 0.05
# Below this a knee has no side of its own off a line (_solve then falls back to the baked line, then an axis).
_BEND_EPS_CM = 1e-7


def _solve(hip, knee0, ankle0, want, l1, l2, side=None):
    """Two-bone IK in the plane of hip, baked knee and wanted ankle; returns (knee, ankle, shortfall_cm): how far
    the wanted ankle lies outside the leg's reach (0 when reachable; the ankle is then clamped onto the reach).
    side: the unit direction the knee bends to (bend_side), over the baked knee's offset."""
    to_want = _sub(want, hip)
    d = _norm(to_want)
    if not math.isfinite(d):
        raise ValueError('non-finite wanted ankle')
    lo, hi = abs(l1 - l2), l1 + l2
    shortfall = max(d - hi, lo - d, 0.0)
    d_use = min(max(d, lo), hi)
    d_use = max(d_use, _EPS)
    if d < _EPS:
        u = _unit(_sub(ankle0, hip))  # no direction of its own: keep the baked one
    else:
        u = _scale(to_want, 1.0 / d)
    old = _sub(knee0, hip)
    perp = _sub(old, _scale(u, _dot(old, u)))
    if side is not None:
        perp = _sub(side, _scale(u, _dot(side, u)))
    if _norm(perp) < _BEND_EPS_CM:  # baked knee straight along the axis: fall back to the baked bend direction
        u0 = _unit(_sub(ankle0, hip))
        perp = _sub(old, _scale(u0, _dot(old, u0)))
        perp = _sub(perp, _scale(u, _dot(perp, u)))
        if _norm(perp) < _BEND_EPS_CM:
            perp = _cross(u, [0.0, 1.0, 0.0] if abs(u[1]) < 0.9 else [1.0, 0.0, 0.0])
    p = _unit(perp)
    a = (l1 * l1 - l2 * l2 + d_use * d_use) / (2.0 * d_use)
    h = math.sqrt(max(0.0, l1 * l1 - a * a))
    new_knee = _add(hip, _add(_scale(u, a), _scale(p, h)))
    new_ankle = _add(hip, _scale(u, d_use))
    return new_knee, new_ankle, shortfall


def _series(values):
    """{frame: float} of a per-frame series given as a list or a {frame (int or str): value} map; None for None."""
    if values is None:
        return None
    if isinstance(values, dict):
        return {int(f): float(v) for f, v in values.items() if v is not None}
    return {f: float(v) for f, v in enumerate(values) if v is not None}


def _bend_rad(d, l1, l2):
    """The knee's bend (radians, 0 straight) of a two-bone leg whose hip and ankle lie d apart (clamped to reach)."""
    d = min(d, l1 + l2)
    return math.acos(max(-1.0, min(1.0, (d * d - l1 * l1 - l2 * l2) / (2.0 * l1 * l2))))


def _reach_for(bend, l1, l2):
    """The hip -> ankle distance of a two-bone leg bent by `bend` radians (_bend_rad's inverse)."""
    return math.sqrt(max(0.0, l1 * l1 + l2 * l2 + 2.0 * l1 * l2 * math.cos(bend)))


def ease(x):
    """Smoothstep, 3x^2 - 2x^3 on [0, 1]: a blend weight with zero slope at both ends, so a blend that runs its
    weight through it joins what comes before and after it with no change of velocity (a linear weight adds the whole
    correction's speed the frame it starts and drops it the frame it ends)."""
    x = min(1.0, max(0.0, x))
    return x * x * (3.0 - 2.0 * x)


def _antitonic(y):
    """The least-squares non-increasing fit of the sequence y (pool adjacent violators)."""
    blocks = []      # [sum, count]
    for v in y:
        blocks.append([v, 1])
        while len(blocks) > 1 and blocks[-2][0] / blocks[-2][1] < blocks[-1][0] / blocks[-1][1]:
            s, n = blocks.pop()
            blocks[-1][0] += s
            blocks[-1][1] += n
    out = []
    for s, n in blocks:
        out += [s / n] * n
    return out


# A landmark within this of the height it plants at has reached the floor: the source's own band for a heel down
# (mocap_phases.HEIGHT_TOL_CM, read off the revision 2 walk and Charleston traces; a lifting heel climbs through it).
ARRIVAL_TOL_CM = 1.0


def arrival(steps, total, cap=None):
    """An arrival near `steps`, a point's per-frame progress toward where it plants: steps that never grow (it slows
    into the plant and does not speed up again), never go negative (it does not turn back), never exceed `cap` (the
    step it came in with: no seam where the arrival takes over) and add up to `total` (it arrives where and when it
    did). The least-squares non-increasing fit (pool adjacent violators) keeps the sum; where it leaves a step below
    zero or above cap, every step shifts by the one amount that restores the sum once those are clipped (a common
    shift and clip keep it non-increasing). Steps that already arrive so are returned as they are. None when there is
    nothing to arrive (total <= 0); cap is dropped when no capped arrival can add up to total."""
    if not total > 0.0:
        return None
    steps = list(steps)
    if cap is not None and not cap * len(steps) > total:
        cap = None
    top = float('inf') if cap is None else cap
    if min(steps) >= 0.0 and max(steps) <= top and all(steps[k] <= steps[k - 1] for k in range(1, len(steps))):
        return steps
    fit = _antitonic(steps)
    if min(fit) >= 0.0 and max(fit) <= top:
        return fit

    def held(lam):
        return [min(top, max(0.0, v - lam)) for v in fit]

    lo, hi = min(fit) - (0.0 if cap is None else cap), max(fit)
    for _ in range(200):                 # the held sum falls as lam grows: bisect for the one equal to total
        lam = 0.5 * (lo + hi)
        if sum(held(lam)) > total:
            lo = lam
        else:
            hi = lam
    return held(0.5 * (lo + hi))


def _arrive(points, tol=ARRIVAL_TOL_CM):
    """The moves [xyz per frame] that make a landmark's approach `points` [xyz per frame, the last the contact's] an
    arrival, from the first frame it comes within `tol` of the height it plants at (it has reached the floor) to the
    contact, axis by axis: its height above where it plants, and its distance to it along its horizontal travel over
    those frames, shrink by steps that never grow, never turn back and never exceed the step it came in with
    (arrival): it comes down and in, slowing, with no hover and no seam. Its sideways offset and the frames before
    are kept. All zero where nothing needs to move."""
    end, n = points[-1], len(points)
    moves = [[0.0, 0.0, 0.0] for _ in points]
    k0 = next((k for k in range(n) if points[k][2] - end[2] <= tol), n - 1)
    if n - k0 < 3:
        return moves
    axes = [[0.0, 0.0, -1.0]]
    travel = [end[0] - points[k0][0], end[1] - points[k0][1], 0.0]
    if _norm(travel) > 1e-6:
        axes.append(_unit(travel))
    for a in axes:
        left = [_dot(_sub(end, p), a) for p in points]
        ks = k0
        if a[2] == 0.0:
            # forward, from its fastest frame on the floor: before that the approach is still easing in (its blend
            # from the bake), its own acceleration and not the source's re-acceleration
            fwd = [left[k - 1] - left[k] for k in range(k0 + 1, n)]
            ks = k0 + fwd.index(max(fwd))
        if n - ks < 3:
            continue
        steps = [left[k - 1] - left[k] for k in range(ks + 1, n)]
        # the cap: the step it came in with, or its own first step if larger (a seam the approach already had is
        # the approach's; the arrival only must not make one)
        cap = max(left[ks - 1] - left[ks], steps[0]) if ks > 0 else None
        fit = arrival(steps, left[ks] - left[-1], cap if cap is not None and cap > 0.0 else None)
        if fit is not None and fit != steps:
            go = left[ks]
            for j, s in enumerate(fit[:-1], 1):
                go -= s
                moves[ks + j] = _add(moves[ks + j], _scale(a, left[ks + j] - go))
    return moves


def pivot_leg(frames, bones, landmarks, phases, floor_z=0.0, blend_frames=4, hip_drop=None, hinge=None,
              ramp_frames=None, approach=None, approach_frames=None, source_knee=None):
    """Re-solve thigh and calf so the planted landmark holds its anchor through each contact phase.

    ramp_frames: the frames of a contact's entry and exit ramps (default blend_frames; RAMP_FRAMES in the run). Every
    blend (ramps, switches) runs its weight through ease(): continuous in position and velocity at both ends. With
    ramp_frames a ramp's foot is the bake's own turned by the contact's floor turn, eased in, and an exit ramp eases
    the knee's bend from the plant's onto the bake's (the ankle on the eased position's line from the hip).

    hip_drop {frame: cm} (mocap_reach): the pelvis comes down that far on that frame, so the leg is solved from its hip
    lowered by it (the thigh's position in new_frames is the lowered one); the plan (anchors, wanted ankles, foot
    rotations) is the same, read off the foot. hinge (thigh-local, mocap_stance.knee_hinge): the bend side of a
    lowered frame whose baked knee lies on its line (bend_side). Frames without a drop are solved exactly as without.

    phases: [{"landmark": "heel"|"ball"|"both", "frames": [a, b]}] (inclusive, target frame indices, no overlap;
    every frame of a phase must be in `frames`). landmarks: {'heel': p, 'ball': p}, each foot-local, either constant
    [x, y, z] or per frame {frame: [x, y, z]} (a ball skinned to a toe bone, see foot_local_landmarks).
    Returns (new_frames, report): new_frames holds (pos, rot) for thigh, calf and foot at every input frame
    (unchanged outside the phases and their ramps; thigh position never changes but by hip_drop; foot rotation is the bake's except
    where the floor fix turns it); report = {'frames_changed', 'held_frames' (the planted point is exactly on its
    anchor), 'unreachable', 'reach_shortfall_cm' (the worst), 'shortfall_cm_by_frame' {frame: cm},
    'max_ankle_move_cm', 'anchors', 'min_heel_z_cm', 'min_ball_z_cm' (over every changed frame, ramps included),
    'contact_low_cm' (the lowest heel or ball over the phases' reachable frames), 'floor_fix_by_frame' {frame:
    [w, x, y, z]} (the turn applied to the baked foot rotation, component space), 'floor_contacts' [{'frames',
    'floor_fix_max_deg', 'floor_fix_frames', 'floor_lift_max_cm'}] (one per contact: phases chained with no gap are
    one contact; ramps count),
    'bone_length_spread_cm' [thigh, calf] (max - min over the take)}.

    The floor fix: keeping the baked foot rotation lets the end that is NOT pinned (the heel while the ball is
    pinned, the ball while the heel is) sink below the floor. Each phase's pose at a frame (its landmark on its anchor)
    is therefore taken after _floor_fix: where the other end lies below floor_z the foot turns about the pinned point
    by the smallest angle that lifts it to the floor, before the leg solve, so the wanted ankle carries it. A held
    frame is that pose: heel and ball >= floor_z, the pinned point exactly on its anchor. A 'both' phase pins the
    midpoint, so a fix there lays the foot flat. A switch frame blends the two phases' fixed poses (ankle lerp, foot
    rotation slerp), both on or above the floor; the slerp can still dip an end by a second-order amount (chord vs
    arc), which _lift removes by raising the ankle (the switch's planted point then sits that much above the floor,
    recorded as floor_lift_max_cm). A ramp blends the bake's pose with the phase's fixed pose the same way, so the turn
    grows in over the ramp with no pop, and carries no floor guarantee: the ramp blends from the bake. A phase whose
    frames have nothing below the floor, and no fixed phase chained before it, is computed exactly as without the fix
    (bit for bit); a fixed phase moves the chained anchors after it by where it holds the foot.

    An unreachable frame is clamped onto the leg's reach, straight (or fully folded) toward the wanted ankle: the
    planted point then misses its anchor by that frame's shortfall, which the evaluation's slide and ground bands
    measure on the same landmarks (the floor guarantee does not hold there either).
    """
    lengths, spread = _bone_lengths(frames, bones)
    th, ca, ft = bones['thigh'], bones['calf'], bones['foot']
    plist = sorted(({'landmark': p['landmark'], 'a': int(p['frames'][0]), 'b': int(p['frames'][1])} for p in phases),
                   key=lambda p: p['a'])
    for i, p in enumerate(plist):
        if p['a'] > p['b']:
            raise ValueError('phase frames out of order: %r' % ([p['a'], p['b']],))
        missing = [f for f in range(p['a'], p['b'] + 1) if f not in frames]
        if missing:
            raise ValueError('phase %r: frames %s are not in frames' % ([p['a'], p['b']], missing[:5]))
        if i and p['a'] <= plist[i - 1]['b']:
            raise ValueError('phases %r and %r overlap' % ([plist[i - 1]['a'], plist[i - 1]['b']], [p['a'], p['b']]))
        _landmark_offset(p['landmark'], landmarks, p['a'])          # an unknown landmark fails before any solve

    def want_for(p, f):
        """The ankle that puts phase p's landmark on its anchor at frame f, with the foot at its baked rotation."""
        return _sub(p['anchor'], mat_vec(frames[f][ft][1], _landmark_offset(p['landmark'], landmarks, f)))

    def ends(f):
        return [_point(landmarks['heel'], f), _point(landmarks['ball'], f)]

    def pose_for(p, f):
        """(ankle, foot rotation) of phase p at frame f: its landmark on its anchor, the floor fix applied."""
        return _floor_fix(want_for(p, f), frames[f][ft][1], _landmark_offset(p['landmark'], landmarks, f), ends(f),
                          floor_z)

    # Anchors, in order. A phase that follows another of the same contact with no gap (heel -> both -> ball) takes
    # its anchor from where the PREVIOUS phase holds the foot at the switch frame, not from the bake: the pivot has
    # already moved the ankle off the bake by then, and a baked anchor would drag the newly planted point across the
    # floor through the blend (the slide this pivot exists to remove). Only the height is then snapped to the floor.
    # "Holds the foot" includes the previous phase's floor fix at that frame.
    for i, p in enumerate(plist):
        prev = plist[i - 1] if i and plist[i - 1]['b'] == p['a'] - 1 else None
        p['chained'] = prev is not None
        p['contact'] = plist[i - 1]['contact'] if prev is not None else (plist[i - 1]['contact'] + 1 if i else 0)
        pos, rot = frames[p['a']][ft]
        baked = _add(pos, mat_vec(rot, _landmark_offset(p['landmark'], landmarks, p['a'])))
        if prev is None:
            start = baked
        else:
            ankle_prev, rot_prev = pose_for(prev, p['a'])
            start = _add(ankle_prev, mat_vec(rot_prev, _landmark_offset(p['landmark'], landmarks, p['a'])))
        p['anchor'] = [start[0], start[1], floor_z]
        p['entry_height_cm'] = baked[2] - floor_z     # the baked landmark's height when it plants (< 0: below floor)

    # What each frame wants: inside a phase its anchor (blended from the previous phase over the first blend_frames
    # of a chained switch); before a contact's first phase and after its last, a ramp between the bake and the
    # anchor, so the ankle does not jump by the entry height or by the whole correction in one frame. A ramp gets
    # at most half of the gap to the neighbouring contact, so two ramps never claim the same frame.
    # Each entry also carries the foot rotation it wants (the bake's unless a floor fix turns it).
    drops = {int(k): float(v) for k, v in (hip_drop or {}).items()}

    def hip_at(f):
        return _add(frames[f][th][0], [0.0, 0.0, -drops.get(f, 0.0)])

    def bend(f, ankle):
        return _bend_rad(_norm(_sub(ankle, hip_at(f))), *lengths[f])

    plan = {}    # frame -> (want, foot rotation, kind, phase index, lift cm)
    weight = (lambda x: x) if ramp_frames is None else ease     # the run's blends are eased (RAMP_FRAMES)
    for i, p in enumerate(plist):
        for f in range(p['a'], p['b'] + 1):
            (want, rot), kind, k, lift = pose_for(p, f), 'held', f - p['a'], 0.0
            if p['chained'] and k < blend_frames:
                w = weight((k + 1.0) / (blend_frames + 1.0))
                want_prev, rot_prev = pose_for(plist[i - 1], f)
                want = _add(_scale(want_prev, 1.0 - w), _scale(want, w))
                rot = _slerp_rot(rot_prev, rot, w)
                want, lift = _lift(want, rot, ends(f), floor_z)
                kind = 'switch'
            plan[f] = (want, rot, kind, i, lift)
    ramp = blend_frames if ramp_frames is None else int(ramp_frames)
    last_frame = max(frames)
    exits = []       # [{'frames', 'ramp_frames', 'joined', 'residual_deg'}]: the run's exits, as run (below)
    arrivals = []    # [{'frames', 'landmark', 'moved_cm'}]: the approaches made monotone arrivals (below)
    for i, p in enumerate(plist):
        prev_b = plist[i - 1]['b'] if i else None
        next_a = plist[i + 1]['a'] if i + 1 < len(plist) else None
        ramps = []
        sole_src = (approach or {}).get(p['landmark']) if ramp_frames is not None else None
        if not p['chained']:         # a contact's first phase: ramp in (the approach, given the source's sole)
            span = approach_frames if (sole_src and approach_frames) else ramp
            room = span if prev_b is None else min(span, (p['a'] - prev_b - 1) // 2)
            ramps += [(p['a'] - j, (room + 1.0 - j) / (room + 1.0), p['a'], True) for j in range(1, room + 1)]
        if next_a is None or next_a != p['b'] + 1:   # a contact's last phase: ramp out
            # the run's exit may run on past its ramp, up to half the gap to the next contact (or the take's end),
            # until the knee has joined the bake's (below); the old linear exit keeps its fixed room
            free = (last_frame - p['b']) if next_a is None else (next_a - p['b'] - 1) // 2
            room = ramp if next_a is None else min(ramp, free)
            reach = max(room, free) if ramp_frames is not None else room
            ramps += [(p['b'] + j, max(0.0, (room + 1.0 - j) / (room + 1.0)), p['b'], False)
                      for j in range(1, reach + 1)]
            # the exit's last frame and the closing window before it (below)
            own_last = min(p['b'] + reach, last_frame)
            close = max(1, min(room, own_last - p['b']))
        knee_prev = None     # the exit's knee bend on its previous frame (the contact's end as planned, first)
        r0 = None            # the exit's residual (knee over the bake's, radians) as its closing window opens
        along = []           # the approach's frames that follow the source's sole path (made an arrival, below)
        for f, x, c, entry in ramps:
            if f not in frames:
                continue
            if not entry and ramp_frames is not None and x == 0.0 and knee_prev is not None \
                    and abs(knee_prev - bend(f - 1, frames[f - 1][ft][0])) < EXIT_JOIN_RAD:
                exits[-1]['joined'] = True
                break                            # the knee is the bake's: the rest of the gap is the bake's own
            w = weight(x)
            if ramp_frames is None:              # the blend to the planted pose of the ramp's own frame
                want, rot = pose_for(p, f)
                plan[f] = (_add(_scale(frames[f][ft][0], 1.0 - w), _scale(want, w)),
                           _slerp_rot(frames[f][ft][1], rot, w), 'ramp', i, 0.0)
                continue
            # (the contact's end frame as planned: a short last phase is still mid-switch there)
            want_c, rot_c = plan[c][0], plan[c][1]
            # the foot keeps the bake's own turn (the source's, which the bake follows) and takes on only the contact's
            # floor turn, eased in: the bake's own foot, the same object, where the contact has none (no fix)
            if rot_c is frames[c][ft][1]:
                rot = frames[f][ft][1]
            else:
                rot = mat_mul(_slerp_rot(_IDENTITY, mat_mul(rot_c, transpose(frames[c][ft][1])), w),
                              frames[f][ft][1])
            if entry and sole_src and f in sole_src and c in sole_src:
                # the approach (round 19): the landmark the contact plants (heel, ball or their midpoint) arrives
                # where the plant holds it along the source's same landmark's own path into the plant (its offset
                # from where the source's is at the contact, scaled as the goals are); eased in from the bake's swing
                # over the window's first APPROACH_FULL. The bake's swing heel stepped back about 0.1 s before contact
                # (the sole pitching down about a heel behind and below a slowing ankle); the source's never does.
                # The foot does not turn toward its contact pose ahead of time (#102: slerping the bake's foot onto
                # the contact frame's put the turn still to come into the window early, the foot up to 27 deg
                # toe-down and 6 deg in beyond the source and back within 0.2 s, and the ankle, carried by that
                # turn about the planted landmark, bent the knee, straightened it and bent it again before every
                # contact; on the Charleston, where the foot turns fast into a plant, the same slerp was a pop).
                pt_c = _add(want_c, mat_vec(rot_c, _landmark_offset(p['landmark'], landmarks, c)))
                pt = _add(pt_c, _scale(_sub(sole_src[f], sole_src[c]), approach['scale']))
                path = _sub(pt, mat_vec(rot, _landmark_offset(p['landmark'], landmarks, f)))
                u = ease(min(1.0, x / APPROACH_FULL))
                want = _add(_scale(frames[f][ft][0], 1.0 - u), _scale(path, u))
                along.append(f)
            else:
                # the contact's own correction (its ankle move and floor turn at the contact's first or last frame),
                # eased onto the bake's swing: the swing keeps its own path and timing, the plant's correction arrives
                # with no change of speed at either end, and a longer ramp asks no more of the leg than the correction
                want = _add(frames[f][ft][0], _scale(_sub(want_c, frames[c][ft][0]), w))
                if not entry:
                    # the release eases the plant's knee onto the bake's (the knee from the hip, lowered where the
                    # pelvis reach lowers it, to the bake's ankle), the ankle on the eased line from the hip. Eased
                    # as a position, a correction that moves the ankle across the hip's line lengthens the leg part
                    # of the way (the hip walks past it), and a leg near straight takes that as a knee straightening
                    # and bending back (round 20, Aurora 07_01 left at 244: 4.0 deg at the contact's end, 1.7 three
                    # frames on, 4.9 at the ramp's end, the bake's 6.3 -> 5.0); in knee terms the release adds the
                    # plant's own difference from the bake, shrinking, and nothing else.
                    tb = bend(f, frames[f][ft][0])
                    t = tb + w * (bend(c, want_c) - bend(c, frames[c][ft][0]))
                    t = max(0.0, min(math.pi, t))    # a bend past straight is straight, not bent the other way
                    if knee_prev is None:
                        knee_prev = bend(c, want_c)
                        exits.append({'frames': [f, f], 'ramp_frames': room, 'joined': False})
                    # (w21) the knee moves only the way the bake's does and the source's (source_knee) does, or holds:
                    # the offset the plant leaves (the hold's correction on a near-straight leg) shrinks only into
                    # motion both make, so the release adds no bend the source does not make (#103: Grux 07_01 right
                    # held 8 deg straighter than the bake at 179, eased back 8 deg over the next 15 frames while the
                    # bake and the source were still straightening; Aurora left 244, 4.0 -> 3.4 -> 5.0; Grux right
                    # 56-62, his widened stance's knee bending 6 deg while the source's stood straight), and no
                    # straightening while either bends (an eased offset shrinking faster than the bake bends). Past
                    # the ramp the exit runs on (x = 0: the bake's ankle line) until the knee has joined the bake's.
                    step = tb - bend(f - 1, frames[f - 1][ft][0])
                    if source_knee and f in source_knee and f - 1 in source_knee:
                        s_step = source_knee[f] - source_knee[f - 1]          # (a knee held straight: float noise)
                        s_step = 0.0 if abs(s_step) < SOURCE_STEP_EPS_DEG else s_step
                        step = step if (step > 0.0) == (s_step > 0.0) and (step < 0.0) == (s_step < 0.0) else 0.0
                    t = max(t, knee_prev) if step > 0.0 else (min(t, knee_prev) if step < 0.0 else knee_prev)
                    # the exit ends on the bake's knee, on the last frame it owns, whatever the direction rule held:
                    # over its last `close` frames the residual it carries in is bounded by an ease down to zero
                    # (a bake standing still through a short gap held the plant's knee to the gap's middle, where
                    # the bake's own frame took over in one step: 7.6 deg in a synthetic 9-frame gap)
                    # (an exit running to the take's end has no bake frame after it to step to: it keeps the rule,
                    # as closing there bent Grux 07_01 right 12 deg in its last 4 frames while the source's did not)
                    left = own_last - f
                    if left < close and own_last < last_frame:
                        if r0 is None:
                            r0 = abs(knee_prev - bend(f - 1, frames[f - 1][ft][0]))
                        bound = r0 * ease(left / float(close))
                        t = min(max(t, tb - bound), tb + bound)
                    exits[-1]['frames'][1] = f
                    hip = hip_at(f)
                    line = _sub(want, hip)
                    if _norm(line) > _EPS:
                        want = _add(hip, _scale(_unit(line), _reach_for(t, *lengths[f])))
            # a ramp keeps the sole on or above the floor: the ankle raised by what the lower end lacks (_lift)
            want, lift = _lift(want, rot, ends(f), floor_z)
            if not entry and knee_prev is not None:
                # the exit's next frame steps from the knee as planned here, the floor's lift included (a lift
                # bends the knee past t; stepping from t, the next frame straightened it back while the bake bent)
                knee_prev = bend(f, want)
                exits[-1]['residual_deg'] = math.degrees(knee_prev - bend(f, frames[f][ft][0]))
            plan[f] = (want, rot, 'ramp', i, lift)
        # (#102) the approach arrives: following the source's sole path whole over its last frames copied the
        # source's noise there onto the foot (Phase 07_01 right at 271: the source's ankle rises 1.1 cm and stalls
        # and re-accelerates; the heel reached the floor, lifted 2.1 cm and landed again, its forward speed 112, 20,
        # 68, 6 cm/s). The landmark the contact plants first (the heel of a 'heel' or 'both' contact, the ball of a
        # 'ball' one) is made an arrival (_arrive): once it has reached the floor (ARRIVAL_TOL_CM) it does not rise
        # again, and its forward distance to where it plants shrinks by steps that never grow and never turn back,
        # the nearest such; the foot moves with it (its turn is the approach's), still kept off the floor by its guard.
        along = sorted(along)
        if len(along) > 1 and along == list(range(p['a'] - len(along), p['a'])) and p['a'] in plan:
            name = 'ball' if p['landmark'] == 'ball' else 'heel'
            pts = [_add(plan[f][0], mat_vec(plan[f][1], _point(landmarks[name], f))) for f in along + [p['a']]]
            # moved_cm: the largest move as planned (after the floor guard); guard_cm: the most of an asked move the
            # guard took back (the sole's other end would have gone below the floor), the arrival short of its fit
            # knee_cm: the most of an asked move the leg took back: the arrival never straightens the knee past the
            # straightest of the approach's own knee, the bake's and the source's on that frame (no straighter than
            # any of the three already is). A heel that rises before
            # its plant because the leg is near straight as the hip passes over it is the leg's, not noise (Aurora
            # 07_01 left at 204: lowered to the floor band there, her knee straightened to 10 deg and bent back at
            # 4 deg a frame, the source's at 16 deg moving 1.4); there the heel keeps as much of its rise as that
            # knee needs, and no more.
            moved, guarded, kneed = 0.0, 0.0, 0.0
            for f, d in zip(along, _arrive(pts)):
                if _norm(d) == 0.0:
                    continue
                old = plan[f][0]
                floor = min(bend(f, old), bend(f, frames[f][ft][0]))
                if source_knee and f in source_knee:
                    floor = min(floor, math.radians(source_knee[f]))
                t = 1.0
                if bend(f, _add(old, d)) < floor:
                    lo, hi = 0.0, 1.0           # the knee straightens as t grows: the largest t that keeps the floor
                    for _ in range(50):
                        mid = 0.5 * (lo + hi)
                        lo, hi = (mid, hi) if bend(f, _add(old, _scale(d, mid))) >= floor else (lo, mid)
                    t = lo
                    kneed = max(kneed, _norm(d) * (1.0 - t))
                asked = _add(old, _scale(d, t))
                want, lift = _lift(asked, plan[f][1], ends(f), floor_z)
                moved = max(moved, _norm(_sub(want, old)))
                guarded = max(guarded, _norm(_sub(want, asked)))
                plan[f] = (want, plan[f][1], 'ramp', i, lift)
            arrivals.append({'frames': [along[0], p['a']], 'landmark': name, 'moved_cm': moved, 'guard_cm': guarded,
                             'knee_cm': kneed})

    new_frames ={f: {b: fr[b] for b in (th, ca, ft)} for f, fr in frames.items()}
    changed, unreachable, held, by_frame = [], [], [], {}
    shortfall, max_move = 0.0, 0.0
    low = {'heel': None, 'ball': None}
    contact_low, fixes = None, {}
    fix_deg = {}     # contact -> [max deg, frames, max lift cm]
    wants = {}
    for f in sorted(plan):
        want, foot_rot, kind, i, lift = plan[f]
        wants[f] = list(want)
        hip, thigh_rot = frames[f][th]
        knee0, calf_rot = frames[f][ca]
        ankle0, baked_rot = frames[f][ft]
        drop = drops.get(f, 0.0)
        down = [0.0, 0.0, -drop]
        # every frame takes its side from bend_side, dropped or not: the bake's own, carried onto the solved leg's
        # line (the leg keeps the bake's twist), so the knee keeps one side as a drop eases in and out and does not
        # swing about the leg where the plan moves the ankle sideways off the bake's
        side = bend_side(hip, knee0, _add(hip, down), want, thigh_rot, hinge, ankle0)
        hip, knee_ref = _add(hip, down), _add(knee0, down)
        if foot_rot is not baked_rot:
            turn = mat_mul(foot_rot, transpose(baked_rot))
            fixes[f] = quat_from_matrix([list(r) for r in turn])
            c = fix_deg.setdefault(plist[i]['contact'], [0.0, 0, 0.0])
            c[0], c[1], c[2] = max(c[0], _angle_deg(foot_rot, baked_rot)), c[1] + 1, max(c[2], lift)
        l1, l2 = lengths[f]
        knee, ankle, miss = _solve(hip, knee_ref, ankle0, want, l1, l2, side)
        if miss > 0.0:
            unreachable.append(f)
            by_frame[f] = miss
            shortfall = max(shortfall, miss)
        elif kind == 'held':
            held.append(f)
        thigh_new = mat_mul(_min_rotation(_unit(_sub(knee_ref, hip)), _unit(_sub(knee, hip))), thigh_rot)
        calf_new = mat_mul(_min_rotation(_unit(_sub(ankle0, knee0)), _unit(_sub(ankle, knee))), calf_rot)
        new_frames[f] = {th: (list(hip), thigh_new), ca: (knee, calf_new), ft: (ankle, foot_rot)}
        changed.append(f)
        max_move = max(max_move, _norm(_sub(ankle, ankle0)))
        for lm in low:   # the sole after the pivot, ramps included
            z = ankle[2] + mat_vec(foot_rot, _landmark_offset(lm, landmarks, f))[2] - floor_z
            low[lm] = z if low[lm] is None else min(low[lm], z)
            if kind != 'ramp' and miss == 0.0:
                contact_low = z if contact_low is None else min(contact_low, z)

    anchors = [{'landmark': p['landmark'], 'frames': [p['a'], p['b']], 'anchor': list(p['anchor']),
                'chained': p['chained'], 'entry_height_cm': p['entry_height_cm']} for p in plist]
    contacts = []
    for p in plist:
        if not p['chained']:
            contacts.append({'frames': [p['a'], p['b']], 'floor_fix_max_deg': 0.0, 'floor_fix_frames': 0,
                             'floor_lift_max_cm': 0.0})
        contacts[-1]['frames'][1] = p['b']
    for c, (deg, n, lift) in fix_deg.items():
        contacts[c].update(floor_fix_max_deg=deg, floor_fix_frames=n, floor_lift_max_cm=lift)
    report = {'frames_changed': changed, 'held_frames': held, 'unreachable': unreachable,
              'reach_shortfall_cm': shortfall, 'shortfall_cm_by_frame': by_frame, 'max_ankle_move_cm': max_move,
              'anchors': anchors, 'min_heel_z_cm': low['heel'], 'min_ball_z_cm': low['ball'],
              'contact_low_cm': contact_low, 'floor_fix_by_frame': fixes, 'floor_contacts': contacts,
              'bone_length_spread_cm': spread, 'want_by_frame': wants, 'exits': exits, 'arrivals': arrivals,
              'hip_drop_frames': sorted(f for f in plan if drops.get(f, 0.0) > 0.0)}
    return new_frames, report


def local_rotations(new_frames, frames, bones):
    """Parent-local rotations {bone: {frame: rot}} for thigh, calf and foot (translations are left untouched).

    The thigh's parent global comes from `frames`; calf and foot take the new thigh and calf globals.
    """
    th, ca, ft = bones['thigh'], bones['calf'], bones['foot']
    out = {th: {}, ca: {}, ft: {}}
    for f, nf in new_frames.items():
        parent = frames[f][bones['parent']][1]
        out[th][f] = mat_mul(transpose(parent), nf[th][1])
        out[ca][f] = mat_mul(transpose(nf[th][1]), nf[ca][1])
        out[ft][f] = mat_mul(transpose(nf[ca][1]), nf[ft][1])
    return out


# --- the retarget run's host side (mocap_retarget_run.pivot_write, pivot_check) ------------------------------------

BLEND_FRAMES = 4        # 33 ms at the CMU 120 fps: a switch or a contact's entry/exit ramp; the phases' own runs are >= 8
# The run's entry and exit ramps (mocap_retarget_run.leg_plan), 0.125 s at the CMU 120 fps. Round 19 walk note on
# both bodies, "legs still have a jutter just before the heel plant": over the 4-frame linear ramp the planted pose
# arrived in 33 ms, the heel's vertical speed reversing inside it (Grux left, 07_01: -0.65 -> +0.24 cm per frame as
# the ramp lifted a heel 0.9 cm under the floor; Aurora left: 0 -> -1.05 as it pulled a sole 2.2 cm above it down),
# the sole laid flat 13 deg in 4 frames, then stopped dead at contact. The run's ramps instead ease the contact's own
# correction (pivot_leg) onto the bake's swing over 15 frames: the ankle's largest acceleration in the 0.15 s before
# Grux's left plant at 69 fell from 22300 to 9700 cm/s^2 (replayed on the bake's leg record), the pelvis drop stayed
# 1.69 cm on Grux (Aurora's 1.93 -> 2.97: her floating sole is lowered over the longer ramp), and the plants hold. A longer blend toward each frame's planted pose (the old ramp,
# lengthened) doubled the pelvis drop instead: it asks the anchored pose of swing frames whose bake leg is straight.
RAMP_FRAMES = 15
# The approach into a plant (pivot_leg approach, the run's): its window, 0.35 s at the CMU 120 fps, and the share of
# it over which the source landmark's path eases in from the bake's swing, so the last 19 frames (0.16 s) follow it
# whole: the pre-plant measure's window (knee_hitch.PLANT_WINDOW_S, 0.15 s: 18 frames, its first velocity read from
# 20 frames out, where the ease already stands at 0.998).
# A bake's swing heel turns back inside that window as a foot whose heel lies far behind its ankle pitches down
# (Grux's 23.7 cm, the source's under its ankle): with the k-scaled bake (round 19 plant3) Grux's right heel moved
# back from 18 frames before the plant at 271 and 15 before 139 while the source's still moved forward. The 0.25 s
# window followed the source whole over only its last 12 frames, so the eased-in share carried that step back into
# the plan: 8 forward reversals over the right leg's plants at 120 fps, 2 at 30 fps (frame 67 of the walk review),
# against the source's 2 and 0; following it whole over the window, 3 and 0 (replayed on the records).
APPROACH_FRAMES = 42
APPROACH_FULL = 0.55
# An exit that has run past its ramp ends once its knee is within this of the bake's (radians, 0.01 deg): the
# frames after it are the bake's own.
EXIT_JOIN_RAD = math.radians(0.01)
# A source knee step smaller than this (deg) is no step: a knee its solve holds straight reads 1.5e-5 deg, wobbling by
# 2e-8 from frame to frame (07_01 right, 53-65).
SOURCE_STEP_EPS_DEG = 1e-3
SIDES = ('l', 'r')


def target_window(source_frames, window):
    """[k0, k1], the target frames of a source window, or None when no target frame falls in it. The bake has one
    frame per canonical sample: target frame k is source frame source_frames[k] (mocap_evaluate_run._take reads the
    bake the same way). A window reaching past the take is clamped to the frames present."""
    if any(b <= a for a, b in zip(source_frames, source_frames[1:])):
        raise ValueError('source frames are not strictly increasing')
    a, b = window
    ks = [k for k, sf in enumerate(source_frames) if a <= sf <= b]
    return [ks[0], ks[-1]] if ks else None


def phase_plan(labels, source_frames):
    """Each foot's labelled phases in target frames: ({side: {'phases': [{landmark, source_frames, frames,
    clamped}], 'dropped': [{landmark, source_frames, reason}]}}, contacts without phases)."""
    out = {s: {'phases': [], 'dropped': []} for s in SIDES}
    bare = 0
    lo, hi = (source_frames[0], source_frames[-1]) if source_frames else (None, None)
    for c in (labels or {}).get('contacts', []):
        if not c.get('phases'):
            bare += 1
            continue
        for p in c['phases']:
            rec = {'landmark': p['landmark'], 'source_frames': list(p['source_frames'])}
            t = target_window(source_frames, p['source_frames'])
            if t is None:
                out[c['foot']]['dropped'].append(dict(rec, reason='no frame of the take lies in it (take %s-%s)'
                                                      % (lo, hi)))
            else:
                out[c['foot']]['phases'].append(dict(rec, frames=t, clamped=not (lo <= p['source_frames'][0]
                                                                                   and p['source_frames'][1] <= hi)))
    return out, bare


def leg_bones(roles, parents, side):
    th = roles['thigh_' + side]
    return {'parent': parents[th], 'thigh': th, 'calf': roles['calf_' + side], 'foot': roles['foot_' + side]}


def sample_bones(roles, parents):
    """Every bone the pivot reads off the bake: each leg's thigh parent, thigh, calf, foot, and ball where it has one."""
    out = set()
    for s in SIDES:
        out |= set(leg_bones(roles, parents, s).values())
        if roles.get('ball_' + s):
            out.add(roles['ball_' + s])
    return sorted(out)


def foot_local_landmarks(frames, side_landmarks):
    """{'heel', 'ball'} foot-local, for pivot_leg. The heel is skinned to the foot bone: constant. A ball skinned to
    a toe bone (Aurora) becomes a per-frame foot-local point, p(f) = R_foot(f)^T (t_ball(f) + R_ball(f) b - t_foot(f)).
    That is exact, not an approximation: the pivot writes only thigh, calf and foot, keeps the foot's component
    rotation and leaves the toe's local transform alone, so within each frame the ball rides the foot rigidly; only
    its foot-local position changes from frame to frame as the toes bend. A constant would pin the wrong point while
    the toes flex through the roll. No ball bone (Grux): the ball is already foot-local and constant."""
    foot, ball_bone = side_landmarks['foot_bone'], side_landmarks.get('ball_bone')
    out = {'heel': list(side_landmarks['heel'])}
    if not ball_bone:
        out['ball'] = list(side_landmarks['ball'])
        return out
    out['ball'] = {}
    for f, fr in frames.items():
        (tf, rf), (tb, rb) = fr[foot], fr[ball_bone]
        w = _add(tb, mat_vec(rb, side_landmarks['ball']))
        out['ball'][f] = list(mat_vec(transpose(rf), _sub(w, tf)))
    return out


def _quat(m, near):
    """[w, x, y, z] of m on the hemisphere of `near` (the bake's own key), so key interpolation takes the short way."""
    q = quat_from_matrix([list(r) for r in m])
    return [-c for c in q] if sum(a * b for a, b in zip(q, near)) < 0 else q


def pivot_plan(labels, source_frames, samples, landmarks, roles, parents, floor_z=0.0, blend_frames=BLEND_FRAMES,
               hip_drop=None, hinge=None, ramp_frames=None, approach=None, approach_frames=None, source_flex=None):
    """The whole pivot on the host: per leg, the labelled phases in target frames, pivot_leg on the bake's samples,
    and the parent-local rotation keys to write. samples: {frame: {bone: (pos, rot)}} (component space, the bake's
    sample of sample_bones); landmarks: editor_landmarks' 'feet'. Returns {'legs': {side: report + phases +
    dropped}, 'rotations': {bone: {frame: [w, x, y, z]}} (ONLY the frames the pivot changed), 'contacts_without_phases',
    'applied', 'solved' {side: {frame: thigh, calf, foot (pos, rot)}} (the changed frames as solved)}. A foot with no
    phase is left alone and says so. hip_drop {frame: cm} and hinge {side: thigh-local
    axis}: pivot_leg's, the pelvis lowered (mocap_reach)."""
    frames = {int(f): fr for f, fr in samples.items()}
    per_foot, bare = phase_plan(labels, source_frames)
    legs, rotations, solved = {}, {}, {}
    for s in SIDES:
        plan = per_foot[s]
        if not plan['phases']:
            legs[s] = dict(plan, skipped='no phase on this foot')
            continue
        bones = leg_bones(roles, parents, s)
        lm = foot_local_landmarks(frames, landmarks[s])
        new, rep = pivot_leg(frames, bones, lm, [{'landmark': p['landmark'], 'frames': p['frames']}
                                                 for p in plan['phases']], floor_z, blend_frames,
                             hip_drop=hip_drop, hinge=(hinge or {}).get(s), ramp_frames=ramp_frames,
                             approach=(approach or {}).get(s), approach_frames=approach_frames,
                             source_knee=_series((source_flex or {}).get(s)))
        solved[s] = {f: new[f] for f in rep['frames_changed']}
        loc = local_rotations(solved[s], frames, bones)
        for up, b in ((bones['parent'], bones['thigh']), (bones['thigh'], bones['calf']),
                      (bones['calf'], bones['foot'])):
            for f, m in loc[b].items():
                old = quat_from_matrix([list(r) for r in mat_mul(transpose(frames[f][up][1]), frames[f][b][1])])
                rotations.setdefault(b, {})[f] = _quat(m, old)
        legs[s] = dict(rep, phases=plan['phases'], dropped=plan['dropped'])
    return {'legs': legs, 'rotations': rotations, 'contacts_without_phases': bare, 'applied': bool(rotations),
            'solved': solved}


def _landmark_world(fr, side_landmarks, name):
    foot, ball_bone = side_landmarks['foot_bone'], side_landmarks.get('ball_bone')
    tf, rf = fr[foot]
    heel = _add(tf, mat_vec(rf, side_landmarks['heel']))
    if name == 'heel':
        return heel
    tb, rb = fr[ball_bone] if ball_bone else (tf, rf)
    ball = _add(tb, mat_vec(rb, side_landmarks['ball']))
    return ball if name == 'ball' else _scale(_add(heel, ball), 0.5)


def _angle_deg(a, b):
    r = mat_mul(a, transpose(b))
    return rot_angle_deg(r)


def pivot_hold(after, plan, landmarks, before):
    """The written bake, measured against the plan (after/before: {frame: {bone: (pos, rot)}} sampled from the bake
    after and before the write): per leg, the worst distance of the planted landmark from its anchor over the held
    frames, the worst change of the foot's component rotation from its plan over every changed frame (the bake's,
    turned by the floor fix where one applied: so the motion check's foot end effector moves only by that fix), and
    the lowest heel or ball over the phases' reachable frames ('floor_low_cm', from the anchors' floor height)."""
    after = {int(f): fr for f, fr in after.items()}
    before = {int(f): fr for f, fr in before.items()}
    out = {}
    for s, rep in plan['legs'].items():
        if 'skipped' in rep:
            continue
        held, clamped, foot_deg, floor_low, floor_at = 0.0, 0.0, 0.0, None, None
        held_set, short_set = set(rep['held_frames']), set(rep.get('unreachable') or ())
        for a in rep['anchors']:
            for f in range(a['frames'][0], a['frames'][1] + 1):
                if f in held_set or f in short_set:
                    miss = _norm(_sub(_landmark_world(after[f], landmarks[s], a['landmark']), a['anchor']))
                    if f in held_set:
                        held = max(held, miss)
                    else:
                        clamped = max(clamped, miss)
                if f not in short_set:
                    for lm in ('heel', 'ball'):
                        z = _landmark_world(after[f], landmarks[s], lm)[2] - a['anchor'][2]
                        if floor_low is None or z < floor_low:
                            floor_low, floor_at = z, f
        foot = landmarks[s]['foot_bone']
        fixes = rep.get('floor_fix_by_frame') or {}
        for f in rep['frames_changed']:
            fix = fixes.get(f, fixes.get(str(f)))
            want = before[f][foot][1] if fix is None else mat_mul(matrix_from_quat(fix), before[f][foot][1])
            foot_deg = max(foot_deg, _angle_deg(after[f][foot][1], want))
        # clamped (unreachable) phase frames: the planted point's measured miss on the written bake, recorded for
        # the evaluation (not gated here: the shortfall is the body's reach, see mocap_retarget_run)
        out[s] = {'held_worst_cm': held, 'held_frames': len(held_set), 'foot_rotation_worst_deg': foot_deg,
                  'clamped_miss_worst_cm': clamped, 'floor_low_cm': floor_low, 'floor_low_frame': floor_at}
    return out
