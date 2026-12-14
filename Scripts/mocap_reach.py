"""Pelvis reach: the pelvis comes down by the least, eased amount that keeps every leg off its straight limit.

Round-18 walk note on Grux: "there is a hitch in his leg on the walk animation that needs to be fixed. it happens when
his knee goes straight on leg extentions." Measured on the 07_01 bake (120 fps, knee flexion = the angle between
hip -> knee and knee -> ankle): his knees sat at exactly 0 deg on 5 spans (left 65-85 and 119-120, right 48-52,
174-182 and 303-314: exactly the frames the contact pivot lists as unreachable, its wanted ankle 0.004-1.35 cm past
the leg) and let go in one or two frames (right 52 -> 54: 0 -> 9.8 -> 14.6 deg; 182 -> 184: 0 -> 9.3 -> 16.2), and
at heel strike his swing knee ran into the straight limit at 10-14 deg per frame and stopped dead (right 111 -> 112:
13.2 -> 0 deg) where the source's knee was at 30 deg and slowing. A two-bone leg at full reach is singular (the knee
angle swings by 15 deg for 1 cm of hip -> ankle distance there), and both the retarget's limb solver and the host's
leg solves (mocap_pivot._solve) put the knee exactly on its line once the ankle is at or past reach. His legs carry
a wider stance than the source's (mocap_stance: 7-10 cm per foot, Aurora's 1-1.6) and the pivot pulls his floating
feet down onto the floor (entry heights to 2.3 cm), so they ask more of his legs than he has.

Rotation keys cannot both hold a planted foot where it is and bend a knee whose ankle is at or past reach: the
distance has to come down, so the pelvis does (the shortest move that changes every leg's demand at once; the feet,
their spacing and their plants stay as planned):

  * per frame, each leg's planned ankle (the pivot's wanted ankle on the frames it re-solves, else the leg's ankle as
    it stands) must lie within the leg's reach at a knee bend of min(MIN_FLEX_DEG, the source knee's bend that frame):
    a knee may straighten to 10 deg, never lock, and a source that holds its own knee straight (a mocap solve at its
    joint limit, terminal stance) keeps it so, so a leg is never made straighter, or more bent, than its source asks;
    each leg allows the drops z with |hip - z up - ankle| <= R, an interval; the frame's need is the least drop in
    both legs' intervals (none when nothing asks), capped at CAP_CM;
  * the drop over the take is that need's eased upper envelope: a max over +-EASE_S, then a Hann average over the
    same window, so it is never below the need and has no kink (the pelvis eases down into a reach and back out);
  * the pivot then solves its plan from the lowered hips (mocap_pivot.pivot_leg hip_drop), and every other lowered
    leg frame is re-solved to keep its ankle where it stood (lower_legs), the knee bending on its own side or, where
    it lay straight, on its hinge's (mocap_pivot.bend_side);
  * the pelvis's translation keys go down by the drop (component space, mocap_retarget.editor_set_rotations).

Pure host side:

    reach = plan_drop(frames, pivot, roles, parents, source_flex, dt)
    pivot = mp.pivot_plan(..., hip_drop=reach['drop'], hinge=hinges(frames, roles, parents))
    lowered = lower_legs(frames, reach['drop'], roles, parents, hinges(...), skip={side: pivot frames})
"""
import math

import leg_reach
import mocap_pivot as mp
import mocap_stance as ms
from acclaim import mat_mul, quat_from_matrix, transpose

SIDES = mp.SIDES
# A knee may straighten to this much bend, never lock (the hit reactions' leg reach, leg_reach.MIN_FLEX_DEG).
MIN_FLEX_DEG = leg_reach.MIN_FLEX_DEG
# The time the pelvis takes to ease into a drop and out of it (each side of the frames that need it).
EASE_S = 0.1
# The most the pelvis is lowered (cm): past it the leg is short of its plan by more than a reach fix should cover,
# the pivot's own sanity bound (mocap_retarget_run.PIVOT_REACH_SANITY_CM).
CAP_CM = 5.0
# A leg that asks for a drop gets this much more (cm), so one asked exactly to its straight length (a source holding
# its knee straight) is reached by the solve, not missed by float rounding.
REACH_EPS_CM = 1e-6
# The release rate (release_rate_need): the span a knee's straightening is measured over (a 30 fps frame), what it may
# exceed the source's fastest by (deg), and how many times the drop is re-planned to meet it.
RATE_WINDOW_S = 1.0 / 30.0
RATE_TOL_DEG = 0.01
RATE_ITERS = 40
# The release: a contact's last RATE_RELEASE_S and one window past it; the most drop the rate may ask (cm).
RATE_RELEASE_S = 0.15
RATE_CAP_CM = 1.0


def reach_cm(l1, l2, flex_deg):
    """The hip -> ankle distance of a thigh l1 and a calf l2 at a knee bend of flex_deg."""
    return math.sqrt(max(0.0, l1 * l1 + l2 * l2 + 2.0 * l1 * l2 * math.cos(math.radians(flex_deg))))


def flexion_deg(hip, knee, ankle):
    """The knee's bend (deg): the angle between hip -> knee and knee -> ankle, 0 straight."""
    u, v = mp._sub(knee, hip), mp._sub(ankle, knee)
    nu, nv = mp._norm(u), mp._norm(v)
    if nu < 1e-9 or nv < 1e-9:
        return 0.0
    return math.degrees(math.acos(max(-1.0, min(1.0, mp._dot(u, v) / (nu * nv)))))


def leg_window(hip, ankle, l1, l2, flex_deg):
    """(lo, hi): the pelvis drops z (cm, down) that put `ankle` within this leg's reach at flex_deg, |hip - z up -
    ankle| <= R, and no nearer the hip than the folded leg reaches, |l1 - l2| (a drop past that would fold a high
    swing leg onto itself: hi stops short of it); None when the ankle lies further out sideways than R (no drop
    reaches it)."""
    r = reach_cm(l1, l2, flex_deg)
    h2 = (hip[0] - ankle[0]) ** 2 + (hip[1] - ankle[1]) ** 2
    if h2 > r * r:
        return None
    s = math.sqrt(r * r - h2)
    dz = hip[2] - ankle[2]
    lo, hi = dz - s, dz + s - REACH_EPS_CM
    rin = abs(l1 - l2)
    if h2 < rin * rin:
        hi = min(hi, dz - math.sqrt(rin * rin - h2) - REACH_EPS_CM)
    return lo, hi


def drop_bounds(hip, ankle, l1, l2, flex_deg):
    """(lo, hi): leg_window's, or (None, hi) when no drop brings the ankle within reach at flex_deg: then hi is still
    this leg's true bound, the drop past which the hip would leave the ankle beyond the straight leg's reach (or, an
    ankle out sideways past even that, the drop that brings the hip down to the ankle's height, nearer it all the
    way). A leg that asks nothing still bounds what the other leg asks."""
    w = leg_window(hip, ankle, l1, l2, flex_deg)
    if w is not None:
        return w
    w0 = leg_window(hip, ankle, l1, l2, 0.0)
    return None, (w0[1] if w0 is not None else max(0.0, hip[2] - ankle[2]))


def _hann(vals, ease):
    """vals averaged over +-ease with Hann weights (renormalised at the take's ends)."""
    n = len(vals)
    ker = [math.cos(math.pi * j / (2.0 * (ease + 1))) ** 2 for j in range(-ease, ease + 1)]
    out = []
    for i in range(n):
        acc = wsum = 0.0
        for w, j in zip(ker, range(-ease, ease + 1)):
            if 0 <= i + j < n:
                acc += w * vals[i + j]
                wsum += w
        out.append(acc / wsum)
    return out


def envelope(need, keys, ease):
    """{frame: z}: an upper envelope of need {frame: z >= 0} over the ordered `keys` with no kink: each frame's
    largest need within +-ease frames, then a Hann average over +-ease (its weights renormalised at the take's ends).
    Never below the need: every frame within ease of f carries at least need[f]."""
    n = len(keys)
    vals = [need.get(k, 0.0) for k in keys]
    if ease <= 0:
        return dict(zip(keys, vals))
    return dict(zip(keys, _hann([max(vals[max(0, i - ease):i + ease + 1]) for i in range(n)], ease)))


def floor_envelope(limit, keys, ease):
    """{frame: z}: a lower envelope of limit {frame: z} as smooth as envelope's: each frame's smallest limit within
    +-ease frames, then the same Hann average. Never above the limit: every term of frame f's average is the least
    of a window that holds f."""
    n = len(keys)
    vals = [limit[k] for k in keys]
    if ease <= 0:
        return dict(zip(keys, vals))
    return dict(zip(keys, _hann([min(vals[max(0, i - ease):i + ease + 1]) for i in range(n)], ease)))


def smooth_drop(need, limit, keys, ease):
    """{frame: z}: the pelvis drop, the eased need held under the eased limit (floor_envelope): smooth in time
    under every frame's limit, never clipped frame by frame (a limit of 1, 0.1, 1 cm under an eased 1 cm need made
    the drop 1, 0.1, 1: a pop)."""
    if not need:
        return {}
    env, lim = envelope(need, keys, ease), floor_envelope(limit, keys, ease)
    return {f: min(env[f], lim[f]) for f in keys if min(env[f], lim[f]) > 1e-9}


def knee_floor_deg(source_flex, side, f, min_flex=MIN_FLEX_DEG):
    """The bend a leg keeps at frame f: min(min_flex, the source knee's bend there), min_flex without a source."""
    src = (source_flex or {}).get(side)
    if src is None:
        return min_flex
    v = src[f] if isinstance(src, list) else src.get(f, src.get(str(f)))
    return min_flex if v is None else min(min_flex, float(v))


def legs_of(frames, roles, parents):
    """The sides whose thigh, calf and foot the frames hold."""
    first = frames[min(frames)]
    return [s for s in SIDES if roles.get('thigh_' + s) in parents
            and all(b in first for b in (roles.get('thigh_' + s), roles.get('calf_' + s), roles.get('foot_' + s)))]


def planned_ankles(frames, pivot, roles, parents, sides=SIDES):
    """{side: {frame: ankle}}: the pivot's wanted ankle on the frames it re-solves, else the ankle as it stands."""
    out = {}
    for s in sides:
        foot = mp.leg_bones(roles, parents, s)['foot']
        wants = ((pivot or {}).get('legs') or {}).get(s, {}).get('want_by_frame') or {}
        out[s] = {f: list(wants.get(f, wants.get(str(f))) or frames[f][foot][0]) for f in frames}
    return out


def _src_deg(source_flex, side, f):
    src = (source_flex or {}).get(side)
    if src is None:
        return None
    v = src[f] if isinstance(src, list) and 0 <= f < len(src) else (
        None if isinstance(src, list) else src.get(f, src.get(str(f))))
    return None if v is None else float(v)


def _bend_deg(hip, ankle, l1, l2):
    d = min(max(mp._norm(mp._sub(ankle, hip)), abs(l1 - l2)), l1 + l2)
    return math.degrees(math.acos(max(-1.0, min(1.0, (d * d - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)))))


def release_rate_need(frames, pivot, bones, lengths, ankles, source_flex, keys, dt, min_flex=MIN_FLEX_DEG):
    """The planted legs' straightening rate (w21, #103), or None without a source's knees or a pivot: a function of
    the drop {frame: cm} returning {frame: cm}, the drop each frame needs so that, over every RATE_WINDOW_S across a
    contact and its release, the leg's planned knee straightens by no more than the source's own knee does at its
    fastest over any RATE_WINDOW_S inside the contact (or the bake's own over the same frames, if faster). The hold
    pins the planted sole on the floor while the hip travels on; where the bake's sole sank into the floor through
    the stance the hold lifted the ankle, bending a near-straight knee past the bake's, and at heel-off the leg had
    that much more to straighten in the same few frames (Aurora 07_01 left, 17.3
    -> 4.0 deg over the last 4 held frames, 240-244, the source's fastest 11.6 over any 4 of its own). Lowering the
    pelvis bends the planted knee more the straighter it is, so a drop held across the release slows it; the feet stay
    where they are planned."""
    if not source_flex or not pivot:
        return None
    win = max(1, int(round(RATE_WINDOW_S / dt))) if dt > 0 else 1
    rel = max(1, int(round(RATE_RELEASE_S / dt))) if dt > 0 else 1
    have = set(keys)
    spans = []           # (side, release frames g, the source's fastest straightening over win in the contact)
    for s, b in bones.items():
        rep = ((pivot.get('legs') or {}).get(s)) or {}
        if (source_flex or {}).get(s) is None:
            continue
        for c in rep.get('floor_contacts') or []:
            a, e = int(c['frames'][0]), int(c['frames'][1])
            # a window touching a frame the source's knee lacks takes no rule (as the pivot's exit: no source step)
            stride = [g for g in range(a + win, e + win + 1) if g in have and g - win in have
                      and _src_deg(source_flex, s, g) is not None and _src_deg(source_flex, s, g - win) is not None]
            # the source's fastest over any win inside the contact (whichever frames a review samples; a window
            # ending past the contact would let a fast swing after toe-off excuse a fast planted release)
            peak = max([0.0] + [_src_deg(source_flex, s, g - win) - _src_deg(source_flex, s, g)
                                for g in stride if g <= e])
            # the release's frames whose planned knee (the hip as baked) comes into the straight region the reach
            # guards (below min_flex): where a straightening knee snaps, and where a drop bends it back cheaply
            # (a knee bent further barely answers one: on the Charleston's bent-knee releases it asked the 5 cm cap)
            th = b['thigh']
            gs = [g for g in stride if g >= e - rel
                  and _bend_deg(frames[g][th][0], ankles[s][g], *lengths[s][g]) < min_flex]
            if gs:
                spans.append((s, gs, peak))
    if not spans:
        return None

    def need(drop):
        out = {}
        for s, gs, peak in spans:
            th = bones[s]['thigh']

            def knee(f):
                hip = mp._add(frames[f][th][0], [0.0, 0.0, -drop.get(f, 0.0)])
                return _bend_deg(hip, ankles[s][f], *lengths[s][f])
            ft = bones[s]['foot']

            def bake(f):
                return _bend_deg(frames[f][th][0], frames[f][ft][0], *lengths[s][f])
            for g in gs:
                lead = knee(g - win)
                # the bake's own straightening over the same frames is never asked to slow: only what the plan adds
                allow = max(peak, bake(g - win) - bake(g))
                if lead - knee(g) <= allow + RATE_TOL_DEG:
                    continue
                w = leg_window(frames[g][th][0], ankles[s][g], *lengths[s][g], lead - allow)
                if w is not None and w[0] > 0.0:
                    # a bent knee hardly answers a drop: past RATE_CAP_CM the release is left as planned (unmet)
                    out[g] = max(out.get(g, 0.0), min(w[0] + REACH_EPS_CM, RATE_CAP_CM))
        return out
    return need


def plan_drop(frames, pivot, roles, parents, source_flex=None, dt=1.0 / 120.0, ease_s=EASE_S,
              min_flex=MIN_FLEX_DEG, cap=CAP_CM):
    """The pelvis drop over the take (module doc). frames: {frame: {bone: (pos, rot)}} as the pivot reads them (the
    stance's); pivot: mocap_pivot.pivot_plan of them (its want_by_frame), or None; source_flex {side: [deg per
    frame]}. Returns {'applied', 'drop' {frame: cm} (only the frames it lowers), 'max_cm', 'need_frames' (frames
    asking), 'unmet' {side: [frames]} (ankle out sideways past reach, or needing more than cap), 'min_flex_deg',
    'ease_s', 'cap_cm', 'knee_min_deg' {side: {'before', 'planned'}}}."""
    frames = {int(f): fr for f, fr in frames.items()}
    keys = sorted(frames)
    sides = legs_of(frames, roles, parents)
    ankles = planned_ankles(frames, pivot, roles, parents, sides)
    bones = {s: mp.leg_bones(roles, parents, s) for s in sides}
    lengths = {s: mp._bone_lengths(frames, bones[s])[0] for s in sides}
    need, upper, unmet, conflict = {}, {}, {s: [] for s in sides}, []
    for f in keys:
        lo, hi, asks = 0.0, cap, []
        for s in sides:
            hip = frames[f][bones[s]['thigh']][0]
            l1, l2 = lengths[s][f]
            w = drop_bounds(hip, ankles[s][f], l1, l2, knee_floor_deg(source_flex, s, f, min_flex))
            if w[0] is None:           # out of reach at its floor bend: it asks nothing, but still bounds the drop
                unmet[s].append(f)
                hi = min(hi, w[1])
                continue
            if w[0] > 1e-9:            # this leg asks for a drop: a hair more, so the solve reaches it exactly
                asks.append(s)
                lo = max(lo, w[0] + REACH_EPS_CM)
            hi = min(hi, w[1])
        if lo > hi:                    # past the cap, or past what the other leg allows: as far as allowed
            conflict.append(f)
            for s in asks:
                unmet[s].append(f)
            lo = max(0.0, hi)
        if lo > 0.0:
            need[f] = lo
        upper[f] = max(0.0, hi)
    ease = int(round(ease_s / dt)) if dt > 0 else 0

    def drop_of(need):
        return smooth_drop(need, upper, keys, ease)

    drop = drop_of(need)
    rate = release_rate_need(frames, pivot, bones, lengths, ankles, source_flex, keys, dt, min_flex)
    rate_frames, rate_unmet = set(), {}
    for _ in range(RATE_ITERS if rate else 0):
        more = rate(drop)
        if not more:
            break
        grew = False
        for f, z in more.items():
            z = min(z, upper[f])
            if z > need.get(f, 0.0) + 1e-9:
                need[f], grew = z, True
                rate_frames.add(f)
        if not grew:             # what is left the cap or the other leg does not allow
            break
        drop = drop_of(need)
    if rate:
        rate_unmet = {f: round(z, 4) for f, z in (rate(drop) or {}).items()}
    planned = {}
    for s in sides:
        b = bones[s]
        worst = None
        for f in keys:
            hip = mp._add(frames[f][b['thigh']][0], [0.0, 0.0, -drop.get(f, 0.0)])
            l1, l2 = lengths[s][f]
            d = min(max(mp._norm(mp._sub(ankles[s][f], hip)), abs(l1 - l2)), l1 + l2)
            c = (d * d - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)
            deg = math.degrees(math.acos(max(-1.0, min(1.0, c))))
            worst = deg if worst is None else min(worst, deg)
        before = min(flexion_deg(frames[f][b['thigh']][0], frames[f][b['calf']][0], frames[f][b['foot']][0])
                     for f in keys)
        planned[s] = {'before': round(before, 4), 'planned': round(worst, 4)}
    return {'applied': bool(drop), 'drop': drop, 'max_cm': max(drop.values(), default=0.0),
            'frames': len(drop), 'need_frames': sorted(need), 'unmet': unmet, 'conflict_frames': conflict,
            'release_rate_frames': sorted(rate_frames), 'release_rate_unmet': rate_unmet,
            'min_flex_deg': min_flex,
            'ease_s': ease_s, 'cap_cm': cap, 'knee_min_deg': planned}


def hinges(frames, roles, parents):
    """{side: thigh-local hinge axis or None} (mocap_stance.knee_hinge over the take)."""
    frames = {int(f): fr for f, fr in frames.items()}
    return {s: ms.knee_hinge(frames, mp.leg_bones(roles, parents, s)) for s in legs_of(frames, roles, parents)}


def lower_legs(frames, drop, roles, parents, hinge=None, skip=None):
    """(frames, record): each leg re-solved from its hip lowered by drop[f], its ankle and the foot's component
    rotation kept, on every dropped frame but those in skip {side: frames} (the pivot's, which it solves itself).
    record: 'frames_changed' {side: [frames]}, 'unreachable' {side: {frame: cm}} (an ankle the lowered hip cannot
    reach: none when the drop came from plan_drop), 'rotations' {bone: {frame: [w, x, y, z]}} (parent-local keys of
    thigh, calf and foot on the changed frames)."""
    frames = {int(f): fr for f, fr in frames.items()}
    out = {f: dict(fr) for f, fr in frames.items()}
    rec = {'frames_changed': {}, 'unreachable': {}, 'rotations': {}}
    for s in legs_of(frames, roles, parents):
        b = mp.leg_bones(roles, parents, s)
        th, ca, ft = b['thigh'], b['calf'], b['foot']
        lengths = mp._bone_lengths(frames, b)[0]
        gone = {int(f) for f in (skip or {}).get(s) or ()}
        changed, short = [], {}
        for f in sorted(frames):
            z = drop.get(f, drop.get(str(f), 0.0))
            if not z > 0.0 or f in gone:
                continue
            (hip0, th_rot), (knee0, ca_rot), (ankle0, ft_rot) = frames[f][th], frames[f][ca], frames[f][ft]
            down = [0.0, 0.0, -z]
            hip, knee_ref = mp._add(hip0, down), mp._add(knee0, down)
            side = mp.bend_side(hip0, knee0, hip, ankle0, th_rot, (hinge or {}).get(s))
            l1, l2 = lengths[f]
            knee, ankle, miss = mp._solve(hip, knee_ref, ankle0, ankle0, l1, l2, side)
            if miss > 0.0:
                short[f] = miss
            out[f][th] = (hip, mat_mul(mp._min_rotation(mp._unit(mp._sub(knee0, hip0)),
                                                        mp._unit(mp._sub(knee, hip))), th_rot))
            out[f][ca] = (knee, mat_mul(mp._min_rotation(mp._unit(mp._sub(ankle0, knee0)),
                                                         mp._unit(mp._sub(ankle, knee))), ca_rot))
            out[f][ft] = (ankle, ft_rot)
            changed.append(f)
        rec['frames_changed'][s] = changed
        rec['unreachable'][s] = short
        if changed:
            loc = mp.local_rotations({f: out[f] for f in changed}, frames, b)
            for up, bone in ((b['parent'], th), (th, ca), (ca, ft)):
                for f in changed:
                    old = quat_from_matrix([list(r) for r in mat_mul(transpose(frames[f][up][1]), frames[f][bone][1])])
                    rec['rotations'].setdefault(bone, {})[f] = mp._quat(loc[bone][f], old)
    return out, rec


def pelvis_offsets(drop, pelvis):
    """{pelvis: {frame: [0, 0, -cm]}}: the component-space move of the pelvis per lowered frame (the editor turns it
    into the pelvis's parent space, mocap_retarget.editor_set_rotations)."""
    return {pelvis: {int(f): [0.0, 0.0, -float(z)] for f, z in drop.items() if z > 0.0}} if drop else {}


def merge_keys(*layers):
    """Rotation keys {bone: {frame: q}}: later layers win where they write the same bone and frame."""
    out = {}
    for layer in layers:
        for b, by in (layer or {}).items():
            out.setdefault(b, {}).update(by)
    return out
