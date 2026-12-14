"""Stance width from the body's own legs: the feet set far enough apart that the lower legs never pass through
each other (round-4 Charleston review on Grux: "the feet are too close together and clip with each other").

The retargeter already sets the feet as far apart, for this body's hips, as the source's are for its own (Offset
Goals, mocap_retarget.stance_offsets). That scales the source's stance by hip width and knows nothing of how thick the
body's legs are. Grux's lower legs are thick for his hips (median calf skin radius 10.98 cm, hips 32.9 cm apart;
Aurora 3.4-4.1 cm at 15.3 cm), so on the r2 bakes his lower legs and feet overlapped on 66 of 315 walk frames (up to
14.6 cm deep) and 205 of 441 Charleston frames (up to 13.9 cm), measured as below; Aurora's on 13 walk frames (up to
2.8 cm) and no Charleston frame. This stage runs on the bake, before the contact pivot, and moves each foot sideways
by the least that keeps the two lower legs apart:

  * a lower leg is a round limb about its bones, of the calf's median skin radius about its bone (the profile's
    colliders.fitted.calf_<side>.radius_p50_cm): the knee -> ankle segment, and the sole (heel -> ball landmark).
    The covering skin capsule (skin.radius_cm, what a garment rests on) is the oval's long axis raised to cover every
    band, about its own fitted axis: measured between the bones it overlaps Aurora's slim legs on 81 walk and 215
    Charleston frames and would widen her walk by 6 cm;
  * per frame the worst left/right pair's overlap is split between the two feet, along the hips' left-right axis,
    each foot moved away from the other on the side it is on, so a crossed foot stays crossed;
  * a foot holds ONE offset, a fixed world vector, over each labelled contact (the largest it needs there or within
    EASE_FRAMES of it), so a planted foot does not slide and the pivot plants it where it now stands; between
    contacts the offset blends (smoothstep) from one contact's to the next, plus what a passing frame needs beyond
    that, eased in and out, never at a contact's edge;
  * thigh and calf are re-solved at the bake's own bone lengths (mocap_pivot._solve), the foot's component rotation
    kept and the pelvis the bake's: the leg swings out from the hip with its knee, the knee's sideways offset from the
    hip -> ankle line kept as baked (no knock-knee or bow-leg from moving the feet alone), its bend along the knee's
    own hinge (knee_hinge).

Legs that are already clear are left exactly as baked: only frames where the lower legs overlap, and the contacts
holding them, change. Pure host side, like mocap_pivot:

    frames, rec = stance_widen(frames, labels, source_frames, landmarks, roles, parents, profile)
    keys = merge_keys(rec['rotations'], pivot_rotations)       # the pivot's win where both write
    hold = stance_hold(after, rec, skip=pivot frames_changed)   # the written bake, measured
"""
import math

import mocap_pivot as mp
from acclaim import mat_mul, mat_vec, quat_from_matrix, transpose

SIDES = ('l', 'r')
# The solve repeats: a foot moved sideways moves its knee only about half as far, so a pair closest near the knees
# needs another pass; each pass adds what is still missing (the r2 bakes: 3-5 passes, < 0.01 cm left).
ITERS = 12
# The overlap left accepted as cleared: the pivot's hold band (mocap_retarget_run.PIVOT_HOLD_TOL_CM).
TOL_CM = 0.05
# Frames over which a passing frame's extra offset eases in and out, and how near a contact a need is held by it:
# the pivot's own ramp (33 ms at the CMU 120 fps).
EASE_FRAMES = mp.BLEND_FRAMES


def leg_radii(profile):
    """{side: (knee end, ankle end) radius cm}: each calf's median skin radius about its bone (the profile's
    colliders.fitted.calf_<side>.radius_p50_cm, hero_intake_fit), at both ends; None without it."""
    fit = ((profile or {}).get('colliders') or {}).get('fitted') or {}
    out = {}
    for s in SIDES:
        r = (fit.get('calf_' + s) or {}).get('radius_p50_cm')
        if not (isinstance(r, (int, float)) and not isinstance(r, bool) and r > 0.0):
            return None
        out[s] = (float(r), float(r))
    return out


def contact_spans(labels, source_frames):
    """{side: [[first, last]]} each foot's contacts in target frames (its labelled phases, chained ones merged)."""
    per, _ = mp.phase_plan(labels, source_frames)
    out = {}
    for s in SIDES:
        merged = []
        for a, b in sorted(tuple(p['frames']) for p in per[s]['phases']):
            if merged and a <= merged[-1][1] + 1:
                merged[-1][1] = max(merged[-1][1], b)
            else:
                merged.append([a, b])
        out[s] = merged
    return out


def _closest(p0, p1, q0, q1):
    """(distance, s, t, point on p, point on q) between segments p0-p1 and q0-q1 (Ericson 5.1.9)."""
    d1, d2, r = mp._sub(p1, p0), mp._sub(q1, q0), mp._sub(p0, q0)
    a, e, f = mp._dot(d1, d1), mp._dot(d2, d2), mp._dot(d2, r)
    if a < 1e-12 and e < 1e-12:
        s = t = 0.0
    elif a < 1e-12:
        s, t = 0.0, min(1.0, max(0.0, f / e))
    else:
        c = mp._dot(d1, r)
        if e < 1e-12:
            s, t = min(1.0, max(0.0, -c / a)), 0.0
        else:
            b = mp._dot(d1, d2)
            den = a * e - b * b
            s = min(1.0, max(0.0, (b * f - c * e) / den)) if den > 1e-12 else 0.0
            t = (b * s + f) / e
            if t < 0.0:
                s, t = min(1.0, max(0.0, -c / a)), 0.0
            elif t > 1.0:
                s, t = min(1.0, max(0.0, (b - c) / a)), 1.0
    pa, pb = mp._add(p0, mp._scale(d1, s)), mp._add(q0, mp._scale(d2, t))
    return mp._norm(mp._sub(pa, pb)), s, t, pa, pb


def _lateral(fr, roles):
    """The hips' left-right axis (right hip -> left hip), horizontal, unit."""
    h = mp._sub(fr[roles['thigh_l']][0], fr[roles['thigh_r']][0])
    n = math.hypot(h[0], h[1])
    return [h[0] / n, h[1] / n, 0.0]


def clearance(fr, roles, lms, f, radii):
    """(cm, pair, vector from the right piece's closest point to the left's): the worst left/right pair of lower-leg
    pieces at frame f (calf: knee -> ankle; sole: heel -> ball, the ankle end's radius). < 0 is an overlap."""
    pieces = {}
    for s in SIDES:
        knee, (ankle, rot) = fr[roles['calf_' + s]][0], fr[roles['foot_' + s]]
        heel = mp._add(ankle, mat_vec(rot, mp._point(lms[s]['heel'], f)))
        ball = mp._add(ankle, mat_vec(rot, mp._point(lms[s]['ball'], f)))
        rk, ra = radii[s]
        pieces[s] = (('calf', knee, ankle, rk, ra), ('sole', heel, ball, ra, ra))
    best = None
    for a in pieces['l']:
        for b in pieces['r']:
            d, s, t, pa, pb = _closest(a[1], a[2], b[1], b[2])
            c = d - (a[3] + (a[4] - a[3]) * s) - (b[3] + (b[4] - b[3]) * t)
            if best is None or c < best[0]:
                best = (c, '%s_l/%s_r' % (a[0], b[0]), mp._sub(pa, pb))
    return best


def _apart(meas, fr, roles):
    """+1 when the left leg's piece is on the left of the right's along the hips' axis, -1 when crossed over."""
    u = _lateral(fr, roles)
    side = mp._dot(meas[2], u)
    if abs(side) < 1e-6:
        side = mp._dot(mp._sub(fr[roles['foot_l']][0], fr[roles['foot_r']][0]), u)
    return -1.0 if side < 0.0 else 1.0


def _n2(v):
    return math.hypot(v[0], v[1])


def _shape(raw, spans, keys, ease=EASE_FRAMES):
    """One foot's sideways offset increment per frame from what each frame asks of it (raw {frame: [x, y]}): one
    vector held over each contact (the largest asked within `ease` frames of it), smoothstep between contacts, plus a
    swing frame's need beyond that, dilated and Hann-averaged over +-ease and eased to nothing at a contact's edge."""
    inside = {}
    for i, (a, b) in enumerate(spans):
        for f in range(a, b + 1):
            inside[f] = i
    held = []
    for i, (a, b) in enumerate(spans):
        near = [f for f in keys if a - ease <= f <= b + ease and inside.get(f, i) == i]
        top = max((raw[f] for f in near), key=_n2, default=[0.0, 0.0])
        n = _n2(top)
        if n < 1e-12:
            held.append([0.0, 0.0])
            continue
        # the largest ask's direction, as long as the asks reach along it: an ask the other way (the feet crossing
        # within the contact) is not served by pushing this foot further along this one
        mag = max(max(0.0, (raw[f][0] * top[0] + raw[f][1] * top[1]) / n) for f in near)
        held.append([top[0] / n * mag, top[1] / n * mag])
    out = {f: list(held[inside[f]]) for f in keys if f in inside}
    runs, run = [], []
    for f in keys:
        if f in inside:
            if run:
                runs.append(run)
            run = []
        else:
            run.append(f)
    if run:
        runs.append(run)
    ker = [math.cos(math.pi * i / (2.0 * (ease + 1))) ** 2 for i in range(-ease, ease + 1)]
    for run in runs:
        pi, ni = inside.get(run[0] - 1), inside.get(run[-1] + 1)
        m = len(run)
        extra = []
        for j, f in enumerate(run):
            if pi is not None and ni is not None:
                w = (j + 1.0) / (m + 1.0)
                w = w * w * (3.0 - 2.0 * w)
                base = [held[pi][k] + (held[ni][k] - held[pi][k]) * w for k in range(2)]
            else:
                base = list(held[pi] if pi is not None else held[ni] if ni is not None else [0.0, 0.0])
            out[f] = base
            r = raw[f]
            n = _n2(r)
            more = 0.0 if n < 1e-12 else max(0.0, n - (base[0] * r[0] + base[1] * r[1]) / n)
            extra.append([r[0] / n * more, r[1] / n * more] if more > 0.0 else [0.0, 0.0])
        if not any(_n2(e) > 0.0 for e in extra):
            continue
        dil = [max(extra[max(0, j - ease):j + ease + 1], key=_n2) for j in range(m)]
        for j, f in enumerate(run):
            v = [0.0, 0.0]
            for w, d in zip(ker, range(-ease, ease + 1)):
                if 0 <= j + d < m:
                    v = [v[k] + w * dil[j + d][k] / sum(ker) for k in range(2)]
            edge = min(j + 1 if pi is not None else m + 1, m - j if ni is not None else m + 1)
            taper = min(1.0, edge / (ease + 1.0))
            out[f] = [out[f][k] + v[k] * taper for k in range(2)]
    return out


def knee_hinge(frames, bones):
    """The knee's hinge axis in the thigh's own frame, from the bake: the mean of R_thigh^T (thigh x calf) over the
    take (each frame weighted by its bend, sin of the knee angle, so a straight frame adds nothing); None when the
    leg never bends. A bent knee lies along hip->ankle x hinge from the hip -> ankle line."""
    acc = [0.0, 0.0, 0.0]
    for fr in frames.values():
        (hip, rot), knee, ankle = fr[bones['thigh']], fr[bones['calf']][0], fr[bones['foot']][0]
        n = mp._cross(mp._unit(mp._sub(knee, hip)), mp._unit(mp._sub(ankle, knee)))
        acc = mp._add(acc, mat_vec(transpose(rot), n))
    return mp._unit(acc) if mp._norm(acc) > 1e-6 else None


def _apply(frames, total, bones, lengths, keys, roles, hinge=None, forward=None):
    """The frames with each leg re-solved for its ankle moved by total[side][frame] (horizontal); per side the frames
    whose wanted ankle lay beyond reach {frame: cm} (the ankle is then clamped onto the reach, as the pivot does).
    hinge: {side: thigh-local axis or None} (knee_hinge); forward: {side: {frame: heel -> ball}}, the bend direction
    of a leg that never bends in the take."""
    out = {f: dict(fr) for f, fr in frames.items()}
    short = {s: {} for s in SIDES}
    for s in SIDES:
        th, ca, ft = bones[s]['thigh'], bones[s]['calf'], bones[s]['foot']
        ball = roles.get('ball_' + s)
        for f in keys:
            v = total[s][f]
            if v[0] == 0.0 and v[1] == 0.0:
                continue
            (hip, th_rot), (knee0, ca_rot), (ankle0, ft_rot) = frames[f][th], frames[f][ca], frames[f][ft]
            want = [ankle0[0] + v[0], ankle0[1] + v[1], ankle0[2]]
            # The bend plane swings with the leg: the baked knee turned by the hip -> ankle line's own swing (the
            # baked knee itself would sit inside the swung line: knock-kneed). Its sideways part (off the knee's
            # hinge plane) is kept as baked, so the stance adds no knock-knee or bow-leg; the bend the new hip ->
            # ankle distance needs goes along the hinge, on the side the baked knee bends (an over-straight baked
            # knee stays over-straight: flipping it forward would jump the knee the moment the offset starts).
            # Scaling the baked bend instead amplifies whatever the bake's knee does sideways, and a near-straight
            # baked knee has no usable bend direction of its own (measured on Grux 07_01: knees 5-7 cm sideways).
            swing = mp._min_rotation(mp._unit(mp._sub(ankle0, hip)), mp._unit(mp._sub(want, hip)))
            u = mp._unit(mp._sub(want, hip))
            k = mat_vec(swing, mp._sub(knee0, hip))
            perp = mp._sub(k, mp._scale(u, mp._dot(k, u)))
            l1, l2 = lengths[s][f]
            if hinge and hinge.get(s):
                side = mp._cross(u, mat_vec(mat_mul(swing, th_rot), hinge[s]))
            elif forward:
                side = forward[s][f]
            else:
                side = None
            side = None if side is None else mp._sub(side, mp._scale(u, mp._dot(side, u)))
            if side is not None and mp._norm(side) > 1e-9:
                q = mp._unit(side)
                d = min(max(mp._norm(mp._sub(want, hip)), abs(l1 - l2)), l1 + l2)
                a = (l1 * l1 - l2 * l2 + d * d) / (2.0 * d)
                h = math.sqrt(max(0.0, l1 * l1 - a * a))
                c = mp._dot(perp, q)
                off = mp._sub(perp, mp._scale(q, c))
                if mp._norm(off) > h:            # more sideways than the new bend allows: all of it sideways
                    perp = mp._scale(off, h / mp._norm(off))
                else:
                    # a knee within the hold band of the line is straight, its side noise: it bends forward
                    back = -1.0 if c < -TOL_CM else 1.0
                    perp = mp._add(off, mp._scale(q, back * math.sqrt(h * h - mp._dot(off, off))))
            knee_pole = mp._add(hip, mp._add(mp._scale(u, mp._dot(k, u)), perp))
            knee, ankle, miss = mp._solve(hip, knee_pole, ankle0, want, l1, l2)
            if miss > 0.0:
                short[s][f] = miss
            out[f][th] = (list(hip), mat_mul(mp._min_rotation(mp._unit(mp._sub(knee0, hip)),
                                                              mp._unit(mp._sub(knee, hip))), th_rot))
            out[f][ca] = (knee, mat_mul(mp._min_rotation(mp._unit(mp._sub(ankle0, knee0)),
                                                         mp._unit(mp._sub(ankle, knee))), ca_rot))
            out[f][ft] = (ankle, ft_rot)
            if ball and ball in frames[f]:             # the toes ride the foot, whose rotation is kept
                out[f][ball] = (mp._add(frames[f][ball][0], mp._sub(ankle, ankle0)), frames[f][ball][1])
    return out, short


def _summary(meas):
    worst = min(meas, key=lambda f: meas[f][0])
    return {'min_cm': round(meas[worst][0], 4), 'frame': worst, 'pair': meas[worst][1],
            'overlap_frames': sum(1 for m in meas.values() if m[0] < -TOL_CM)}


def stance_widen(frames, labels, source_frames, landmarks, roles, parents, profile, iters=ITERS):
    """(frames, record): the bake's frames {frame: {bone: (pos, rot)}} with each foot set sideways by the least that
    keeps the lower legs apart (module doc), and the record: 'applied', 'radii_cm', 'contacts', 'before' / 'after'
    (worst clearance, its frame and pair, overlap frames), 'offset_cm' per side (largest, and per contact), 'unreachable'
    per side, 'frames_changed', 'iterations', 'planned_ankles' {side: {'bone', 'frames': {frame: xyz}}} and
    'rotations' {bone: {frame:
    [w, x, y, z]}} (parent-local keys of thigh, calf and foot on the changed frames). Not applied (no fitted lower legs
    in the profile, no labelled contact, or legs already clear): the frames as given and the reason."""
    frames = {int(f): fr for f, fr in frames.items()}
    empty = {'applied': False, 'frames_changed': [], 'rotations': {}, 'planned_ankles': {}}
    radii = leg_radii(profile)
    if radii is None:
        return frames, dict(empty, reason='the profile has no fitted calf skin capsules (colliders.fitted)')
    spans = contact_spans(labels, source_frames)
    if not any(spans.values()):
        return frames, dict(empty, reason='no labelled contact lies in the take: nothing to hold the feet to')
    keys = sorted(frames)
    lms = {s: mp.foot_local_landmarks(frames, landmarks[s]) for s in SIDES}
    bones = {s: mp.leg_bones(roles, parents, s) for s in SIDES}
    lengths = {s: mp._bone_lengths(frames, bones[s])[0] for s in SIDES}
    hinge = {s: knee_hinge(frames, bones[s]) for s in SIDES}
    forward = {s: {f: mat_vec(frames[f][bones[s]['foot']][1],
                              mp._sub(mp._point(lms[s]['ball'], f), mp._point(lms[s]['heel'], f))) for f in keys}
               for s in SIDES}
    total = {s: {f: [0.0, 0.0] for f in keys} for s in SIDES}
    cur, short, done = frames, {s: {} for s in SIDES}, 0
    before = meas = {f: clearance(frames[f], roles, lms, f, radii) for f in keys}
    # which side of the other each leg is on, from the bake, kept through every pass: re-read per pass, a pair
    # pushed past each other would flip and be pushed back
    apart = {f: _apart(before[f], frames[f], roles) for f in keys}
    for done in range(iters + 1):
        need = {f: max(0.0, -meas[f][0]) for f in keys}
        if done == iters or max(need.values()) <= TOL_CM / 10.0:
            break
        for s, sign in (('l', 1.0), ('r', -1.0)):
            raw = {}
            for f in keys:
                if need[f] > 0.0:
                    u, k = _lateral(cur[f], roles), sign * apart[f] * need[f] / 2.0
                    raw[f] = [u[0] * k, u[1] * k]
                else:
                    raw[f] = [0.0, 0.0]
            inc = _shape(raw, spans[s], keys)
            for f in keys:
                total[s][f] = [total[s][f][0] + inc[f][0], total[s][f][1] + inc[f][1]]
        cur, short = _apply(frames, total, bones, lengths, keys, roles, hinge, forward)
        meas = {f: clearance(cur[f], roles, lms, f, radii) for f in keys}
    changed = [f for f in keys if any(total[s][f] != [0.0, 0.0] for s in SIDES)]
    rec = {'applied': bool(changed), 'radii_cm': {s: list(r) for s, r in radii.items()}, 'contacts': spans,
           'roles': {k: roles.get(k) for s in SIDES for k in ('thigh_' + s, 'calf_' + s, 'foot_' + s, 'ball_' + s)},
           'before': _summary(before), 'after': _summary(meas), 'iterations': done, 'frames_changed': changed,
           'offset_cm': {s: {'max': round(max(_n2(v) for v in total[s].values()), 4),
                             'contacts': [round(_n2(total[s][a]), 4) for a, _ in spans[s]]} for s in SIDES},
           'unreachable': {s: {'frames': len(short[s]), 'worst_cm': round(max(short[s].values(), default=0.0), 4)}
                           for s in SIDES},
           'planned_ankles': {}, 'rotations': {}}
    if not changed:
        return frames, dict(rec, reason='the lower legs are already clear on every frame')
    for s in SIDES:
        b = bones[s]
        moved = [f for f in changed if total[s][f] != [0.0, 0.0]]
        rec['planned_ankles'][s] = {'bone': b['foot'], 'frames': {f: list(cur[f][b['foot']][0]) for f in moved}}
        loc = mp.local_rotations({f: cur[f] for f in moved}, frames, b)
        for up, bone in ((b['parent'], b['thigh']), (b['thigh'], b['calf']), (b['calf'], b['foot'])):
            for f in moved:
                old = quat_from_matrix([list(r) for r in mat_mul(transpose(frames[f][up][1]), frames[f][bone][1])])
                rec['rotations'].setdefault(bone, {})[f] = mp._quat(loc[bone][f], old)
    return cur, rec


def merge_keys(stance, pivot):
    """The rotation keys to write: the stance's, with the pivot's wherever it wrote the same bone and frame (the
    pivot solved those frames from the widened legs)."""
    out = {b: dict(by) for b, by in (stance or {}).items()}
    for b, by in (pivot or {}).items():
        out.setdefault(b, {}).update(by)
    return out


def bake_clearance(after, rec, landmarks):
    """The lower legs' worst clearance on the written bake (_summary of every frame): the pivot re-plants the feet
    after the stance and can move an ankle back in (a heel pinned while the foot turns, a clamped reach), so the
    planned clearance is not the shipped one."""
    after = {int(f): fr for f, fr in after.items()}
    roles, radii = rec['roles'], {s: tuple(r) for s, r in rec['radii_cm'].items()}
    lms = {s: mp.foot_local_landmarks(after, landmarks[s]) for s in SIDES}
    return _summary({f: clearance(fr, roles, lms, f, radii) for f, fr in after.items()})


def stance_hold(after, rec, skip=None):
    """{'worst_cm', 'frame', 'frames'}: the written bake's ankles against the planned ones, over the changed frames
    the pivot did not re-solve afterwards (skip: {side: frames})."""
    after = {int(f): fr for f, fr in after.items()}
    worst, at, n = 0.0, None, 0
    for s, plan in (rec.get('planned_ankles') or {}).items():
        gone = set((skip or {}).get(s) or ())
        for f, want in plan['frames'].items():
            if int(f) in gone:
                continue
            d = mp._norm(mp._sub(after[int(f)][plan['bone']][0], want))
            n += 1
            if d > worst:
                worst, at = d, int(f)
    return {'worst_cm': worst, 'frame': at, 'frames': n}
