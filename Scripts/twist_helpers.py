"""Twist helpers: the bones that hang from an arm bone along its length, off the arm chain, so the skin near the
joint can turn less than the bone does about its own length (an upper arm's twist bone under the shoulder cap).

Why (07_01 walk, ParagonPhase, frame 35: the shoulder cap turned too far, too fast). Nothing in the retarget
writes a twist helper: the IK retargeter starts every frame from the retarget pose and carries a bone outside its
chains at that local (FKChainsOp.cpp:893-907, 929-964; IKRetargetProcessor.cpp:1377-1381), and the arm stages write
clavicle to hand only. So the helper turns with its upper arm by the arm's whole axial roll. Phase's shoulder cap is
weighted 45% clavicle, 43% upperarm_twist_01_r, 7% upper arm: replayed on her mesh, the cap turned about the arm at
142 deg/s at frame 33 (the performer's humerus 259, hers 306) and reversed at frame 36. How much of the roll a helper
keeps is read from the character's own clips at intake (fit_helper), never a constant chosen here; where the clips
cannot say, the helper gets no key and rides as before.

Discovery (candidates). For each side, the twist parents of TWIST_PARENT_ROLES (upper arm, axis toward the forearm;
forearm, axis toward the hand), searched only where that next chain bone hangs directly from the parent (an arm
with a bone between them is not searched: skipped_arms names it). A candidate is a bone below the parent, off the arm
chain, whose every bone from the parent down to it (itself included) lies along the parent on the reference pose:
its position in the parent's frame within ALONG_DEG of the long axis and between the parent's joint and the next
chain bone (0 <= along <= the bone's length), or within AT_JOINT_CM of the parent's joint (where a direction means
nothing). No name is matched. A candidate that carries, at or below it, a bone the profile hangs a part on (a chain,
collider, cloth or flap, a held prop: ATTACH_KEYS) is declined (DECLINE_HOSTS): keying it would move that part too.

The fit (fit_helper), per candidate, over the character's own clips as the sampler recorded them
(hero_intake_twist.py). A clip counts only if it was loaded on the mesh's skeleton, is not additive (its base is
recorded), the evaluated pose has every bone involved, and BOTH the helper and its parent have an authored track in
it: a helper with no track evaluates to its reference pose, which is not evidence of anything (UE resets to the
reference before evaluating, AnimPose.cpp). Per sample: x, the parent's signed axial roll off its reference local about
its long axis; y, the helper's signed twist about that axis relative to the parent, through any bones between them,
off its bind; samples where the parent's swing off the axis is past COND_MAX_SWING_DEG are dropped (the twist is
ill-conditioned there). Within each clip x and y are unwrapped; a clip whose roll spans more than
MAX_ROLL_RANGE_DEG, starts within COND_SEAM_DEG of the half-turn cut, or closes its loop with a net turn of half a
turn or more is ambiguous and set aside. A clip whose roll spans FIT_CLIP_MIN_ROLL_DEG is excited; the line is fit on
excited clips only, on each clip's samples minus that clip's means (two still clips at different poses say nothing).
Declined, with the reason recorded:
  no_evidence     fewer than FIT_MIN_CLIPS clips with both tracks
  little_roll     fewer than FIT_MIN_CLIPS excited clips, or the pooled roll (5th-95th) under FIT_MIN_ROLL_DEG
  not_twist       the helper swings off the axis by more than FIT_MAX_SWING_DEG (95th percentile): a corrective
  offset          the helper sits more than FIT_MAX_INTERCEPT_DEG off its bind at zero roll
  rides           the helper does not turn within clips (under FIT_FLAT_DEG): it rides its parent, no key needed
  thin            after trimming (FIT_TRIM_MAD), fewer than FIT_MIN_SAMPLES samples or FIT_MIN_CLIPS excited clips
  weak            |r| under FIT_MIN_R
  driver_undetermined  the parent's roll does not explain the helper better, by FIT_DRIVER_MARGIN in |r| (within-clip,
                  on the kept samples), than every other arm bone's: the clavicle's roll, the upper arm's roll (for a
                  forearm helper), the forearm's twist (for an upper-arm helper), the hand's twist, each off its own
                  reference
  unstable        the slopes of two halves of the excited clips (alternating by roll coverage, then path) differ by
                  more than FIT_HOLDOUT_TOL
  retain_out_of_range  1 + slope outside [0, 1] by more than FIT_RETAIN_TOL
retain = 1 + slope. Which helpers are keyed (KEYED_PARENT_ROLES): fitted ones under an upper arm. A forearm's helpers
are fitted and recorded, not keyed: the hand is the source's own on the retarget's hand chain, a different rule
nothing here has measured a need for.

The rule (helper_plan), per keyed helper: in the parent's frame its rotation is T(a, (retain - 1) * theta) * bind
(a: the parent's long axis; theta: the parent's local twist off its reference local about a, unwrapped over the take;
bind: its reference rotation relative to the parent). Its local is inverse(the bones between, as the bake plays them,
or as already solved when they are keyed helpers) * that. retain 1 is the helper riding; 0 holds its roll against the
parent's parent. Not keyed, with the reason recorded (helper_plan's 'refused'): a take whose theta starts within
COND_SEAM_DEG of the cut, spans more than MAX_ROLL_RANGE_DEG, passes the swing conditioning bound, or returns to its
first pose with a net half turn or more (a loop the helper would not close).
"""
import math

import acclaim

KEYED_PARENT_ROLES = ('upperarm_',)
# (twist parent role, the chain bone whose reference translation is its long axis)
TWIST_PARENT_ROLES = (('upperarm_', 'lowerarm_'), ('lowerarm_', 'hand_'))
ARM_ROLES = ('clavicle_', 'upperarm_', 'lowerarm_', 'hand_')
ATTACH_KEYS = ('chains', 'chains_unclassified', 'colliders', 'secondary', 'single_bone_flaps', 'held_props',
               'overrides')
ALONG_DEG = 20.0
AT_JOINT_CM = 0.5
COND_MAX_SWING_DEG = 150.0
COND_SEAM_DEG = 150.0       # |theta| at a clip's or take's first sample past this: its winding is ambiguous
MAX_ROLL_RANGE_DEG = 270.0
LOOP_CLOSE_DEG = 2.0        # a clip or take whose last parent pose is within this of its first is a loop
FIT_MIN_CLIPS = 3
FIT_MIN_SAMPLES = 40
FIT_CLIP_MIN_ROLL_DEG = 10.0
FIT_MIN_ROLL_DEG = 20.0
FIT_MIN_R = 0.8
FIT_FLAT_DEG = 1.0
FIT_MAX_SWING_DEG = 4.0
FIT_MAX_INTERCEPT_DEG = 5.0
FIT_RETAIN_TOL = 0.1
FIT_TRIM_MAD = 3.0
FIT_TRIM_MIN_DEG = 0.5
FIT_DRIVER_MARGIN = 0.1
FIT_HOLDOUT_TOL = 0.15
RELATION_RETAIN_TOL = 0.05  # a re-intake moving a fitted retain by more than this changes the relation (hero_intake)
DECLINE_EVIDENCE = 'no_evidence'
DECLINE_ROLL = 'little_roll'
DECLINE_SWING = 'not_twist'
DECLINE_INTERCEPT = 'offset'
DECLINE_RIDES = 'rides'
DECLINE_THIN = 'thin'
DECLINE_WEAK = 'weak'
DECLINE_DRIVER = 'driver_undetermined'
DECLINE_UNSTABLE = 'unstable'
DECLINE_RANGE = 'retain_out_of_range'
DECLINE_HOSTS = 'hosts'
I3 = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]


def _m(r):
    return [list(x) for x in r]


def _unit(v):
    n = math.sqrt(sum(c * c for c in v))
    return [c / n for c in v]


def _axis_angle(axis, rad):
    a = _unit(axis)
    h = rad / 2.0
    s = math.sin(h)
    return acclaim.matrix_from_quat([math.cos(h), a[0] * s, a[1] * s, a[2] * s])


def twist_rad(rot, axis):
    """The twist (rad, in (-pi, pi]) of a 3x3 rotation about a unit axis (swing-twist split, twist first)."""
    q = acclaim.quat_from_matrix(_m(rot))
    a = 2.0 * math.atan2(sum(q[i + 1] * axis[i] for i in range(3)), q[0])
    while a > math.pi:
        a -= 2.0 * math.pi
    while a <= -math.pi:
        a += 2.0 * math.pi
    return a


def swing_deg(rot, axis):
    """The swing part (deg) of a 3x3 rotation off a unit axis: the angle the axis itself is turned by. Near 180 the
    twist is ill-conditioned (both atan2 terms vanish)."""
    v = acclaim.mat_vec(_m(rot), axis)
    return math.degrees(math.acos(max(-1.0, min(1.0, sum(v[i] * axis[i] for i in range(3))))))


def unwrap(angles):
    """A sequence of angles (rad) made continuous: each within half a turn of the one before."""
    out = []
    for a in angles:
        if out:
            while a - out[-1] > math.pi:
                a -= 2.0 * math.pi
            while a - out[-1] < -math.pi:
                a += 2.0 * math.pi
        out.append(a)
    return out


def _angle_deg(r):
    return acclaim.rot_angle_deg(r)


def winding_problem(theta, first_rot, last_rot):
    """Why an unwrapped roll series (rad) cannot be trusted, or None: it starts within COND_SEAM_DEG of the cut, spans
    more than MAX_ROLL_RANGE_DEG, or returns to its first pose (first_rot / last_rot, 3x3, within LOOP_CLOSE_DEG) with
    a net turn of half a turn or more."""
    if not theta:
        return None
    if abs(math.degrees(theta[0])) > COND_SEAM_DEG:
        return 'starts %.1f deg from the reference, near the half-turn cut' % math.degrees(theta[0])
    span = math.degrees(max(theta) - min(theta))
    if span > MAX_ROLL_RANGE_DEG:
        return 'rolls over %.1f deg' % span
    net = math.degrees(theta[-1] - theta[0])
    if (first_rot is not None and last_rot is not None and abs(net) >= 180.0 and
            _angle_deg(acclaim.mat_mul(_m(last_rot), acclaim.transpose(_m(first_rot)))) < LOOP_CLOSE_DEG):
        return 'returns to its first pose after a net %.1f deg roll (a loop the helper would not close)' % net
    return None


# --- the skeleton: which bones are twist helpers ------------------------------------------------------------------

def _chain(start, end, parents):
    out, b = [], end
    while b is not None and b != start:
        out.append(b)
        b = parents.get(b)
    return [start] + out[::-1] if b == start else []


def arm_chain(roles, parents):
    """Clavicle to hand, both sides, and every arm role named even where the chain is incomplete."""
    out = {roles[r + s] for r in ARM_ROLES for s in 'lr' if roles.get(r + s)}
    for s in 'lr':
        if roles.get('clavicle_' + s) and roles.get('hand_' + s):
            out |= set(_chain(roles['clavicle_' + s], roles['hand_' + s], parents))
    return out


def _below(bone, parents, stop):
    """bone's descendants that reach it without passing a bone of `stop`."""
    out = []
    for b in parents:
        p = parents.get(b)
        while p is not None and p != bone and p not in stop:
            p = parents.get(p)
        if p == bone and b not in stop:
            out.append(b)
    return sorted(out)


def descendants(bone, parents):
    out = {bone}
    grew = True
    while grew:
        grew = False
        for b, p in parents.items():
            if p in out and b not in out:
                out.add(b)
                grew = True
    return out


def pool(roles, parents):
    """{twist parent: [bones hanging from it off the arm chain]} for every arm bone of TWIST_PARENT_ROLES."""
    chain = arm_chain(roles, parents)
    out = {}
    for s in 'lr':
        for pr, _ in TWIST_PARENT_ROLES:
            p = roles.get(pr + s)
            if p and p in parents:
                got = _below(p, parents, chain)
                if got:
                    out[p] = got
    return out


def path_to(bone, parent, parents):
    """The bones from just below `parent` down to `bone`, top first."""
    out, b = [], bone
    while b != parent:
        out.append(b)
        b = parents[b]
    return out[::-1]


def _rel(bone, parent, parents, ref_local):
    """(translation, rotation) of bone in parent's frame on the reference pose."""
    t, r = [0.0, 0.0, 0.0], I3
    for b in path_to(bone, parent, parents):
        lt, lr = ref_local[b]
        d = acclaim.mat_vec(r, list(lt))
        t = [t[i] + d[i] for i in range(3)]
        r = acclaim.mat_mul(r, _m(lr))
    return t, r


def skipped_arms(roles, parents):
    """[(twist parent, next chain bone)] not searched: the next chain bone does not hang directly from the parent."""
    out = []
    for s in 'lr':
        for pr, nr in TWIST_PARENT_ROLES:
            p, nxt = roles.get(pr + s), roles.get(nr + s)
            if p and nxt and p in parents and nxt in parents and parents.get(nxt) != p:
                out.append((p, nxt))
    return out


def candidates(roles, parents, ref_local):
    """[{'bone', 'parent', 'axis_bone', 'path', 'side', 'along_cm'}]: each bone of pool() whose whole path from the
    parent lies along it (module docstring). ref_local: {bone: (t, 3x3)} the reference pose's locals."""
    out = []
    found = pool(roles, parents)
    for s in 'lr':
        for pr, nr in TWIST_PARENT_ROLES:
            p, nxt = roles.get(pr + s), roles.get(nr + s)
            if not (p and nxt and p in ref_local and nxt in ref_local) or parents.get(nxt) != p:
                continue
            seg = list(ref_local[nxt][0])
            length = math.sqrt(sum(c * c for c in seg))
            if length < 1e-6:
                continue
            a = [c / length for c in seg]

            def along(b):
                t, _ = _rel(b, p, parents, ref_local)
                d = math.sqrt(sum(c * c for c in t))
                x = sum(t[i] * a[i] for i in range(3))
                if d < AT_JOINT_CM:
                    return True, x
                return (0.0 <= x <= length and
                        math.degrees(math.acos(max(-1.0, min(1.0, x / d)))) <= ALONG_DEG), x
            for b in found.get(p, []):
                path = path_to(b, p, parents)
                if any(c not in ref_local for c in path):
                    continue
                checks = [along(c) for c in path]
                if all(ok for ok, _ in checks):
                    out.append({'bone': b, 'parent': p, 'axis_bone': nxt, 'path': path, 'side': s,
                                'along_cm': round(checks[-1][1], 3)})
    return out


def _strings(v, out):
    if isinstance(v, str):
        out.add(v)
    elif isinstance(v, dict):
        for k, x in v.items():
            out.add(k)
            _strings(x, out)
    elif isinstance(v, (list, tuple)):
        for x in v:
            _strings(x, out)
    return out


def hosted(bone, parents, doc):
    """The bones at or below `bone` that the profile hangs a part on (any name under ATTACH_KEYS), sorted."""
    named = set()
    for k in ATTACH_KEYS:
        _strings((doc or {}).get(k), named)
    return sorted(descendants(bone, parents) & named)


# --- the fit ------------------------------------------------------------------------------------------------------

def _pct(vals, p):
    v = sorted(vals)
    if not v:
        return 0.0
    i = (len(v) - 1) * p / 100.0
    lo, hi = int(math.floor(i)), int(math.ceil(i))
    return v[lo] + (v[hi] - v[lo]) * (i - lo)


def _line(xs, ys):
    n = len(xs)
    mx, my = sum(xs) / n, sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    sxy = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
    syy = sum((y - my) ** 2 for y in ys)
    slope = sxy / sxx if sxx > 0 else 0.0
    r = sxy / math.sqrt(sxx * syy) if sxx > 0 and syy > 0 else 0.0
    return slope, my - slope * mx, r


def robust_line(xs, ys):
    """(slope, intercept, r, kept indices): least squares, then refit without the points whose residual is beyond
    FIT_TRIM_MAD median absolute deviations (at least FIT_TRIM_MIN_DEG), twice at most."""
    idx = list(range(len(xs)))
    slope, icpt, r = _line(xs, ys)
    for _ in range(2):
        res = [ys[i] - (slope * xs[i] + icpt) for i in range(len(xs))]
        med = _pct(res, 50)
        mad = _pct([abs(e - med) for e in res], 50) * 1.4826
        cut = max(FIT_TRIM_MAD * mad, FIT_TRIM_MIN_DEG)
        keep = [i for i in range(len(xs)) if abs(res[i] - med) <= cut]
        if len(keep) < 3 or keep == idx:
            break
        idx = keep
        slope, icpt, r = _line([xs[i] for i in idx], [ys[i] for i in idx])
    return slope, icpt, r, idx


def _roll_series(frames, bone, rest, axis):
    """[rad] the bone's local twist off `rest` about `axis` (in its own frame) per frame."""
    return [twist_rad(acclaim.mat_mul(acclaim.transpose(rest), acclaim.matrix_from_quat(fr[bone])), axis)
            for fr in frames]


def _drivers(cand, roles, ref_local):
    """{name: (bone, axis in the bone's own frame)} of the competing drivers present: the clavicle's roll about the
    upper arm's direction, the forearm's twist about the hand's direction, the hand's twist about the forearm's axis."""
    s = cand['side']
    cl, ua, la, hd = (roles.get(r + s) for r in ARM_ROLES)
    out = {}
    if cl and ua and cl in ref_local and ua in ref_local and cl != cand['parent']:
        out['clavicle'] = (cl, _unit(list(ref_local[ua][0])))
    if ua and la and ua in ref_local and la in ref_local and ua != cand['parent']:
        out['upperarm'] = (ua, _unit(list(ref_local[la][0])))
    if la and hd and la in ref_local and hd in ref_local and la != cand['parent']:
        out['forearm'] = (la, _unit(list(ref_local[hd][0])))
    if la and hd and la in ref_local and hd in ref_local:
        fa = _unit(list(ref_local[hd][0]))
        out['hand'] = (hd, acclaim.mat_vec(acclaim.transpose(_m(ref_local[hd][1])), fa))
    return out


def _clip_skip(seq, skeleton, need, b, p):
    if seq.get('tracks') is None or seq.get('in_pose') is None:
        return 'no_track_record'
    if skeleton and seq.get('skeleton') != skeleton:
        return 'skeleton'
    if 'AAT_NONE' not in str(seq.get('additive')):
        return 'additive'
    if not seq['tracks'].get(b):
        return 'no_helper_track'
    if not seq['tracks'].get(p):
        return 'no_parent_track'
    if not all(seq['in_pose'].get(x) for x in need):
        return 'not_in_pose'
    return None


def _demeaned(clips, key):
    out = []
    for c in clips:
        m = sum(c[key]) / len(c[key])
        out += [v - m for v in c[key]]
    return out


def fit_helper(cand, sampled, parents, ref_local, roles):
    """One candidate's profile entry {'bone', 'parent', 'axis_bone', 'path', 'retain' (None when declined), 'fit',
    'declined' (when declined)}. sampled: hero_intake_twist.py's output; ref_local: {bone: (t, 3x3)}."""
    b, p = cand['bone'], cand['parent']
    a = _unit(list(ref_local[cand['axis_bone']][0]))
    rest = _m(ref_local[p][1])
    _, bind = _rel(b, p, parents, ref_local)
    path = cand['path']
    drivers = _drivers(cand, roles, ref_local)
    need = {p} | set(path) | {d for d, _ in drivers.values()}
    entry = {'bone': b, 'parent': p, 'axis_bone': cand['axis_bone'], 'path': path, 'retain': None}
    fit = {'clips_skipped': {}, 'ill_conditioned': 0, 'ambiguous_clips': [], 'additive_bases': [],
           'retarget_sources': []}
    entry['fit'] = fit

    def decline(word, text):
        entry['declined'] = '%s: %s' % (word, text)
        return entry
    clips = []
    for seq in sampled.get('sequences') or []:
        why = _clip_skip(seq, sampled.get('skeleton'), need, b, p)
        if why == 'additive':
            fit['additive_bases'].append([seq.get('path'), seq.get('ref_pose_type'), seq.get('ref_pose_seq')])
        if why:
            fit['clips_skipped'][why] = fit['clips_skipped'].get(why, 0) + 1
            continue
        src = seq.get('retarget_source')
        if src is not None and str(src) not in fit['retarget_sources']:
            fit['retarget_sources'].append(str(src))
        frames = [fr for fr in seq.get('frames') or [] if all(x in fr for x in need)]
        keep = []
        for fr in frames:
            loc = acclaim.mat_mul(acclaim.transpose(rest), acclaim.matrix_from_quat(fr[p]))
            if swing_deg(loc, a) > COND_MAX_SWING_DEG:
                fit['ill_conditioned'] += 1
                continue
            keep.append(fr)
        if len(keep) < 2:
            fit['clips_skipped']['too_few_samples'] = fit['clips_skipped'].get('too_few_samples', 0) + 1
            continue
        th = unwrap(_roll_series(keep, p, rest, a))
        why = winding_problem(th, acclaim.matrix_from_quat(keep[0][p]), acclaim.matrix_from_quat(keep[-1][p]))
        if why:
            fit['ambiguous_clips'].append([seq.get('path'), why])
            continue
        ys, sw = [], []
        for fr in keep:
            r = I3
            for c in path:
                r = acclaim.mat_mul(r, acclaim.matrix_from_quat(fr[c]))
            off = acclaim.mat_mul(r, acclaim.transpose(bind))           # the helper off its bind, parent's frame
            ys.append(twist_rad(off, a))
            sw.append(swing_deg(off, a))
        c = {'path': seq.get('path'), 'x': [math.degrees(v) for v in th], 'y': [math.degrees(v) for v in unwrap(ys)],
             'sw': sw, 'drv': {}}
        for name, (bone, ax) in drivers.items():
            c['drv'][name] = [math.degrees(v) for v in unwrap(_roll_series(keep, bone, _m(ref_local[bone][1]), ax))]
        c['roll'] = max(c['x']) - min(c['x'])
        clips.append(c)
    fit['clips_with_tracks'] = len(clips)
    if len(clips) < FIT_MIN_CLIPS:
        return decline(DECLINE_EVIDENCE, '%d clips key both %s and %s, under %d' % (len(clips), b, p, FIT_MIN_CLIPS))
    excited = sorted((c for c in clips if c['roll'] >= FIT_CLIP_MIN_ROLL_DEG), key=lambda c: (-c['roll'], c['path']))
    fit['clips_excited'] = len(excited)
    allx = [v for c in clips for v in c['x']]
    ally = [v for c in clips for v in c['y']]
    swing = _pct([v for c in clips for v in c['sw']], 95)
    fit.update(samples=len(allx), roll_range_deg=round(_pct(allx, 95) - _pct(allx, 5), 3),
               swing_p95_deg=round(swing, 3))
    if len(excited) < FIT_MIN_CLIPS:
        return decline(DECLINE_ROLL, '%d clips roll %s by %g deg or more within the clip, under %d' % (
            len(excited), p, FIT_CLIP_MIN_ROLL_DEG, FIT_MIN_CLIPS))
    # departure from the bind before anything else: a helper sitting off its bind is not a pure twist share
    if swing > FIT_MAX_SWING_DEG:
        return decline(DECLINE_SWING, 'the helper turns off the arm axis by %.1f deg (95th percentile), over %g' % (
            swing, FIT_MAX_SWING_DEG))
    xs, ys = _demeaned(excited, 'x'), _demeaned(excited, 'y')
    response = _pct([abs(v) for v in ys], 95)
    fit['helper_response_p95_deg'] = round(response, 3)
    if response < FIT_FLAT_DEG:
        icpt = _pct(ally, 50)
        fit['intercept_deg'] = round(icpt, 4)
        if abs(icpt) > FIT_MAX_INTERCEPT_DEG:
            return decline(DECLINE_INTERCEPT, 'the helper sits %.1f deg off its bind, over %g' % (
                icpt, FIT_MAX_INTERCEPT_DEG))
        return decline(DECLINE_RIDES, 'the helper turns under %g deg within clips: it rides %s, no key' % (
            FIT_FLAT_DEG, p))
    slope, _, r, kept = robust_line(xs, ys)
    clip_of = []
    for i, c in enumerate(excited):
        clip_of += [i] * len(c['x'])
    kept_clips = sorted({clip_of[i] for i in kept})
    kx_raw = [v for c in excited for v in c['x']]
    kx = [kx_raw[i] for i in kept]
    icpt = _pct([v - slope * x for c in excited for x, v in zip(c['x'], c['y'])], 50)
    res = [ys[i] - slope * xs[i] for i in kept]
    fit.update(slope=round(slope, 5), intercept_deg=round(icpt, 4), r=round(r, 5), kept=len(kept),
               kept_clips=len(kept_clips), kept_roll_range_deg=round(_pct(kx, 95) - _pct(kx, 5), 3),
               residual_rms_deg=round(math.sqrt(sum(e * e for e in res) / len(res)), 4), method='within_clip_line')
    if abs(icpt) > FIT_MAX_INTERCEPT_DEG:
        return decline(DECLINE_INTERCEPT, 'the line crosses zero roll %.1f deg off the bind, over %g' % (
            icpt, FIT_MAX_INTERCEPT_DEG))
    if len(kept) < FIT_MIN_SAMPLES or len(kept_clips) < FIT_MIN_CLIPS:
        return decline(DECLINE_THIN, 'after trimming %d samples in %d clips (need %d in %d)' % (
            len(kept), len(kept_clips), FIT_MIN_SAMPLES, FIT_MIN_CLIPS))
    if fit['kept_roll_range_deg'] < FIT_MIN_ROLL_DEG:
        return decline(DECLINE_ROLL, 'after trimming the roll covers %.1f deg, under %g' % (
            fit['kept_roll_range_deg'], FIT_MIN_ROLL_DEG))
    if abs(r) < FIT_MIN_R:
        return decline(DECLINE_WEAK, 'r %.3f, under %g' % (r, FIT_MIN_R))
    driver_r = {'parent': round(r, 5)}
    for name in drivers:
        dx = []
        for c in excited:
            m = sum(c['drv'][name]) / len(c['drv'][name])
            dx += [v - m for v in c['drv'][name]]
        driver_r[name] = round(_line([dx[i] for i in kept], [ys[i] for i in kept])[2], 5)
    fit['driver_r'] = driver_r
    rival = max([abs(v) for k, v in driver_r.items() if k != 'parent'] or [0.0])
    if abs(r) < rival + FIT_DRIVER_MARGIN:
        fit['driver'] = 'undetermined'
        return decline(DECLINE_DRIVER, "the parent's roll |r| %.3f does not beat the best other driver (%.3f) by %g" % (
            abs(r), rival, FIT_DRIVER_MARGIN))
    fit['driver'] = 'parent'
    folds = []
    for f in (0, 1):
        sel = [i for i in kept if clip_of[i] % 2 == f]
        folds.append(_line([xs[i] for i in sel], [ys[i] for i in sel])[0] if len(sel) >= 3 else None)
    fit['fold_slopes'] = [None if s is None else round(s, 5) for s in folds]
    if None in folds or abs(folds[0] - folds[1]) > FIT_HOLDOUT_TOL:
        return decline(DECLINE_UNSTABLE, 'the two halves of the clips give slopes %s, apart by more than %g' % (
            fit['fold_slopes'], FIT_HOLDOUT_TOL))
    retain = 1.0 + slope
    if retain < -FIT_RETAIN_TOL or retain > 1.0 + FIT_RETAIN_TOL:
        return decline(DECLINE_RANGE, 'retain %.3f' % retain)
    entry['retain'] = round(min(1.0, max(0.0, retain)), 4)
    return entry


def fit_all(sampled, roles, parents, doc=None):
    """The profile's twist_helpers from the sampler's output: every candidate along an arm, fitted or declined, in a
    stable order. doc: the profile being built (a candidate hosting one of its parts is declined)."""
    ref_local = {b: (v['t'], acclaim.matrix_from_quat(v['q'])) for b, v in (sampled.get('ref_local') or {}).items()}
    out = []
    for c in candidates(roles, parents, ref_local):
        parts = hosted(c['bone'], parents, doc)
        if parts:
            out.append({'bone': c['bone'], 'parent': c['parent'], 'axis_bone': c['axis_bone'], 'path': c['path'],
                        'retain': None, 'fit': {'hosts': parts},
                        'declined': '%s: the profile hangs %s at or below it' % (DECLINE_HOSTS, ', '.join(parts))})
            continue
        out.append(fit_helper(c, sampled, parents, ref_local, roles))
    return sorted(out, key=lambda e: e['bone'])


def relation(e):
    return (e.get('parent'), e.get('axis_bone'), tuple(e.get('path') or [e.get('bone')]))


def helper_changes(old, new):
    """[{'bone', 'was', 'now'}]: each helper the old profile has a retain for whose fitted relation the new one does
    not keep: no retain now, another parent, axis or path, or a retain moved by more than RELATION_RETAIN_TOL."""
    def fitted(doc):
        return {e['bone']: e for e in (doc or {}).get('twist_helpers') or [] if e.get('retain') is not None}
    allnew = {e['bone']: e for e in (new or {}).get('twist_helpers') or []}
    out = []
    for b, e in sorted(fitted(old).items()):
        n = allnew.get(b)
        was = {'parent': e.get('parent'), 'axis_bone': e.get('axis_bone'), 'path': e.get('path'),
               'retain': e['retain']}
        if n is None:
            out.append({'bone': b, 'was': was, 'now': 'not found by this intake'})
        elif n.get('retain') is None:
            out.append({'bone': b, 'was': was, 'now': n.get('declined') or 'no retain'})
        elif relation(n) != relation(e) or abs(n['retain'] - e['retain']) > RELATION_RETAIN_TOL:
            out.append({'bone': b, 'was': was, 'now': {'parent': n.get('parent'), 'axis_bone': n.get('axis_bone'),
                                                       'path': n.get('path'), 'retain': n['retain']}})
    return out


def lost_helpers(old, new):
    """The bones helper_changes names (kept for callers that want names only)."""
    return [c['bone'] for c in helper_changes(old, new)]


# --- the rule on a take -------------------------------------------------------------------------------------------

def keyed_entries(profile, roles):
    """The profile's fitted helpers the retarget keys: a retain, and a parent that is an arm bone of
    KEYED_PARENT_ROLES on either side."""
    keyed = {roles.get(r + s) for r in KEYED_PARENT_ROLES for s in 'lr'} - {None}
    return [e for e in (profile.get('twist_helpers') or [])
            if e.get('retain') is not None and e.get('parent') in keyed]


def _path_of(e, parents):
    return list(e.get('path') or path_to(e['bone'], e['parent'], parents))


def sample_bones(entries, parents):
    """The bones the rule reads on the bake: each helper's parent, that parent's parent, and every bone between the
    parent and the helper (an intermediate is read as the bake plays it, never assumed at its reference)."""
    out = set()
    for e in entries:
        out.add(e['parent'])
        if parents.get(e['parent']):
            out.add(parents[e['parent']])
        out |= set(_path_of(e, parents))
    return sorted(out)


def check_bones(entries, parents):
    """The bones the check samples: each helper and its twist parent (the check is in the parent's frame)."""
    return sorted({e['bone'] for e in entries} | {e['parent'] for e in entries})


def helper_plan(entries, parents, ref_local, locals_):
    """(plan {helper: {frame: [w, x, y, z] local}}, targets {helper: {frame: 3x3 in the twist parent's frame}},
    record {helper: {...}}). entries: keyed_entries; locals_: {bone: {frame: 3x3 local}} as the bake plays it, for
    every twist parent and every bone between a parent and its helper (sample_bones). A helper whose take fails
    winding_problem or the swing conditioning is not planned; its record says why ('refused')."""
    depth = {}
    for e in entries:
        depth[e['bone']] = len(_path_of(e, parents))
    entries = sorted(entries, key=lambda e: (depth[e['bone']], e['bone']))
    plan, targets, rec, solved = {}, {}, {}, {}
    for e in entries:
        b, p, retain = e['bone'], e['parent'], float(e['retain'])
        path = _path_of(e, parents)
        a = _unit(list(ref_local[e['axis_bone']][0]))
        rest = _m(ref_local[p][1])
        _, bind = _rel(b, p, parents, ref_local)
        keys = sorted(locals_[p], key=int)
        rows = [acclaim.mat_mul(acclaim.transpose(rest), _m(locals_[p][k])) for k in keys]
        theta = unwrap([twist_rad(r, a) for r in rows])
        cond = max([swing_deg(r, a) for r in rows] or [0.0])
        r0 = {'parent': p, 'retain': retain, 'path': path,
              'roll_range_deg': round(math.degrees(max(theta) - min(theta)), 4) if theta else 0.0,
              'parent_swing_max_deg': round(cond, 3)}
        why = winding_problem(theta, locals_[p][keys[0]] if keys else None, locals_[p][keys[-1]] if keys else None)
        if cond > COND_MAX_SWING_DEG:
            why = 'the parent swings %.1f deg off its axis (twist ill-conditioned past %g)' % (cond, COND_MAX_SWING_DEG)
        if why:
            rec[b] = dict(r0, refused=why)
            continue

        def rel(x, k):
            """x's rotation in p's frame at frame k: the bones between as played, solved helpers as solved."""
            if x == p:
                return I3
            if x in solved:
                return solved[x][k]
            return acclaim.mat_mul(rel(parents[x], k), _m(locals_[x][k]))

        solved[b], plan[b], targets[b] = {}, {}, {}
        turn, step, prev, snap = 0.0, 0.0, None, 0.0
        ref = _m(ref_local[b][1])
        for k, th in zip(keys, theta):
            want = acclaim.mat_mul(_axis_angle(a, (retain - 1.0) * th), bind)
            parent_rot = rel(parents[b], k)
            local = acclaim.mat_mul(acclaim.transpose(parent_rot), want)
            q = acclaim.quat_from_matrix(local)
            kept = acclaim.snap_identity(q)
            if kept is not q:           # the engine stores this key as the identity: plan, solve and land on that
                snap = max(snap, math.degrees(2.0 * math.atan2(math.sqrt(q[1] ** 2 + q[2] ** 2 + q[3] ** 2), abs(q[0]))))
                q = kept
                local = acclaim.matrix_from_quat(q)
                want = acclaim.mat_mul(parent_rot, local)
            solved[b][k] = targets[b][k] = want
            plan[b][k] = q
            turn = max(turn, _angle_deg(acclaim.mat_mul(local, acclaim.transpose(ref))))
            if prev is not None:
                step = max(step, _angle_deg(acclaim.mat_mul(local, acclaim.transpose(prev))))
            prev = local
        rec[b] = dict(r0, max_turn_deg=round(turn, 4), max_step_deg=round(step, 4), max_snap_deg=round(snap, 6))
    for b, by in plan.items():          # sign-continuous keys
        prev = None
        for k in sorted(by, key=int):
            q = by[k]
            if prev is not None and sum(x * y for x, y in zip(q, prev)) < 0:
                q = [-c for c in q]
                by[k] = q
            prev = q
    return plan, targets, rec


def landed_worst(targets, after, entries):
    """(deg, bone, frame): the largest angle between a helper's target rotation in its twist parent's frame and the
    one the re-sampled bake plays (after: {frame: {bone: (pos, 3x3)}} component space, with each helper and its twist
    parent), so a wrong bone between them shows; 180 where a bone is missing."""
    par = {e['bone']: e['parent'] for e in entries}
    worst = (0.0, None, None)
    for b, by in targets.items():
        for k, want in by.items():
            fr = after.get(k) or after.get(str(k)) or after.get(int(k)) or {}
            if b not in fr or par[b] not in fr:
                d = 180.0
            else:
                got = acclaim.mat_mul(acclaim.transpose(_m(fr[par[b]][1])), _m(fr[b][1]))
                d = _angle_deg(acclaim.mat_mul(got, acclaim.transpose(_m(want))))
            if d > worst[0]:
                worst = (d, b, k)
    return worst


def restore_keys(before, entries, parents, frames):
    """{helper: {frame: [w, x, y, z]}}: each helper's local as the bake played it before the write (before: {frame:
    {bone: (pos, 3x3)}} with each helper and its skeleton parent), to put back when the write fails its check."""
    out = {}
    for e in entries:
        b, sp = e['bone'], parents[e['bone']]
        out[b] = {}
        for k in frames:
            fr = before.get(k) or before.get(str(k)) or {}
            out[b][k] = acclaim.quat_from_matrix(acclaim.mat_mul(acclaim.transpose(_m(fr[sp][1])), _m(fr[b][1])))
    return out


# --- the report-only cap row --------------------------------------------------------------------------------------

CAP_MIN_WEIGHT = 0.2        # a vertex of the shoulder cap: at least this on the upper arm and its helpers,
CAP_RADIUS_CM = 14.0        # within this of the shoulder joint,
CAP_BELOW_CM = 6.0          # and not further than this below it (component Z, the reference pose)


def cap_bones(entries, roles, parents):
    """The bones a cap row reads from real samples: per keyed side the clavicle's parent, clavicle, upper arm,
    forearm, and every keyed helper with the bones between."""
    out = set()
    for e in entries:
        for s in 'lr':
            if roles.get('upperarm_' + s) == e['parent']:
                cl = roles.get('clavicle_' + s)
                out |= {x for x in (parents.get(cl), cl, e['parent'], roles.get('lowerarm_' + s)) if x}
        out |= {e['bone']} | set(_path_of(e, parents))
    return sorted(out)


def cap_rate(mesh, frames, parents, roles, side, dt=1.0 / 120.0):
    """The shoulder cap's turn about the upper arm, report-only: {'vertices', 'peak_deg_per_s', 'frame',
    'residual_mm_max'} or {'reason'}. mesh: an intake mesh ({'bones', 'parents' (indices), 'ref_cs', 'ref_local' as
    [x, y, z, qx, qy, qz, qw], 'sections': [{'pos', 'w'}]}); frames: {frame: {bone: (pos, 3x3)}} component space as
    sampled (a bone not sampled is its parent's times its reference local). Per frame step: the cap's rigid fit in the
    chest's frame (the clavicle's parent), its turn about the upper arm's axis over dt."""
    import numpy as np
    ua, la, cl = roles.get('upperarm_' + side), roles.get('lowerarm_' + side), roles.get('clavicle_' + side)
    if not (ua and la and cl) or ua not in mesh['bones']:
        return {'reason': 'no upper arm on this side of the mesh'}
    chest = parents.get(cl)
    names = mesh['bones']
    mpar = {b: (names[i] if i >= 0 else None) for b, i in zip(names, mesh['parents'])}

    def q2m(v):
        x, y, z, w = v[3:7]
        return np.array(acclaim.matrix_from_quat([w, x, y, z]), dtype=float)
    ref_cs = {names[i]: (np.array(v[:3], dtype=float), q2m(v)) for i, v in enumerate(mesh['ref_cs'])}
    ref_loc = {names[i]: (np.array(v[:3], dtype=float), q2m(v)) for i, v in enumerate(mesh['ref_local'])}
    pos, wts = [], []
    for sec in mesh['sections']:
        pos.extend(sec['pos'])
        wts.extend(sec['w'])
    pos = np.array(pos, dtype=float)
    arm = {ua} | {b for b in names if b in parents and parents.get(b) == ua and b not in (la,)}
    sh = ref_cs[ua][0]
    cap = [i for i, w in enumerate(wts) if sum(w.get(b, 0.0) for b in arm) >= CAP_MIN_WEIGHT
           and np.linalg.norm(pos[i] - sh) <= CAP_RADIUS_CM and (pos[i] - sh)[2] >= -CAP_BELOW_CM]
    if not cap:
        return {'reason': 'no vertex of the cap'}
    need = set()
    for i in cap:
        need |= set(wts[i])
    keys = sorted(frames, key=int)

    def pose(k):
        fr, out = frames[k], {}

        def get(b):
            if b in out:
                return out[b]
            if b in fr:
                out[b] = (np.array(fr[b][0], dtype=float), np.array(fr[b][1], dtype=float))
            elif mpar.get(b) is None:
                out[b] = ref_cs[b]
            else:
                pp, pr = get(mpar[b])
                lt, lr = ref_loc[b]
                out[b] = (pp + pr @ lt, pr @ lr)
            return out[b]
        for b in need | {chest, ua, la}:
            get(b)
        return out

    def skin(P):
        res = np.zeros((len(cap), 3))
        for j, i in enumerate(cap):
            for b, x in wts[i].items():
                rp, rr = ref_cs[b]
                cp, cr = P[b]
                res[j] += x * (cp + cr @ (rr.T @ (pos[i] - rp)))
        return res
    prev, best, resid = None, (0.0, None), 0.0
    for k in keys:
        P = pose(k)
        C, c = P[chest][1], P[chest][0]
        X = (skin(P) - c) @ C
        ax = C.T @ (P[la][0] - P[ua][0])
        ax = ax / np.linalg.norm(ax)
        if prev is not None:
            A, B = prev[0] - prev[0].mean(0), X - X.mean(0)
            U, _, Vt = np.linalg.svd(A.T @ B)
            D = np.diag([1.0, 1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
            R = Vt.T @ D @ U.T
            resid = max(resid, float(np.sqrt(((A @ R.T - B) ** 2).sum(1).mean())))
            ang = math.acos(max(-1.0, min(1.0, (np.trace(R) - 1) / 2)))
            if ang > 1e-9:
                v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2 * math.sin(ang)) * ang
                a = prev[1] + ax
                rate = math.degrees(float(v @ (a / np.linalg.norm(a)))) / dt
                if abs(rate) > abs(best[0]):
                    best = (rate, k)
        prev = (X, ax)
    return {'vertices': len(cap), 'peak_deg_per_s': round(best[0], 3), 'frame': best[1],
            'residual_mm_max': round(10.0 * resid, 3)}
