"""Score a mocap review capture's held weapons the way the round-25 notes read them: does the weapon's TIP slow down
and speed up again inside a swing, and how close does it come to the floor. Read-only; numpy only, and none of the
retarget's own code (the check does not share the writer's arithmetic).

    python Scripts/weapon_swing_score.py captures/mocap/<review dir>            # one capture
    python Scripts/weapon_swing_score.py <before dir> <after dir>              # side by side
    python Scripts/weapon_swing_score.py <dir> --json out.json

Per body and held prop (HeroProfiles/<hero>.json held_props: the tip is the capsule's far end, not the bone's origin):
  - the tip's speed per review frame (central differences) in three frames of reference: the screen (the review
    camera looks along +X and travels along Y at a constant velocity, mocap_review.tracking; the bodies' mean pelvis
    Y stands in for their roots), the chest (spine_03), and the world;
  - the half swings: between reversals of the tip's chest-relative velocity along its principal direction;
  - per half swing, its DIP: the deepest the tip's speed falls below the lower of its highest speeds before and
    after inside the half swing, as a share of that (0: one hump), at which frame, and whether the path turns there
    (the screen velocity's direction change over +-2 frames; a reversal turns ~180 deg, a hitch in timing does not);
  - the tip's lowest height and where, and the prop's lowest surface (capsule stations' radii);
  - JITTER (round 26: "the tip of the sword it jittering around in places"; "there is still some jitter coming
    through"), in the world and against the chest, the take's first and last EDGE frames left out (a filter's ends):
    the tip's motion above JITTER_HZ (each coordinate less its zero-phase Butterworth low-pass there) rms and largest,
    and the frames where it passes JITTER_FLAG_CM; the share of the tip velocity's power above JITTER_HZ; the tip's
    jerk (third differences) rms over its speed rms; the frames where its velocity turns back (> 90 deg from one frame
    to the next while it moves faster than REVERSE_MIN_CMS);
  - HEFT ("as though its way too light ... should feel heavier"): the weapon's turn against the chest, its angular
    acceleration (95th percentile) and the share of its angular velocity's power above JITTER_HZ; the tip's motion
    above JITTER_HZ split into the grip's travel and the turn about the grip (cm rms, chest frame); the wrist (hand
    against its forearm) share above JITTER_HZ.
  - FOLLOW (round 39: "should have more weighty follow through on the swings. not feel weightless like styrofoam"):
    against the chest, the arm's swing (the shoulder-to-hand direction's angle in its principal plane) and the
    weapon's (the grip-to-tip direction's angle in the same plane): how late the weapon swings after the arm (the
    lag of the cross-correlation of their angular velocities, sub-frame, in frames and ms), and at each reversal of
    the arm how much later the weapon turns back and how far past its own place at the arm's reversal it carries
    (deg): a weapon riding the hand reads 0 and 0, a heavy one late and past.
"""
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import dyn_hero  # noqa: E402  (the body -> hero profile map; no retarget code)

REPO = os.path.dirname(HERE)
PROFILES = os.path.join(REPO, 'HeroProfiles')
REVERSAL_DEG = 90.0      # a dip where the tip's path turns further than this over +-2 frames is a reversal, not a hitch
# Jitter and heft (round 26). JITTER_HZ: the band the eye reads as jitter at the review's 30 fps (the carried swings
# live under 3 Hz; on the round-15 captures the 07_01 walk's tips carry 0.4-1.1 % of their world velocity's power
# above 5 Hz, the 93_03 sword 6.4 %). JITTER_FLAG_CM: a frame whose tip sits this far off its own low-pass is listed
# (the passing round-15 walk sword reaches 1.8 cm at most, the 93_03 sword 18.6). EDGE: frames left out at each end.
JITTER_HZ = 5.0
JITTER_FLAG_CM = 3.0
# SWAY (round 26, the second walk bake: "smoother through space. there is still some jitter coming through"): what
# the eye follows on screen (the camera's travel taken out, its view axis X dropped) is mostly BELOW 5 Hz there. On the
# round-15 walk the tips move 2.75-3.55 cm rms in 2-5 Hz against 0.45-0.65 above 5 Hz, peaking at the footfalls (the
# pelvis's vertical acceleration peaks): the head bobbing at each step. SWAY_HZ: that band.
SWAY_HZ = (2.0, 5.0)
EDGE = 3
REVERSE_MIN_CMS = 20.0
# FOLLOW (round 39). FOLLOW_LP_HZ: the swing angles are read through a zero-phase low-pass here before their
# reversals are found (a reversal is the carried swing's, not a footfall's tremor); FOLLOW_MAX_LAG_S: the farthest a
# cross-correlation looks; FOLLOW_PAIR_S: a weapon reversal pairs with the arm's when it falls this far before it to
# FOLLOW_MAX_LAG_S after.
FOLLOW_LP_HZ = 4.0
FOLLOW_MAX_LAG_S = 0.35
FOLLOW_PAIR_S = 0.05
# a track swinging less than this (deg) has no lag to read; a weapon whose direction lies this close to the arm
# plane's normal (its in-plane share) has an ill-conditioned angle there
FOLLOW_MIN_SWING_DEG = 2.0
FOLLOW_MIN_INPLANE = 0.3


def q2m(q):
    x, y, z, w = np.asarray(q, dtype=float) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def central(x, fs):
    x = np.asarray(x, dtype=float)
    v = np.zeros_like(x)
    v[1:-1] = (x[2:] - x[:-2]) * fs / 2.0
    v[0], v[-1] = (x[1] - x[0]) * fs, (x[-1] - x[-2]) * fs
    return v


def dip(s, ok=None):
    """(depth, index) of the deepest fall below the lower of the highest values before and after; ok (a mask):
    the indices allowed to be the dip (a reversal, where the path turns back, is the swing's end, not a hitch)."""
    s = np.asarray(s, dtype=float)
    best = (0.0, None)
    for i in range(1, len(s) - 1):
        if ok is not None and not ok[i]:
            continue
        low = min(s[:i].max(), s[i + 1:].max())
        if low > 1e-9 and s[i] < low and 1.0 - s[i] / low > best[0]:
            best = (float(1.0 - s[i] / low), i)
    return best


def turn_deg(v, i, span=2):
    a, b = v[max(0, i - span)], v[min(len(v) - 1, i + span)]
    na, nb = np.linalg.norm(a), np.linalg.norm(b)
    if na < 1e-9 or nb < 1e-9:
        return None
    return float(np.degrees(np.arccos(np.clip(a @ b / na / nb, -1, 1))))


def butter_lp(x, fc, fs):
    """x ([n] or [n, d]) low-passed at fc, zero-phase: a 2nd-order Butterworth (bilinear, prewarped) forward and back
    over odd-reflection padding. Written here (numpy only), not borrowed from the retarget."""
    x = np.asarray(x, dtype=float)
    flat = x.ndim == 1
    x = x[:, None] if flat else x
    n = len(x)
    if n < 4:
        return x[:, 0].copy() if flat else x.copy()
    k = np.tan(np.pi * fc / fs)
    norm = 1.0 / (1.0 + np.sqrt(2.0) * k + k * k)
    b = np.array([k * k, 2 * k * k, k * k]) * norm
    a1, a2 = 2.0 * (k * k - 1.0) * norm, (1.0 - np.sqrt(2.0) * k + k * k) * norm
    pad = min(n - 1, int(np.ceil(3 * fs / fc)))
    y = np.vstack([2 * x[0] - x[pad:0:-1], x, 2 * x[-1] - x[-2:-pad - 2:-1]])
    for _ in range(2):
        out = np.empty_like(y)
        z1 = z2 = None
        for i, v in enumerate(y):
            if z1 is None:                       # the steady state on the first sample
                z2 = (b[2] - a2) * v
                z1 = (b[1] - a1) * v + z2
            o = b[0] * v + z1
            z1 = b[1] * v - a1 * o + z2
            z2 = b[2] * v - a2 * o
            out[i] = o
        y = out[::-1]
    y = y[pad:pad + n]
    return y[:, 0] if flat else y


def hf_share(v, fs, f0=JITTER_HZ):
    """The share of a velocity track's power ([n, d], mean removed, Hann-windowed) above f0."""
    v = np.asarray(v, dtype=float)
    v = v - v.mean(axis=0)
    spec = np.abs(np.fft.rfft(v * np.hanning(len(v))[:, None], axis=0)) ** 2
    f = np.fft.rfftfreq(len(v), 1.0 / fs)
    tot = spec.sum()
    return float(spec[f > f0].sum() / tot) if tot > 0 else 0.0


def ang_vel(R, fs):
    """[n, 3] angular velocity (deg/s) of a rotation track [n, 3, 3] (central differences, one-sided at the ends)."""
    n = len(R)
    w = np.zeros((n, 3))
    for k in range(n):
        lo, hi = max(0, k - 1), min(n - 1, k + 1)
        if hi == lo:
            continue
        d = R[hi] @ R[lo].T
        c = np.clip((np.trace(d) - 1) / 2, -1, 1)
        ang = np.arccos(c)
        if ang > 1e-9:
            ax = np.array([d[2, 1] - d[1, 2], d[0, 2] - d[2, 0], d[1, 0] - d[0, 1]]) / (2 * np.sin(ang))
            w[k] = ax * np.degrees(ang) * fs / (hi - lo)
    return w


def jitter(points, fs, edge=EDGE):
    """The jitter measures (above) of a point track [n, 3] (cm) at fs."""
    P = np.asarray(points, dtype=float)
    n = len(P)
    keep = slice(edge, n - edge) if n > 2 * edge + 4 else slice(0, n)
    hp = np.linalg.norm(P - butter_lp(P, JITTER_HZ, fs), axis=1)
    v = np.gradient(P, 1.0 / fs, axis=0)
    vm = np.linalg.norm(v, axis=1)
    j = np.zeros(n)
    if n >= 4:
        j[1:n - 2] = np.linalg.norm(np.diff(P, 3, axis=0), axis=1) * fs ** 3    # centred between k-1 .. k+2
    ks = np.arange(n)[keep]
    st = np.diff(P, axis=0) * fs                            # st[k]: the step k -> k+1
    sm = np.linalg.norm(st, axis=1)
    rev = [int(k) for k in ks if 0 < k < n - 1 and sm[k] > REVERSE_MIN_CMS and sm[k - 1] > REVERSE_MIN_CMS
           and st[k] @ st[k - 1] < 0]
    speed = float(np.sqrt((vm[keep] ** 2).mean()))
    return {'hp_rms_cm': round(float(np.sqrt((hp[keep] ** 2).mean())), 3),
            'hp_max_cm': round(float(hp[keep].max()), 3), 'hp_max_frame': int(ks[np.argmax(hp[keep])]),
            'hp_frames': [int(k) for k in ks if hp[k] > JITTER_FLAG_CM],
            'hf_share': round(hf_share(v[keep], fs), 4),
            'jerk_over_speed': round(float(np.sqrt((j[keep] ** 2).mean())) / speed, 2) if speed > 0 else 0.0,
            'reversals': rev, 'hp_cm': [round(float(x), 2) for x in hp]}


def fft_band(x, lo, hi, fs):
    """x ([n, d]) kept between lo and hi Hz (lo 0: the mean and the slope too): odd reflection about both ends (the
    track and its continuation join with no step and no kink), the spectrum cut sharply, cropped back."""
    x = np.asarray(x, dtype=float)
    n = len(x)
    if n < 4:
        return x.copy() if lo <= 0 else np.zeros_like(x)
    ext = np.vstack([2 * x[0] - x[n - 1:0:-1], x, 2 * x[-1] - x[-2::-1]])
    t = np.arange(len(ext))
    ramp = np.outer(t, (ext[-1] - ext[0]) / (len(ext) - 1)) + ext[0]
    X = np.fft.rfft(ext - ramp, axis=0)
    f = np.fft.rfftfreq(len(ext), 1.0 / fs)
    X[(f < lo) | (f > hi)] = 0.0
    y = np.fft.irfft(X, len(ext), axis=0)
    if lo <= 0:
        y = y + ramp
    return y[n - 1:2 * n - 1]


def sway(points, fs, edge=EDGE):
    """The SWAY measures (above) of a screen-space point track [n, 3] (cm): its motion in the SWAY_HZ band (the
    track's low-pass at the top less its low-pass at the bottom) rms, largest and the frames it peaks on; the
    unevenness of its speed, |speed - the speed of its own path below SWAY_HZ[0]|, rms and against that smooth speed's
    rms; and the motion above JITTER_HZ beside them."""
    P = np.asarray(points, dtype=float)
    n = len(P)
    keep = slice(edge, n - edge) if n > 2 * edge + 4 else slice(0, n)
    # a sharp band (a 2nd-order filter's skirt would count a 1 Hz carried swing in: 1.1 cm on a 20 cm circle)
    lo = fft_band(P, 0.0, SWAY_HZ[0], fs)
    b = np.linalg.norm(fft_band(P, SWAY_HZ[0], SWAY_HZ[1], fs), axis=1)
    sp = np.linalg.norm(np.gradient(P, 1.0 / fs, axis=0), axis=1)
    sp0 = np.linalg.norm(np.gradient(lo, 1.0 / fs, axis=0), axis=1)
    un = np.abs(sp - sp0)[keep]
    ks = np.arange(n)[keep]
    smooth = float(np.sqrt((sp0[keep] ** 2).mean()))
    hp = np.linalg.norm(P - butter_lp(P, JITTER_HZ, fs), axis=1)[keep]
    return {'band_rms_cm': round(float(np.sqrt((b[keep] ** 2).mean())), 3), 'band_max_cm': round(float(b[keep].max()), 3),
            'band_top_frames': sorted(int(k) for k in ks[np.argsort(-b[keep])[:6]]),
            'speed_uneven_cms': round(float(np.sqrt((un ** 2).mean())), 1),
            'speed_uneven_rel': round(float(np.sqrt((un ** 2).mean())) / smooth, 4) if smooth > 0 else 0.0,
            'above_rms_cm': round(float(np.sqrt((hp ** 2).mean())), 3)}


def heft(tip, grip, R, chest_p, chest_R, fs, hand_R=None, fore_R=None, edge=EDGE):
    """The heft measures (above): tip and grip [n, 3] component cm, R the prop's rotations [n, 3, 3], chest_p and
    chest_R the chest's; hand_R and fore_R (optional) the hand's and its forearm's for the wrist's share."""
    n = len(tip)
    keep = slice(edge, n - edge) if n > 2 * edge + 4 else slice(0, n)
    rel = np.einsum('kji,kj->ki', chest_R, tip - chest_p)
    g = np.einsum('kji,kj->ki', chest_R, grip - chest_p)
    turn = rel - g                                         # the tip about the grip, chest frame
    hp_g = np.linalg.norm(g - butter_lp(g, JITTER_HZ, fs), axis=1)[keep]
    hp_t = np.linalg.norm(turn - butter_lp(turn, JITTER_HZ, fs), axis=1)[keep]
    w = ang_vel(np.einsum('kji,kjl->kil', chest_R, R), fs)
    acc = np.linalg.norm(np.gradient(w, 1.0 / fs, axis=0), axis=1)[keep]
    out = {'turn_hp_cm': round(float(np.sqrt((hp_t ** 2).mean())), 3),
           'grip_hp_cm': round(float(np.sqrt((hp_g ** 2).mean())), 3),
           'turn_hf_share': round(hf_share(w[keep], fs), 4),
           'turn_rms_dps': round(float(np.sqrt((np.linalg.norm(w[keep], axis=1) ** 2).mean())), 1),
           'turn_accel_p95_dps2': round(float(np.percentile(acc, 95)), 0)}
    if hand_R is not None and fore_R is not None:
        ww = ang_vel(np.einsum('kji,kjl->kil', fore_R, hand_R), fs)
        out['wrist_hf_share'] = round(hf_share(ww[keep], fs), 4)
    return out


def plane_angle(d, ref=None):
    """(deg per frame, unwrapped; (mean, in-plane axis); the smallest share of a direction lying in the plane): unit
    directions d [n, 3] as an angle in their principal plane (about their mean direction, along the first principal
    axis of their spread); ref: another track's plane, so that a turn about the plane's normal reads the same sense
    on both tracks whatever way each one points."""
    d = d / np.linalg.norm(d, axis=1, keepdims=True)
    if ref is None:
        m = d.mean(axis=0)
        m = m / np.linalg.norm(m)
        x = d - np.outer(d @ m, m)
        e = np.linalg.svd(x, full_matrices=False)[2][0]
        e = e - (e @ m) * m
        ref = (m, e / np.linalg.norm(e))
    m, e = ref
    a, b = d @ e, d @ m
    return np.degrees(np.unwrap(np.arctan2(a, b))), ref, float(np.min(np.hypot(a, b)))


def xcorr_lag(a, b, max_lag):
    """(lag in frames, sub-frame, by which b trails a; the correlation there) of two tracks' mean-removed values."""
    a, b = np.asarray(a, float) - np.mean(a), np.asarray(b, float) - np.mean(b)
    c = {}
    for L in range(-max_lag, max_lag + 1):
        x, y = (a[:len(a) - L], b[L:]) if L >= 0 else (a[-L:], b[:len(b) + L])
        den = np.sqrt((x @ x) * (y @ y))
        c[L] = float(x @ y / den) if den > 0 else 0.0
    L = max(c, key=c.get)
    off = 0.0
    if -max_lag < L < max_lag:
        den = c[L - 1] - 2 * c[L] + c[L + 1]
        off = 0.5 * (c[L - 1] - c[L + 1]) / den if abs(den) > 1e-12 else 0.0
    return L + off, c[L]


def turnbacks(th):
    """[(frame, sub-frame; sense of the motion before, +1 or -1; angle there)] where th's velocity changes sign.
    Exact-zero samples carry no sense: a sign change is read between the nonzero samples either side of them (one
    reversal, + 0 -), and a touch of zero between two samples of one sense (+ 0 +) is none."""
    v = np.gradient(th)
    out = []
    last = None                                   # the index of the last nonzero sample
    for i in range(len(v)):
        if v[i] == 0:
            continue
        if last is not None and (v[last] > 0) != (v[i] > 0):
            t = last + (i - last) * v[last] / (v[last] - v[i])
            out.append((float(t), 1 if v[last] > 0 else -1, float(np.interp(t, np.arange(len(th)), th))))
        last = i
    return out


def follow(arm_dir, haft_dir, fs, edge=EDGE):
    """The FOLLOW measures (above): arm_dir, haft_dir [n, 3] the shoulder-to-hand and grip-to-tip directions in the
    chest frame. Both angles are read in the ARM's plane (one sense of turning for both; no sign is guessed from
    the data) and unwrapped. 'valid' is False, with no numbers, when either track barely moves or the weapon lies
    within FOLLOW_MIN_INPLANE of the plane's normal (its angle there is ill-conditioned). 'past_deg' is how far the
    weapon carries on after the arm turned back (a pure delay reads as carry too; 'weapon_swing_deg' against
    'arm_swing_deg' says whether it also swings wider); arm reversals with no weapon reversal within the window are
    counted, not dropped silently."""
    n = len(arm_dir)
    th_a, ref, _ = plane_angle(arm_dir)
    th_w, _, inplane = plane_angle(haft_dir, ref)
    keep = slice(edge, n - edge) if n > 2 * edge + 4 else slice(0, n)
    out = {'arm_swing_deg': round(float(np.ptp(th_a[keep])), 1),
           'weapon_swing_deg': round(float(np.ptp(th_w[keep])), 1), 'inplane_min': round(inplane, 3)}
    if (out['arm_swing_deg'] < FOLLOW_MIN_SWING_DEG or out['weapon_swing_deg'] < FOLLOW_MIN_SWING_DEG
            or inplane < FOLLOW_MIN_INPLANE):
        return dict(out, valid=False, lag_frames=None, lag_ms=None, corr=None, late_ms_mean=None,
                    past_deg_mean=None, past_deg_max=None, reversals=[], unmatched=0)
    lag, r = xcorr_lag(np.gradient(th_a[keep]), np.gradient(th_w[keep]), max(1, int(round(FOLLOW_MAX_LAG_S * fs))))
    sa, sw = butter_lp(th_a, FOLLOW_LP_HZ, fs), butter_lp(th_w, FOLLOW_LP_HZ, fs)
    ra, rw = turnbacks(sa), turnbacks(sw)
    rows, unmatched = [], 0
    for t, sense, _ in ra:
        if not edge <= t <= n - 1 - edge:
            continue
        near = [x for x in rw if x[1] == sense and -FOLLOW_PAIR_S * fs <= x[0] - t <= FOLLOW_MAX_LAG_S * fs]
        if not near:
            unmatched += 1
            continue
        x = min(near, key=lambda x: abs(x[0] - t))
        at = float(np.interp(t, np.arange(n), sw))
        rows.append({'frame': round(t, 2), 'late_ms': round((x[0] - t) / fs * 1000.0, 1),
                     'past_deg': round(sense * (x[2] - at), 2)})
    return dict(out, valid=True, lag_frames=round(float(lag), 2), lag_ms=round(float(lag) / fs * 1000.0, 1),
                corr=round(r, 3),
                late_ms_mean=round(float(np.mean([x['late_ms'] for x in rows])), 1) if rows else None,
                past_deg_mean=round(float(np.mean([x['past_deg'] for x in rows])), 2) if rows else None,
                past_deg_max=round(float(max(x['past_deg'] for x in rows)), 2) if rows else None,
                reversals=rows, unmatched=unmatched)


def body_profile(body, profiles_dir=PROFILES):
    """The hero profile of a review body: samples.json keys its bodies by their short name (dyn_hero.short_name,
    ParagonGrux -> Grux), mapped back through dyn_hero.check_unique_shorts; a body named by its full rig works too."""
    rig = dyn_hero.check_unique_shorts(profiles_dir).get(body, body)
    path = os.path.join(profiles_dir, rig + '.json')
    if not os.path.isfile(path):
        raise SystemExit('no hero profile for body %r (looked for %s)' % (body, path))
    with open(path, encoding='utf-8') as f:
        return json.load(f)


def body_bones(prof):
    """(chest, pelvis) of a profile: the top of its spine role (the chest frame the swing is read in) and its pelvis
    role (the bodies' mean pelvis Y stands in for the tracking camera's travel)."""
    roles = prof.get('roles') or {}
    spine = roles.get('spine') or []
    if not spine or not roles.get('pelvis'):
        raise SystemExit('the hero profile has no spine or pelvis role (hero_intake roles)')
    return spine[-1], roles['pelvis']


def held(prof):
    roles = prof.get('roles') or {}
    out = []
    for p in prof.get('held_props') or []:
        c = p.get('capsule')
        if not c:
            continue
        a, b = np.array(c['a_local']), np.array(c['b_local'])
        far = b if np.linalg.norm(b) >= np.linalg.norm(a) else a
        radii = c.get('radii_cm') or [c['radius_cm']] * 5
        hand = p.get('hand')
        side = next((s for s in 'lr' if hand and roles.get('hand_' + s) == hand), None)
        out.append({'bone': p['bone'], 'a': a, 'b': b, 'far': far, 'radii': np.array(radii, dtype=float),
                    'hand': hand, 'fore': roles.get('lowerarm_' + side) if side else None,
                    'upper': roles.get('upperarm_' + side) if side else None})
    return out


def score(capture, profiles_dir=PROFILES):
    path = capture if capture.endswith('.json') else os.path.join(capture, 'samples.json')
    with open(path) as f:
        d = json.load(f)
    fs = float(d['_run']['fps'])
    bodies = [b for b in d if not b.startswith('_') and isinstance(d[b], list)]
    profs = {b: body_profile(b, profiles_dir) for b in bodies}
    bones = {b: body_bones(profs[b]) for b in bodies}
    ys = np.array([[s['tm'][bones[b][1]][1] for s in d[b]] for b in bodies]).mean(axis=0)
    cam_vy = np.polyfit(np.arange(len(ys)), ys, 1)[0] * fs
    out = {'capture': capture, 'fps': fs, 'camera_vy_cm_s': round(float(cam_vy), 2), 'props': {}}
    for body in bodies:
        S = d[body]
        chest = bones[body][0]
        for p in held(profs[body]):
            if p['bone'] not in S[0]['tm']:
                continue
            n = len(S)
            P = np.array([s['tm'][p['bone']][:3] for s in S])
            R = [q2m(s['tm'][p['bone']][3:]) for s in S]
            C = [q2m(s['tm'][chest][3:]) for s in S]
            cp = np.array([s['tm'][chest][:3] for s in S])
            tip = np.array([P[k] + R[k] @ p['far'] for k in range(n)])
            v = central(tip, fs)
            vs = v.copy()
            vs[:, 1] -= cam_vy
            vs[:, 0] = 0.0
            rel = np.array([C[k].T @ (tip[k] - cp[k]) for k in range(n)])
            vr = central(rel, fs)
            speed = {'screen': np.linalg.norm(vs, axis=1), 'chest': np.linalg.norm(vr, axis=1),
                     'world': np.linalg.norm(v, axis=1)}
            axis = np.linalg.svd(vr, full_matrices=False)[2][0]
            pr = vr @ axis
            cuts = [0] + [i for i in range(1, n) if (pr[i - 1] > 0) != (pr[i] > 0)] + [n]
            halves = []
            for a, b in zip(cuts, cuts[1:]):
                if b - a < 3:
                    continue
                row = {'from': a, 'to': b - 1, 'whole': a > 0 and b < n}
                for name, sp in speed.items():
                    vel = {'screen': vs, 'chest': vr, 'world': v}[name]
                    ok = [(lambda t: t is not None and t < REVERSAL_DEG)(turn_deg(vel, i)) for i in range(a, b)]
                    dd, at = dip(sp[a:b], ok)
                    row[name] = {'dip': round(dd, 3), 'frame': None if at is None else a + at}
                    if at is not None:
                        row[name]['path_turn_deg'] = round(turn_deg(vel, a + at), 1)
                halves.append(row)
            st = np.linspace(0, 1, len(p['radii']))
            surf = [min((P[k] + R[k] @ (p['a'] + (p['b'] - p['a']) * t))[2] - r for t, r in zip(st, p['radii']))
                    for k in range(n)]
            Rs, Cs = np.array(R), np.array(C)
            scr = tip.copy()
            scr[:, 1] -= cam_vy * np.arange(n) / fs
            scr[:, 0] = 0.0
            wrist = {}
            if p['hand'] in S[0]['tm'] and p['fore'] in S[0]['tm']:
                wrist = {'hand_R': np.array([q2m(s['tm'][p['hand']][3:]) for s in S]),
                         'fore_R': np.array([q2m(s['tm'][p['fore']][3:]) for s in S])}
            fol = None
            if p['hand'] in S[0]['tm'] and p.get('upper') in S[0]['tm']:
                hand_p = np.array([s['tm'][p['hand']][:3] for s in S])
                sh_p = np.array([s['tm'][p['upper']][:3] for s in S])
                fol = follow(np.einsum('kji,kj->ki', Cs, hand_p - sh_p), np.einsum('kji,kj->ki', Cs, tip - P), fs)
            out['props']['%s %s' % (body, p['bone'])] = {
                'tip_z_min_cm': round(float(tip[:, 2].min()), 2), 'tip_z_min_frame': int(tip[:, 2].argmin()),
                'surface_min_cm': round(float(min(surf)), 2), 'surface_min_frame': int(np.argmin(surf)),
                'tip_z': [round(float(z), 2) for z in tip[:, 2]],
                'speed': {k: [round(float(x), 1) for x in v_] for k, v_ in speed.items()}, 'halves': halves,
                'jitter': {'world': jitter(tip, fs), 'chest': jitter(rel, fs)}, 'sway': sway(scr, fs),
                'heft': heft(tip, P, Rs, cp, Cs, fs, **wrist), 'follow': fol}
    return out


def report(res):
    lines = ['%s (%g fps, camera %.1f cm/s along Y)' % (res['capture'], res['fps'], res['camera_vy_cm_s'])]
    for name, r in res['props'].items():
        lines.append('  %s: tip lowest %.2f cm at frame %d, surface lowest %.2f cm at frame %d' % (
            name, r['tip_z_min_cm'], r['tip_z_min_frame'], r['surface_min_cm'], r['surface_min_frame']))
        for fr in ('world', 'chest'):
            j = r['jitter'][fr]
            lines.append('    jitter %-5s tip above %g Hz rms %.2f max %.2f cm (frame %d), share %.4f, jerk/speed %.0f, '
                         'reversals %s, frames over %g cm %s' % (
                             fr, JITTER_HZ, j['hp_rms_cm'], j['hp_max_cm'], j['hp_max_frame'], j['hf_share'],
                             j['jerk_over_speed'], j['reversals'], JITTER_FLAG_CM, j['hp_frames']))
        w = r['sway']
        lines.append('    sway screen tip %g-%g Hz rms %.2f max %.2f cm (frames %s), speed uneven %.1f cm/s (%.3f), above '
                     '%g Hz %.2f cm' % (SWAY_HZ[0], SWAY_HZ[1], w['band_rms_cm'], w['band_max_cm'], w['band_top_frames'],
                                       w['speed_uneven_cms'], w['speed_uneven_rel'], JITTER_HZ, w['above_rms_cm']))
        h = r['heft']
        lines.append('    heft: turn above %g Hz %.2f cm vs grip %.2f cm; turn share %.4f, rms %.0f deg/s, accel p95 '
                     '%.0f deg/s2; wrist share %s' % (JITTER_HZ, h['turn_hp_cm'], h['grip_hp_cm'], h['turn_hf_share'],
                                                      h['turn_rms_dps'], h['turn_accel_p95_dps2'],
                                                      h.get('wrist_hf_share')))
        f = r.get('follow')
        if f and not f['valid']:
            lines.append('    follow: not read (swing %.1f deg against the arm\'s %.1f, in-plane share %.2f)' % (
                f['weapon_swing_deg'], f['arm_swing_deg'], f['inplane_min']))
        elif f:
            lines.append('    follow: weapon %.2f frames (%.0f ms) behind the arm (r %.3f), swing %.1f deg against the '
                         'arm\'s %.1f; at the arm\'s reversals turns back %s ms later, carries on %s deg (max %s), '
                         '%d unmatched: %s' % (
                             f['lag_frames'], f['lag_ms'], f['corr'], f['weapon_swing_deg'], f['arm_swing_deg'],
                             f['late_ms_mean'], f['past_deg_mean'], f['past_deg_max'], f['unmatched'],
                             ' '.join('%.0f:%+.0fms/%+.1f' % (x['frame'], x['late_ms'], x['past_deg'])
                                      for x in f['reversals'])))
        for h in r['halves']:
            lines.append('    half swing %3d-%3d%s  dip screen %.3f@%s (path turns %s deg)  chest %.3f@%s  world %.3f@%s' % (
                h['from'], h['to'], '' if h['whole'] else ' (cut)', h['screen']['dip'], h['screen']['frame'],
                h['screen'].get('path_turn_deg'), h['chest']['dip'], h['chest']['frame'], h['world']['dip'],
                h['world']['frame']))
    return '\n'.join(lines)


def main(argv):
    out_json = None
    if '--json' in argv:
        i = argv.index('--json')
        out_json = argv[i + 1]
        argv = argv[:i] + argv[i + 2:]
    results = [score(c) for c in argv]
    for r in results:
        print(report(r))
    if len(results) == 2:
        print('before -> after, worst whole-half-swing dip (screen / chest), lowest tip and surface:')
        for name in results[0]['props']:
            if name not in results[1]['props']:
                continue
            row = []
            for r in results:
                pr = r['props'][name]
                hs = [h for h in pr['halves'] if h['whole']]
                row.append('%.3f / %.3f, tip %.2f, surface %.2f' % (
                    max((h['screen']['dip'] for h in hs), default=0.0), max((h['chest']['dip'] for h in hs), default=0.0),
                    pr['tip_z_min_cm'], pr['surface_min_cm']))
            lines = '  %s: %s  ->  %s' % (name, row[0], row[1])
            print(lines)
        # what the eye sees is the tip on SCREEN (round 26: a weapon held steady in space reads WORSE against the chest,
        # whose own motion it no longer copies, so the chest reading is not the summary's)
        print('before -> after, the tip on screen (sway %g-%g Hz rms / max cm, speed uneven cm/s, above %g Hz cm) and '
              'in the world (above %g Hz rms / max cm, jerk/speed):' % (SWAY_HZ[0], SWAY_HZ[1], JITTER_HZ, JITTER_HZ))
        for name in results[0]['props']:
            if name not in results[1]['props']:
                continue
            row = []
            for r in results:
                w, j = r['props'][name]['sway'], r['props'][name]['jitter']['world']
                row.append('%.2f / %.2f, %.1f, %.2f; %.2f / %.2f, %.0f' % (
                    w['band_rms_cm'], w['band_max_cm'], w['speed_uneven_cms'], w['above_rms_cm'], j['hp_rms_cm'],
                    j['hp_max_cm'], j['jerk_over_speed']))
            print('  %s: %s  ->  %s' % (name, row[0], row[1]))
        # round 39: the heavy weapons "weightless like styrofoam": how late, and how far past, the weapon swings
        print('before -> after, the follow (weapon behind the arm ms; at the reversals later ms, past deg mean / max):')
        for name in results[0]['props']:
            if name not in results[1]['props']:
                continue
            row = []
            for r in results:
                f = r['props'][name].get('follow')
                row.append('n/a' if not f or not f['valid'] else '%.0f; %s, %s / %s' % (
                    f['lag_ms'], f['late_ms_mean'], f['past_deg_mean'], f['past_deg_max']))
            print('  %s: %s  ->  %s' % (name, row[0], row[1]))
    if out_json:
        json.dump(results, open(out_json, 'w'), indent=1)


if __name__ == '__main__':
    main(sys.argv[1:])
