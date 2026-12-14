"""Host-side pose checks on a per-frame bone dump of a baked mocap clip.

No Unreal dependency. Two checks, run per limb on the baked result before a
person looks at renders:

1. Hinge past straight. For a three-bone limb (upper, lower, end: upper arm /
   forearm / hand, thigh / calf / foot) the flexion angle is computed from the
   bone positions each frame. The bend direction is taken from the body's own
   reference (the side the joint bends on across the clip's clearly bent
   frames, or a caller-supplied reference normal), so a joint that passes
   through straight and bends the wrong way reports a negative flexion in
   degrees, with its frames.
2. Angular speed and range outliers. For clavicle and upper arm relative to the
   chest bone, the peak angular speed and the range are compared with the same
   bone's own distribution over the clip (peak against the 95th percentile, a
   robust spike test on angular acceleration, the full range against the
   5th-95th percentile band). A short burst far above the rest of the swing is
   reported with its frames. When a source track for the same joint is
   supplied the peak speed and range are also reported as a ratio against it.

Dump format (what `load_dump` reads): a JSON object with `bones` (names),
`frames`, `play_length`, and `samples`, one object per frame mapping bone name to
11 numbers: world position xyz, world quaternion xyzw, local quaternion xyzw.
Positions and the first quaternion are in world (component-independent) space.

Entry point for a pipeline: `check_dump(dump, fs=None, ...)` or the lower-level
`check_pose(tracks, fs, ...)`. Both return the result dict; `format_report`
renders the one-line-per-finding text.
"""
import json
import math

import numpy as np

# --- thresholds -------------------------------------------------------------
# Tuned on four baked 120 fps clips (a 2.6 s walk and a Charleston, each on two
# humanoid heroes) from one review round, in which two faults were known: a
# forearm bending backward past straight on a back swing, and a shoulder
# rotating backward too far and too fast at the end of a back swing. The values
# are set from the signal distributions of those dumps, not fitted until only
# the two faults remained.
HINGE_REF_MIN_DEG = 20.0        # frames at least this bent define the body's bend side
HINGE_PAST_STRAIGHT_DEG = 5.0   # flexion below minus this is "bent the wrong way"
HINGE_MIN_FRAMES = 2            # consecutive frames needed to count as an event
# The arm stage's hinge rule floors the elbow's flexion at 0 (straight) on purpose, so an elbow resting AT straight is
# the rule's output, not a fault. Its own tolerance (the flexion under which it treats a carry as straight) is the
# slack here: only an elbow past straight by more than that is flagged. One copy of the number.
from mocap_retarget import ELBOW_HINGE_MIN_DEG as ELBOW_STRAIGHT_TOL_DEG  # noqa: E402
SPEED_PERCENTILE = 95.0         # the bone's own "typical fast" reference
BURST_SPEED_FACTOR = 1.6        # peak speed above this times the percentile is a burst
BURST_MIN_DEG_S = 250.0         # ...and above this absolute floor (ignores still bones)
BURST_MAX_FRAMES_S = 0.20       # a burst is shorter than this; longer runs are the swing itself
ACC_SPIKE_Z = 12.0              # robust z of angular acceleration for a spike
ACC_SPIKE_MIN_DEG_S2 = 40000.0  # ...and above this absolute floor
RANGE_TAIL_RATIO = 1.5          # full range over the 5th-95th percentile band
RANGE_TAIL_MIN_DEG = 20.0       # ...and the full range at least this large
SOURCE_RATIO_MAX = 2.0          # baked peak speed or range over the source's

# UE-mannequin style bone names. Any skeleton works by passing its own limbs.
DEFAULT_LIMBS = {
    'arm_l': {'bones': ('upperarm_l', 'lowerarm_l', 'hand_l'), 'hinge': 'elbow'},
    'arm_r': {'bones': ('upperarm_r', 'lowerarm_r', 'hand_r'), 'hinge': 'elbow'},
    'leg_l': {'bones': ('thigh_l', 'calf_l', 'foot_l'), 'hinge': 'knee'},
    'leg_r': {'bones': ('thigh_r', 'calf_r', 'foot_r'), 'hinge': 'knee'},
}
# limb name -> bones whose rotation relative to the chest is checked
DEFAULT_SHOULDER_JOINTS = {
    'arm_l': ('clavicle_l', 'upperarm_l'),
    'arm_r': ('clavicle_r', 'upperarm_r'),
}
DEFAULT_CHEST = 'spine_03'


# --- quaternion helpers (xyzw, arrays of shape (N, 4)) ----------------------
def _norm(q):
    return q / np.linalg.norm(q, axis=-1, keepdims=True)


def _conj(q):
    return q * np.array([-1.0, -1.0, -1.0, 1.0])


def _mul(a, b):
    ax, ay, az, aw = a[..., 0], a[..., 1], a[..., 2], a[..., 3]
    bx, by, bz, bw = b[..., 0], b[..., 1], b[..., 2], b[..., 3]
    return np.stack([aw * bx + ax * bw + ay * bz - az * by,
                     aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw,
                     aw * bw - ax * bx - ay * by - az * bz], axis=-1)


def _rotate(q, v):
    """Rotate vectors v (N, 3) by unit quaternions q (N, 4)."""
    u = q[..., :3]
    w = q[..., 3:4]
    t = 2.0 * np.cross(u, v)
    return v + w * t + np.cross(u, t)


def _angle(q):
    """Rotation angle in degrees of unit quaternions (stable for small angles)."""
    return np.degrees(2.0 * np.arctan2(np.linalg.norm(q[..., :3], axis=-1), np.abs(q[..., 3])))


def _mean_quat(q):
    """Chordal mean of a quaternion track (sign-aligned to the first frame)."""
    s = np.sign(np.sum(q * q[0], axis=-1))
    s[s == 0] = 1.0
    m = (q * s[:, None]).mean(axis=0)
    return m / np.linalg.norm(m)


def _runs(mask):
    """[(first, last)] index runs where mask is true."""
    out, start = [], None
    for i, m in enumerate(mask):
        if m and start is None:
            start = i
        elif not m and start is not None:
            out.append((start, i - 1))
            start = None
    if start is not None:
        out.append((start, len(mask) - 1))
    return out


# --- loading ----------------------------------------------------------------
def load_dump(path_or_dict):
    """Read a dump (path or already-parsed dict) into tracks: bone -> {'p': (N,3), 'q': (N,4)} world space."""
    d = json.load(open(path_or_dict)) if isinstance(path_or_dict, str) else path_or_dict
    tracks = {}
    for b in d['bones']:
        a = np.array([f[b] for f in d['samples'] if b in f], dtype=float)
        if len(a) == len(d['samples']):
            tracks[b] = {'p': a[:, 0:3], 'q': _norm(a[:, 3:7])}
    fs = None
    if d.get('play_length') and d.get('frames', 0) > 1:
        fs = (d['frames'] - 1) / d['play_length'] if d.get('frames') else None
    return tracks, fs


# --- check 1: hinge past straight -------------------------------------------
def hinge_flexion(tracks, bones, ref_normal=None):
    """Signed flexion in degrees per frame for the limb (upper, lower, end).

    Positive is the body's own bend side. Negative means the joint passed
    through straight and bent the other way. The bend normal (upper-to-lower
    cross lower-to-end) is expressed in the upper bone's frame when its
    rotation is in the dump, which makes it constant for a true hinge no matter
    how the limb swings. The bend side is the dominant axis of that normal over
    the frames at least HINGE_REF_MIN_DEG bent, signed by majority, unless
    `ref_normal` (a 3-vector in the same frame) is given.
    Returns (signed_deg, info) where info carries the reference used."""
    up, lo, en = bones
    a = tracks[lo]['p'] - tracks[up]['p']
    b = tracks[en]['p'] - tracks[lo]['p']
    n = np.cross(a, b)
    local = 'q' in tracks[up]
    if local:
        n = _rotate(_conj(tracks[up]['q']), n)
    dot = np.sum(a * b, axis=1)
    unsigned = np.degrees(np.arctan2(np.linalg.norm(n, axis=1), dot))
    info = {'frame': 'upper-bone' if local else 'world', 'ref_from': 'supplied'}
    if ref_normal is None:
        bent = unsigned >= HINGE_REF_MIN_DEG
        if not bent.any():
            return None, {'frame': info['frame'], 'ref_from': 'none: no frame is bent enough to define a side'}
        u = n[bent] / np.linalg.norm(n[bent], axis=1, keepdims=True)
        w, v = np.linalg.eigh(u.T @ u)
        axis = v[:, -1]
        if np.sum(u @ axis) < 0:
            axis = -axis
        ref_normal = axis
        info['ref_from'] = 'majority of %d bent frames' % int(bent.sum())
    ref = np.asarray(ref_normal, dtype=float)
    ref = ref / np.linalg.norm(ref)
    signed = np.degrees(np.arctan2(n @ ref, dot))
    info['ref_normal'] = [round(float(x), 4) for x in ref]
    return signed, info


def check_hinge(tracks, bones, fs, ref_normal=None, label='hinge'):
    signed, info = hinge_flexion(tracks, bones, ref_normal)
    if signed is None:
        return {'status': 'NA', 'min_deg': None, 'max_deg': None, 'events': [], 'ref': info}
    bad = signed < -HINGE_PAST_STRAIGHT_DEG
    events = []
    for s, e in _runs(bad):
        if e - s + 1 < HINGE_MIN_FRAMES:
            continue
        k = s + int(np.argmin(signed[s:e + 1]))
        events.append({'kind': 'past_straight', 'first': s, 'last': e, 'peak_frame': k,
                       'peak_deg': round(float(signed[k]), 2), 'seconds': round(float((e - s + 1) / fs), 3)})
    if label == 'elbow':
        # slightly hyperextended: past the hinge's limit by more than its tolerance, short of the past-straight event
        near = (signed >= -HINGE_PAST_STRAIGHT_DEG) & (signed < -ELBOW_STRAIGHT_TOL_DEG)
        taken = [(ev['first'] - 1, ev['last'] + 1) for ev in events]
        for s, e in _runs(near):
            # the straight stretch either side of a past-straight event is part of it, and a blip is not a hold
            if e - s + 1 < HINGE_MIN_FRAMES or any(s <= b and a <= e for a, b in taken):
                continue
            k = s + int(np.argmin(np.abs(signed[s:e + 1])))
            events.append({'kind': 'at_straight', 'first': s, 'last': e, 'peak_frame': k,
                           'peak_deg': round(float(signed[k]), 2), 'seconds': round(float((e - s + 1) / fs), 3)})
    events.sort(key=lambda e: e['first'])
    return {'status': 'FLAG' if events else 'PASS', 'min_deg': round(float(signed.min()), 2),
            'max_deg': round(float(signed.max()), 2), 'events': events, 'ref': info}


# --- check 2: angular speed and range ---------------------------------------
def _rel_track(tracks, bone, chest):
    return _norm(_mul(_conj(tracks[chest]['q']), tracks[bone]['q']))


def angular_speed(q_rel, fs):
    """Degrees per second between consecutive frames (length N-1)."""
    step = _mul(_conj(q_rel[:-1]), q_rel[1:])
    return _angle(_norm(step)) * fs


def joint_stats(q_rel, fs):
    sp = angular_speed(q_rel, fs)
    acc = np.diff(sp) * fs
    ext = _angle(_norm(_mul(_conj(_mean_quat(q_rel))[None, :], q_rel)))
    lo, hi = np.percentile(ext, [5.0, 95.0])
    return {'speed': sp, 'acc': acc, 'extent': ext,
            'peak_speed': float(sp.max()), 'p95_speed': float(np.percentile(sp, SPEED_PERCENTILE)),
            'range_full': float(ext.max() - ext.min()), 'range_band': float(hi - lo)}


def check_joint(q_rel, fs, source_q_rel=None, source_fs=None):
    """Outlier findings for one joint relative to the chest. Returns a dict."""
    st = joint_stats(q_rel, fs)
    sp, acc = st['speed'], st['acc']
    findings = []
    # burst: speed far above the bone's own typical fast, in a short run
    over = sp > max(BURST_SPEED_FACTOR * st['p95_speed'], BURST_MIN_DEG_S)
    max_len = max(1, int(round(BURST_MAX_FRAMES_S * fs)))
    for s, e in _runs(over):
        if e - s + 1 <= max_len:
            k = s + int(np.argmax(sp[s:e + 1]))
            findings.append({'kind': 'speed_burst', 'first': s, 'last': e + 1, 'peak_frame': k,
                             'peak_deg_s': round(float(sp[k]), 1),
                             'vs_p95': round(float(sp[k] / max(st['p95_speed'], 1e-9)), 2)})
    # spike: robust z of angular acceleration
    med = float(np.median(acc))
    mad = float(np.median(np.abs(acc - med))) * 1.4826
    if mad > 1e-9:
        z = np.abs(acc - med) / mad
        spk = (z > ACC_SPIKE_Z) & (np.abs(acc) > ACC_SPIKE_MIN_DEG_S2)
        for s, e in _runs(spk):
            k = s + int(np.argmax(np.abs(acc[s:e + 1])))
            findings.append({'kind': 'accel_spike', 'first': s + 1, 'last': e + 2, 'peak_frame': k + 1,
                             'peak_deg_s2': round(float(acc[k]), 0), 'z': round(float(z[k]), 1)})
    # range: a short excursion beyond the bulk of the swing
    if st['range_full'] >= RANGE_TAIL_MIN_DEG and st['range_full'] > RANGE_TAIL_RATIO * max(st['range_band'], 1e-9):
        findings.append({'kind': 'range_tail', 'range_deg': round(st['range_full'], 1),
                         'band_deg': round(st['range_band'], 1),
                         'ratio': round(st['range_full'] / max(st['range_band'], 1e-9), 2)})
    out = {'peak_speed_deg_s': round(st['peak_speed'], 1), 'p95_speed_deg_s': round(st['p95_speed'], 1),
           'range_deg': round(st['range_full'], 1), 'band_deg': round(st['range_band'], 1), 'findings': findings}
    if source_q_rel is not None:
        ss = joint_stats(source_q_rel, source_fs or fs)
        r_speed = st['peak_speed'] / max(ss['peak_speed'], 1e-9)
        r_range = st['range_full'] / max(ss['range_full'], 1e-9)
        out['source_ratio'] = {'peak_speed': round(r_speed, 2), 'range': round(r_range, 2),
                               'source_peak_deg_s': round(ss['peak_speed'], 1), 'source_range_deg': round(ss['range_full'], 1)}
        if r_speed > SOURCE_RATIO_MAX:
            findings.append({'kind': 'source_speed_ratio', 'ratio': round(r_speed, 2)})
        if r_range > SOURCE_RATIO_MAX and ss['range_full'] > 5.0:
            findings.append({'kind': 'source_range_ratio', 'ratio': round(r_range, 2)})
    return out


# --- report 3: the swing's reversals (round 12) -----------------------------
# A hitch at the end of a swing (07_01 walk, round 8 review: Aurora "a little hitch on the furthest back point", Grux
# "a bit of a double-hitch when swinging backwards"). Per reversal of the hand's swing (an extremum of its position,
# relative to the chest, along the path's principal axis), inside the half-way points to its neighbours:
#   pitch_crossings: the frames where the hand's angular velocity relative to the chest, about its dominant axis over
#     the clip (the swing's own pitch axis), changes sign. A clean reversal turns once; Aurora's shipped sword hand
#     turned at frames 121, 146 and 148 (a stall at zero between the last two), the source's hand once (138).
#   tip: for a held prop's point (caller-supplied), the speed of that point relative to the chest: the fastest before
#     the reversal's slowest frame, the slowest, and the mean deceleration between them; plus the most prominent
#     other speed minimum (prominence: the lower of its two neighbouring maxima less it), a stall inside the swing.
#     Grux's shipped axe tip went 417 cm/s at frame 131 to 25 cm/s at 139 (67 ms, 5871 cm/s2).
#   dwell_ms: for an elbow, the longest run of frames inside the reversal's window that the elbow holds within the
#     hinge rule's tolerance of straight (ELBOW_STRAIGHT_TOL_DEG): the elbow parked at its limit while the arm turns.
#     Aurora's shipped sword arm held within 0.5 deg of straight for 57 frames of the walk. The arm stage holds an
#     elbow there on purpose (the hinge's limit).
# Reported per reversal, never gated: no threshold is calibrated for it yet.
REVERSAL_GUARD_S = 0.25         # an extremum is the most extreme point within this of itself (a walk swings at ~1 Hz)


def _speed_minima(v):
    return [i for i in range(1, len(v) - 1) if v[i] <= v[i - 1] and v[i] < v[i + 1]]


def _swing(tracks, hand, chest):
    """(the hand's position relative to the chest, in its frame; its coordinate along the path's principal axis; that
    axis)."""
    rc = _conj(tracks[chest]['q'])
    h = _rotate(rc, tracks[hand]['p'] - tracks[chest]['p'])
    c = h - h.mean(axis=0)
    axis = np.linalg.svd(c, full_matrices=False)[2][0]
    return h, c @ axis, axis


def _extremes(x, fs, ends=False):
    """[(frame, window first, window last)] of each extremum of x, the most extreme point within REVERSAL_GUARD_S of
    itself, its window reaching half-way to its neighbours. ends: also one less than REVERSAL_GUARD_S from the take's
    first or last frame, so long as it turns there (x on one side of it on both neighbouring frames); else those are
    left out (an extreme there may be the take cut mid-swing, not a turn)."""
    n = len(x)
    g = max(1, int(round(REVERSAL_GUARD_S * fs)))

    def turns(k):
        return (x[k] >= x[k - 1] and x[k] >= x[k + 1] and x[k] > min(x[k - 1], x[k + 1])) or \
               (x[k] <= x[k - 1] and x[k] <= x[k + 1] and x[k] < max(x[k - 1], x[k + 1]))
    ext = [k for k in range(1, n - 1) if (x[k] == x[max(0, k - g):k + g + 1].max() or
                                         x[k] == x[max(0, k - g):k + g + 1].min())
           and ((g <= k < n - g) or (ends and turns(k)))]
    out = []
    for i, e in enumerate(ext):
        lo = (ext[i - 1] + e) // 2 if i else max(0, e - g)
        hi = (e + ext[i + 1]) // 2 if i + 1 < len(ext) else min(n - 1, e + g)
        out.append((e, lo, hi))
    return out


def swing_reversals(tracks, fs, hand, chest, tip=None, flex=None):
    """[{frame, pitch_crossings, tip?, dwell_ms?}] for each reversal of `hand`'s swing relative to `chest` (above).
    tip: (bone, point in that bone's frame) of a held prop, or None; flex: the elbow's signed flexion per frame (deg,
    hinge_flexion), or None."""
    rc = _conj(tracks[chest]['q'])
    n = len(tracks[hand]['p'])
    if n < 5:
        return []
    h, x, _ = _swing(tracks, hand, chest)
    rel = _norm(_mul(rc, tracks[hand]['q']))
    # angular velocity relative to the chest, in the chest's frame (central differences)
    step = _norm(_mul(rel[2:], _conj(rel[:-2])))
    step = step * np.where(step[:, 3:4] < 0, -1.0, 1.0)
    ang = 2.0 * np.arctan2(np.linalg.norm(step[:, :3], axis=1), step[:, 3])
    nv = np.linalg.norm(step[:, :3], axis=1, keepdims=True)
    w = np.zeros((n, 3))
    w[1:-1] = np.where(nv > 1e-12, step[:, :3] / np.maximum(nv, 1e-12), 0.0) * (ang * fs / 2.0)[:, None]
    w[0], w[-1] = w[1], w[-2]
    pitch_axis = np.linalg.svd(w, full_matrices=False)[2][0]
    pitch = np.degrees(w @ pitch_axis)
    tv = None
    if tip is not None:
        b, pt = tip
        p = tracks[b]['p'] + _rotate(tracks[b]['q'], np.tile(np.asarray(pt, dtype=float), (n, 1)))
        tv = np.linalg.norm(np.gradient(_rotate(rc, p - tracks[chest]['p']), axis=0) * fs, axis=1)
    out = []
    for e, lo, hi in _extremes(x, fs):
        seg = pitch[lo:hi + 1]
        # a sign change, a frame exactly at zero between the two signs included (it counts once, on that frame)
        crossings, last = [], None
        for j, v in enumerate(seg):
            sg = 0 if abs(v) < 1e-9 else (1 if v > 0 else -1)
            if sg == 0:
                if last is not None and (not crossings or crossings[-1][1] != j - 1):
                    crossings.append((None, j))
                continue
            if crossings and crossings[-1][0] is None:
                start = crossings.pop()[1]
                if sg != last:
                    crossings.append((sg, start))
            elif last is not None and sg != last:
                crossings.append((sg, j))
            last = sg
        row = {'frame': int(e), 'window': [int(lo), int(hi)],
               'pitch_crossings': [int(lo + j) for sg, j in crossings if sg is not None]}
        if flex is not None:
            runs = _runs(np.abs(np.asarray(flex[lo:hi + 1], dtype=float)) < ELBOW_STRAIGHT_TOL_DEG)
            row['dwell_ms'] = round(1000.0 * max((b - a + 1 for a, b in runs), default=0) / fs, 1)
        if tv is not None:
            v = tv[lo:hi + 1]
            mins = _speed_minima(v)
            slow = lo + (min(mins, key=lambda j: v[j]) if mins else int(np.argmin(v)))
            fast = lo + int(np.argmax(tv[lo:slow + 1])) if slow > lo else slow
            dt_ = (slow - fast) / fs
            stall = None
            for j in mins:
                if lo + j == slow:
                    continue
                left, right = v[:j + 1].max(), v[j:].max()
                prom = float(min(left, right) - v[j])
                if stall is None or prom > stall['prominence_cms']:
                    stall = {'frame': int(lo + j), 'speed_cms': round(float(v[j]), 1),
                             'prominence_cms': round(prom, 1)}
            row['tip'] = {'fast_frame': int(fast), 'fast_cms': round(float(tv[fast]), 1), 'slow_frame': int(slow),
                          'slow_cms': round(float(tv[slow]), 1), 'ms': round(1000.0 * dt_, 1),
                          'decel_cms2': round(float((tv[fast] - tv[slow]) / dt_), 0) if dt_ > 0 else 0.0,
                          'stall': stall}
        out.append(row)
    return out


def _describe_reversal(r):
    s = 'swing reversal at frame %d: hand pitch turns %d time(s)%s' % (
        r['frame'], len(r['pitch_crossings']),
        ' (frames %s)' % ', '.join(str(f) for f in r['pitch_crossings']) if r['pitch_crossings'] else '')
    if r.get('dwell_ms'):
        s += '; elbow held at straight %.0f ms (the hinge limit)' % r['dwell_ms']
    t = r.get('tip')
    if t:
        s += '; prop tip %.0f cm/s at %d -> %.0f cm/s at %d (%.0f ms, %.0f cm/s2)' % (
            t['fast_cms'], t['fast_frame'], t['slow_cms'], t['slow_frame'], t['ms'], t['decel_cms2'])
        if t['stall']:
            s += ', stall %.0f cm/s at %d (prominence %.0f cm/s)' % (
                t['stall']['speed_cms'], t['stall']['frame'], t['stall']['prominence_cms'])
    return s


# --- report 4: the hand's sideways excursion at each swing extreme (round 15) ------
# The round-9 walk review, Aurora: "the first right arm swing back seems to tick quickly behind her back
# unnaturally". The reversal rows above did not see it (one pitch turn, a calm tip): at the back of the swing her hand
# left the swing's line toward her spine and came back while the swing turned (chest-frame lateral coordinate 24.3 ->
# 8.2 -> 25.1 cm, render frames 29-41). Per extreme of the hand's swing:
#   the swing's coordinate: the hand along the body's fore-aft (world up seen from the chest, crossed with left to
#     right), which no path of the hand's moves; the whole take's principal axis (the reversal rows' reference, and
#     this report's with one arm tracked) is turned by the very sideways motion it should measure. The extremes are
#     the reversal rows' (_extremes), plus one less than REVERSAL_GUARD_S from either end of the take where the hand
#     turns there: the round-9 walk starts mid-swing and showed the defect at render frames 1-5. Such a row is
#     'clipped' when its turning phase reaches the take's edge: the part of it outside the take is not read, so its
#     size is a lower bound.
#   the turning phase: the frames around the extreme over which the hand's speed along that coordinate stays under
#     half that speed's peak in the extreme's window; the swing itself is slow there, so motion across it is what the
#     eye picks out.
#   sideways: the body's left to right (the right upper arm's position less the left's in the chest frame, the take's
#     mean), signed outward for the arm; with one arm tracked, across the swing axis (3D, unsigned).
#   cm: how far the sideways coordinate departs from the straight line between its values at the phase's two ends,
#     its deviation's highest less its lowest: an out-and-back (an arc that only crosses from one side to the other
#     measures ~0); 'inward' (toward the body's middle) or 'outward' is the side of that line the hand is on at the
#     extreme itself; ms: the phase's duration; peak_cms: the sideways speed's peak inside it.
# On the round-9 walk render (30 fps) Aurora's right arm read 10.9 cm inward at its first back extreme, 1.8 at its
# second (round 8: 3.9 and 2.1); her left arm 1.3-2.4, Grux's arms 0.1-3.3. Reported, never gated: one review round
# is no calibration.
# The turning phase's speed fraction: on a sinusoidal swing, under half the peak speed is the 30 deg of phase either
# side of the extreme, where the hand is within 1 - cos 30 = 13% of its amplitude of the end; an arm swinging there as
# a pendulum of radius R through +-T sags across the swing by R (cos 0.87 T - cos T) at most: 1.8 cm for a 55 cm arm
# through +-30 deg (its sideways coordinate, across the body, by less), so a natural reversal reads under that and an
# excursion several times it.
EXCURSION_PHASE = 0.5


def sideways_excursions(tracks, fs, hand, chest, lateral=None):
    """[{frame, phase, ms, cm, direction, peak_cms}] for each extreme of `hand`'s swing relative to `chest` (above).
    lateral: the body's left-to-right unit vector in the chest frame, signed outward for this arm, or None (across the
    swing axis)."""
    n = len(tracks[hand]['p'])
    if n < 5:
        return []
    h, x, axis = _swing(tracks, hand, chest)
    if lateral is not None:
        lat = np.asarray(lateral, dtype=float)
        side = h @ lat
        # the swing's coordinate along the body's fore-aft (world up seen from the chest, the take's mean, crossed
        # with left-right): no path of the hand's, however far it strays sideways, turns it
        up = _rotate(_conj(tracks[chest]['q']), np.tile([0.0, 0.0, 1.0], (n, 1))).mean(axis=0)
        fwd = np.cross(up, lat)
        x = h @ (fwd / np.linalg.norm(fwd))
    else:
        c = h - h.mean(axis=0)
        side = c - np.outer(x, axis)
    va = np.gradient(x) * fs
    vs = np.gradient(side, axis=0) * fs
    vs = np.abs(vs) if vs.ndim == 1 else np.linalg.norm(vs, axis=1)
    out = []
    for e, lo, hi in _extremes(x, fs, ends=True):
        slow = EXCURSION_PHASE * np.abs(va[lo:hi + 1]).max()
        a, b = e, e
        while a > lo and abs(va[a - 1]) < slow:
            a -= 1
        while b < hi and abs(va[b + 1]) < slow:
            b += 1
        t = np.linspace(0.0, 1.0, b - a + 1)
        seg = side[a:b + 1]
        dev = seg - (seg[0] + np.multiply.outer(t, seg[-1] - seg[0]))
        mag = np.abs(dev) if dev.ndim == 1 else np.linalg.norm(dev, axis=1)
        j = int(mag.argmax())
        # one sideways coordinate: the out-and-back's whole size, both sides of the chord (a phase that ends partway
        # down the excursion puts part of it above the chord: round 9's render, +6.3 and -4.5 cm about it)
        size = float(dev.max() - dev.min()) if dev.ndim == 1 else float(mag[j])
        row = {'frame': int(e), 'phase': [int(a), int(b)], 'ms': round(1000.0 * (b - a) / fs, 1),
               'cm': round(size, 2), 'at': int(a + j), 'peak_cms': round(float(vs[a:b + 1].max()), 1),
               'clipped': a == 0 or b == n - 1}
        if dev.ndim == 1:                     # which way the hand is off its chord where the swing turns
            row['direction'] = 'inward' if dev[e - a] < 0 else 'outward'
        out.append(row)
    return out


def _lateral(tracks, limbs, chest, upper):
    """The body's left-to-right unit vector in the chest frame (the right elbow limb's upper bone less the left's,
    the take's mean), signed outward for the limb whose upper bone is `upper`; None unless both are tracked."""
    ups = {}
    for name, spec in limbs.items():
        if spec.get('hinge') == 'elbow' and name[-2:] in ('_l', '_r') and spec['bones'][0] in tracks:
            ups[name[-1]] = spec['bones'][0]
    if set(ups) != {'l', 'r'} or upper not in ups.values():
        return None
    rc = _conj(tracks[chest]['q'])
    d = (_rotate(rc, tracks[ups['r']]['p'] - tracks[chest]['p']) -
         _rotate(rc, tracks[ups['l']]['p'] - tracks[chest]['p'])).mean(axis=0)
    d = d / np.linalg.norm(d)
    return d if upper == ups['r'] else -d


def _describe_excursion(r):
    return 'swing extreme at frame %d: hand sideways %.1f cm%s at %d over %.0f ms (frames %d-%d), sideways peak %.0f ' \
           'cm/s%s' % (r['frame'], r['cm'], ' ' + r['direction'] if r.get('direction') else '', r['at'], r['ms'],
                       r['phase'][0], r['phase'][1], r['peak_cms'],
                       ' (the take\'s edge cuts its turning phase: what lies outside the take is not read)'
                       if r.get('clipped') else '')


# --- report 5: a held prop's turning per swing (round 19) --------------------
# The round-19 walk review, Grux: "the left handed weapon has a bit of jerky wobble to its motion". His axe's world
# turning speed went 135 -> 99 -> 83 -> 92 -> 133 deg/s over render frames 21-25 (and 135 -> 90 -> 135 at 54-58): two
# humps inside one swing, where a swing brings the prop up to speed and back down once. A swing here is the prop's
# own: the frames between two reversals of its world angular velocity about the take's dominant axis (a sign change;
# the take's two ends cut too, a take starts and ends mid-swing). The hand's swing reversals are not used: the prop's
# turn reverses up to a third of a swing away from them (Aurora's sword, frame 16 against 15). Per swing: the deepest
# dip of the prop's world angular speed below both of the swing's highest speeds either side of it, as a share of
# the lower of the two (0: one hump). Speeds are per frame step, labelled with the step's later frame. Reported, never
# gated: one review round is no calibration.


def turn_dips(tracks, fs, prop):
    """[{from, to, dip, dip_frame, dip_deg_s, peaks_deg_s}] for each swing of the held prop `prop` (above): its world
    turning speed's deepest dip inside it."""
    q = tracks[prop]['q']
    n = len(q)
    if n < 5:
        return []
    step = _norm(_mul(q[1:], _conj(q[:-1])))             # world frame steps
    step = step * np.where(step[:, 3:4] < 0, -1.0, 1.0)
    nv = np.linalg.norm(step[:, :3], axis=1, keepdims=True)
    ang = 2.0 * np.arctan2(nv[:, 0], step[:, 3])
    w = np.where(nv > 1e-12, step[:, :3] / np.maximum(nv, 1e-12), 0.0) * (ang * fs)[:, None]
    sp = np.degrees(np.linalg.norm(w, axis=1))
    pitch = w @ np.linalg.svd(w, full_matrices=False)[2][0]
    v = np.concatenate([sp[:1], sp])                     # v[i]: the step into frame i (frame 0: its first step's)
    p = np.concatenate([pitch[:1], pitch])
    cuts = {0, n - 1}
    for i in range(1, n):
        if p[i - 1] * p[i] < 0.0:                        # the turn reverses between i - 1 and i: the slower frame
            cuts.add(i if abs(p[i]) < abs(p[i - 1]) else i - 1)
    cuts = sorted(cuts)
    out = []
    for a, b in zip(cuts, cuts[1:]):
        row = {'from': int(a), 'to': int(b), 'dip': 0.0, 'dip_frame': None, 'dip_deg_s': None, 'peaks_deg_s': None}
        for m in range(a + 1, b):
            left, right = float(v[a:m].max()), float(v[m + 1:b + 1].max())
            low = min(left, right)
            if v[m] < low and low > 0.0 and 1.0 - v[m] / low > row['dip']:
                row.update(dip=round(float(1.0 - v[m] / low), 4), dip_frame=int(m), dip_deg_s=round(float(v[m]), 1),
                           peaks_deg_s=[round(left, 1), round(right, 1)])
        out.append(row)
    return out


def describe_turn_dips(prop, rows):
    """One line: the worst swing's dip, then every swing's."""
    if not rows:
        return '%s turning per swing: too few frames' % prop
    w = max(rows, key=lambda r: r['dip'])
    head = ('worst mid-swing dip %.0f%% at frame %d (%.0f deg/s between %.0f and %.0f)' % (
        100.0 * w['dip'], w['dip_frame'], w['dip_deg_s'], w['peaks_deg_s'][0], w['peaks_deg_s'][1])
        if w['dip_frame'] is not None else 'one hump in every swing')
    return '%s world turning per swing: %s; swings %s' % (
        prop, head, ', '.join('%d-%d %.0f%%' % (r['from'], r['to'], 100.0 * r['dip']) for r in rows))


# --- driver -----------------------------------------------------------------
def check_pose(tracks, fs, limbs=None, shoulders=None, chest=DEFAULT_CHEST, ref_normals=None, sources=None, tips=None):
    """Run both checks on every limb whose bones are present.

    tracks: bone -> {'p': (N,3) positions, 'q': (N,4) world quaternions xyzw}.
    fs: frames per second of the tracks.
    limbs: limb -> {'bones': (upper, lower, end), 'hinge': label}; default DEFAULT_LIMBS.
    shoulders: limb -> bones checked relative to `chest`; default DEFAULT_SHOULDER_JOINTS.
    ref_normals: optional limb -> reference bend normal (3-vector, upper-bone frame).
    sources: optional bone -> {'q': (M,4) quaternion track relative to the source chest, 'fs': rate};
             when given for a bone its speed and range are compared with it.
    tips: optional limb -> (bone, point in its frame): a held prop's point measured through each swing reversal,
    and the prop's turning per swing (turn_dips) in 'turns'.
    Every elbow limb gets the swing reversal report (swing_reversals) in 'reversals' and the sideways excursion
    report (sideways_excursions) in 'excursions', both in 'reports'; neither changes a status.
    Returns {'fs', 'limbs': {limb: {'status', 'hinge', 'joints', 'findings': [str]}}, 'status'}."""
    limbs = DEFAULT_LIMBS if limbs is None else limbs
    shoulders = DEFAULT_SHOULDER_JOINTS if shoulders is None else shoulders
    sources = sources or {}
    ref_normals = ref_normals or {}
    result = {'fs': fs, 'limbs': {}, 'skipped': []}
    for name, spec in limbs.items():
        bones = tuple(spec['bones'])
        if not all(b in tracks for b in bones):
            result['skipped'].append({'limb': name, 'missing': [b for b in bones if b not in tracks]})
            continue
        label = spec.get('hinge', 'hinge')
        lines = []
        hinge = check_hinge(tracks, bones, fs, ref_normals.get(name), label)
        for ev in hinge['events']:
            past = ev['kind'] == 'past_straight'
            lines.append('%s FLAG: %s %s, frames %d-%d, %s %.1f deg at frame %d (%.3f s)' % (
                name, label, 'bent backward past straight' if past else 'reaches straight (at its limit)',
                ev['first'], ev['last'], 'peak' if past else 'closest', ev['peak_deg'], ev['peak_frame'], ev['seconds']))
        joints = {}
        if chest in tracks:
            for bone in shoulders.get(name, ()):
                if bone not in tracks:
                    continue
                src = sources.get(bone)
                rel = _rel_track(tracks, bone, chest)
                j = check_joint(rel, fs, None if src is None else _norm(np.asarray(src['q'], dtype=float)),
                                None if src is None else src.get('fs'))
                joints[bone] = j
                for f in j['findings']:
                    lines.append('%s FLAG: %s %s' % (name, bone, _describe(f, fs)))
        status = 'FLAG' if lines else ('NA' if hinge['status'] == 'NA' and not joints else 'PASS')
        result['limbs'][name] = {'status': status, 'hinge': hinge, 'joints': joints, 'findings': lines}
        if label == 'elbow' and chest in tracks:
            tip = (tips or {}).get(name)
            if tip is not None and tip[0] not in tracks:
                tip = None
            signed = hinge_flexion(tracks, bones, ref_normals.get(name))[0]
            rev = swing_reversals(tracks, fs, bones[2], chest, tip, signed)
            exc = sideways_excursions(tracks, fs, bones[2], chest, _lateral(tracks, limbs, chest, bones[0]))
            result['limbs'][name]['reversals'] = rev
            result['limbs'][name]['excursions'] = exc
            result['limbs'][name]['reports'] = (['%s REPORT: %s' % (name, _describe_reversal(r)) for r in rev] +
                                                ['%s REPORT: %s' % (name, _describe_excursion(r)) for r in exc])
            if tip is not None:
                turns = turn_dips(tracks, fs, tip[0])
                result['limbs'][name]['turns'] = turns
                result['limbs'][name]['reports'].append('%s REPORT: %s' % (name, describe_turn_dips(tip[0], turns)))
    flagged = [v['status'] == 'FLAG' for v in result['limbs'].values()]
    result['status'] = 'FLAG' if any(flagged) else 'PASS'
    return result


def _describe(f, fs):
    k = f['kind']
    if k == 'speed_burst':
        return 'speed burst %.0f deg/s at frame %d (frames %d-%d), %.2fx its own p95' % (
            f['peak_deg_s'], f['peak_frame'], f['first'], f['last'], f['vs_p95'])
    if k == 'accel_spike':
        return 'acceleration spike %.0f deg/s2 at frame %d (frames %d-%d), robust z %.1f' % (
            f['peak_deg_s2'], f['peak_frame'], f['first'], f['last'], f['z'])
    if k == 'range_tail':
        return 'range %.1f deg vs %.1f deg 5-95 band (%.2fx)' % (f['range_deg'], f['band_deg'], f['ratio'])
    if k == 'source_speed_ratio':
        return 'peak speed %.2fx the source' % f['ratio']
    return 'range %.2fx the source' % f['ratio']


def check_dump(dump, fs=None, **kw):
    """Convenience: load a dump (path or dict) and run `check_pose`. fs defaults to frames/play_length."""
    tracks, dfs = load_dump(dump)
    return check_pose(tracks, fs or dfs, **kw)


def format_report(result, label=''):
    """One line per finding, then one PASS/FLAG line per limb."""
    out = []
    for name, v in result['limbs'].items():
        out.extend(('%s ' % label if label else '') + ln for ln in v['findings'])
    for name, v in result['limbs'].items():
        out.extend(('%s ' % label if label else '') + ln for ln in v.get('reports', ()))
    for name, v in result['limbs'].items():
        h = v['hinge']
        rng = '' if h['min_deg'] is None else ' flexion %.1f..%.1f deg' % (h['min_deg'], h['max_deg'])
        out.append('%s%s %s%s' % ('%s ' % label if label else '', name, v['status'], rng))
    for s in result['skipped']:
        out.append('%s%s SKIPPED missing bones %s' % ('%s ' % label if label else '', s['limb'], ','.join(s['missing'])))
    return '\n'.join(out)


def to_json(result):
    """The result as JSON text (numpy-free)."""
    return json.dumps(result, indent=1, default=lambda o: o.tolist() if hasattr(o, 'tolist') else float(o))


def load_samples(path_or_dict):
    """A review's samples.json (mocap_review: {body: [{'tm': {bone: [x, y, z, qx, qy, qz, qw]}}], '_run': {'fps'}})
    as {body: (tracks, fs)}, one sample per rendered frame as the review keeps them."""
    d = json.load(open(path_or_dict)) if isinstance(path_or_dict, str) else path_or_dict
    fs = float((d.get('_run') or {}).get('fps') or 30.0)
    out = {}
    for body, samples in d.items():
        if body.startswith('_') or not isinstance(samples, list) or not samples or 'tm' not in samples[0]:
            continue
        bones = [b for b in samples[0]['tm'] if all(b in s['tm'] for s in samples)]
        out[body] = ({b: {'p': np.array([s['tm'][b][:3] for s in samples], dtype=float),
                          'q': _norm(np.array([s['tm'][b][3:7] for s in samples], dtype=float))} for b in bones}, fs)
    return out


def held_tips(tracks, limbs=None):
    """{limb: (prop bone, its origin)}: each weapon* bone on the elbow limb whose end bone (the hand) it stays
    nearest over the take (a held prop rides its hand)."""
    limbs = DEFAULT_LIMBS if limbs is None else limbs
    ends = {n: s['bones'][2] for n, s in limbs.items() if s.get('hinge') == 'elbow' and s['bones'][2] in tracks}
    out = {}
    for b in sorted(t for t in tracks if t.startswith('weapon')):
        if ends:
            n = min(ends, key=lambda m: float(np.linalg.norm(tracks[b]['p'] - tracks[ends[m]]['p'], axis=1).mean()))
            out.setdefault(n, (b, [0.0, 0.0, 0.0]))
    return out


if __name__ == '__main__':
    import sys
    for p in sys.argv[1:]:
        label = p.replace('\\', '/').split('/')[-1]
        with open(p) as fh:
            data = json.load(fh)
        if 'bones' in data:
            print(format_report(check_dump(data), label))
            continue
        for body, (tracks, fs) in load_samples(data).items():       # a review's samples.json, per body
            print(format_report(check_pose(tracks, fs, tips=held_tips(tracks)), '%s %s' % (label, body)))
