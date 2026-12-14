"""The knee hitch: how a leg's knee meets its straight limit, per leg, from sampled bones.

Round-18 walk note on Grux: "there is a hitch in his leg on the walk animation that needs to be fixed. it happens when
his knee goes straight on leg extentions." Per leg, from the knee's flexion series (deg, 0 straight):

  * straight_frames / longest_straight: frames under STRAIGHT_DEG (a knee locked on its line), and the longest run;
  * max_step_deg: the largest change of bend between two frames (a lock let go in one frame shows here);
  * hitch_deg (and hitch_frame): the largest |second difference| of the bend on a frame whose bend, or a neighbour's,
    is under EXTENSION_DEG: an extension that stops dead, or a lock and its release. On the r43d review (30 fps) Grux's
    knees read 32.4 deg (left, frame 76: 32.1 -> 0.0 -> 0.2) and 35.4 (right, frame 28: 33.3 -> 0.0 -> 2.2). The CMU
    source has hitches of its own (its solve holds a knee at its joint limit, 0 deg, then lets go: 25.8 / 20.6 deg at
    30 fps), so this number alone does not separate the body's from the take's;
  * with the source's series beside it (--canon): locked_vs_source, the frames where the knee is straight (under
    STRAIGHT_DEG) while the source's is bent past FLOOR_DEG, and excess_straight_deg, the most the knee is straighter
    than min(FLOOR_DEG, the source's bend) (> 0: straighter than its source asks). This is the note's term: a knee
    that goes straight where the motion does not. Grux on the r2 bake (120 fps): 26 left and 15 right frames locked
    while the source bends past 10 deg (left 65-85 with the source at 18-30 deg, and 303-308; right 48, 112-113 at
    29-30 deg, 174-178 and 303-309), 10 deg straighter than his floor at worst; on the r43d review (30 fps, frame k
    against canonical frame 4k) 7 left and 5 right frames. A knee kept off its straight limit reads 0 and <= 0.

The series comes from hip, knee and ankle positions (a bake's thigh, calf and foot: series_from_positions), or, when
a review recorded no foot, from the thigh and calf transforms: the calf bone's own long axis (its local cardinal axis
that lies along hip -> knee best over the take) against hip -> knee (series_from_review).

    python Scripts/knee_hitch.py captures/mocap/cmu07_r2_07_01_review_r43d          # each recorded body, per leg
    python Scripts/knee_hitch.py <review dir or samples.json> --body Grux --series  # with the series printed
    python Scripts/knee_hitch.py <review dir> --canon Saved/MotionTerminalTests/mocap/cmu07/r2/convert/07_01.canon.json
        [--labels Plugins/MotionTerminal/Tests/Mocap/labels/cmu07/07_01.json]   # and each foot's pre-plant jutter

The pre-plant jutter (pre_plant; round 19 walk note on both bodies, "legs still have a jutter just before the heel
plant"): over the 0.15 s before each labelled contact, a foot point's largest acceleration and the times its forward
or vertical speed changes sign while moving. Replayed on the 07_01 leg records (120 fps, heel): Grux 23800 / 17700
cm/s^2 and 7 / 4 forward reversals (left / right), Aurora 18300 / 13400 and 9 / 10, the CMU source's heel 9900 / 9800
and 1 / 2.
"""
import argparse
import json
import math
import os
import sys

STRAIGHT_DEG = 0.5
EXTENSION_DEG = 20.0
# the bend a knee keeps where its source bends (mocap_reach.MIN_FLEX_DEG, leg_reach.MIN_FLEX_DEG)
FLOOR_DEG = 10.0
_AXES = ([1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1])


def _sub(a, b):
    return [a[i] - b[i] for i in range(3)]


def _dot(a, b):
    return sum(a[i] * b[i] for i in range(3))


def _angle(a, b):
    na, nb = math.sqrt(_dot(a, a)), math.sqrt(_dot(b, b))
    if na < 1e-9 or nb < 1e-9:
        return 0.0
    return math.degrees(math.acos(max(-1.0, min(1.0, _dot(a, b) / (na * nb)))))


def qrot(q, v):
    """v turned by the unit quaternion q = [x, y, z, w] (the review samples' order)."""
    u, w = q[:3], q[3]
    c = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]]
    c2 = [u[1] * c[2] - u[2] * c[1], u[2] * c[0] - u[0] * c[2], u[0] * c[1] - u[1] * c[0]]
    return [v[i] + 2.0 * (w * c[i] + c2[i]) for i in range(3)]


def series_from_positions(frames, keys, thigh, calf, foot):
    """[deg per key]: the knee's bend from the hip (thigh), knee (calf) and ankle (foot) positions; frames {key:
    {bone: (pos, ...)}}."""
    out = []
    for k in keys:
        fr = frames[k]
        hip, knee, ankle = fr[thigh][0], fr[calf][0], fr[foot][0]
        out.append(_angle(_sub(knee, hip), _sub(ankle, knee)))
    return out


def series_from_review(rows, thigh, calf):
    """[deg per row]: the knee's bend from a review's thigh and calf transforms (rows [{'tm': {bone: [x, y, z, qx, qy,
    qz, qw]}}]): hip -> knee against the calf's long axis, the calf's local cardinal axis that lies along hip -> knee
    best over the take (a walk's knee spends most of it near straight, so the shin's own axis wins; the calf's rest
    axis is not recorded)."""
    def along(a):
        total = 0.0
        for r in rows:
            hk = _sub(r['tm'][calf][:3], r['tm'][thigh][:3])
            n = math.sqrt(_dot(hk, hk))
            if n > 1e-9:
                total += _dot(qrot(r['tm'][calf][3:7], a), hk) / n
        return total
    axis = max(_AXES, key=along)
    return [_angle(_sub(r['tm'][calf][:3], r['tm'][thigh][:3]), qrot(r['tm'][calf][3:7], axis)) for r in rows]


def measure(flex, keys=None, source=None):
    """The hitch numbers of one knee's series (module doc); keys label the frames (default 0..n-1); source: the
    source knee's series on the same frames (adds locked_vs_source and excess_straight_deg)."""
    keys = list(keys) if keys is not None else list(range(len(flex)))
    n = len(flex)
    straight = [i for i in range(n) if flex[i] < STRAIGHT_DEG]
    longest, run = 0, 0
    for i in range(n):
        run = run + 1 if flex[i] < STRAIGHT_DEG else 0
        longest = max(longest, run)
    step, step_at = 0.0, None
    for i in range(1, n):
        d = abs(flex[i] - flex[i - 1])
        if d > step:
            step, step_at = d, keys[i]
    hitch, hitch_at = 0.0, None
    for i in range(1, n - 1):
        if min(flex[i - 1], flex[i], flex[i + 1]) >= EXTENSION_DEG:
            continue
        a = abs(flex[i + 1] - 2.0 * flex[i] + flex[i - 1])
        if a > hitch:
            hitch, hitch_at = a, keys[i]
    out = {'frames': n, 'min_deg': round(min(flex), 3) if flex else None,
           'straight_frames': len(straight), 'longest_straight': longest,
           'max_step_deg': round(step, 3), 'max_step_frame': step_at,
           'hitch_deg': round(hitch, 3), 'hitch_frame': hitch_at}
    if source is not None:
        m = [i for i in range(min(n, len(source))) if source[i] is not None]     # frames the source covers
        locked = [keys[i] for i in m if flex[i] < STRAIGHT_DEG and source[i] > FLOOR_DEG]
        excess, at = None, None
        for i in m:
            e = min(FLOOR_DEG, source[i]) - flex[i]
            if excess is None or e > excess:
                excess, at = e, keys[i]
        out.update(locked_vs_source=len(locked), locked_frames=locked,
                   excess_straight_deg=round(excess, 3) if excess is not None else None, excess_frame=at)
    return out


PLANT_WINDOW_S = 0.15     # how long before a heel plant the pre-plant measure looks
MOVE_EPS_CM_S = 6.0       # a speed under this (cm/s) has no direction worth counting a reversal of


def pre_plant(points, contacts, fps, fwd, window_s=PLANT_WINDOW_S):
    """The pre-plant jutter of one foot point (round 19 walk note on both bodies: "legs still have a jutter just
    before the heel plant"): per contact start c (a frame index into points), over the frames c - window .. c,
    the point's largest acceleration (cm/s^2) and the times its forward (along unit `fwd`) or vertical speed changes
    sign while moving (a stall that reverses, or a double step). points: [xyz per frame], or {frame: xyz} (a window
    with a frame missing is skipped and listed under 'incomplete'). Returns {'contacts': [{'c', 'accel_max_cm_s2',
    'accel_frame', 'reversals_fwd', 'reversals_up', 'reversals'}], 'accel_max_cm_s2', 'reversals', 'reversals_fwd',
    'reversals_up', 'incomplete'} (worst / totals)."""
    n = int(round(window_s * fps))
    eps = MOVE_EPS_CM_S / fps
    have = set(points) if isinstance(points, dict) else set(range(len(points)))
    out, worst, total, incomplete = [], 0.0, 0, []
    for c in contacts:
        a0 = max(2, c - n)
        if a0 > c or not all(k in have for k in range(a0 - 2, c + 1)):
            incomplete.append(c)
            continue
        v = {k: [points[k][i] - points[k - 1][i] for i in range(3)] for k in range(a0 - 1, c + 1)}
        acc, at = 0.0, None
        for k in range(a0, c + 1):
            a = math.sqrt(sum((v[k][i] - v[k - 1][i]) ** 2 for i in range(3))) * fps * fps
            if a > acc:
                acc, at = a, k
        revs = []
        for comp in (lambda u: sum(u[i] * fwd[i] for i in range(3)), lambda u: u[2]):
            signs = [1 if comp(v[k]) > 0 else -1 for k in range(a0 - 1, c + 1) if abs(comp(v[k])) > eps]
            revs.append(sum(1 for x, y in zip(signs, signs[1:]) if x != y))
        out.append({'c': c, 'accel_max_cm_s2': round(acc, 1), 'accel_frame': at, 'reversals_fwd': revs[0],
                    'reversals_up': revs[1], 'reversals': revs[0] + revs[1]})
        worst, total = max(worst, acc), total + revs[0] + revs[1]
    return {'contacts': out, 'accel_max_cm_s2': round(worst, 1), 'reversals': total,
            'reversals_fwd': sum(c['reversals_fwd'] for c in out), 'reversals_up': sum(c['reversals_up'] for c in out),
            'incomplete': incomplete}


def contact_starts(labels, side, source_frames=None, step=1.0):
    """The frames each labelled contact of `side` starts on: a contact's source window start, as a target frame
    (source_frames: the take's, mocap_pivot.target_window) and then the last review frame at or before it (/ step,
    the take's fps over the review's, rounded down: the window stays before the contact)."""
    out = []
    for c in (labels or {}).get('contacts', []):
        if c.get('foot') != side:
            continue
        a = c['source_frames'][0]
        if source_frames is not None:
            ks = [k for k, sf in enumerate(source_frames) if sf >= a]
            if not ks:
                continue
            a = ks[0]
        out.append(int(math.floor(a / step + 1e-9)))
    return sorted(out)


def review_pre_plant(rows, labels, source_frames, ratio, fps=None):
    """{side: pre_plant of the heel} for one body of a review's samples: the heel point the review recorded
    (rows' 'soles' holding heel_<side>, mocap_review.soles), else the foot bone (rows with 'tm' holding foot_<side>;
    'point' says which): each labelled contact's start mapped to the review's frame (contact_starts, / ratio),
    forward along the thighs' travel over the take. Sides with neither are left out."""
    fps = fps or 120.0 / ratio
    rows = sorted((r for r in rows if isinstance(r.get('k'), int) and r['k'] >= 0), key=lambda r: r['k'])
    if not rows:
        return {}
    t0, t1 = rows[0]['tm'], rows[-1]['tm']
    out = {}
    if 'thigh_l' not in t0:
        return out
    d = [t1['thigh_l'][i] - t0['thigh_l'][i] for i in range(2)]
    n = math.hypot(*d)
    fwd = [d[0] / n, d[1] / n, 0.0] if n > 1e-9 else [0.0, 1.0, 0.0]
    for s in ('l', 'r'):
        heel = {r['k']: r['soles']['heel_' + s] for r in rows if 'heel_' + s in (r.get('soles') or {})}
        if heel:
            pts, point = heel, 'heel'
        elif 'foot_' + s in t0:
            pts, point = {r['k']: r['tm']['foot_' + s][:3] for r in rows if 'foot_' + s in r['tm']}, 'ankle'
        else:
            continue
        out[s] = dict(pre_plant(pts, contact_starts(labels, s, source_frames, ratio), fps, fwd), point=point)
    return out


CMU_TIBIA = {'l': 'ltibia', 'r': 'rtibia'}


def canon_series(canon, side):
    """[deg per canonical frame]: a CMU take's knee bend, the tibia's local turn from its rest (its rest lies along
    the femur, and its one degree of freedom is the bend)."""
    return [math.degrees(2.0 * math.acos(min(1.0, abs(q[0])))) for q in canon['frames']['local_q'][CMU_TIBIA[side]]]


def resample(series, n, ratio, offset=0):
    """series[offset + round(k * ratio)] for k < n (ratio: the series' rate over the review's), None outside it."""
    out = []
    for k in range(n):
        i = offset + int(round(k * ratio))
        out.append(series[i] if 0 <= i < len(series) else None)
    return out


def review_bodies(samples):
    """{body: {side: series}} for every body of a review's samples.json that recorded both thighs and calves."""
    out = {}
    for body, rows in samples.items():
        if body.startswith('_') or not isinstance(rows, list) or not rows or 'tm' not in rows[0]:
            continue
        tm = rows[0]['tm']
        legs = {}
        for s in ('l', 'r'):
            th, ca, ft = 'thigh_' + s, 'calf_' + s, 'foot_' + s
            if th in tm and ca in tm and ft in tm:
                legs[s] = series_from_positions({i: {b: (r['tm'][b][:3],) for b in (th, ca, ft)}
                                                 for i, r in enumerate(rows)}, range(len(rows)), th, ca, ft)
            elif th in tm and ca in tm:
                legs[s] = series_from_review(rows, th, ca)
        if legs:
            out[body] = legs
    return out


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('path', help='a review folder (its samples.json) or a samples.json')
    p.add_argument('--body', default=None)
    p.add_argument('--series', action='store_true', help='print each knee\'s bend per frame too')
    p.add_argument('--json', default=None)
    p.add_argument('--canon', default=None,
                   help='the take\'s canonical json (<revision>/convert/<clip>.canon.json): the source knees beside, '
                        'review frame k against canonical frame offset + k x (take fps / review fps)')
    p.add_argument('--source-offset', type=int, default=0)
    p.add_argument('--labels', default=None,
                   help='the clip\'s labels: with --canon, each recorded foot\'s pre-plant jutter (pre_plant) before '
                        'every labelled contact, on the foot bone (the ankle)')
    args = p.parse_args(argv)
    path = os.path.join(args.path, 'samples.json') if os.path.isdir(args.path) else args.path
    with open(path, encoding='utf-8') as fh:
        samples = json.load(fh)
    rows = {b: legs for b, legs in review_bodies(samples).items() if args.body in (None, b)}
    if not rows:
        print('%s: no body recorded both thighs and calves' % path)
        return 1
    canon = None
    if args.canon:
        with open(args.canon, encoding='utf-8') as fh:
            canon = json.load(fh)
        fps = float((samples.get('_run') or {}).get('fps') or 30)
        ratio = float(canon.get('fps', 120)) / fps
    report = {}
    for body, legs in sorted(rows.items()):
        for s, flex in sorted(legs.items()):
            src = None
            if canon is not None:
                src = resample(canon_series(canon, s), len(flex), ratio, args.source_offset)
            m = measure(flex, source=src)
            report.setdefault(body, {})[s] = m
            print('%s knee %s: hitch %.1f deg at frame %s; straight %d frame(s), longest %d; largest step %.1f deg at %s;'
                  ' min %.1f deg%s' % (body, s, m['hitch_deg'], m['hitch_frame'], m['straight_frames'],
                                       m['longest_straight'], m['max_step_deg'], m['max_step_frame'], m['min_deg'],
                                       '' if src is None else '; locked while the source bends: %d frame(s) %s; '
                                       'straighter than min(%g, source) by up to %.1f deg at %s' % (
                                           m['locked_vs_source'], m['locked_frames'], FLOOR_DEG,
                                           m['excess_straight_deg'], m['excess_frame'])))
            if args.series:
                print('    ' + ' '.join('%.1f' % v for v in flex))
    if args.labels and canon is not None:
        with open(args.labels, encoding='utf-8') as fh:
            labels = json.load(fh)
        for body, rows_b in sorted((b, r) for b, r in samples.items() if b in rows):
            got = review_pre_plant(rows_b, labels, canon['frames']['source_frame'], ratio, fps)
            for s, m in sorted(got.items()):
                report.setdefault(body, {}).setdefault('pre_plant', {})[s] = m
                print('%s foot %s pre-plant (%s): accel up to %.0f cm/s^2, %d forward / %d vertical reversal(s) over %s' % (
                    body, s, m.get('point'), m['accel_max_cm_s2'], m['reversals_fwd'], m['reversals_up'],
                    [(c['c'], c['accel_max_cm_s2'], c['reversals']) for c in m['contacts']]))
    if args.json:
        with open(args.json, 'w', encoding='utf-8') as fh:
            json.dump(report, fh, indent=1)
    return 0


if __name__ == '__main__':
    sys.exit(main())
