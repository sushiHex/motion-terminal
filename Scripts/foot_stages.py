"""A foot's heading at each stage before the render, per review frame: which stage turns it.

The review records, on every rendered frame, the foot's component rotation at three stages before the render
(samples.json 'feet': 'source_<side>', the performer's foot turned into the target's frame as the motion check compares
them; 'goal_<side>', the IK goal rotation as the retargeter computes it; 'bake_<side>', the retargeter's output, the
solved foot, before any leg stage; mocap_retarget_run.foot_stages, mocap_review.feet_at) beside the final one (its
'tm'). It also records the solved ankle ('ankle_<side>' position, 'ankle_local_<side>' rotation in its calf's frame),
which this script does not read. Each rotation is turned into a heading: the frame's heel -> ball line (its
'soles'), taken into the final foot's frame and carried by that stage's rotation, its horizontal direction against the take's travel (the
thighs' over the whole take), signed toward the character's own left. A frame whose 'feet' or 'soles' are missing
prints 'missing': an absent channel is never read as no turn.

    python Scripts/foot_stages.py <review dir or samples.json> --body Grux --side r --frames 20 70
"""
import argparse
import json
import math
import os
import sys


def _qrot(q, v):
    """v turned by the unit quaternion q = [x, y, z, w]."""
    x, y, z, w = q
    tx, ty, tz = 2 * (y * v[2] - z * v[1]), 2 * (z * v[0] - x * v[2]), 2 * (x * v[1] - y * v[0])
    return [v[0] + w * tx + y * tz - z * ty, v[1] + w * ty + z * tx - x * tz, v[2] + w * tz + x * ty - y * tx]


def _qinv(q):
    return [-q[0], -q[1], -q[2], q[3]]


def axes(rows):
    """(forward, left): the thighs' horizontal travel over the take, and the character's left (thigh_r -> thigh_l,
    averaged), both horizontal unit vectors."""
    t0, t1 = rows[0]['tm'], rows[-1]['tm']
    mid = lambda t: [(t['thigh_l'][i] + t['thigh_r'][i]) / 2.0 for i in range(2)]  # noqa: E731
    a, b = mid(t0), mid(t1)
    f = [b[0] - a[0], b[1] - a[1]]
    lx = sum(r['tm']['thigh_l'][0] - r['tm']['thigh_r'][0] for r in rows)
    ly = sum(r['tm']['thigh_l'][1] - r['tm']['thigh_r'][1] for r in rows)
    nf, nl = math.hypot(*f), math.hypot(lx, ly)
    if nf < 1e-6 or nl < 1e-6:
        raise ValueError('the take does not travel, or the thighs do not part: no heading frame')
    return [f[0] / nf, f[1] / nf], [lx / nl, ly / nl]


def headings(row, side, fwd, left):
    """{'source', 'goal', 'bake', 'final': deg or None} for one rendered frame."""
    soles, tm, feet = row.get('soles') or {}, row.get('tm') or {}, row.get('feet') or {}
    heel, ball, final = soles.get('heel_' + side), soles.get('ball_' + side), tm.get('foot_' + side)
    if heel is None or ball is None or final is None:
        return {'source': None, 'goal': None, 'bake': None, 'final': None}
    local = _qrot(_qinv(final[3:7]), [ball[i] - heel[i] for i in range(3)])   # heel -> ball in the foot's frame
    out = {}
    for stage, q in (('source', feet.get('source_' + side)), ('goal', feet.get('goal_' + side)),
                     ('bake', feet.get('bake_' + side)), ('final', final[3:7])):
        if q is None:
            out[stage] = None
            continue
        v = _qrot(q, local)
        out[stage] = math.degrees(math.atan2(v[0] * left[0] + v[1] * left[1], v[0] * fwd[0] + v[1] * fwd[1]))
    return out


def report(rows, side, first, last):
    """[(k, {'source', 'goal', 'bake', 'final'})] over rendered frames first..last."""
    rows = sorted((r for r in rows if isinstance(r.get('k'), int) and r['k'] >= 0), key=lambda r: r['k'])
    fwd, left = axes(rows)
    return [(r['k'], headings(r, side, fwd, left)) for r in rows if first <= r['k'] <= last]


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('path', help='a review folder (its samples.json) or a samples.json')
    p.add_argument('--body', required=True)
    p.add_argument('--side', choices=('l', 'r'), required=True)
    p.add_argument('--frames', nargs=2, type=int, default=(0, 10 ** 6), metavar=('FIRST', 'LAST'))
    args = p.parse_args(argv)
    path = os.path.join(args.path, 'samples.json') if os.path.isdir(args.path) else args.path
    with open(path, encoding='utf-8') as fh:
        samples = json.load(fh)
    if args.body not in samples:
        print('%s: no samples for %s' % (path, args.body))
        return 1
    got = report(samples[args.body], args.side, *args.frames)
    fmt = lambda v: '   missing' if v is None else '%10.1f' % v  # noqa: E731
    diff = lambda a, b: '   missing' if a is None or b is None else '%10.1f' % (a - b)  # noqa: E731
    print('%s foot %s heading, deg toward the character\'s left (heel -> ball against the travel)' % (args.body,
                                                                                                   args.side))
    print('%5s %10s %10s %10s %10s %10s %10s %10s' % ('frame', 'source', 'goal', 'bake', 'final', 'goal-src',
                                                      'bake-goal', 'final-bake'))
    for k, h in got:
        print('%5d %s %s %s %s %s %s %s' % (k, fmt(h['source']), fmt(h['goal']), fmt(h['bake']), fmt(h['final']),
                                            diff(h['goal'], h['source']), diff(h['bake'], h['goal']),
                                            diff(h['final'], h['bake'])))
    missing = sorted({s for _k, h in got for s, v in h.items() if v is None})
    if missing:
        print('missing on some frames: %s (the render did not record them: no reading, not no turn)'
              % ', '.join(missing))
    return 0


if __name__ == '__main__':
    sys.exit(main())
