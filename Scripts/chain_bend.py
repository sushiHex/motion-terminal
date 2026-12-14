"""How a simulated chain folds, per rendered frame: each joint's bend and the chain's turn from the frame before.

From a review's samples.json (the driver's component-space 'tm' per body and frame) and the hero's profile (the chain's
bones, its parent, its collider tails): for every joint between two links (the tail's end counts as the last link's
far end), the bend in degrees (0: straight on); and the turn of the root -> tip line since the frame before, measured
in the chain parent's frame so the body's own motion is left out. With the bake-only run beside it (its _nodyn
samples.json, same frames), each bend's difference ON - OFF: how much of the fold is the simulation's. A bone the
record lacks prints 'missing', never 0.

    python Scripts/chain_bend.py <review dir or samples.json> --body Phase --rig ParagonPhase \
        --chain teddy_bear_tail_01 --frames 55 65 --frames 85 92 [--off <bake-only review dir>]
"""
import argparse
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import collider_autofit as af  # noqa: E402

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _angle(a, b):
    na, nb = af.norm(a), af.norm(b)
    if na < 1e-9 or nb < 1e-9:
        return None
    return math.degrees(math.acos(max(-1.0, min(1.0, af.dot(a, b) / (na * nb)))))


def chain_of(profile, root):
    """(bones, parent, tail locals [(bone, local)]) of the chain `root` in the profile."""
    part = next((p for p in (profile.get('secondary') or {}).get('parts', []) if p['root'] == root), None)
    if part is None:
        raise ValueError('no part %s in the profile' % root)
    tails = ((profile.get('colliders') or {}).get('chains') or {}).get(root, {}).get('tails') or []
    return part['bones'], part.get('parent'), [(t['bone'], t['local']) for t in tails if t['bone'] == part['bones'][-1]]


def points(tm, bones, tails):
    """The chain's joints in component space, the tail's end last; None when a bone is missing."""
    if any(b not in tm for b in bones):
        return None
    pts = [tm[b][:3] for b in bones]
    for bone, local in tails[:1]:
        pts.append(af.add(tm[bone][:3], af.qrot(tm[bone][3:], local)))
    return pts


def bends(pts):
    """[deg] per joint between two links."""
    links = [af.sub(b, a) for a, b in zip(pts, pts[1:])]
    return [_angle(a, b) for a, b in zip(links, links[1:])]


def report(rows, profile, root, ranges, off=None):
    """[(k, {'bends': [deg|None], 'turn': deg|None, 'off_bends': [deg|None] | None})] over the frames in `ranges`."""
    bones, parent, tails = chain_of(profile, root)
    rows = sorted((r for r in rows if isinstance(r.get('k'), int)), key=lambda r: r['k'])
    off_by = {r['k']: r for r in off or []}
    out, prev = [], {}
    for r in rows:
        tm = r.get('tm') or {}
        pts = points(tm, bones, tails)
        tip = None
        if pts is not None:
            d = af.sub(pts[-1], pts[0])
            tip = af.qrot([-q for q in tm[parent][3:6]] + [tm[parent][6]], d) if parent in tm else d
        k = r['k']
        if any(a <= k <= b for a, b in ranges):
            turn = _angle(tip, prev['tip']) if tip is not None and prev.get('k') == k - 1 and prev.get('tip') else None
            o = off_by.get(k)
            opts = points(o.get('tm') or {}, bones, tails) if o is not None else None
            n = len(bones) + len(tails[:1]) - 2
            out.append((k, {'bends': bends(pts) if pts is not None else [None] * n, 'turn': turn,
                            'off_bends': bends(opts) if opts is not None else None}))
        prev = {'k': k, 'tip': tip}
    return out


def _load(path, body):
    path = os.path.join(path, 'samples.json') if os.path.isdir(path) else path
    with open(path, encoding='utf-8') as fh:
        data = json.load(fh)
    if body not in data:
        raise SystemExit('%s: no samples for %s' % (path, body))
    return data[body]


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('path', help='a review folder (its samples.json) or a samples.json')
    p.add_argument('--body', required=True)
    p.add_argument('--rig', required=True, help='the HeroProfiles name')
    p.add_argument('--chain', required=True, help='the chain root')
    p.add_argument('--frames', nargs=2, type=int, action='append', metavar=('FIRST', 'LAST'))
    p.add_argument('--off', help='the bake-only review (folder or samples.json) for ON - OFF')
    args = p.parse_args(argv)
    with open(os.path.join(REPO, 'HeroProfiles', args.rig + '.json'), encoding='utf-8') as fh:
        profile = json.load(fh)
    off = _load(args.off, args.body) if args.off else None
    got = report(_load(args.path, args.body), profile, args.chain, args.frames or [(0, 10 ** 6)], off)
    fmt = lambda v: '   missing' if v is None else '%10.1f' % v  # noqa: E731
    print('%s %s: joint bends (deg, 0 straight), turn of root -> tip since the frame before in its parent\'s frame%s'
          % (args.body, args.chain, ', ON - OFF per joint' if off is not None else ''))
    for k, h in got:
        line = '%5d bends %s  turn %s' % (k, ''.join(fmt(b) for b in h['bends']), fmt(h['turn']))
        if off is not None:
            diff = [None if a is None or b is None else a - b for a, b in zip(h['bends'], h['off_bends'] or [])]
            line += '  on-off %s' % (''.join(fmt(d) for d in diff) if h['off_bends'] is not None else '   missing')
        print(line)
    return 0


if __name__ == '__main__':
    sys.exit(main())
