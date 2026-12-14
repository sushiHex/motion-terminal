"""Where the belt meets the garment hung from it: what carries the belt there, and how deep the garment's top runs
into the belt's lower edge on a review take.

The probe (read-only: nothing is set or saved), with the editor up, from PowerShell:

    python Scripts/cloth_belt.py --hero ParagonGrux
    python Scripts/cloth_belt.py --hero ParagonGrux --measure <review dir> [<review dir> ...]   # no editor

The second reads renders already made with mocap_review.py --cloth-particles against the record the first wrote (the
review prints the same lines itself once the record exists).

For each panel of each clothing asset (cloth_attach: the connected pieces and the line each hangs from), it reads the
mesh's own render vertices in a box around that panel's attach line (UHeroDynamicsTools.SkinPoints, the non-cloth
sections, once per bone and weight threshold, so each vertex's weight on each bone is known to a bracket) and prints
CLOTH_BELT lines:
  bones  - per panel, the box's vertices by the bone that carries most of them, and how many the belt carries
  edge   - per lateral bin across the piece, the belt's lower edge where the garment hangs: its height and its back
           (inner) and front (outer) faces against the attach line, the garment at rest there, and the bones and weights
           of the edge's vertices: what an offset of the edge would have to move
The record (the belt's vertices with their weights, the bins, the reference transforms of the bones that carry them) is
written to Saved/MotionTerminalTests/belt_<Rig>.json; mocap_review.py reads it to measure the takes (report below).

The belt is the vertices the hub carries: the root of a chain parented to a body bone (Grux: 'belt' under the pelvis,
the rigid hub his straps and packs hang from), weighted at least BELT_SHARE to it. A strap or pack bone of that chain is
not the belt (it swings with the dynamics).

The measure (report): per frame, in the pelvis's frame placed at its reference pose (the cloth and the belt both ride
the pelvis, so their relation is read there), the garment's surface (its simulated particles interpolated over the
rows, sampled every SAMPLE_CM; the part between pinned particles left out: tucked into the belt is how it is attached)
against the belt's own vertices around each sample: how much of the garment lies inside the belt (cm^2) and how deep.

The flare (plan, --plan): the belt's vertices below its top edge across each piece's width turned outward about that
edge (hinge), the smallest angle that leaves none of the garment's skinned pose inside the belt while moving no belt
vertex more than FLARE_TIP_MAX_CM; the simulated overlap over recorded takes is reported beside it. --apply records it in the profile (secondary.belt_flare): the vertex offsets the
review and the dynamics drive set on the component (mt_drive.apply_offsets, UHeroDynamicsTools.SetVertexOffsets: an
external morph set, render-only; no asset is edited, the cloth's simulation, collision and skinned top row are not
touched).

    python Scripts/cloth_belt.py --hero ParagonGrux --plan <review dir> ... [--apply]      # no editor

The plate turn (--turn; the section 'the plate turn' below): the plate and the garment edge under it turned forward
together by one angle about the plate's hinge. Each angle's table (the plate tip's move, the bend, what it does to the
piece's lengths); --apply records one angle as the profile's secondary.plate_turn. mocap_review.py --cloth
'{"plate_turn": <deg>}' renders one without recording it.

    python Scripts/cloth_belt.py --hero ParagonGrux --turn 0 10 15 20 25                   # no editor
    python Scripts/cloth_belt.py --hero ParagonGrux --turn <deg> --apply

The plate yield (--yield; the section 'the plate yields to the thigh' below): per frame, the plate drawn at the least
angle at or above the plate turn's that keeps its lower half n garment thicknesses off the thigh cloth bodies. Read on
renders already made (the plate is drawn only); --apply records n as secondary.plate_yield, which the review and the
dynamics drive then draw every frame (morph sets per angle rung, UHeroDynamicsTools.SetVertexOffsetWeights).

    python Scripts/cloth_belt.py --hero ParagonGrux --yield 1 2 3 [--max <deg>] [--smooth <s>] <review dir> ...   # no editor
    python Scripts/cloth_belt.py --hero ParagonGrux --yield 2 --smooth 0.133 <review dir> --apply

--smooth s: on a known take (a review render of a baked clip) the per-frame angles are smoothed over +-s seconds, never
under them (smooth_track): the review computes the track from the take's bake-only (_nodyn) samples before the
render and the driver draws each output frame at the least clearing angle at or above it. A live drive (no known
future) draws the per-frame rule.
    python Scripts/cloth_belt.py --hero ParagonGrux --yield off --apply
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

THRESHOLDS = (0.0001, 0.1, 0.25, 0.5, 0.75, 0.9, 0.999)   # weight brackets the probe reads each bone at
BELT_SHARE = 0.5          # a vertex with this much of its weight on the hub's root is the belt's
BOX_SIDE_CM = 6.0         # the box around an attach line: past the piece's width each side,
BOX_UP_CM = 30.0          # above the attach line,
BOX_DOWN_CM = 30.0        # below it,
BOX_IN_CM = 15.0          # toward the body
BOX_OUT_CM = 20.0         # and away from it
BIN_CM = 2.0              # lateral bin width across the piece
EDGE_BAND_CM = 2.0        # a bin's vertices within this of its lowest belt vertex are its lower edge
ROW_GAP_CM = 1.5          # particles of a panel within this of each other's rest height are one row


def _sub(a, b):
    return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]


def _add(a, b):
    return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]


def _scale(a, s):
    return [a[0] * s, a[1] * s, a[2] * s]


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _qrot(q, v):
    x, y, z, w = q
    t = [2.0 * (y * v[2] - z * v[1]), 2.0 * (z * v[0] - x * v[2]), 2.0 * (x * v[1] - y * v[0])]
    return [v[0] + w * t[0] + (y * t[2] - z * t[1]), v[1] + w * t[1] + (z * t[0] - x * t[2]),
            v[2] + w * t[2] + (x * t[1] - y * t[0])]


def _conj(q):
    return [-q[0], -q[1], -q[2], q[3]]


def to_local(p, tm):
    """p (component space) in the frame of tm ([x, y, z, qx, qy, qz, qw])."""
    return _qrot(_conj(tm[3:]), _sub(p, tm[:3]))


def from_local(p, tm):
    return _add(_qrot(tm[3:], p), tm[:3])


def _stats(xs):
    return {'mean': round(sum(xs) / len(xs), 2), 'max': round(max(xs), 2), 'min': round(min(xs), 2)} if xs else None


# ---- the piece's own frame ------------------------------------------------------------------------------------------

def panel_frame(pts, comp, attach, pelvis_pos):
    """The frame a panel is read in, at the reference pose: origin the mean of its attach line, 'up' +Z, 'out' the
    horizontal from the pelvis to that origin (away from the body), 'lat' up x out. None for a panel with no attach
    particle or one hung straight below the pelvis."""
    top = [i for i in comp if i in attach]
    if not top:
        return None
    o = [sum(pts[i][k] for i in top) / len(top) for k in range(3)]
    d = _sub(o, pelvis_pos)
    n = math.hypot(d[0], d[1])
    if n < 1e-6:
        return None
    out = [d[0] / n, d[1] / n, 0.0]
    return {'origin': o, 'out': out, 'lat': [-out[1], out[0], 0.0], 'up': [0.0, 0.0, 1.0]}


def coords(p, fr):
    """(lat, out, up) of p in a panel frame."""
    d = _sub(p, fr['origin'])
    return _dot(d, fr['lat']), _dot(d, fr['out']), _dot(d, fr['up'])


def box(pts, comp, fr):
    """The probe's box around a panel's attach line, in its frame: [(lo, hi)] for lat, out, up."""
    lats = [coords(pts[i], fr)[0] for i in comp]
    return [(min(lats) - BOX_SIDE_CM, max(lats) + BOX_SIDE_CM), (-BOX_IN_CM, BOX_OUT_CM), (-BOX_DOWN_CM, BOX_UP_CM)]


def in_box(p, fr, bx):
    c = coords(p, fr)
    return all(lo <= v <= hi for v, (lo, hi) in zip(c, bx))


def aabb(frames_boxes):
    """The component-space axis-aligned box holding every panel box (what the editor filters the vertices to):
    [xmin, ymin, zmin, xmax, ymax, zmax]."""
    lo, hi = [math.inf] * 3, [-math.inf] * 3
    for fr, bx in frames_boxes:
        for a in bx[0]:
            for b in bx[1]:
                for c in bx[2]:
                    p = _add(fr['origin'], _add(_scale(fr['lat'], a), _add(_scale(fr['out'], b), _scale(fr['up'], c))))
                    lo = [min(lo[k], p[k]) for k in range(3)]
                    hi = [max(hi[k], p[k]) for k in range(3)]
    return [round(v, 3) for v in lo + hi]


def rows(pts, comp):
    """A panel's particles in rows by rest height, top first: [[index, ...]] (ROW_GAP_CM apart)."""
    order = sorted(comp, key=lambda i: -pts[i][2])
    out = []
    for i in order:
        if out and pts[out[-1][0]][2] - pts[i][2] <= ROW_GAP_CM:
            out[-1].append(i)
        else:
            out.append([i])
    return out


# ---- the weights, from the probe's brackets --------------------------------------------------------------------------

def weights(per_bone, thresholds=THRESHOLDS):
    """{vertex key (x, y, z): {bone: weight}} from per_bone {bone: [xyz flat list per threshold reached]}: a vertex
    present at thresholds[k] and not thresholds[k + 1] weighs the bracket's middle on that bone (1 at the last), the
    weights then normalised to sum 1."""
    out = {}
    for bone, levels in per_bone.items():
        top = {}
        for k, flat in enumerate(levels):
            for j in range(0, len(flat), 3):
                top[(flat[j], flat[j + 1], flat[j + 2])] = k
        for key, k in top.items():
            hi = thresholds[k + 1] if k + 1 < len(thresholds) else 1.0
            out.setdefault(key, {})[bone] = 1.0 if k == len(thresholds) - 1 else (thresholds[k] + hi) / 2.0
    for key, w in out.items():
        s = sum(w.values())
        out[key] = {b: round(v / s, 4) for b, v in w.items()}
    return out


def hub_roots(profile):
    """The roots of the chains hung from a body bone (secondary.parts: kind 'chain', parent a body role): the bones
    the belt is carried by."""
    roles = profile.get('roles') or {}
    body = {v for v in roles.values() if isinstance(v, str)} | set(roles.get('spine') or [])
    return sorted({p['root'] for p in (profile.get('secondary') or {}).get('parts') or []
                   if p.get('kind') == 'chain' and p.get('parent') in body and p.get('root')})


def dominant(w):
    return max(w.items(), key=lambda kv: kv[1])[0] if w else None


def edges(belt, fr, lat_lo, lat_hi, bin_cm=BIN_CM, band=EDGE_BAND_CM):
    """Per lateral bin from lat_lo to lat_hi: the belt's lower edge there, {'lat', 'up' (the lowest belt vertex), 'inner',
    'outer' (the least and most outward of the vertices within `band` above it), 'verts' (their indices into belt)}.
    belt: [{'p': [x, y, z]}]; a bin with no belt vertex is left out."""
    cs = [coords(v['p'], fr) for v in belt]
    out = []
    n = max(1, int(math.ceil((lat_hi - lat_lo) / bin_cm)))
    for b in range(n):
        lo = lat_lo + b * bin_cm
        ids = [j for j, c in enumerate(cs) if lo <= c[0] < lo + bin_cm]
        if not ids:
            continue
        z = min(cs[j][2] for j in ids)
        edge = [j for j in ids if cs[j][2] <= z + band]
        out.append({'lat': round(lo + bin_cm / 2.0, 3), 'up': round(z, 3),
                    'inner': round(min(cs[j][1] for j in edge), 3), 'outer': round(max(cs[j][1] for j in edge), 3),
                    'verts': edge})
    return out


# ---- the garment's column at a height --------------------------------------------------------------------------------

HOLE_SHARE = 2.0          # a gap in a row this x the piece's median gap is a hole (a notch cut in the cloth's edge)


def hole_cm(panel_rows, rest_lat):
    """The lateral gap past which a row has no cloth between two particles: HOLE_SHARE x the median gap of the
    panel's rows (Grux_APEX's front piece: its top two rows have 18.8 cm between their middle particles, where the
    others are 2-6 cm apart: the notch its top edge is cut with), None for rows of one particle."""
    gaps = []
    for r in panel_rows:
        ls = sorted(rest_lat[i] for i in r)
        gaps += [b - a for a, b in zip(ls, ls[1:])]
    if not gaps:
        return None
    gaps.sort()
    return HOLE_SHARE * gaps[len(gaps) // 2]


def _row_at(row_pts, lat, hole=None):
    """The point of one row at rest lateral `lat`: row_pts [(rest lat, point)] sorted by rest lat; None off its span or
    in a gap wider than `hole`."""
    if not row_pts or lat < row_pts[0][0] - 1e-6 or lat > row_pts[-1][0] + 1e-6:
        return None
    for l0, p0 in row_pts:
        if abs(l0 - lat) <= 1e-6:
            return list(p0)               # on a particle (a notch's own edge included)
    for (l0, p0), (l1, p1) in zip(row_pts, row_pts[1:]):
        if l0 - 1e-6 <= lat <= l1 + 1e-6:
            if hole is not None and l1 - l0 > hole:
                return None
            t = 0.0 if l1 - l0 < 1e-9 else (lat - l0) / (l1 - l0)
            return [p0[k] + (p1[k] - p0[k]) * t for k in range(len(p0))]
    return list(row_pts[0][1])


def column(panel_rows, rest_lat, pts, lat, hole=None):
    """The garment's column at rest lateral `lat`: its points now, one per row, top first ([lat, out, up] in the piece
    frame); pts: the particles in those coordinates, by index; rest_lat: {particle: rest lateral}; hole: hole_cm's. It
    starts at the first row with cloth at `lat` (below a notch, its top is that row) and ends at the first row without."""
    chain = []
    for r in panel_rows:
        got = _row_at(sorted((rest_lat[i], pts[i]) for i in r), lat, hole)
        if got is None:
            if chain:
                break
            continue
        chain.append(got)
    return chain


def crossings(panel_rows, rest_lat, pts, lat, up, hole=None):
    """Where the garment's column at rest lateral `lat` (column) passes height `up`: [(lateral, outward)] now, every
    crossing (a column folded back up crosses more than once); [] when it does not reach that height."""
    chain = column(panel_rows, rest_lat, pts, lat, hole)
    out = []
    for a, b in zip(chain, chain[1:]):
        if (a[2] - up) * (b[2] - up) <= 0.0 and abs(a[2] - b[2]) > 1e-9:
            t = (a[2] - up) / (a[2] - b[2])
            out.append((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t))
    return out


def column_out(panel_rows, rest_lat, pts, lat, up, hole=None):
    """The outward position of the column's first crossing of height `up` (crossings), or None."""
    got = crossings(panel_rows, rest_lat, pts, lat, up, hole)
    return got[0][1] if got else None


def depth(col, e, side, th):
    """How far a column at `col` (outward) with thickness th runs into an edge e on its `side` ('behind' / 'front'; a
    garment already 'through' the edge at rest is read as behind it, its rest depth then > 0)."""
    return e['outer'] - (col - th) if side == 'front' else col + th - e['inner']


def side_at_rest(col, e, th):
    """'behind' or 'front': which side of the belt edge the garment hangs at rest (the nearer face); 'through' when
    it already lies inside the edge's thickness."""
    if col + th <= e['inner']:
        return 'behind'
    if col - th >= e['outer']:
        return 'front'
    return 'through'


# ---- posing the belt -------------------------------------------------------------------------------------------------

def pose(v, ref_tms, tms):
    """A vertex (reference pose, component space) skinned linearly by its weights to this frame's bones; None when
    a weighting bone is not sampled."""
    acc = [0.0, 0.0, 0.0]
    for bone, w in v['w'].items():
        if bone not in tms or bone not in ref_tms:
            return None
        acc = _add(acc, _scale(from_local(to_local(v['p'], ref_tms[bone]), tms[bone]), w))
    return acc


# ---- the garment through the belt ------------------------------------------------------------------------------------
#
# Round 15's first measure read each bin's lower edge against the garment's column at the edge's height, and scored a
# column 43.6 cm in front of the plate as 46 cm "into" it (the walk, frame 18: the front piece's left edge swung forward
# and in, across the plate's lateral, far below and in front of it). Where a sheet passes the plate is where its
# surface lies inside the plate's material, so the measure is that: the garment's surface, sampled every SAMPLE_CM,
# against the belt's own vertices around each sample.

SAMPLE_CM = 1.0           # the garment's surface sampled this finely (a sample inside the belt is about 1 cm^2 of it)
WINDOW_CM = 1.5           # belt vertices within this, sideways and in height, of a sample are the belt there
SLAB_GAP_CM = 2.0         # belt vertices there farther apart than this along 'out' are separate layers (plate, band)
REACH_CM = 3.0            # the surface is sampled from this below the belt's lowest vertex to this above its highest
KINEMATIC_CM = 0.1        # a particle painted under this is held kinematic (cloth_attach.KINEMATIC_CM)


def surface(panel_rows, rest_lat, pts, up_lo, up_hi, hole=None, step=SAMPLE_CM, pinned=()):
    """The garment's surface between heights up_lo and up_hi: points ([lat, out, up], the piece frame) every `step`
    along each column (column), the columns every `step` of rest lateral. pinned: the particles held kinematic; the
    surface between pinned particles only is left out (it never moves: where the art tucks it into the belt is how the
    garment is attached, not a fault)."""
    lats = sorted(rest_lat.values())
    lo, hi = lats[0], lats[-1]
    pin = set(pinned)
    tagged = {i: list(p[:3]) + [1.0 if i in pin else 0.0] for i, p in pts.items()}
    out = []
    for k in range(int((hi - lo) / step) + 2):
        chain = column(panel_rows, rest_lat, tagged, min(hi, lo + k * step), hole)
        for a, b in zip(chain, chain[1:]):
            if max(a[2], b[2]) < up_lo or min(a[2], b[2]) > up_hi or min(a[3], b[3]) > 0.999:
                continue
            n = max(1, int(math.ceil(math.dist(a[:3], b[:3]) / step)))
            for j in range(n + 1):
                t = j / float(n)
                p = [a[c] + (b[c] - a[c]) * t for c in range(3)]
                if up_lo <= p[2] <= up_hi:
                    out.append(p)
    return out


def grid(cs):
    """Belt points ([lat, out, up]) hashed by whole-cm lateral and height cells, for into()."""
    g = {}
    for c in cs:
        g.setdefault((int(math.floor(c[0])), int(math.floor(c[2]))), []).append(c)
    return g


def into(p, g, th, window=WINDOW_CM, gap=SLAB_GAP_CM):
    """How deep a garment sample p lies inside the belt (cm), or None outside it: the belt there is its vertices
    within `window` of p sideways and in height, split into layers along 'out' wherever two are more than `gap`
    apart; inside a layer is between its least and most outward vertex widened by the thickness each side, and the
    depth is the nearer way out."""
    outs = []
    for i in range(int(math.floor(p[0] - window)), int(math.floor(p[0] + window)) + 1):
        for j in range(int(math.floor(p[2] - window)), int(math.floor(p[2] + window)) + 1):
            for c in g.get((i, j), ()):
                if abs(c[0] - p[0]) <= window and abs(c[2] - p[2]) <= window:
                    outs.append(c[1])
    if not outs:
        return None
    outs.sort()
    best, lo = None, outs[0]
    for a, b in zip(outs, outs[1:] + [math.inf]):
        if b - a > gap:
            d = min(p[1] - (lo - th), (a + th) - p[1])
            if d > 0.0 and (best is None or d > best):
                best = d
            lo = b
    return best


# ---- the flare: the belt below the attach line turned outward --------------------------------------------------------

FLARE_FALLOFF_CM = 5.0    # the turn fades to nothing this far past the piece's width
FLARE_STEP_DEG = 1.0      # the angles plan() tries,
FLARE_MAX_DEG = 24.0      # up to this


def flare_weight(lat, lo, hi, falloff=FLARE_FALLOFF_CM):
    """1 across the piece's width [lo, hi], fading linearly to 0 `falloff` past either side."""
    d = max(lo - lat, lat - hi, 0.0)
    return max(0.0, 1.0 - d / falloff) if falloff > 0 else (1.0 if d == 0.0 else 0.0)


HINGE_BAND_CM = 2.0      # the belt's vertices within this of its top edge are where it holds to the body


def hinge(pan):
    """(out, up) of the line the belt's front turns about, in the piece frame: its top edge across the piece's width
    (the highest belt vertex there) at the belt's back face (the least outward vertex within HINGE_BAND_CM of that
    top), where it holds to the body. None for a piece with no belt."""
    lats = list(pan['rest_lat'].values())
    lo, hi = min(lats), max(lats)
    cs = [coords(v['p'], pan['frame']) for v in pan['belt']]
    cs = [c for c in cs if lo <= c[0] <= hi]
    if not cs:
        return None
    top = max(c[2] for c in cs)
    return min(c[1] for c in cs if c[2] >= top - HINGE_BAND_CM), top


def flared(c, deg, pivot=(0.0, 0.0)):
    """A belt point (lat, out, up) of the piece frame turned outward by `deg` about the lateral axis through pivot
    (out, up): below the pivot it swings out, its distance to the axis kept; at or above it, unchanged."""
    if c[2] >= pivot[1] or deg == 0.0:
        return list(c)
    t = math.radians(deg)
    o, u = c[1] - pivot[0], c[2] - pivot[1]
    return [c[0], pivot[0] + o * math.cos(t) - u * math.sin(t), pivot[1] + o * math.sin(t) + u * math.cos(t)]


def flare_offsets(record, angles):
    """The flare as vertex offsets: [(position, offset)] in component space at the reference pose, for every belt
    vertex of each flared piece (angles: {'<asset>/<panel>': degrees}) below its hinge and within its width plus the
    falloff; a vertex two pieces would move is moved by the first."""
    seen, out = set(), []
    for asset, panels in sorted(record['assets'].items()):
        for pan in panels:
            deg = float(angles.get('%s/%d' % (asset, pan['panel']), 0.0))
            piv = hinge(pan)
            if deg == 0.0 or piv is None:
                continue
            fr = pan['frame']
            lats = list(pan['rest_lat'].values())
            lo, hi = min(lats), max(lats)
            for v in pan['belt']:
                key = tuple(v['p'])
                c = coords(v['p'], fr)
                w = flare_weight(c[0], lo, hi)
                if key in seen or c[2] >= piv[1] or w <= 0.0:
                    continue
                f = flared(c, deg * w, piv)
                d_out, d_up = f[1] - c[1], f[2] - c[2]
                off = [fr['out'][k] * d_out + fr['up'][k] * d_up for k in range(3)]
                seen.add(key)
                out.append((list(v['p']), [round(x, 4) for x in off]))
    return out


def _thickness(samples, asset, given):
    if given is not None:
        return given
    return next((float(a['authored']['thickness']) for s in samples
                 for a in (s.get('cloth_state') or {}).get('assets') or []
                 if a.get('name') == asset and (a.get('authored') or {}).get('thickness') is not None), 1.0)


def lower_half(pan):
    """The belt vertices of a piece's plate's lower half (indices into pan['belt']): the plate is the belt below its
    hinge across the piece's width and the falloff (what a flare turns), its lower half below the height midway between
    the hinge and the plate's lowest vertex. Empty for a piece with no belt below a hinge."""
    piv = hinge(pan)
    if piv is None:
        return []
    lats = list(pan['rest_lat'].values())
    lo, hi = min(lats), max(lats)
    cs = [coords(v['p'], pan['frame']) for v in pan['belt']]
    plate = [j for j, c in enumerate(cs) if c[2] < piv[1] and flare_weight(c[0], lo, hi) > 0.0]
    if not plate:
        return []
    mid = (piv[1] + min(cs[j][2] for j in plate)) / 2.0
    return [j for j in plate if cs[j][2] < mid]


def plate(pan):
    """The belt vertices of a piece's plate (indices into pan['belt']): below its hinge across the piece's width and
    the falloff, what a flare turns (lower_half's plate). Empty without one."""
    piv = hinge(pan)
    if piv is None:
        return []
    lats = list(pan['rest_lat'].values())
    lo, hi = min(lats), max(lats)
    return [j for j, v in enumerate(pan['belt']) for c in (coords(v['p'], pan['frame']),)
            if c[2] < piv[1] and flare_weight(c[0], lo, hi) > 0.0]


# ---- what of the plate the garment hides --------------------------------------------------------------------------
#
# Round 18 (#90): the measure above counts garment samples inside the plate's material widened by the collision
# thickness each side, so a garment lying just behind the plate's back face counts as "through" it. At a 20 deg turn
# that read 44.8 cm^2 on the Charleston while the frames show the plate whole in front of the cloth. What the eye sees
# from the front is the plate's front surface, and whether cloth lies in front of it: per 1 cm cell of the plate's
# height and width (the piece frame), its most outward vertex is its front; the cell is hidden when a garment sample
# within VIEW_CM sideways and in height lies further out than it.

VIEW_CM = 1.0             # garment samples this near a plate cell, sideways and in height, are in front of it or not


def front_cells(points):
    """The front of a set of belt points ([lat, out, up]): per whole-cm (lat, up) cell, its most outward point."""
    cells = {}
    for c in points:
        key = (int(math.floor(c[0])), int(math.floor(c[2])))
        if key not in cells or c[1] > cells[key][1]:
            cells[key] = c
    return cells


def hidden(cells, cloth_grid, window=VIEW_CM):
    """How many front cells have a garment sample (cloth_grid: grid of [lat, out, up]) within window sideways and in
    height further out than the cell's front."""
    n = 0
    for c in cells.values():
        found = False
        for i in range(int(math.floor(c[0] - window)), int(math.floor(c[0] + window)) + 1):
            for j in range(int(math.floor(c[2] - window)), int(math.floor(c[2] + window)) + 1):
                for q in cloth_grid.get((i, j), ()):
                    if abs(q[0] - c[0]) <= window and abs(q[2] - c[2]) <= window and q[1] > c[1]:
                        found = True
                        break
                if found:
                    break
            if found:
                break
        n += 1 if found else 0
    return n


def frame_angle(s, piece, frame_angles=None):
    """The angle piece '<asset>/<panel>' was drawn at on a sample's frame, when it varies by frame. frame_angles given
    ({'pieces': [...], 'k': {k: deg}}: a rule read on a render): its angle for a piece it names, else None; {} reads
    every frame at the render's one angle. Not given: the driver's record on the sample ('plate_yield': {'deg',
    'pieces'}) for a piece it names, else None (the render's one angle). The plate is drawn as a blend of rungs, read
    here as one rigid turn: within 0.04 cm of the drawn shape for a 40 cm plate and rungs 5 deg apart."""
    if frame_angles is not None:
        got = (frame_angles.get('k') or {}).get(s.get('k'))
        return float(got) if got is not None and piece in (frame_angles.get('pieces') or []) else None
    got = s.get('plate_yield')
    if isinstance(got, dict) and got.get('deg') is not None and piece in (got.get('pieces') or []):
        return float(got['deg'])
    return None


def _frames(samples, record, asset, pan, degs, th, key='sim_xyz', frame_angles=None):
    """Per sampled frame, per flare angle in degs: (count of garment samples inside the belt, the deepest, the same two
    for the plate's lower half alone, then the front cells of the plate's lower half the garment hides and how many it
    has, and the same two for the whole plate). Yields (frame k, {deg: (count, depth or None, lower count, lower depth
    or None, lower hidden, lower cells, plate hidden, plate cells)}) or (k, None) for a frame a belt bone was not
    sampled on. key 'xyz' reads the garment's skinned pose (where the art hangs it) instead of the simulation's. The
    first of degs (the rendered angle) is read at the frame's own angle where it has one (frame_angle), the entry
    still keyed by degs[0]."""
    pelvis, ref_tms, fr = record['pelvis'], record['ref_tms'], pan['frame']
    rest_lat = {int(k): v for k, v in pan['rest_lat'].items()}
    lats = list(rest_lat.values())
    lo, hi = min(lats), max(lats)
    base = [coords(v['p'], fr) for v in pan['belt']]
    piv = hinge(pan) or (0.0, 0.0)
    low = set(lower_half(pan))
    whole = set(plate(pan))
    for s in samples:
        st = next((a for a in (s.get('cloth_state') or {}).get('assets') or [] if a.get('name') == asset), None)
        tms = s.get('tm') or {}
        if not st or not st.get('sim_xyz') or pelvis not in tms:
            continue
        if any(b not in tms or b not in ref_tms for v in pan['belt'] for b in v['w']):
            yield s.get('k'), None
            continue
        sim = [st[key][i:i + 3] for i in range(0, len(st[key]), 3)]

        def placed(p):
            # into the pelvis's frame, then out at its reference pose: the relation, not the take's travel
            return coords(from_local(to_local(p, tms[pelvis]), ref_tms[pelvis]), fr)
        sim_c = {i: placed(sim[i]) for i in rest_lat}
        md = st.get('max_distance') or []
        pinned = [i for i in rest_lat if i < len(md) and md[i] < KINEMATIC_CM]
        got = {}
        own = frame_angle(s, '%s/%d' % (asset, pan['panel']), frame_angles)
        for label in degs:
            deg = own if own is not None and label == degs[0] and label != 0.0 else label
            belt = []
            for v, c in zip(pan['belt'], base):
                f = flared(c, deg * flare_weight(c[0], lo, hi), piv)
                p = _add(fr['origin'], _add(_scale(fr['lat'], f[0]), _add(_scale(fr['out'], f[1]),
                                                                          _scale(fr['up'], f[2]))))
                belt.append(placed(pose({'p': p, 'w': v['w']}, ref_tms, tms)))
            if not belt:
                got[label] = (0, None, 0, None, 0, 0, 0, 0)
                continue
            g = grid(belt)
            gl = grid([c for j, c in enumerate(belt) if j in low])
            ups = [c[2] for c in belt]
            pts = surface(pan['rows'], rest_lat, sim_c, min(ups) - REACH_CM, max(ups) + REACH_CM, pan.get('hole_cm'),
                          pinned=pinned)
            ds = [d for d in (into(p, g, th) for p in pts) if d is not None]
            dl = [d for d in (into(p, gl, th) for p in pts) if d is not None] if low else []
            gc = grid(pts)
            fl = front_cells([c for j, c in enumerate(belt) if j in low])
            fw = front_cells([c for j, c in enumerate(belt) if j in whole])
            got[label] = (len(ds), max(ds) if ds else None, len(dl), max(dl) if dl else None,
                          hidden(fl, gc), len(fl), hidden(fw, gc), len(fw))
        yield s.get('k'), got


def report(samples, record, thickness_cm=None, angles=None, frame_angles=None):
    """Per asset and piece of the record, over samples carrying the garment's particles (cloth_state with sim_xyz),
    the belt flared as `angles` says ({'<asset>/<panel>': degrees}, the profile's secondary.belt_flare as rendered):
    {asset: [{'panel', 'angle_deg', 'sampled', 'frames', 'into_frames' (frames with any of the garment inside the
    belt), 'area_cm2' (stats over the frames: the garment's samples inside it, ~1 cm^2 each), 'depth_cm' (stats over
    the frames that have any: the deepest sample), 'worst': {'frame', 'cm'}, 'unposed'}]}. thickness_cm: the collision
    thickness, else each asset's authored one (1 cm without). A flared piece's frames are read at their own angle where
    they have one (frame_angle: frame_angles {'pieces', 'k': {k: deg}}, else the plate yield the driver recorded on
    the sample; {} reads the render's one angle throughout); 'angle_range_deg' says the range. Empty without a
    record."""
    out = {}
    if not record:
        return out
    angles = angles or {}
    for asset, panels in record['assets'].items():
        th = _thickness(samples, asset, thickness_cm)
        rows_out = []
        for pan in panels:
            deg = float(angles.get('%s/%d' % (asset, pan['panel']), 0.0))
            degs = [deg] if deg == 0.0 else [deg, 0.0]
            acc = {d: {'area': [], 'depths': [], 'worst': None, 'low': [], 'low_depths': [], 'low_worst': None,
                       'hid_low': [], 'cells_low': [], 'hid_plate': [], 'cells_plate': [], 'hid_worst': None}
                   for d in degs}
            unposed, seen, drawn = 0, 0, []
            for s in samples:
                own = frame_angle(s, '%s/%d' % (asset, pan['panel']), frame_angles) if deg != 0.0 else None
                if own is not None:
                    drawn.append(own)
            for k, got in _frames(samples, record, asset, pan, degs, th, frame_angles=frame_angles):
                seen += 1
                if got is None:
                    unposed += 1
                    continue
                for d in degs:
                    n, dep, nl, dl, hl, cl, hp, cp = got[d]
                    a = acc[d]
                    a['area'].append(n)
                    a['low'].append(nl)
                    a['hid_low'].append(hl)
                    a['cells_low'].append(cl)
                    a['hid_plate'].append(hp)
                    a['cells_plate'].append(cp)
                    if hl and (a['hid_worst'] is None or hl > a['hid_worst']['cm2']):
                        a['hid_worst'] = {'frame': k, 'cm2': hl}
                    if dep is not None:
                        a['depths'].append(dep)
                        if a['worst'] is None or dep > a['worst']['cm']:
                            a['worst'] = {'frame': k, 'cm': round(dep, 2)}
                    if dl is not None:
                        a['low_depths'].append(dl)
                        if a['low_worst'] is None or dl > a['low_worst']['cm']:
                            a['low_worst'] = {'frame': k, 'cm': round(dl, 2)}

            def summary(a):
                return {'frames': len(a['area']), 'into_frames': sum(1 for n in a['area'] if n),
                        'area_cm2': _stats(a['area']), 'depth_cm': _stats(a['depths']), 'worst': a['worst'],
                        'lower': {'into_frames': sum(1 for n in a['low'] if n), 'area_cm2': _stats(a['low']),
                                  'depth_cm': _stats(a['low_depths']), 'worst': a['low_worst']},
                        # what the eye sees from the front: the plate's front cells with cloth further out
                        'hidden': {'frames': sum(1 for n in a['hid_low'] if n), 'lower_cm2': _stats(a['hid_low']),
                                   'lower_share': _stats([h / float(c) for h, c in zip(a['hid_low'], a['cells_low'])
                                                          if c]),
                                   'lower_cells': _stats(a['cells_low']), 'plate_cm2': _stats(a['hid_plate']),
                                   'plate_frames': sum(1 for n in a['hid_plate'] if n), 'worst': a['hid_worst']}}
            row = dict(summary(acc[deg]), panel=pan['panel'], angle_deg=deg, sampled=seen, unposed=unposed,
                       angle_range_deg=[round(min(drawn), 2), round(max(drawn), 2)] if drawn else [deg, deg])
            if deg != 0.0:
                row['authored'] = summary(acc[0.0])         # the belt as the art has it: the before
            rows_out.append(row)
        out[asset] = rows_out
    return out


def format_report(name, rep):
    """Text lines of report for one body."""
    def part(s):
        a, d, w = s['area_cm2'] or {}, s['depth_cm'] or {}, s['worst'] or {}
        lo = s['lower']
        la, ld, lw = lo['area_cm2'] or {}, lo['depth_cm'] or {}, lo['worst'] or {}
        hd = s.get('hidden') or {}
        hl, hs, hp = hd.get('lower_cm2') or {}, hd.get('lower_share') or {}, hd.get('plate_cm2') or {}
        return ('hides the plate\'s lower half (cloth in front of it) on %s of %d frames, %s cm^2 mean / %s max (%s%% of '
                'its %s cm^2 front, mean), worst frame %s; hides the whole plate %s cm^2 mean / %s max; '
                'through the plate\'s lower half on %d frames, %s cm^2 mean / %s max, deepest %s cm (frame %s); '
                'through the belt anywhere on %d frames, %s cm^2 mean / %s max, deepest %s cm (frame %s)' % (
                    hd.get('frames'), s['frames'], hl.get('mean'), hl.get('max'),
                    round(100.0 * hs['mean'], 1) if hs.get('mean') is not None else None,
                    (hd.get('lower_cells') or {}).get('mean'), (hd.get('worst') or {}).get('frame'),
                    hp.get('mean'), hp.get('max'),
                    lo['into_frames'], la.get('mean'), la.get('max'), ld.get('max'), lw.get('frame'),
                    s['into_frames'], a.get('mean'), a.get('max'), d.get('max'), w.get('frame')))
    lines = []
    for asset, panels in sorted(rep.items()):
        for p in panels:
            rng = p.get('angle_range_deg') or [p['angle_deg'], p['angle_deg']]
            lines.append('%s belt vs cloth %s panel %d, plate at %.1f to %.1f deg: the cloth %s%s' % (
                name, asset, p['panel'], rng[0], rng[1], part(p),
                '; %d frames unposed (a belt bone not sampled)' % p['unposed'] if p['unposed'] else ''))
            if p.get('authored'):
                lines.append('%s belt vs cloth %s panel %d, the belt as authored (0 deg): the cloth %s' % (
                    name, asset, p['panel'], part(p['authored'])))
    return lines


FLARE_TIP_MAX_CM = 6.0   # the most any belt vertex may move: a plate angled out, not displaced (round 15: the 24 deg
                         # the simulated overlap once asked for moved the buckle's tip 16 cm, no fix)


def tip_cm(record, key, deg):
    """How far the flare `deg` moves the belt vertex it moves most (its plate's tip), cm."""
    offs = flare_offsets(record, {key: deg})
    return max((math.sqrt(sum(x * x for x in o)) for _p, o in offs), default=0.0)


def plan(runs, record, thickness_cm=None, step=FLARE_STEP_DEG, most=FLARE_MAX_DEG, tip_max=FLARE_TIP_MAX_CM):
    """The flare per piece from recorded takes (runs: [(name, samples)]), every angle 0, step, ... most tried. The
    flare is chosen on the garment's skinned pose (where the art hangs it, the thickness included: 'rest_area'): the
    smallest angle that leaves none of it inside the belt, of those that move no belt vertex more than tip_max; when
    none clears it, the bounded angle that leaves the least ('cleared' False); none when the art clears already. The
    simulated garment inside the belt ('area_mean' over all the frames) is reported beside each angle and never picks
    it: round 15 measured that what a turn of the plate cannot remove there (the thighs push the top span through the
    plate's sides) would otherwise choose a 24 deg turn. {'<asset>/<panel>': {'angle_deg', 'cleared', 'tip_cm',
    'table': [{'deg', 'tip_cm', 'rest_area', 'area_mean', 'into_frames', 'frames', 'depth_max'}]}}."""
    degs = [round(k * step, 4) for k in range(int(most / step) + 1)]
    out = {}
    for asset, panels in sorted(record['assets'].items()):
        for pan in panels:
            acc = {d: {'area': 0, 'into': 0, 'frames': 0, 'depth': None, 'rest': None, 'low': 0} for d in degs}
            for _name, samples in runs:
                th = _thickness(samples, asset, thickness_cm)
                for _k, got in _frames(samples[:1], record, asset, pan, degs, th, key='xyz'):
                    for d, (n, _dep, _nl, _dl, *_seen) in (got or {}).items():
                        if acc[d]['rest'] is None:
                            acc[d]['rest'] = n
                for _k, got in _frames(samples, record, asset, pan, degs, th):
                    if got is None:
                        continue
                    for d, (n, dep, nl, _dl, *_seen) in got.items():
                        a = acc[d]
                        a['area'] += n
                        a['low'] += nl
                        a['into'] += 1 if n else 0
                        a['frames'] += 1
                        if dep is not None and (a['depth'] is None or dep > a['depth']):
                            a['depth'] = dep
            key = '%s/%d' % (asset, pan['panel'])
            table = [{'deg': d, 'tip_cm': round(tip_cm(record, key, d), 2), 'rest_area': acc[d]['rest'],
                      'lower_mean': round(acc[d]['low'] / float(acc[d]['frames']), 2) if acc[d]['frames'] else None,
                      'area_mean': round(acc[d]['area'] / float(acc[d]['frames']), 2) if acc[d]['frames'] else None,
                      'into_frames': acc[d]['into'], 'frames': acc[d]['frames'],
                      'depth_max': round(acc[d]['depth'], 2) if acc[d]['depth'] is not None else None} for d in degs]
            bounded = [r for r in table if r['tip_cm'] <= tip_max and r['rest_area'] is not None]
            angle, cleared = 0.0, True
            if bounded and bounded[0]['rest_area']:
                clear = [r for r in bounded if r['rest_area'] == 0]
                if clear:
                    angle = clear[0]['deg']
                else:
                    least = min(bounded, key=lambda r: (r['rest_area'], r['deg']))
                    angle = least['deg'] if least['rest_area'] < bounded[0]['rest_area'] else 0.0
                    cleared = False
            out[key] = {'angle_deg': angle, 'cleared': cleared,
                        'tip_cm': next(r['tip_cm'] for r in table if r['deg'] == angle), 'table': table}
    return out


# ---- the plate turn: the plate and the garment edge under it turned forward together --------------------------------
#
# Round 10 (#90): rotating the plate alone cannot clear the cloth, because the garment's attach corners stay where the
# thighs travel (their skinned spots 6 cm inside the thigh on the walk, 11-12 cm on the Charleston). The plate turn moves
# both by one angle theta about the plate's hinge: the plate through the flare's render offset (flare_offsets at theta),
# and the garment piece under it through its particles' animation targets (UHeroDynamicsTools.SetClothParticleOffsets:
# each particle driven as if its rest position were moved, no asset edited). The garment's move is an isometric bend:
# every column of the piece is the same curve in the (out, up) plane, each particle keeping its distance down the column:
#   - above the attach line (depth s <= 0) the column is turned rigidly by theta about the hinge, as the plate is;
#   - over the bend span, depth 0 .. L, the column's turn eases from theta to 0 (smoothstep of s / L);
#   - below L it hangs straight down again, as authored, carried forward (and lifted) by where the bend left it.
# L is the depth the plate reaches below the attach line (its lowest vertex): the part of the garment in the plate's
# shadow. A particle off the column's line (out != 0) keeps its offset along the column's turned normal. Lateral edges
# keep their lengths exactly and every column its arc length; an edge across the bend becomes the chord of its arc.

TURN_MAX_DEG = 30.0          # the most a recorded profile value may turn (Grux: the plate tip moves 20.5 cm at it; a
                             # plate resting on the cloth would sit at 33 deg median, rejected in round 10)
TURN_OVERRIDE_MAX_DEG = 60.0  # an experiment's override: the flare's tip cap lifted, the tip printed every run
TURN_STEPS = 400             # integration steps over the bend span
PAIR_CM = 15.0               # without the mesh's triangles, every particle pair this close stands in for its edges


def panel_edges(indices, comp):
    """The unique edges ([a, b], a < b) of the triangles (flat index list) with all three corners in comp."""
    keep, out = set(comp), set()
    for t in range(0, len(indices) - 2, 3):
        tri = indices[t:t + 3]
        if all(i in keep for i in tri):
            for a, b in ((tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0])):
                out.add((min(a, b), max(a, b)))
    return [list(e) for e in sorted(out)]


def bend_span(pan):
    """The bend span L (cm): how far below the attach line the piece's plate reaches (its lowest vertex; the plate as
    lower_half reads it), 0 for a plate that ends above it; None for a piece with no plate."""
    piv = hinge(pan)
    if piv is None:
        return None
    lats = list(pan['rest_lat'].values())
    lo, hi = min(lats), max(lats)
    ups = [c[2] for c in (coords(v['p'], pan['frame']) for v in pan['belt'])
           if c[2] < piv[1] and flare_weight(c[0], lo, hi) > 0.0]
    return max(0.0, -min(ups)) if ups else None


def _ease(x):
    x = min(1.0, max(0.0, x))
    return x * x * (3.0 - 2.0 * x)


BENDS = ('vertical', 'plane')   # below the span: hanging straight down where the bend left it, or back on its own plane


def turn_phi(theta, s, span, beta=0.0):
    """The column's added turn (radians) at depth s below the attach line: theta at and above it, easing to 0 over the
    bend span, 0 below; beta (the 'plane' bend) adds a backward turn of beta sin^2(pi s / span) over the span, the
    S that brings the column back onto its authored plane by the span's end."""
    if s <= 0.0:
        return theta
    if span <= 0.0 or s >= span:
        return 0.0
    x = s / span
    return theta * (1.0 - _ease(x)) - beta * math.sin(math.pi * x) ** 2


def return_beta(deg, pivot, span, steps=TURN_STEPS):
    """The 'plane' bend's backward turn (radians): the beta that leaves the turned column on its authored plane (out
    0) at the end of the span (bisection; 0 for no turn or no span)."""
    if not deg or span <= 0.0:
        return 0.0
    lo, hi = 0.0, math.pi
    for _ in range(60):
        mid = (lo + hi) / 2.0
        if column_point(span, deg, pivot, span, steps, mid)[0] > 0.0:
            lo = mid
        else:
            hi = mid
    return (lo + hi) / 2.0


def column_point(s, deg, pivot, span, steps=TURN_STEPS, beta=0.0):
    """(out, up, phi) of the turned reference column (the line out = 0 of the piece frame) at depth s: its attach
    point turned about pivot (out, up) by deg, then integrated down by arc length."""
    theta = math.radians(deg)
    a = flared([0.0, 0.0, 0.0], deg, pivot) if deg else [0.0, 0.0, 0.0]
    if s <= 0.0:
        return a[1] + s * math.sin(theta), a[2] - s * math.cos(theta), theta
    top = min(s, span)
    o, u = a[1], a[2]
    if top > 0.0:
        n = max(2, int(steps * top / max(span, 1e-9)) // 2 * 2)
        h = top / n
        so = sum((1 if k in (0, n) else 4 if k % 2 else 2) * math.sin(turn_phi(theta, k * h, span, beta))
                 for k in range(n + 1))
        su = sum((1 if k in (0, n) else 4 if k % 2 else 2) * math.cos(turn_phi(theta, k * h, span, beta))
                 for k in range(n + 1))
        o += so * h / 3.0
        u -= su * h / 3.0
    if s > top:
        u -= s - top
    return o, u, turn_phi(theta, s, span, beta)


def turned(c, deg, pivot, span, beta=0.0):
    """A garment point (lat, out, up) of the piece frame under the plate turn: ([lat, out, up], phi radians)."""
    o, u, phi = column_point(-c[2], deg, pivot, span, beta=beta)
    return [c[0], o + c[1] * math.cos(phi), u + c[1] * math.sin(phi)], phi


def _rest(pan):
    return {int(k): (pan['rest_lat'][k], pan['rest_out'][k], pan['rest_up'][k]) for k in pan['rest_lat']}


def turn_table(pan, deg, span=None, beta=0.0):
    """What the bend does to the piece's own lengths at deg (the solver's constraints keep their authored rest
    lengths; the targets move): over its edges (the mesh's triangles, else every pair within PAIR_CM, 'by' says
    which), the most compressed and most stretched relative change of length; over pairs from the top row (where the
    tethers anchor) to every particle, the most a straight distance grows (cm: a tether pulled taut by that much; an
    arc-length tether keeps its length); the most any particle moves, the hem's move (out, up) and the column's
    turn range (deg: its most forward and most backward lean)."""
    piv = hinge(pan)
    span = bend_span(pan) if span is None else span
    rest = _rest(pan)
    new = {i: turned(c, deg, piv, span, beta)[0] for i, c in rest.items()}
    phis = [math.degrees(turn_phi(math.radians(deg), span * k / 200.0, span, beta)) for k in range(201)]
    if pan.get('edges'):
        pairs, by = [tuple(e) for e in pan['edges']], 'triangles'
    else:
        ids = sorted(rest)
        pairs = [(a, b) for x, a in enumerate(ids) for b in ids[x + 1:] if math.dist(rest[a], rest[b]) <= PAIR_CM]
        by = 'pairs within %.0f cm' % PAIR_CM
    rel = [(math.dist(new[a], new[b]) - math.dist(rest[a], rest[b])) / math.dist(rest[a], rest[b]) for a, b in pairs
           if math.dist(rest[a], rest[b]) > 1e-6]
    worst = max(pairs, key=lambda e: abs(math.dist(new[e[0]], new[e[1]]) - math.dist(rest[e[0]], rest[e[1]])),
                default=None)
    top = pan['rows'][0] if pan.get('rows') else []
    teth = [math.dist(new[a], new[b]) - math.dist(rest[a], rest[b]) for a in top for b in rest if a != b]
    moves = {i: math.dist(new[i], rest[i]) for i in rest}
    hem = min(rest, key=lambda i: rest[i][2])
    return {'by': by, 'edges': len(pairs), 'compressed': round(min(rel), 5) if rel else None,
            'stretched': round(max(rel), 5) if rel else None,
            'worst_edge': list(worst) if worst else None,
            'worst_edge_cm': round(math.dist(new[worst[0]], new[worst[1]]) - math.dist(rest[worst[0]], rest[worst[1]]),
                                   3) if worst else None,
            'tether_grows_cm': round(max(teth), 3) if teth else None,
            'max_move_cm': round(max(moves.values()), 3) if moves else 0.0,
            'hem_move_cm': [round(new[hem][1] - rest[hem][1], 3), round(new[hem][2] - rest[hem][2], 3)],
            'turn_deg': [round(max(phis), 2), round(min(phis), 2)]}


def turn_pieces(record, keys=None):
    """The pieces a plate turn moves: keys ('<asset>/<panel>') when given (the flare's pieces), else every piece with a
    plate below its hinge. [(key, asset, pan)]."""
    out = []
    for asset, panels in sorted(record['assets'].items()):
        for pan in panels:
            key = '%s/%d' % (asset, pan['panel'])
            if (keys is None and lower_half(pan)) or (keys is not None and key in keys):
                out.append((key, asset, pan))
    return out


def turn_entry(record, deg, keys=None, bound=TURN_MAX_DEG, cloth_deg=None, bend='vertical'):
    """The plate turn at deg: the flare at deg on each piece (flare_offsets: what the drives set on the component) and
    each piece's particles' rest-space offsets and normal turns (what SetClothParticleOffsets drives) at cloth_deg
    (deg when None: plate and garment together) with the bend rule `bend` (BENDS), with the plate tip's move and
    turn_table per piece. Raises past bound. {'theta_deg', 'cloth_deg', 'bend', 'tip_cm', 'flare' (belt_flare's
    shape; no positions at 0), 'assets': {asset: {'particles', 'offsets', 'rotations'}} (none at a garment angle of 0),
    'pieces': {key: {'span_cm', 'hinge', 'beta_deg', 'moved', 'max_offset_cm', 'table'}}}."""
    deg = float(deg)
    cloth = deg if cloth_deg is None else float(cloth_deg)
    for what, v in (('plate', deg), ('garment', cloth)):
        if not (0.0 <= v <= bound):
            raise ValueError('a %s turn of %s deg is outside [0, %s]' % (what, v, bound))
    if bend not in BENDS:
        raise ValueError('a bend is one of %s, got %r' % (BENDS, bend))
    pieces = turn_pieces(record, keys)
    if not pieces:
        raise ValueError('no garment piece with a plate to turn%s' % (' among %s' % sorted(keys) if keys else ''))
    angles = {key: deg for key, _a, _p in pieces}
    offs = flare_offsets(record, angles)
    tip = round(max((math.sqrt(sum(x * x for x in o)) for _p, o in offs), default=0.0), 2)
    out = {'theta_deg': deg, 'cloth_deg': cloth, 'bend': bend, 'tip_cm': tip,
           'flare': {'set': SET_ID, 'match_cm': MATCH_CM, 'positions': [p for p, _o in offs],
                     'offsets': [o for _p, o in offs], 'angles': angles, 'tip_cm': tip},
           'assets': {}, 'pieces': {}}
    for key, asset, pan in pieces:
        piv, span, fr = hinge(pan), bend_span(pan), pan['frame']
        beta = return_beta(cloth, piv, span) if bend == 'plane' else 0.0
        lat = fr['lat']
        a = out['assets'].setdefault(asset, {'particles': [], 'offsets': [], 'rotations': []})
        biggest, moved = 0.0, 0
        for i, c in sorted(_rest(pan).items()):
            got, phi = turned(c, cloth, piv, span, beta)
            d_out, d_up = got[1] - c[1], got[2] - c[2]
            if abs(d_out) < 1e-6 and abs(d_up) < 1e-6 and abs(phi) < 1e-9:
                continue
            a['particles'].append(i)
            a['offsets'].append([round(fr['out'][k] * d_out + fr['up'][k] * d_up, 5) for k in range(3)])
            # the column's turn carries 'out' toward 'up': about out x up = -lat
            a['rotations'].append([round(-lat[k] * phi, 6) for k in range(3)])
            biggest = max(biggest, math.hypot(d_out, d_up))
            moved += 1
        out['pieces'][key] = {'span_cm': round(span, 3), 'hinge': [round(piv[0], 3), round(piv[1], 3)],
                              'beta_deg': round(math.degrees(beta), 3), 'moved': moved,
                              'max_offset_cm': round(biggest, 3), 'table': turn_table(pan, cloth, span, beta)}
    out['assets'] = {k: v for k, v in out['assets'].items() if v['particles']}
    return out


def _numbers(xs, n):
    return isinstance(xs, list) and all(isinstance(v, list) and len(v) == n and all(
        not isinstance(x, bool) and isinstance(x, (int, float)) and math.isfinite(x) for x in v) for v in xs)


def plate_turn(profile):
    """The profile's plate turn (secondary.plate_turn, cloth_belt.py --turn <deg> --apply), checked, or None without
    one: turn_entry's shape. A drive that finds one sets its flare instead of secondary.belt_flare."""
    got = ((profile or {}).get('secondary') or {}).get('plate_turn')
    if not got:
        return None
    deg, cloth = got.get('theta_deg'), got.get('cloth_deg', got.get('theta_deg'))
    fl = got.get('flare') or {}

    def angle(v):
        return not isinstance(v, bool) and isinstance(v, (int, float)) and 0.0 <= v <= TURN_MAX_DEG
    ok = (angle(deg) and angle(cloth) and (deg > 0 or cloth > 0) and got.get('bend', 'vertical') in BENDS
          and _numbers(fl.get('positions'), 3) and _numbers(fl.get('offsets'), 3)
          and len(fl['positions']) == len(fl['offsets']) and (len(fl['positions']) > 0) == (deg > 0)
          and bool(got.get('assets')) == (cloth > 0))
    for a in (got.get('assets') or {}).values() if ok else ():
        ps = a.get('particles')
        ok = ok and isinstance(ps, list) and ps and all(isinstance(i, int) and not isinstance(i, bool) and i >= 0
                                                        for i in ps) \
            and len(set(ps)) == len(ps) and _numbers(a.get('offsets'), 3) and _numbers(a.get('rotations'), 3) \
            and len(a['offsets']) == len(a['rotations']) == len(ps)
    if not ok:
        raise ValueError('secondary.plate_turn needs theta_deg and cloth_deg in [0, %s], not both 0, a bend of %s, a '
                         'flare of as many offsets as positions (none at a plate angle of 0) and, for a garment angle, '
                         'per asset distinct particles with an offset and a rotation each' % (TURN_MAX_DEG, BENDS))
    return got


def turn_spec(entry, source):
    """What a drive sends and records of a plate turn: the angle, the plate tip's move, each piece's bend span and
    largest particle move, and the particles per asset (None for none)."""
    if not entry or not entry.get('assets'):
        return None
    return {'theta_deg': entry['theta_deg'], 'cloth_deg': entry.get('cloth_deg', entry['theta_deg']),
            'bend': entry.get('bend', 'vertical'), 'tip_cm': entry.get('tip_cm'), 'source': source,
            'pieces': {k: {'span_cm': p.get('span_cm'), 'max_offset_cm': p.get('max_offset_cm'),
                           'moved': p.get('moved')} for k, p in sorted((entry.get('pieces') or {}).items())},
            'assets': entry['assets']}


def turn_flare(entry):
    """The flare a plate turn sets (belt_flare's shape, with the tip's move), None at a plate angle of 0."""
    return entry['flare'] if entry and entry['flare'].get('positions') else None


def turn_lines(rig, entry):
    """CLOTH_BELT turn lines for one rung: the plate tip, and per piece the bend and what it does to lengths."""
    cloth = entry.get('cloth_deg', entry['theta_deg'])
    out = ['CLOTH_BELT turn %s plate %5.1f deg, garment %5.1f deg (%s bend): the plate tip moves %.2f cm' % (
        rig, entry['theta_deg'], cloth, entry.get('bend', 'vertical'), entry['tip_cm'])]
    for key, p in sorted(entry['pieces'].items()):
        t = p['table']
        out.append('CLOTH_BELT turn %s garment %5.1f deg %s: bend span %.1f cm below the attach line, column turn %+.1f '
                   'to %+.1f deg, %d particles moved up to %.2f cm (hem out %+.2f up %+.2f cm); over %d edges (%s) the '
                   'most compressed %+.2f%%, stretched %+.2f%% (worst %s, %+.3f cm); a straight tether from the top row '
                   'grows at most %+.3f cm' % (
                       rig, cloth, key, p['span_cm'], t['turn_deg'][0], t['turn_deg'][1], p['moved'],
                       p['max_offset_cm'], t['hem_move_cm'][0], t['hem_move_cm'][1], t['edges'], t['by'],
                       100.0 * (t['compressed'] or 0.0), 100.0 * (t['stretched'] or 0.0), t['worst_edge'],
                       t['worst_edge_cm'] or 0.0, t['tether_grows_cm'] or 0.0))
    return out


def turn_cli(rig, h, args):
    """--turn <deg> [<deg> ...] [--cloth <deg>] [--bend vertical|plane] [--apply]: each rung's table (no editor), the
    garment at --cloth (each rung's own angle without it) with the bend rule --bend; --apply records the one angle
    given as the profile's secondary.plate_turn (bounded by TURN_MAX_DEG; 0 with no --cloth removes it)."""
    args = list(args)
    opts = {}
    for flag in ('--cloth', '--bend'):
        if flag in args:
            k = args.index(flag)
            if k + 1 >= len(args):
                raise SystemExit('CLOTH_BELT %s takes a value' % flag)
            opts[flag] = args[k + 1]
            del args[k:k + 2]
    apply = '--apply' in args
    degs = [float(a) for a in args if a != '--apply']
    if not degs or (apply and len(degs) != 1):
        raise SystemExit('CLOTH_BELT --turn takes angles (one with --apply)')
    cloth = float(opts['--cloth']) if '--cloth' in opts else None
    bend = opts.get('--bend', 'vertical')
    rec = _record(rig)
    flare = ((h['profile'].get('secondary') or {}).get('belt_flare') or {}).get('angles')
    keys = sorted(flare) if flare else None
    entries = [turn_entry(rec, d, keys, TURN_MAX_DEG if apply else TURN_OVERRIDE_MAX_DEG, cloth, bend) for d in degs]
    for e in entries:
        for line in turn_lines(rig, e):
            print(line)
    if not apply:
        return 0
    path = os.path.join(os.path.dirname(HERE), 'HeroProfiles', '%s.json' % rig)
    with open(path, encoding='utf-8') as f:
        doc = json.load(f)
    if not degs[0] and not cloth:
        doc.setdefault('secondary', {}).pop('plate_turn', None)
        doc.setdefault('overrides', {}).pop('secondary.plate_turn', None)
    else:
        entry = dict(entries[0], why='the plate turned forward about its hinge (the flare at theta_deg) and the garment '
                                     'edge under it by cloth_deg (the piece\'s particles driven as if bent '
                                     'isometrically over the plate\'s depth below the attach line; 0: the garment as '
                                     'authored), chosen by the review ladder on the plate the cloth hides from the '
                                     'front (cloth_belt.hidden); at most %s deg' % TURN_MAX_DEG)
        doc.setdefault('secondary', {})['plate_turn'] = entry
        doc.setdefault('overrides', {})['secondary.plate_turn'] = {'by': 'tuning', 'value': entry, 'why': entry['why']}
    doc['override_count'] = len(doc.get('overrides') or {})
    with open(path, 'w', encoding='utf-8') as f:
        json.dump(doc, f, indent=1, sort_keys=True)
        f.write('\n')
    print('CLOTH_BELT recorded %s: plate turn %s deg (the review and the dynamics drive set it; it replaces '
          'secondary.belt_flare while present)' % (path, degs[0]))
    return 0


# ---- the plate yields to the thigh ------------------------------------------------------------------------------------
#
# Round 19-20 (#90, 'the front belt piece goes through the cloth at one moment near the end'): the turned plate is
# drawn only, so nothing stops the garment from passing it. Round 19 gave the plate's lower half four capsules of the
# cloth collision source; the Charleston got worse (hidden 17 -> 23 % mean; 45-48 went from 0-11 % to 19-40 %, 57-60
# from 5-14 % to 26-46 %). Read on the samples: whenever a hip flexes past ~33 deg the plate's lower half lies inside
# that thigh's cloth body (Charleston, at 25 deg: inside on 56 of 111 frames, up to 11.0 cm deep at frame 29), and the
# garment rests
# on the thigh body's surface, already in front of the plate. A body behind the plate would have to push the garment
# into the thigh: the solver keeps it on whichever surface is nearer, i.e. in front of the capsules, which then hold it
# there (no particle was ever inside one in round 20). So the plate, not the garment, gives way: per frame it is drawn at
# the least angle at or above the plate turn's that keeps its lower half clear of both thigh bodies by
# YIELD_CLEAR_THICKNESSES of the garment's thickness, the angle read from the pose (yield_pose), drawn as a blend of
# two neighbouring morph-set rungs. Read on round 19's render: hidden 17.3 -> 1.3 % mean (2 thicknesses), the plate at
# 25-64 deg; the walk 1.5 -> 1.2 %, 25-30 deg.

YIELD_CLEAR_THICKNESSES = 2.0   # the clearance, in the garment's collision thicknesses: the garment lies one off the
                                # thigh's body, the plate one off the garment
YIELD_STEP_DEG = 5.0            # the plate's angles drawn as morph sets, from the plate turn's up by this
YIELD_MAX_DEG = 75.0            # to at most this (a frame that asks for more is drawn here and recorded as capped)
YIELD_LIMIT_DEG = 90.0          # no recorded rule reaches past the plate standing straight out
YIELD_ROLES = ('thigh_l', 'thigh_r')   # the cloth bodies the plate yields to (hit_reaction_core.CLOTH_ROLES)
YIELD_SMOOTH_MAX_S = 0.5        # the most a smoothed yield looks ahead and behind (smooth_track)


def yield_bodies(profile):
    """The cloth collision bodies of YIELD_ROLES (hit_reaction_core.cloth_collision_spec) as explicit tapered capsules
    in their bones' frames: [{'bone', 'center', 'rotation_xyzw', 'length_cm', 'radius_cm', 'radius_end_cm'}]. Raises
    for a body given only by its aim (no fit in the bone's frame): the plate cannot yield to a shape it cannot place."""
    import hit_reaction_core as core
    out = []
    for b in core.cloth_collision_spec(profile)['bodies']:
        if b['role'] not in YIELD_ROLES:
            continue
        for e in b['elements']:
            if 'center' not in e:
                raise ValueError('%s: the %s cloth body is an aim share, not a fitted shape: fit it (hero_intake.py) '
                                 'before the plate yields to it' % (profile.get('rig'), b['role']))
            out.append({'bone': b['bone'], 'center': list(e['center']), 'rotation_xyzw': list(e['rotation_xyzw']),
                        'length_cm': float(e['length_cm']), 'radius_cm': float(e['radius_cm']),
                        'radius_end_cm': float(e.get('radius_end_cm', e['radius_cm']))})
    if not out:
        raise ValueError('%s: no %s cloth bodies for the plate to yield to' % (profile.get('rig'), YIELD_ROLES))
    return out


def check_yield(entry, turn):
    """A plate yield entry checked against the plate turn it rides: finite numbers, clear_cm = clear_thicknesses x
    thickness_cm (both > 0), step_deg > 0, the plate turn's angle < max_deg <= YIELD_LIMIT_DEG, no more than
    YIELD_MAX_RUNGS shapes, and smooth_s (optional) in [0, YIELD_SMOOTH_MAX_S]. Raises ValueError, else returns
    entry."""
    def num(v):
        return not isinstance(v, bool) and isinstance(v, (int, float)) and math.isfinite(v)
    e = entry or {}
    ok = (turn is not None and num(turn.get('theta_deg')) and turn['theta_deg'] > 0 and all(num(e.get(k)) for k in (
        'clear_thicknesses', 'thickness_cm', 'clear_cm', 'step_deg', 'max_deg'))
        and e['clear_thicknesses'] > 0 and e['thickness_cm'] > 0
        and abs(e['clear_cm'] - e['clear_thicknesses'] * e['thickness_cm']) < 1e-6
        and e['step_deg'] > 0 and turn['theta_deg'] < e['max_deg'] <= YIELD_LIMIT_DEG
        and math.ceil((e['max_deg'] - turn['theta_deg']) / e['step_deg'] - 1e-9) + 1 <= YIELD_MAX_RUNGS
        and ('smooth_s' not in e or (num(e['smooth_s']) and 0.0 <= e['smooth_s'] <= YIELD_SMOOTH_MAX_S)))
    if not ok:
        raise ValueError('a plate yield needs a plate turn with a plate angle, finite values, clear_cm = '
                         'clear_thicknesses x thickness_cm (both > 0), step_deg > 0, the plate angle < max_deg <= %s, '
                         'at most %d shapes and smooth_s (if given) in [0, %s] s'
                         % (YIELD_LIMIT_DEG, YIELD_MAX_RUNGS, YIELD_SMOOTH_MAX_S))
    return entry


def plate_yield(profile):
    """The profile's plate yield (secondary.plate_yield, cloth_belt.py --yield <n> --apply), checked (check_yield), or
    None: {'clear_thicknesses', 'thickness_cm', 'clear_cm', 'step_deg', 'max_deg', 'why'}. Without it the plate is drawn
    at the plate turn's one angle."""
    got = ((profile or {}).get('secondary') or {}).get('plate_yield')
    if not got:
        return None
    return check_yield(got, plate_turn(profile))


def facet_loss(edge_cm, radius_cm):
    """How much nearer a body of radius r a point inside a triangle of edges <= L can come than its corners do (cm):
    |sum l_i v_i - c|^2 = sum l_i |v_i - c|^2 - sum_{i<j} l_i l_j |v_i - v_j|^2, the last at most L^2 / 3, so with the
    corners at d or more the point is at least sqrt((r + d)^2 - L^2 / 3) - r, the loss largest at d = 0:
    r - sqrt(r^2 - L^2 / 3) (r itself when L^2 / 3 >= r^2). Exact for a sphere; for a capsule's side the same with
    the distances across its axis."""
    r, l2 = float(radius_cm), float(edge_cm) ** 2 / 3.0
    return r - math.sqrt(r * r - l2) if l2 < r * r else r


def facet_margins(points, radius_cm):
    """Per point, the facet_loss of the faces it is a corner of, taken as edges of twice its own nearest-neighbour gap
    among the distinct points (the belt record holds vertices, not triangles: an estimate of the local edge length,
    not a bound), against the bodies' smallest radius. A point's clearance is read less its margin, so a face between
    it and its neighbours is held to the clearance too. [cm] in the order of points; 0 for a lone point."""
    keyed = [tuple(round(x, 4) for x in p) for p in points]
    pts = sorted(set(keyed))
    if len(pts) < 2:
        return [0.0] * len(points)
    gap = {p: min(math.dist(p, q) for q in pts if q != p) for p in pts}
    return [facet_loss(2.0 * gap[k], radius_cm) for k in keyed]


def yield_spec(record, profile, entry=None):
    """What a drive needs to let the plate yield, from the probe's record and the profile (its plate turn, its plate
    yield or `entry` in its shape, checked, its thigh cloth bodies): the plate drawn at rungs from the plate turn's
    angle up by step_deg to max_deg, rung 0 the plate turn's own flare (set SET_ID), rung i a morph set SET_ID + i of
    the same vertices; the probe points (each yielding piece's plate's lower half, lower_half) with their bone weights
    and the reference transforms of those bones and their facet margins; the bodies. {'base_deg', 'clear_cm' and
    'want_cm' (what the profile asks: what every drawn frame must keep), 'margins' (facet_margins, per probe point,
    taken off its clearance), 'facet_cm' (the largest), 'smooth_s' (the entry's, 0 without: smooth_track), 'max_deg',
    'match_cm', 'pieces', 'positions', 'rungs':
    [{'deg', 'set', 'offsets'}], 'probe': [position index], 'weights': [{bone: w}] (per probe point), 'ref_tms',
    'bodies', 'bones' (every bone yield_pose reads)}; None without a plate yield."""
    turn = plate_turn(profile)
    entry = check_yield(entry, turn) if entry else plate_yield(profile)
    if not entry:
        return None
    flare = turn_flare(turn)
    if not flare:
        raise ValueError('%s: the plate yield needs a plate turn with a plate angle' % profile.get('rig'))
    keys, base = sorted(flare['angles']), float(turn['theta_deg'])
    degs, d = [base], base
    while d + 1e-9 < entry['max_deg']:
        d = min(d + entry['step_deg'], entry['max_deg'])
        degs.append(round(d, 6))
    positions = [list(p) for p in flare['positions']]
    rungs = [{'deg': base, 'set': flare['set'], 'offsets': [list(o) for o in flare['offsets']]}]
    for i, deg in enumerate(degs[1:], 1):
        offs = flare_offsets(record, {k: deg for k in keys})
        if [p for p, _o in offs] != positions:
            raise ValueError('the flare at %s deg moves other vertices than the plate turn\'s: re-record the plate turn '
                             'from this record (cloth_belt.py --turn <deg> --apply)' % deg)
        rungs.append({'deg': deg, 'set': flare['set'] + i, 'offsets': [o for _p, o in offs]})
    index = {tuple(p): i for i, p in enumerate(positions)}
    probe, weights = [], []
    for asset, panels in sorted(record['assets'].items()):
        for pan in panels:
            if '%s/%d' % (asset, pan['panel']) not in keys:
                continue
            for j in lower_half(pan):
                v = pan['belt'][j]
                i = index.get(tuple(v['p']))
                if i is not None and i not in probe:
                    probe.append(i)
                    weights.append(dict(v['w']))
    if not probe:
        raise ValueError('%s: the plate turn moves no vertex of a plate\'s lower half' % profile.get('rig'))
    bodies = yield_bodies(profile)
    wb = sorted({b for w in weights for b in w})
    missing = [b for b in wb if b not in record['ref_tms']]
    if missing:
        raise ValueError('the belt record has no reference transform for %s' % missing)
    margins = facet_margins([positions[i] for i in probe],
                            min(min(b['radius_cm'], b['radius_end_cm']) for b in bodies))
    return {'base_deg': base, 'clear_cm': float(entry['clear_cm']), 'want_cm': float(entry['clear_cm']),
            'smooth_s': float(entry.get('smooth_s', 0.0)),
            'facet_cm': round(max(margins), 4), 'margins': [round(m, 4) for m in margins], 'max_deg': degs[-1],
            'match_cm': flare['match_cm'], 'pieces': keys, 'positions': positions, 'rungs': rungs, 'probe': probe,
            'weights': weights, 'ref_tms': {b: list(record['ref_tms'][b]) for b in wb}, 'bodies': bodies,
            'bones': sorted(set(wb) | {b['bone'] for b in bodies})}


def _seg_closest(p, a, b):
    ab = _sub(b, a)
    den = _dot(ab, ab)
    t = 0.0 if den <= 1e-12 else min(1.0, max(0.0, _dot(_sub(p, a), ab) / den))
    return t, _add(a, _scale(ab, t))


def _posed_bodies(spec, tms):
    out = []
    for b in spec['bodies']:
        tm = tms[b['bone']]
        c = from_local(b['center'], tm)
        half = _scale(_qrot(tm[3:], _qrot(b['rotation_xyzw'], [0.0, 0.0, 1.0])), b['length_cm'] / 2.0)
        out.append((_sub(c, half), _add(c, half), b['radius_cm'], b['radius_end_cm']))
    return out


def blend_clearance(spec, tms, weights, bodies=None):
    """The least distance (cm, < 0 inside) from the plate's lower half to the bodies' surfaces, this frame, with the
    plate drawn as the morph sets weigh it ({rung: weight}: what the drive sends; each probe point at its position
    plus the weighted sum of its rungs' offsets, skinned), each point's read less its facet margin (the faces it is a
    corner of). tms: component-space [x, y, z, qx, qy, qz, qw] per bone."""
    bodies = bodies if bodies is not None else _posed_bodies(spec, tms)
    margins = spec.get('margins') or [0.0] * len(spec['probe'])
    best = float('inf')
    for i, w, m in zip(spec['probe'], spec['weights'], margins):
        off = [0.0, 0.0, 0.0]
        for r, k in weights.items():
            if k:
                off = _add(off, _scale(spec['rungs'][r]['offsets'][i], k))
        p = pose({'p': _add(spec['positions'][i], off), 'w': w}, spec['ref_tms'], tms)
        for a, b, ra, rb in bodies:
            t, q = _seg_closest(p, a, b)
            best = min(best, math.dist(p, q) - (ra + (rb - ra) * t) - m)
    return best


def yield_clearance(spec, tms, rung, bodies=None):
    """blend_clearance with the plate drawn at one rung."""
    return blend_clearance(spec, tms, {rung: 1.0}, bodies)


YIELD_BISECT = 12      # halvings of a bracket between two rungs (5 deg / 2^12: about 0.001 deg)
YIELD_MAX_RUNGS = 32   # the most shapes a plate yield draws (each a morph set on the component)


def yield_pose(spec, tms, floor_deg=None):
    """The plate's angle this frame: the plate turn's own while its lower half stays want_cm off the thigh bodies (each
    point less its facet margin: blend_clearance), else the first rung up that does and, between it and the rung below, the
    least blend that does (bisection on the blend actually drawn; a clearance that dips and recovers between rungs
    may leave a clear angle below the one chosen: the choice is then larger than needed, never short of the
    clearance). 'clear_cm' is measured on the shape drawn. At the top rung without clearance it is 'capped'.
    floor_deg (a smoothed track's angle for this frame, smooth_track): the search starts there instead of at the plate
    turn's angle, so the plate is drawn at floor_deg when that clears and at the least angle above it that does
    otherwise (recorded as 'floor_deg'); never below what clears this pose.
    {'deg', 'weights' (per rung), 'clear_cm', 'want_cm', 'capped', 'pieces'}; None when a bone it reads is missing."""
    if any(b not in tms for b in spec['bones']):
        return None
    bodies = _posed_bodies(spec, tms)
    n, want = len(spec['rungs']), spec.get('want_cm', spec['clear_cm'])
    degs = [r['deg'] for r in spec['rungs']]

    def out(ws, got, capped):
        weights = [0.0] * n
        for r, k in ws.items():
            weights[r] = round(k, 6)
        deg = sum(spec['rungs'][r]['deg'] * k for r, k in ws.items())
        # clear_cm unrounded: it is compared with want_cm (yield_short), and a rounding must not turn either way
        rec = {'deg': round(deg, 3), 'weights': weights, 'clear_cm': got, 'want_cm': want,
               'capped': capped, 'pieces': list(spec.get('pieces') or [])}
        if floor_deg is not None:
            rec['floor_deg'] = round(float(floor_deg), 3)
        return rec
    first, start = 1, 0.0          # the bracket (first - 1, first) the search starts in, and the blend it starts at
    if floor_deg is not None and floor_deg > degs[0] + 1e-9:
        if floor_deg >= degs[-1] - 1e-9:
            got = yield_clearance(spec, tms, n - 1, bodies)
            return out({n - 1: 1.0}, got, got < want)
        first = next(i for i in range(1, n) if degs[i] >= floor_deg - 1e-9)
        start = (floor_deg - degs[first - 1]) / (degs[first] - degs[first - 1])
        ws = {first: 1.0} if start >= 1.0 - 1e-9 else {first - 1: 1.0 - start, first: start}
        prev = blend_clearance(spec, tms, ws, bodies)
        if prev >= want:
            return out(ws, prev, False)
    else:
        prev = yield_clearance(spec, tms, 0, bodies)
        if prev >= want:
            return out({0: 1.0}, prev, False)
    for r in range(first, n):
        top = yield_clearance(spec, tms, r, bodies)
        if top >= want:
            lo, hi, best = (start if r == first else 0.0), 1.0, top
            for _ in range(YIELD_BISECT):
                mid = (lo + hi) / 2.0
                got = blend_clearance(spec, tms, {r - 1: 1.0 - mid, r: mid}, bodies)
                if got >= want:
                    hi, best = mid, got
                else:
                    lo = mid
            return out({r - 1: 1.0 - hi, r: hi} if hi < 1.0 else {r: 1.0}, best, False)
        prev = top
    return out({n - 1: 1.0}, prev, True)


# ---- the yield smoothed over a known take ---------------------------------------------------------------------------
#
# Round 15 (#90, walk: 'the front belt attachment ... has too hard of a tick forward and back. its movement should be
# smoothed out'). The rule above is the least clearing angle per frame, floored at the plate turn's: on the review
# walk the thigh enters the 2 cm band for 1-3 frames a step, so the plate jumped 25.0 -> 30.5 deg in one frame (5.5
# deg/frame, 165 deg/s) and fell back as fast, seven times a take; on the Charleston it moved up to 19.2 deg/frame.
# The tick is the rule itself (a max() against a floor, as fast as the thigh), not noise: a filter after it cannot
# rise early without dropping the clearance, a stateless softer rule moves exactly as fast as the thigh (read on the
# round-14 renders: a clearance band averaged over 1-4 cm kept 5.8-6.2 deg/frame), and a pose carried ahead on its
# last velocity overshot (the walk's plate to 47 deg). Over a known take (a render of a baked clip) the rule's
# angles are known for every frame: the track is their maximum over +-H frames (H = smooth_s x fps), blurred by a
# triangle on the same +-H. Every tap of the blur reads a window that holds frame t, so the track is never under the
# rule on any frame: the clearance is kept by construction, and the plate eases out up to 2H frames before the
# thigh comes (most of it within H) and back as long after.
def smooth_frames(spec, fps):
    """H, the frames a smoothed yield looks ahead and behind: round(smooth_s x fps); 0 without smoothing."""
    return int(round(float((spec or {}).get('smooth_s') or 0.0) * float(fps)))


def smooth_track(needs, H):
    """The rule's angle per frame (`needs`, consecutive frames) as a smooth track: the max over +-H frames, then a
    triangle blur over +-H (weights H + 1 - |o|), each value at least the frame's own need (equal to it by
    construction: kept as a guard against rounding). H <= 0: the needs themselves."""
    n = len(needs)
    if H <= 0 or n == 0:
        return list(needs)
    wide = [max(needs[max(0, t - H):t + H + 1]) for t in range(n)]
    taps = [(o, float(H + 1 - abs(o))) for o in range(-H, H + 1)]
    total = sum(w for _o, w in taps)
    return [max(sum(w * wide[min(n - 1, max(0, t - o))] for o, w in taps) / total, needs[t]) for t in range(n)]


def yield_targets(spec, frames, fps):
    """A smoothed plate yield's angle per frame of one take: {k: deg} from `frames` [(k, tms)] (the take's every frame,
    k consecutive, the bones spec['bones'] in the samples' form), smooth_track over the rule's own angles
    (yield_pose). {} without smoothing (smooth_s 0). Raises on a gap in k or a frame without a bone the rule reads."""
    H = smooth_frames(spec, fps)
    if H <= 0:
        return {}
    frames = sorted(frames, key=lambda f: f[0])
    ks = [k for k, _t in frames]
    if not ks or ks != list(range(ks[0], ks[0] + len(ks))):
        raise ValueError('a smoothed plate yield reads every frame of the take: frames %s' % ks)
    needs = []
    for k, tms in frames:
        got = yield_pose(spec, tms)
        if got is None:
            raise ValueError('frame %s lacks a bone the plate yield reads (%s)' % (k, spec['bones']))
        needs.append(got['deg'])
    return {k: round(d, 4) for k, d in zip(ks, smooth_track(needs, H))}


def yield_entry(clear_thicknesses, thickness_cm, step=YIELD_STEP_DEG, most=YIELD_MAX_DEG, smooth_s=None):
    """The profile's plate yield (secondary.plate_yield) for a clearance of clear_thicknesses garment thicknesses,
    smoothed over +-smooth_s on a known take when given (smooth_track)."""
    entry = {'clear_thicknesses': float(clear_thicknesses), 'thickness_cm': float(thickness_cm),
             'clear_cm': float(clear_thicknesses) * float(thickness_cm), 'step_deg': float(step), 'max_deg': float(most),
             'why': ('the plate yields to the thigh: drawn at the plate turn\'s angle while its lower half stays %s '
                     'garment thicknesses off the thigh cloth bodies, else at the least angle that does (up to %s '
                     'deg), per frame from the pose; a thigh raised into the plate otherwise carries the garment over '
                     'it, and a body behind the plate cannot stop the garment where the thigh\'s body already is '
                     '(round 20, cloth_belt.yield_pose)' % (clear_thicknesses, most))}
    if smooth_s:
        entry['smooth_s'] = float(smooth_s)
        entry['why'] += ('; on a known take (a render of a baked clip) those angles are smoothed over +-%s s, never '
                         'under them, so the plate eases out before the thigh comes and back after it (round 15, '
                         'cloth_belt.smooth_track)' % smooth_s)
    return entry


def _garment_thickness(profile, samples, asset):
    """The garment's collision thickness: the hero's garment setting (dyn_behaviours.garment), else the asset's own as
    a render's samples recorded it."""
    import dyn_behaviours
    t = dyn_behaviours.garment(profile).get('thickness')
    return float(t) if t is not None else _thickness(samples, asset, None)


def yield_cli(rig, h, args):
    """--yield <n> [<n> ...] [--max <deg>] <review dir> ... [--apply]: the plate yielding to the thigh bodies with a
    clearance of n garment thicknesses, read on renders already made (the plate is drawn only, so a render made at the
    plate turn's fixed angle shows every rule: the per-frame angle from its sampled pose, then the measure); --apply
    records the one n given as secondary.plate_yield (the garment's thickness read from the renders' samples).
    --smooth <s> smooths the rule over +-s seconds of the take (smooth_track), recorded with it.
    --yield off --apply removes it."""
    args = list(args)
    most, smooth = YIELD_MAX_DEG, None
    for flag in ('--max', '--smooth'):
        if flag in args:
            k = args.index(flag)
            if k + 1 >= len(args):
                raise SystemExit('CLOTH_BELT %s takes a value' % flag)
            try:
                value = float(args[k + 1])
            except ValueError:
                raise SystemExit('CLOTH_BELT %s takes a number, got %r' % (flag, args[k + 1]))
            if flag == '--max':
                most = value
            else:
                smooth = value
            del args[k:k + 2]
    apply = '--apply' in args
    args = [a for a in args if a != '--apply']
    path = os.path.join(os.path.dirname(HERE), 'HeroProfiles', '%s.json' % rig)
    with open(path, encoding='utf-8') as f:
        doc = json.load(f)
    if args[:1] == ['off']:
        if not apply:
            raise SystemExit('CLOTH_BELT --yield off goes with --apply')
        doc.setdefault('secondary', {}).pop('plate_yield', None)
        doc.setdefault('overrides', {}).pop('secondary.plate_yield', None)
        entry = None
    else:
        ns = []
        while args and not os.path.isdir(args[0]):
            try:
                ns.append(float(args.pop(0)))
            except ValueError as exc:
                raise SystemExit('CLOTH_BELT --yield takes clearances in garment thicknesses: %s' % exc)
        if not ns or not args or (apply and len(ns) != 1):
            raise SystemExit('CLOTH_BELT --yield takes clearances in garment thicknesses (one with --apply) and review '
                             'dirs rendered with --cloth-particles')
        turn = plate_turn(doc)
        if not turn or not turn_flare(turn):
            raise SystemExit('CLOTH_BELT %s: no plate turn with a plate angle in the profile' % rig)
        rec = _record(rig)
        runs = _runs(h['short'], args, with_fps=True)
        asset = sorted(turn_flare(turn)['angles'])[0].split('/')[0]
        th = _garment_thickness(doc, runs[0][1], asset)
        entries = []
        for n in ns:
            try:      # every value checked before any render is read or anything recorded (check_yield)
                entries.append((n, check_yield(yield_entry(n, th, most=most, smooth_s=smooth), turn)))
            except ValueError as exc:
                raise SystemExit('CLOTH_BELT %s: --yield %s --max %s --smooth %s refused: %s' % (rig, n, most, smooth,
                                                                                               exc))
        entry = None
        for n, entry in entries:
            spec = yield_spec(rec, dict(doc, secondary=dict(doc.get('secondary') or {}, plate_yield=entry)), entry)
            for name, sim, rendered, fps in runs:
                for line in yield_lines(rig, name, n, spec, sim, rec, rendered, fps):
                    print(line)
    if not apply:
        return 0
    if entry is not None:
        doc.setdefault('secondary', {})['plate_yield'] = entry
        doc.setdefault('overrides', {})['secondary.plate_yield'] = {'by': 'tuning', 'value': entry, 'why': entry['why']}
    doc['override_count'] = len(doc.get('overrides') or {})
    with open(path, 'w', encoding='utf-8') as f:
        json.dump(doc, f, indent=1, sort_keys=True)
        f.write('\n')
    print('CLOTH_BELT recorded %s: plate yield %s (the review and the dynamics drive draw it; no asset to rebuild)'
          % (path, 'removed' if entry is None else '%s thicknesses = %.2f cm, up to %s deg' % (
              entry['clear_thicknesses'], entry['clear_cm'], entry['max_deg'])))
    return 0


def yield_lines(rig, name, n, spec, samples, record, rendered, fps=30.0):
    """CLOTH_BELT yield lines for one render: the per-frame angles the rule gives (smoothed over the take when the
    spec has smooth_s: yield_targets, each frame then drawn at the least clearing angle at or above its track value)
    and the measure at them (format_report), the plate turn's fixed angle beside it."""
    degs, short = {}, []
    targets = yield_targets(spec, [(s.get('k'), s.get('tm') or {}) for s in samples], fps) \
        if smooth_frames(spec, fps) > 0 else {}
    for s in samples:
        got = yield_pose(spec, s.get('tm') or {}, targets.get(s.get('k')))
        if got is not None:
            degs[s.get('k')] = got['deg']
            if got['capped'] or got['clear_cm'] < got['want_cm']:
                short.append((s.get('k'), got['deg'], got['clear_cm']))
    if not degs:
        return ['CLOTH_BELT yield %s %s: no frame samples the bones %s' % (rig, name, spec['bones'])]
    vals = sorted(degs.values())
    seq = [degs[k] for k in sorted(degs)]
    steps = [abs(b - a) for a, b in zip(seq, seq[1:])] or [0.0]
    out = ['CLOTH_BELT yield %s %s clear %s thicknesses (%.2f cm, facet margins up to %.2f cm)%s: plate %.1f to %.1f deg, '
           'mean %.1f, above %.1f on %d of %d frames, fastest %.2f deg per frame; short of the clearance (capped) on %d%s'
           % (rig, name, n, spec['clear_cm'], spec['facet_cm'],
              ', smoothed over +-%d frames' % smooth_frames(spec, fps) if targets else '', vals[0], vals[-1],
              sum(vals) / len(vals), spec['base_deg'], sum(1 for v in vals if v > spec['base_deg']), len(vals),
              max(steps), len(short), ': ' + ', '.join('%s (%.1f deg, %.2f cm)' % f for f in short) if short else '')]
    rep = report(samples, record, angles=rendered or None, frame_angles={'pieces': spec['pieces'], 'k': degs})
    for line in format_report(name, rep):
        out.append('CLOTH_BELT yield %s %s' % (rig, line))
    return out


def load(rig):
    """The probe's record for a hero (Saved/MotionTerminalTests/belt_<Rig>.json), or None."""
    import dyn_hero
    path = os.path.join(dyn_hero.RECORDS, 'belt_%s.json' % rig)
    if not os.path.isfile(path):
        return None
    with open(path, encoding='utf-8') as f:
        return json.load(f)


# ---- the probe -------------------------------------------------------------------------------------------------------

EDITOR = (
    "import json\n"
    "mesh = unreal.load_asset(%(mesh)r)\n"
    "bones = %(bones)r\n"
    "ths = %(ths)r\n"
    "boxes = %(boxes)r\n"
    "found = {}\n"
    "for b in bones:\n"
    "    levels = []\n"
    "    for t in ths:\n"
    "        got = json.loads(unreal.HeroDynamicsTools.skin_points(mesh, [unreal.Name(b)], t))\n"
    "        keep = []\n"
    "        if got.get('ok'):\n"
    "            xyz = got['xyz']\n"
    "            i = 0\n"
    "            while i + 2 < len(xyz):\n"
    "                x = xyz[i]\n"
    "                y = xyz[i + 1]\n"
    "                z = xyz[i + 2]\n"
    "                for box in boxes:\n"
    "                    if box[0] <= x <= box[3] and box[1] <= y <= box[4] and box[2] <= z <= box[5]:\n"
    "                        keep.append(x)\n"
    "                        keep.append(y)\n"
    "                        keep.append(z)\n"
    "                        break\n"
    "                i += 3\n"
    "        if not keep:\n"
    "            break\n"
    "        levels.append(keep)\n"
    "    if levels:\n"
    "        found[b] = levels\n"
    "json.dumps({'ok': True, 'bones': found})\n")


def build_record(assets, per_bone, ref_tms, profile):
    """The record from garment_points' assets (reference pose), the editor's per-bone brackets and the reference
    transforms: {'pelvis', 'ref_tms' (the pelvis and every bone carrying a belt vertex), 'hub', 'assets': {asset:
    [{'panel', 'frame', 'box', 'rows', 'rest_lat', 'belt': [{'p', 'w'}], 'bins', 'bones' (the box's vertices by
    dominant bone)}]}}."""
    import cloth_attach
    pelvis = (profile.get('roles') or {}).get('pelvis', 'pelvis')
    hub = hub_roots(profile)
    w = weights(per_bone)
    rec = {'pelvis': pelvis, 'hub': hub, 'thresholds': list(THRESHOLDS), 'belt_share': BELT_SHARE, 'assets': {}}
    used = {pelvis}
    for a in assets:
        pts = [a['xyz'][i:i + 3] for i in range(0, len(a['xyz']), 3)]
        art = cloth_attach.art_paint(a['name'], a['max_distance'], profile)
        line = set(cloth_attach.attach_line(pts, art, [0.0, 0.0, 1.0]))
        panels = []
        for k, comp in enumerate(cloth_attach.panels(pts)):
            fr = panel_frame(pts, comp, line, ref_tms[pelvis][:3])
            if fr is None:
                continue
            bx = box(pts, comp, fr)
            verts = [(list(key), wt) for key, wt in w.items() if in_box(list(key), fr, bx)]
            by = {}
            for _p, wt in verts:
                by[dominant(wt)] = by.get(dominant(wt), 0) + 1
            belt = [{'p': p, 'w': wt} for p, wt in verts if sum(wt.get(h, 0.0) for h in hub) >= BELT_SHARE]
            for v in belt:
                used |= set(v['w'])
            lats = [coords(pts[i], fr)[0] for i in comp]
            prow = rows(pts, comp)
            extra = {}
            if a.get('indices'):
                extra['edges'] = panel_edges(a['indices'], comp)
            panels.append(dict(extra, **{'panel': k, 'frame': fr, 'box': bx, 'rows': prow,
                           'hole_cm': hole_cm(prow, {i: coords(pts[i], fr)[0] for i in comp}),
                           'rest_lat': {str(i): round(coords(pts[i], fr)[0], 3) for i in comp},
                           'rest_out': {str(i): round(coords(pts[i], fr)[1], 3) for i in comp},
                           'rest_up': {str(i): round(coords(pts[i], fr)[2], 3) for i in comp},
                           'belt': belt, 'bins': edges(belt, fr, min(lats), max(lats)), 'bones': by}))
        rec['assets'][a['name']] = panels
    rec['ref_tms'] = {b: ref_tms[b] for b in sorted(used) if b in ref_tms}
    return rec


def probe_lines(rec, thickness):
    """CLOTH_BELT text lines for a record (see the module doc)."""
    out = []
    for asset, panels in sorted(rec['assets'].items()):
        th = thickness.get(asset, 1.0)
        for p in panels:
            out.append('CLOTH_BELT bones %s panel %d: %d vertices in the box by dominant bone %s; the belt (>= %.0f%% '
                       'on %s) %d' % (asset, p['panel'], sum(p['bones'].values()), json.dumps(p['bones'], sort_keys=True),
                                      100 * BELT_SHARE, rec['hub'], len(p['belt'])))
            rest = {int(k): (p['rest_lat'][k], p['rest_out'][k], p['rest_up'][k]) for k in p['rest_lat']}
            for b in p['bins']:
                col = column_out(p['rows'], {i: c[0] for i, c in rest.items()}, rest, b['lat'], b['up'],
                                 p.get('hole_cm'))
                bones = {}
                for j in b['verts']:
                    for bone, wt in p['belt'][j]['w'].items():
                        bones.setdefault(bone, []).append(wt)
                carried = ', '.join('%s %.2f-%.2f' % (bn, min(v), max(v)) for bn, v in sorted(bones.items()))
                out.append('CLOTH_BELT edge %s panel %d lat %+6.1f: edge %+6.1f cm above the attach line, inner %+6.1f '
                           'outer %+6.1f cm out; the cloth at rest there %s; carried by %s' % (
                               asset, p['panel'], b['lat'], b['up'], b['inner'], b['outer'],
                               'does not reach' if col is None else '%+.1f cm out (%s, %+.2f cm into it)' % (
                                   col, side_at_rest(col, b, th), depth(col, b, side_at_rest(col, b, th), th)),
                               carried))
    return out


SET_ID = 0x4D54           # the flare's external morph set on the component ('MT')
MATCH_CM = 0.01           # a render vertex this near a recorded position is that vertex (SkinPoints rounds to 0.001)


def rendered_angles(doc, short):
    """The flare a review render was made with: its samples' _run record of the cloth set-up ({} for none or a run
    from before the flare)."""
    return ((((doc.get('_run') or {}).get('cloth') or {}).get(short) or {}).get('offsets') or {}).get('angles') or {}


def _runs(short, dirs, with_fps=False):
    """[(render name, its simulated samples, the flare it was rendered with)], each with the render's frame rate last
    when with_fps."""
    import mocap_review as mv
    out = []
    for d in dirs:
        with open(os.path.join(d, 'samples.json')) as f:
            doc = json.load(f)
        sim, _skipped = mv.simulated(mv.last_per_frame(doc.get(short) or []))
        row = (os.path.basename(d.rstrip('/\\')), sim, rendered_angles(doc, short))
        out.append(row + (float((doc.get('_run') or {}).get('fps') or 30.0),) if with_fps else row)
    return out


def _record(rig):
    rec = load(rig)
    if rec is None:
        raise SystemExit('CLOTH_BELT %s: no belt record: run python Scripts/cloth_belt.py --hero %s with the editor up'
                         % (rig, rig))
    return rec


def measure(rig, short, dirs):
    """The report over review renders already made (their samples.json, recorded with --cloth-particles), from the
    probe's record and the flare each was rendered with: no editor. Text lines."""
    rec = _record(rig)
    return ['%s: %s' % (name, line) for name, sim, angles in _runs(short, dirs)
            for line in format_report(short, report(sim, rec, angles=angles))]


def matrix(rig, short, plates, dirs, keys=None):
    """Each render's garment against the plate at every angle in plates (the plate is drawn only: the garment's
    motion does not depend on it, so one render per garment set-up reads every plate angle): text lines per render,
    piece and plate angle. No editor."""
    rec = _record(rig)
    out = []
    for name, sim, rendered in _runs(short, dirs):
        pieces = keys or sorted(rendered) or sorted(k for k, _a, _p in turn_pieces(rec))
        for deg in plates:
            rep = report(sim, rec, angles={k: deg for k in pieces}, frame_angles={})    # each rung at its one angle
            for asset, panels in sorted(rep.items()):
                for p in panels:
                    if '%s/%d' % (asset, p['panel']) not in pieces:
                        continue
                    hd, lo = p['hidden'], p['lower']
                    out.append('CLOTH_BELT matrix %s %s plate %5.1f deg: lower half hidden on %3d of %d frames, %s cm^2 '
                               'mean / %s max (%s%% of its front); whole plate hidden %s cm^2 mean; within the plate\'s '
                               'lower half (thickness margin) %s cm^2 mean on %d frames' % (
                                   name, '%s/%d' % (asset, p['panel']), deg, hd['frames'], p['frames'],
                                   (hd['lower_cm2'] or {}).get('mean'), (hd['lower_cm2'] or {}).get('max'),
                                   round(100.0 * hd['lower_share']['mean'], 1) if hd['lower_share'] else None,
                                   (hd['plate_cm2'] or {}).get('mean'), (lo['area_cm2'] or {}).get('mean'),
                                   lo['into_frames']))
    return out


def profile_entry(record, chosen, runs):
    """The profile's record (secondary.belt_flare): the angles, the vertex offsets they make (what the drives set,
    UHeroDynamicsTools.SetVertexOffsets), the plan's table and the runs it came from."""
    angles = {k: v['angle_deg'] for k, v in sorted(chosen.items()) if v['angle_deg']}
    offs = flare_offsets(record, angles)
    return {'angles': angles, 'set': SET_ID, 'match_cm': MATCH_CM,
            'positions': [p for p, _o in offs], 'offsets': [o for _p, o in offs],
            'cleared': {k: v['cleared'] for k, v in sorted(chosen.items()) if v['angle_deg']},
            'table': {k: v['table'] for k, v in sorted(chosen.items())}, 'from': sorted(runs),
            'tip_max_cm': FLARE_TIP_MAX_CM,
            'why': 'the belt below its top edge, across each garment piece\'s width, angled outward about that edge by '
                   'the smallest angle that leaves none of the garment\'s skinned pose inside the belt (the art\'s '
                   'own overlap: the buckle tip through the front piece), moving no belt vertex more than tip_max_cm '
                   '(cloth_belt.plan); a render-only offset of the belt\'s vertices (an external morph set on the '
                   'component): the cloth, its collision and its skinned top row are untouched'}


def plan_lines(rig, chosen):
    out = []
    for key, v in sorted(chosen.items()):
        out.append('CLOTH_BELT plan %s %s: %.1f deg (%s; the belt moves %.2f cm at most)' % (
            rig, key, v['angle_deg'], 'clears the skinned pose' if v['cleared'] else 'the least of the skinned pose '
            'inside the belt the bound allows', v['tip_cm']))
        for r in v['table']:
            out.append('CLOTH_BELT plan %s %s   %5.1f deg (moves %5.2f cm): skinned pose inside the belt %s cm^2; '
                       'simulated %s cm^2 mean (the plate\'s lower half %s), on %d of %d frames, deepest %s cm' % (
                           rig, key, r['deg'], r['tip_cm'], r.get('rest_area'), r['area_mean'], r.get('lower_mean'),
                           r['into_frames'], r['frames'], r['depth_max']))
    return out


def plan_cli(rig, h, args):
    """--plan <review dir> ... [--apply]: the flare from renders made without one (a render made with a flare
    measures the belt as it was drawn, which the plan's angles are not counted from)."""
    apply = '--apply' in args
    dirs = [a for a in args if a != '--apply']
    rec = _record(rig)
    runs = _runs(h['short'], dirs)
    flared = [n for n, _s, a in runs if a]
    if flared:
        raise SystemExit('CLOTH_BELT %s: %s were rendered with a flare: plan from renders without one' % (rig, flared))
    chosen = plan([(n, s) for n, s, _a in runs], rec)
    for line in plan_lines(rig, chosen):
        print(line)
    if not apply:
        return 0
    entry = profile_entry(rec, chosen, [n for n, _s, _a in runs])
    path = os.path.join(os.path.dirname(HERE), 'HeroProfiles', '%s.json' % rig)
    with open(path, encoding='utf-8') as f:
        doc = json.load(f)
    doc.setdefault('secondary', {})['belt_flare'] = entry
    doc.setdefault('overrides', {})['secondary.belt_flare'] = {'by': 'tuning', 'value': entry, 'why': entry['why']}
    doc['override_count'] = len(doc['overrides'])
    with open(path, 'w', encoding='utf-8') as f:
        json.dump(doc, f, indent=1, sort_keys=True)
        f.write('\n')
    print('CLOTH_BELT recorded %s: angles %s, %d vertices offset; the review and the dynamics drive set it on the '
          'component (no rebuild of any asset)' % (path, entry['angles'], len(entry['positions'])))
    return 0


def main(argv):
    import dyn_hero
    import hero_onboard
    rig, rest = dyn_hero.hero_arg(argv)
    h = dyn_hero.resolve(rig)
    if rest and rest[0] == '--measure':
        for line in measure(rig, h['short'], rest[1:]):
            print(line)
        return 0
    if rest and rest[0] == '--plan':
        return plan_cli(rig, h, rest[1:])
    if rest and rest[0] == '--turn':
        return turn_cli(rig, h, rest[1:])
    if rest and rest[0] == '--yield':
        return yield_cli(rig, h, rest[1:])
    if rest and rest[0] == '--matrix':
        for line in matrix(rig, h['short'], [float(x) for x in rest[1].split(',')], rest[2:]):
            print(line)
        return 0
    ops = hero_onboard._ops()
    got = ops.py("unreal.HeroDynamicsTools.garment_points(unreal.load_asset(%r))\n" % h['mesh'], timeout=600)
    got = json.loads(got) if isinstance(got, str) else got
    if not isinstance(got, dict) or not got.get('ok'):
        raise SystemExit('CLOTH_BELT garment_points failed: %s' % str(got)[:300])
    ref = hero_onboard._ref_tms(h)
    pelvis = (h['profile'].get('roles') or {}).get('pelvis', 'pelvis')
    import cloth_attach
    boxes = []
    for a in got['assets']:
        pts = [a['xyz'][i:i + 3] for i in range(0, len(a['xyz']), 3)]
        line = set(cloth_attach.attach_line(pts, cloth_attach.art_paint(a['name'], a['max_distance'], h['profile']),
                                            [0.0, 0.0, 1.0]))
        for comp in cloth_attach.panels(pts):
            fr = panel_frame(pts, comp, line, ref[pelvis][:3])
            if fr:
                boxes.append((fr, box(pts, comp, fr)))
    if not boxes:
        raise SystemExit('CLOTH_BELT %s: no garment panel with an attach line' % rig)
    res = ops.py(EDITOR % {'mesh': h['mesh'], 'bones': sorted(ref), 'ths': list(THRESHOLDS),
                           'boxes': [aabb([b]) for b in boxes]}, timeout=1800)
    res = json.loads(res) if isinstance(res, str) else res
    if not isinstance(res, dict) or not res.get('ok'):
        raise SystemExit('CLOTH_BELT skin points failed: %s' % str(res)[:300])
    rec = build_record(got['assets'], res['bones'], ref, h['profile'])
    rec['rig'], rec['mesh'] = rig, h['mesh']
    for line in probe_lines(rec, {a['name']: a['thickness_cm'] for a in got['assets']}):
        print(line)
    out = os.path.join(dyn_hero.RECORDS, 'belt_%s.json' % rig)
    with open(out, 'w', encoding='utf-8') as f:
        json.dump(rec, f)
    print('CLOTH_BELT wrote %s' % out)
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
