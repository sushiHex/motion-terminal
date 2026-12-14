"""A thin strap's simulation mesh as a flat ribbon on its mid-surface, derived from the strap's own render geometry.

Why: a strap modelled as a tube and simulated on its own vertices (the clothing factory makes every vertex of the
section a particle, ClothingAssetFactory.cpp 357-481) is a closed triangulated surface. Held edge lengths make it
rigid in bending (it keeps its authored curve), and edges soft enough to bend it let it stretch and crumple
(research/strap-cloth-config.md, round 17). A ribbon (two or three particles across, rows along the strap) bends and
twists freely along its length with its edges held, and the tube is still drawn: the engine binds every render
vertex to its nearest simulation triangle by barycentric coordinates plus a distance along the interpolated normal
(ClothingMeshUtils.cpp 440-486, 1035-1148), and the skin cache rebuilds it each frame as sum_i b_i (P_i + d N_i) on
the simulated particles and normals (GpuSkinCacheComputeShader.usf 305-321). So the tube's faces ride the ribbon at
their distance from it.

Universal, nothing per asset: from any strap piece (its welded rest positions and triangles)
  - the strap's length runs between the two ends of its surface farthest apart along the surface (geodesic double
    sweep); the attachment end is the one nearer `attach` when given, else the higher one (Z up);
  - a centreline traced from the attachment tip (_march): a plane square to the current direction moved a step ahead,
    the middle of the section it cuts (the piece nearest the predicted point: a flap or another fold elsewhere in
    the plane is not the strap) the next point; sections that only graze an end are left out;
  - every vertex projected onto it (arc length s); a row on each of the tube's rings (projections clustering over
    no more than RING_SPAN_CM), and rows at the rings' spacing through every stretch without them (a knot, tilted
    rings, a gap) and out to each tip;
  - per row the section the plane square to the centreline cuts (just off a ring's vertices): its wide axis (the
    principal axis by contour length), width, thickness and the middle of its extents. The axis is carried from
    the most strap-like ring to both ends: a row keeps its own axis only when its section has one (width at least
    ASPECT_MIN times its thickness, LOOSE_ASPECT_MIN for a row that is not a ring) within MAX_TURN_DEG (a ring) or
    LOOSE_TURN_DEG (any other row) of the carried one, so a knot or a near-round stretch cannot fold the ribbon; rows that are not rings have their centres
    evened with their neighbours' and their width capped (a flap joined to the section); rows narrower than
    MIN_ROW_WIDTH_SHARE of the median are dropped;
  - the ribbon: per row COLUMNS points across the full width on the wide axis (the tube's side walls lie on its
    edges, its faces half a thickness either side), quads split on alternating diagonals.
A strap that is already a sheet (its open boundary runs along its length) or flat (median thickness under FLAT_CM)
passes through: no ribbon, the section simulates as itself. A strap that cannot be traced, or a ribbon folded at
rest by more than FOLD_MAX_DEG between neighbouring triangles, is refused.

The plugin's CreateRibbonCloth takes the ribbon (positions, triangles, the row of each particle) and replaces the
clothing asset's physical mesh with it before binding the section; it carries each particle's skin weights from the
nearest tube particle and every weight map by row (Scripts/strap_cloth.py build)."""
import heapq
import math

RULE = 'ribbon-3'         # the derivation's revision: part of the strap cloth spec, so a change rebuilds
COLUMNS = 2                # particles across a row (2: rigid across like leather, no lengthwise crease; 3 also allowed)
ROW_GAP_CM = 0.5           # projections on the centreline further apart than this start a new cluster
RING_SPAN_CM = 0.5         # a cluster of at least 3 vertices spanning no more than this along the strap is a ring
DEFAULT_ROW_CM = 2.0       # row spacing where the surface has no ring structure at all
MIN_ROW_WIDTH_SHARE = 0.3  # a row narrower than this share of the median width is dropped
ASPECT_MIN = 1.5           # a section whose width is under this many thicknesses has no wide axis of its own
MAX_TURN_DEG = 45.0        # a ring's own axis further than this from the carried one is not taken
LOOSE_TURN_DEG = 15.0      # nor any other row's further than this (a knot's section turns where the strap does not)
LOOSE_ASPECT_MIN = 2.0     # and a row that is not a ring needs a section at least this many thicknesses wide
FOLD_MAX_DEG = 60.0        # the most the rest ribbon may fold between neighbouring triangles
FLAT_CM = 0.05             # median thickness under this: the strap is flat already
SHEET_BOUNDARY_SHARE = 0.5  # open boundary spanning more than this share of the length: a sheet (its outline)
WELD = 1e-5                # positions equal to this (cm) are one particle, as the factory welds them
DEGENERATE_CROSS = 1e-3    # |(B - A) x (C - A)| at or under this is a degenerate ribbon triangle (factory: 1e-4)
RAIL_PASSES = 2            # 1-2-1 passes evening the rows' centres, axes and widths (_even_rails)
PLANE_EPS_CM = 1e-4       # a vertex this near a cutting plane is on it
RING_OFFSET = 0.05         # a ring's section is cut this share of a spacing off its vertices
LOOSE_WIDTH_CAP = 1.3     # a row that is not a ring is at most this many median ring widths wide
END_SLIVER_SHARE = 0.5     # traced sections at an end narrower than this share of the median: a graze or a taper's point
END_REACH_CM = 15.0        # the traced line is extended this far past each end, so every tip vertex projects onto it
KNOT_RUN = 3              # the regular strap starts at the first this many rings in a row; the rows above are a knot
MARCH_CM = 1.0             # the centreline is traced in steps of this
MARCH_LOST = 3.0           # a section centre farther than this many section widths from the predicted point: lost


def _sub(a, b):
    return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]


def _add(a, b):
    return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]


def _mul(a, k):
    return [a[0] * k, a[1] * k, a[2] * k]


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def _norm(a):
    return math.sqrt(_dot(a, a))


def _unit(a):
    n = _norm(a)
    return [x / n for x in a] if n > 1e-12 else [0.0, 0.0, 0.0]


def _mean(pts):
    n = float(len(pts))
    return [sum(p[k] for p in pts) / n for k in range(3)]


def _median(xs):
    xs = sorted(xs)
    return xs[len(xs) // 2] if xs else None


def weld(points, tol=WELD):
    """(ids, uniques): ids[i] the welded index of points[i] (positions equal to tol)."""
    seen, ids, uniq = {}, [], []
    for p in points:
        key = tuple(int(round(c / tol)) for c in p)
        if key not in seen:
            seen[key] = len(uniq)
            uniq.append([float(c) for c in p])
        ids.append(seen[key])
    return ids, uniq


def _edges(tris):
    """{(a, b): count} over the triangles' edges (a < b), degenerate index triangles skipped."""
    out = {}
    for t in tris:
        if len(set(t)) < 3:
            continue
        for a, b in ((t[0], t[1]), (t[1], t[2]), (t[2], t[0])):
            k = (min(a, b), max(a, b))
            out[k] = out.get(k, 0) + 1
    return out


def _union_find():
    parent = {}

    def find(a):
        parent.setdefault(a, a)
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    def union(a, b):
        parent[find(a)] = find(b)

    return parent, find, union


def _loops(boundary):
    """The boundary edges' connected pieces, as vertex sets."""
    parent, find, union = _union_find()
    for a, b in boundary:
        union(a, b)
    out = {}
    for v in list(parent):
        out.setdefault(find(v), set()).add(v)
    return list(out.values())


def _loop_span(loop, pts):
    """A boundary piece's extent: its bounding box's diagonal."""
    ps = [pts[i] for i in loop]
    return _norm([max(p[k] for p in ps) - min(p[k] for p in ps) for k in range(3)])


def _dijkstra(n, adj, sources):
    dist = [math.inf] * n
    heap = []
    for s in sources:
        dist[s] = 0.0
        heap.append((0.0, s))
    heapq.heapify(heap)
    while heap:
        d, u = heapq.heappop(heap)
        if d > dist[u]:
            continue
        for v, w in adj[u]:
            nd = d + w
            if nd < dist[v]:
                dist[v] = nd
                heapq.heappush(heap, (nd, v))
    return dist


# --- the centreline as a polyline -----------------------------------------------------------------------------------


def _polyline(centres, extra=0.0):
    """(points, cumulative arc length): the polyline through centres, extended straight at both ends along its end
    segments by at least `extra` (and at least one end segment), so the end rings project onto it."""
    pts = [list(c) for c in centres]
    if len(pts) >= 2:
        def beyond(p, q):
            d = _sub(p, q)
            n = _norm(d)
            return _add(p, _mul(d, max(1.0, extra / n) if n > 1e-9 else 1.0))
        pts = [beyond(pts[0], pts[1])] + pts + [beyond(pts[-1], pts[-2])]
    cum = [0.0]
    for a, b in zip(pts, pts[1:]):
        cum.append(cum[-1] + _norm(_sub(b, a)))
    return pts, cum


def _project(p, poly, cum):
    """Arc length along poly of p's closest point on it."""
    best, best_s = math.inf, 0.0
    for k in range(len(poly) - 1):
        a, b = poly[k], poly[k + 1]
        ab = _sub(b, a)
        ll = _dot(ab, ab)
        t = 0.0 if ll < 1e-12 else max(0.0, min(1.0, _dot(_sub(p, a), ab) / ll))
        q = _add(a, _mul(ab, t))
        d = _dot(_sub(p, q), _sub(p, q))
        if d < best:
            best, best_s = d, cum[k] + t * math.sqrt(ll)
    return best_s


def _at(poly, cum, s):
    """The polyline's point at arc length s (clamped to its ends)."""
    if s <= cum[0]:
        return list(poly[0])
    for k in range(len(poly) - 1):
        if s <= cum[k + 1]:
            seg = cum[k + 1] - cum[k]
            t = 0.0 if seg < 1e-12 else (s - cum[k]) / seg
            return _add(poly[k], _mul(_sub(poly[k + 1], poly[k]), t))
    return list(poly[-1])


def _smooth(poly, half):
    """Each point the mean of the points within `half` of it along the polyline, the window shrunk symmetrically at
    the ends (the end points stay)."""
    out = []
    for k in range(len(poly)):
        h = min(half, k, len(poly) - 1 - k)
        out.append(_mean(poly[k - h:k + h + 1]))
    return out


def _initial_centreline(pts, adj, top):
    """A rough centreline: level sets of surface distance from the attachment tip, averaged. Near either end the level
    sets cut the rings obliquely (distance from one tip vertex runs round the end ring and the cap), so the bins
    within three cross-section radii of an end are left out and the line is extended straight there."""
    d = _dijkstra(len(pts), adj, [top])
    length = max(d)
    if length <= 0.0:
        raise ValueError('the strap has no length')
    nb = max(4, min(48, int(length / 2.0)))
    bins = [[] for _ in range(nb)]
    for i, x in enumerate(d):
        bins[min(nb - 1, int(nb * x / length))].append(pts[i])
    mids = [(k + 0.5) * length / nb for k in range(nb)]
    cents = [(_mean(b), m, max(_norm(_sub(p, _mean(b))) for p in b)) for b, m in zip(bins, mids) if b]
    rho = _median([c[2] for c in cents])
    keep = [c for c in cents if 3.0 * rho <= c[1] <= length - 3.0 * rho]
    if len(keep) < 2:
        keep = cents
    extra = (keep[0][1] if keep is not cents else 0.0) + length / nb
    return _polyline(_smooth([c[0] for c in keep], 2), extra)


# --- rows and their sections -----------------------------------------------------------------------------------------


def _row_positions(s):
    """(rows, spacing, how): rows [(position along the strap, True for a ring)]. A ring: at least 3 projections
    clustered (each within ROW_GAP_CM of the next) over no more than RING_SPAN_CM. The spacing: the median gap
    between neighbouring rings when there are at least three such gaps, else DEFAULT_ROW_CM. A row on every ring, and
    rows at that spacing through every stretch between rings (a knot, tilted rings, a gap) and from each end ring to
    its tip (the end row a quarter spacing in from the tip, where a section is not a point). how: 'rings' when every
    row is a ring, 'mixed' when some are, 'uniform' when none."""
    order = sorted(s)
    clusters = [[order[0], order[0], order[0], 1]]
    for x in order[1:]:
        c = clusters[-1]
        if x - c[1] <= ROW_GAP_CM:
            c[1] = x
            c[2] += x
            c[3] += 1
        else:
            clusters.append([x, x, x, 1])
    ring = [c[3] >= 3 and c[1] - c[0] <= RING_SPAN_CM for c in clusters]
    mean = [c[2] / c[3] for c in clusters]
    gaps = [mean[k + 1] - mean[k] for k in range(len(clusters) - 1) if ring[k] and ring[k + 1]]
    spacing = _median(gaps) if len(gaps) >= 3 else DEFAULT_ROW_CM
    rings = [m for m, r in zip(mean, ring) if r]
    lo, hi = order[0] + 0.25 * spacing, order[-1] - 0.25 * spacing

    def fill(a, b):
        """Positions strictly between a and b at about the spacing."""
        n = int(round((b - a) / spacing))
        return [a + k * (b - a) / n for k in range(1, n)] if n >= 2 else []

    if not rings:
        n = max(1, int(round((hi - lo) / spacing)))
        rows = [(lo + k * (hi - lo) / n, False) for k in range(n + 1)]
    else:
        rows = []
        if rings[0] - lo > 0.4 * spacing:
            rows += [(lo, False)] + [(x, False) for x in fill(lo, rings[0])]
        for k, x in enumerate(rings):
            rows.append((x, True))
            if k + 1 < len(rings):
                rows += [(y, False) for y in fill(x, rings[k + 1])]
        if hi - rings[-1] > 0.4 * spacing:
            rows += [(y, False) for y in fill(rings[-1], hi)] + [(hi, False)]
    merged = [rows[0]]
    for x in rows[1:]:
        if x[0] - merged[-1][0] < 0.4 * spacing:
            # a ring keeps its place against a row placed by spacing; two rings meet halfway
            prev = merged[-1]
            merged[-1] = prev if prev[1] and not x[1] else x if x[1] and not prev[1] else ((prev[0] + x[0]) / 2.0,
                                                                                         prev[1] and x[1])
        else:
            merged.append(x)
    count = sum(1 for _x, r in merged if r)
    how = 'rings' if count == len(merged) else ('uniform' if count == 0 else 'mixed')
    return merged, spacing, how


def _section(pts, tris, d, centre):
    """The segments [(p, q)] where the plane (signed distances d of the vertices) cuts the surface, the connected
    piece nearest centre (by its centroid); None when the plane cuts nothing."""
    parent, find, union = _union_find()
    segs = []
    # a vertex on the plane (to rounding) counts as ahead of it: a plane through a ring's vertices cuts nothing there
    # rather than a sliver of whichever of them rounding put behind
    d = [0.0 if abs(x) < PLANE_EPS_CM else x for x in d]
    for t in tris:
        cut = []
        for a, b in ((t[0], t[1]), (t[1], t[2]), (t[2], t[0])):
            if (d[a] >= 0.0) != (d[b] >= 0.0):
                cut.append((min(a, b), max(a, b)))
        if len(cut) == 2:
            segs.append(cut)
            union(cut[0], cut[1])
    if not segs:
        return None

    def at(e):
        a, b = e
        return _add(pts[a], _mul(_sub(pts[b], pts[a]), d[a] / (d[a] - d[b])))

    pieces = {}
    for e0, e1 in segs:
        pieces.setdefault(find(e0), []).append((at(e0), at(e1)))
    best = min(pieces.values(), key=lambda sg: _norm(_sub(_mean([p for s in sg for p in s]), centre)))
    return best


def _frame_of(sec, centre, t, axis=None):
    """(centre, wide, narrow, width, thickness, aspect) of a section square to t (sec: (weighted samples, extent
    points)): its principal axis (or `axis` when given, projected square to t), the extents along it and across, the
    middle of the extents."""
    samples, ends = sec
    u0 = _unit(_cross(t, [0.0, 0.0, 1.0] if abs(t[2]) < 0.9 else [1.0, 0.0, 0.0]))
    v0 = _cross(t, u0)
    if axis is None:
        wsum = cx = cy = 0.0
        acc = []
        for m, ln in samples:
            x, y = _dot(_sub(m, centre), u0), _dot(_sub(m, centre), v0)
            acc.append((x, y, ln))
            wsum += ln
            cx += x * ln
            cy += y * ln
        if wsum <= 0.0:
            return None
        cx, cy = cx / wsum, cy / wsum
        cxx = sum(ln * (x - cx) ** 2 for x, y, ln in acc)
        cyy = sum(ln * (y - cy) ** 2 for x, y, ln in acc)
        cxy = sum(ln * (x - cx) * (y - cy) for x, y, ln in acc)
        th = 0.5 * math.atan2(2.0 * cxy, cxx - cyy)
        wide = _unit(_add(_mul(u0, math.cos(th)), _mul(v0, math.sin(th))))
    else:
        wide = _unit(_sub(axis, _mul(t, _dot(axis, t))))
    narrow = _cross(t, wide)
    pw = [_dot(_sub(p, centre), wide) for p in ends]
    pn = [_dot(_sub(p, centre), narrow) for p in ends]
    w, h = max(pw) - min(pw), max(pn) - min(pn)
    mid = _add(centre, _add(_mul(wide, (max(pw) + min(pw)) / 2.0), _mul(narrow, (max(pn) + min(pn)) / 2.0)))
    return mid, wide, narrow, w, h, (w / h if h > 1e-9 else math.inf)


def _sections(pts, tris, poly, cum, rows, spacing, s):
    """Per row: (arc, centreline point, tangent, section, is a ring), the section (weighted samples, extent points)
    None when the row has none: where the plane square to the centreline cuts the surface (segment midpoints weighted
    by length, the segment ends), or where it misses (a tip) the vertices within half a spacing, flattened onto it."""
    h = max(0.5, 0.5 * spacing)
    out = []
    mid_arc = (rows[0][0] + rows[-1][0]) / 2.0
    for x, ring in rows:
        c = _at(poly, cum, x)
        t = _unit(_sub(_at(poly, cum, x + h), _at(poly, cum, x - h)))
        cut = c
        if ring:
            # a ring's plane just off its vertices, toward the strap's middle: the tube's own section there, never a
            # cap behind an end ring nor a fin or flap that meets the ring at a vertex (the row stays on the ring)
            cut = _add(c, _mul(t, RING_OFFSET * spacing * (1.0 if x <= mid_arc else -1.0)))
        d = [_dot(_sub(p, cut), t) for p in pts]
        segs = _section(pts, tris, d, cut)
        if segs is not None:
            sec = ([(_mul(_add(p, q), 0.5), _norm(_sub(q, p))) for p, q in segs], [p for sg in segs for p in sg])
        else:
            near = [_sub(pts[i], _mul(t, d[i])) for i in range(len(pts)) if abs(s[i] - x) <= 0.5 * spacing]
            sec = ([(p, 1.0) for p in near], near) if len(near) >= 3 else None
        out.append((x, c, t, sec, bool(ring)))
    return out


def _march(pts, tris, tip, t0, length):
    """The centreline traced along the strap from its attachment tip: a plane square to the current direction is moved
    MARCH_CM ahead of the last centre, the middle of the section it cuts (the piece nearest the predicted point) is
    the next centre, and the direction turns halfway toward the step just made. Starts just before the tip, ends
    where the plane cuts nothing (past the far tip) or only another part of the strap (farther from the predicted
    point than MARCH_LOST sections)."""
    c, t = _sub(tip, _mul(t0, MARCH_CM)), t0
    out, size = [], None
    for _ in range(int(2.0 * length / MARCH_CM) + 8):
        q = _add(c, _mul(t, MARCH_CM))
        d = [_dot(_sub(p, q), t) for p in pts]
        segs = _section(pts, tris, d, q)
        if segs is None:
            if out:
                break
            c = q
            continue
        f = _frame_of(([(_mul(_add(a, b), 0.5), _norm(_sub(b, a))) for a, b in segs], [p for sg in segs for p in sg]),
                      q, t)
        if f is None:
            if out:
                break
            c = q
            continue
        if out and _norm(_sub(f[0], q)) > MARCH_LOST * max(size, MARCH_CM):
            break
        if out:
            t = _unit(_add(t, _unit(_sub(f[0], out[-1][0]))))
        size = f[3] if size is None else max(size, f[3])
        out.append((f[0], f[3]))
        c = f[0]
    # a plane that only grazes an end (a cap, a tip vertex) cuts a sliver whose middle is not the strap's: such points
    # at either end (section under END_SLIVER_SHARE of the median width) are left out, and the line is extended
    # straight past them (END_REACH_CM, so a tapering tip's vertices still project onto it and get their rows)
    med = _median([w for _p, w in out])
    lo, hi = 0, len(out)
    while lo < hi and out[lo][1] < END_SLIVER_SHARE * med:
        lo += 1
    while hi > lo and out[hi - 1][1] < END_SLIVER_SHARE * med:
        hi -= 1
    kept = [p for p, _w in out[lo:hi]]
    if len(kept) < 2:
        raise ValueError('the strap could not be traced (%d sections)' % len(kept))
    return kept


def _carried_frames(secs):
    """Per section (centre, tangent, wide, narrow, width, thickness), the wide axis carried from the most strap-like
    section to both ends (module docstring)."""
    own = [_frame_of(sg, c, t) for _x, c, t, sg, _r in secs]
    # the reference: the most strap-like ring (any row when rings are under a quarter of the rows)
    pool = [k for k in range(len(secs)) if secs[k][4]]
    if len(pool) < max(3, len(secs) // 4):
        pool = list(range(len(secs)))
    ref = max(pool, key=lambda k: own[k][5] if own[k] and math.isfinite(own[k][5]) else -1.0)
    if own[ref] is None:
        raise ValueError('no section of the strap has an extent')
    out = [None] * len(secs)
    out[ref] = own[ref]
    for order in (range(ref + 1, len(secs)), range(ref - 1, -1, -1)):
        prev = own[ref][1]
        for k in order:
            _x, c, t, sg, ring = secs[k]
            carried = _unit(_sub(prev, _mul(t, _dot(prev, t))))
            mine = own[k]
            wide = carried if mine is None else mine[1] if _dot(mine[1], carried) >= 0.0 else _mul(mine[1], -1.0)
            cos_turn = math.cos(math.radians(MAX_TURN_DEG if ring else LOOSE_TURN_DEG))
            aspect = ASPECT_MIN if ring else LOOSE_ASPECT_MIN
            if mine is not None and mine[5] >= aspect and _dot(wide, carried) >= cos_turn:
                f = _frame_of(sg, c, t, wide)
            else:
                f = _frame_of(sg, c, t, carried)
            out[k] = f
            prev = f[1]
    # each centre in its row's plane (a ring's section is cut just off it)
    flat = []
    for k, f in enumerate(out):
        c, t = secs[k][1], secs[k][2]
        flat.append((_sub(f[0], _mul(t, _dot(_sub(f[0], c), t))), t, f[1], f[2], f[3], f[4]))
    return flat


def _settle_loose_rows(frames, ring):
    """Rows that are not rings (a knot, a flap joined to the strap, a stretch with no ring structure) evened out: their
    centres averaged with their neighbours' (two passes of 1-2-1) and their widths capped at LOOSE_WIDTH_CAP times
    the rings' median (all rows' when rings are under a quarter of them). A flap that joins the section where a plane cuts it would
    otherwise swing the row's centre and width out and fold the ribbon at rest; the strap's own rings are kept as
    read."""
    if all(ring):
        return frames
    widths = [f[4] for f, r in zip(frames, ring) if r]
    if len(widths) < max(3, len(frames) // 4):
        widths = [f[4] for f in frames]          # too few rings to say what the strap's width is
    cap = LOOSE_WIDTH_CAP * _median(widths)
    out = [list(f) for f in frames]
    for _ in range(2):
        cen = [f[0] for f in out]
        for k in range(len(out)):
            if ring[k]:
                continue
            a, b = cen[max(0, k - 1)], cen[min(len(out) - 1, k + 1)]
            out[k][0] = _mul(_add(_add(a, b), _mul(cen[k], 2.0)), 0.25)
    for k in range(len(out)):
        if not ring[k]:
            out[k][4] = min(out[k][4], cap)
    return [tuple(f) for f in out]


def _even_rails(frames, passes=None):
    """The rows' centres, wide axes and widths evened along the strap (1-2-1, `passes` times; the end rows stay): a row
    read a little off (a ring's centre or axis next to the knot) folds the rest ribbon there (Grux: the largest rest
    fold 21 -> 7.5 deg on the back straps, 10 -> 7 on the front). It does not change the turning the strap's rails
    hold in its own plane (their length differences, ~63 deg over the tail, 34 net): that is the strap's authored
    course across its width, kept by its edge lengths whatever the bending setting."""
    out = [list(f) for f in frames]
    for _ in range(RAIL_PASSES if passes is None else passes):
        prev = [list(f) for f in out]
        for k in range(1, len(out) - 1):
            a, b, c = prev[k - 1], prev[k], prev[k + 1]
            out[k][0] = _mul(_add(_add(a[0], c[0]), _mul(b[0], 2.0)), 0.25)
            t = b[1]
            w = _add(_add(a[2], c[2]), _mul(b[2], 2.0))
            w = _unit(_sub(w, _mul(t, _dot(w, t))))
            if _norm(w) > 0.0:
                out[k][2] = w
                out[k][3] = _cross(t, w)
            out[k][4] = (a[4] + c[4] + 2.0 * b[4]) / 4.0
    return [tuple(f) for f in out]


def _fold_deg(xyz, tris):
    """The largest angle between the normals of two ribbon triangles sharing an edge."""
    ns = [_unit(_cross(_sub(xyz[t[1]], xyz[t[0]]), _sub(xyz[t[2]], xyz[t[0]]))) for t in tris]
    by_edge = {}
    for k, t in enumerate(tris):
        for a, b in ((t[0], t[1]), (t[1], t[2]), (t[2], t[0])):
            by_edge.setdefault((min(a, b), max(a, b)), []).append(k)
    worst = 0.0
    for f in by_edge.values():
        if len(f) == 2:
            worst = max(worst, math.degrees(math.acos(max(-1.0, min(1.0, _dot(ns[f[0]], ns[f[1]]))))))
    return worst


def derive(points, tris, attach=None, columns=COLUMNS):
    """The ribbon for one strap piece (points: rest positions; tris: index triples into points).

    Returns {'kind': 'tube' | 'sheet' | 'flat', 'rule', 'why', ...}; for a tube also 'xyz' (ribbon particles), 'tris'
    (index triples into xyz), 'rows' (the row of each ribbon particle), 'source_rows' (the nearest row of each input
    point), 'columns', 'row_count', 'how' ('rings', 'mixed' or 'uniform'), 'iterations', 'spacing_cm', 'width_cm',
    'thickness_cm' (medians), 'widths', 'thicknesses', 'twist_deg' (the wide axis's total turn about the
    centreline), 'fold_deg' (the rest ribbon's largest fold), 'boundary_edges', 'closed', 'length_cm'. Raises
    ValueError for a piece that is not one connected surface, a centreline that does not settle, or a degenerate or
    folded ribbon."""
    if columns not in (2, 3):
        raise ValueError('columns must be 2 or 3, not %r' % (columns,))
    ids, pts = weld(points)
    wt = [[ids[i] for i in t] for t in tris]
    wt = [t for t in wt if len(set(t)) == 3]
    if len(pts) < 4 or not wt:
        raise ValueError('a strap needs at least four welded vertices and one triangle')
    edges = _edges(wt)
    adj = [[] for _ in pts]
    for a, b in edges:
        w = _norm(_sub(pts[a], pts[b]))
        adj[a].append((b, w))
        adj[b].append((a, w))
    d0 = _dijkstra(len(pts), adj, [0])
    if any(math.isinf(x) for x in d0):
        raise ValueError('the strap is not one connected surface (%d of %d vertices reached)'
                         % (sum(not math.isinf(x) for x in d0), len(pts)))
    used = {i for t in wt for i in t}
    if len(used) != len(pts):
        raise ValueError('%d welded vertices are on no triangle' % (len(pts) - len(used)))
    tip_a = max(range(len(pts)), key=lambda i: d0[i])
    da = _dijkstra(len(pts), adj, [tip_a])
    tip_b = max(range(len(pts)), key=lambda i: da[i])
    if attach is not None:
        top = min((tip_a, tip_b), key=lambda i: _norm(_sub(pts[i], attach)))
    else:
        top = tip_a if pts[tip_a][2] >= pts[tip_b][2] else tip_b
    boundary = [k for k, n in edges.items() if n == 1]
    length = max(_dijkstra(len(pts), adj, [top]))
    base = {'rule': RULE, 'boundary_edges': len(boundary), 'closed': not boundary,
            'length_cm': round(length, 3), 'particles_in': len(pts)}
    # a sheet's open boundary is its outline, running the strap's length; an open-ended tube's are its end rings
    span = max((_loop_span(loop, pts) for loop in _loops(boundary)), default=0.0)
    if span > SHEET_BOUNDARY_SHARE * length:
        return dict(base, kind='sheet', why='its open boundary spans %.1f cm of its %.1f cm length: a sheet, '
                                            'simulated as itself' % (span, length))
    rough, _cum = _initial_centreline(pts, adj, top)
    mids = _march(pts, wt, pts[top], _unit(_sub(rough[2], rough[0])), length)
    poly, cum = _polyline(mids, END_REACH_CM)
    s = [_project(p, poly, cum) for p in pts]
    rows, spacing, how = _row_positions(s)
    secs = [x for x in _sections(pts, wt, poly, cum, rows, spacing, s)
            if x[3] and _frame_of(x[3], x[1], x[2]) is not None]
    if len(secs) < 2:
        raise ValueError('the strap reads as %d section' % len(secs))
    frames = _carried_frames(secs)
    wmed = _median([f[4] for f in frames])
    floor = MIN_ROW_WIDTH_SHARE * wmed
    # a narrow row inside the strap is a misread section and is dropped; narrow rows at an end are a taper to a point
    # (the tip): kept at the floor width, so the ribbon reaches as far as the tube does (a tube vertex past the last
    # row is bound by extrapolation and swings with the last triangle, the farther past the more)
    lo, hi = 0, len(frames)
    while lo < hi and frames[lo][4] < floor:
        lo += 1
    while hi > lo and frames[hi - 1][4] < floor:
        hi -= 1
    keep = [k for k, f in enumerate(frames) if f[4] >= floor or k < lo or k >= hi]
    frames = [frames[k] if frames[k][4] >= floor else frames[k][:4] + (floor,) + frames[k][5:] for k in keep]
    secs = [secs[k] for k in keep]
    frames = _settle_loose_rows(frames, [x[4] for x in secs])
    frames = _even_rails(frames)
    widths = [f[4] for f in frames]
    thick = [f[5] for f in frames]
    if _median(thick) < FLAT_CM:
        return dict(base, kind='flat', why='median thickness %.3f cm: flat already, simulated as itself'
                                            % _median(thick))
    if len(frames) < 2:
        raise ValueError('the strap reads as %d row' % len(frames))
    offsets = [-0.5, 0.5] if columns == 2 else [-0.5, 0.0, 0.5]
    xyz, prow = [], []
    for k, (c, _t, wide, _n, w, _h) in enumerate(frames):
        for o in offsets:
            xyz.append(_add(c, _mul(wide, o * w)))
            prow.append(k)
    out_tris = []
    for k in range(len(frames) - 1):
        for c in range(columns - 1):
            a, b = k * columns + c, k * columns + c + 1
            cc, d = a + columns, b + columns
            out_tris += [[a, b, d], [a, d, cc]] if k % 2 == 0 else [[a, b, cc], [b, d, cc]]
    bad = [t for t in out_tris if _norm(_cross(_sub(xyz[t[1]], xyz[t[0]]), _sub(xyz[t[2]], xyz[t[0]])))
           <= DEGENERATE_CROSS]
    if bad:
        raise ValueError('%d degenerate ribbon triangles (first %s)' % (len(bad), bad[0]))
    fold = _fold_deg(xyz, out_tris)
    if fold > FOLD_MAX_DEG:
        raise ValueError('the rest ribbon folds %.0f deg between neighbouring triangles (at most %.0f)'
                         % (fold, FOLD_MAX_DEG))
    arcs = [x[0] for x in secs]
    s_of = [_project(p, poly, cum) for p in pts]
    source_rows = []
    for i in range(len(points)):
        x = s_of[ids[i]]
        source_rows.append(min(range(len(arcs)), key=lambda k: abs(arcs[k] - x)))
    twist = 0.0
    for f0, f1 in zip(frames, frames[1:]):
        twist += math.degrees(math.atan2(_dot(_cross(f0[2], f1[2]), f1[1]), _dot(f0[2], f1[2])))
    centres = [f[0] for f in frames]
    gaps = [_norm(_sub(b, a)) for a, b in zip(centres, centres[1:])]
    return dict(base, kind='tube', how=how, columns=columns, row_count=len(frames), traced=len(mids),
                why='a %s tube: simulated on a %d-row, %d-column ribbon on its mid-surface'
                    % ('closed' if not boundary else 'open-ended', len(frames), columns),
                xyz=[[round(c, 4) for c in p] for p in xyz], tris=out_tris, rows=prow, source_rows=source_rows,
                spacing_cm=round(_median(gaps), 3), width_cm=round(_median(widths), 3),
                thickness_cm=round(_median(thick), 3), widths=[round(w, 3) for w in widths],
                thicknesses=[round(h, 3) for h in thick], twist_deg=round(twist, 1), fold_deg=round(fold, 1),
                ring_rows=[bool(x[4]) for x in secs], rings=sum(1 for x in secs if x[4]),
                knot_rows=knot_rows([bool(x[4]) for x in secs]))


def knot_rows(ring_rows, run=KNOT_RUN):
    """How many rows from the attachment come before the strap's regular run: the first `run` rings in a row (a ring
    alone inside a knot does not start it). Those rows are the knot and its tail flap, held to the animation
    (strap_cloth.hold_knot). 0 when the strap starts on its rings, or has no such run (then nothing is a knot); never
    more than half the rows (a strap that is mostly irregular is not held by this rule)."""
    for k in range(len(ring_rows) - run + 1):
        if all(ring_rows[k:k + run]):
            return k if k <= len(ring_rows) // 2 else 0
    return 0


def summary(rib):
    """The ribbon's record without its geometry (what the profile and the probe print)."""
    return {k: v for k, v in rib.items() if k not in ('xyz', 'tris', 'rows', 'source_rows', 'widths', 'thicknesses',
                                                      'ring_rows')}


def collision_thickness(rib, thigh_radius_cm=None):
    """The collision thickness a ribbon needs so the drawn tube does not sink into a body. Legacy Chaos cloth collides
    particles, not faces (PerParticlePBDCollisionConstraint.cpp 167-190), and the particles are on the mid-surface:
    so at least half the tube's (median) thickness h. With a body of radius r (the thigh) pressing on a ribbon cell
    (a across, the row spacing b along), the cell's middle is nearest the body when its corners are held a thickness
    c off it: keeping the drawn inner face there clear needs c = sqrt((r + h/2)^2 + (a^2 + b^2) / 4) - r."""
    half = rib['thickness_cm'] / 2.0
    if not thigh_radius_cm:
        return round(half, 2)
    a = rib['width_cm'] / (rib['columns'] - 1)
    b = rib['spacing_cm']
    r = thigh_radius_cm
    return round(math.sqrt((r + half) ** 2 + (a * a + b * b) / 4.0) - r, 2)


# --- the binding, mirrored: how the engine draws the tube on the ribbon --------------------------------------------


def normals(xyz, tris):
    """Per particle the normalised sum of its triangles' unit normals (ClothingMeshUtils.cpp 178-209, sign aside)."""
    acc = [[0.0, 0.0, 0.0] for _ in xyz]
    for t in tris:
        n = _unit(_cross(_sub(xyz[t[1]], xyz[t[0]]), _sub(xyz[t[2]], xyz[t[0]])))
        for i in t:
            acc[i] = _add(acc[i], n)
    return [_unit(n) for n in acc]


def _closest_on_triangle(p, a, b, c):
    """Ericson's closest point on triangle abc to p."""
    ab, ac, ap = _sub(b, a), _sub(c, a), _sub(p, a)
    d1, d2 = _dot(ab, ap), _dot(ac, ap)
    if d1 <= 0 and d2 <= 0:
        return a
    bp = _sub(p, b)
    d3, d4 = _dot(ab, bp), _dot(ac, bp)
    if d3 >= 0 and d4 <= d3:
        return b
    vc = d1 * d4 - d3 * d2
    if vc <= 0 and d1 >= 0 and d3 <= 0:
        return _add(a, _mul(ab, d1 / (d1 - d3)))
    cp = _sub(p, c)
    d5, d6 = _dot(ab, cp), _dot(ac, cp)
    if d6 >= 0 and d5 <= d6:
        return c
    vb = d5 * d2 - d1 * d6
    if vb <= 0 and d2 >= 0 and d6 <= 0:
        return _add(a, _mul(ac, d2 / (d2 - d6)))
    va = d3 * d6 - d5 * d4
    if va <= 0 and (d4 - d3) >= 0 and (d5 - d6) >= 0:
        return _add(b, _mul(_sub(c, b), (d4 - d3) / ((d4 - d3) + (d5 - d6))))
    denom = 1.0 / (va + vb + vc)
    return _add(a, _add(_mul(ab, vb * denom), _mul(ac, vc * denom)))


def _det3(c0, c1, c2):
    return _dot(c0, _cross(c1, c2))


def _solve_embedding(p, a, b, c, na, nb, nc, start):
    """(u, v, w) with p = (1-u-v)(a + w na) + u (b + w nb) + v (c + w nc): the point on the triangle swept along its
    interpolated normals (the engine's coplanarity solve, ClothingMeshUtils.cpp 1035-1148), by Newton from start;
    None when it does not converge."""
    u, v, w = start
    for _ in range(30):
        bary = (1.0 - u - v, u, v)
        q = [sum(bk * (pk[i] + w * nk[i]) for bk, pk, nk in zip(bary, (a, b, c), (na, nb, nc))) for i in range(3)]
        f = _sub(q, p)
        if _norm(f) < 1e-9:
            return u, v, w
        ju = _sub(_add(b, _mul(nb, w)), _add(a, _mul(na, w)))
        jv = _sub(_add(c, _mul(nc, w)), _add(a, _mul(na, w)))
        jw = [bary[0] * na[i] + bary[1] * nb[i] + bary[2] * nc[i] for i in range(3)]
        det = _det3(ju, jv, jw)
        if abs(det) < 1e-12:
            return None
        rhs = _mul(f, -1.0)
        u += _det3(rhs, jv, jw) / det
        v += _det3(ju, rhs, jw) / det
        w += _det3(ju, jv, rhs) / det
    return None


def embed(points, xyz, tris):
    """Per point (triangle, barycentric (b0, b1, b2), distance along the interpolated normal): its nearest ribbon
    triangle (GetBestTriangleBaseIndex, ClothingMeshUtils.cpp 293-327) and its coordinates on the triangle swept
    along the particles' averaged normals (the engine's solve; its plane projection, 829-835, when that fails)."""
    ns = normals(xyz, tris)
    out = []
    for p in points:
        best = None
        for k, t in enumerate(tris):
            q = _closest_on_triangle(p, *(xyz[i] for i in t))
            d = _norm(_sub(p, q))
            if best is None or d < best[0]:
                best = (d, k)
        t = tris[best[1]]
        a, b, c = (xyz[i] for i in t)
        n = _unit(_cross(_sub(b, a), _sub(c, a)))
        dist = _dot(_sub(p, a), n)
        q = _sub(p, _mul(n, dist))
        v0, v1, v2 = _sub(b, a), _sub(c, a), _sub(q, a)
        d00, d01, d11 = _dot(v0, v0), _dot(v0, v1), _dot(v1, v1)
        d20, d21 = _dot(v2, v0), _dot(v2, v1)
        den = d00 * d11 - d01 * d01
        u = (d11 * d20 - d01 * d21) / den
        v = (d00 * d21 - d01 * d20) / den
        got = _solve_embedding(p, a, b, c, ns[t[0]], ns[t[1]], ns[t[2]], (u, v, dist))
        if got is not None:
            u, v, dist = got
        out.append((best[1], (1.0 - u - v, u, v), dist))
    return out


def draw(embedding, xyz, tris):
    """The drawn positions on a (deformed) ribbon: sum_i b_i (P_i + d N_i), N the ribbon's particle normals
    (GpuSkinCacheComputeShader.usf 313-319)."""
    ns = normals(xyz, tris)
    out = []
    for k, bary, dist in embedding:
        t = tris[k]
        p = [0.0, 0.0, 0.0]
        for i, b in zip(t, bary):
            p = _add(p, _mul(_add(xyz[i], _mul(ns[i], dist)), b))
        out.append(p)
    return out


def bind_offsets(points, xyz, tris):
    """Each point's distance along the normal from the ribbon as bound (the |d| the binding stores)."""
    return [abs(e[2]) for e in embed(points, xyz, tris)]
