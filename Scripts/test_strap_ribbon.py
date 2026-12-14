"""strap_ribbon: a tube strap's ribbon on its mid-surface, proven on synthetic straps, and the tube drawn on it the way
the engine's mesh-to-mesh binding draws it."""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import strap_cloth as sc  # noqa: E402
import strap_ribbon as sr  # noqa: E402

W, H, STEP = 3.46, 1.29, 2.33       # the loin-cloth straps' cross-section and ring spacing


def _rot(v, axis, ang):
    """v turned by ang radians about the unit axis (Rodrigues)."""
    c, s = math.cos(ang), math.sin(ang)
    k = axis
    d = sum(a * b for a, b in zip(k, v))
    x = [k[1] * v[2] - k[2] * v[1], k[2] * v[0] - k[0] * v[2], k[0] * v[1] - k[1] * v[0]]
    return [v[i] * c + x[i] * s + k[i] * d * (1 - c) for i in range(3)]


def tube(rows=30, step=STEP, ring=16, width=W, depth=H, radius=None, twist_deg=0.0, taper=1.0, z0=100.0,
         caps=True, apex=0.0):
    """A closed strap: rings of `ring` vertices on a rounded rectangle (width x depth; the width scaled linearly to
    `taper` x at the far end, the section turned by twist_deg in all about the centreline) every `step` along a
    centreline hanging down -Z from z0, straight or (radius) bent in the XZ plane; fan caps on a centre vertex at
    both ends (apex: that vertex moved out along the centreline). Returns (points, tris, centres)."""
    pts, centres = [], []
    length = step * (rows - 1)
    for r in range(rows):
        s = r * step
        if radius:
            a = s / radius
            c = [radius * (1 - math.cos(a)), 0.0, z0 - radius * math.sin(a)]
            t = [math.sin(a), 0.0, -math.cos(a)]
        else:
            c, t = [0.0, 0.0, z0 - s], [0.0, 0.0, -1.0]
        n1 = [0.0, 1.0, 0.0]                                    # square to t in both cases
        n2 = [t[1] * n1[2] - t[2] * n1[1], t[2] * n1[0] - t[0] * n1[2], t[0] * n1[1] - t[1] * n1[0]]
        tw = math.radians(twist_deg) * (s / length if length else 0.0)
        wide, narrow = _rot(n2, t, tw), _rot(n1, t, tw)
        w = width * (1.0 + (taper - 1.0) * (s / length if length else 0.0))
        for j in range(ring):
            th = 2 * math.pi * j / ring
            x = w / 2 * math.copysign(abs(math.cos(th)) ** 0.5, math.cos(th))
            y = depth / 2 * math.copysign(abs(math.sin(th)) ** 0.5, math.sin(th))
            pts.append([c[k] + wide[k] * x + narrow[k] * y for k in range(3)])
        centres.append((c, t))
    tris = []
    for r in range(rows - 1):
        for j in range(ring):
            a, b = r * ring + j, r * ring + (j + 1) % ring
            tris += [[a, b, b + ring], [a, b + ring, a + ring]]
    if caps:
        for r, sign in ((0, -1.0), (rows - 1, 1.0)):
            c, t = centres[r]
            pts.append([c[k] + sign * apex * t[k] for k in range(3)])
            cv = len(pts) - 1
            for j in range(ring):
                a, b = r * ring + j, r * ring + (j + 1) % ring
                tris.append([cv, b, a] if r == 0 else [cv, a, b])
    return pts, tris, [c for c, _t in centres]


def _dist(a, b):
    return math.dist(a, b)


def test_a_straight_closed_tube_gives_a_two_column_ribbon_one_row_per_ring():
    pts, tris, centres = tube()
    assert sc.measure(pts, tris)['closed'] is True
    rib = sr.derive(pts, tris)
    assert rib['kind'] == 'tube' and rib['closed'] and rib['how'] == 'rings'
    assert rib['row_count'] == 30 and len(rib['xyz']) == 60 and rib['columns'] == 2
    assert math.isclose(rib['spacing_cm'], STEP, abs_tol=0.01)
    assert math.isclose(rib['width_cm'], W, abs_tol=0.01) and math.isclose(rib['thickness_cm'], H, abs_tol=0.01)
    # row 0 at the attachment (the higher end), each row's two particles either side of the centreline, on the wide
    # axis (X here) at the full width
    for k, c in enumerate(centres):
        a, b = rib['xyz'][2 * k], rib['xyz'][2 * k + 1]
        mid = [(a[i] + b[i]) / 2 for i in range(3)]
        assert _dist(mid, c) < 0.01 and math.isclose(_dist(a, b), W, abs_tol=0.01) and abs(a[1] - b[1]) < 0.01
    # an open surface: the factory's simulation mesh is no longer a closed beam
    m = sc.measure(rib['xyz'], rib['tris'])
    assert m['closed'] is False and m['boundary_edges'] == 2 * 29 + 2 and m['degenerate_triangles'] == 0
    # every tube vertex takes its ring's row; the caps' centres their end rows
    assert rib['source_rows'][:16] == [0] * 16 and rib['source_rows'][-2:] == [0, 29]
    assert sorted(set(rib['rows'])) == list(range(30))


def test_the_ribbon_triangles_wind_one_way():
    pts, tris, _c = tube(rows=6)
    rib = sr.derive(pts, tris)
    ns = []
    for t in rib['tris']:
        a, b, c = (rib['xyz'][i] for i in t)
        u = [b[i] - a[i] for i in range(3)]
        v = [c[i] - a[i] for i in range(3)]
        ns.append([u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]])
    assert all(sum(n[i] * ns[0][i] for i in range(3)) > 0 for n in ns)      # flat strip: one normal direction


def test_a_curved_tube_follows_its_arc():
    pts, tris, centres = tube(rows=27, radius=30.0)          # 60 cm bent through 115 deg
    rib = sr.derive(pts, tris)
    assert rib['row_count'] == 27 and math.isclose(rib['spacing_cm'], STEP, abs_tol=0.02)
    for k, c in enumerate(centres):
        a, b = rib['xyz'][2 * k], rib['xyz'][2 * k + 1]
        assert _dist([(a[i] + b[i]) / 2 for i in range(3)], c) < 0.1      # the evened rows sit within 1 mm
    assert all(math.isclose(w, W, abs_tol=0.05) for w in rib['widths'])
    assert all(math.isclose(h, H, abs_tol=0.05) for h in rib['thicknesses'])


def test_a_twisted_tube_twists_the_ribbon_without_flipping():
    pts, tris, _c = tube(rows=30, twist_deg=180.0)
    rib = sr.derive(pts, tris)
    assert math.isclose(abs(rib['twist_deg']), 180.0, abs_tol=2.0)
    assert all(math.isclose(w, W, abs_tol=0.05) for w in rib['widths'])
    for k in range(29):                                       # successive rows turn by 180/29 deg, never by 180
        a0, b0 = rib['xyz'][2 * k], rib['xyz'][2 * k + 1]
        a1, b1 = rib['xyz'][2 * k + 2], rib['xyz'][2 * k + 3]
        u = [b0[i] - a0[i] for i in range(2)]
        v = [b1[i] - a1[i] for i in range(2)]
        cos = (u[0] * v[0] + u[1] * v[1]) / (math.hypot(*u) * math.hypot(*v))
        assert cos > math.cos(math.radians(10.0))


def test_a_tapered_tube_tapers_the_ribbon():
    pts, tris, _c = tube(rows=20, taper=0.5)
    rib = sr.derive(pts, tris)
    ws = rib['widths']
    assert math.isclose(ws[0], W, abs_tol=0.02) and math.isclose(ws[-1], W / 2, abs_tol=0.02)
    assert all(b <= a + 1e-6 for a, b in zip(ws, ws[1:]))


def test_three_columns_put_a_particle_on_the_centreline():
    pts, tris, centres = tube(rows=8)
    rib = sr.derive(pts, tris, columns=3)
    assert len(rib['xyz']) == 24 and len(rib['tris']) == 4 * 7
    assert all(_dist(rib['xyz'][3 * k + 1], c) < 0.01 for k, c in enumerate(centres))
    with pytest.raises(ValueError):
        sr.derive(pts, tris, columns=4)


def test_a_pointed_cap_and_an_open_ended_tube_keep_one_row_per_ring():
    pts, tris, _c = tube(rows=12, apex=0.8)                  # the cap's centre 0.8 cm beyond the end ring
    rib = sr.derive(pts, tris)
    assert rib['row_count'] == 12
    pts, tris, _c = tube(rows=12, caps=False)                # open at both ends: still a tube, still stiff
    rib = sr.derive(pts, tris)
    assert rib['kind'] == 'tube' and not rib['closed'] and rib['row_count'] == 12


def test_the_attachment_end_is_row_zero():
    pts, tris, centres = tube(rows=10)
    rib = sr.derive(pts, tris)
    assert rib['xyz'][0][2] > rib['xyz'][-1][2]               # the higher end by default
    rib = sr.derive(pts, tris, attach=[0.0, 0.0, -50.0])     # attached at the bottom
    assert rib['xyz'][0][2] < rib['xyz'][-1][2]


def test_a_sheet_and_a_flat_strap_pass_through():
    pts, tris = [], []
    for r in range(25):                                      # the probe's flat ribbon: two vertices a row
        pts += [[0.0, 0.0, -5.0 * r], [2.0, 0.0, -5.0 * r]]
    for r in range(24):
        a, b, c, d = 2 * r, 2 * r + 1, 2 * r + 2, 2 * r + 3
        tris += [[a, b, c], [b, d, c]]
    rib = sr.derive(pts, tris)
    assert rib['kind'] == 'sheet' and 'xyz' not in rib
    thin, ttris, _c = tube(rows=10, depth=0.02)              # a closed tube with no thickness to speak of
    assert sr.derive(thin, ttris)['kind'] == 'flat'


def test_a_strap_with_no_ring_structure_is_cut_every_two_cm():
    pts, tris, _c = tube(rows=101, step=0.3)                 # rings closer than a row gap: no rings to read
    rib = sr.derive(pts, tris)
    assert rib['how'] == 'uniform' and math.isclose(rib['spacing_cm'], 2.0, abs_tol=0.15)


def test_tilted_rings_still_give_a_flat_unfolded_ribbon():
    pts, tris, _c = tube(rows=46)
    tilted = [[p[0], p[1], p[2] + 0.4 * p[0]] for p in pts]       # every ring tilted ~22 deg off square
    rib = sr.derive(tilted, tris)
    assert rib['kind'] == 'tube' and rib['fold_deg'] < 5.0
    # rows square to the strap: the section is the tube's own, whatever the rings' tilt
    inner = rib['widths'][3:-3]                         # the evened rows next to the narrow cap rows aside
    assert all(math.isclose(w, W, abs_tol=0.1) for w in inner)
    # no rings to read (only the flat caps cluster): rows every ~2 cm
    assert rib['rings'] <= 4 and rib['knot_rows'] == 0 and 1.8 <= rib['spacing_cm'] <= 2.4
    emb = sr.embed(tilted, rib['xyz'], rib['tris'])
    assert max(_dist(a, b) for a, b in zip(tilted, sr.draw(emb, rib['xyz'], rib['tris']))) < 1e-4


def test_a_flap_joined_to_the_strap_does_not_fold_the_ribbon():
    pts, tris, centres = tube(rows=30)
    # a fin out of one side between rings 3 and 6 (a knot's tail): two vertices 2.5 cm out, joined to the side wall
    ring = 16
    side = [3 * ring, 6 * ring]                               # vertex 0 of a ring is at +x (the wide side)
    fin = [[pts[i][0] + 2.5, pts[i][1], pts[i][2]] for i in side]
    base = len(pts)
    pts = pts + fin
    tris = tris + [[side[0], base, side[1]], [base, base + 1, side[1]]]
    rib = sr.derive(pts, tris)
    assert rib['kind'] == 'tube' and rib['fold_deg'] < 15.0
    assert max(rib['widths']) <= sr.LOOSE_WIDTH_CAP * W + 0.01


def test_knot_rows_end_at_the_first_run_of_rings():
    assert sr.knot_rows([True] * 10) == 0
    assert sr.knot_rows([False, False, True, False, True, True, True, True, True, True]) == 4   # a lone ring in it
    assert sr.knot_rows([False] * 10) == 0                                    # no regular run: nothing is a knot
    assert sr.knot_rows([False] * 7 + [True] * 3) == 0                        # past half the rows: not this rule


def test_a_knotted_top_is_counted_and_the_regular_strap_below_it_is_not():
    pts, tris, centres = tube(rows=30)
    ring = 16
    knotted = [[p[0], p[1], p[2] + (0.5 * p[0] if i < 5 * ring else 0.0)] for i, p in enumerate(pts)]  # top 5 rings
    rib = sr.derive(knotted, tris)
    assert rib['kind'] == 'tube' and 1 <= rib['knot_rows'] <= 7
    assert all(rib['ring_rows'][rib['knot_rows']:rib['knot_rows'] + 10])
    assert sr.derive(pts, tris)['knot_rows'] == 0                             # a strap that starts on its rings


def test_the_ribbon_reaches_a_pointed_tip():
    pts, tris, _c = tube(rows=30, taper=0.05)                                 # tapering to a near point
    rib = sr.derive(pts, tris)
    last = [(a + b) / 2 for a, b in zip(rib['xyz'][-2], rib['xyz'][-1])]
    prev = [(a + b) / 2 for a, b in zip(rib['xyz'][-4], rib['xyz'][-3])]
    d = [a - b for a, b in zip(last, prev)]
    n = math.sqrt(sum(x * x for x in d))
    past = max(sum((p[k] - last[k]) * d[k] / n for k in range(3)) for p in pts)
    assert past < 0.6 * STEP and rib['widths'][-1] >= sr.MIN_ROW_WIDTH_SHARE * rib['width_cm'] - 1e-6


def test_a_piece_in_two_parts_is_refused():
    a, ta, _c = tube(rows=5)
    b, tb, _c = tube(rows=5, z0=0.0)
    with pytest.raises(ValueError, match='connected'):
        sr.derive(a + b, ta + [[i + len(a) for i in t] for t in tb])


def test_collision_thickness_keeps_the_drawn_tube_out_of_the_body():
    pts, tris, _c = tube()
    rib = sr.derive(pts, tris)
    assert sr.collision_thickness(rib) == round(H / 2, 2)
    # a cell's middle over a sphere of radius 8 with its corners a thickness out: the inner face clears it
    want = math.sqrt((8.0 + H / 2) ** 2 + (W ** 2 + STEP ** 2) / 4.0) - 8.0
    assert sr.collision_thickness(rib, 8.0) == round(want, 2)
    assert math.isclose(want, 0.893, abs_tol=0.002)
    three = sr.collision_thickness(sr.derive(pts, tris, columns=3), 8.0)
    assert three == round(math.sqrt((8.0 + H / 2) ** 2 + ((W / 2) ** 2 + STEP ** 2) / 4.0) - 8.0, 2) and three < want


# --- the tube drawn on its ribbon (the engine's binding, mirrored) --------------------------------------------------


def _ring_extent(points):
    """(width, thickness) of a ring of drawn points: its largest and smallest principal extents."""
    c, axes = sc.principal_axes(points)
    ext = []
    for a in axes:
        pr = [sum((p[i] - c[i]) * a[i] for i in range(3)) for p in points]
        ext.append(max(pr) - min(pr))
    return ext[0], ext[1]


@pytest.mark.parametrize('kw', [dict(rows=10), dict(rows=16, twist_deg=160.0), dict(rows=12, radius=8.0)])
def test_the_tube_is_bound_half_a_thickness_off_the_ribbon_and_redrawn_exactly_at_rest(kw):
    pts, tris, _c = tube(**kw)
    rib = sr.derive(pts, tris)
    off = sr.bind_offsets(pts, rib['xyz'], rib['tris'])
    assert max(off) <= H / 2 + 0.05
    # bound on the triangle swept along the particles' normals (the engine's solve), a twisted or curved rest
    # ribbon redraws its tube where it is
    emb = sr.embed(pts, rib['xyz'], rib['tris'])
    drawn = sr.draw(emb, rib['xyz'], rib['tris'])
    assert max(_dist(a, b) for a, b in zip(pts, drawn)) < 1e-6


def _bend(p, radius, z0=100.0):
    """The strap bent about an axis along its width (X) at y = radius: the easy bend of a hanging strap."""
    s = z0 - p[2]
    a = s / radius
    r = radius - p[1]
    return [p[0], radius - r * math.cos(a), z0 - r * math.sin(a)]


def _twist(p, deg_per_cm, z0=100.0):
    a = math.radians(deg_per_cm * (z0 - p[2]))
    return [p[0] * math.cos(a) - p[1] * math.sin(a), p[0] * math.sin(a) + p[1] * math.cos(a), p[2]]


@pytest.mark.parametrize('deform,tol', [(lambda p: _bend(p, 10.0), 0.15), (lambda p: _bend(p, 4.0), 0.3),
                                        (lambda p: _twist(p, 4.5), 0.15)])
def test_bent_or_twisted_the_drawn_tube_keeps_its_section(deform, tol):
    rows, ring = 16, 16
    pts, tris, _c = tube(rows=rows, ring=ring)
    rib = sr.derive(pts, tris)
    emb = sr.embed(pts, rib['xyz'], rib['tris'])
    drawn = sr.draw(emb, [deform(p) for p in rib['xyz']], rib['tris'])
    want = [deform(p) for p in pts]
    # the faces ride the ribbon at their distance: the drawn tube is the deformed tube within tol
    assert max(_dist(a, b) for a, b in zip(drawn, want)) < tol
    for r in range(1, rows - 1):                              # every inner ring keeps its width and thickness
        w, h = _ring_extent(drawn[r * ring:(r + 1) * ring])
        assert math.isclose(w, W, rel_tol=0.05) and math.isclose(h, H, rel_tol=0.08)
