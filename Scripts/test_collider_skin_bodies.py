"""collider_autofit.skin_bodies: the skin covered by several tapered capsules, each band's radius counting in its own
piece, an oval cross-section split in two, each capsule giving way to the garment on its own."""
import math

import collider_autofit as af


def _out(p, c):
    t, q = af.seg_closest(p, c['near'], c['far'])
    return math.dist(p, q) - (c['radius_cm'][0] + (c['radius_cm'][1] - c['radius_cm'][0]) * t)


def _depth(p, caps):
    """How far p is inside the deepest of the capsules (cm, < 0 outside all)."""
    return max(-_out(p, c) for c in caps)


def _ring(rx, ry, z, around=48):
    return [[rx * math.cos(2 * math.pi * k / around), ry * math.sin(2 * math.pi * k / around), z] for k in range(around)]


OVAL = [p for i in range(11) for p in _ring(20.0, 10.0, -40.0 * i / 10)]


def test_an_oval_limb_is_two_capsules_that_cover_it_and_stand_close_to_its_narrow_side():
    one = af.skin_capsule(OVAL, [0, 0, 0], [0, 0, -40])
    got = af.skin_bodies(OVAL, [0, 0, 0], [0, 0, -40])
    assert got['split'] and {c['lobe'] for c in got['capsules']} == {-1, 1}
    assert got['uncovered']['max_cm'] < 0.5                                 # together they cover the skin
    front = [0.0, 11.0, -20.0]                                               # 1 cm off the narrow side
    assert _depth(front, [one]) > 8.0                                        # the one capsule holds it 8.9 cm deep
    assert _depth(front, got['capsules']) < 0.0                              # the two leave it outside


def test_a_garment_point_is_given_room_and_the_skin_it_bares_is_stated():
    line = [[x, 12.5, -20.0 + z] for x in (-4.0, 0.0, 4.0) for z in (-8.0, 0.0, 8.0)]   # 2.5 cm off the skin
    got = af.skin_bodies(OVAL, [0, 0, 0], [0, 0, -40], garment=[(p, 1.0) for p in line])
    assert max(_depth(p, got['capsules']) for p in line) <= 1.0 + 0.05       # at most its thickness inside
    assert got['uncovered']['max_cm'] < 1.0 and got['uncovered']['points'] > 0


def _hip(top=16.0, low=10.0):
    """A limb along -Z, `top` cm round over its first 12 cm (the glute and groin a thigh's weights take in), `low`
    below."""
    pts = []
    for i in range(31):
        z = -60.0 * i / 30
        r = top if z > -12.0 else low if z < -18.0 else top + (low - top) * (-12.0 - z) / 6.0
        pts += _ring(r, r, z)
    return pts


def test_the_hip_band_counts_only_in_its_own_piece():
    skin = _hip()
    one = af.skin_capsule(skin, [0, 0, 0], [0, 0, -60])
    got = af.skin_bodies(skin, [0, 0, 0], [0, 0, -60])
    hip = [c for c in got['capsules'] if c['piece'] == 0][0]
    knee = [c for c in got['capsules'] if c['piece'] == 1][0]
    # one straight taper through the bands, lifted to the hip band, stands 3.3 cm past the skin 6 cm below the hip band...
    assert _depth([10.5, 0.0, -24.0], [one]) > 3.0
    # ...the knee piece does not carry the hip band
    assert knee['radius_cm'][0] < 11.5 and knee['radius_cm'][1] < 11.5
    assert hip['radius_cm'][0] >= 15.5 and got['uncovered']['max_cm'] < 0.5


def test_a_round_limb_is_not_split():
    skin = [p for i in range(11) for p in _ring(10.0, 10.0, -40.0 * i / 10)]
    got = af.skin_bodies(skin, [0, 0, 0], [0, 0, -40])
    assert not got['split'] and {c['lobe'] for c in got['capsules']} == {0}
    assert all(9.5 < r < 10.8 for c in got['capsules'] for r in c['radius_cm'])


def test_a_part_with_no_aim_bone_runs_along_its_long_axis():
    foot = [[x, y, z] for x in range(-4, 25, 2) for y in (-5, 0, 5) for z in (0, 6)]
    a, b = af.principal_segment(foot)
    assert 22.0 < abs(b[0] - a[0]) <= 28.0 and abs(b[1] - a[1]) < 1.0


def test_no_bodies_from_too_few_directions():
    assert af.skin_bodies([], [0, 0, 0], [0, 0, -40]) is None

def test_garment_points_inside_the_skin_are_counted_and_never_cut_the_body():
    # round 13: the hung rows' path ran up to 15.8 cm inside the thigh's own skin; cleared to the core, the thigh bared
    # 4.5 cm of skin and the cloth lay in it. A point in the skin is where the leg is: counted, not obeyed
    inside = [[x, 8.0, -20.0 + z] for x in (-4.0, 0.0, 4.0) for z in (-8.0, 0.0, 8.0)]     # 2 cm under the skin
    got = af.skin_bodies(OVAL, [0, 0, 0], [0, 0, -40], garment=[(p, 1.0) for p in inside])
    assert got['in_skin']['points'] == len(inside) and 1.5 < got['in_skin']['max_cm'] < 4.0
    assert got['uncovered']['max_cm'] < 0.5
    assert not any(c.get('garment') for c in got['capsules'])


def test_the_skin_depth_reads_the_outline_at_the_points_own_angle():
    outs = af._band_outlines(OVAL, [0, 0, 0], [0, 0, -40], af.SKIN_BANDS, af.SKIN_SECTORS)
    assert abs(af.skin_depth([0.0, 9.0, -20.0], outs, [0, 0, 0], [0, 0, -40]) - 1.0) < 1.2      # narrow side
    assert abs(af.skin_depth([19.0, 0.0, -20.0], outs, [0, 0, 0], [0, 0, -40]) - 1.0) < 1.2     # wide side
    assert af.skin_depth([0.0, 0.0, 30.0], outs, [0, 0, 0], [0, 0, -40]) == float('-inf')      # off the limb
