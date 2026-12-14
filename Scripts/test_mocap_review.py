"""Host tests for Scripts/mocap_review.py: the lineup's slots, its camera and how walkers are placed (#67, #70)."""
import json
import math

import pytest

import mocap_review as mv


def test_slots_keep_the_gap_at_every_frame_even_when_bodies_travel_different_distances():
    n = 41
    slow = [2.0 * (k - 20) for k in range(n)]                  # a small body: 80 cm over the take
    fast = [3.0 * (k - 20) for k in range(n)]                  # a big body: 120 cm
    ys, row = mv.slots([100.0, 140.0], [slow, fast], gap=15.0)
    gaps = [(ys[1] + fast[k] - 70.0) - (ys[0] + slow[k] + 50.0) for k in range(n)]
    assert min(gaps) == pytest.approx(15.0)                    # never closer than the gap, and no wider than needed
    left, right = ys[0] - 50.0, ys[1] + 70.0
    assert left + right == pytest.approx(0.0)                  # the row is centred on 0
    assert row == pytest.approx(right - left)


def test_slots_with_no_drift_are_edge_to_edge_plus_the_gap():
    ys, _ = mv.slots([100.0, 140.0, 90.0], [[0.0] * 5] * 3, gap=15.0)
    assert ys[1] - ys[0] == pytest.approx(50.0 + 15.0 + 70.0)
    assert ys[2] - ys[1] == pytest.approx(70.0 + 15.0 + 45.0)


def test_three_bodies_that_travel_different_distances_keep_the_gap_between_every_pair():
    n = 41
    lengths = [100.0, 60.0, 140.0]
    rel = [[s * (k - 20) for k in range(n)] for s in (3.0, 1.0, 2.0)]
    ys, row = mv.slots(lengths, rel, gap=15.0)
    for i in range(3):
        for j in range(i + 1, 3):
            gaps = [(ys[j] + rel[j][k] - lengths[j] / 2) - (ys[i] + rel[i][k] + lengths[i] / 2) for k in range(n)]
            assert min(gaps) >= 15.0 - 1e-9, (i, j)
    left, right = ys[0] - lengths[0] / 2, ys[2] + lengths[2] / 2
    assert left + right == pytest.approx(0.0) and row == pytest.approx(right - left)


def _span(lo, hi, n=5):
    """A body's reach along Y, the same at each of n frames (relative to its placed root)."""
    return {'lo': [lo] * n, 'hi': [hi] * n}


def test_a_long_forward_prop_gets_a_neighbour_gap_that_clears_it():
    # 100 cm bodies; the left one carries a weapon whose tip is 250 cm ahead of its root (bounds reach 50)
    still = [[0.0] * 5] * 2
    ys, _ = mv.slots([100.0, 100.0], still, gap=15.0, spans=[_span(-50.0, 250.0), _span(-50.0, 50.0)])
    assert ys[1] - ys[0] == pytest.approx(250.0 + 15.0 + 50.0)         # tip, gap, then the neighbour's back edge
    bare, _ = mv.slots([100.0, 100.0], still, gap=15.0)
    assert bare[1] - bare[0] == pytest.approx(50.0 + 15.0 + 50.0)      # what the bounds alone left: the tip went through


def test_the_prop_only_widens_the_gap_at_the_frame_it_reaches_out():
    spans = [{'lo': [-50.0] * 4, 'hi': [50.0, 50.0, 300.0, 50.0]}, _span(-50.0, 50.0, 4)]
    ys, _ = mv.slots([100.0, 100.0], [[0.0] * 4] * 2, gap=15.0, spans=spans)
    assert ys[1] - ys[0] == pytest.approx(300.0 + 15.0 + 50.0)


def test_bodies_whose_reach_stays_inside_their_bounds_keep_todays_spacing():
    lengths, rel = [100.0, 140.0, 90.0], [[2.0 * (k - 2) for k in range(5)], [0.0] * 5, [-1.0 * (k - 2) for k in range(5)]]
    spans = [_span(-50.0, 50.0), _span(-70.0, 70.0), _span(-45.0, 45.0)]
    assert mv.slots(lengths, rel, gap=15.0, spans=spans) == mv.slots(lengths, rel, gap=15.0)


def test_a_prop_that_points_backwards_does_not_push_the_neighbour_on_its_other_side():
    # the middle body's weapon points back toward the LEFT body (order: left, middle, right)
    spans = [_span(-50.0, 50.0), _span(-300.0, 50.0), _span(-50.0, 50.0)]
    ys, _ = mv.slots([100.0] * 3, [[0.0] * 5] * 3, gap=15.0, spans=spans)
    assert ys[2] - ys[1] == pytest.approx(50.0 + 15.0 + 50.0)           # right of it: unchanged
    assert ys[1] - ys[0] == pytest.approx(50.0 + 15.0 + 300.0)          # left of it: clears the weapon


def test_mirrored_cases_give_the_same_gap():
    forward = mv.slots([100.0, 100.0], [[0.0] * 5] * 2, gap=15.0, spans=[_span(-50.0, 250.0), _span(-50.0, 50.0)])
    backward = mv.slots([100.0, 100.0], [[0.0] * 5] * 2, gap=15.0, spans=[_span(-50.0, 50.0), _span(-250.0, 50.0)])
    assert forward[0][1] - forward[0][0] == pytest.approx(backward[0][1] - backward[0][0])


def test_a_prop_reaching_past_its_neighbour_also_clears_the_third_body():
    # the left body's weapon reaches 600 cm; the middle body is narrow, so the third body is within the weapon's reach
    spans = [_span(-50.0, 600.0), _span(-20.0, 20.0), _span(-50.0, 50.0)]
    ys, _ = mv.slots([100.0, 40.0, 100.0], [[0.0] * 5] * 3, gap=15.0, spans=spans)
    assert ys[2] - ys[0] >= 600.0 + 15.0 + 50.0 - 1e-9
    assert ys[1] - ys[0] >= 600.0 + 15.0 + 20.0 - 1e-9                  # and the middle one is no exception


def test_a_three_body_cast_with_a_weapon_in_the_middle_keeps_every_pair_clear_at_every_frame():
    n = 6
    rel = [[3.0 * k for k in range(n)], [2.0 * k for k in range(n)], [2.5 * k for k in range(n)]]
    # a span already holds the body's travel (its points' Y at each frame, relative to its placed root)
    spans = [{'lo': [-40.0 + rel[0][k] for k in range(n)], 'hi': [40.0 + rel[0][k] for k in range(n)]},
             {'lo': [-60.0 + rel[1][k] for k in range(n)], 'hi': [60.0 + 40.0 * k + rel[1][k] for k in range(n)]},
             {'lo': [-40.0 + rel[2][k] for k in range(n)], 'hi': [40.0 + rel[2][k] for k in range(n)]}]
    ys, _ = mv.slots([80.0, 120.0, 80.0], rel, gap=15.0, spans=spans)
    for i in range(3):
        for j in range(i + 1, 3):
            for k in range(n):
                tip = ys[i] + spans[i]['hi'][k]
                back = ys[j] + spans[j]['lo'][k]
                assert back - tip >= 15.0 - 1e-9, (i, j, k)


def test_reach_spans_are_per_frame_and_relative_to_the_root():
    frames = [[(0.0, 10.0, 0.0), (0.0, -30.0, 5.0)], [(1.0, 12.0, 0.0), (0.0, 200.0, 5.0)]]
    assert mv.reach_spans(frames, 10.0) == {'lo': [-40.0, 2.0], 'hi': [0.0, 190.0]}


class _LineupOps:
    """Just enough of the editor's op surface for lineup(): clips of `n` frames, a root bone and a weapon bone."""

    def __init__(self, n):
        self.n = n

    def py(self, expr):
        if 'get_time_at_frame' in expr:
            return 1.0 / 30.0
        if 'get_num_frames' in expr:
            return self.n
        if 'get_bone_names' in expr:
            return ['root', 'weapon']
        if 'get_bounds' in expr:
            return 50.0                                            # a 100 cm body along Y
        raise AssertionError(expr)

    def run_file(self, path, **kw):
        q = [1.0, 0.0, 0.0, 0.0]
        return {'samples': {str(i): {'root': {'t': [0.0, 0.0, 90.0], 'q': q}, 'weapon': {'t': [0.0, 0.0, 100.0], 'q': q}}
                            for i in kw['FRAMES']}}


def _row(name, props):
    return {'short': name, 'animation': '/Game/%s_Anim' % name, 'mesh': '/Game/%s' % name, 'root': 'root',
            'profile': {}, 'props': props}


def test_lineup_places_a_body_with_a_long_prop_clear_of_its_neighbour():
    axe = [{'bone': 'weapon', 'side': 'r', 'a': [0.0, 0.0, 0.0], 'b': [0.0, 300.0, 0.0], 'radius': 5.0, 'radii': None,
            'sections': None}]
    with_axe = mv.lineup([_row('A', axe), _row('B', [])], 4, 30, _LineupOps(4), 'retarget.py')
    bare = mv.lineup([_row('A', []), _row('B', [])], 4, 30, _LineupOps(4), 'retarget.py')
    gap_with = with_axe['clips'][1]['y'] - with_axe['clips'][0]['y']
    gap_bare = bare['clips'][1]['y'] - bare['clips'][0]['y']
    assert gap_with == pytest.approx(305.0 + mv.GAP_CM)                # the axe's far edge (300 + radius 5), then the gap
    assert gap_bare == pytest.approx(100.0 + mv.GAP_CM)                # bodies without props: the bounds' spacing


def _fractions(point, cam, cam_y, hfov=mv.HFOV_DEG, aspect=16 / 9):
    """Where a world point lands in the side camera's frame: (from the top edge, from the bottom edge, from the
    nearer side edge), each a fraction of the frame's height or width; negative means outside the frame."""
    x, y, z = point
    depth = x - cam['x']
    th = math.tan(math.radians(hfov) / 2)
    half_w, half_h = th * depth, th / aspect * depth
    return ((cam['z'] + half_h - z) / (2 * half_h), (z - (cam['z'] - half_h)) / (2 * half_h),
            (half_w - abs(y - cam_y)) / (2 * half_w))


def test_the_camera_fits_every_bone_at_every_frame_with_nothing_cropped():
    # a big walker whose raised weapon reaches 420 cm at frame 3, hands swinging wide in depth, and a small one
    frames = [[(0.0, 10.0 * k, 180.0), (30.0, 10.0 * k + 80.0, 420.0 if k == 3 else 250.0), (-90.0, 10.0 * k, 0.0),
               (60.0, 10.0 * k + 260.0, 90.0), (0.0, 10.0 * k + 300.0, 160.0)] for k in range(8)]
    cam_y = [10.0 * k + 150.0 for k in range(8)]
    cam = mv.fit_camera(frames, cam_y)
    for pts, cy in zip(frames, cam_y):
        for p in pts:
            top, bottom, side = _fractions(p, cam, cy)
            assert top > 0 and bottom > 0 and side > 0
    assert cam['x'] < -150.0


def test_the_camera_frames_the_weapon_tip_not_just_its_grip():
    """#65: an axe held overhead, its grip bone at 230 cm and its head 90 cm further up the haft: the frame's points
    include the weapon capsule's tips, so the camera keeps the head in frame where bones alone would crop it."""
    sample = {'root': {'t': [0.0, 0.0, 0.0], 'q': [1.0, 0.0, 0.0, 0.0]},
              'weapon_r': {'t': [0.0, 20.0, 230.0], 'q': [1.0, 0.0, 0.0, 0.0]}}
    props = [{'bone': 'weapon_r', 'side': 'r', 'a': [0.0, 0.0, -20.0], 'b': [0.0, 0.0, 80.0], 'radius': 10.0}]
    pts = mv.frame_points(sample, ['root', 'weapon_r'], props)
    assert pts[:2] == [[0.0, 0.0, 0.0], [0.0, 20.0, 230.0]]
    assert max(p[2] for p in pts) == pytest.approx(320.0)            # the head: 80 cm up the haft plus its radius
    bones_only = mv.fit_camera([[tuple(p) for p in pts[:2]]], [0.0])
    with_tips = mv.fit_camera([[tuple(p) for p in pts]], [0.0])
    assert _fractions((0.0, 20.0, 320.0), bones_only, 0.0)[0] < 0         # cropped above the frame
    assert _fractions((0.0, 20.0, 320.0), with_tips, 0.0)[0] > 0
    assert mv.frame_points(sample, ['root'], ()) == [[0.0, 0.0, 0.0]]


def test_a_tall_subject_fills_the_frame_to_the_requested_margins():
    """Height-bound case: over all frames the highest bone sits 6-8 percent of the frame height below the top edge,
    and the feet (the floor) 8-10 percent above the bottom edge."""
    frames = [[(0.0, 0.0, 0.0), (0.0, 0.0, 300.0 if k == 5 else 170.0)] for k in range(10)]
    cam = mv.fit_camera(frames, [0.0] * 10)
    assert 0.06 <= _fractions((0.0, 0.0, 300.0), cam, 0.0)[0] <= 0.08
    assert 0.08 <= _fractions((0.0, 0.0, 0.0), cam, 0.0)[1] <= 0.10


def test_a_wide_row_is_limited_by_its_width_not_cropped():
    frames = [[(0.0, -900.0, 100.0), (0.0, 900.0, 100.0), (0.0, 0.0, 0.0)]]
    cam = mv.fit_camera(frames, [0.0])
    for p in frames[0]:
        assert _fractions(p, cam, 0.0)[2] >= mv.SIDE_FRAC - 1e-9


def test_the_camera_never_sits_inside_a_body_that_leans_toward_it():
    cam = mv.fit_camera([[(-200.0, 0.0, 100.0), (0.0, 0.0, 100.0)]], [0.0])
    assert cam['x'] <= -200.0 - mv.NEAR_CM + 1e-9


def test_only_the_floor_survives_the_backdrop_cull():
    assert not mv.is_backdrop_prop(-50.0, 49.5)                # the floor slab: top at -0.5 cm
    assert not mv.is_backdrop_prop(0.0, 0.0)
    assert mv.is_backdrop_prop(100.0, 100.0)                   # a ramp or a stair
    assert mv.is_backdrop_prop(8.0, 5.0)                       # a low step still shows behind the feet


def test_a_walker_keeps_its_own_travel_and_sway():
    """Round 2: cancelling the root's travel per frame cancelled its side-to-side sway too, and the planted feet
    zigzagged across the floor. The actor gets one location; the clip's own motion is untouched."""
    sway = [[3.0 * math.sin(k / 5.0), 10.0 * k] for k in range(41)]       # sways in x while walking +y
    ox, oy = mv.aligned(40.0, sway)
    assert isinstance(ox, float) and isinstance(oy, float)                # one key, never per frame
    mid = sway[20]
    assert ox + mid[0] == pytest.approx(0.0) and oy + mid[1] == pytest.approx(40.0)   # on the depth line and its slot


def test_the_walk_leaves_no_depth_between_bodies_only_screen_horizontal_drift():
    """Bodies of different size travel different distances along Y. With the row along Y and the camera on the side
    that drift is screen-horizontal; depth (X) separates them only by the sway."""
    n = 31
    small = [[1.0 * math.sin(k / 4.0), 7.0 * k] for k in range(n)]
    big = [[-2.0 * math.sin(k / 4.0), 9.1 * k] for k in range(n)]         # 30 percent further
    placed = []
    for path, slot in ((small, -80.0), (big, 80.0)):
        ox, oy = mv.aligned(slot, path)
        placed.append([(x + ox, y + oy) for x, y in path])
    sep = mv.separation(placed)
    assert sep['depth_cm'] <= 6.0                                         # the two sways (1 and 2 cm), no travel
    assert sep['along_cm'] == pytest.approx((9.1 - 7.0) * (n - 1))        # travel x (ratio - 1), over the whole take
    mid = n // 2
    assert placed[0][mid][0] == pytest.approx(0.0) and placed[1][mid][0] == pytest.approx(0.0)


IDENT = [0.0, 0.0, 0.0, 1.0]
PROFILE = {'chains': [{'root': 'belt', 'bones': ['belt', 'strap']}],
           'colliders': {'shapes': [{'name': 'thigh_cap', 'owner': 'thigh', 'type': 'capsule',
                                     'local': {'translation': [0.0, 0.0, -20.0], 'rotation_xyzw': [0, 0, 0, 1],
                                               'radius_cm': 10.0, 'length_cm': 30.0}}],
                         'chains': {'belt': {'particle_radius_cm': 2.0, 'collides_with': ['thigh_cap']}}}}


def _sample(k, thigh_y, strap=(0.0, 25.0, 80.0)):
    return {'k': k, 'tm': {'belt': [0.0, 0.0, 100.0] + IDENT, 'strap': list(strap) + IDENT,
                           'thigh': [0.0, thigh_y, 100.0] + IDENT}}


def test_the_last_sample_of_a_frame_is_the_one_kept_in_frame_order():
    got = mv.last_per_frame([_sample(2, 0.0), _sample(1, 5.0), _sample(2, 9.0)])
    assert [s['k'] for s in got] == [1, 2] and got[1]['tm']['thigh'][1] == 9.0


def test_clearance_is_measured_on_the_rendered_frames_and_names_its_worst_bone_and_frame():
    """The thigh capsule (radius 10) reaches toward a strap bone (particle radius 2) at y = 25: -7 cm at frame 2."""
    samples = [_sample(0, 0.0), _sample(1, 10.0), _sample(2, 0.0), _sample(2, 20.0)]   # frame 2's first sample is stale
    got = mv.clearance_report(samples, PROFILE, fps=2)['belt']
    assert got['min_clearance_cm'] == pytest.approx(25.0 - 20.0 - 10.0 - 2.0)
    assert got['worst_bone'] == 'strap' and got['worst_collider'] == 'thigh_cap' and got['worst_frame'] == 2
    assert got['frames_under_tol'] == 1 and got['checks_run'] == 3 and got['checks_skipped'] == 0


def test_a_missing_collider_owner_is_skipped_not_scored_clear():
    s = _sample(0, 0.0)
    del s['tm']['thigh']
    got = mv.clearance_report([s], PROFILE, fps=30)['belt']
    assert got['checks_run'] == 0 and got['checks_skipped'] == 1 and got['min_clearance_cm'] is None


def test_a_hand_collider_leaves_the_gated_row_as_it_was_and_reports_in_a_row_of_its_own():
    """A hand box 1 cm from the strap (inside it by the particle radius): the gated row is the thigh's as before; the
    hand's -1 cm goes in 'hands', marked not gated, with its frame."""
    prof = json.loads(json.dumps(PROFILE))
    prof['colliders']['shapes'].append({'name': 'hand_l', 'owner': 'hand_l', 'type': 'box', 'role': 'hand',
                                        'local': {'translation': [0.0, 0.0, 0.0], 'rotation_xyzw': IDENT,
                                                  'extents_cm': [4.0, 4.0, 4.0]}})
    prof['colliders']['chains']['belt']['collides_with'].append('hand_l')
    samples = [_sample(0, 0.0), _sample(1, 20.0)]
    for s in samples:
        s['tm']['hand_l'] = [0.0, 22.0, 80.0] + IDENT                    # face at y = 24, the strap at 25
    before = mv.clearance_report(samples, PROFILE, fps=30)['belt']
    got = mv.clearance_report(samples, prof, fps=30)['belt']
    hands = got.pop('hands')
    assert got == before                                                  # the gauge: unmoved
    assert hands['gated'] is False and hands['min_clearance_cm'] == pytest.approx(25.0 - 24.0 - 2.0)
    assert hands['worst_collider'] == 'hand_l' and hands['worst_bone'] == 'strap' and hands['worst_frame'] == 0
    lines = mv.format_report('Phase', {'belt': dict(got, hands=hands)}, None)
    assert any(ln.startswith('Phase belt: hands (not gated) min -1.0 cm (strap at hand_l, frame 0)') for ln in lines)


def test_swing_is_the_angle_and_distance_a_chain_moves_from_the_bake():
    off = [_sample(0, 0.0, strap=(0.0, 0.0, 80.0)), _sample(1, 0.0, strap=(0.0, 0.0, 80.0))]
    on = [_sample(0, 0.0, strap=(0.0, 0.0, 80.0)), _sample(1, 0.0, strap=(0.0, 20.0, 100.0))]   # 90 deg out on frame 1
    got = mv.swing_report(on, off, PROFILE)['belt']
    assert got['max_deg'] == pytest.approx(90.0) and got['mean_deg'] == pytest.approx(45.0)
    assert got['max_cm'] == pytest.approx(20.0 * 2 ** 0.5, abs=0.01) and got['frames'] == 2
    still = mv.swing_report(off, off, PROFILE)['belt']
    assert still['max_deg'] == pytest.approx(0.0) and still['max_cm'] == 0.0
    assert mv.swing_report(on, [], PROFILE)['belt'] is None
    # a chain the collider build left unsimulated (an accessory that does not hang free) is not reported as one
    dropped = dict(PROFILE, secondary={'parts': []})
    assert mv.swing_report(on, off, dropped) == {}
    assert 'belt' in mv.swing_report(on, off, dict(PROFILE, secondary={'parts': [{'root': 'belt'}]}))


def test_cloth_penetration_summarises_the_worst_frame_and_ignores_bodies_without_cloth():
    pen = lambda cm, over: {'ok': True, 'tested': 10, 'max_cm': cm, 'over_tol': over, 'worst': {'body_bone': 'thigh_l'}}
    samples = [dict(_sample(k, 0.0), pen=pen(c, o)) for k, (c, o) in enumerate([(0.1, 0), (2.5, 4), (0.4, 1)])]
    got = mv.cloth_report(samples)
    assert got['max_cm'] == 2.5 and got['over_tol_frames'] == 2 and got['worst']['f'] == 1
    assert mv.cloth_report([_sample(0, 0.0)]) is None


def test_cloth_sections_pass_through_the_report_and_print_one_line_each():
    def pen(cm_dress, cm_cape):
        sec = lambda i, cm, asset: {'section': i, 'asset': asset, 'tested': 50, 'pinned': 9, 'clear': 50,
                                    'over_tol': int(cm > 0.2), 'max_cm': cm, 'max_raw_cm': cm,
                                    'worst': {'body_bone': 'thigh_l', 'asset': asset}}
        return {'ok': True, 'tested': 100, 'pinned': 18, 'over_tol': 1, 'max_cm': max(cm_dress, cm_cape),
                'worst': {'body_bone': 'thigh_l'}, 'sections': [sec(2, cm_dress, 'dress'), sec(5, cm_cape, 'cape')]}
    samples = [dict(_sample(k, 0.0), pen=pen(a, b)) for k, (a, b) in enumerate([(0.1, 0.5), (0.9, 0.1)])]
    got = mv.cloth_report(samples)
    assert got['sections'][2]['max_cm'] == 0.9 and got['sections'][5]['max_cm'] == 0.5
    assert got['sections'][5]['worst']['f'] == 0 and got['sections'][2]['asset'] == 'dress'
    assert got['warmup']['f'] == 0 and got['max_cm'] == 0.9
    lines = mv.format_report('Body', {}, got)
    secs = [l for l in lines if 'mesh cloth section' in l]
    assert len(secs) == 2 and 'section 2 (dress): max 0.90 cm as seen (frame 1' in secs[0]
    assert 'added over the skinned pose (gate) max 0.90 cm (frame 1, thigh_l)' in secs[0]
    assert 'section 5 (cape): max 0.50 cm as seen (frame 0' in secs[1] and '50 tested / 9 pinned' in secs[1]
    assert any('first measured frame 0' in l for l in lines)


def test_a_flap_skinned_inside_the_leg_and_simulated_as_deep_heads_the_report_by_its_raw_depth():
    # skinned 10 cm inside the leg, simulated 10 cm inside: 0 added, and the viewer sees 10 cm of cloth in the leg
    worst_raw = {'body_bone': 'thigh_twist_01_r', 'vertex': 7, 'raw_cm': 10.0, 'allowed_cm': 10.0}
    pen = {'ok': True, 'tested': 10, 'max_cm': 0.0, 'over_tol': 0, 'max_raw_cm': 10.0, 'over_tol_raw': 40,
           'worst': {'body_bone': 'thigh_twist_01_r'}, 'worst_raw': worst_raw}
    got = mv.cloth_report([dict(_sample(k, 0.0), pen=pen) for k in range(3)])
    assert got['max_cm'] == 0.0 and got['over_tol_frames'] == 0
    assert got['raw']['max_cm'] == 10.0 and got['raw']['over_tol_frames'] == 3
    assert got['raw']['worst']['f'] == 0 and got['raw']['worst']['body_bone'] == 'thigh_twist_01_r'
    head = [l for l in mv.format_report('Grux', {}, got) if l.startswith('Grux mesh cloth: ')][0]
    assert head.startswith('Grux mesh cloth: max 10.00 cm into the body as seen (frame 0, thigh_twist_01_r), '
                           '3 frames over tolerance')
    assert 'added over the skinned pose (gate) max 0.00 cm' in head


def test_the_raw_depth_is_split_by_the_leg_its_deepest_vertex_is_in():
    pens = [{'max_raw_cm': 5.0, 'worst_raw': {'body_bone': 'thigh_twist_01_r'}},
            {'max_raw_cm': 2.0, 'worst_raw': {'body_bone': 'calf_l'}},
            {'max_raw_cm': 0.1, 'worst_raw': {'body_bone': 'calf_l'}},
            {'max_raw_cm': 3.0, 'worst_raw': {'body_bone': 'pelvis'}},          # neither leg
            {'max_raw_cm': 9.0}]                                               # a binary without the vertex
    assert mv.leg_depths(pens) == {'r': {'max_cm': 5.0, 'frames': 1}, 'l': {'max_cm': 2.0, 'frames': 1}}


def test_a_centred_panel_prints_its_hem_against_the_legs_not_the_mid_plane():
    row = {'frames': 10, 'trail_cm': None, 'inward_cm': {'mean': 9.0, 'max': 20.0}, 'crossed_frames': 8,
           'jiggle': {}, 'centred': True, 'ahead_cm': {'mean': 6.0, 'min': -3.0, 'max': 12.0},
           'behind_legs_frames': 2, 'asset': 'Flap'}
    line = mv.format_motion('Grux', {'cloth': {'4': row}})[0]
    assert '(centred panel)' in line and 'behind the legs on 2 of 10 frames' in line and 'mid-plane' not in line


def test_a_particle_whose_max_distance_sphere_lies_inside_a_leg_body_is_infeasible():
    # a thigh body down -Z from (0, 0, 100), radius 10; the pelvis at z 110
    thigh = {'bone': 'thigh_l', 'elements': [{'type': 'tapered', 'center': [0.0, 0.0, -20.0],
                                              'rotation_xyzw': [0.0, 0.0, 0.0, 1.0], 'length_cm': 40.0,
                                              'radius_cm': 10.0, 'radius_end_cm': 10.0}]}
    tm = {'thigh_l': [0.0, 0.0, 100.0, 0.0, 0.0, 0.0, 1.0], 'pelvis': [0.0, 0.0, 110.0, 0.0, 0.0, 0.0, 1.0]}
    # 1: on the axis, max distance 2 (all of its sphere 10 cm deep: infeasible); 2: on the axis, max distance 30 (it
    # can leave); 3: 15 cm off the axis (outside); 4: kinematic (never counted)
    xyz = [0.0, 0.0, 80.0, 0.0, 0.0, 80.0, 15.0, 0.0, 80.0, 0.0, 0.0, 80.0]
    state = {'assets': [{'name': 'Flap', 'xyz': xyz, 'max_distance': [2.0, 30.0, 2.0, 0.0]}]}
    got = mv.feasibility([{'k': 4, 'tm': tm, 'cloth_state': state}], [thigh])['Flap']
    assert got['movable'] == 3 and got['infeasible']['max'] == pytest.approx(1.0 / 3.0, abs=1e-3)
    assert got['by_body'] == {'thigh_l': 1} and got['worst_frame'] == 4
    band = [b for b in got['bands'] if b['particles']][0]
    assert band['below_cm'] == [20.0, 40.0] and band['particles'] == 3      # 30 cm below the pelvis
    assert any('wholly inside a leg body' in l for l in mv.format_feasibility('Grux', {'Flap': got}))
    assert mv.feasibility([{'k': 0, 'tm': tm}], [thigh]) == {}             # no particles recorded: nothing claimed


def test_cloth_from_an_older_binary_without_sections_prints_the_one_line():
    pen = {'ok': True, 'tested': 10, 'max_cm': 0.3, 'over_tol': 1, 'worst': {'body_bone': 'thigh_l'}}
    got = mv.cloth_report([dict(_sample(0, 0.0), pen=pen)])
    assert got['sections'] == {}
    assert len([l for l in mv.format_report('Body', {}, got) if 'mesh cloth section' in l]) == 0


def test_the_report_names_each_chain_and_the_cloth():
    clear = mv.clearance_report([_sample(0, 0.0), _sample(1, 20.0)], PROFILE, fps=30)
    lines = mv.format_report('Body', clear, None)
    assert len(lines) == 1 and 'belt' in lines[0] and 'strap' in lines[0] and 'thigh_cap' in lines[0]
    assert mv.format_report('Body', {'x': {'not_applicable': 'no collision'}}, None) == ['Body x: n/a (no collision)']


def test_a_body_without_clothing_assets_has_no_cloth_to_set_or_measure():
    assert mv.cloth_spec({'stock': {}}, {}, True) is None and mv.pen_spec({'stock': {}}) is None
    dressed = {'stock': {'clothing_assets': ['/Game/X']}}
    assert mv.cloth_spec(dressed, {'cloth_collision_asset': '/Game/PA'}, False) is None     # the bake alone
    got = mv.cloth_spec(dressed, {'cloth_collision_asset': '/Game/PA'}, True)
    assert got['collision_asset'] == '/Game/PA' and got['substeps'] >= 1 and 'garment' in got
    tuned = mv.cloth_spec(dressed, {'cloth_collision_asset': '/Game/PA'}, True, {'max_distance_scale': 0.5})
    assert tuned['garment']['max_distance_scale'] == 0.5
    assert tuned['garment'].get('damping') == got['garment'].get('damping')   # the rest is the hero's own
    with pytest.raises(ValueError):
        mv.cloth_spec(dressed, {'cloth_collision_asset': '/Game/PA'}, True, {'blend': 1.0})      # unknown key refused
    assert got['offsets'] is None                                                              # no flare recorded
    flared = dict(dressed, secondary={'belt_flare': {'positions': [[0, 1, 2]], 'offsets': [[0, 1, 0]],
                                                     'angles': {'A/1': 6.0}}})
    on = mv.cloth_spec(flared, {'cloth_collision_asset': '/Game/PA'}, True)
    assert on['offsets']['angles'] == {'A/1': 6.0} and on['offsets']['positions'] == [[0, 1, 2]]
    assert mv.cloth_spec(flared, {'cloth_collision_asset': '/Game/PA'}, True, None, {'flare': False})['offsets'] is None
    assert 'turn' not in on and 'turn' not in got                 # no plate turn: the spec as before it existed


def test_a_plate_turn_override_sets_its_own_flare_and_the_garment_particles(monkeypatch):
    import cloth_belt
    import test_cloth_belt as tcb
    rec = tcb._record()
    monkeypatch.setattr(cloth_belt, 'load', lambda rig: rec)
    hero = {'cloth_collision_asset': '/Game/PA', 'rig': 'Rig'}
    dressed = {'stock': {'clothing_assets': ['/Game/X']},
               'secondary': {'belt_flare': {'positions': [[0, 1, 2]], 'offsets': [[0, 1, 0]], 'angles': {'Flap/0': 8.0}}}}
    got = mv.cloth_spec(dressed, hero, True, None, {'plate_turn': 15})
    assert got['offsets']['angles'] == {'Flap/0': 15.0} and got['offsets']['positions'] != [[0, 1, 2]]
    assert got['turn']['theta_deg'] == 15.0 and got['turn']['source'] == 'override'
    assert sorted(got['turn']['assets']) == ['Flap'] and got['turn']['tip_cm'] > 0
    # 0: the clean rung, the belt and the garment as authored (no flare either)
    zero = mv.cloth_spec(dressed, hero, True, None, {'plate_turn': 0.0})
    assert zero['offsets'] is None and 'turn' not in zero
    # past the profile's bound an override still renders (its tip printed), past the override's it is refused
    assert mv.cloth_spec(dressed, hero, True, None, {'plate_turn': 40})['turn']['theta_deg'] == 40.0
    for bad in ({'plate_turn': 61}, {'plate_turn': True}, {'plate_turn': 'x'}, {'plate_turn': 5, 'flare': True}):
        with pytest.raises(ValueError):
            mv.cloth_spec(dressed, hero, True, None, bad)
    monkeypatch.setattr(cloth_belt, 'load', lambda rig: None)
    with pytest.raises(ValueError):
        mv.cloth_spec(dressed, hero, True, None, {'plate_turn': 10})
    # the profile's recorded turn: its flare in place of belt_flare, read by the review as by the drive
    entry = cloth_belt.turn_entry(rec, 12.0, ['Flap/0'])
    prof = dict(dressed, secondary=dict(dressed['secondary'], plate_turn=entry))
    on = mv.cloth_spec(prof, hero, True)
    assert on['offsets'] == entry['flare'] and on['turn']['source'] == 'profile' and on['turn']['theta_deg'] == 12.0
    assert mv.cloth_spec(prof, hero, True, None, {'plate_turn': 0})['offsets'] is None
    lines = mv.turn_lines('Grux', on)
    assert len(lines) == 1 and lines[0].startswith('PLATE_TURN Grux: plate 12.0 deg, garment 12.0 deg (vertical bend, '
                                                   'profile), the plate tip moves')
    assert mv.turn_lines('Grux', {'turn': None}) == [] and mv.turn_lines('Grux', None) == []
    # the plate alone: its flare, no garment particles, the tip still printed
    monkeypatch.setattr(cloth_belt, 'load', lambda rig: rec)
    alone = mv.cloth_spec(dressed, hero, True, None, {'plate_turn': 20, 'cloth_turn': 0})
    assert 'turn' not in alone and alone['offsets']['angles'] == {'Flap/0': 20.0} and alone['offsets']['tip_cm'] > 0
    assert mv.turn_lines('Grux', alone)[0].startswith("PLATE_TURN Grux: plate {'Flap/0': 20.0}, the plate tip moves")
    # the garment at its own angle and bend
    split = mv.cloth_spec(dressed, hero, True, None, {'plate_turn': 20, 'cloth_turn': 10, 'bend': 'plane'})
    assert split['turn']['cloth_deg'] == 10.0 and split['turn']['bend'] == 'plane'
    assert split['offsets']['angles'] == {'Flap/0': 20.0}
    for bad in ({'cloth_turn': 5}, {'bend': 'plane'}, {'plate_turn': 5, 'bend': 'S'}, {'plate_turn': 5, 'bend': 1}):
        with pytest.raises(ValueError):
            mv.cloth_spec(dressed, hero, True, None, bad)


def test_the_profiles_plate_yield_rides_its_plate_turn_and_needs_an_angle_every_frame(monkeypatch):
    import cloth_belt
    import test_cloth_belt as tcb
    rec, prof, spec = tcb._yielding(monkeypatch)
    monkeypatch.setattr(cloth_belt, 'load', lambda rig: rec)
    hero = {'cloth_collision_asset': '/Game/PA', 'rig': 'Rig'}
    dressed = dict(prof, stock={'clothing_assets': ['/Game/X']})
    on = mv.cloth_spec(dressed, hero, True)
    assert on['yield'] == spec and on['offsets'] == cloth_belt.turn_flare(prof['secondary']['plate_turn'])
    assert 'yield' not in mv.cloth_spec(dressed, hero, True, None, {'plate_yield': False})
    assert 'yield' not in mv.cloth_spec(dressed, hero, True, None, {'plate_turn': 20})      # an experiment's own turn
    assert mv.with_yield_bones(['pelvis', 'belt'], on) == ['pelvis', 'belt', 'thigh_l']
    assert mv.with_yield_bones(['pelvis'], None) == ['pelvis']
    monkeypatch.setattr(cloth_belt, 'load', lambda rig: None)
    with pytest.raises(ValueError, match='belt record'):
        mv.cloth_spec(dressed, hero, True)
    # rendered at LOD 0: the plate's shapes exist there only (as for the strap cloth duplicate)
    assert mv.review_lod(False, on) == 1 and mv.review_lod(True, None) == 1 and mv.review_lod(False, {}) is None
    # the verdict: its sets set, an angle recorded on every output frame, none short of its clearance
    ok = {'deg': 12.0, 'clear_cm': 3.1, 'want_cm': 2.1, 'capped': False}
    rows = [{'k': k, 'plate_yield': dict(ok)} for k in range(3)]
    applied = {'yield': {'sets': [1, 2]}}
    assert mv.yield_ok(applied, on, rows, 3) and mv.yield_ok({}, {'turn': {}}, [], 3)
    assert not mv.yield_ok(applied, on, rows[:2], 3) and not mv.yield_ok({}, on, rows, 3)
    for bad in ({'capped': True}, {'clear_cm': -0.4}, {'clear_cm': 2.0}, {'clear_cm': None}, {'capped': None}):
        short = rows[:1] + [{'k': 1, 'plate_yield': dict(ok, **bad)}] + rows[2:]
        assert not mv.yield_ok(applied, on, short, 3)
        assert [f[0] for f in mv.yield_short(short)] == [1]
    capped = rows[:2] + [{'k': 2, 'plate_yield': dict(ok, deg=40.0, clear_cm=-0.4, capped=True)}]
    lines = mv.yield_lines('Grux', on, capped)
    assert lines[0].startswith('PLATE_YIELD Grux: 3 frames drawn, plate 12.0 to 40.0 deg') and 'short on 1' in lines[0]
    assert lines[1] == 'PLATE_YIELD Grux SHORT frame 2: 40.0 deg, -0.4 cm of 2.1 cm (capped)'
    assert mv.yield_lines('Grux', {'turn': {}}, capped) == []


def test_a_garment_hem_needs_its_sets_and_a_drawing_every_frame_and_reads_its_bones():
    hem = {'bones': ['calf_l', 'pelvis', 'thigh_l'], 'sets': [{'set': 5}, {'set': 6}],
           'limbs': [{'side': 'l', 'limb': 'thigh_l'}, {'side': 'r', 'limb': 'thigh_r'}]}
    assert mv.with_hem_bones(['pelvis', 'thigh_l'], hem) == ['pelvis', 'thigh_l', 'calf_l']
    assert mv.with_hem_bones(['pelvis'], None) == ['pelvis']
    rows = [{'k': k, 'hem': {'degs': {'l': 10.0 * k, 'r': -5.0}, 'sets': [5, 6], 'weights': [0.5, 0.5]}}
            for k in range(3)]
    applied = {'hem': {'sets': [6, 5], 'reports': [{'materials_not_for_morphs': ['/Game/M']}]}}
    assert mv.hem_ok(applied, hem, rows, 3) and mv.hem_ok({}, None, [], 3)
    assert not mv.hem_ok(applied, hem, rows[:2], 3) and not mv.hem_ok({'hem': {'sets': [5]}}, hem, rows, 3)
    angle_only = rows[:2] + [{'k': 2, 'hem': {'degs': {'l': 0.0, 'r': 0.0}}}]
    assert not mv.hem_ok(applied, hem, angle_only, 3)           # an angle without the weights sent is not drawn
    lines = mv.hem_lines('Phase', hem, rows, applied)
    assert lines == ["GARMENT_HEM Phase: materials not used with morph targets, the corrective does not draw on them: "
                     "['/Game/M']", 'GARMENT_HEM Phase thigh_l: drawn on 3 frames, +0.0 .. +20.0 deg',
                     'GARMENT_HEM Phase thigh_r: drawn on 3 frames, -5.0 .. -5.0 deg']
    assert mv.hem_lines('Phase', None, rows) == []


def test_a_smoothed_plate_yield_reads_its_track_from_the_bake_only_take(monkeypatch):
    import types
    import cloth_belt
    import test_cloth_belt as tcb
    _rec, _prof, spec = tcb._yielding(monkeypatch)
    args = types.SimpleNamespace(fps=30, preroll=1.5, batch='cmu93', revision=2, clip='c', stock_cloth=False)

    def rows(smooth):
        # each body's bake as the run read it: a run that cannot identify it refuses every reference (fail closed)
        return [{'short': 'Grux', 'cloth': {'yield': dict(spec, smooth_s=smooth)}, 'bake_id': 'a' * 64},
                {'short': 'Aurora', 'cloth': None, 'bake_id': 'b' * 64}]
    take = [{'k': k, 'tm': tcb._thigh_at(28, 86 if k == 6 else 84)} for k in range(-2, 12)]   # pre-roll rows too
    off = {'_run': mv.run_settings(rows(0.1), args), 'Grux': take, 'Aurora': []}
    plain = rows(0.0)
    assert mv.yield_tracks(plain, {}, args, 12) == [] and 'track' not in plain[0]['cloth']['yield']   # not smoothed
    got = rows(0.1)
    lines = mv.yield_tracks(got, off, args, 12)
    track = got[0]['cloth']['yield']['track']
    assert sorted(track) == list(range(12))
    assert track == cloth_belt.yield_targets(got[0]['cloth']['yield'], [(s['k'], s['tm']) for s in take[2:]], 30)
    assert lines[0].startswith('PLATE_YIELD Grux: smoothed over +-3 frames (0.1 s) from the bake-only take')
    assert sorted(got[0]['cloth']['yield']['track_pose']) == list(range(12))
    # the render's verdict: every frame drawn on its track, from this take's bake (track_misses, yield_ok)
    cloth = got[0]['cloth']
    drawn = [{'k': s['k'], 'tm': s['tm'], 'plate_yield': dict(cloth_belt.yield_pose(cloth['yield'], s['tm'],
                                                                                   track[s['k']]))}
             for s in take[2:]]
    applied = {'yield': {'sets': [1]}}
    assert mv.track_misses(cloth, drawn) == [] and mv.yield_ok(applied, cloth, drawn, 12)
    unsmoothed = [dict(r, plate_yield=cloth_belt.yield_pose(cloth['yield'], r['tm'])) for r in drawn]
    assert [k for k, _w in mv.track_misses(cloth, unsmoothed)] == list(range(12))       # floor never applied
    assert not mv.yield_ok(applied, cloth, unsmoothed, 12)
    moved = [dict(r, tm=dict(r['tm'], thigh_l=[0.0, 29.0] + r['tm']['thigh_l'][2:])) if r['k'] == 3 else r
             for r in drawn]
    assert [k for k, _w in mv.track_misses(cloth, moved)] == [3]                         # another take than the bake's
    assert any('TRACK frame 3' in line for line in mv.yield_lines('Grux', cloth, moved))
    # refused: no bake-only render, one rendered another way, one shorter than the take
    with pytest.raises(SystemExit, match='no bake-only'):
        mv.yield_tracks(rows(0.1), {}, args, 12)
    with pytest.raises(SystemExit, match='revision differs'):
        mv.yield_tracks(rows(0.1), dict(off, _run=dict(off['_run'], revision=1)), args, 12)
    with pytest.raises(SystemExit, match='covers frames'):
        mv.yield_tracks(rows(0.1), off, args, 14)


def test_the_pose_check_reads_rounded_quaternions_without_inventing_a_rotation():
    # r30a: the render and its bake-only reference held the same thigh and belt rotations, sampled to 5 decimals
    # (mocap_review_dynamics._tm); acos of their dot read 0.50-0.56 deg and failed 8 walk / 20 Charleston frames
    import math
    h = math.radians(37.0) / 2.0
    q = [0.6 * math.sin(h), -0.48 * math.sin(h), 0.64 * math.sin(h), math.cos(h)]
    a = [round(x, 5) for x in q]
    b = [round(x + 4e-6, 5) for x in q]                      # the same rotation, rounded the other way
    assert mv.quat_angle_deg(a, b) < 0.01
    turn = [math.sin(math.radians(0.5)), 0.0, 0.0, math.cos(math.radians(0.5))]    # 1 deg about x
    one = [round(x, 5) for x in [turn[3] * q[0] + turn[0] * q[3], turn[3] * q[1] - turn[0] * q[2],
                                 turn[3] * q[2] + turn[0] * q[1], turn[3] * q[3] - turn[0] * q[0]]]
    assert mv.quat_angle_deg(one, a) == pytest.approx(1.0, abs=0.01)
    spec = {'track': {0: 25.0}, 'track_pose': {0: {'thigh_l': [0.0, 0.0, 0.0] + a}}}
    row = {'k': 0, 'tm': {'thigh_l': [0.0, 0.0, 0.0] + b}, 'plate_yield': {'deg': 25.0, 'floor_deg': 25.0}}
    assert mv.track_misses({'yield': spec}, [row]) == []


def test_a_plate_turn_that_did_not_run_every_step_fails_the_render():
    cloth = {'turn': {'theta_deg': 10.0}}
    good = {'turn': {'ok': True, 'particles': 66},
            'turn_status': {'solver_same': True, 'steps': 120, 'applied': 120, 'skipped_lod': 0, 'skipped_mismatch': 0,
                            'cloth_blend_weight': 1.0},
            'turn_status_first': {'steps': 10}}
    assert mv.turn_ok(good, cloth) and mv.turn_ok(good, cloth, 111) and mv.turn_ok({}, None)
    assert mv.turn_ok({}, {'offsets': None})
    assert not mv.turn_ok(good, cloth, 112)                                   # stopped before the render ended
    for st in ({'solver_same': False}, {'applied': 0, 'steps': 0}, {'applied': 119}, {'skipped_lod': 1},
               {'skipped_mismatch': 2}, {'cloth_blend_weight': 0.5}):
        assert not mv.turn_ok(dict(good, turn_status=dict(good['turn_status'], **st)), cloth)
    assert not mv.turn_ok({'turn_status': good['turn_status']}, cloth)        # never set
    lines = mv.turn_lines('Grux', {'turn': {'theta_deg': 10.0, 'source': 'override', 'tip_cm': 6.9, 'pieces': {}}},
                          good)
    assert len(lines) == 2 and 'callback steps 120 applied 120' in lines[1]


def test_a_travelling_camera_follows_the_least_squares_line_of_the_mean_not_the_sway():
    ys = mv.tracking([[0.0, 10.0, 20.0], [0.0, 14.0, 28.0]])
    assert ys == pytest.approx([0.0, 12.0, 24.0])
    noisy = mv.tracking([[10.0 * k + 6.0 * math.sin(2.3 * k) for k in range(30)]])
    assert _accel(noisy) == pytest.approx(0.0, abs=1e-9)                       # a line: no acceleration
    assert noisy[-1] - noisy[0] == pytest.approx(10.0 * 29, rel=0.05)          # and the travel is the walk's


def _accel(path):
    return max(abs(path[k + 1] - 2 * path[k] + path[k - 1]) for k in range(1, len(path) - 1))


def _clip(n, travel_per_frame, sway_cm, sway_hz):
    """A two-body lineup like the real clips: per frame the bodies' root Y (placed) and every bone's point. Body A
    travels, both sway along Y and in depth; a 250 cm raised weapon at one frame."""
    ys, pts = [[], []], []
    for k in range(n):
        frame = []
        for b, base in enumerate((-90.0, 90.0)):
            y = base + travel_per_frame * k + sway_cm * math.sin(sway_hz * k + b)
            ys[b].append(y)
            frame += [(2.0 * math.sin(0.3 * k + b), y, 0.0), (0.0, y, 100.0), (10.0, y + 40.0, 250.0 if k == n // 2 else 170.0)]
        pts.append(frame)
    return ys, pts


def _nothing_cropped(cam, pts):
    for frame, cy in zip(pts, cam['y']):
        for p in frame:
            top, bottom, side = _fractions(p, cam, cy)
            assert top > 0 and bottom > 0 and side > 0


def test_the_review_has_no_frame_past_the_clips_end():
    """Round 3: the 2.625 s walk got round(2.625 * 30) + 1 = 80 frames, the last at 2.633 s, past the clip, where
    the animation restarts: both bodies jumped back to their first pose on the last frame while the camera stayed."""
    for length, fps in ((2.625, 30), (3.675, 30), (2.0, 30), (1.0, 24)):
        n = mv.review_frames(length, fps)
        assert (n - 1) / fps < length <= n / fps + 1e-6                # the last frame is inside, the next is not
    assert mv.review_frames(2.625, 30) == 79
    assert mv.review_frames(3.675, 30) == 111                          # the Charleston keeps its 111 frames


def test_the_sampled_bake_frame_never_passes_the_last_one():
    n_anim = 315                                                       # the walk: bake frames 0 .. 314 at 120 fps
    idx = [mv.sample_index(k, 120.0, 30.0, n_anim) for k in range(mv.review_frames(2.625, 30))]
    assert max(idx) <= n_anim - 1 and idx == sorted(idx)
    assert mv.sample_index(79, 120.0, 30.0, n_anim) == n_anim - 1      # the old index (316 clamped to 315) was past it


def test_a_walker_with_sway_gets_a_constant_velocity_camera_that_crops_nothing():
    ys, pts = _clip(80, 5.6, 8.0, 1.1)
    cam = mv.review_camera(pts, ys)
    assert cam['mode'] == 'travel'
    assert _accel(cam['y']) == pytest.approx(0.0, abs=1e-9)            # constant velocity
    assert cam['travel_cm'] == pytest.approx(5.6 * 79, rel=0.05)
    _nothing_cropped(cam, pts)


def test_an_in_place_dancer_with_large_sway_gets_a_static_camera_that_crops_nothing():
    ys, pts = _clip(111, 0.0, 20.0, 0.9)
    cam = mv.review_camera(pts, ys)
    assert cam['mode'] == 'static'
    assert cam['travel_cm'] == 0.0 and len(set(cam['y'])) == 1         # no travel, no acceleration
    _nothing_cropped(cam, pts)
    assert _accel(cam['y']) == 0.0


def test_small_travel_degenerates_to_static_by_itself_and_large_travel_does_not():
    """One rule, no switch: static while standing still costs at most STATIC_RATIO in distance."""
    ys, pts = _clip(80, 0.3, 6.0, 1.3)                                 # 24 cm over the take
    assert mv.review_camera(pts, ys)['mode'] == 'static'
    ys, pts = _clip(80, 5.6, 6.0, 1.3)
    cam = mv.review_camera(pts, ys)
    still = mv.fit_camera(pts, [sum(cam['y']) / 80] * 80)
    assert cam['mode'] == 'travel' and still['distance'] > mv.STATIC_RATIO * cam['distance']


def test_the_camera_writes_one_key_per_frame_and_the_actors_one_location():
    ys, pts = _clip(30, 4.0, 5.0, 1.0)
    cam = mv.review_camera(pts, ys)
    assert len(cam['y']) == 30
    assert all(isinstance(v, float) for v in cam['y'])
    ox, oy = mv.aligned(40.0, [(0.0, y) for y in ys[0]])
    assert isinstance(ox, float) and isinstance(oy, float)


# --- the review's dynamics rig restarting on the last sample (a restarted rig is not simulated data) ----------------

def _rig(k, thigh_y, tick, teleport=0.0, **kw):
    return dict(_sample(k, thigh_y, **kw), curves={'MT_DynRigTick': float(tick), 'MT_DynTeleport': teleport})


def _take(n=10, last_tick=2.0, last_teleport=0.0, last_thigh_y=20.0):
    """n frames whose rig ticks 2, 3, ... (the warm-up starts at 2), the last one re-initialised."""
    ss = [_rig(k, 0.0, k + 2) for k in range(n - 1)]
    return ss + [_rig(n - 1, last_thigh_y, last_tick, last_teleport)]


def test_a_restarted_rig_sample_is_excluded_and_counted_not_scored():
    got = mv.clearance_report(_take(), PROFILE, fps=30)['belt']
    assert got['frames_skipped_reset'] == {'count': 1, 'frames': [9]}
    assert got['min_clearance_cm'] == pytest.approx(25.0 - 0.0 - 10.0 - 2.0)         # the restart's -7 cm is not scored
    assert got['worst_frame'] == 0 and got['frames_under_tol'] == 0


def test_a_teleport_flag_alone_marks_a_restart_even_when_the_tick_keeps_climbing():
    ss = [_rig(0, 0.0, 2), _rig(1, 0.0, 3), _rig(2, 20.0, 4, teleport=1.0)]
    assert mv.rig_restart_frames(ss) == [2]


def test_a_clean_run_excludes_nothing():
    clean = [_rig(k, 0.0, k + 2) for k in range(10)]
    assert mv.rig_restart_frames(clean) == []
    assert mv.clearance_report(clean, PROFILE, fps=30)['belt']['frames_skipped_reset'] == {'count': 0, 'frames': []}
    assert mv.reset_verdict({'count': 0, 'frames': []}, 10)[0]


def test_the_warm_up_first_sample_a_tick_skip_and_a_missing_witness_are_not_restarts():
    skip = [_rig(0, 0.0, 2), _rig(1, 0.0, 3), _rig(2, 0.0, 6), _rig(3, 0.0, 7)]      # a frame spanning several ticks
    assert mv.rig_restart_frames(skip) == []
    absent = [dict(_sample(k, 0.0), curves={'MT_DynRigTick': -1.0, 'MT_DynTeleport': -1.0}) for k in range(3)]
    assert mv.rig_restart_frames(absent) == []                       # the curve was not found: no witness, no flag
    assert mv.rig_restart_frames([_sample(k, 0.0) for k in range(3)]) == []          # dynamics off: no curves at all
    assert mv.rig_restart_frames([_rig(0, 0.0, 2, teleport=1.0)]) == []            # the solver's first-step teleport


def test_a_stalled_tick_counts_as_a_restart_and_the_comparison_is_to_the_previous_kept_sample():
    assert mv.rig_restart_frames([_rig(0, 0.0, 5), _rig(1, 0.0, 5)]) == [1]
    # after the drop to 2 the next sample is judged against 2, so a rig that then runs on is not flagged again
    assert mv.rig_restart_frames([_rig(0, 0.0, 79), _rig(1, 0.0, 2), _rig(2, 0.0, 3)]) == [1]


def test_swing_and_cloth_leave_the_restart_frame_out_too():
    pen = lambda cm: {'ok': True, 'tested': 10, 'max_cm': cm, 'over_tol': 0, 'worst': {'body_bone': 'thigh_l'}}
    on = [dict(_rig(k, 0.0, k + 2), pen=pen(0.1)) for k in range(3)]
    on.append(dict(_rig(3, 0.0, 2, strap=(0.0, 20.0, 100.0)), pen=pen(9.0)))        # the restart: far off, deep in
    off = [_sample(k, 0.0) for k in range(4)]
    swing = mv.swing_report(on, off, PROFILE)['belt']
    assert swing['max_deg'] == pytest.approx(0.0) and swing['frames'] == 3
    assert swing['frames_skipped_reset'] == {'count': 1, 'frames': [3]}
    cloth = mv.cloth_report(on)
    assert cloth['max_cm'] == pytest.approx(0.1) and cloth['frames_skipped_reset'] == {'count': 1, 'frames': [3]}


def test_too_many_restart_frames_make_the_review_invalid_loudly():
    ok, detail = mv.reset_verdict({'count': 1, 'frames': [78]}, 79)
    assert ok and '1 of 79' in detail
    bad, detail = mv.reset_verdict({'count': 10, 'frames': list(range(10))}, 79)
    assert not bad and '10 of 79' in detail


def test_the_real_grux_belt_is_scored_without_the_restarted_last_sample():
    """Grux's belt in the two real review renders (cmu07 walk, cmu93 Charleston): the last sample is the restarted rig
    (the tick falls 79 -> 2, 111 -> 3) and read -7.16 / -3.58 cm; without it the take's worst is -0.53 / -0.13 cm."""
    import json
    import os
    here = os.path.dirname(os.path.abspath(__file__))
    root = os.path.dirname(here)
    with open(os.path.join(root, 'Plugins', 'MotionTerminal', 'Tests', 'Mocap', 'review_rig_restart_grux.json')) as f:
        fx = json.load(f)
    with open(os.path.join(root, 'HeroProfiles', 'ParagonGrux.json')) as f:
        profile = json.load(f)
    for take, last, before, after, worst in (('walk', 78, -7.16, -0.53, 10), ('charleston', 110, -3.58, -0.13, 25)):
        samples = fx[take]['samples']
        raw = mv.clearance_report([{k: v for k, v in s.items() if k != 'curves'} for s in samples], profile, 30)['belt']
        got = mv.clearance_report(samples, profile, 30)['belt']
        assert raw['min_clearance_cm'] == before and raw['worst_frame'] == last      # what the review used to report
        assert got['frames_skipped_reset'] == {'count': 1, 'frames': [last]}
        assert got['min_clearance_cm'] == after and got['worst_frame'] == worst


def test_the_review_sequence_plays_one_frame_past_the_last_rendered_frame():
    from unittest import mock
    unreal = mock.MagicMock()
    mv.editor_author(unreal, '/Game/MT/Seq', [], 79, 30, {'x': 0.0, 'y': [0.0] * 79, 'z': 0.0, 'distance': 1.0})
    seq = unreal.AssetToolsHelpers.get_asset_tools().create_asset.return_value
    seq.set_playback_start.assert_called_once_with(0)
    seq.set_playback_end.assert_called_once_with(80)                 # the render's range is 0..79, end exclusive


def test_the_motion_report_reads_the_garments_against_their_references_and_prints_them():
    def body(k, tip):
        return {'k': k, 'dt': 1.0 / 30.0, 'loc': [0.0, 0.0, 0.0],
                'tm': {'pelvis': [0.0, 5.0 * k, 100.0] + IDENT, 'thigh_l': [-15.0, 5.0 * k, 90.0] + IDENT,
                       'thigh_r': [15.0, 5.0 * k, 90.0] + IDENT, 'strap': [tip, 5.0 * k - 10.0, 40.0] + IDENT}}
    on = [body(k, 2.0) for k in range(20)]                         # the strap tip across the mid-plane
    off = [body(k, -20.0) for k in range(20)]                      # the bake keeps it on the left thigh
    got = mv.motion_report(on, off, PROFILE)
    assert got['steps']['dt_mean'] == pytest.approx(1.0 / 30.0, abs=1e-6) and got['cloth'] == {}
    assert got['chains']['strap']['crossed_frames'] == 20
    lines = mv.format_motion('Body', got)
    assert any('chain tip strap' in l and 'across the mid-plane 20 of 20' in l for l in lines)
    assert mv.motion_report(on, None, PROFILE)['chains'] == {}      # no bake-alone render, no chain rows
    dressed = [dict(s, pen={'ok': True}) for s in on]               # cloth measured for depth, not for motion
    unmeasured = mv.motion_report(dressed, off, PROFILE)
    assert 'cloth_unmeasured' in unmeasured
    assert any('UNMEASURED' in l for l in mv.format_motion('Body', unmeasured))


def test_a_cloth_experiment_can_leave_out_the_collision_source_ccd_or_substeps_and_nothing_else():
    dressed = {'stock': {'clothing_assets': ['/Game/X']}}
    hero = {'cloth_collision_asset': '/Game/PA'}
    ship = mv.cloth_spec(dressed, hero, True)
    assert ship['collision_asset'] == '/Game/PA' and ship['ccd'] is True
    got = mv.cloth_spec(dressed, hero, True, None, {'source': False, 'ccd': False, 'substeps': 1})
    assert got['collision_asset'] is None and got['ccd'] is False and got['substeps'] == 1
    assert got['garment'] == ship['garment']
    off = dict(dressed, secondary={'cloth_collision': {'source': False}})     # the profile's own choice (Grux)
    assert mv.cloth_spec(off, hero, True)['collision_asset'] is None
    assert mv.cloth_spec(off, hero, True, None, {'source': True})['collision_asset'] == '/Game/PA'   # an experiment
    for bad in ({'substeps': 0}, {'ccd': 1}, {'thickness': 2.0}):
        with pytest.raises(ValueError):
            mv.cloth_spec(dressed, hero, True, None, bad)
    # the profile may measure continuous collision off for its garment; an experiment still overrides it
    no_ccd = dict(dressed, secondary={'cloth_collision': {'source': True, 'ccd': False}})
    assert mv.cloth_spec(no_ccd, hero, True)['ccd'] is False
    assert mv.cloth_spec(no_ccd, hero, True, None, {'ccd': True})['ccd'] is True


def test_an_experiment_tag_is_a_plain_name():
    assert mv._tag('heavy_strap-2hz') == 'heavy_strap-2hz'
    for bad in ('', '../x', 'a b', 'x' * 60):
        with pytest.raises(Exception):
            mv._tag(bad)


def test_the_review_records_both_hands_and_every_held_prop_besides_the_clearance_bones():
    """PIE's record carries the hands and the weapons (full transforms, like every recorded bone), so the next render
    measures them against the bake instead of inferring it."""
    profile = {'roles': {'hand_l': 'hand_l', 'hand_r': 'hand_r'},
               'chains': [{'bones': ['belt', 'strap_01']}], 'colliders': {}}
    got = mv.sampled_bones(profile, [{'bone': 'weapon_r'}, {'bone': 'weapon_l'}])
    assert got == ['belt', 'hand_l', 'hand_r', 'strap_01', 'weapon_l', 'weapon_r']
    assert mv.sampled_bones({'roles': {}, 'chains': []}) == []


def _start(speed, anim_fps=120.0, jitter=None):
    """The pelvis over the clip's first PREROLL_FIT_S on its own frames: travel at `speed` cm/s along +Y, plus a
    sideways jitter (cm) on frame 1."""
    n = int(round(mv.PREROLL_FIT_S * anim_fps)) + 1
    times = [i / anim_fps for i in range(n)]
    xy = [((jitter if (i == 1 and jitter) else 0.0), speed * t) for i, t in enumerate(times)]
    return times, xy


def test_the_lead_in_carries_the_clips_starting_velocity_back_from_frame_0():
    """The walk starts near 180 cm/s: over a 1.5 s pre-roll the root travels 270 cm up to where the clip starts, so
    the simulations meet no step at frame 0, at any review frame rate (the fit and the keys are on the clip's own
    time base)."""
    v = mv.preroll_velocity(*_start(180.0))
    assert v[0] == pytest.approx(0.0, abs=1e-9) and v[1] == pytest.approx(180.0)
    for fps in (24, 25, 30, 60, 240):              # 25: 38 frames is 1.52 s, 182.4 clip frames: rounded up
        p = int(round(1.5 * fps))
        keys = mv.lead_in_offsets(v, p, fps, 120.0)
        lead = p / float(fps)
        assert len(keys) - 1 == math.ceil(lead * 120.0 - 1e-6)
        assert keys[0][0] == pytest.approx(0.0, abs=1e-9) and keys[0][1] == pytest.approx(-180.0 * lead)
        assert mv._lerp_keys(keys, 120.0, lead) == pytest.approx([0.0, 0.0], abs=1e-9)   # home exactly at frame 0
        assert all(k[1] <= 1e-9 or j / 120.0 > lead for j, k in enumerate(keys))      # never past it before 0
    assert mv.lead_in_offsets(v, 0, 30, 120.0) == []
    assert mv.lead_in_offsets([0.0, 0.0], 45, 30, 120.0) == []                       # a standing start holds


def _walk(speed=185.0, sway_cm=0.0, sway_hz=1.8, n=316, anim_fps=120.0, y0=-130.0):
    """A synthetic take's root (= pelvis) in component space per clip frame: +Y at `speed` with a sideways sway."""
    return [[sway_cm * math.sin(2 * math.pi * sway_hz * j / anim_fps), y0 + speed * j / anim_fps] for j in range(n)]


def _boundary(take, fps=30, anim_fps=120.0, actor=(12.0, -40.0)):
    p = int(round(mv.PREROLL_S * fps))
    fit = list(range(int(round(mv.PREROLL_FIT_S * anim_fps)) + 1))
    v0 = mv.preroll_velocity([i / anim_fps for i in fit], [take[i] for i in fit])
    offsets = mv.lead_in_offsets(v0, p, fps, anim_fps)
    path = mv.review_root_path(actor, take, offsets, p, fps, anim_fps, 20)
    return p, v0, path


@pytest.mark.parametrize('fps', [24, 25, 30, 60])
def test_the_root_moves_on_through_frame_0_in_the_one_channel_the_take_uses(fps):
    """#88: the travel crosses the pre-roll -> take boundary in ONE channel. The component stands still on every
    frame of both sides (its velocity is 0, so the rig's air and frame motion read the same before 0 as after), and
    the root's world velocity over the last pre-roll frames equals the first take frames' within 1e-6 cm/s for a
    steady walk. The take's first frame is where it was (the first pose unchanged)."""
    take = _walk()
    p, v0, path = _boundary(take, fps)
    assert v0[1] == pytest.approx(185.0)
    comp = mv.frame_velocities(path['component'], fps)
    assert all(v == [0.0, 0.0] for v in comp)
    root = mv.frame_velocities(path['root'], fps)
    zero = path['f'].index(0)
    for v in root[zero - 4:zero + 4]:                 # 4 steps before frame 0 and 4 after, the step into 0 included
        assert v[0] == pytest.approx(0.0, abs=1e-6) and v[1] == pytest.approx(185.0, abs=1e-6)
    assert path['root'][zero] == pytest.approx([12.0 + take[0][0], -40.0 + take[0][1]])
    assert path['root'][0] == pytest.approx([12.0, -40.0 - 130.0 - 185.0 * p / float(fps)])


def test_a_swaying_start_steps_no_more_than_its_own_sway_at_frame_0():
    """The lead-in carries the starting velocity's straight-line fit, not the sway: the root's velocity across frame 0
    changes by no more than the sway's own speed (2 cm at 1.8 Hz: 22.6 cm/s peak) and the travel along +Y by under
    3 cm/s, while the component still never moves."""
    take = _walk(sway_cm=2.0)
    p, _v0, path = _boundary(take, 30)
    root = mv.frame_velocities(path['root'], 30)
    zero = path['f'].index(0)
    before, after = root[zero - 1], root[zero]
    peak = 2.0 * 2 * math.pi * 1.8
    assert abs(after[0] - before[0]) <= peak + 1e-6 and abs(after[1] - before[1]) < 3.0
    assert all(v == [0.0, 0.0] for v in mv.frame_velocities(path['component'], 30))


def test_a_standing_start_holds_its_first_pose_through_the_pre_roll():
    take = [[0.0, 5.0]] * 100
    p, v0, path = _boundary(take, 30)
    assert v0 == [0.0, 0.0] and all(r == pytest.approx([12.0, -35.0]) for r in path['root'])


def test_the_lead_in_sits_beside_its_clip():
    assert mv.lead_in_path('/Game/MT/Mocap/b/r3/Aurora/Aurora_walk_Anim') == '/Game/MT/Mocap/b/r3/Aurora/Aurora_walk_Anim_LeadIn'
    assert mv.lead_in_path('/Game/X/A_Anim.A_Anim') == '/Game/X/A_Anim_LeadIn'


def test_a_standing_start_pre_rolls_in_place_whatever_its_first_step_does():
    """A 0.5 cm sideways twitch on frame 1 of a standing clip (one frame's displacement used to make it 22.5 cm of
    pre-roll travel) and an exactly still start both hold still; so does a single sample."""
    assert mv.preroll_velocity(*_start(0.0, jitter=0.5)) == [0.0, 0.0]
    assert mv.preroll_velocity(*_start(0.0)) == [0.0, 0.0]
    assert mv.preroll_velocity([0.0], [(0.0, 0.0)]) == [0.0, 0.0]
    slow = mv.preroll_velocity(*_start(0.8 * mv.STANDING_CM_S))
    assert slow == [0.0, 0.0] and mv.preroll_velocity(*_start(1.2 * mv.STANDING_CM_S))[1] > 0.0


def _authoring_unreal():
    """A mocked editor whose spawnables record their transform keys and animation track (see _authored)."""
    from unittest import mock
    unreal = mock.MagicMock()
    unreal.FrameNumber = lambda v: v

    class SpawnTrack:
        pass

    class Chan:
        def __init__(self, name):
            self.name, self.keys = name, []

        def get_editor_property(self, _prop):
            return self.name

        def add_key(self, frame, value, interpolation=None):
            self.keys.append((frame, value, interpolation))

    unreal.MovieSceneSpawnTrack = SpawnTrack
    made = []

    def spawnable(_cls):
        b = mock.MagicMock()
        st = SpawnTrack()
        st.sec = mock.MagicMock()
        st.get_sections = lambda: [st.sec]
        b.get_tracks.return_value = [st]
        b.spawn, b.chans = st.sec, {n: Chan(n) for n in ('Location.X', 'Location.Y', 'Location.Z', 'Rotation.Z')}
        b.anim, b.secs = mock.MagicMock(), []

        def add_section():
            s = mock.MagicMock()
            b.secs.append(s)
            return s
        b.anim.add_section.side_effect = add_section

        def add_track(kind):
            if kind is unreal.MovieScene3DTransformTrack:
                tr = mock.MagicMock()
                b.tsec = tr.add_section.return_value
                b.tsec.get_all_channels.return_value = list(b.chans.values())
                return tr
            return b.anim
        b.add_track.side_effect = add_track
        made.append(b)
        return b

    seq = unreal.AssetToolsHelpers.get_asset_tools().create_asset.return_value
    seq.add_spawnable_from_class.side_effect = spawnable
    unreal.load_asset.side_effect = lambda p: seq if p == '/Game/MT/Seq' else 'asset:' + p
    return unreal, seq, made


CAMERA = {'x': 0.0, 'y': [0.0] * 79, 'z': 0.0, 'distance': 1.0}


def _check_pre_roll_frame(unreal, seq, made):
    """What every pre-rolled sequence shares: the cut starts before frame 0 (MRQ's real warm-up), the spawnables
    exist from the pre-roll on, the actor stands still on ONE key (it never travels: #88), the camera does not travel
    early, and both animation sections keep their state when they end (a Restore State end re-initialises the
    post-process ABP at its defaults: the rig inert from frame 0, seen on the first pre-rolled render)."""
    seq.set_playback_start.assert_called_once_with(0)
    seq.add_track.return_value.add_section.return_value.set_range.assert_called_once_with(-45, 79)
    body, cam = made
    for b in made:
        b.spawn.set_range.assert_called_once_with(-45, 80)
        b.tsec.set_range.assert_called_once_with(-45, 79)
    assert body.chans['Location.X'].keys == [(0, 1.0, None)] and body.chans['Location.Y'].keys == [(0, 2.0, None)]
    assert [f for f, _v, _i in cam.chans['Location.Y'].keys] == list(range(79))
    take, pre = body.secs
    take.set_range.assert_called_once_with(0, 79)
    pre.set_range.assert_called_once_with(-45, 0)
    for s in (take, pre):
        keep = [c for c in s.get_editor_property.return_value.set_editor_property.call_args_list
                if c.args[0] == 'completion_mode']
        assert keep and all(c.args[1] == unreal.MovieSceneCompletionMode.KEEP_STATE for c in keep)
    return take, pre


def _played(section):
    return [c.args[1] for c in section.get_editor_property.return_value.set_editor_property.call_args_list
            if c.args[0] == 'animation']


def test_a_standing_start_pre_rolls_from_its_held_first_pose_and_keeps_the_rig_running():
    unreal, seq, made = _authoring_unreal()
    clip = {'mesh': '/Game/M', 'animation': '/Game/A', 'x': 1.0, 'y': 2.0, 'lead_in': None}
    got = mv.editor_author(unreal, '/Game/MT/Seq', [clip], 79, 30, CAMERA, preroll=45)
    take, pre = _check_pre_roll_frame(unreal, seq, made)
    assert _played(pre) == ['asset:/Game/A'] and got['lead_ins'] == []
    rate = pre.get_editor_property.return_value.get_editor_property.return_value
    rate.set_fixed_play_rate.assert_called_with(mv.HOLD_PLAY_RATE)
    assert 0.0 < mv.HOLD_PLAY_RATE * 45 / 30.0 < 1e-3                     # the held pose moves under a millisecond


def test_a_walking_start_pre_rolls_its_lead_in_at_its_own_rate_with_the_actor_still(monkeypatch):
    unreal, seq, made = _authoring_unreal()
    offsets = mv.lead_in_offsets([0.0, 185.0], 45, 30, 120.0)
    calls = []

    def lead_in(_unreal, animation, path, root, keys):
        calls.append((animation, path, root, keys))
        return {'path': path, 'frames': len(keys) - 1, 'readback_cm': 0.0}
    monkeypatch.setattr(mv, 'editor_lead_in', lead_in)
    lead = {'path': '/Game/A_LeadIn', 'root': 'root', 'offsets': offsets}
    clip = {'mesh': '/Game/M', 'animation': '/Game/A', 'x': 1.0, 'y': 2.0, 'lead_in': lead}
    got = mv.editor_author(unreal, '/Game/MT/Seq', [clip], 79, 30, CAMERA, preroll=45)
    take, pre = _check_pre_roll_frame(unreal, seq, made)
    assert calls == [('/Game/A', '/Game/A_LeadIn', 'root', offsets)]
    assert _played(pre) == ['asset:/Game/A_LeadIn'] and _played(take) == ['asset:/Game/A']
    pre.get_editor_property.return_value.get_editor_property.return_value.set_fixed_play_rate.assert_not_called()
    assert got['lead_ins'][0]['frames'] == 180
    # a lead-in that read back wrong, or with the wrong length, stops the review before it renders
    monkeypatch.setattr(mv, 'editor_lead_in', lambda *a: {'path': 'x', 'frames': 180, 'readback_cm': 0.5})
    assert 'did not verify' in mv.editor_author(_authoring_unreal()[0], '/Game/MT/Seq', [clip], 79, 30, CAMERA,
                                                preroll=45)['error']
    monkeypatch.setattr(mv, 'editor_lead_in', lambda *a: {'path': 'x', 'frames': 179, 'readback_cm': 0.0})
    assert 'did not verify' in mv.editor_author(_authoring_unreal()[0], '/Game/MT/Seq', [clip], 79, 30, CAMERA,
                                                preroll=45)['error']


class _V:
    def __init__(self, x, y, z):
        self.x, self.y, self.z = x, y, z


class _Bone:
    def __init__(self, t, r='q', s='s'):
        self.translation, self.rotation, self.scale3d = t, r, s


def test_the_lead_in_is_the_first_pose_with_only_the_root_travelling():
    """editor_lead_in against a fake editor: the clip's length becomes the lead-in's, every track keys its frame-0
    local pose on every key, the root's translation adds the planned offset, the curves hold their frame-0 value,
    notifies and sync markers go, and the readback measures the root against the plan."""
    from unittest import mock
    unreal = mock.MagicMock()
    unreal.Vector = _V
    unreal.FrameNumber = lambda v: v
    unreal.Name = str
    first = {'root': _Bone(_V(0.0, -130.0, 0.0)), 'pelvis': _Bone(_V(0.0, 0.0, 95.0))}
    offsets = [[0.0, -6.0], [0.0, -3.0], [0.0, 0.0]]
    written = {}
    lead, anim = mock.MagicMock(), mock.MagicMock()
    unreal.load_asset.side_effect = lambda p: {'/Game/A': anim, '/Game/A_LeadIn': lead}[p]
    unreal.EditorAssetLibrary.does_asset_exist.return_value = False
    unreal.EditorAssetLibrary.duplicate_asset.return_value = True
    anl = unreal.AnimationLibrary
    anl.find_bone_path_to_root.return_value = ['root']
    anl.get_animation_track_names.return_value = ['root', 'pelvis']
    anl.get_animation_curve_names.return_value = ['Grip']
    anl.get_float_value_at_time.return_value = 0.75
    anl.get_num_frames.return_value = 2
    anl.get_time_at_frame.return_value = 1 / 120.0

    def pose_at(asset, j, _opts):
        return (asset, j)

    def bone_pose(pose, b, _space):
        asset, j = pose
        if asset is anim:
            return first[b]
        return _Bone(_V(*written[b][0][j]))
    unreal.AnimPoseExtensions.get_anim_pose_at_frame.side_effect = pose_at
    unreal.AnimPoseExtensions.get_bone_pose.side_effect = bone_pose
    lead.controller.add_bone_curve.return_value = True

    def keys(b, t, r, s, _tr):
        written[b] = ([(v.x, v.y, v.z) for v in t], r, s)
        return True
    lead.controller.set_bone_track_keys.side_effect = keys
    got = mv.editor_lead_in(unreal, '/Game/A', '/Game/A_LeadIn', 'root', offsets)
    assert got == {'path': '/Game/A_LeadIn', 'frames': 2, 'readback_cm': 0.0}
    lead.controller.set_number_of_frames.assert_called_once_with(2, False)
    unreal.FrameRate.assert_called_with(120, 1)                   # the clip's rate, even on a kept lead-in
    anl.set_rate_scale.assert_called_once_with(lead, 1.0)
    assert written['root'][0] == [(0.0, -136.0, 0.0), (0.0, -133.0, 0.0), (0.0, -130.0, 0.0)]
    assert written['pelvis'][0] == [(0.0, 0.0, 95.0)] * 3 and written['pelvis'][1] == ['q'] * 3
    anl.add_float_curve_key.assert_called_once_with(lead, 'Grip', 0.0, 0.75)
    anl.remove_all_animation_notify_tracks.assert_called_once_with(lead)
    anl.remove_all_animation_sync_markers.assert_called_once_with(lead)
    # an existing lead-in is rewritten, never deleted; a bone that is not the root is refused
    unreal.EditorAssetLibrary.does_asset_exist.return_value = True
    unreal.EditorAssetLibrary.duplicate_asset.reset_mock()
    assert mv.editor_lead_in(unreal, '/Game/A', '/Game/A_LeadIn', 'root', offsets)['frames'] == 2
    unreal.EditorAssetLibrary.duplicate_asset.assert_not_called()
    unreal.EditorAssetLibrary.delete_asset.assert_not_called()
    anl.get_time_at_frame.side_effect = lambda a, _k: 1 / 120.0 if a is anim else 1 / 30.0    # the rate did not take
    assert 'planned 2' in mv.editor_lead_in(unreal, '/Game/A', '/Game/A_LeadIn', 'root', offsets)['error']
    anl.find_bone_path_to_root.return_value = ['pelvis', 'root']
    assert 'not the root' in mv.editor_lead_in(unreal, '/Game/A', '/Game/A_LeadIn', 'pelvis', offsets)['error']


def test_the_sequence_check_reads_the_clip_whatever_order_the_track_keeps_its_sections_in():
    """The track may sort its sections by time, putting the lead-in first: the readback names the clip each track
    plays, not its first section's."""
    from unittest import mock
    unreal = mock.MagicMock()

    class AnimTrack:
        def __init__(self, paths):
            self.paths = paths

        def get_sections(self):
            out = []
            for p in self.paths:
                s = mock.MagicMock()
                s.get_editor_property.return_value.get_editor_property.return_value.get_path_name.return_value = p
                out.append(s)
            return out
    unreal.MovieSceneSkeletalAnimationTrack = AnimTrack
    saved = mock.MagicMock()
    walker, stander = mock.MagicMock(), mock.MagicMock()
    walker.get_tracks.return_value = [AnimTrack(['/Game/A_LeadIn.A_LeadIn', '/Game/A.A'])]
    stander.get_tracks.return_value = [AnimTrack(['/Game/B.B', '/Game/B.B'])]
    saved.get_bindings.return_value = [walker, stander]
    unreal.load_asset.side_effect = lambda p: saved if p == '/Game/MT/Seq' else mock.MagicMock()
    with mock.patch.object(mv, 'editor_lead_in', lambda *a: {'path': '/Game/A_LeadIn', 'frames': 1, 'readback_cm': 0.0}):
        got = mv.editor_author(unreal, '/Game/MT/Seq', [{'mesh': '/Game/M', 'animation': '/Game/A', 'x': 0.0, 'y': 0.0,
                                                         'lead_in': {'path': '/Game/A_LeadIn', 'root': 'root',
                                                                     'offsets': [[0, -1], [0, 0]]}}],
                               79, 30, CAMERA, preroll=45)
    assert got['animations'] == ['/Game/A.A', '/Game/B.B']


def test_a_lead_in_that_starts_past_the_rigs_reset_distance_is_reported():
    offsets = mv.lead_in_offsets([0.0, 185.0], 45, 30, 120.0)
    reach = mv.lead_in_reach_cm([3.0, -130.0], offsets)
    assert reach == pytest.approx(math.hypot(3.0, 130.0 + 277.5))
    assert mv.lead_in_reach_cm([3.0, -4.0], []) == pytest.approx(5.0)
    clips = [{'lead_in': {'path': 'x'}, 'reach_cm': reach}, {'lead_in': None, 'reach_cm': reach}]
    rows = [{'short': 'Default', 'reset_cm': None}, {'short': 'Standing', 'reset_cm': None}]
    got = mv.lead_in_reset_warnings(rows, clips)
    assert len(got) == 1 and got[0].startswith('Default:') and '225 cm' in got[0]
    assert mv.lead_in_reset_warnings([{'short': 'Aurora', 'reset_cm': 20000.0}], clips[:1]) == []


def test_the_rig_settings_recorded_beside_the_samples_are_the_builds(tmp_path):
    # chain_stiffness compares the pose against the limit the rig was BUILT with: the review records it, with the
    # build's identity, so reading the samples later does not take whatever the library says then
    import dyn_behaviours
    import dyn_gate
    profile = {'colliders': {'chains': {'belt': {'behaviour': 'heavy_strap'}}}}
    build = {'scripts': {'dynamics_behaviours.json': 'abc123'}, 'behaviours': None}
    path = tmp_path / 'manifest.json'
    path.write_text(json.dumps(build))
    got = mv.rig_settings(profile, str(path))
    lib = dyn_behaviours.load()['behaviours']['heavy_strap']
    assert got['build'] == {'manifest': dyn_gate.digest(build), 'behaviours': 'abc123'}
    assert got['chains'] == {'belt': {'behaviour': 'heavy_strap', 'native': lib['native'], 'confine': lib['confine']}}
    # an experiment build's override is what it was built with
    build['behaviours'] = {'heavy_strap': {'native': {'AngleLimit': 50.0}}}
    path.write_text(json.dumps(build))
    assert mv.rig_settings(profile, str(path))['chains']['belt']['native']['AngleLimit'] == 50.0
    assert mv.rig_settings(profile, str(tmp_path / 'none.json')) is None
    # a chain's own angle limit (a short flap's cone) is what its spawner authors, not the library's
    profile['colliders']['chains']['zip'] = {'behaviour': 'heavy_strap', 'angle_limit': 9.8}
    assert mv.rig_settings(profile, str(path))['chains']['zip']['native']['AngleLimit'] == 9.8
    # a dense chain records the helper chain it was built with
    dense = {'belt': {'helpers': 9, 'probes': 4, 'probe_setters': 16, 'cones': 4, 'saved': 4, 'aims': 4}}
    path.write_text(json.dumps(dict(build, dense=dense)))
    got = mv.rig_settings(profile, str(path))['chains']
    assert got['belt']['dense'] == dense['belt'] and 'dense' not in got['zip']


def test_a_rigid_hubs_attachments_are_held_still_and_each_leaf_swings_from_its_own():
    profile = {'chains': [{'root': 'belt', 'bones': ['belt', 'pack', 'strap_01', 'strap_02', 'strap_03']}],
               'colliders': {'chains': {'belt': {'behaviour': 'heavy_strap', 'tails': [
                   {'bone': 'strap_03', 'local': [0, 0, -10]}, {'bone': 'pack', 'local': [0, 0, -5]}]}}}}
    parents = {'pack': 'belt', 'strap_01': 'belt', 'strap_02': 'strap_01', 'strap_03': 'strap_02'}
    import dyn_behaviours
    got = dyn_behaviours.hub_attachments(profile, parents)
    assert got == {'kinematic': ['pack', 'strap_01'], 'spawn_roots': {'belt': ['pack', 'strap_01']},
                   'pivot': {'strap_03': 'strap_01', 'pack': 'pack'},
                   'paths': {'strap_03': ['strap_01', 'strap_02', 'strap_03'], 'pack': ['pack']}}
    hair = dict(profile, colliders={'chains': {'belt': dict(profile['colliders']['chains']['belt'], behaviour='hair')}})
    assert dyn_behaviours.hub_attachments(hair, parents) == {'kinematic': [], 'spawn_roots': {'belt': ['belt']},
                                                              'pivot': {}, 'paths': {}}
    # the gate reads the same attachments off the build's own record of what it spawned from
    assert dyn_behaviours.kinematic_from_build({'spawn_roots': got['spawn_roots']}) == ['pack', 'strap_01']
    assert dyn_behaviours.kinematic_from_build({}) is None
    assert mv._parent_on_path('b', ['b', 'a', 'root']) == 'a' and mv._parent_on_path('b', ['root', 'a', 'b']) == 'a'
    assert mv._parent_on_path('root', ['root']) is None


def test_the_review_refuses_a_rig_its_sources_did_not_build(monkeypatch):
    """A rig built before rigid_hub (no spawn roots in its manifest), from edited sources, or spawned other than the
    shared rule says is refused with the rebuild command; one that matches gives the rule's attachments."""
    import dyn_gate
    profile = {'chains': [{'root': 'belt', 'bones': ['belt', 'pack', 'strap_01']}],
               'colliders': {'chains': {'belt': {'behaviour': 'heavy_strap', 'tails': []}}},
               'secondary': {'parts': []}}
    parents = {'pack': 'belt', 'strap_01': 'belt'}
    monkeypatch.setattr(dyn_gate, 'source_digest', lambda name: None if name.startswith('extras:') else 'same')
    good = {'scripts': {'dynamics_rig.py': 'same'}, 'hero': 'H', 'abp': '/Game/H/ABP', 'with_colliders': True,
            'behaviours': None, 'air': None, 'parts': dyn_gate.digest([]),
            'colliders': dyn_gate.digest(profile['colliders']), 'spawn_roots': {'belt': ['pack', 'strap_01']},
            'chains': dyn_gate.digest(profile['chains']), 'dense': {}}
    assert mv.built_hub(profile, parents, good, 'H', '/Game/H/ABP.ABP_C')['kinematic'] == ['pack', 'strap_01']
    # also refused: a build with no dense helper record (from before it was recorded, so it cannot show which chains
    # have helper chains), one whose record is not a whole helper chain, and one built from other chain bone orders
    for bad in ({k: v for k, v in good.items() if k != 'spawn_roots'}, dict(good, spawn_roots={'belt': ['belt']}),
                dict(good, scripts={'dynamics_rig.py': 'old'}), None,
                {k: v for k, v in good.items() if k != 'dense'},
                dict(good, dense={'hair': {'helpers': 5, 'probes': 0, 'cones': 0, 'saved': 4, 'aims': 4}}),
                dict(good, chains=dyn_gate.digest([]))):
        with pytest.raises(SystemExit, match='dynamics_graph.py --hero H'):
            mv.built_hub(profile, parents, bad, 'H', '/Game/H/ABP.ABP_C')


def test_dynamics_count_only_with_a_running_rig_on_every_output_frame():
    """An empty record fails; so does a missing frame or an instance replaced on an output frame; one armed with every
    frame sampled passes."""
    m = '/Game/M'
    spec, dyn = {m: {'grip_alpha': None}}, {m: {}}
    armed = {m: {'instance': 'ABP_C', 'alpha': 1.0}}
    full = {m: [{'k': k, 'curves': {'MT_DynRigTick': k + 40.0}} for k in range(5)]}
    assert mv.dynamics_verdict(armed, full, spec, dyn, 5)
    assert not mv.dynamics_verdict(armed, {}, spec, dyn, 5)
    assert not mv.dynamics_verdict(armed, {m: full[m][:4]}, spec, dyn, 5)
    assert not mv.dynamics_verdict({m: dict(armed[m], reinit=[[0, 1.5, 0.0]])}, full, spec, dyn, 5)
    assert mv.dynamics_verdict({}, {}, {}, {}, 5)            # nothing meant to simulate (the bake alone)


def test_a_held_attachment_inside_a_collider_is_not_scored_as_the_simulation():
    """The strap's attachment rides the bake 7 cm into the thigh capsule: the simulation cannot move it, so with it
    named kinematic the chain scores only what simulates (here nothing else: no checks run)."""
    samples = [_sample(0, 20.0), _sample(1, 20.0)]
    held = mv.clearance_report(samples, PROFILE, fps=30, kinematic=['strap'])['belt']
    assert held['checks_run'] == 0 and held['kinematic'] == ['strap']
    assert mv.clearance_report(samples, PROFILE, fps=30)['belt']['min_clearance_cm'] < -1.0


def test_a_bake_that_holds_the_heros_own_carry_plays_with_the_grip_layer_off():
    """The dynamics ABP's grip pose replaces every hand child (fingers, the weapon bone) with its own frame; a bake
    with a carry already holds the carry clip's, the hold the arm stage measured against, so its grip is 0. A hero
    with a grip but no carry keeps the ABP's default (the grip closes the mocap's open hands); one with no grip layer
    has no variable to set."""
    carry = {'about': 'x', 'HeroA': '/Game/A/Idle', 'HeroC': None,
             'HeroD': {'clip': '/Game/D/Idle', 'arm_swing': 0.5, 'why': 'y'}}
    grip = {'pose': None, 'hands': ['hand_r'], 'derived': True, 'why': 'weapon in hand_r'}
    assert mv.grip_alpha({'rig': 'HeroA', 'grip': grip}, carry) == 0.0
    assert mv.grip_alpha({'rig': 'HeroD', 'grip': grip}, carry) == 0.0
    assert mv.grip_alpha({'rig': 'HeroC', 'grip': grip}, carry) is None      # listed with no clip: no carry baked
    assert mv.grip_alpha({'rig': 'HeroB', 'grip': grip}, carry) is None
    assert mv.grip_alpha({'rig': 'HeroA', 'grip': None}, carry) is None
    assert mv.grip_alpha({'rig': 'about', 'grip': grip}, carry) is None
    # the repo's own carry.json: every hero listed there has a held prop, so each plays its bake with the grip off
    import dyn_hero
    with open(mv.CARRY_JSON, encoding='utf-8') as fh:
        listed = [k for k in json.load(fh) if k != 'about']
    assert listed
    for rig in listed:
        assert mv.grip_alpha(dyn_hero.resolve(rig)) == 0.0


def test_a_strap_config_applies_to_the_bodies_with_the_duplicate_and_fails_only_when_none_has_it():
    assert mv.strap_config_reach(None, {'Aurora': False}) == []
    assert mv.strap_config_reach('{"damping": 0.1}', {'Aurora': False, 'Grux': True}) == ['Grux']
    with pytest.raises(SystemExit):
        mv.strap_config_reach('{"damping": 0.1}', {'Aurora': False})
    with pytest.raises(SystemExit):
        mv.strap_config_reach('{"damping": 0.1}', {})


STRAP_REC = {'enabled': True, 'mesh': '/Game/MT/Grux/SK', 'assets': ['MT_Strap_a', 'MT_Strap_b'],
             'config': {'gravity_scale': 2.0}}


def test_the_strap_config_flag_replaces_the_profiles_whole_and_a_bad_one_stops_the_run():
    assert mv.strap_config_run(None, STRAP_REC) == {'MT_Strap_a': {'gravity_scale': 2.0},
                                                    'MT_Strap_b': {'gravity_scale': 2.0}}
    # replaced, not merged: the profile's gravity scale is not kept under the flag's damping
    got = mv.strap_config_run('{"damping": 0.1, "local_damping": 0.3}', STRAP_REC)
    assert got['MT_Strap_a'] == {'damping': 0.1, 'local_damping': 0.3}
    assert mv.strap_config_run(None, dict(STRAP_REC, config=None)) is None
    for bad in ('{"iterations": 4}', '{"damping": 0.1}', '{"per_asset": {"MT_Strap_z": {"friction": 0.2}}}'):
        with pytest.raises(SystemExit, match='--strap-config'):
            mv.strap_config_run(bad, STRAP_REC)
    with pytest.raises(SystemExit, match='secondary.strap_cloth.config'):
        mv.strap_config_run(None, dict(STRAP_REC, config={'density': 0.5}))


def test_the_strap_config_verdict_reads_the_play_worlds_readback_and_fails_without_it():
    rows = [{'short': 'Grux', 'mesh': '/Game/MT/Grux/SK.SK', 'cloth': {'strap_config': {'MT_Strap_a': {
        'gravity_scale': 2.0}}}}, {'short': 'Aurora', 'mesh': '/Game/A/SK.SK', 'cloth': {}}]
    state = {'k': 0, 'solver': {'cloths': [{'asset': 'MT_Strap_a', 'gravity_scale': 2.0}]}}
    one = {'strap_config_state': state, 'strap_config_state_last': state}
    ok, lines = mv.strap_config_verdict(rows, {'/Game/MT/Grux/SK': one})
    assert ok and len(lines) == 1 and 'gravity_scale=2' in lines[0] and 'as asked' in lines[0]
    ok, lines = mv.strap_config_verdict(rows, {'/Game/MT/Grux/SK': {}})
    assert not ok and 'no readback' in lines[0]
    ok, lines = mv.strap_config_verdict(rows, {'/Game/MT/Grux/SK': {'strap_config_state': state}})
    assert not ok and 'no readback' in lines[0]                  # the end-of-render readback is required too
    bad = {'k': 0, 'solver': {'cloths': [{'asset': 'MT_Strap_a', 'gravity_scale': 3.0}]}}   # the garment's value
    assert not mv.strap_config_verdict(rows, {'/Game/MT/Grux/SK': {'strap_config_state': bad,
                                                                   'strap_config_state_last': bad}})[0]


def test_the_strap_config_verdict_fails_a_config_refreshed_back_to_the_asset_mid_render():
    rows = [{'short': 'Grux', 'mesh': '/Game/MT/Grux/SK.SK', 'cloth': {'strap_config': {'MT_Strap_a': {
        'gravity_scale': 2.0}}}}]
    first = {'k': 0, 'solver': {'cloths': [{'asset': 'MT_Strap_a', 'gravity_scale': 2.0}]}}
    last = {'k': 78, 'solver': {'cloths': [{'asset': 'MT_Strap_a', 'gravity_scale': 3.0}]}}
    ok, lines = mv.strap_config_verdict(rows, {'/Game/MT/Grux/SK': {'strap_config_state': first,
                                                                    'strap_config_state_last': last}})
    assert not ok and lines[0].endswith('[first frame k=0]') and 'as asked' in lines[0]
    assert 'gravity_scale asked 2, in force 3' in lines[1] and lines[1].endswith('[last frame k=78]')


FALLOFF = {'A': {'end': 0.4, 'stiffness': 0.3, 'damping': 0.5}}


def _falloff_profile(mesh='/Game/MT/Grux/SK', assets=FALLOFF):
    import cloth_falloff
    return {'secondary': {'cloth_falloff': {'assets': assets, 'painted': {'mesh': mesh,
                                                                          'digest': cloth_falloff.digest(assets)}}}}


def test_the_falloff_is_off_by_default_and_runs_only_on_the_mesh_it_was_painted_on():
    assert mv.falloff_run({}, '/Game/MT/Grux/SK', None) is None
    got = mv.falloff_run(_falloff_profile(), '/Game/MT/Grux/SK', None)
    assert got == {'A': {'anim_drive_stiffness': [0.0, 0.3], 'anim_drive_damping': [0.0, 0.5]}}
    with pytest.raises(SystemExit, match='painted on'):
        mv.falloff_run(_falloff_profile(), '/Game/Other/SK', None)
    # one setter, two values: a strap config that sets the same asset's anim drive is refused
    with pytest.raises(SystemExit, match='both set the anim drive'):
        mv.falloff_run(_falloff_profile(), '/Game/MT/Grux/SK', {'A': {'anim_drive_stiffness': 0.1,
                                                                      'anim_drive_damping': 0.1}})
    # a spec edited after painting (the weights were inverted for the painted high ends) is refused
    prof = _falloff_profile()
    prof['secondary']['cloth_falloff']['assets'] = {'A': dict(FALLOFF['A'], stiffness=0.6)}
    with pytest.raises(SystemExit, match='not the ones painted') as refused:
        mv.falloff_run(prof, '/Game/MT/Grux/SK', None, 'ParagonGrux')
    # the refusal names the next step as a command, and the whole sequence
    assert 'cloth_falloff.py --hero ParagonGrux --paint' in str(refused.value) and 'mt.py review' in str(refused.value)


def test_the_falloff_verdict_checks_the_running_cloth_and_any_unasked_painted_map():
    maps = {'anim_drive_stiffness': {'values': 4, 'particles': 4, 'nonzero': 2},
            'anim_drive_damping': {'values': 4, 'particles': 4, 'nonzero': 2}}
    want = {'A': {'anim_drive_stiffness': [0.0, 0.3], 'anim_drive_damping': [0.0, 0.5]}}
    good = {'k': 0, 'solver': {'cloths': [{'asset': 'A', 'anim_drive_stiffness': [0.0, 0.3],
                                           'anim_drive_damping': [0.0, 0.5], 'weight_maps': maps}]}}
    rows = [{'short': 'Grux', 'mesh': '/Game/MT/Grux/SK.SK', 'cloth': {'falloff': want, 'strap_assets': ['S']}}]
    ok, lines = mv.falloff_verdict(rows, {'/Game/MT/Grux/SK': {'strap_config_state': good,
                                                               'strap_config_state_last': good}})
    assert ok and len(lines) == 1 and 'as asked' in lines[0]
    ok, lines = mv.falloff_verdict(rows, {'/Game/MT/Grux/SK': {}})
    assert not ok and 'no readback' in lines[0]
    # refreshed back to the authored [0, 1] by the end of the render
    back = {'k': 78, 'solver': {'cloths': [dict(good['solver']['cloths'][0], anim_drive_stiffness=[0.0, 1.0])]}}
    ok, lines = mv.falloff_verdict(rows, {'/Game/MT/Grux/SK': {'strap_config_state': good,
                                                               'strap_config_state_last': back}})
    assert not ok and lines[-1].endswith('[last frame k=78]')
    # nothing asked, but a map left painted under the authored range: fails on a duplicate render
    rows = [{'short': 'Grux', 'mesh': '/Game/MT/Grux/SK.SK', 'cloth': {'strap_assets': ['S']}}]
    left = {'k': 0, 'solver': {'cloths': [{'asset': 'A', 'anim_drive_stiffness': [0.0, 1.0],
                                           'anim_drive_damping': [0.0, 1.0], 'weight_maps': maps}]}}
    ok, lines = mv.falloff_verdict(rows, {'/Game/MT/Grux/SK': {'strap_config_state': left,
                                                               'strap_config_state_last': left}})
    assert not ok and 'no falloff asked' in lines[0]
    # a body with no duplicate and nothing asked is not checked
    assert mv.falloff_verdict([{'short': 'Aurora', 'mesh': '/Game/A/SK.SK', 'cloth': {}}], {}) == (True, [])


def test_the_cloth_ride_is_off_by_default_and_a_run_override_adds_it_with_the_collision_bodies():
    dressed = {'stock': {'clothing_assets': ['/Game/X']}}
    hero = {'cloth_collision_asset': '/Game/PA'}
    assert 'ride' not in mv.cloth_spec(dressed, hero, True)
    on = mv.cloth_spec(dressed, hero, True, None, None, 'all')
    assert on['ride'] == {'assets': ['*'], 'bodies': '/Game/PA'}
    # the bodies are the reference whether or not they are a collision source this run
    off_source = mv.cloth_spec(dressed, hero, True, None, {'source': False}, 'A')
    assert off_source['collision_asset'] is None and off_source['ride'] == {'assets': ['A'], 'bodies': '/Game/PA'}
    prof = dict(dressed, secondary={'cloth_ride': {'assets': {'A': True}}})
    assert mv.cloth_spec(prof, hero, True)['ride']['assets'] == ['A']
    assert 'ride' not in mv.cloth_spec(prof, hero, True, None, None, 'none')
    assert mv.ride_lines('G', on)[0].startswith('CLOTH_RIDE G: *')


def _ride_applied(steps0, steps, applied=None, **kw):
    st = dict({'solver_same': True, 'steps': steps, 'applied': steps if applied is None else applied,
               'skipped_lod': 0, 'skipped_mismatch': 0}, **kw)
    return {'ride': {'A': {'ok': True, 'particles': 10}},
            'ride_status_first': {'assets': {'A': {'steps': steps0}}}, 'ride_status': {'assets': {'A': st}}}


def test_a_ride_counts_as_run_only_when_its_callback_applied_every_step_through_the_render():
    cloth = {'ride': {'assets': ['A'], 'bodies': '/Game/PA'}}
    assert mv.ride_ok({}, {}) is True                                    # no ride asked
    assert mv.ride_ok({}, cloth) is False                                # asked, never set
    assert mv.ride_ok(_ride_applied(10, 120), cloth, frames=100) is True
    assert mv.ride_ok(_ride_applied(10, 50), cloth, frames=100) is False   # stopped part way
    assert mv.ride_ok(_ride_applied(10, 120, applied=119), cloth, frames=100) is False
    assert mv.ride_ok(_ride_applied(10, 120, skipped_lod=1), cloth, frames=100) is False
    assert mv.ride_ok(_ride_applied(10, 120, solver_same=False), cloth, frames=100) is False
    lines = mv.ride_lines('G', cloth, _ride_applied(10, 120, max_push_cm=3.21))
    assert len(lines) == 2 and 'max push 3.21 cm' in lines[1]
    # an asked asset the driver never set fails, though the one it set ran
    two = {'ride': {'assets': ['A', 'B'], 'bodies': '/Game/PA'}}
    assert mv.ride_ok(_ride_applied(10, 120), two, frames=100) is False


LIMIT = {'speed_cm_s': 90.0, 'accel_cm_s2': 1350.0, 'floor_cm': 0.5, 'anticipate': True}


def _limit(on=True, limited=110, restarts=1, peak_in=0.3, **kw):
    return dict({'on': on, 'speed_cm_s': 90.0, 'accel_cm_s2': 1350.0, 'floor_cm': 0.5, 'anticipate': True,
                 'limited_steps': limited, 'restarts': restarts, 'peak_held_in_cm': peak_in, 'peak_lag_cm': 4.0,
                 'peak_floor_push_cm': 1.2, 'peak_held_accel_cm_s2': 1800.0, 'peak_held_step_cm': 2.9}, **kw)


def test_the_held_limit_is_off_by_default_a_run_sets_or_clears_it_and_it_needs_a_ride():
    dressed = {'stock': {'clothing_assets': ['/Game/X']}}
    hero = {'cloth_collision_asset': '/Game/PA'}
    assert 'held_limit' not in mv.cloth_spec(dressed, hero, True, None, None, 'all')['ride']
    on = mv.cloth_spec(dressed, hero, True, None, None, 'all', json.dumps(LIMIT))
    assert on['ride']['held_limit'] == LIMIT
    prof = dict(dressed, secondary={'cloth_ride': {'assets': {'A': True}, 'held_limit': LIMIT}})
    assert mv.cloth_spec(prof, hero, True)['ride']['held_limit'] == LIMIT
    assert 'held_limit' not in mv.cloth_spec(prof, hero, True, None, None, None, 'none')['ride']
    with pytest.raises(ValueError, match='no clothing asset rides'):
        mv.cloth_spec(dressed, hero, True, None, None, None, json.dumps(LIMIT))
    for bad in ('{"speed_cm_s": 90}', 'fast', json.dumps(dict(LIMIT, floor_cm=-1)), json.dumps(dict(LIMIT, speed_cm_s=0)),
                json.dumps(dict(LIMIT, anticipate=1))):
        with pytest.raises(ValueError):
            mv.cloth_spec(dressed, hero, True, None, None, 'all', bad)


def test_riding_the_held_rows_only_is_asked_per_run_read_back_and_needs_a_ride():
    dressed = {'stock': {'clothing_assets': ['/Game/X']}}
    hero = {'cloth_collision_asset': '/Game/PA'}
    assert 'push_free' not in mv.cloth_spec(dressed, hero, True, None, None, 'all')['ride']
    assert 'push_free' not in mv.cloth_spec(dressed, hero, True, None, None, 'all', None, 'on')['ride']
    held = mv.cloth_spec(dressed, hero, True, None, None, 'all', None, 'off')
    assert held['ride']['push_free'] is False
    with pytest.raises(ValueError, match='no clothing asset rides'):
        mv.cloth_spec(dressed, hero, True, None, None, None, None, 'off')
    only = {'ride': {'assets': ['A'], 'bodies': '/Game/PA', 'push_free': False}}
    plain = {'ride': {'assets': ['A'], 'bodies': '/Game/PA'}}
    good = _ride_applied(10, 120, push_free=False, peak_turn_deg=20.0, peak_push_change_cm=4.0, flips=0)
    assert mv.ride_ok(good, only, frames=100) is True
    assert mv.ride_ok(_ride_applied(10, 120, push_free=True), only, frames=100) is False      # not in force
    assert mv.ride_ok(_ride_applied(10, 120), only, frames=100) is False                      # an old binary
    assert mv.ride_ok(good, plain, frames=100) is False                  # held only with the default asked
    assert mv.ride_ok(_ride_applied(10, 120), plain, frames=100) is True  # a binary from before it: default passes
    assert mv.ride_ok(_ride_applied(10, 120, push_free=True), plain, frames=100) is True
    lines = mv.ride_lines('G', only, good)
    assert 'free targets pushed: asked False, in force False' in lines[2] and not lines[2].endswith('FAIL')


def test_the_held_limit_counts_as_run_only_in_force_as_asked_every_step_and_within_its_floor():
    cloth = {'ride': {'assets': ['A'], 'bodies': '/Game/PA', 'held_limit': LIMIT}}

    def run(first=None, **kw):
        a = _ride_applied(10, 120, limit=_limit(**kw), zero_steps=0)
        a['ride_status_first']['assets']['A'].update(first or {'limit': _limit(limited=0, restarts=1)})
        return a
    assert mv.ride_ok(run(), cloth, frames=100) is True
    assert mv.ride_ok(run(on=False), cloth, frames=100) is False                      # not in force
    assert mv.ride_ok(run(floor_cm=1.0), cloth, frames=100) is False                  # not as asked
    assert mv.ride_ok(run(anticipate=False), cloth, frames=100) is False
    assert mv.ride_ok(run(peak_in=0.6), cloth, frames=100) is False                   # past the floor
    assert mv.ride_ok(run(peak_in=float('nan')), cloth, frames=100) is False
    assert mv.ride_ok(run(limited=50, restarts=1), cloth, frames=100) is False        # stopped limiting
    no_readback = _ride_applied(10, 120)
    assert mv.ride_ok(no_readback, cloth, frames=100) is False                        # a binary without it
    # a limit found on with none asked fails too
    plain = {'ride': {'assets': ['A'], 'bodies': '/Game/PA'}}
    assert mv.ride_ok(run(), plain, frames=100) is False
    lines = mv.ride_lines('G', cloth, run())
    assert 'held limit' in lines[2] and '0.3 cm past the allowance' in lines[2] and not lines[2].endswith('FAIL')
    assert mv.ride_lines('G', cloth, run(peak_in=0.9))[2].endswith('FAIL')


# --- the cloth collision path: the bodies as a source, or as each clothing asset's own physics asset ---
DUP = '/Game/MT/Grux/SK_MT_Grux_StrapCloth'
BODIES = '/Game/MT/Grux/PA_MT_Grux_ClothCollision'


def _readback(pa_by_asset):
    return {'ok': True, 'assets': [{'name': n, 'physics_asset': p and p + '.' + p.rsplit('/', 1)[1], 'bodies': 5,
                                    'mapped_bodies': 5, 'shapes': 5, 'mapped_shapes': 5}
                                   for n, p in sorted(pa_by_asset.items())]}


def test_the_review_plans_the_path_from_the_readback_and_restores_what_it_changes():
    built = _readback({'Grux_APEX': BODIES, 'MT_Strap_a': BODIES})
    before = {'Grux_APEX': '/Game/Licensed/Grux_Extents', 'MT_Strap_a': None}
    cloth = {'collision_asset': BODIES}
    # the default profile on the built duplicate: the source, each asset back to its pre-build physics asset
    plan, changes, restore = mv.collision_plan({}, cloth, built, DUP, BODIES, before)
    assert plan['path'] == 'source' and plan['add_source']
    assert changes == {'Grux_APEX': '/Game/Licensed/Grux_Extents', 'MT_Strap_a': None}
    assert restore == {'Grux_APEX': BODIES, 'MT_Strap_a': BODIES}
    # the profile names every asset: nothing to change, no source
    prof = {'secondary': {'cloth_collision': {'assets': {'Grux_APEX': True, 'MT_Strap_a': True}}}}
    plan, changes, restore = mv.collision_plan(prof, cloth, built, DUP, BODIES, before)
    assert plan['path'] == 'asset' and not plan['add_source'] and changes == {} and restore == {}
    # the run forces the source for an A/B against the profile
    assert mv.collision_plan(prof, cloth, built, DUP, BODIES, before, 'source')[0]['path'] == 'source'
    # a licensed body: the source, nothing changed
    lic = _readback({'Grux_APEX': None})
    plan, changes, _ = mv.collision_plan(prof, cloth, lic, '/Game/Licensed/Grux', BODIES, None, 'asset')
    assert plan['path'] == 'source' and changes == {}
    assert mv.CLOTH_COLLISION_PATHS == __import__('dyn_behaviours').OWN_PATHS


class _Ops:
    def __init__(self, replies):
        self.calls, self.replies = [], list(replies)

    def py(self, code, timeout=None):
        self.calls.append(code)
        return self.replies.pop(0)


def test_the_run_sets_one_call_per_target_and_retries_the_restore_while_play_ends():
    ops = _Ops([{'ok': True}, {'ok': True}])
    mv.set_physics_assets(ops, DUP, {'A': BODIES, 'B': None, 'C': BODIES})
    assert len(ops.calls) == 2 and "['B'], None, False" in ops.calls[0]
    assert "['A', 'C'], unreal.load_asset('%s'), False" % BODIES in ops.calls[1]
    with pytest.raises(SystemExit):
        mv.set_physics_assets(_Ops([{'ok': False, 'error': 'refused: x is not a project-owned mesh'}]), DUP, {'A': None})
    ops = _Ops([{'ok': False, 'error': 'refused: a play session is running'}, {'ok': True}])
    mv.restore_physics_assets(ops, [{'mesh': DUP, 'short': 'Grux', 'collision_restore': {'A': BODIES}}], wait_s=0)
    assert len(ops.calls) == 2
    mv.restore_physics_assets(_Ops([]), [{'mesh': DUP, 'short': 'Grux'}], wait_s=0)      # nothing changed: no call
    # one mesh that cannot be put back does not leave the next one changed: every mesh is tried, then it raises
    ops = _Ops([{'ok': False, 'error': 'boom'}, {'ok': True}])
    with pytest.raises(SystemExit):
        mv.restore_physics_assets(ops, [{'mesh': DUP, 'short': 'A', 'collision_restore': {'A': None}},
                                        {'mesh': DUP, 'short': 'B', 'collision_restore': {'B': None}}], wait_s=0)
    assert len(ops.calls) == 2


def test_a_render_counts_only_when_the_driver_took_the_planned_path():
    plan = {'path': 'asset', 'add_source': False}
    cloth = {'collision_asset': BODIES, 'collision': plan}
    assert mv.collision_ok({}, {}) is True and mv.collision_ok({}, {'collision_asset': BODIES}) is True
    assert mv.collision_ok({'cloth_collision': {'path': 'asset', 'source_added': False}}, cloth) is True
    assert mv.collision_ok({'cloth_collision': {'path': 'asset', 'source_added': True}}, cloth) is False
    assert mv.collision_ok({}, cloth) is False
    mixed = {'collision_asset': BODIES, 'collision': {'path': 'mixed', 'add_source': True}}
    assert mv.collision_ok({'cloth_collision': {'path': 'mixed', 'source_added': True}}, mixed) is True


def _run_editor_script(script, rec):
    """record_script as the editor runs it: `unreal` holding the record, the last line its value."""
    import types
    lines = script.rstrip('\n').split('\n')
    ns = {'unreal': types.SimpleNamespace(_MT_REVIEW_DYN_REC=rec)}
    exec('\n'.join(lines[:-1]), ns)
    return eval(lines[-1], ns)


def test_the_record_comes_through_a_file_unchanged_and_the_file_is_removed(tmp_path):
    rec = {'/Game/MT/Phase/SK_MT_Phase_HairCloth': [
        {'k': 0, 'tm': {'head': [1.0, 2.5, 3.0, 0.0, 0.0, 0.0, 1.0]},
         'cloth_state': {'assets': [{'name': 'MT_Hair', 'xyz': [0.123, -4.5, 6.0], 'sim_xyz': [0.1, -4.4, 6.1],
                                     'max_distance': [8.0]}]}},
        {'k': 1, 'tm': {}, 'curves': {'MT_DynRigTick': 1.0}}], '/Game/Other': []}
    path = str(tmp_path / '_dyn_record.json').replace('\\', '/')
    shape = _run_editor_script(mv.record_script(path), rec)
    assert shape == {'/Game/MT/Phase/SK_MT_Phase_HairCloth': 2, '/Game/Other': 0}
    assert mv.load_record(path, shape) == rec
    assert not (tmp_path / '_dyn_record.json').exists()
    assert _run_editor_script(mv.record_script(path), None) == {}


def test_a_record_file_that_is_not_the_one_described_is_refused(tmp_path):
    path = str(tmp_path / '_dyn_record.json').replace('\\', '/')
    _run_editor_script(mv.record_script(path), {'m': [{'k': 0}]})
    with pytest.raises(RuntimeError, match='holds'):
        mv.load_record(path, {'m': 2})
    with pytest.raises(RuntimeError, match='did not write'):
        mv.load_record(path, 'Traceback ...')


def test_a_flap_on_one_leg_is_observed_against_the_other_leg_it_does_not_collide_with():
    """A boot pull on the left calf does not collide with the right leg (collider_autofit.opposite_limb_owners), so the
    review watches it there: how deep and how long its tip is inside the right thigh, and how far it flips from the
    bake-only pose. A frame whose shape owner the record lacks is skipped, not clear; a trunk part is not listed."""
    I = [0.0, 0.0, 0.0, 1.0]
    roles = {'thigh_l': 'thigh_l', 'calf_l': 'calf_l', 'thigh_r': 'thigh_r', 'calf_r': 'calf_r'}
    thigh_r = {'name': 'thigh_r', 'owner': 'thigh_r', 'type': 'capsule', 'role': 'body',
               'local': {'translation': [0, 0, -20], 'rotation_xyzw': I, 'length_cm': 40.0, 'radius_cm': 10.0}}
    profile = {'roles': roles,
               'secondary': {'parts': [{'root': 'zip', 'bones': ['zip'], 'kind': 'flap', 'parent': 'calf_l'},
                                       {'root': 'pend', 'bones': ['pend'], 'kind': 'flap', 'parent': 'spine_02'}]},
               'colliders': {'body_shapes': [thigh_r], 'shapes': [],
                             'chains': {r: {'kind': 'flap', 'particle_radius_cm': 1.0, 'collides_with': ['x'],
                                            'tails': [{'bone': r, 'local': [0, 0, -3]}]} for r in ('zip', 'pend')}}}
    xs = [10, -5, -8, 10, -5, -5]                                  # the pull's x per frame; the right thigh at x = -10
    flip = [math.sin(math.pi / 4), 0.0, 0.0, math.cos(math.pi / 4)]    # 90 deg about X: the tail points along +Y

    def take(rot_at=None):
        out = []
        for k, x in enumerate(xs):
            tm = {'zip': [x, 0, 75] + (flip if k == rot_at else I), 'pend': [0, 20, 130] + I}
            if k != 5:
                tm['thigh_r'] = [-10, 0, 95] + I                    # frame 5: the record lacks the thigh
            out.append({'k': k, 'tm': tm})
        return out

    got = mv.opposite_limb_report(take(), take(rot_at=2), profile)
    assert sorted(got) == ['zip']                                          # the trunk's part has no opposite limb
    z = got['zip']
    assert z['shapes'] == ['thigh_r'] and z['observed_only']
    assert z['inside_frames'] == [1, 2, 4] and z['frames_inside'] == 3 and z['longest_inside_frames'] == 2
    assert z['max_depth_cm'] == pytest.approx(9.0) and z['worst_frame'] == 2 and z['worst_shape'] == 'thigh_r'
    assert z['max_flip_deg'] == pytest.approx(90.0) and z['max_flip_frame'] == 2
    assert z['max_flip_inside_deg'] == pytest.approx(90.0)
    assert z['checks_skipped'] == 1
    alone = mv.opposite_limb_report(take(), None, profile)['zip']          # no bake-only run: no flip, not 0
    assert alone['max_flip_deg'] is None and alone['max_flip_inside_deg'] is None and alone['frames_inside'] == 3
