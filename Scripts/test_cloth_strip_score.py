"""cloth_strip_score: wire, shake and own-accord numbers of a hanging strip (synthetic strips; no capture)."""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cloth_strip_score as cs  # noqa: E402

FPS = 30.0
IDENT = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]


def _rest(rows=21, across=3, length=100.0):
    """A vertical strip hanging from z = 0: rows of `across` particles 1 cm apart, the top row held."""
    pts, md = [], []
    for r in range(rows):
        for a in range(across):
            pts.append([float(a), 0.0, -length * r / (rows - 1)])
            md.append(0.0 if r == 0 else 50.0)
    return np.array(pts), np.array(md), rows, across


def _pose(rest, rows, across, angles):
    """The strip bent: row r turned by angles[r] about the y axis, rows chained (each segment from the one above), each
    row turned with it (a row stays across the strip)."""
    out = np.array(rest, float)
    seg = 100.0 / (rows - 1)
    p = np.zeros(3)
    for r in range(rows):
        a = angles[r] if r else angles[0]
        if r:
            p = p + seg * np.array([math.sin(a), 0.0, -math.cos(a)])
        for k in range(across):
            out[r * across + k] = p + float(k) * np.array([math.cos(a), 0.0, math.sin(a)])
    return out


def _take(fn, T=90):
    rest, md, rows, across = _rest()
    sim = np.array([_pose(rest, rows, across, fn(t, rows)) for t in range(T)])
    return rest, md, sim


def _score(sim, skin=None, md=None):
    rest, md0, _r, _a = _rest()
    md = md0 if md is None else md
    skin = np.repeat(rest[None], len(sim), 0) if skin is None else skin
    return cs.score_strip(list(range(len(sim))), sim, skin, md, np.repeat([IDENT], len(sim), 0),
                          parent_tm=np.repeat([IDENT], len(sim), 0))


def test_a_rod_swinging_about_its_top_reads_straight_in_phase_and_smooth():
    rod = lambda t, rows: [0.5 * math.sin(2 * math.pi * t / 30.0)] * rows      # 1 Hz, one angle for every row
    _rest_, md, sim = _take(rod)
    r = _score(sim)
    assert r['straight_p50'] > 0.999 and r['kink_sd_deg'] < 1.0
    assert r['lag_frames'] == 0 and r['lag_corr'] > 0.99
    assert r['tip_hf_cm'] < 0.5 and r['tip_flips_s'] < 2.5
    assert r['swing_cm'] > 50 and r['frame_bone_hf_cm'] == 0.0


def test_a_strip_carrying_a_wave_down_its_length_curls_and_its_tip_lags():
    # each row turns as the one above did `delay` frames before: a wave travelling down the strip
    delay = 10
    wave = lambda t, rows: [0.6 * math.sin(2 * math.pi * (t - delay * r / (rows - 1)) / 30.0) for r in range(rows)]
    rod = lambda t, rows: [0.6 * math.sin(2 * math.pi * t / 30.0)] * rows
    r, wire = _score(_take(wave)[2]), _score(_take(rod)[2])
    assert r['straight_p50'] < wire['straight_p50'] - 0.02 and r['kink_sd_deg'] > 5.0 > wire['kink_sd_deg']
    assert r['lag_frames'] >= 3 and wire['lag_frames'] == 0


def test_a_shake_above_6_hz_reads_as_jitter():
    smooth = lambda t, rows: [0.4 * math.sin(2 * math.pi * t / 30.0)] * rows
    shaky = lambda t, rows: [0.4 * math.sin(2 * math.pi * t / 30.0) + 0.03 * math.sin(2 * math.pi * 10.0 * t / 30.0)
                             * r / (rows - 1) for r in range(rows)]
    a, b = _score(_take(smooth)[2]), _score(_take(shaky)[2])
    assert a['tip_hf_cm'] < 0.05 and b['tip_hf_cm'] > 0.7
    assert b['tip_flips_s'] > 6.0 > a['tip_flips_s']
    assert b['worst_shake'] and all(isinstance(k, int) for k, _v in b['worst_shake'])


def test_a_large_slow_swing_leaks_next_to_nothing_above_6_hz_whatever_the_take_length():
    for n in (79, 90, 111):
        for f in (0.7, 1.0, 1.3):
            x = np.array([[50.0 * math.sin(2 * math.pi * f * k / 30.0 + 0.4), 20.0 * math.cos(2 * math.pi * f * k / 30.0),
                           0.3 * k] for k in range(n)])
            assert cs.hf_cm(x) < 0.1, (n, f, cs.hf_cm(x))      # under 0.2 % of a 50 cm swing
    shake = np.array([[math.sin(2 * math.pi * 9.0 * k / 30.0), 0.0, 0.0] for k in range(90)])
    assert abs(cs.hf_cm(shake) - math.sqrt(0.5)) < 0.05


def test_own_is_zero_when_the_strip_moves_only_with_its_target_and_one_when_alone():
    rest, md, rows, across = _rest()
    move = np.array([[10.0 * math.sin(t / 5.0), 0.0, 0.0] for t in range(60)])
    skin = rest[None] + move[:, None]
    assert _score(skin, skin)['own'] < 1e-9
    v_sim = np.array([[0.0, math.cos(t / 3.0), 0.0] for t in range(60)])
    assert abs(cs.own_share(v_sim, cs.central(move)) - 1.0) < 1e-9


def test_bins_run_from_the_held_end_to_the_tip_whichever_way_the_axis_points():
    rest, md, rows, across = _rest()
    bins, held, s = cs.bins_along(rest, md, 4)
    assert len(held) == across and len(bins) == 4
    assert rest[bins[0]][:, 2].mean() > rest[bins[-1]][:, 2].mean()
    flipped = rest * [1, 1, -1]                    # held row now the lowest: still the top of the bins
    bins2, _h, _s = cs.bins_along(flipped, md, 4)
    assert flipped[bins2[0]][:, 2].mean() < flipped[bins2[-1]][:, 2].mean()


def test_the_frame_bones_shake_on_its_parent_is_read():
    T = 60
    par = np.repeat([IDENT], T, 0)
    q = [[0.0, 0.0, math.sin(0.02 * math.sin(2 * math.pi * 10 * t / 30.0) / 2),
          math.cos(0.02 * math.sin(2 * math.pi * 10 * t / 30.0) / 2)] for t in range(T)]
    fb = np.array([[0.3 * math.sin(2 * math.pi * 10 * t / 30.0), 0.0, 0.0] + q[t] for t in range(T)])
    cm, deg = cs.frame_bone_jitter(fb, par)
    assert cm > 0.1 and deg > 0.3


def _bent(rows=21, at=10, angle=0.6):
    """A strip authored with one bend: straight down to row `at`, then turned by `angle` rad."""
    rest, md, rows, across = _rest(rows)
    return _pose(rest, rows, across, [0.0 if r < at else angle for r in range(rows)]), md


def test_a_strip_that_keeps_its_authored_bend_reads_as_retained_and_a_free_chain_lets_it_go():
    bent, md = _bent()
    T = 40
    skin = np.repeat(bent[None], T, 0)
    frame = np.repeat([IDENT], T, 0)
    r = cs.score_strip(list(range(T)), skin, skin, md, frame)
    assert r['rest_corr'] > 0.99 and abs(r['bend_x_rest'] - 1.0) < 0.01
    assert abs(r['arc_x_rest'] - 1.0) < 0.01
    # hung from its top under gravity, the same chain straightens: its bend falls well under the authored one
    assert r['free_bend_x'] < 0.5
    assert 'curve:' in '\n'.join(cs.lines('x', {'MT_Strap_x': r}))


def test_a_crinkled_lower_half_reads_above_its_rest_and_its_free_chain():
    bent, md = _bent()
    rest, _md, rows, across = _rest()
    zig = _pose(rest, rows, across, [0.0 if r < 10 else (0.6 + (0.35 if r % 2 else -0.35)) for r in range(rows)])
    T = 30
    r = cs.score_strip(list(range(T)), np.repeat(zig[None], T, 0), np.repeat(bent[None], T, 0), md,
                       np.repeat([IDENT], T, 0))
    assert r['bend_x_rest'] > 1.5
    assert r['crinkle'] > 3 * max(r['crinkle_rest'], 1.0) and r['crinkle'] > 3 * r['free_crinkle']


def test_the_free_chain_keeps_its_segment_lengths_and_hangs_straight_from_a_still_frame():
    R = np.array([[0.0, 0.0, -5.0 * k] for k in range(12)]) + [[0.3 * (k % 2), 0.0, 0.0] for k in range(12)]
    C = cs.free_chain(R, np.repeat([IDENT], 20, 0))
    L = np.linalg.norm(np.diff(R, axis=0), axis=1)
    got = np.linalg.norm(np.diff(C[-1], axis=0), axis=1)
    assert np.abs(got - L).max() < 0.05 * L.max()
    assert cs.turning_deg(C[-1:])[0][2:].max() < 2.0          # below the carried top it hangs straight down


def test_curve_numbers_can_be_left_out():
    bent, md = _bent()
    skin = np.repeat(bent[None], 10, 0)
    r = cs.score_strip(list(range(10)), skin, skin, md, np.repeat([IDENT], 10, 0), free_ref=None)
    assert 'rest_corr' not in r and 'straight_p50' in r
    r = cs.score_strip(list(range(10)), skin, skin, md, np.repeat([IDENT], 10, 0), free_ref=False)
    assert 'rest_corr' in r and 'free_bend_x' not in r


def _arc_strip(kind, rows=45, step=2.25, radius=60.0, width=3.5, bend=0.0, ring=8):
    """One strap two ways, on an arc in the xz plane (radius, hanging from the origin, curving in the plane of its
    width): kind 'ribbon' = two particles a row across the width, stored row by row; 'tube' = rings of `ring`
    particles round a 3.5 x 1.3 section, stored ring by ring. bend: extra turning (rad) added per row below row 25.
    Returns (points, max distances: the top two rows held)."""
    pts, md = [], []
    p, ang = np.zeros(3), 0.0
    for r in range(rows):
        if r:
            ang += step / radius + (bend if r > 25 else 0.0)
            p = p + step * np.array([math.sin(ang), 0.0, -math.cos(ang)])
        t = np.array([math.sin(ang), 0.0, -math.cos(ang)])
        n = np.array([math.cos(ang), 0.0, math.sin(ang)])             # in the plane: the width
        y = np.array([0.0, 1.0, 0.0])                                 # out of the plane: the thickness
        if kind == 'ribbon':
            offs = [-0.5 * width * n, 0.5 * width * n]
        else:
            offs = [0.5 * width * math.cos(2 * math.pi * j / ring) * n + 0.65 * math.sin(2 * math.pi * j / ring) * y
                    for j in range(ring)]
        for o in offs:
            pts.append(p + o)
            md.append(0.0 if r < 2 else 100.0)
        assert abs(float(t @ n)) < 1e-9
    return np.array(pts), np.array(md)


def test_a_ribbon_curving_in_the_plane_of_its_width_is_binned_in_whole_rows():
    # rows not square to the strip's overall axis: binning single particles by that axis split them, a bin then held
    # one edge of a row and not the other and its mean sat up to half a width off the strip
    pts, md = _arc_strip('ribbon')
    rows, held = cs.strip_rows(pts, md)
    assert len(rows) == 45 and all(len(r) == 2 for r in rows) and sorted(held) == [0, 1, 2, 3]
    bins, _held, _s = cs.bins_along(pts, md, cs.CURVE_BINS)
    assert all(len(b) % 2 == 0 for b in bins)
    T = 12
    still = np.repeat(pts[None], T, 0)
    r = cs.score_strip(list(range(T)), still, still, md, np.repeat([IDENT], T, 0))
    # the arc's own turning: 10 / 60 rad per 10 cm = 9.5 deg, read on the rest and on the still frames alike
    assert abs(r['crinkle_rest'] - math.degrees(10.0 / 60.0)) < 1.5 and abs(r['crinkle'] - r['crinkle_rest']) < 1e-6
    assert abs(r['tail_crinkle_rest'] - math.degrees(10.0 / 60.0)) < 1.0
    assert r['tail_shape_cm'] < 1e-6 and abs(r['tail_bend_x'] - 1.0) < 1e-6 and r['tail_hook'] == 0


def test_a_tube_reads_its_rings_as_rows_and_scores_like_its_ribbon():
    tube, tmd = _arc_strip('tube')
    assert cs.index_rows(tube) is None                     # stored ring by ring: not mistaken for ribbon rows
    rows, _held = cs.strip_rows(tube, tmd)
    assert len(rows) == 45 and all(len(r) == 8 for r in rows)
    rib, rmd = _arc_strip('ribbon')
    T = 10
    out = {}
    for kind, (rest, md) in (('tube', (tube, tmd)), ('ribbon', (rib, rmd))):
        bent = _arc_strip(kind, bend=0.05)[0]
        sim = np.array([rest if t < T // 2 else bent for t in range(T)])
        out[kind] = cs.score_strip(list(range(T)), sim, np.repeat(rest[None], T, 0), md, np.repeat([IDENT], T, 0))
    for k in ('tail_shape_cm', 'tail_bend_x', 'tail_crinkle', 'tail_crinkle_rest', 'bend_x_rest', 'crinkle'):
        assert abs(out['tube'][k] - out['ribbon'][k]) < 0.02 * max(1.0, abs(out['ribbon'][k])), k
    assert out['ribbon']['tail_shape_cm'] > 1.0                    # the bent half of the take left its rest shape


def test_a_curled_tip_is_counted():
    rest, md, rows, across = _rest(rows=41)
    hook = _pose(rest, rows, across, [0.0 if r < 36 else math.pi * (r - 35) / 5.0 for r in range(rows)])
    T = 6
    r = cs.score_strip(list(range(T)), np.array([rest, rest, rest, hook, hook, hook]), np.repeat(rest[None], T, 0),
                       md, np.repeat([IDENT], T, 0))
    assert r['tail_hook'] == 3 and 'tail:' in '\n'.join(cs.lines('x', {'MT_Strap_x': r}))


def _sway(T=120, amp=3.0, turn_deg=0.0, seed=0):
    """Frame-bone transforms (T, 7) of a body jostled sideways (x, rms about amp cm) and turned about z (rms about
    turn_deg): a seeded random walk of quick moves, broadband like a body's footfalls and sway (a pure tone could sit
    on one of a hanging chain's own modes and read as a resonance instead)."""
    rng = np.random.default_rng(seed)
    k = np.ones(3) / 3.0
    x = np.convolve(rng.normal(size=T + 2), k, 'valid')[:T]
    a = np.convolve(rng.normal(size=T + 2), k, 'valid')[:T]
    x, a = amp * x / x.std(), math.radians(turn_deg) * a / max(a.std(), 1e-9)
    return np.array([[x[t], 0.0, 0.0, 0.0, 0.0, math.sin(a[t] / 2), math.cos(a[t] / 2)] for t in range(T)])


def test_a_tip_carried_rigidly_with_the_body_follows_it_and_a_still_tip_does_not():
    body = np.array([[3.0 * math.sin(2 * math.pi * 2.5 * t / FPS), 0.0, -90.0] for t in range(120)])
    r = cs.follow_numbers(body, body)
    assert abs(r['follow'] - 1.0) < 1e-6 and r['follow_c'] > 0.999 and r['follow_lag'] == 0 and r['own_cm'] < 1e-6
    still = np.repeat([[0.0, 0.0, -90.0]], 120, 0)
    r = cs.follow_numbers(still, body)
    assert r['follow'] != r['follow'] or abs(r['follow']) < 1e-6          # nan: a still tip has no quick motion
    half = body * [0.5, 1.0, 1.0]
    assert abs(cs.follow_numbers(half, body)['follow'] - 0.5) < 1e-6
    # a slow swing of its own (under FOLLOW_HZ) is not read as following
    slow = body + np.array([[20.0 * math.sin(2 * math.pi * 0.8 * t / FPS), 0.0, 0.0] for t in range(120)])
    assert abs(cs.follow_numbers(slow, body)['follow'] - 1.0) < 0.05


def test_the_carry_step_moves_points_with_the_unapplied_share_of_the_bones_motion():
    old = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]
    q = math.radians(10.0)
    new = [8.0, 0.0, 0.0, 0.0, 0.0, math.sin(q / 2), math.cos(q / 2)]
    assert cs.carry_step(old, new, (1.0, 1.0)) is None                  # scales 1: nothing carried
    move, turn = cs.carry_step(old, new, (0.0, 0.0))                     # scales 0: carried whole, as skinned
    p = np.array([[0.0, -90.0, 0.0]])
    np.testing.assert_allclose(move(p), cs.from_frame(new, p), atol=1e-9)
    move, turn = cs.carry_step(old, new, (0.375, 0.375))
    got = move(np.array([[0.0, 0.0, 0.0]]))[0]
    np.testing.assert_allclose(got, [0.625 * 8.0, 0.0, 0.0], atol=1e-9)  # the bone's origin: the translation share
    v = turn(np.array([[1.0, 0.0, 0.0]]))[0]
    assert abs(math.degrees(math.atan2(v[1], v[0])) - 0.625 * 10.0) < 1e-6


def test_a_free_chain_ignores_a_quick_sway_and_a_carried_one_rides_it():
    rest = np.array([[0.0, 0.0, -4.0 * k] for k in range(24)])
    tm = _sway(amp=1.5, turn_deg=2.0)
    body = np.stack([cs.from_frame(tm[t], rest[-2:].mean(0)[None])[0] for t in range(len(tm))])

    def tip(C):
        return np.stack([cs.from_frame(tm[t], C[t, -2:].mean(0)[None])[0] for t in range(len(C))])

    free = cs.follow_numbers(tip(cs.free_chain(rest, tm)), body)['follow']
    carried = cs.follow_numbers(tip(cs.free_chain(rest, tm, scales=(0.375, 0.375))), body)['follow']
    assert abs(free) < 0.2 and carried > 0.5, (free, carried)


def test_score_strip_reads_the_follow_line_and_the_carried_reference_at_the_cloths_scales():
    rest, md, rows, across = _rest()
    tm = _sway(T=60, amp=1.5, turn_deg=2.0)
    sim = np.stack([cs.from_frame(tm[t], rest) for t in range(len(tm))])     # carried rigidly: follows fully
    r = cs.score_strip(list(range(len(tm))), sim, sim, md, tm, scales=(0.375, 0.375))
    assert abs(r['follow'] - 1.0) < 1e-6 and 'free_follow' in r and 'carry_follow' in r
    assert r['carry_follow'] > r['free_follow']
    assert 'follow:' in '\n'.join(cs.lines('x', {'MT_Strap_x': r}))
    r = cs.score_strip(list(range(len(tm))), sim, sim, md, tm, scales=(1.0, 1.0))
    assert 'carry_follow' not in r and 'free_follow' in r


def test_velocity_scales_are_read_from_the_cloth_readback():
    s = [{'cloth_state': {'solver': {'cloths': [
        {'asset': 'A', 'linear_velocity_scale': [0.375, 0.5, 0.375], 'angular_velocity_scale': 0.375},
        {'asset': 'B'}]}}}]
    assert cs.velocity_scales(s, 'A') == (0.375, 0.375)
    assert cs.velocity_scales(s, 'B') is None and cs.velocity_scales(s, 'C') is None


def test_a_take_is_read_up_to_its_first_gap_in_time():
    s = [{'k': k, 't': k / FPS} for k in range(5)] + [{'k': 5, 't': 6 / FPS}, {'k': 6, 't': 7 / FPS}]
    assert [x['k'] for x in cs.contiguous(s)] == [0, 1, 2, 3, 4]
    assert len(cs.contiguous([{'k': 0}, {'k': 1}])) == 2                 # no times: kept as they are


def test_main_prints_the_usage_without_a_capture(capsys):
    assert cs.main([]) == 2
    assert 'wire' in capsys.readouterr().out
