"""The held props' heft (round 26, mocap_retarget.heft_plan in finish_held_props): the critically damped zero-phase
low-pass of a prop's turn, the hand carrying it within the wrist bound, the carry.json heft_hz entry, and the stage
left inert without one."""
import math

import pytest

import acclaim as ac
import mocap_retarget as mr
from test_mocap_finish import ARM, DT, PARENTS, PROPS, ROLES, T, _I3, _rx

FS = 1.0 / DT


def _sine(f_hz, n=600, fs=FS, amp=1.0):
    return [amp * math.sin(2.0 * math.pi * f_hz * i / fs) for i in range(n)]


def _amp(x, f_hz, fs=FS):
    """the amplitude of x's component at f_hz over its middle half (least squares on sin and cos)"""
    idx = range(len(x) // 4, 3 * len(x) // 4)
    s = [math.sin(2.0 * math.pi * f_hz * i / fs) for i in idx]
    c = [math.cos(2.0 * math.pi * f_hz * i / fs) for i in idx]
    ss, cc, sc = sum(v * v for v in s), sum(v * v for v in c), sum(a * b for a, b in zip(s, c))
    ys, yc = sum(x[i] * v for i, v in zip(idx, s)), sum(x[i] * v for i, v in zip(idx, c))
    det = ss * cc - sc * sc
    a, b = (ys * cc - yc * sc) / det, (yc * ss - ys * sc) / det
    return math.hypot(a, b)


@pytest.mark.parametrize('fc', [2.0, 3.0, 6.0])
def test_the_heft_cutoff_is_the_whole_filters_half_power_point(fc):
    assert _amp(mr.heft_lowpass(_sine(fc), fc, FS), fc) == pytest.approx(math.sqrt(0.5), abs=0.005)
    assert _amp(mr.heft_lowpass(_sine(fc / 4.0), fc, FS), fc / 4.0) > 0.95       # the carried swing passes
    assert _amp(mr.heft_lowpass(_sine(3.0 * fc), fc, FS), 3.0 * fc) < 0.15       # the jitter is held back
    # at the review's rate too
    assert _amp(mr.heft_lowpass(_sine(fc, fs=30.0, n=300), fc, 30.0), fc, 30.0) == pytest.approx(
        math.sqrt(0.5), abs=0.005)


def test_the_heft_has_no_overshoot_no_lag_and_keeps_a_ramp():
    step = [0.0] * 100 + [1.0] * 100
    y = mr.heft_lowpass(step, 3.0, FS)
    assert all(-1e-9 <= v <= 1.0 + 1e-9 for v in y)                    # critically damped: never past where it goes
    assert all(b >= a - 1e-12 for a, b in zip(y, y[1:]))
    bump = [math.exp(-0.5 * ((i - 150) / 6.0) ** 2) for i in range(301)]
    z = mr.heft_lowpass(bump, 3.0, FS)
    assert max(range(301), key=lambda i: z[i]) == 150                    # zero phase: the peak stays put
    assert all(abs(z[150 - d] - z[150 + d]) < 1e-9 for d in range(1, 100))
    ramp = [0.5 * i - 7.0 for i in range(200)]
    assert max(abs(a - b) for a, b in zip(mr.heft_lowpass(ramp, 3.0, FS), ramp)) < 1e-4
    assert mr.heft_lowpass([2.0] * 50, 3.0, FS) == pytest.approx([2.0] * 50)
    with pytest.raises(ValueError):
        mr.heft_pole(60.0, FS)


def _wobbly(n=360, slow_hz=0.8, slow_deg=30.0, fast_hz=9.0, fast_deg=4.0):
    """[w, x, y, z] per frame: a slow swing about x with a fast wobble about z on top."""
    out = []
    for i in range(n):
        t = i * DT
        a = mr._q_from_rotvec_deg([slow_deg * math.sin(2 * math.pi * slow_hz * t), 0.0, 0.0])
        b = mr._q_from_rotvec_deg([0.0, 0.0, fast_deg * math.sin(2 * math.pi * fast_hz * t)])
        out.append(mr._qmul(a, b))
    return out


def test_a_tracks_wobble_is_held_back_and_its_swing_kept():
    track = _wobbly()
    low = mr.heft_track(track, 3.0, FS)
    slow = _wobbly(fast_deg=0.0)
    mid = range(60, 300)
    # 4 deg at 9 Hz: 0.14 of it left (four first-order passes, |H| = (1 + (f / fp)^2)^-2, fp = 6.9 Hz)
    assert max(mr._angle_q_deg(low[i], q) for i, q in zip(mid, mr.heft_track(slow, 3.0, FS)[60:300])) < 0.7
    assert max(mr._angle_q_deg(track[i], slow[i]) for i in mid) > 3.9
    # the 0.8 Hz swing itself keeps 0.97 of its 30 deg: the price of a filter that never overshoots
    assert max(mr._angle_q_deg(lo, q) for lo, q in zip(mr.heft_track(slow, 3.0, FS)[60:300], slow[60:300])) < 1.0


def test_the_wrist_bound_blends_back_smoothly_and_never_past_the_cap():
    dev = [5.0] * 50 + [40.0] * 5 + [5.0] * 50
    w = mr.heft_weights(dev, 20.0, DT)
    assert all(wi * d <= 20.0 + 1e-9 for wi, d in zip(w, dev))
    assert w[0] == 1.0 and w[-1] == 1.0 and min(w) == pytest.approx(0.5)
    assert max(abs(a - b) for a, b in zip(w, w[1:])) < 0.2                   # eased, no step
    assert mr.heft_weights([1.0] * 10, 20.0, DT) == [1.0] * 10


def test_the_plan_turns_the_prop_onto_its_hefted_turn_in_the_chest_within_the_cap():
    n = 360
    chest = [mr._q_from_rotvec_deg([0.0, 0.0, 20.0 * math.sin(2 * math.pi * 0.5 * i * DT)]) for i in range(n)]
    rel = _wobbly(n, fast_deg=6.0)
    prop = [mr._qmul(c, r) for c, r in zip(chest, rel)]
    turns, rec = mr.heft_plan(chest, prop, 3.0, FS, 'chest', cap=20.0)
    low = mr.heft_track(rel, 3.0, FS)
    for i in (90, 180, 270):
        got = ac.quat_from_matrix(ac.mat_mul(turns[i], ac.matrix_from_quat(prop[i])))
        assert mr._angle_q_deg(mr._qmul(mr._qconj(chest[i]), got), low[i]) < 1e-6
    assert rec['max_deg'] <= 20.0 + 1e-6 and rec['frames_capped'] == 0
    # a flick the filter would hold back past the cap: held to it
    turns, rec = mr.heft_plan(chest, prop, 3.0, FS, 'chest', cap=2.0)
    assert rec['wanted_max_deg'] > 2.0 and rec['max_deg'] <= 2.0 + 1e-6 and rec['frames_capped'] > 0
    with pytest.raises(ValueError):
        mr.heft_plan(chest, prop, 3.0, FS, 'world')


def jittery_model(n=360, jitter_deg=3.0, jitter_hz=9.0):
    """test_mocap_finish's arms, the right hand swinging at 0.8 Hz with a fast wobble about its swing axis on top."""
    frames = {}
    for f in range(n):
        a = 30.0 * math.sin(2 * math.pi * 0.8 * f * DT) + jitter_deg * math.sin(2 * math.pi * jitter_hz * f * DT)
        loc = {'hand_r': _rx(a), 'hand_l': _rx(20.0 * math.sin(2 * math.pi * 0.8 * f * DT))}
        frames[str(f)] = mr.pose_globals({b: (T[b], loc.get(b, _I3)) for b in PARENTS}, PARENTS, list(PARENTS))
    m = mr.ArmSwing(frames, PARENTS, ROLES, {b: _I3 for b in ARM})
    m.corr = {'l': {}, 'r': {}}
    return m


def _tip_high(frames, side='r', fc=5.0):
    """the rms of the tip's chest-relative motion above fc (cm)"""
    keys = sorted(frames, key=int)
    ends = mr.prop_ends(frames, keys, PROPS[1 if side == 'r' else 0], 'spine_03')['b']
    return mr.highpass_rms(ends[30:-30], fc, FS)


def test_the_heft_quiets_the_tip_keeps_the_grip_and_leaves_the_other_arm_bit_for_bit():
    m = jittery_model()
    before = m.frames_at(1.0, None, m.corr)
    rec = mr.finish_held_props(m, 1.0, PROPS, PARENTS, ROLES, [], PROPS, {}, DT, None, retime=False,
                               heft={'weapon_r': 3.0})
    hf = rec['heft']['r']
    assert rec['applied'] and hf['applied'] and hf['scale'] == 1.0 and set(m.finish) == {'hand_r'}
    assert 'l' not in rec['heft'] and rec['heft_frame'] == 'chest'
    after = m.frames_at(1.0, None, m.corr)
    assert _tip_high(after) < 0.25 * _tip_high(before)
    for k in before:
        # the hand keeps its place, the weapon its grip in the hand; the left arm and the body are the bake's
        assert max(abs(x - y) for x, y in zip(before[k]['hand_r'][0], after[k]['hand_r'][0])) < 1e-9
        hb = ac.mat_vec(ac.transpose(before[k]['hand_r'][1]),
                        [before[k]['weapon_r'][0][i] - before[k]['hand_r'][0][i] for i in range(3)])
        ha = ac.mat_vec(ac.transpose(after[k]['hand_r'][1]),
                        [after[k]['weapon_r'][0][i] - after[k]['hand_r'][0][i] for i in range(3)])
        assert max(abs(x - y) for x, y in zip(hb, ha)) < 1e-9
        for b in before[k]:
            if b not in ('hand_r', 'weapon_r'):
                assert before[k][b] == after[k][b], (k, b)
    assert hf['plan']['max_deg'] <= mr.HEFT_MAX_DEG
    # written and taken back out by the motion check like the rest of the finish
    assert set(m.rotations(1.0, m.corr)) == {b for b in ARM if b.endswith('_r')}
    turns = m.joint_turns(1.0, m.corr)
    k = '180'
    assert mr._rot_angle(ac.matrix_from_quat(turns['hand_r'][k])) == pytest.approx(
        mr._rot_angle(m.finish['hand_r'][k]), abs=1e-6)


def _floor(frames, side='r'):
    c = mr.swing_clearance(frames, PARENTS, ROLES, [], [p for p in PROPS if p['side'] == side])
    return min(v for key, v in c.items() if key[2] == 'floor')


def test_the_heft_composes_with_the_re_time_and_the_floor():
    m = jittery_model()
    before = m.frames_at(1.0, None, m.corr)
    want = _floor(before) + 6.0          # past what the heft's own rounding of the low swing lifts it
    rec = mr.finish_held_props(m, 1.0, PROPS, PARENTS, ROLES, [], PROPS, {}, DT, None, retime=True,
                               floor_clear=want, heft={'weapon_r': 3.0})
    assert rec['heft']['r']['applied'] and 'r' in rec['retime']
    assert rec['floor']['r']['frames_short'] > 0, rec['floor']['r']
    assert rec['floor']['r']['applied'] and rec['floor']['r']['met'], rec['floor']['r']
    after = m.frames_at(1.0, None, m.corr)
    assert _floor(after) >= want - 1e-6                     # the floor lift sits on top of the heft
    assert _tip_high(after) < 0.35 * _tip_high(before)      # and the heft survives it


def test_the_re_time_bound_counts_its_own_turn_not_the_hefts():
    # a dip the re-time takes on a hefted arm whose heft alone turns the hand past RETIME_MAX_DEG somewhere
    frames = {}
    for f in range(300):
        a = 30.0 * (math.sin(2 * math.pi * 0.8 * f * DT) - 0.12 * math.sin(6 * math.pi * 0.8 * f * DT))
        a += 9.0 * math.sin(2 * math.pi * 7.0 * f * DT)
        frames[str(f)] = mr.pose_globals({b: (T[b], {'hand_r': _rx(a)}.get(b, _I3)) for b in PARENTS}, PARENTS,
                                         list(PARENTS))
    m = mr.ArmSwing(frames, PARENTS, ROLES, {b: _I3 for b in ARM})
    m.corr = {'l': {}, 'r': {}}
    rec = mr.finish_held_props(m, 1.0, PROPS, PARENTS, ROLES, [], PROPS, {}, DT, None, retime=True,
                               heft={'weapon_r': 3.0})
    assert rec['heft']['r']['plan']['max_deg'] > mr.RETIME_MAX_DEG
    done = [h for h in rec['retime']['r']['halves'] if h.get('applied')]
    assert done and all(h['max_deg'] <= mr.RETIME_MAX_DEG for h in done)


def test_no_heft_leaves_the_arm_as_it_was():
    m = jittery_model()
    before = m.frames_at(1.0, None, m.corr)
    for heft in (None, {}, {'weapon_x': 3.0}):
        rec = mr.finish_held_props(m, 1.0, PROPS, PARENTS, ROLES, [], PROPS, {}, DT, None, retime=False, heft=heft)
        assert not rec['applied'] and m.finish is None and rec['heft'] == {}
        assert m.frames_at(1.0, None, m.corr) == before


def test_a_heft_that_would_push_the_prop_through_an_obstacle_is_scaled_back_or_left(monkeypatch):
    m = jittery_model()
    calls = []

    def deeper_always(frames, parents, roles, caps, pieces, floor_z=0.0):
        calls.append(1)
        # the second call of each pair (after) reads one cm closer on every key the allowance holds
        return {('weapon_r', 0, 'thigh_r', k): (5.0 if len(calls) % 2 else 4.0) for k in frames}
    monkeypatch.setattr(mr, 'swing_clearance', deeper_always)
    need = {('weapon_r', 0, 'thigh_r', k): 4.5 for k in m.keys}
    rec = mr.finish_held_props(m, 1.0, PROPS, PARENTS, ROLES, [], PROPS, need, DT, None, retime=False,
                               heft={'weapon_r': 3.0})
    hf = rec['heft']['r']
    # deeper on every key: held back on every key, so nothing applies and the arm is the bake's
    assert not hf['applied'] and hf['why'] == 'held back on every key' and m.finish is None
    assert hf['held']['keys'] == len(m.keys)


def test_the_hold_keeps_the_arms_own_turn_on_its_keys_and_eases_back():
    h = mr.heft_hold([100, 101], 300, DT)
    assert h[100] == 0.0 and h[101] == 0.0 and h[0] == 1.0 and h[-1] == 1.0
    assert all(0.0 <= v <= 1.0 for v in h) and max(abs(a - b) for a, b in zip(h, h[1:])) < 0.2
    assert mr.heft_hold([], 10, DT) == [1.0] * 10


def test_a_heft_that_deepens_a_clearance_on_some_keys_is_held_back_there_only(monkeypatch):
    m = jittery_model()
    base = m.frames_at(1.0, None, m.corr)
    near = {str(k) for k in range(150, 156)}

    def clearance(frames, parents, roles, caps, pieces, floor_z=0.0):
        # 5 cm off the thigh, less by how far the weapon turned off the arm's own, on six keys mid-take
        out = {}
        for k, fr in frames.items():
            if k in near:
                turn = ac.mat_mul(fr['weapon_r'][1], ac.transpose(base[k]['weapon_r'][1]))
                out[('weapon_r', 0, 'thigh_r', k)] = 5.0 - mr._rot_angle(turn)
        return out
    monkeypatch.setattr(mr, 'swing_clearance', clearance)
    need = {('weapon_r', 0, 'thigh_r', k): 5.0 - 1e-3 for k in near}
    rec = mr.finish_held_props(m, 1.0, PROPS, PARENTS, ROLES, [], PROPS, need, DT, None, retime=False,
                               heft={'weapon_r': 3.0})
    hf = rec['heft']['r']
    assert hf['applied'] and hf['scale'] == 1.0 and hf['held']['keys'] >= len(near)
    fin = m.finish['hand_r']
    assert all(mr._rot_angle(fin[k]) < 1e-3 for k in near)                  # the arm's own turn there
    assert mr._rot_angle(fin['60']) > 0.3 and mr._rot_angle(fin['260']) > 0.3   # the heft everywhere else


def chest_noise_model(n=360, noise_deg=2.0, noise_hz=25.0, dip=0.0):
    """jittery_model's arms, the chest itself turning fast about its up axis (marker noise the source fix leaves)."""
    frames = {}
    for f in range(n):
        x = 2 * math.pi * 0.8 * f * DT
        a = 30.0 * (math.sin(x) - dip * math.sin(3 * x)) + 3.0 * math.sin(2 * math.pi * 9.0 * f * DT)
        loc = {'hand_r': _rx(a), 'hand_l': _rx(20.0 * math.sin(2 * math.pi * 0.8 * f * DT)),
               'spine_03': ac.axis_rotation('z', noise_deg * math.sin(2 * math.pi * noise_hz * f * DT))}
        frames[str(f)] = mr.pose_globals({b: (T[b], loc.get(b, _I3)) for b in PARENTS}, PARENTS, list(PARENTS))
    m = mr.ArmSwing(frames, PARENTS, ROLES, {b: _I3 for b in ARM})
    m.corr = {'l': {}, 'r': {}}
    return frames, m


def test_a_component_heft_is_read_against_the_steadied_chest_and_applies():
    frames, m = chest_noise_model()
    keys = sorted(frames, key=int)
    raw = mr.source_hand_accel(frames, ROLES, PARENTS, DT, keys)
    rec = mr.finish_held_props(m, 1.0, PROPS, PARENTS, ROLES, [], PROPS, {}, DT, raw, retime=False,
                               heft={'weapon_r': 3.0}, heft_frame='component')
    hf = rec['heft']['r']
    assert hf['applied'] and hf['scale'] == 1.0 and hf['jerk_chest'].startswith('steadied') and 'held' not in hf
    assert mr.heft_steady_sides(rec) == {'r'}
    after = m.frames_at(1.0, None, m.corr)
    row = mr.weapon_jerk(after, frames, [PROPS[1]], ROLES, PARENTS, ROLES, PARENTS, DT, steady={'weapon_r'})
    assert row['passed'] and row['weapons']['weapon_r']['chest'].startswith('steadied')
    # the raw reading of the same arm (the weapon quiet in space reading the chest's noise as its own) fails it
    assert not mr.weapon_jerk(after, frames, [PROPS[1]], ROLES, PARENTS, ROLES, PARENTS, DT)['passed']
    # a chest-frame heft keeps the raw chest
    rec = mr.finish_held_props(m, 1.0, PROPS, PARENTS, ROLES, [], PROPS, {}, DT, raw, retime=False,
                               heft={'weapon_r': 3.0}, heft_frame='chest')
    assert rec['heft']['r']['jerk_chest'] == 'raw' and mr.heft_steady_sides(rec) == set()


def test_under_the_steadied_reading_the_band_is_no_regression_from_the_arm_without_the_heft():
    keys = [str(k) for k in range(5)]
    ah = [0.0] * 5                                       # the band is its floor, 5000
    aw = [9000.0, 9000.0, 4000.0, 9000.0, 9000.0]
    bare = [9000.0, 8700.0, 9000.0, 20000.0, 1000.0]
    over, worst = mr.jerk_over(aw, ah, keys, bare)
    # 0: equal to the arm without it; 1: within the tolerance above it; 2: under the band; 3: better; 4: a regression
    assert over == [4] and worst['frame'] == 4
    assert mr.jerk_over(aw, ah, keys)[0] == [0, 1, 3, 4]          # the absolute band, as every raw reading keeps
    assert mr.jerk_over(aw, ah, keys, [8000.0] * 5)[0] == [0, 1, 3, 4]


def test_the_run_row_reads_the_arm_without_the_heft_off_the_finish_record():
    frames, m = chest_noise_model()
    keys = sorted(frames, key=int)
    raw = mr.source_hand_accel(frames, ROLES, PARENTS, DT, keys)
    rec = mr.finish_held_props(m, 1.0, PROPS, PARENTS, ROLES, [], PROPS, {}, DT, raw, retime=False,
                               heft={'weapon_r': 3.0}, heft_frame='component')
    bare = mr.heft_bare(rec)
    assert set(bare) == {'weapon_r'} and len(bare['weapon_r']) == len(keys)
    # the heft plays in full on every key: nothing is allowed, the band holds absolutely
    assert max(bare['weapon_r']) == 0.0
    after = m.frames_at(1.0, None, m.corr)
    row = mr.weapon_jerk(after, frames, [PROPS[1]], ROLES, PARENTS, ROLES, PARENTS, DT, steady={'weapon_r'},
                         bare=bare)
    assert row['passed'] and row['weapons']['weapon_r']['no_regression']
    # the arm without the heft, read steadied, fails it on the chest's noise
    unhefted = mr.weapon_jerk(frames, frames, [PROPS[1]], ROLES, PARENTS, ROLES, PARENTS, DT, steady={'weapon_r'},
                              bare=bare)
    assert not unhefted['passed']
    short = mr.weapon_jerk(after, frames, [PROPS[1]], ROLES, PARENTS, ROLES, PARENTS, DT, steady={'weapon_r'},
                           bare={'weapon_r': [0.0]})
    assert not short['passed'] and short['problems']


def test_where_the_heft_is_held_back_the_arm_without_it_is_allowed_and_nowhere_else(monkeypatch):
    frames, m = chest_noise_model()
    keys = sorted(frames, key=int)
    raw = mr.source_hand_accel(frames, ROLES, PARENTS, DT, keys)
    near = {str(k) for k in range(150, 156)}
    base = m.frames_at(1.0, None, m.corr)

    def clearance(fr_, parents, roles, caps, pieces, floor_z=0.0):
        out = {}
        for k, fr in fr_.items():
            if k in near:
                turn = ac.mat_mul(fr['weapon_r'][1], ac.transpose(base[k]['weapon_r'][1]))
                out[('weapon_r', 0, 'thigh_r', k)] = 5.0 - mr._rot_angle(turn)
        return out
    monkeypatch.setattr(mr, 'swing_clearance', clearance)
    need = {('weapon_r', 0, 'thigh_r', k): 5.0 - 1e-3 for k in near}
    rec = mr.finish_held_props(m, 1.0, PROPS, PARENTS, ROLES, [], PROPS, need, DT, raw, retime=False,
                               heft={'weapon_r': 3.0}, heft_frame='component')
    hf = rec['heft']['r']
    # held back on the clearance's keys, where the arm without the heft reads far over the steadied band: applied
    assert hf['applied'] and hf['held']['keys'] >= len(near)
    allow = mr.heft_bare(rec)['weapon_r']
    i = keys.index('152')
    bare = mr.piece_accel(frames, keys, 'weapon_r', 'spine_03', DT, mr.JERK_STEADY_HZ)
    j = keys.index('60')
    assert allow[i] == pytest.approx(bare[i], rel=1e-3)                       # held: the arm without it, whole
    assert allow[j] == pytest.approx(bare[j] * (1.0 - hf['scale']), abs=1e-2)  # played: only what it leaves
    after = m.frames_at(1.0, None, m.corr)
    assert mr.weapon_jerk(after, frames, [PROPS[1]], ROLES, PARENTS, ROLES, PARENTS, DT, steady={'weapon_r'},
                          bare=mr.heft_bare(rec))['passed']


def test_a_twitch_where_the_heft_plays_is_caught_whatever_the_arm_without_it_read():
    # the weapon held steady in space with a one-key twitch on a key where the heft plays in full: the arm without the
    # heft reads far over the band there (the chest's noise), but nothing is allowed on a key the heft plays
    frames, m = chest_noise_model()
    keys = sorted(frames, key=int)
    raw = mr.source_hand_accel(frames, ROLES, PARENTS, DT, keys)
    rec = mr.finish_held_props(m, 1.0, PROPS, PARENTS, ROLES, [], PROPS, {}, DT, raw, retime=False,
                               heft={'weapon_r': 3.0}, heft_frame='component')
    after = m.frames_at(1.0, None, m.corr)
    k = '151'
    p, r = after[k]['weapon_r']
    after[k] = dict(after[k], weapon_r=(p, ac.mat_mul(ac.axis_rotation('x', 1.0), r)))
    bare_reading = mr.piece_accel(frames, keys, 'weapon_r', 'spine_03', DT, mr.JERK_STEADY_HZ)
    assert bare_reading[keys.index(k)] > 10000.0
    row = mr.weapon_jerk(after, frames, [PROPS[1]], ROLES, PARENTS, ROLES, PARENTS, DT, steady={'weapon_r'},
                         bare=mr.heft_bare(rec))
    assert not row['passed'] and 151 in row['weapons']['weapon_r']['over']
    assert row['weapons']['weapon_r']['worst_absolute']['of_band'] > 1.0


def test_the_steadied_reading_still_catches_a_weapon_twitch_on_a_noisy_chest():
    # the source hand rides a 25 Hz chest wobble with no arm motion of its own; the weapon twitches at 30 Hz in space
    src, tgt = {}, {}
    for f in range(240):
        chest = ac.axis_rotation('z', 2.0 * math.sin(2 * math.pi * 25.0 * f * DT))
        src[str(f)] = mr.pose_globals({b: (T[b], {'spine_03': chest}.get(b, _I3)) for b in PARENTS}, PARENTS,
                                      list(PARENTS))
        fr = dict(src[str(f)])
        p, r = fr['weapon_r']
        fr['weapon_r'] = (p, ac.mat_mul(ac.mat_mul(ac.axis_rotation('x', math.sin(2 * math.pi * 30.0 * f * DT)),
                                                   ac.transpose(chest)), r))
        tgt[str(f)] = fr
    row = mr.weapon_jerk(tgt, src, [PROPS[1]], ROLES, PARENTS, ROLES, PARENTS, DT, steady={'weapon_r'})
    assert not row['passed']            # the source hand's band is its own arm's, not the chest's noise


def _component_accel_max(frames, bone='weapon_r'):
    keys = sorted(frames, key=int)
    acc = mr._world_accel([ac.quat_from_matrix(frames[k][bone][1]) for k in keys], DT)
    return max(acc[20:-20])


def test_a_re_time_after_a_component_heft_puts_none_of_the_chests_noise_back():
    # the re-time's own turning of the weapon (on a quiet chest) is the yardstick: on a noisy chest it adds nothing
    got = {}
    for noise in (0.0, 2.0):
        frames, m = chest_noise_model(noise_deg=noise, dip=0.12)
        raw = mr.source_hand_accel(frames, ROLES, PARENTS, DT, sorted(frames, key=int))
        rec = mr.finish_held_props(m, 1.0, PROPS, PARENTS, ROLES, [], PROPS, {}, DT, raw, retime=True,
                                   heft={'weapon_r': 3.0}, heft_frame='component')
        assert rec['heft']['r']['applied'] and any(h.get('applied') for h in rec['retime']['r']['halves'])
        got[noise] = _component_accel_max(m.frames_at(1.0, None, m.corr))
    assert got[2.0] < 1.1 * got[0.0]          # a chest-frame heft keeps the chest's noise on it: about 4x


def bobbing_model(n=360, bob_cm=2.0, bob_hz=3.6):
    """jittery_model's arms without the wobble, the whole body bobbing up and down at the walk's footfalls."""
    frames = {}
    for f in range(n):
        loc = {'hand_r': _rx(30.0 * math.sin(2 * math.pi * 0.8 * f * DT)),
               'hand_l': _rx(20.0 * math.sin(2 * math.pi * 0.8 * f * DT))}
        t = dict(T, pelvis=[0.0, 0.0, 100.0 + bob_cm * math.sin(2 * math.pi * bob_hz * f * DT)])
        frames[str(f)] = mr.pose_globals({b: (t[b], loc.get(b, _I3)) for b in PARENTS}, PARENTS, list(PARENTS))
    m = mr.ArmSwing(frames, PARENTS, ROLES, {b: _I3 for b in ARM})
    m.corr = {'l': {}, 'r': {}}
    return frames, m


def _tip_band(frames, lo=2.0, hi=5.0, side='r'):
    """the far end's component path in the lo-hi band, rms (cm)"""
    keys = sorted(frames, key=int)
    p = PROPS[1 if side == 'r' else 0]
    pts = []
    for k in keys:
        bp, br = frames[k][p['bone']]
        pts.append([bp[i] + v for i, v in enumerate(ac.mat_vec(br, p['b']))])
    sq = 0.0
    for i in range(3):
        c = [q[i] for q in pts]
        a, b = mr.lowpass(c, hi, FS), mr.lowpass(c, lo, FS)
        sq += sum((x - y) ** 2 for x, y in list(zip(a, b))[30:-30])
    return math.sqrt(sq / (len(pts) - 60))


def test_the_aimed_heft_steadies_the_head_where_the_grip_bobs_and_the_turn_cannot():
    frames, m = bobbing_model()
    before = m.frames_at(1.0, None, m.corr)
    mr.finish_held_props(m, 1.0, PROPS, PARENTS, ROLES, [], PROPS, {}, DT, None, retime=False,
                         heft={'weapon_r': 2.0}, heft_frame='component')
    turned = _tip_band(m.frames_at(1.0, None, m.corr))
    rec = mr.finish_held_props(m, 1.0, PROPS, PARENTS, ROLES, [], PROPS, {}, DT, None, retime=False,
                               heft={'weapon_r': 2.0}, heft_frame='component', heft_aim='tip')
    hf = rec['heft']['r']
    assert hf['applied'] and hf['aim'] == 'tip' and hf['plan']['aim'] == 'tip'
    aimed = _tip_band(m.frames_at(1.0, None, m.corr))
    # a level bob turns no orientation: the orientation's heft leaves it; aiming the head takes out the part of it
    # across the haft (a turn about the hand cannot move the head along the haft: here the haft is 30 deg off level,
    # so half the vertical bob runs along it and stays)
    assert turned > 0.9 * _tip_band(before) and aimed < 0.75 * _tip_band(before)
    after = m.frames_at(1.0, None, m.corr)
    for k in before:        # the hand keeps its place and the weapon its grip in it
        assert max(abs(x - y) for x, y in zip(before[k]['hand_r'][0], after[k]['hand_r'][0])) < 1e-9
    assert hf['plan']['max_deg'] < mr.HEFT_MAX_DEG
    with pytest.raises(ValueError):
        mr.finish_held_props(m, 1.0, PROPS, PARENTS, ROLES, [], PROPS, {}, DT, None, retime=False,
                             heft={'weapon_r': 2.0}, heft_aim='head')


def test_the_aim_keeps_the_hafts_roll():
    n = 120
    chest = [[1.0, 0.0, 0.0, 0.0]] * n
    piv = [[0.0, 0.0, 100.0]] * n
    tip = [[80.0, 0.0, 100.0 + 3.0 * math.sin(2 * math.pi * 4.0 * k * DT)] for k in range(n)]
    turns, rec = mr.heft_aim_plan(chest, [[0.0, 0.0, 0.0]] * n, piv, tip, 2.0, FS, 'component')
    for k in (30, 60, 90):
        moved = ac.mat_vec(turns[k], [tip[k][0], 0.0, tip[k][2] - 100.0])
        assert abs(moved[1]) < 1e-9                         # turned in the haft's own vertical plane only
        assert abs(ac.mat_vec(turns[k], [1.0, 0.0, 0.0])[1]) < 1e-9


def test_the_lift_is_held_back_where_the_heft_would_raise_it_not_refused(monkeypatch):
    m = jittery_model()
    calls = {'n': 0}
    real = mr.lift_elevations

    def higher(frames, chest, shoulder, point, axis):
        out = real(frames, chest, shoulder, point, axis)
        calls['n'] += 1
        return out
    monkeypatch.setattr(mr, 'lift_elevations', higher)
    keys = m.keys
    # a lift bound on the weapon's far end: the base's own highest elevation is the ceiling
    m.lift = {'r': {'chest': 'spine_03', 'shoulder': 'upperarm_r', 'axis': [0.0, 0.0, 1.0],
                    'points': {'tip': ('weapon_r', PROPS[1]['b'])}, 'carry_deg': {'tip': 0.0}}}
    base = m.frames_at(1.0, None, m.corr)
    top = max(real(base, 'spine_03', 'upperarm_r', ('weapon_r', PROPS[1]['b']), [0.0, 0.0, 1.0]))
    rec = mr.finish_held_props(m, 1.0, PROPS, PARENTS, ROLES, [], PROPS, {}, DT, None, retime=False,
                               heft={'weapon_r': 3.0})
    hf = rec['heft']['r']
    assert hf['applied'] and calls['n'] > 0
    after = m.frames_at(1.0, None, m.corr)
    assert max(real(after, 'spine_03', 'upperarm_r', ('weapon_r', PROPS[1]['b']), [0.0, 0.0, 1.0])) <= top + 1e-6
    assert len(keys) > 0


def test_a_carry_entry_takes_a_heft_with_a_why():
    clip = '/Game/Idle'
    assert mr.carry_heft(clip) == (None, None) and mr.carry_heft(None) == (None, None)
    assert mr.carry_heft({'clip': clip, 'heft_hz': {'weapon': 3}, 'why': 'w'}) == ({'weapon': 3.0}, 'chest')
    assert mr.carry_heft({'clip': clip, 'heft_hz': {'weapon': 2.5}, 'heft_frame': 'component', 'why': 'w'}) == (
        {'weapon': 2.5}, 'component')
    assert mr.carry_entry({'clip': clip, 'heft_hz': {'weapon': 3}, 'floor_clear_cm': 9, 'why': 'w'}) == (clip, None)
    assert mr.carry_heft_aim({'clip': clip, 'heft_hz': {'weapon': 3}, 'heft_aim': 'tip', 'why': 'w'}) == 'tip'
    assert mr.carry_heft_aim({'clip': clip, 'heft_hz': {'weapon': 3}, 'why': 'w'}) == 'turn'
    assert mr.carry_heft_aim(clip) is None
    for bad in ({'clip': clip, 'heft_hz': {'weapon': 3}}, {'clip': clip, 'heft_hz': 3, 'why': 'w'},
                {'clip': clip, 'heft_hz': {'weapon': 0}, 'why': 'w'}, {'clip': clip, 'heft_hz': {}, 'why': 'w'},
                {'clip': clip, 'heft_hz': {'weapon': True}, 'why': 'w'},
                {'clip': clip, 'heft_hz': {'weapon': 3}, 'heft_frame': 'world', 'why': 'w'},
                {'clip': clip, 'heft_frame': 'chest', 'why': 'w'},
                {'clip': clip, 'heft_hz': {'weapon': 3}, 'heft_aim': 'head', 'why': 'w'},
                {'clip': clip, 'heft_aim': 'tip', 'why': 'w'}):
        with pytest.raises(ValueError):
            mr.carry_heft(bad)
        with pytest.raises(ValueError):
            mr.carry_entry(bad)
