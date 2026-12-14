"""The held props' follow (round 39, mocap_retarget.heft_follow on the heft's output in heft_plan): a causal,
slightly underdamped second-order response that lags the swing and carries past a reversal without ringing, warmed
up so a take starts settled and a looping take loops, the carry.json heft_follow_hz entry, and a prop without a
follow left exactly as the heft makes it."""
import math

import pytest

import acclaim as ac
import mocap_retarget as mr
from test_mocap_finish import DT, PARENTS, PROPS, ROLES
from test_mocap_heft import _amp, _sine, _wobbly, jittery_model

FS = 1.0 / DT


def _phase_lag_s(x, y, f_hz, fs=FS):
    """how late y's component at f_hz is against x's (seconds), over the middle half (least squares)"""
    def ph(v):
        idx = range(len(v) // 4, 3 * len(v) // 4)
        s = sum(v[i] * math.sin(2 * math.pi * f_hz * i / fs) for i in idx)
        c = sum(v[i] * math.cos(2 * math.pi * f_hz * i / fs) for i in idx)
        return math.atan2(c, s)
    d = (ph(x) - ph(y)) % (2 * math.pi)
    return d / (2 * math.pi * f_hz)


def test_the_follow_lags_a_swing_as_its_spring_does_and_keeps_its_amplitude():
    fn, f, z = 2.0, 0.9, mr.HEFT_FOLLOW_ZETA
    x = _sine(f, n=1200)
    y = mr.heft_follow(x, fn, FS)
    r = f / fn
    want = math.atan2(2 * z * r, 1 - r * r) / (2 * math.pi * f)          # the continuous spring's phase lag
    assert _phase_lag_s(x, y, f) == pytest.approx(want, rel=0.03)
    assert 0.06 < want < 0.12                                            # about 2 zeta / w: 3 frames at 30 fps
    gain = 1.0 / math.sqrt((1 - r * r) ** 2 + (2 * z * r) ** 2)
    assert _amp(y, f) == pytest.approx(gain, rel=0.01) and 1.0 < gain < 1.12   # carried a touch further, not less
    assert _amp(mr.heft_follow(_sine(9.0), fn, FS), 9.0) < 0.1           # and fast jitter is not let back in


def test_the_follow_carries_past_a_stop_once_and_never_rings():
    # still for longer than the warm-up's reach (its odd reflection would mirror the step into the past)
    step = [0.0] * 300 + [1.0] * 480
    y = mr.heft_follow(step, 2.0, FS)
    z = mr.HEFT_FOLLOW_ZETA
    over = max(y) - 1.0
    assert over == pytest.approx(math.exp(-math.pi * z / math.sqrt(1 - z * z)), abs=0.01)   # 16 % at 0.5
    assert over < 0.2                                                     # slightly underdamped, not springy
    peak = y.index(max(y))
    assert peak > 300 + 0.2 * FS                                          # it carries on after the hand stopped
    after = y[peak:]
    assert min(after) > 1.0 - over * over - 0.005                         # back once, then settled: no wobble
    assert max(after[int(0.6 * FS):]) < 1.0 + 0.01                        # a second carry past is under 1 %
    assert abs(y[-1] - 1.0) < 1e-4
    assert all(b >= a - 1e-12 for a, b in zip(y[:peak], y[1:peak + 1]))  # one smooth rise, no early kick
    assert mr.heft_follow([2.0] * 50, 2.0, FS) == pytest.approx([2.0] * 50)
    for bad in ((0.0, 0.6), (70.0, 0.6), (2.0, 0.0)):
        with pytest.raises(ValueError):
            mr.heft_follow(step, bad[0], FS, bad[1])


def test_the_follow_starts_settled_and_a_looping_take_loops():
    f = 0.9
    n = int(round(3 * FS / f))                                            # three whole cycles: the take loops
    x = [30.0 * math.sin(2 * math.pi * f * i / FS) for i in range(n)]
    assert mr.heft_loops([[v] for v in x])
    # back at its first place but moving the other way (four and a half cycles): not a loop
    half = [30.0 * math.sin(2 * math.pi * f * i / FS) for i in range(int(round(4.5 * FS / f)))]
    assert abs(half[0] - half[-1]) < 1.5 * max(abs(b - a) for a, b in zip(half, half[1:]))
    assert not mr.heft_loops([[v] for v in half])
    y = mr.heft_follow(x, 2.0, FS, loop=True)
    # the seam is a step like every other: the output's own steps carry straight on through it
    inner = max(abs(b - a) for a, b in zip(y, y[1:]))
    assert abs(y[0] - y[-1]) <= inner * 1.01
    acc = [y[(i + 1) % n] - 2 * y[i] + y[i - 1] for i in range(n)]
    assert max(abs(a) for a in acc[:2] + acc[-2:]) < 1.5 * max(abs(a) for a in acc[n // 3: 2 * n // 3])
    # the steady response from the first key: the same as a long run's
    long_ = mr.heft_follow(x * 4, 2.0, FS)[-n:]
    assert max(abs(a - b) for a, b in zip(y, long_)) < 0.01                 # of 30: settled to 3e-4
    # a take that does not loop starts on its reflected past: already lagging, no start-up kick
    ramp = [0.3 * i for i in range(240)]
    assert not mr.heft_loops([[v] for v in ramp])
    r = mr.heft_follow(ramp, 2.0, FS)
    lag = 2 * mr.HEFT_FOLLOW_ZETA / (2 * math.pi * 2.0) * FS * 0.3       # a ramp's steady lag: 2 zeta / w
    assert r[0] == pytest.approx(ramp[0] - lag, abs=0.03 * lag) and r[-1] == pytest.approx(ramp[-1] - lag, abs=0.03 * lag)
    assert max(abs((b - a) - 0.3) for a, b in zip(r[100:], r[101:])) < 1e-3


def test_a_quaternion_track_follows_and_a_whole_cycle_take_is_run_as_a_loop():
    f = 0.8
    n = int(round(2 * FS / f))
    track = _wobbly(n, slow_hz=f, fast_deg=0.0)
    low, loop = mr.heft_follow_track(track, 2.0, FS)
    assert loop
    assert all(abs(sum(c * c for c in q) - 1.0) < 1e-9 for q in low)
    assert mr._angle_q_deg(low[0], low[-1]) < 1.01 * max(mr._angle_q_deg(a, b) for a, b in zip(low, low[1:]))
    half, loop = mr.heft_follow_track(track[:n // 2 + 7], 2.0, FS)
    assert not loop


def _carried(turns, qs):
    """[w, x, y, z] per key: qs turned by turns (3x3, component)"""
    return [ac.quat_from_matrix(ac.mat_mul(t, ac.matrix_from_quat(q))) for t, q in zip(turns, qs)]


def _swing_x(qs):
    """the swing about x (deg) of [w, x, y, z] keys turning about x"""
    out = []
    for q in qs:
        s = 1.0 if q[0] >= 0 else -1.0
        out.append(math.degrees(2 * math.atan2(s * q[1], s * q[0])))
    return out


def test_the_follow_plan_lags_the_hefted_weapon_within_the_wrist_bound_and_yields_to_the_heft():
    n = 600
    chest = [[1.0, 0.0, 0.0, 0.0]] * n
    prop = _wobbly(n, slow_hz=0.9, slow_deg=25.0, fast_deg=0.0)
    th, rh = mr.heft_plan(chest, prop, 2.0, FS, 'component')
    hq = _carried(th, prop)
    tf, rf = mr.follow_plan(chest, prop, hq, 2.0, FS, 'component')
    assert rf['hz'] == 2.0 and rf['zeta'] == mr.HEFT_FOLLOW_ZETA and rf['loop'] is None
    final = _carried(tf, hq)
    assert max(mr._angle_q_deg(a, b) for a, b in zip(final, prop)) <= mr.HEFT_MAX_DEG + 1e-6
    arm = [25.0 * math.sin(2 * math.pi * 0.9 * i / FS) for i in range(n)]
    lag0 = _phase_lag_s(arm, _swing_x(hq), 0.9)
    assert min(lag0, 1 / 0.9 - lag0) < 0.003                           # the heft alone: no lag
    assert 0.06 < _phase_lag_s(arm, _swing_x(final), 0.9) < 0.13         # the follow: about 3 frames at 30 fps
    # a wrist bound the follow would pass is held, eased: the hand never more than the cap off its own
    tc, rc = mr.follow_plan(chest, prop, hq, 2.0, FS, 'component', cap=6.0)
    assert rc['frames_capped'] > 0
    assert max(mr._angle_q_deg(a, b) for a, b in zip(_carried(tc, hq), prop)) <= 6.0 + 1e-6
    # held back on a key: the weapon there is the heft's result exactly
    share = mr.heft_hold([300], n, DT)
    ts, _ = mr.follow_plan(chest, prop, hq, 2.0, FS, 'component', share=share)
    assert mr._rot_angle(ts[300]) < 1e-6 and mr._rot_angle(ts[100]) > 1.0
    with pytest.raises(ValueError):
        mr.follow_plan(chest, prop, hq, 2.0, FS, 'world')


def test_a_closed_loop_is_run_on_its_keys_before_the_closing_one():
    f = 0.8
    n = int(round(2 * FS / f))
    track = _wobbly(n + 1, slow_hz=f, fast_deg=0.0)           # its last key repeats its first, as an engine loop's
    assert mr._angle_q_deg(track[0], track[-1]) < 1e-9
    assert mr.heft_loops(track) == 'closed' and mr.heft_loops(track[:-1]) == 'open'
    low, loop = mr.heft_follow_track(track, 2.0, FS)
    assert loop == 'closed' and low[-1] == low[0]
    # a large swing far from the seam does not make a mismatched seam pass for a loop
    x = [0.0] * 50 + [100.0 * math.sin(math.pi * i / 20) for i in range(21)] + [0.0] * 50 + [0.3]
    assert mr.heft_loops([[v] for v in x]) is None


def test_the_finish_follows_only_the_props_named_and_keeps_the_grip():
    m = jittery_model(jitter_deg=0.0)
    m2 = jittery_model(jitter_deg=0.0)
    r0 = mr.finish_held_props(m, 1.0, PROPS, PARENTS, ROLES, [], PROPS, {}, DT, None, retime=False,
                              heft={'weapon_r': 3.0, 'weapon_l': 3.0})
    a0 = m.frames_at(1.0, None, m.corr)
    r1 = mr.finish_held_props(m2, 1.0, PROPS, PARENTS, ROLES, [], PROPS, {}, DT, None, retime=False,
                              heft={'weapon_r': 3.0, 'weapon_l': 3.0}, heft_follow={'weapon_r': 2.0})
    a1 = m2.frames_at(1.0, None, m2.corr)
    assert 'heft_follow_hz' not in r0 and r1['heft_follow_hz'] == {'weapon_r': 2.0}
    fo = r1['heft']['r']['follow']
    assert r1['heft']['r']['applied'] and fo['hz'] == 2.0 and fo['applied'], fo
    assert 'follow' not in r1['heft']['l'] and 'follow' not in r0['heft']['r']
    assert r0['heft']['l'] == r1['heft']['l']
    # the heft's own record is as it was without the follow (the follow is a layer on its result)
    assert {k: v for k, v in r1['heft']['r'].items() if k != 'follow'} == r0['heft']['r']
    assert fo['hand_max_deg'] <= mr.HEFT_MAX_DEG + 1e-6 and fo['tip_range_kept'] >= mr.HEFT_RANGE_KEEP
    assert fo['tip_jitter_cm'] <= fo['tip_jitter_heft_cm'] * (1 + mr.HEFT_FOLLOW_JITTER_TOL) + \
        mr.HEFT_FOLLOW_JITTER_FLOOR_CM
    # the right weapon now lags its arm: its swing about x against the hand's own, beyond the heft's
    keys = sorted(a0, key=int)
    arm = [30.0 * math.sin(2 * math.pi * 0.8 * int(k) * DT) for k in keys]
    sw0 = _swing_x([ac.quat_from_matrix(a0[k]['weapon_r'][1]) for k in keys])
    sw1 = _swing_x([ac.quat_from_matrix(a1[k]['weapon_r'][1]) for k in keys])
    lag0, lag1 = _phase_lag_s(arm, sw0, 0.8), _phase_lag_s(arm, sw1, 0.8)
    assert min(lag0, 1 / 0.8 - lag0) < 0.01 and 0.05 < lag1 < 0.15
    for k in a0:
        for b in a0[k]:
            if b not in ('hand_r', 'weapon_r'):
                assert a0[k][b] == a1[k][b], (k, b)      # the arm without a follow is the heft's, bit for bit
        hb = ac.mat_vec(ac.transpose(a1[k]['hand_r'][1]), [a1[k]['weapon_r'][0][i] - a1[k]['hand_r'][0][i]
                                                           for i in range(3)])
        ha = ac.mat_vec(ac.transpose(a0[k]['hand_r'][1]), [a0[k]['weapon_r'][0][i] - a0[k]['hand_r'][0][i]
                                                           for i in range(3)])
        assert max(abs(x - y) for x, y in zip(hb, ha)) < 1e-9     # the weapon keeps its grip in the hand
    # a follow on a prop with no heft is not used (the follow runs on the heft's output)
    m3 = jittery_model(jitter_deg=0.0)
    r3 = mr.finish_held_props(m3, 1.0, PROPS, PARENTS, ROLES, [], PROPS, {}, DT, None, retime=False,
                              heft={'weapon_l': 3.0}, heft_follow={'weapon_r': 2.0})
    assert 'heft_follow_hz' not in r3 and 'r' not in r3['heft']


def test_a_follow_that_would_shake_the_tip_is_scaled_back_or_left(monkeypatch):
    m = jittery_model(jitter_deg=0.0)
    before = m.frames_at(1.0, None, m.corr)
    monkeypatch.setattr(mr, 'HEFT_FOLLOW_JITTER_TOL', -0.99)     # nothing may keep the tip that calm
    monkeypatch.setattr(mr, 'HEFT_FOLLOW_JITTER_FLOOR_CM', -1.0)
    r = mr.finish_held_props(m, 1.0, PROPS, PARENTS, ROLES, [], PROPS, {}, DT, None, retime=False,
                             heft={'weapon_r': 3.0}, heft_follow={'weapon_r': 2.0})
    fo = r['heft']['r']['follow']
    assert not fo['applied'] and fo['why'].startswith('the tip\'s jitter') and len(fo['tried']) == 4
    m2 = jittery_model(jitter_deg=0.0)
    mr.finish_held_props(m2, 1.0, PROPS, PARENTS, ROLES, [], PROPS, {}, DT, None, retime=False,
                         heft={'weapon_r': 3.0})
    assert m.frames_at(1.0, None, m.corr) == m2.frames_at(1.0, None, m2.corr) != before   # the heft alone ships


def test_the_follows_share_eases_slower_than_the_hefts():
    n = 360
    need = [1.0] * n
    need[180] = 0.0
    fast = mr._eased_share(need, DT)
    slow = mr._eased_share(need, DT, mr.HEFT_FOLLOW_EASE_S)
    assert slow[180] == 0.0 and all(s <= f + 1e-12 for s, f in zip(slow, fast))
    assert max(abs(a - b) for a, b in zip(slow, slow[1:])) < 0.5 * max(abs(a - b) for a, b in zip(fast, fast[1:]))


def test_a_hold_to_a_share_keeps_that_share_on_its_key_widened_and_eased_and_all_none_is_the_hefts_hold():
    n = 360
    assert mr.heft_hold_to({}, n, DT) == [1.0] * n
    assert mr.heft_hold_to({100: 0.0, 200: 0.0}, n, DT, 0.12) == mr.heft_hold([100, 200], n, DT, 0.12)
    h = mr.heft_hold_to({180: 0.6}, n, DT, 0.12)
    r = int(math.ceil(3 * 0.12 / DT))
    assert h[180] == pytest.approx(0.6) and all(v >= 0.6 - 1e-12 for v in h)
    assert h[180 - r // 3] < 0.62 and h[180 + r // 3] < 0.62         # widened: the share holds around its key
    assert h[0] == pytest.approx(1.0) and h[-1] == pytest.approx(1.0)  # and eases back to the whole follow
    assert max(abs(a - b) for a, b in zip(h, h[1:])) < 0.05


def _swing_off(fa, fb, keys, bone='weapon_r'):
    return [mr._rot_angle(ac.mat_mul(fa[k][bone][1], ac.transpose(fb[k][bone][1]))) for k in keys]


def test_a_follow_crossing_a_clearance_keeps_there_the_most_that_clears_not_none(monkeypatch):
    m0 = jittery_model(jitter_deg=0.0)
    mr.finish_held_props(m0, 1.0, PROPS, PARENTS, ROLES, [], PROPS, {}, DT, None, retime=False,
                         heft={'weapon_r': 3.0})
    heft = m0.frames_at(1.0, None, m0.corr)
    m1 = jittery_model(jitter_deg=0.0)
    mr.finish_held_props(m1, 1.0, PROPS, PARENTS, ROLES, [], PROPS, {}, DT, None, retime=False,
                         heft={'weapon_r': 3.0}, heft_follow={'weapon_r': 2.0})
    full = m1.frames_at(1.0, None, m1.corr)
    keys = sorted(heft, key=int)
    turn = _swing_off(full, heft, keys)
    mid = max(range(len(keys) // 4, 3 * len(keys) // 4), key=lambda i: turn[i])
    near = keys[mid - 3:mid + 3]
    room = 0.5 * min(turn[keys.index(k)] for k in near)     # half of the follow there clears; more does not
    mb = jittery_model(jitter_deg=0.0)
    base = mb.frames_at(1.0, None, mb.corr)

    def clearance(frames, parents, roles, caps, pieces, floor_z=0.0):
        out = {}
        for k, fr in frames.items():
            if k in near:
                a = mr._rot_angle(ac.mat_mul(fr['weapon_r'][1], ac.transpose(heft[k]['weapon_r'][1])))
                out[('weapon_r', 0, 'thigh_r', k)] = 5.0 - max(0.0, a - room)
        return out
    assert max(_swing_off(base, heft, near)) < room         # the arm without the finish clears it
    monkeypatch.setattr(mr, 'swing_clearance', clearance)
    need = {('weapon_r', 0, 'thigh_r', k): 5.0 for k in near}
    m = jittery_model(jitter_deg=0.0)
    rec = mr.finish_held_props(m, 1.0, PROPS, PARENTS, ROLES, [], PROPS, need, DT, None, retime=False,
                               heft={'weapon_r': 3.0}, heft_follow={'weapon_r': 2.0})
    fo = rec['heft']['r']['follow']
    assert fo['applied'] and fo['held']['by_guard']['clearance'] >= 1 and fo['held']['kept_none'] == 0, fo
    assert 0.3 < fo['held']['kept_mean'] < 0.6
    got = _swing_off(m.frames_at(1.0, None, m.corr), heft, near)
    assert all(g <= room + 1e-6 for g in got)                 # nowhere past the clearance
    assert max(got) > 0.9 * room                              # and the follow kept up to it, not held to the heft


def test_the_follow_is_run_in_each_frame_and_the_one_delivering_most_is_kept():
    for frame in mr.HEFT_FRAMES:
        m = jittery_model(jitter_deg=0.0)
        r = mr.finish_held_props(m, 1.0, PROPS, PARENTS, ROLES, [], PROPS, {}, DT, None, retime=False,
                                 heft={'weapon_r': 3.0}, heft_frame=frame, heft_follow={'weapon_r': 2.0})
        fo = r['heft']['r']['follow']
        assert set(fo['frames']) == set(mr.HEFT_FRAMES) and list(fo['frames'])[0] == frame   # the heft's first
        got = {f: v['delivered_mean_deg'] if v['applied'] else -1.0 for f, v in fo['frames'].items()}
        assert fo['applied'] and got[fo['frame']] == max(got.values()), fo['frames']
        assert fo['plan']['frame'] == fo['frame'] and '_turns' not in fo
        assert all('_turns' not in v for v in fo['frames'].values())
        # the hand carries the kept frame's follow on top of the heft
        m2 = jittery_model(jitter_deg=0.0)
        mr.finish_held_props(m2, 1.0, PROPS, PARENTS, ROLES, [], PROPS, {}, DT, None, retime=False,
                             heft={'weapon_r': 3.0}, heft_frame=frame)
        assert m.frames_at(1.0, None, m.corr) != m2.frames_at(1.0, None, m2.corr)


def test_the_arm_split_gives_the_arm_only_what_the_wrist_cannot_take():
    n = 240
    heft = [ac.axis_rotation('x', 4.0) for _ in range(n)]
    big = [ac.axis_rotation('z', 30.0 if 100 <= i < 140 else 6.0) for i in range(n)]
    arm, share = mr.follow_arm_split(big, heft, 20.0, DT)
    assert arm[0] is None and share[0] == 0.0                     # within the wrist: the arm untouched
    assert all(a is not None for a in arm[100:140])
    for i in range(n):
        w = big[i] if arm[i] is None else ac.mat_mul(ac.transpose(arm[i]), big[i])
        wrist = mr._rot_angle(ac.mat_mul(w, heft[i]))
        assert wrist <= 20.0 + 1e-3, (i, wrist)                    # the wrist within its bound, everywhere
    assert max(abs(a - b) for a, b in zip(share, share[1:])) < 0.1  # eased in and out, no step
    # the arm's share is the least the wrist needs where it binds hardest (30 deg asked, about 16 left at the wrist)
    assert 0.3 < share[120] < 0.6
    over = []
    mr.follow_arm_split(big, heft, 20.0, DT, over=over)
    assert len(over) == n and max(over) == 0.0                     # nothing left past the bound here


def test_the_arm_split_reports_what_the_whole_carry_still_leaves_past_the_wrists_bound():
    # the heft's own 25 deg about x is the wrist's whatever the arm carries of the follow about z: with a 20 deg
    # bound the arm takes all of the follow and the wrist still turns 25, 5 past: reported per key, not hidden
    n = 120
    heft = [ac.axis_rotation('x', 25.0) for _ in range(n)]
    follow = [ac.axis_rotation('z', 10.0) for _ in range(n)]
    over = []
    arm, share = mr.follow_arm_split(follow, heft, 20.0, DT, over=over)
    assert all(s == pytest.approx(1.0) for s in share[20:100])
    assert all(v == pytest.approx(5.0, abs=0.05) for v in over[20:100]), over[20:100]


def test_where_the_wrist_binds_the_arm_carries_the_follow_and_the_grip_rides_it(monkeypatch):
    monkeypatch.setattr(mr, 'HEFT_MAX_DEG', 4.0)            # a stiff wrist: the follow cannot fit in it
    m = jittery_model(jitter_deg=0.0)
    base = m.frames_at(1.0, None, m.corr)
    r = mr.finish_held_props(m, 1.0, PROPS, PARENTS, ROLES, [], PROPS, {}, DT, None, retime=False,
                             heft={'weapon_r': 3.0}, heft_follow={'weapon_r': 2.0})
    fo = r['heft']['r']['follow']
    assert fo['applied'] and fo['arm_carries'] and fo['arm_keys'] > 0 and fo['arm_max_deg'] > 0.5, fo
    assert fo['hand_max_deg'] <= 4.0 + 1e-6 and 'upperarm_r' in m.finish
    got = m.frames_at(1.0, None, m.corr)
    for k in base:
        assert max(abs(a - b) for a, b in zip(got[k]['upperarm_r'][0], base[k]['upperarm_r'][0])) < 1e-9
        # the elbow's bend as it was: the forearm against the upper arm
        e0 = ac.mat_mul(ac.transpose(base[k]['upperarm_r'][1]), base[k]['lowerarm_r'][1])
        e1 = ac.mat_mul(ac.transpose(got[k]['upperarm_r'][1]), got[k]['lowerarm_r'][1])
        assert mr._rot_angle(ac.mat_mul(e1, ac.transpose(e0))) < 1e-6
        # the wrist within its bound off the forearm's own, the arm's turn taken out
        w0 = ac.mat_mul(ac.transpose(base[k]['lowerarm_r'][1]), base[k]['hand_r'][1])
        w1 = ac.mat_mul(ac.transpose(got[k]['lowerarm_r'][1]), got[k]['hand_r'][1])
        assert mr._rot_angle(ac.mat_mul(w1, ac.transpose(w0))) <= 4.0 + 1e-4
        # the weapon keeps its grip in the hand
        g0 = ac.mat_vec(ac.transpose(base[k]['hand_r'][1]), [base[k]['weapon_r'][0][i] - base[k]['hand_r'][0][i]
                                                             for i in range(3)])
        g1 = ac.mat_vec(ac.transpose(got[k]['hand_r'][1]), [got[k]['weapon_r'][0][i] - got[k]['hand_r'][0][i]
                                                            for i in range(3)])
        assert max(abs(a - b) for a, b in zip(g0, g1)) < 1e-9
    # without the stiff wrist the same follow fits in it: the arm is left alone
    monkeypatch.undo()
    m2 = jittery_model(jitter_deg=0.0)
    r2 = mr.finish_held_props(m2, 1.0, PROPS, PARENTS, ROLES, [], PROPS, {}, DT, None, retime=False,
                              heft={'weapon_r': 3.0}, heft_follow={'weapon_r': 2.0})
    assert r2['heft']['r']['follow']['arm_keys'] == 0 and set(m2.finish) == {'hand_r'}


def _station_gap(fr, p, q):
    sa = list(zip(mr.prop_samples(*fr[p['bone']], p), mr.prop_radii(p)))
    sb = list(zip(mr.prop_samples(*fr[q['bone']], q), mr.prop_radii(q)))
    return min(math.dist(x, y) - rx - ry for x, rx in sa for y, ry in sb)


def test_a_follow_into_the_other_hands_weapon_is_held_back_there(monkeypatch):
    monkeypatch.setattr(mr, 'HEFT_MAX_DEG', 4.0)            # the arm carries the follow: its grip moves
    mb = jittery_model(jitter_deg=0.0)
    base = mb.frames_at(1.0, None, mb.corr)
    thin = [dict(p, radius=0.0) for p in PROPS]
    d = sorted(_station_gap(base[k], thin[1], thin[0]) for k in base)
    fat = [dict(p, radius=d[len(d) // 2] / 2.0) for p in PROPS]    # the blades meet on half the keys as baked
    pl, pr = fat

    def gap(fr, k):
        return _station_gap(fr[k], pr, pl)
    m = jittery_model(jitter_deg=0.0)
    r = mr.finish_held_props(m, 1.0, fat, PARENTS, ROLES, [], fat, {}, DT, None, retime=False,
                             heft={'weapon_r': 3.0}, heft_follow={'weapon_r': 2.0})
    fo = r['heft']['r']['follow']
    assert fo['held_arm']['by_guard']['other side'] > 0, fo      # its moved grip would have pushed into it
    got = m.frames_at(1.0, None, m.corr)
    mh = jittery_model(jitter_deg=0.0)                             # the heft alone (the follow's own reference)
    mr.finish_held_props(mh, 1.0, fat, PARENTS, ROLES, [], fat, {}, DT, None, retime=False,
                         heft={'weapon_r': 3.0})
    heft = mh.frames_at(1.0, None, mh.corr)
    # where the grip moved with the arm: never into it deeper than as baked, or than the heft left it (where the
    # wrist alone takes the follow, no grip moves: that follow is as before, and not read)
    moved = (m.finish or {}).get('upperarm_r') or {}
    for k in moved:
        assert gap(got, k) >= min(gap(base, k), gap(heft, k), 0.0) - 1e-6, k


def test_a_follow_on_a_refused_heft_is_not_run(monkeypatch):
    m = jittery_model(jitter_deg=0.0)
    monkeypatch.setattr(mr, 'HEFT_RANGE_KEEP', 1.5)            # no heft can keep that: every scale is refused
    r = mr.finish_held_props(m, 1.0, PROPS, PARENTS, ROLES, [], PROPS, {}, DT, None, retime=False,
                             heft={'weapon_r': 3.0}, heft_follow={'weapon_r': 2.0})
    assert not r['heft']['r']['applied'] and not r['heft']['r']['follow']['applied']
    assert m.finish is None


def test_a_carry_entry_takes_a_follow_only_beside_a_heft():
    clip = '/Game/Idle'
    ok = {'clip': clip, 'heft_hz': {'weapon': 2}, 'heft_follow_hz': {'weapon': 1.5}, 'why': 'w'}
    assert mr.carry_heft_follow(ok) == {'weapon': 1.5}
    assert mr.carry_entry(ok) == (clip, None)
    assert mr.carry_heft_follow({'clip': clip, 'heft_hz': {'weapon': 2}, 'why': 'w'}) is None
    assert mr.carry_heft_follow(clip) is None
    for bad in ({'clip': clip, 'heft_follow_hz': {'weapon': 1.5}, 'why': 'w'},
                {'clip': clip, 'heft_hz': {'weapon': 2}, 'heft_follow_hz': {'other': 1.5}, 'why': 'w'},
                {'clip': clip, 'heft_hz': {'weapon': 2}, 'heft_follow_hz': {'weapon': 0}, 'why': 'w'},
                {'clip': clip, 'heft_hz': {'weapon': 2}, 'heft_follow_hz': 1.5, 'why': 'w'},
                {'clip': clip, 'heft_hz': {'weapon': 2}, 'heft_follow_hz': {'weapon': 1.5}}):
        with pytest.raises(ValueError):
            mr.carry_heft_follow(bad)
        with pytest.raises(ValueError):
            mr.carry_entry(bad)


def test_the_shipped_carry_follows_the_axes_and_not_the_sword():
    import json
    import os
    path = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'Plugins', 'MotionTerminal',
                        'Tests', 'Mocap', 'carry.json')
    carry = json.load(open(path, encoding='utf-8'))
    assert mr.carry_heft_follow(carry['ParagonAurora']) is None
    follow = mr.carry_heft_follow(carry['ParagonGrux'])
    assert set(follow) == {'weapon_l', 'weapon_r'}
