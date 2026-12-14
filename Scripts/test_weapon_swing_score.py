"""The review capture's weapon score (Scripts/weapon_swing_score.py): the round-26 jitter and heft measures on
synthetic tracks, and the whole score on a small synthetic samples.json."""
import json
import math

import numpy as np
import pytest

import weapon_swing_score as ws

FS = 30.0


def _track(n=150, wobble_cm=0.0, wobble_hz=9.0):
    t = np.arange(n) / FS
    x = 40.0 * np.sin(2 * np.pi * 0.9 * t)
    z = 100.0 + 10.0 * np.cos(2 * np.pi * 0.9 * t) + wobble_cm * np.sin(2 * np.pi * wobble_hz * t)
    return np.stack([x, np.zeros(n), z], axis=1)


def test_the_low_pass_keeps_slow_motion_constants_and_ramps():
    t = np.arange(200) / FS
    slow = np.sin(2 * np.pi * 0.5 * t)
    assert np.abs(ws.butter_lp(slow, 5.0, FS) - slow)[20:-20].max() < 0.01
    assert np.allclose(ws.butter_lp(np.full(50, 3.0), 5.0, FS), 3.0)
    ramp = 2.0 * np.arange(80) - 5.0
    assert np.abs(ws.butter_lp(ramp, 5.0, FS) - ramp).max() < 1e-4
    fast = np.sin(2 * np.pi * 10.0 * t)
    assert np.abs(ws.butter_lp(fast, 5.0, FS))[20:-20].max() < 0.25


def test_jitter_reads_a_wobble_on_a_smooth_swing_and_where_it_is():
    calm = ws.jitter(_track(), FS)
    shaky = ws.jitter(_track(wobble_cm=4.0), FS)
    assert calm['hp_rms_cm'] < 0.1 and calm['hp_frames'] == [] and calm['hf_share'] < 0.001
    assert shaky['hp_rms_cm'] > 2.0 and shaky['hp_max_cm'] > ws.JITTER_FLAG_CM and shaky['hf_share'] > 0.01
    assert shaky['jerk_over_speed'] > 3 * calm['jerk_over_speed']
    # a spike in one place is found there
    P = _track()
    P[70:73, 0] += [6.0, -6.0, 6.0]
    sp = ws.jitter(P, FS)
    assert 69 <= sp['hp_max_frame'] <= 73 and all(66 <= k <= 76 for k in sp['hp_frames'])
    # the edges are left out
    P = _track()
    P[0, 0] += 20.0
    assert ws.jitter(P, FS)['hp_frames'] == []


def test_sway_reads_a_footfall_bob_that_the_jitter_band_does_not():
    P = _track(n=150)
    calm = ws.sway(P, FS)
    t = np.arange(150) / FS
    B = P.copy()
    B[:, 2] += 2.5 * np.sin(2 * np.pi * 3.5 * t)            # the head bobbing at each step
    bob = ws.sway(B, FS)
    assert calm['band_rms_cm'] < 0.3 and bob['band_rms_cm'] > 1.2
    assert bob['speed_uneven_cms'] > 3 * calm['speed_uneven_cms'] and bob['speed_uneven_rel'] > calm['speed_uneven_rel']
    assert ws.jitter(B, FS)['hp_rms_cm'] < 0.5               # under 5 Hz: the jitter band misses it


def test_sway_does_not_count_a_smooth_carried_swing():
    t = np.arange(300) / FS
    circle = np.stack([np.zeros(300), 20 * np.cos(2 * np.pi * t), 100 + 20 * np.sin(2 * np.pi * t)], axis=1)
    s = ws.sway(circle, FS)
    assert s['band_rms_cm'] < 0.3 and s['speed_uneven_rel'] < 0.03         # of a 20 cm swing (a filter skirt: 1.1)
    x = np.stack([t * 30.0, np.sin(t), t ** 2], axis=1)
    assert np.allclose(ws.fft_band(x, 0.0, FS / 2.0, FS), x, atol=1e-6)


def test_a_tip_that_turns_back_between_two_frames_is_a_reversal():
    P = np.zeros((20, 3))
    P[:, 0] = [0, 2, 4, 6, 8, 10, 12, 14, 16, 18, 16, 14, 12, 10, 8, 6, 4, 2, 0, -2]
    assert ws.jitter(P * 10.0, FS)['reversals'] == [9]


def _rz(deg):
    a = np.radians(deg)
    return np.array([[np.cos(a), -np.sin(a), 0.0], [np.sin(a), np.cos(a), 0.0], [0.0, 0.0, 1.0]])


def test_heft_splits_the_jitter_into_the_turn_about_the_grip_and_the_grips_travel():
    n = 150
    t = np.arange(n) / FS
    ang = 30.0 * np.sin(2 * np.pi * 0.9 * t) + 3.0 * np.sin(2 * np.pi * 9.0 * t)       # a wobbling wrist
    R = np.array([_rz(a) for a in ang])
    grip = np.stack([np.zeros(n), np.zeros(n), np.full(n, 100.0)], axis=1)
    tip = grip + np.einsum('kij,j->ki', R, [100.0, 0.0, 0.0])
    chest_p, chest_R = np.zeros((n, 3)), np.array([np.eye(3)] * n)
    h = ws.heft(tip, grip, R, chest_p, chest_R, FS, hand_R=R, fore_R=np.array([np.eye(3)] * n))
    assert h['grip_hp_cm'] < 1e-6 and h['turn_hp_cm'] > 1.0
    assert h['turn_hf_share'] > 0.01 and h['wrist_hf_share'] == h['turn_hf_share']
    calm = np.array([_rz(a) for a in 30.0 * np.sin(2 * np.pi * 0.9 * t)])
    hc = ws.heft(grip + np.einsum('kij,j->ki', calm, [100.0, 0.0, 0.0]), grip, calm, chest_p, chest_R, FS)
    assert hc['turn_accel_p95_dps2'] < 0.5 * h['turn_accel_p95_dps2'] and 'wrist_hf_share' not in hc


def _dirs(ang_deg, offset_deg=0.0):
    """unit directions in the x-z plane at these angles (deg) plus an offset"""
    a = np.radians(np.asarray(ang_deg) + offset_deg)
    return np.stack([np.sin(a), np.zeros_like(a), -np.cos(a)], axis=1)


def test_follow_reads_a_weapon_riding_the_hand_as_no_lag_and_a_heavy_one_as_late_and_carried_on():
    t = np.arange(240) / FS
    arm = 20.0 * np.sin(2 * np.pi * 0.9 * t)
    rigid = ws.follow(_dirs(arm), _dirs(1.2 * arm, 30.0), FS)
    assert rigid['valid'] and abs(rigid['lag_ms']) < 5.0 and abs(rigid['past_deg_mean']) < 0.2
    late = ws.follow(_dirs(arm), _dirs(20.0 * np.sin(2 * np.pi * 0.9 * (t - 0.1))), FS)
    assert late['valid'] and late['lag_ms'] == pytest.approx(100.0, abs=8.0)
    assert late['late_ms_mean'] == pytest.approx(100.0, abs=15.0) and late['past_deg_mean'] > 1.0
    assert late['unmatched'] == 0


def test_follow_needs_no_sign_guess_and_survives_the_angle_wrap():
    t = np.arange(240) / FS
    arm = 20.0 * np.sin(2 * np.pi * 0.9 * t)
    # a rigid haft pointing the other way (180 deg off the arm, across the angle's wrap): no lag, no carry
    back = ws.follow(_dirs(arm), _dirs(arm, 180.0), FS)
    assert back['valid'] and abs(back['lag_ms']) < 5.0 and abs(back['past_deg_mean']) < 0.2
    assert back['weapon_swing_deg'] == pytest.approx(back['arm_swing_deg'], abs=0.5)
    # a long delay (half a swing and more) reads as late, never as a lead of the opposite sense
    slow = ws.follow(_dirs(arm), _dirs(20.0 * np.sin(2 * np.pi * 0.9 * (t - 0.3))), FS)
    assert slow['lag_ms'] == pytest.approx(300.0, abs=15.0)


def test_follow_is_not_read_on_a_still_or_ill_conditioned_track():
    t = np.arange(240) / FS
    arm = 20.0 * np.sin(2 * np.pi * 0.9 * t)
    still = ws.follow(_dirs(arm), _dirs(np.zeros_like(t)), FS)
    assert not still['valid'] and still['lag_ms'] is None
    normal = np.tile([0.0, 1.0, 0.0], (len(t), 1)) + 0.01 * _dirs(arm)     # along the plane's normal
    assert not ws.follow(_dirs(arm), normal, FS)['valid']


def _quat(R):
    """[x, y, z, w] of a rotation matrix (the samples' order)"""
    w = math.sqrt(max(0.0, 1.0 + R[0, 0] + R[1, 1] + R[2, 2])) / 2.0
    return [(R[2, 1] - R[1, 2]) / (4 * w), (R[0, 2] - R[2, 0]) / (4 * w), (R[1, 0] - R[0, 1]) / (4 * w), w]


def test_the_score_reads_a_capture_with_its_jitter_and_heft(tmp_path, monkeypatch):
    n = 90
    t = np.arange(n) / FS
    rows = []
    for k in range(n):
        R = _rz(30.0 * math.sin(2 * math.pi * 0.9 * t[k]) + 4.0 * math.sin(2 * math.pi * 9.0 * t[k]))
        tm = {'pelvis': [0.0, 50.0 * t[k], 95.0, 0, 0, 0, 1], 'spine_03': [0.0, 50.0 * t[k], 130.0, 0, 0, 0, 1],
              'hand_r': [20.0, 50.0 * t[k], 90.0] + _quat(R), 'lowerarm_r': [20.0, 50.0 * t[k], 110.0, 0, 0, 0, 1],
              'weapon': [20.0, 50.0 * t[k], 88.0] + _quat(R)}
        rows.append({'k': k, 'tm': tm})
    (tmp_path / 'samples.json').write_text(json.dumps({'_run': {'fps': FS}, 'Aurora': rows}))
    monkeypatch.setattr(ws, 'held', lambda hero: [{
        'bone': 'weapon', 'a': np.zeros(3), 'b': np.array([100.0, 0.0, 0.0]), 'far': np.array([100.0, 0.0, 0.0]),
        'radii': np.array([2.0] * 5), 'hand': 'hand_r', 'fore': 'lowerarm_r'}])
    res = ws.score(str(tmp_path))
    p = res['props']['Aurora weapon']
    assert p['jitter']['chest']['hp_rms_cm'] > 1.0 and p['jitter']['world']['hp_frames']
    assert p['heft']['turn_hp_cm'] > 10 * p['heft']['grip_hp_cm'] and 'wrist_hf_share' in p['heft']
    assert p['sway']['band_rms_cm'] >= 0.0 and 'speed_uneven_rel' in p['sway']
    text = ws.report(res)
    assert 'jitter chest' in text and 'heft:' in text and 'sway screen' in text


def test_the_score_reads_any_body_and_its_bones_from_its_hero_profile(tmp_path):
    """No hero or bone name is built in: a body 'Vex' (profile ParagonVex) whose chest is 'torso_top' and pelvis
    'hips' is scored from its profile's roles and held_props, and its tracks carry no spine_03 or pelvis at all."""
    profiles = tmp_path / 'profiles'
    profiles.mkdir()
    (profiles / 'ParagonVex.json').write_text(json.dumps({
        'roles': {'pelvis': 'hips', 'spine': ['torso_low', 'torso_top'], 'hand_r': 'grip_r', 'lowerarm_r': 'fore_r',
                  'upperarm_r': 'upper_r'},
        'held_props': [{'bone': 'blade', 'hand': 'grip_r',
                        'capsule': {'a_local': [0, 0, 0], 'b_local': [100, 0, 0], 'radius_cm': 2.0}}]}))
    n = 90
    t = np.arange(n) / FS
    rows = []
    for k in range(n):
        R = _rz(30.0 * math.sin(2 * math.pi * 0.9 * t[k]))
        rows.append({'k': k, 'tm': {
            'hips': [0.0, 50.0 * t[k], 95.0, 0, 0, 0, 1], 'torso_top': [0.0, 50.0 * t[k], 130.0, 0, 0, 0, 1],
            'upper_r': [20.0, 50.0 * t[k], 140.0, 0, 0, 0, 1], 'fore_r': [20.0, 50.0 * t[k], 110.0, 0, 0, 0, 1],
            'grip_r': [20.0, 50.0 * t[k], 90.0] + _quat(R), 'blade': [20.0, 50.0 * t[k], 88.0] + _quat(R)}})
    (tmp_path / 'samples.json').write_text(json.dumps({'_run': {'fps': FS}, 'Vex': rows}))
    res = ws.score(str(tmp_path), profiles_dir=str(profiles))
    assert res['camera_vy_cm_s'] == pytest.approx(50.0, abs=0.01)          # read on 'hips'
    p = res['props']['Vex blade']
    assert p['tip_z_min_cm'] == pytest.approx(88.0, abs=0.01) and p['follow'] is not None
    assert ws.body_bones(json.loads((profiles / 'ParagonVex.json').read_text())) == ('torso_top', 'hips')


def test_a_body_without_a_profile_is_refused(tmp_path):
    with pytest.raises(SystemExit, match='no hero profile'):
        ws.body_profile('Nobody', str(tmp_path))


def test_turnbacks_counts_an_exact_zero_velocity_sample_once():
    # velocities (np.gradient) + + + 0 - - -: one reversal, at the zero sample
    through = ws.turnbacks(np.array([0.0, 1.0, 2.0, 3.0, 2.0, 1.0, 0.0]))
    assert len(through) == 1 and through[0][1] == 1 and through[0][0] == pytest.approx(3.0)
    # + + + 0 0 + +: the velocity touches zero and goes on the same way: no reversal (two before the fix)
    assert ws.turnbacks(np.array([0.0, 1.0, 2.0, 3.0, 2.0, 3.0, 4.0, 5.0])) == []
    # - - - 0 + + +: one, of the negative sense
    back = ws.turnbacks(np.array([3.0, 2.0, 1.0, 0.0, 1.0, 2.0, 3.0]))
    assert len(back) == 1 and back[0][1] == -1
