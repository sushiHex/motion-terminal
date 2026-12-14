"""Round 27: a free arm's facing (mocap_retarget A FREE ARM'S FACING: source_facing, facing_turn, the joint rest solve
in arm_rest_pose / free_arm_offsets) and the shoulder push (THE SHOULDER PUSH: shoulder_push under
free_elbow_guard, its correction written, read back and stepped), on the synthetic body of test_mocap_free_arm."""
import argparse
import copy
import math

import pytest

import acclaim as ac
import mocap_retarget as mr
import mocap_retarget_run as run
from test_mocap_free_arm import (DT, FREE_FLEX, ORDER, PARENTS, ROLES, _KeyedOps, _cap, _elbow_ball, _profile, _q_axis,
                                 _ref, _src)


def _pose(elbow_deg=20.0, wrist_out_deg=0.0, apose_deg=0.0):
    return mr.pose_globals(_ref(wrist_out_deg, apose_deg=apose_deg, elbow_deg=elbow_deg), PARENTS, ORDER)


def _unit(v):
    return [c / mr._norm(v) for c in v]


def _normal(fr, s):
    """the elbow's hinge normal (upper arm x forearm) in component space"""
    u = [fr['lowerarm_' + s][0][i] - fr['upperarm_' + s][0][i] for i in range(3)]
    f = [fr['hand_' + s][0][i] - fr['lowerarm_' + s][0][i] for i in range(3)]
    return _unit(mr._cross3(u, f))


# --- the facing turn ------------------------------------------------------------------------------------------------

@pytest.mark.parametrize('deg', [25.0, -40.0, 70.0])
def test_the_facing_turn_recovers_a_known_turn_on_both_arms_mirrored(deg):
    fr = _pose()
    for s, mirror in (('l', 1.0), ('r', -1.0)):
        n = _normal(fr, s)
        turned = mr.facing_turned(fr, PARENTS, ROLES, s, mirror * deg)
        got, rec = mr.facing_turn(turned, ROLES, s, n)
        assert got == pytest.approx(-mirror * deg, abs=1e-6) and rec['reason'] is None
        assert rec['transport_sin'] == pytest.approx(1.0, abs=1e-9)
        back = mr.facing_turned(turned, PARENTS, ROLES, s, got)              # turning by it leaves nothing
        assert mr.facing_turn(back, ROLES, s, n)[0] == pytest.approx(0.0, abs=1e-6)
        wrong = mr.facing_turned(turned, PARENTS, ROLES, s, -got)             # the other way: twice the turn
        twice, wrec = mr.facing_turn(wrong, ROLES, s, n)
        if 2.0 * abs(deg) <= mr.FACING_MAX_DEG:
            assert twice == pytest.approx(-2.0 * mirror * deg, abs=1e-6)
        else:                                                                 # past a right angle: not knowable
            assert twice is None and wrec['reason'].startswith(mr.FACING_ANTIPARALLEL)
        # the shoulder and the elbow stay (the elbow is on the axis), the elbow's bend is kept
        assert turned['upperarm_' + s][0] == fr['upperarm_' + s][0]
        assert turned['lowerarm_' + s][0] == pytest.approx(fr['lowerarm_' + s][0], abs=1e-9)
        u = _unit([fr['lowerarm_' + s][0][i] - fr['upperarm_' + s][0][i] for i in range(3)])
        for x in (fr, turned):
            f = _unit([x['hand_' + s][0][i] - x['lowerarm_' + s][0][i] for i in range(3)])
            assert mr._vec_angle(u, f) == pytest.approx(20.0, abs=1e-6)


def test_the_facing_turn_is_zero_when_the_planes_already_agree():
    fr = _pose()
    for s in 'lr':
        got, rec = mr.facing_turn(fr, ROLES, s, _normal(fr, s))
        assert got == pytest.approx(0.0, abs=1e-9) and rec['reason'] is None


def test_the_facing_turn_declines_with_its_reason():
    fr = _pose()
    n = _normal(fr, 'l')
    straight = _pose(elbow_deg=0.0)
    got, rec = mr.facing_turn(straight, ROLES, 'l', n)
    assert got is None and rec['reason'].startswith(mr.FACING_DEGENERATE)
    along = _unit([fr['lowerarm_l'][0][i] - fr['upperarm_l'][0][i] for i in range(3)])
    got, rec = mr.facing_turn(fr, ROLES, 'l', along)
    assert got is None and rec['reason'].startswith(mr.FACING_ALONG)
    got, rec = mr.facing_turn(fr, ROLES, 'l', [-c for c in n])
    assert got is None and rec['reason'].startswith(mr.FACING_ANTIPARALLEL)


# --- the source's hinge, carried through the rest pair ----------------------------------------------------------------

def _bend_ref(elbow_deg, axis=(1.0, 0.0, 0.0)):
    ref = _ref(0.0)
    for s in 'lr':
        ref['lowerarm_' + s] = (ref['lowerarm_' + s][0], ac.matrix_from_quat(_q_axis(list(axis), elbow_deg)))
    return ref


def _take(flex, axes=None):
    """a performer take on the synthetic body: frame i bends each elbow flex[i] deg about axes[i] (the X axis)"""
    return {str(i): mr.pose_globals(_bend_ref(e, (axes or {}).get(i, (1.0, 0.0, 0.0))), PARENTS, ORDER)
            for i, e in enumerate(flex)}


def test_the_source_hinge_normal_is_the_whole_takes_and_carried_through_the_rest_pair():
    flex = [60.0 * i / 39 for i in range(40)]
    hinge = mr.source_elbow_hinge(_take(flex), ROLES, PARENTS)
    for s in 'lr':
        h = hinge[s]
        assert h['flex'] is not None and h['normal'] == pytest.approx([1.0, 0.0, 0.0], abs=1e-9)
        assert abs(h['support']['frames'] - sum(1 for e in flex if e >= mr.FACING_FLEX_MIN_DEG)) <= 1     # 20.0 on the edge
        assert h['support']['holdout_deg'] == pytest.approx(0.0, abs=1e-6)
        # the neutral: the take's arm turned 30 deg about the vertical on the source pose; the normal turns with it
        neutral = mr.pose_globals(_bend_ref(30.0), PARENTS, ORDER, {'upperarm_' + s: _q_axis([0, 0, 1], 30.0)})
        n, rec = mr.source_facing(h, neutral, PARENTS, ROLES, s)
        assert rec['reason'] is None and rec['neutral_flex_deg'] == pytest.approx(30.0, abs=1e-6)
        assert n == pytest.approx(ac.mat_vec(neutral['upperarm_' + s][1], [1.0, 0.0, 0.0]), abs=1e-9)


def test_a_weak_inconsistent_or_straight_source_is_declined_with_its_reason():
    neutral = mr.pose_globals(_bend_ref(30.0), PARENTS, ORDER)
    weak = mr.source_elbow_hinge(_take([25.0 * i / 39 for i in range(40)]), ROLES, PARENTS)['l']
    assert weak['flex'] is not None
    n, rec = mr.source_facing(weak, neutral, PARENTS, ROLES, 'l')
    assert n is None and rec['reason'].startswith(mr.FACING_WEAK)
    # alternate frames bending in planes 60 deg apart: one half's fit misses the other half's bend
    flex = [20.0 + 40.0 * i / 39 for i in range(40)]
    tilt = (math.cos(math.radians(60.0)), math.sin(math.radians(60.0)), 0.0)
    two = mr.source_elbow_hinge(_take(flex, {i: tilt for i in range(1, 40, 2)}), ROLES, PARENTS)['l']
    assert two['flex'] is not None and two['support']['holdout_deg'] > mr.FACING_HOLDOUT_MAX_DEG
    n, rec = mr.source_facing(two, neutral, PARENTS, ROLES, 'l')
    assert n is None and rec['reason'].startswith(mr.FACING_INCONSISTENT)
    good = mr.source_elbow_hinge(_take([60.0 * i / 39 for i in range(40)]), ROLES, PARENTS)['l']
    straight = mr.pose_globals(_bend_ref(5.0), PARENTS, ORDER)
    n, rec = mr.source_facing(good, straight, PARENTS, ROLES, 'l')
    assert n is None and rec['reason'].startswith(mr.FACING_STRAIGHT_NEUTRAL)
    n, rec = mr.source_facing(dict(good, normal=None), neutral, PARENTS, ROLES, 'l')
    assert n is None and rec['reason'].startswith(mr.FACING_NO_HINGE)


# --- the rest solved with its facing ----------------------------------------------------------------------------------

def test_the_faced_rest_clears_the_body_by_the_least_turn_out_and_faces_the_hinge():
    prof = mr.torso_profile(_profile(), PARENTS, ROLES)
    margin = prof['colliders']['margin_cm']
    fr = _pose(elbow_deg=20.0, wrist_out_deg=25.0)
    for s, mirror in (('l', 1.0), ('r', -1.0)):
        # the performer's hinge turned 50 deg about the hanging arm: facing it swings the bent forearm across
        n = _normal(mr.facing_turned(fr, PARENTS, ROLES, s, mirror * 50.0), s)
        out, rec = mr.arm_rest_pose(fr, PARENTS, ROLES, prof, s, facing=n)
        f = rec['facing']
        assert f['reason'] is None and f['deg'] is not None and rec['cleared']
        assert mr.facing_turn(out, ROLES, s, n)[0] == pytest.approx(0.0, abs=1e-6)       # it faces the hinge
        gap = mr.arm_body_clearance({'0': out}, PARENTS, ROLES, prof, s)['0'][0]
        assert gap >= margin - 1e-9 and rec['clear_cm'] == pytest.approx(gap, abs=1e-3)  # the faced rest's own gap
        assert f['unfaced_out_deg'] is not None and f['unfaced_clear_cm'] >= margin
        # the least: a step less turn-out, faced, does not clear
        if rec['out_deg'] > 0.0:
            less, lrec = mr.arm_rest_pose(fr, PARENTS, ROLES, prof, s, facing=n,
                                          most=rec['out_deg'] - mr.REST_STEP_DEG)
            assert not lrec['cleared']
        # turning the unfaced rest afterwards is what the joint solve replaces: it may not clear
        plain, prec = mr.arm_rest_pose(fr, PARENTS, ROLES, prof, s)
        assert prec['out_deg'] == f['unfaced_out_deg'] and 'facing' not in prec


def test_the_faced_offsets_face_the_hinge_on_the_retarget_pose_and_leave_the_other_arm():
    ref = _ref(25.0, apose_deg=45.0, elbow_deg=12.0)
    prof = _profile()
    spine = {'spine_02': _q_axis([1, 0, 0], 15.0)}               # the take leans the chest: the rest rides it
    plain, prec = mr.free_arm_offsets(ref, PARENTS, ORDER, ROLES, dict(spine), prof, ['l', 'r'])
    ret = mr.pose_globals(ref, PARENTS, ORDER, plain)
    n = _normal(mr.facing_turned(ret, PARENTS, ROLES, 'l', 35.0), 'l')
    offs, rec = mr.free_arm_offsets(ref, PARENTS, ORDER, ROLES, dict(spine), prof, ['l', 'r'], {'l': n, 'r': None})
    pose = mr.pose_globals(ref, PARENTS, ORDER, offs)
    assert mr.facing_turn(pose, ROLES, 'l', n)[0] == pytest.approx(0.0, abs=1e-6)
    assert rec['l']['facing']['deg'] == pytest.approx(35.0, abs=3.0)
    # the arm with no normal is not faced: its unfaced rest, measured on the pose it ships on (as the faced one is)
    assert rec['r']['facing']['deg'] is None and rec['r']['facing']['reason'] == 'no carried hinge normal'
    assert rec['r']['cleared'] and _gap(pose, prof, 'r') == pytest.approx(rec['r']['clear_cm'], abs=1e-3)
    assert offs['spine_02'] == spine['spine_02']
    same, _ = mr.free_arm_offsets(ref, PARENTS, ORDER, ROLES, dict(spine), prof, ['l', 'r'], None)
    assert same == plain


def test_an_armed_body_gets_no_rest_no_facing_and_no_shoulder():
    on = argparse.Namespace(mocap_arms=False, zero_offsets=False, arm_rest=True)
    assert run.rest_arm_sides('/Game/Idle', on, ROLES, _profile()) == []
    assert run.arm_facing({}, {}, PARENTS, ROLES, [], True) == ({}, {})
    assert run.free_shoulder_frames({'applied': False}, None) == {}
    normals, recs = run.arm_facing({'l': {}}, {}, PARENTS, ROLES, ['l'], False)
    assert normals == {'l': None} and recs['l']['reason'] == '--no-arm-facing'


# --- the shoulder push ------------------------------------------------------------------------------------------------

NONE = {'l': {'axis': None, 'reason': 'no pairing axis'}}


def _run(shoulder, use=None, frame='6'):
    pose, rest_local, frames, axes, n_local, prof = _elbow_ball(frame)
    model, rec = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, use or NONE, ['l'], profile=prof,
                                   source_flex={'l': _src(FREE_FLEX)}, shoulder=shoulder)
    return frames, prof, n_local, model, rec


def _no_worse(frames, prof, model):
    bake = mr.arm_body_clearance(frames, PARENTS, ROLES, prof, 'l')
    got = mr.arm_body_clearance(model.frames_at({'l': 1.0, 'r': 1.0}, corr=model.corr), PARENTS, ROLES, prof, 'l')
    for k in frames:
        assert got[k][0] >= min(1.0, bake[k][0]) - 1e-6, k


def test_the_push_restores_the_frames_that_need_it_and_the_arm_ends_no_worse_than_the_bake():
    frames, prof, n_local, m0, r0 = _run(False)
    assert r0['l']['elbow']['guard']['deg']                          # without it the elbow gives back
    frames, prof, n_local, model, rec = _run(True)
    g = rec['l']['elbow']['guard']
    sh = g['shoulder']
    assert sh['need_frames'] > 0 and sh['short'] == [] and sh['frames'] >= sh['need_frames']
    for k, v in sh['need'].items():                                 # never under a frame's own need
        assert sh['deg'][k] >= v - 1e-3, k
    _no_worse(frames, prof, model)
    assert rec['l']['clearance']['problems'] == [] and rec['l']['clearance']['under_margin'] == []
    w = sh['wrist']
    assert w['most_disp_cm'] > 0.0 and set(w['disp_cm']) == set(frames) and len(w['speed_cm_s']) == len(frames) - 1
    text = '\n'.join(run.arm_rest_lines('X', {'own_axis': {'arms': rec}}, None))
    assert 'arm l shoulder push: %d frame(s) need it' % sh['need_frames'] in text
    assert 'shoulder' in text.split('guard steps')[1]


def test_a_push_that_moves_nothing_is_short_where_needed_and_the_elbow_finishes(monkeypatch):
    frames, prof, n_local, m0, r0 = _run(False)
    monkeypatch.setattr(mr, 'shoulder_corr', lambda axes, k, deg: list(mr._IDENT_Q))    # a turn that moves nothing
    frames, prof, n_local, model, rec = _run(True)
    sh = rec['l']['elbow']['guard']['shoulder']
    assert sh['short'] and sh['frames'] == 0 and all(v == 0.0 for v in sh['need'].values())
    assert not any(d['taken'] for d in sh['short_detail'].values())  # nothing gained: no turn taken for it
    assert 'l' not in model.corr                                      # nothing written at the shoulder
    g = rec['l']['elbow']['guard']
    assert set(g['deg']) >= set(r0['l']['elbow']['guard']['deg'])     # the elbow legs finish, to the padded margin
    clr = rec['l']['clearance']
    assert mr.SHOULDER_PUSH_SHORT in clr['problems'] and clr['short'] == sh['short']     # said, whatever the legs did


def test_a_push_short_of_its_reach_is_held_at_its_best_and_the_elbow_finishes(monkeypatch):
    monkeypatch.setattr(mr, 'SHOULDER_PUSH_MAX_DEG', 2.0)
    frames, prof, n_local, model, rec = _run(True)
    g = rec['l']['elbow']['guard']
    sh = g['shoulder']
    assert sh['short'] and all(sh['need'][k] <= 2.0 for k in sh['short'])
    for k, d in sh['short_detail'].items():         # the best turn taken only where it gains half of what is lacking
        lack = sh['aim_cm'] - d['cm']
        assert d['taken'] == (d['best_cm'] - d['cm'] >= mr.SHOULDER_PUSH_SHORT_SHARE * lack), k
        assert sh['need'][k] == (d['best_deg'] if d['taken'] else 0.0), k
    assert g['deg'] or g['sideways']                                  # the elbow legs finish
    _no_worse(frames, prof, model)
    clr = rec['l']['clearance']
    assert clr['problems'] == [mr.SHOULDER_PUSH_SHORT] and clr['below_floor'] == {}      # short is said either way


def _rate(keys, deg_s):
    return {a: deg_s * DT for a in keys[:-1]}


def test_the_push_is_a_rate_bounded_dilation_of_the_need():
    keys = [str(i) for i in range(420)]
    need = {'150': 8.0, '151': 9.0, '152': 3.0, '250': 4.0, '251': 0.5, '300': 12.0}
    rate = _rate(keys, 30.0)
    got = mr.push_envelope(keys, need, rate)
    for k in keys:
        assert got[k] >= need.get(k, 0.0) - 1e-12, k                 # never under a need
        # exactly the dilation: the largest need less the most the rate lets it turn between
        want = max([0.0] + [v - 30.0 * DT * abs(int(k) - int(j)) for j, v in need.items()])
        assert got[k] == pytest.approx(want, abs=1e-9), k
    for a, b in zip(keys, keys[1:]):
        assert abs(got[b] - got[a]) <= 30.0 * DT + 1e-12, a          # never faster than the bound
    assert got['0'] == 0.0 and got['419'] == 0.0                     # far from every need: none
    assert got['145'] > 0.0                                          # it is there before the need (no lag)
    assert mr.push_envelope(keys, {}, rate) == {k: 0.0 for k in keys}
    with pytest.raises(ValueError):
        mr.push_envelope(keys, {'30': float('nan')}, rate)
    with pytest.raises(ValueError):
        mr.push_envelope(keys, {'30': float('inf')}, rate)


def test_a_one_frame_spike_is_ramped_at_the_bound_and_no_further():
    # the review's E1: a need of 45 deg on one frame was held over 145 stage frames and stepped at 146 deg/s
    keys = [str(i) for i in range(1200)]
    lever = {k: 50.0 for k in keys}
    rate = mr.shoulder_rate(keys, lever, DT)
    deg_s = min(mr.GUARD_RATE_DEG_PER_S, math.degrees(mr.SHOULDER_WRIST_CM_S / 50.0))       # the wrist bound: 28.6
    assert rate['0'] == pytest.approx(deg_s * DT)
    for need in (5.0, 45.0):
        got = mr.push_envelope(keys, {'600': need}, rate)
        assert got['600'] == need
        fastest = max(abs(got[b] - got[a]) for a, b in zip(keys, keys[1:])) / DT
        assert fastest <= deg_s + 1e-9
        pushed = [k for k in keys if got[k] > 1e-12]
        # the support is the need over the rate each side, and no wider
        assert len(pushed) == pytest.approx(2 * need / (deg_s * DT), abs=2)
    # a short lever leaves 90 deg/s the tighter: the absolute rate
    assert mr.shoulder_rate(keys[:2], {'0': 5.0, '1': 5.0}, DT)['0'] == pytest.approx(mr.GUARD_RATE_DEG_PER_S * DT)


def _thigh_take(n=240):
    """the synthetic body with a thigh capsule the hanging left hand sits 3 cm inside: the left upper arm swung forward
    clear of it at both ends of the take and hanging through the middle (frame 120)"""
    ref = _ref(0.0, elbow_deg=12.0)
    frames = {}
    for k in range(n):
        fwd = 35.0 * min(1.0, ((k - n / 2.0) / 20.0) ** 2)
        frames[str(k)] = mr.pose_globals(ref, PARENTS, ORDER, {'upperarm_l': _q_axis([1, 0, 0], fwd)})
    rest_local = {b: mr._local_rot(mr.pose_globals(ref, PARENTS, ORDER), b, PARENTS)
                  for b in mr.arm_bones(ROLES, PARENTS)}
    up = [0.0, 0.0, 0.0, 1.0]
    shapes = [_cap('thigh_l', 'thigh_l', [0.0, 0.0, -20.0], up, 30.0, 8.0),
              _cap('lowerarm_l', 'lowerarm_l', [0.0, 0.0, -12.0], up, 20.0, 4.0),
              _cap('lowerarm_r', 'lowerarm_r', [0.0, 0.0, -12.0], up, 20.0, 4.0)]
    return frames, rest_local, {'colliders': {'margin_cm': 1.0, 'shapes': shapes}}


def test_a_hand_pushed_into_a_thigh_comes_out_at_the_margin_with_a_smooth_push():
    frames, rest_local, prof = _thigh_take()
    body = mr._body_only(prof)
    bake = mr.arm_body_clearance(frames, PARENTS, ROLES, body, 'l')
    assert bake['120'][0] < -2.0 and bake['120'][1] == 'thigh_l' and bake['0'][0] > 1.0     # into the thigh mid-take
    model = mr.ArmSwing(frames, PARENTS, ROLES, rest_local)
    model.corr = {}
    lever = mr.wrist_lever(model.frames_at({'l': 1.0, 'r': 1.0}), ROLES, 'l', model.keys)
    sh = mr.shoulder_push(model, PARENTS, ROLES, body, 'l', 1.0, DT)
    need, push = sh['need'], {k: sh['deg'].get(k, 0.0) for k in model.keys}
    aim = 1.0 + mr.SHOULDER_PUSH_PAD_CM
    assert sh['short'] == [] and sh['left'] == [] and set(need) == {k for k in bake if bake[k][0] < aim}
    got = mr.arm_body_clearance(model.frames_at({'l': 1.0, 'r': 1.0}, corr=model.corr), PARENTS, ROLES, body, 'l')
    for k in model.keys:
        assert got[k][0] >= aim - 1e-9, k                              # out of the thigh, by the margin, every frame
        assert push[k] >= need.get(k, 0.0) - 1e-9, k
    # the frame that needs the most comes out AT the margin (and its pad): its need is the least turn that restores it
    peak = max(need, key=need.get)
    assert push[peak] == pytest.approx(need[peak], abs=1e-9)
    assert got[peak][0] == pytest.approx(aim, abs=0.02) and got[peak][1] == 'thigh_l'
    ax = mr.shoulder_frames(model, ROLES, 'l')
    model.corr = {'l': {peak: [mr.shoulder_corr(ax, peak, need[peak] - 2 * mr.SHOULDER_PUSH_TOL_DEG)] +
                        [list(mr._IDENT_Q)] * 2}}
    assert mr.arm_body_clearance(model.frames_at({'l': 1.0, 'r': 1.0}, keys=[peak], corr=model.corr), PARENTS, ROLES,
                                 body, 'l')[peak][0] < aim              # a hair less does not clear
    # bounded: no step faster than 90 deg/s or 25 cm/s at the wrist's lever, none at both ends where it is clear
    for a, b in zip(model.keys, model.keys[1:]):
        deg_s = min(90.0, math.degrees(25.0 / max(lever[a], lever[b])))
        assert abs(push[b] - push[a]) <= deg_s * DT + 2e-4, a       # (the record's values are to 1e-4)
    assert sh['wrist_cm_s'] <= 25.0 + 1e-6 and sh['speed_deg_s'] <= 90.0 + 1e-6
    assert push['0'] == 0.0 and push['239'] == 0.0
    # outward: the hand moved away from the body's middle
    played = model.frames_at({'l': 1.0, 'r': 1.0}, corr={'l': {k: [mr.shoulder_corr(ax, k, push[k])] +
                                                                   [list(mr._IDENT_Q)] * 2 for k in model.keys}})
    assert played[peak]['hand_l'][0][0] > frames[peak]['hand_l'][0][0] + 1.0


def _glitch_take(k='60'):
    """the thigh take with a big capsule over the shoulder on one frame only (a one-frame glitch, the review's E4)"""
    frames, rest_local, prof = _thigh_take()
    far = [300.0, 0.0, 0.0]
    prof['colliders']['shapes'].append(_cap('glitch', 'thigh_l', far, [0.0, 0.0, 0.0, 1.0], 0.0, 70.0))
    sh = frames[k]['upperarm_l'][0]
    centre = [sh[0] - 4.0, sh[1], sh[2] - 10.0]
    fr = dict(frames[k])
    fr['thigh_l'] = ([centre[i] - far[i] for i in range(3)], fr['thigh_l'][1])
    frames = dict(frames)
    frames[k] = fr
    return frames, rest_local, prof


def test_a_short_frame_inside_a_big_capsule_is_said_and_not_held_out_at_the_reach():
    frames, rest_local, prof = _glitch_take()
    body = mr._body_only(prof)
    bake = mr.arm_body_clearance(frames, PARENTS, ROLES, body, 'l')
    assert bake['60'][0] < -40.0 and bake['60'][1] == 'glitch' and bake['59'][0] > 1.0
    model = mr.ArmSwing(frames, PARENTS, ROLES, rest_local)
    model.corr = {}
    sh = mr.shoulder_push(model, PARENTS, ROLES, body, 'l', 1.0, DT)
    d = sh['short_detail']['60']
    assert sh['short'] == ['60'] and not d['taken'] and d['best_cm'] - d['cm'] < 0.5 * (sh['aim_cm'] - d['cm'])
    assert sh['need']['60'] == 0.0
    # not held at the reach: the push is the thigh's own (the glitch frame adds nothing), every step within the bound
    plain, prest, pprof = _thigh_take()
    pm = mr.ArmSwing(plain, PARENTS, ROLES, prest)
    pm.corr = {}
    ref = mr.shoulder_push(pm, PARENTS, ROLES, mr._body_only(pprof), 'l', 1.0, DT)
    assert sh['deg'] == ref['deg'] and sh['most_deg'] < 20.0 and sh['wrist_cm_s'] <= 25.0 + 1e-6
    # the stage says it: a short frame and a frame under the margin, with its depth, are problems
    model, rec = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, NONE, ['l'], profile=prof,
                                   source_flex={'l': {'flex': {k: 12.0 for k in frames}, 'method': 'x'}}, dt=DT,
                                   shoulder=True)
    clr = rec['l']['clearance']
    assert mr.SHOULDER_PUSH_SHORT in clr['problems'] and clr['short'] == ['60']
    # under the margin, with its depth; the reference (here the bake itself) was under it there too and this is no
    # worse, so not the margin's problem: the short one says it
    assert clr['under_margin'] == ['60'] and clr['under_margin_cm']['60'] > 40.0 and clr['below_floor'] == {}
    text = '\n'.join(run.arm_rest_lines('X', {'own_axis': {'arms': rec}}, None))
    assert 'PROBLEMS %s on 1 frame(s) (60)' % mr.SHOULDER_PUSH_SHORT in text
    # a reference clear there: under the margin is the problem, with the frame and its depth, no tolerance
    now = mr.arm_body_clearance(model.frames_at({'l': 1.0, 'r': 1.0}, corr=model.corr), PARENTS, ROLES, body, 'l')
    ref = dict(now, **{'60': (5.0, 'thigh_l')})
    um = mr.under_margin_record(now, ref, 1.0, model.keys)
    assert list(um['below_floor']) == ['60'] and um['below_floor']['60']['against'] == 'glitch'
    assert um['below_floor']['60']['depth_cm'] == pytest.approx(1.0 - now['60'][0], abs=1e-4)
    k = max((j for j in now if j != '60'), key=lambda j: -now[j][0])           # the closest other frame
    hair = dict(now, **{k: (1.0 - 1e-9, now[k][1])})
    assert k in mr.under_margin_record(hair, ref, 1.0, model.keys)['below_floor']      # 1e-9 under is under
    rec['l']['clearance'] = dict(clr, below_floor=um['below_floor'], problems=clr['problems'] + [mr.FREE_ARM_UNDER_MARGIN])
    text = '\n'.join(run.arm_rest_lines('X', {'own_axis': {'arms': rec}}, None))
    assert 'PROBLEMS %s on 1 frame(s) (60 %.4f cm under)' % (mr.FREE_ARM_UNDER_MARGIN,
                                                             um['below_floor']['60']['depth_cm']) in text


def test_the_shoulders_correction_is_written_read_back_and_checked_and_reported_to_the_motion_check():
    pose, rest_local, frames, axes, n_local, prof = _elbow_ball('6')
    bones = sorted(set(mr.swing_bones(prof, ROLES, PARENTS, [])))
    ops = _KeyedOps(frames)
    grid = mr.sample_grid(ops.run_file(run.RETARGET, MOCAP_RETARGET_ACTION='sample', SEQUENCE='/Game/X',
                                       BONES=bones, FRAMES=list(range(len(frames)))))
    rec, model = run.free_arm_write(ops, '/Game/X', len(frames), prof, ROLES, PARENTS, rest_local, NONE, ['l'],
                                    source_flex={'l': _src(FREE_FLEX)}, source_grid=grid, dt=DT, shoulder=True)
    assert model.corr.get('l') and rec['applied']
    after = run._frames(ops.run_file(run.RETARGET, MOCAP_RETARGET_ACTION='sample', SEQUENCE='/Game/X', BONES=bones,
                                     FRAMES=list(range(len(frames)))))
    good = run.free_arm_check(rec, model, after)
    assert good['passed'], good
    assert good['landed_worst']['deg'] < 1e-4
    # the bake as written carries the shoulder: keys sent without it do not match what landed
    saved, model.sent_keys = model.sent_keys, mr.engine_keys(model.rotations({'l': 1.0, 'r': 1.0}, {}))
    assert not run.free_arm_check(rec, model, after)['passed']
    model.sent_keys = saved
    assert run.free_shoulder_frames(rec, model) == {'l': sorted(model.corr['l'], key=int)}
    assert set(model.turns) >= {'lowerarm_l'}


# --- review of 19027d1 ------------------------------------------------------------------------------------------------

def _gap(pose, prof, s):
    return mr.arm_body_clearance({'0': pose}, PARENTS, ROLES, mr.torso_profile(prof, PARENTS, ROLES), s)['0'][0]


def test_p1_1_the_faced_rest_is_measured_on_the_retarget_pose_it_ships_on():
    # the chest leaned sideways (about Y) moves the hips capsule against the arm the chest carries: the rest solved on
    # the reference recorded +1.09 cm clear where the pose its offsets build is 4.39 cm inside
    ref = _ref(25.0, apose_deg=45.0, elbow_deg=12.0)
    prof = _profile()
    margin = prof['colliders']['margin_cm']
    spine = {'spine_02': _q_axis([0, 1, 0], 15.0)}
    plain, _ = mr.free_arm_offsets(ref, PARENTS, ORDER, ROLES, dict(spine), prof, ['l', 'r'])
    n = _normal(mr.facing_turned(mr.pose_globals(ref, PARENTS, ORDER, plain), PARENTS, ROLES, 'l', 35.0), 'l')
    offs, rec = mr.free_arm_offsets(ref, PARENTS, ORDER, ROLES, dict(spine), prof, ['l', 'r'], {'l': n, 'r': None})
    pose = mr.pose_globals(ref, PARENTS, ORDER, offs)
    for s in 'lr':
        gap = _gap(pose, prof, s)
        assert rec[s]['clear_cm'] == pytest.approx(gap, abs=1e-3), s     # the record is the pose that ships
        assert rec[s]['cleared'] and gap >= margin - 1e-9, s


def _fr50():
    fr = _pose(elbow_deg=20.0, wrist_out_deg=25.0)
    return fr, _normal(mr.facing_turned(fr, PARENTS, ROLES, 'l', -50.0), 'l')      # facing it costs turn-out


def test_p1_1_a_faced_rest_that_does_not_clear_gives_way_to_the_unfaced_rest_that_does():
    prof = mr.torso_profile(_profile(), PARENTS, ROLES)
    fr, n = _fr50()
    _, full = mr.arm_rest_pose(fr, PARENTS, ROLES, prof, 'l', facing=n)
    most = full['facing']['unfaced_out_deg']
    assert full['out_deg'] > most                                   # facing costs turn-out on this arm
    out, rec = mr.arm_rest_pose(fr, PARENTS, ROLES, prof, 'l', facing=n, most=most)
    assert rec['cleared'] and rec['clear_cm'] >= prof['colliders']['margin_cm']
    assert rec['facing']['deg'] is None and rec['facing']['reason'].startswith(mr.FACING_NOT_CLEAR)
    assert mr.ARM_NOT_CLEAR_AT_MAX not in rec['problems'] and rec['out_deg'] == most
    plain, _ = mr.arm_rest_pose(fr, PARENTS, ROLES, prof, 'l', most=most)
    for b in plain:
        assert out[b][0] == pytest.approx(plain[b][0], abs=1e-9), b
    # neither clears: a problem that stops the run before the bake
    out, rec = mr.arm_rest_pose(fr, PARENTS, ROLES, prof, 'l', facing=n, most=0.0)
    assert not rec['cleared'] and mr.ARM_REST_NOT_CLEAR in rec['problems']
    assert run.rest_refusal({'arms': {'l': rec}}) and run.rest_refusal({'arms': {'l': full}}) == []


def test_p1_1_a_facing_declined_at_no_turn_out_still_searches_the_turns_out(monkeypatch):
    prof = mr.torso_profile(_profile(), PARENTS, ROLES)
    fr, n = _fr50()
    real, first = mr.facing_turn, {}

    def turn(frame, roles, side, normal):
        u = [frame['lowerarm_l'][0][i] - frame['upperarm_l'][0][i] for i in range(3)]
        first.setdefault('u', u)                                     # the first read is at no turn-out
        if max(abs(a - b) for a, b in zip(u, first['u'])) < 1e-9:
            return None, {'target_bend_sin': 0.0, 'transport_sin': 1.0, 'out_of_plane_deg': None,
                          'reason': mr.FACING_DEGENERATE + ': declined here only'}
        return real(frame, roles, side, normal)
    monkeypatch.setattr(mr, 'facing_turn', turn)
    out, rec = mr.arm_rest_pose(fr, PARENTS, ROLES, prof, 'l', facing=n)
    assert rec['facing']['at_zero_deg'] is None and rec['facing']['deg'] is not None and rec['cleared']
    assert real(out, ROLES, 'l', n)[0] == pytest.approx(0.0, abs=1e-6)


def _written_deg(model, k, s='l'):
    c = (model.corr.get(s) or {}).get(k)
    return 0.0 if c is None else math.degrees(2.0 * math.acos(min(1.0, abs(c[0][0]))))


def test_p1_2_the_rate_fit_holds_a_zero_and_ramps_its_neighbours_from_it():
    keys = [str(i) for i in range(12)]
    reach = {k: 15.0 for k in keys}
    zeroed = []
    dev, clipped, infeasible = mr._rate_fit(keys, {'5': 3.0}, reach, 1.0, zero={'6'}, zeroed=zeroed)
    assert '6' not in dev and dev['5'] == pytest.approx(1.0) and zeroed == ['5'] and not clipped
    assert all(abs(dev.get(keys[i + 1], 0.0) - dev.get(keys[i], 0.0)) <= 1.0 + 1e-12 for i in range(11))


def _signed_shoulder(model, k, axes, s='l'):
    """the shoulder's turn about its abduction axis, signed, read off the correction as written"""
    c = (model.corr.get(s) or {}).get(k)
    if c is None:
        return 0.0
    a, p, _ = axes[k]
    w = ac.quat_from_matrix(ac.mat_mul(ac.mat_mul(p, ac.matrix_from_quat(c[0])), ac.transpose(p)))
    return math.degrees(2.0 * math.atan2(sum(w[i + 1] * a[i] for i in range(3)), w[0]))


def test_p1_3_the_steps_read_the_shoulder_as_played_and_catch_a_wrong_one():
    frames, prof, n_local, model, rec = _run(True)
    guard = rec['l']['elbow']['guard']
    sh = guard['shoulder']
    src = {k: FREE_FLEX[int(k)] for k in model.keys}
    step = mr.GUARD_RATE_DEG_PER_S * mr.STAGE_DT
    good = mr.free_arm_steps(model, ROLES, 'l', src, guard, rec['l'].get('attenuation'), step)
    assert good['problem'] is None and good['shoulder'] is not None
    peak = max(sh['deg'], key=lambda k: abs(sh['deg'][k]))
    axes = mr.shoulder_frames(model, ROLES, 'l')
    model.corr['l'][peak] = [mr.shoulder_corr(axes, peak, 30.0)] + [list(mr._IDENT_Q)] * 2
    bad = mr.free_arm_steps(model, ROLES, 'l', src, guard, rec['l'].get('attenuation'), step)
    assert bad['problem'] == mr.FREE_ARM_GUARD_STEP and abs(bad['shoulder']['deg']) > 20.0
    assert any(o['channel'] == 'shoulder' and o['cause'] == 'unexplained' for o in bad['over_rate'])


def _arm_segments():
    return tuple('%s->%s' % sg for sg in mr.SEGMENTS if sg[0].startswith(('clavicle', 'upperarm', 'lowerarm')))


def test_p1_3_the_motion_check_takes_the_known_shoulder_out_and_bands_the_rest():
    pose, rest_local, frames, axes, n_local, prof = _elbow_ball('6')
    model, rec = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, axes, ['l'], profile=prof,
                                   source_flex={'l': _src(FREE_FLEX)}, shoulder=True)
    assert model.corr.get('l')
    played = model.frames_at({'l': 1.0, 'r': 1.0}, corr=model.corr)
    rows = lambda target: mr.motion_check(frames, target, pose, pose, ROLES, ROLES, 0.5,  # noqa: E731
                                          reported=_arm_segments(), delta_roles=['upperarm_l', 'lowerarm_l'],
                                          turns=model.turns)
    good = rows(played)
    assert good['passed'], good
    for e in ('upperarm_l', 'lowerarm_l', 'hand_l'):
        assert good['end_effectors'][e]['frame'] is not None and 'corrected_max_deg' not in good['end_effectors'][e]
    k = max(model.corr['l'], key=lambda j: _written_deg(model, j))
    wrong = dict(model.corr['l'])
    wrong[k] = [mr.shoulder_corr(mr.shoulder_frames(model, ROLES, 'l'), k, 30.0)] + [list(mr._IDENT_Q)] * 2
    bad = rows(model.frames_at({'l': 1.0, 'r': 1.0}, corr={'l': wrong}))
    assert not bad['passed'] and bad['end_effectors']['upperarm_l']['max_deg'] > 20.0


def _landed(shoulder=True, readback=0.0):
    pose, rest_local, frames, axes, n_local, prof = _elbow_ball('6')
    bones = sorted(set(mr.swing_bones(prof, ROLES, PARENTS, [])))
    ops = _KeyedOps(frames, readback=readback)
    grid = mr.sample_grid(ops.run_file(run.RETARGET, MOCAP_RETARGET_ACTION='sample', SEQUENCE='/Game/X',
                                       BONES=bones, FRAMES=list(range(len(frames)))))
    rec, model = run.free_arm_write(ops, '/Game/X', len(frames), prof, ROLES, PARENTS, rest_local, NONE, ['l'],
                                    source_flex={'l': _src(FREE_FLEX)}, source_grid=grid, dt=DT, shoulder=shoulder)
    after = run._frames(ops.run_file(run.RETARGET, MOCAP_RETARGET_ACTION='sample', SEQUENCE='/Game/X', BONES=bones,
                                     FRAMES=list(range(len(frames)))))
    return frames, prof, rec, model, after


def _moved(after, k, by):
    out = dict(after)
    out[k] = dict(after[k])
    for b in mr._below(PARENTS, 'hand_l', list(after[k])):
        out[k][b] = ([after[k][b][0][i] + by[i] for i in range(3)], after[k][b][1])
    return out


def test_p1_4_the_check_reads_the_clearance_on_what_landed_frame_by_frame():
    frames, prof, rec, model, after = _landed()
    good = run.free_arm_check(rec, model, after, prof, ROLES)
    assert good['passed'], good
    lc = good['landed_clearance']['l']
    assert lc['worse_than_bake'] == [] and lc['unmeasured'] == [] and lc['frames'] == len(frames)
    # the hand put somewhere the plan never had it, its rotations as planned: onto the ball
    tip = model.frames_at({'l': 1.0, 'r': 1.0}, corr={})['6']['middle_01_l'][0]
    ball = [prof['colliders']['shapes'][0]['local']['translation'][i] + frames['6']['pelvis'][0][i] for i in range(3)]
    moved = _moved(after, '6', [ball[i] - after['6']['middle_01_l'][0][i] for i in range(3)])
    assert tip is not None
    bad = run.free_arm_check(rec, model, moved, prof, ROLES)
    assert not bad['passed'] and bad['landed_clearance']['l']['worse_than_bake'] == ['6']
    assert any(mr.FREE_ARM_WORSE_THAN_BAKE in p for p in bad['problems'])
    # a frame the re-sample lost its hand on is named, never read as clear
    lost = dict(after)
    lost['3'] = {b: v for b, v in after['3'].items() if b != 'hand_l'}
    r = run.free_arm_check(rec, model, lost, prof, ROLES)
    assert not r['passed'] and r['landed_clearance']['l']['unmeasured'] == ['3']


def test_p1_4_the_landed_read_is_on_the_stage_lines():
    frames, prof, rec, model, after = _landed()
    good = run.free_arm_check(rec, model, after, prof, ROLES)
    text = '\n'.join(run.arm_rest_lines('X', {'own_axis': good}, None))
    assert 'X arm l landed: %d of %d frame(s) measured' % (len(frames), len(frames)) in text


def test_p1_4_the_bake_before_the_facing_is_rebuilt_from_the_faced_one():
    pose, rest_local, frames, axes, n_local, prof = _elbow_ball('6')
    chain = ['upperarm_l', 'lowerarm_l', 'hand_l']
    faced = dict(rest_local, upperarm_l=ac.mat_mul(rest_local['upperarm_l'], ac.matrix_from_quat(
        _q_axis(ac.mat_vec(ac.transpose(pose['upperarm_l'][1]), [0.0, 0.0, -1.0]), 30.0))))
    there = mr.unfaced_estimate(frames, PARENTS, ROLES, 'l', {b: rest_local[b] for b in chain},
                                {b: faced[b] for b in chain})
    back = mr.unfaced_estimate(there, PARENTS, ROLES, 'l', {b: faced[b] for b in chain},
                               {b: ac.quat_from_matrix(rest_local[b]) for b in chain})
    k = '6'
    assert mr._norm([there[k]['middle_01_l'][0][i] - frames[k]['middle_01_l'][0][i] for i in range(3)]) > 1.0
    for b in frames[k]:
        assert back[k][b][0] == pytest.approx(list(frames[k][b][0]), abs=1e-9), b
        assert mr._rot_angle(ac.mat_mul(back[k][b][1], ac.transpose(frames[k][b][1]))) < 1e-5, b   # acos noise
    for b in ('clavicle_l', 'upperarm_r', 'hand_r'):                  # above the upper arm and the other arm: as is
        assert there[k][b] == frames[k][b]


def test_p1_4_the_landed_verdict_keeps_to_the_bake_before_the_facing():
    frames, prof, rec, model, after = _landed(shoulder=False)     # the verdict's reference, not the push, is under test
    chain = ['upperarm_l', 'lowerarm_l', 'hand_l']
    same = {b: list(ac.quat_from_matrix(model.carry[b])) for b in chain}
    plain = run.free_arm_check(rec, model, after, prof, ROLES)
    r = run.free_arm_check(rec, model, after, prof, ROLES, unfaced={'l': same})
    assert r['landed_clearance']['l']['reference'] == 'unfaced_estimate'
    assert plain['landed_clearance']['l']['reference'] == 'incoming'
    assert r['landed_clearance']['l']['worse_than_bake'] == plain['landed_clearance']['l']['worse_than_bake']
    # a margin wide enough that the reference gap, not the margin, sets the floor on every frame
    wide = copy.deepcopy(prof)
    wide['colliders']['margin_cm'] = 30.0
    body = mr._body_only(wide)
    fin = mr.arm_body_clearance(after, PARENTS, ROLES, body, 'l')
    inc = run.free_arm_check(rec, model, after, wide, ROLES)['landed_clearance']['l']['worse_than_bake']
    seen = {tuple(inc)}
    for deg in (-60.0, 60.0):           # a rest before the facing that kept the hand elsewhere: the verdict reads it
        axis = ac.mat_vec(ac.transpose(model.carry['upperarm_l']), [0.0, 0.0, 1.0])
        other = dict(same, upperarm_l=list(ac.quat_from_matrix(ac.mat_mul(
            model.carry['upperarm_l'], ac.matrix_from_quat(_q_axis(axis, deg))))))
        r = run.free_arm_check(rec, model, after, wide, ROLES, unfaced={'l': other})
        pre = mr.arm_body_clearance(mr.unfaced_estimate(model.frames, PARENTS, ROLES, 'l', model.carry, other),
                                    PARENTS, ROLES, body, 'l')
        want = sorted((k for k in pre if k in fin and fin[k][0] < min(30.0, pre[k][0]) - run.FREE_ARM_LANDED_TOL_CM),
                      key=int)
        assert r['landed_clearance']['l']['worse_than_bake'] == want and want
        assert not r['passed'] and any(mr.FREE_ARM_WORSE_THAN_BAKE in p for p in r['problems'])
        seen.add(tuple(want))
    assert len(seen) >= 2               # the verdict is not the incoming bake's: the rest before the facing set it


def test_the_stage_guards_keep_to_the_bake_before_the_facing():
    pose, rest_local, frames, axes, n_local, prof = _elbow_ball('6')
    chain = ['upperarm_l', 'lowerarm_l', 'hand_l']
    same = {b: list(ac.quat_from_matrix(rest_local[b])) for b in chain}
    kw = dict(source_flex={'l': _src(FREE_FLEX)}, dt=DT, shoulder=True)
    _, a = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, NONE, ['l'], prof, **kw)
    _, b = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, NONE, ['l'], prof, unfaced={'l': same}, **kw)
    assert a == b                       # the unfaced rest that IS the rest: the same bake, the same stage


def test_both_switches_off_leave_the_stage_record_as_it_was():
    frames, prof, n_local, model, rec = _run(False)
    assert 'shoulder' not in rec['l']['steps'] and 'under_margin' not in rec['l']['clearance']
    assert 'shoulder' not in rec['l']['elbow']['guard']
    ref = _ref(25.0, apose_deg=45.0, elbow_deg=12.0)
    off, r = mr.free_arm_offsets(ref, PARENTS, ORDER, ROLES, {}, _profile(), ['l', 'r'], None)
    loc, r2 = mr.free_arm_rest_locals(ref, PARENTS, ORDER, ROLES, _profile(), ['l', 'r'])
    assert off == mr.arm_pose_offsets(ref, loc) and r == r2 and 'facing' not in r['l']


def test_p1_4_nothing_written_does_not_bypass_a_recorded_problem_and_a_bad_read_back_fails():
    frames, prof, rec, model, after = _landed()
    arms = {'l': dict(rec['arms']['l'], clearance=dict(rec['arms']['l']['clearance'], worse_than_bake=['3'],
                                                       problems=[mr.FREE_ARM_WORSE_THAN_BAKE]))}
    r = run.free_arm_check(dict(rec, applied=False, arms=arms), model, after, prof, ROLES)
    assert not r['passed']
    frames, prof, rec, model, after = _landed(readback=0.5)
    r = run.free_arm_check(rec, model, after, prof, ROLES)
    assert not r['passed'] and any('read back' in p for p in r['problems'])


def test_p2_6_the_read_back_angle_is_of_unit_quaternions():
    assert mr.readback_deg([2.0, 0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]) == pytest.approx(0.0, abs=1e-9)
    q = _q_axis([0, 0, 1], 10.0)
    assert mr.readback_deg([3.0 * c for c in q], [1.0, 0.0, 0.0, 0.0]) == pytest.approx(10.0, abs=1e-6)


def test_p2_6_the_rest_is_faced_only_on_a_source_whose_keys_cover_its_grid():
    assert mr.grid_covers({'frames': 23, 'length_s': 23 * DT}, 24)
    assert not mr.grid_covers({'frames': 24, 'length_s': 24 * DT}, 24) and not mr.grid_covers(None, 24)
    normals, recs = run.arm_facing({'l': {}}, {}, PARENTS, ROLES, ['l'], True, covered=False)
    assert normals == {'l': None} and recs['l']['reason'].startswith(mr.FACING_COVERAGE)


def test_also_a_zero_length_forearm_is_declined_not_divided_by():
    fr = _pose()
    n = _normal(fr, 'l')
    fr = dict(fr, hand_l=(list(fr['lowerarm_l'][0]), fr['hand_l'][1]))
    got, rec = mr.facing_turn(fr, ROLES, 'l', n)
    assert got is None and rec['reason'].startswith(mr.FACING_DEGENERATE)


def test_also_a_hinge_out_of_the_arms_plane_is_recorded():
    fr = _pose()
    n = _normal(fr, 'l')
    u = _unit([fr['lowerarm_l'][0][i] - fr['upperarm_l'][0][i] for i in range(3)])
    t = math.radians(50.0)
    tilted = [math.cos(t) * n[i] + math.sin(t) * u[i] for i in range(3)]     # the same bearing, 50 deg off plane
    got, rec = mr.facing_turn(fr, ROLES, 'l', tilted)
    assert got == pytest.approx(0.0, abs=1e-9) and rec['out_of_plane_deg'] == pytest.approx(50.0, abs=1e-6)


def test_also_the_facing_waits_for_a_one_to_one_arm():
    normals, recs = run.arm_facing({'l': {}}, {}, PARENTS, ROLES, ['l'], True, eligible=set())
    assert normals == {'l': None} and recs['l']['reason'].startswith(mr.FACING_NOT_ONE_TO_ONE)


def test_also_the_shoulder_turns_in_the_upper_arms_real_parent():
    import types
    fr = _pose()
    r = ac.matrix_from_quat(_q_axis([0, 0, 1], 30.0))
    fr = dict(fr, shoulder_l=(list(fr['upperarm_l'][0]), [list(x) for x in r]))
    parents = dict(PARENTS, upperarm_l='shoulder_l', shoulder_l='clavicle_l')
    model = types.SimpleNamespace(keys=['0'], frames={'0': fr}, parents=parents)
    a, p, _ = mr.shoulder_frames(model, ROLES, 'l')['0']
    assert [list(x) for x in p] == [list(x) for x in r]
