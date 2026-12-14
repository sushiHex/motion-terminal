"""The held props' finish (round 25, mocap_retarget.finish_held_props): the swing re-time and the floor clearance on
the arm as it ships, the carry.json floor_clear_cm entry, and the stage left inert where nothing qualifies."""
import math

import pytest

import acclaim as ac
import mocap_retarget as mr

_I3 = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
DT = 1.0 / 120.0
PARENTS = {'root': None, 'pelvis': 'root', 'spine_03': 'pelvis'}
T = {'root': [0.0, 0.0, 0.0], 'pelvis': [0.0, 0.0, 100.0], 'spine_03': [0.0, 0.0, 30.0]}
for _s, _x in (('l', 10.0), ('r', -10.0)):
    PARENTS.update({'clavicle_' + _s: 'spine_03', 'upperarm_' + _s: 'clavicle_' + _s,
                    'lowerarm_' + _s: 'upperarm_' + _s, 'hand_' + _s: 'lowerarm_' + _s, 'weapon_' + _s: 'hand_' + _s})
    T.update({'clavicle_' + _s: [_x, 0.0, 0.0], 'upperarm_' + _s: [_x, 0.0, 0.0],
              'lowerarm_' + _s: [0.0, 0.0, -30.0], 'hand_' + _s: [0.0, 0.0, -25.0], 'weapon_' + _s: [0.0, 0.0, -5.0]})
ORDER = list(PARENTS)
ROLES = {'pelvis': 'pelvis', 'spine': ['spine_03']}
ROLES.update({'%s_%s' % (k, s): '%s_%s' % (k, s) for k in ('clavicle', 'upperarm', 'lowerarm', 'hand') for s in 'lr'})
ARM = [b for b in ORDER if b.split('_')[0] in ('clavicle', 'upperarm', 'lowerarm', 'hand')]
# a blade hanging forward-down from each hand, 80 cm, round
PROPS = [{'bone': 'weapon_' + s, 'side': s, 'a': [0.0, 0.0, 0.0], 'b': [0.0, 70.0, -40.0], 'radius': 2.0,
          'radii': None, 'sections': None} for s in 'lr']


def _rx(d):
    return ac.axis_rotation('x', d)


def swing(f, hz, dip):
    """the hand's swing angle (deg) at frame f: a sine at hz with a mid-swing speed dip of size `dip`
    (a third harmonic against it)"""
    x = 2.0 * math.pi * hz * f * DT
    return 30.0 * (math.sin(x) - dip * math.sin(3.0 * x))


def model_of(hz_r=0.8, dip_r=0.12, hz_l=0.8, dip_l=0.0, n=300, lift=0.0):
    """An ArmSwing whose arms are still but for each hand's swing; lift raises the right swing's centre (deg)."""
    frames = {}
    for f in range(n):
        loc = {'hand_r': _rx(swing(f, hz_r, dip_r) + lift), 'hand_l': _rx(swing(f, hz_l, dip_l))}
        frames[str(f)] = mr.pose_globals({b: (T[b], loc.get(b, _I3)) for b in ORDER}, PARENTS, ORDER)
    m = mr.ArmSwing(frames, PARENTS, ROLES, {b: _I3 for b in ARM})
    m.corr = {'l': {}, 'r': {}}
    return frames, m


def finish(m, **kw):
    kw.setdefault('retime', True)
    return mr.finish_held_props(m, 1.0, PROPS, PARENTS, ROLES, [], PROPS, {}, DT, None, **kw)


def tip_speed_dips(frames, side='r'):
    """per whole half swing, the tip's chest-relative band speed dip"""
    keys = sorted(frames, key=int)
    rel = ac._sign_continuous([ac.quat_from_matrix(ac.mat_mul(ac.transpose(frames[k]['spine_03'][1]),
                                                              frames[k]['hand_' + side][1])) for k in keys])
    w = frames[keys[0]]
    hr = ac.transpose(w['hand_' + side][1])
    off = ac.mat_vec(hr, [w['weapon_' + side][0][i] - w['hand_' + side][0][i] for i in range(3)])
    tip = [off[i] + v for i, v in enumerate(ac.mat_vec(ac.mat_mul(hr, w['weapon_' + side][1]), PROPS[0]['b']))]
    _, halves = mr.swing_halves(rel, tip, DT)
    return [h['dip'] for h in halves if h['whole']]


def test_a_single_hump_has_no_dip_and_the_fit_keeps_each_side_sum():
    assert mr.unimodal_dip([0, 1, 3, 5, 4, 2, 0]) == (0.0, None)
    d, at = mr.unimodal_dip([0, 4, 2, 5, 0])
    assert at == 2 and d == pytest.approx(0.5)
    x = [0.0, 4.0, 2.0, 5.0, 1.0]
    fit = mr.unimodal_fit(x)
    assert mr.unimodal_dip(fit)[0] == 0.0 and sum(fit) == pytest.approx(sum(x))


def test_a_slow_swing_with_a_dip_is_re_timed_to_one_hump_and_the_rest_is_bit_for_bit():
    frames, m = model_of()
    before = m.frames_at(1.0, None, m.corr)
    assert max(tip_speed_dips(before)) > mr.RETIME_DIP
    rec = finish(m)
    assert rec['applied'] and m.finish and set(m.finish) == {'hand_r'}
    after = m.frames_at(1.0, None, m.corr)
    for h in rec['retime']['r']['halves']:
        if h.get('applied'):
            assert h['shift_s'] <= mr.RETIME_MAX_SHIFT_S and h['max_deg'] <= mr.RETIME_MAX_DEG
            assert h['whole_tip_dip_after'] < h['whole_tip_dip']
    assert max(tip_speed_dips(after)) < 0.5 * max(tip_speed_dips(before))
    fin = m.finish['hand_r']
    for k in before:
        for b in before[k]:
            if k in fin and b in ('hand_r', 'weapon_r'):
                continue
            assert before[k][b][0] == after[k][b][0] and before[k][b][1] == after[k][b][1], (k, b)
    # the hand keeps its place: only its turn is re-timed
    for k in fin:
        assert max(abs(x - y) for x, y in zip(before[k]['hand_r'][0], after[k]['hand_r'][0])) < 1e-9
    # the written keys carry it, and the motion check's turns take it back out
    rot = m.rotations(1.0, m.corr)
    assert set(rot) == {b for b in ARM if b.endswith('_r')}
    turns = m.joint_turns(1.0, m.corr)
    k = sorted(fin, key=int)[len(fin) // 2]
    assert mr._rot_angle(ac.matrix_from_quat(turns['hand_r'][k])) == pytest.approx(mr._rot_angle(fin[k]), abs=1e-6)


def test_a_quick_half_swing_keeps_its_dip_and_nothing_is_touched():
    # 1.25 Hz: half swings of 0.4 s, a gesture's pace (the 93_03 Charleston's dips are all in half swings <= 0.43 s)
    frames, m = model_of(hz_r=1.25, dip_r=0.3)
    before = m.frames_at(1.0, None, m.corr)
    assert max(tip_speed_dips(before)) > mr.RETIME_DIP
    rec = finish(m)
    assert not rec['applied'] and m.finish is None
    assert all(not h['qualifies'] for h in rec['retime']['r']['halves'])
    assert m.frames_at(1.0, None, m.corr) == before


def test_a_swing_without_a_dip_and_both_switches_off_leave_the_arm_as_it_was():
    frames, m = model_of(dip_r=0.0)
    before = m.frames_at(1.0, None, m.corr)
    rec = finish(m, floor_clear=_floor(before) - 1.0)
    assert not rec['applied'] and m.finish is None and m.frames_at(1.0, None, m.corr) == before
    frames, m = model_of()
    rec = finish(m, retime=False, floor_clear=None)
    assert not rec['applied'] and m.finish is None and rec['retime'] == {} and rec['floor'] == {}


def _floor(frames, side='r'):
    c = mr.swing_clearance(frames, PARENTS, ROLES, [], [p for p in PROPS if p['side'] == side])
    return min(v for key, v in c.items() if key[2] == 'floor')


def test_the_floor_clearance_lifts_the_prop_where_it_is_short_and_only_around_there():
    frames, m = model_of(dip_r=0.0)
    before = m.frames_at(1.0, None, m.corr)
    low = _floor(before)
    want = low + 2.0
    rec = finish(m, retime=False, floor_clear=want)
    fl = rec['floor']['r']
    assert fl['applied'] and fl['met'] and fl['min_before_cm'] == pytest.approx(low, abs=1e-4)
    after = m.frames_at(1.0, None, m.corr)
    assert _floor(after) >= want - 1e-6
    assert fl['max_deg'] <= mr.FLOOR_MAX_DEG
    # frames far from any short frame keep their pose
    assert len(m.finish['hand_r']) < len(before)
    untouched = [k for k in before if k not in m.finish['hand_r']]
    assert untouched and all(before[k]['weapon_r'] == after[k]['weapon_r'] for k in untouched)


def test_a_floor_the_prop_never_comes_near_is_no_lift():
    frames, m = model_of(dip_r=0.0)
    low = _floor(m.frames_at(1.0, None, m.corr))
    rec = finish(m, retime=False, floor_clear=low - 1.0)
    assert not rec['applied'] and rec['floor']['r']['frames_short'] == 0 and rec['floor']['r']['met']


def test_a_carry_entry_takes_a_floor_clearance_with_a_why():
    clip = '/Game/Idle'
    assert mr.carry_floor_clear(clip) is None and mr.carry_floor_clear(None) is None
    assert mr.carry_floor_clear({'clip': clip, 'floor_clear_cm': 9, 'why': 'w'}) == 9.0
    assert mr.carry_entry({'clip': clip, 'floor_clear_cm': 9, 'aim_deg': 30, 'why': 'w'}) == (clip, None)
    for bad in ({'clip': clip, 'floor_clear_cm': 9}, {'clip': clip, 'floor_clear_cm': -1, 'why': 'w'},
                {'clip': clip, 'floor_clear_cm': 'x', 'why': 'w'}):
        with pytest.raises(ValueError):
            mr.carry_floor_clear(bad)
