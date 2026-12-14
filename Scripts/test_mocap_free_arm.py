"""#104: a free arm's rest pose (mocap_retarget.arm_rest_pose / free_arm_offsets), the arm pose measure
(arm_pose_measure) and the planted toes (toe_plant), on synthetic bodies and tracks; and the run's source toe fix."""
import math
import os

import pytest

import acclaim as ac
import mocap_retarget as mr

I3 = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
DT = 1.0 / 120.0

# A body standing along +Z, every bone's frame the component frame (identity rotations), arms hanging straight down
# beside a torso capsule and a hips capsule.
ROLES = {'pelvis': 'pelvis', 'spine': ['spine_01', 'spine_02', 'spine_03'], 'neck': 'neck_01', 'head': 'head',
         'clavicle_l': 'clavicle_l', 'clavicle_r': 'clavicle_r', 'upperarm_l': 'upperarm_l',
         'upperarm_r': 'upperarm_r', 'lowerarm_l': 'lowerarm_l', 'lowerarm_r': 'lowerarm_r', 'hand_l': 'hand_l',
         'hand_r': 'hand_r', 'thigh_l': 'thigh_l', 'thigh_r': 'thigh_r', 'calf_l': 'calf_l', 'calf_r': 'calf_r',
         'foot_l': 'foot_l', 'foot_r': 'foot_r', 'ball_l': 'ball_l', 'ball_r': 'ball_r'}
_T = {'pelvis': (None, [0.0, 0.0, 100.0]), 'spine_01': ('pelvis', [0.0, 0.0, 10.0]),
      'spine_02': ('spine_01', [0.0, 0.0, 10.0]), 'spine_03': ('spine_02', [0.0, 0.0, 15.0]),
      'neck_01': ('spine_03', [0.0, 0.0, 15.0]), 'head': ('neck_01', [0.0, 0.0, 10.0]),
      'thigh_l': ('pelvis', [10.0, 0.0, 0.0]), 'calf_l': ('thigh_l', [0.0, 0.0, -45.0]),
      'foot_l': ('calf_l', [0.0, 0.0, -45.0]), 'ball_l': ('foot_l', [0.0, 12.0, -8.0]),
      'thigh_r': ('pelvis', [-10.0, 0.0, 0.0]), 'calf_r': ('thigh_r', [0.0, 0.0, -45.0]),
      'foot_r': ('calf_r', [0.0, 0.0, -45.0]), 'ball_r': ('foot_r', [0.0, 12.0, -8.0])}
for _s, _x in (('l', 1.0), ('r', -1.0)):
    _T.update({'clavicle_' + _s: ('spine_03', [_x * 5.0, 0.0, 10.0]), 'upperarm_' + _s: ('clavicle_' + _s, [_x * 10.0, 0.0, 0.0]),
               'lowerarm_' + _s: ('upperarm_' + _s, [0.0, 0.0, -28.0]), 'hand_' + _s: ('lowerarm_' + _s, [0.0, 0.0, -24.0]),
               'middle_01_' + _s: ('hand_' + _s, [0.0, 0.0, -8.0]),
               'middle_02_' + _s: ('middle_01_' + _s, [0.0, 0.0, -4.0])})
PARENTS = {b: p for b, (p, _) in _T.items()}
ORDER = []
while len(ORDER) < len(_T):
    ORDER += [b for b, p in PARENTS.items() if b not in ORDER and (p is None or p in ORDER)]


def _q_axis(axis, deg):
    n = math.sqrt(sum(c * c for c in axis))
    return mr._axis_angle_q([c / n for c in axis], math.radians(deg))


def _ref(wrist_out_deg=0.0, apose_deg=0.0, elbow_deg=0.0):
    """ref_local {bone: (t, R)}: each hand bent outward by wrist_out_deg about the forward (Y) axis, each upper arm
    out by apose_deg (an A-pose), each elbow bent forward by elbow_deg."""
    out = {b: (list(t), [list(r) for r in I3]) for b, (_, t) in _T.items()}
    for s, x in (('l', 1.0), ('r', -1.0)):
        # +Y rotation takes -Z toward -X: the left hand (outward +X) turns by -deg about +Y
        out['hand_' + s] = (out['hand_' + s][0], [list(r) for r in ac.matrix_from_quat(_q_axis([0, 1, 0], -x * wrist_out_deg))])
        out['upperarm_' + s] = (out['upperarm_' + s][0], [list(r) for r in ac.matrix_from_quat(_q_axis([0, 1, 0], -x * apose_deg))])
        out['lowerarm_' + s] = (out['lowerarm_' + s][0], [list(r) for r in ac.matrix_from_quat(_q_axis([1, 0, 0], elbow_deg))])
    return out


def _cap(name, owner, translation, axis_quat_xyzw, length, radius, role='body'):
    return {'type': 'capsule', 'name': name, 'owner': owner, 'role': role, 'radius_cm': radius,
            'local': {'translation': translation, 'rotation_xyzw': axis_quat_xyzw, 'length_cm': length,
                      'radius_cm': radius}}


_Z = [0.0, 0.0, 0.0, 1.0]
_X = [0.0, math.sin(math.pi / 4), 0.0, math.cos(math.pi / 4)]        # the capsule's Z axis turned onto X


def _profile(hips_radius=10.0, margin=1.0):
    return {'colliders': {'margin_cm': margin, 'shapes': [
        _cap('torso', 'spine_03', [0.0, 0.0, 0.0], _Z, 24.0, 11.0),
        _cap('hips', 'pelvis', [0.0, 0.0, 0.0], _X, 16.0, hips_radius),
        _cap('lowerarm_l', 'lowerarm_l', [0.0, 0.0, -12.0], _Z, 20.0, 4.0),
        _cap('lowerarm_r', 'lowerarm_r', [0.0, 0.0, -12.0], _Z, 20.0, 4.0)]}}


def _seg_angle_from_down(frame, a, b):
    d = [frame[b][0][i] - frame[a][0][i] for i in range(3)]
    n = math.sqrt(sum(c * c for c in d))
    return math.degrees(math.acos(-d[2] / n))


# --- the free arm's rest pose ------------------------------------------------------------------------------------

def test_the_free_arms_are_the_hands_without_a_held_prop():
    assert mr.free_arm_sides(ROLES, []) == ['l', 'r']
    assert mr.free_arm_sides(ROLES, [{'bone': 'weapon', 'side': 'r'}]) == ['l']     # a one-handed armed body
    assert mr.free_arm_sides(ROLES, [{'bone': 'a', 'side': 'l'}, {'bone': 'b', 'side': 'r'}]) == []
    assert mr.free_arm_sides(dict(ROLES, lowerarm_l=None), []) == ['r']           # no forearm: no arm to pose


def test_the_rest_straightens_the_wrist_and_turns_the_arm_out_by_the_least_angle_that_clears_the_body():
    prof = _profile()
    frame = mr.pose_globals(_ref(30.0), PARENTS, ORDER)
    for s, x in (('l', 1.0), ('r', -1.0)):
        before = mr.arm_body_clearance({'0': frame}, PARENTS, ROLES, prof, s)['0'][0]
        assert before < 1.0                                            # the hanging arm is into the hips capsule
        out, rec = mr.arm_rest_pose(frame, PARENTS, ROLES, prof, s)
        assert rec['wrist_deg'] == pytest.approx(30.0, abs=1e-6)
        # the hand's axis now lies along the forearm, and its descendants rode with it
        fore = [out['hand_' + s][0][i] - out['lowerarm_' + s][0][i] for i in range(3)]
        axis = [out['middle_01_' + s][0][i] - out['hand_' + s][0][i] for i in range(3)]
        assert mr._vec_angle([c / mr._norm(fore) for c in fore], [c / mr._norm(axis) for c in axis]) < 1e-6
        # the upper arm turned out (away from the body's middle) by out_deg, the least on the step grid that clears
        assert 0.0 < rec['out_deg'] < mr.REST_MAX_DEG and rec['cleared'] and rec['clear_cm'] >= prof['colliders']['margin_cm']
        assert _seg_angle_from_down(out, 'upperarm_' + s, 'lowerarm_' + s) == pytest.approx(rec['out_deg'], abs=1e-6)
        assert (out['lowerarm_' + s][0][0] - frame['lowerarm_' + s][0][0]) * x > 0            # outward
        less, _ = mr.arm_rest_pose(frame, PARENTS, ROLES, prof, s, most=rec['out_deg'] - mr.REST_STEP_DEG)
        assert mr.arm_body_clearance({'0': less}, PARENTS, ROLES, prof, s)['0'][0] < prof['colliders']['margin_cm']
        # the shoulder stays where it is, and nothing off the arm moves
        assert out['upperarm_' + s][0] == frame['upperarm_' + s][0]
        assert all(out[b] == frame[b] for b in frame if mr._arm_side(b, PARENTS, ROLES) != s or b.startswith('clav'))


def test_an_arm_already_clear_of_the_body_is_not_turned_and_one_no_turn_clears_is_reported():
    frame = mr.pose_globals(_ref(0.0), PARENTS, ORDER)
    out, rec = mr.arm_rest_pose(frame, PARENTS, ROLES, _profile(hips_radius=1.0), 'l')
    assert rec['out_deg'] == 0.0 and rec['cleared'] and rec['wrist_deg'] == pytest.approx(0.0, abs=1e-6)
    assert all(out[b][0] == pytest.approx(frame[b][0]) for b in frame)
    out, rec = mr.arm_rest_pose(frame, PARENTS, ROLES, _profile(hips_radius=25.0), 'l')
    assert rec['cleared'] is False and rec['out_deg'] <= mr.REST_MAX_DEG and 'no turn' in rec['reason']
    no_caps = {'colliders': {'margin_cm': 1.0, 'shapes': []}}
    out, rec = mr.arm_rest_pose(mr.pose_globals(_ref(20.0), PARENTS, ORDER), PARENTS, ROLES, no_caps, 'l')
    assert rec['out_deg'] == 0.0 and rec['wrist_deg'] == pytest.approx(20.0) and rec['problems'] == ['no_forearm_capsule']


def _vec(pose, a, b):
    d = [pose[b][0][i] - pose[a][0][i] for i in range(3)]
    return [c / mr._norm(d) for c in d]


def test_the_rest_is_made_from_the_body_alone_hung_from_its_reference_and_turned_out_just_clear_of_the_torso():
    ref = _ref(25.0, apose_deg=45.0, elbow_deg=12.0)                 # the body's reference stance: an A-pose
    prof = _profile()
    legs = {'thigh_l': [0.9998, 0.02, 0.0, 0.0]}
    offs, rec = mr.free_arm_offsets(ref, PARENTS, ORDER, ROLES, dict(legs), prof, ['l'])
    assert offs['thigh_l'] == legs['thigh_l']                                    # every other bone keeps its offset
    assert not any(b.endswith('_r') and b in offs for b in mr.arm_bones(ROLES, PARENTS))   # the right arm untouched
    r = rec['l']
    assert set(rec) == {'l'} and r['hung_deg'] == pytest.approx(45.0, abs=1e-6)
    assert r['wrist_deg'] == pytest.approx(25.0, abs=1e-6) and r['cleared'] and 0.0 < r['out_deg'] < mr.REST_MAX_DEG
    pose = mr.pose_globals(ref, PARENTS, ORDER, offs)
    # the wrist straight, the reference's elbow kept, the upper arm out_deg from the torso's axis in its frontal plane
    assert mr._vec_angle(_vec(pose, 'lowerarm_l', 'hand_l'), _vec(pose, 'hand_l', 'middle_01_l')) < 1e-5
    assert mr._vec_angle(_vec(pose, 'upperarm_l', 'lowerarm_l'), _vec(pose, 'lowerarm_l', 'hand_l')) == \
        pytest.approx(12.0, abs=1e-6)
    up = _vec(pose, 'upperarm_l', 'lowerarm_l')
    assert math.degrees(math.atan2(up[0], -up[2])) == pytest.approx(r['out_deg'], abs=1e-6) and abs(up[1]) < 1e-9
    # just clear: the torso clears by the margin at out_deg, not one step less
    torso = mr.torso_profile(prof, PARENTS, ROLES)
    assert mr.arm_body_clearance({'0': pose}, PARENTS, ROLES, torso, 'l')['0'][0] >= 1.0 - 1e-9
    less, _ = mr.arm_rest_pose(mr.pose_globals(ref, PARENTS, ORDER), PARENTS, ROLES, torso, 'l', hang=True,
                               most=r['out_deg'] - mr.REST_STEP_DEG)
    assert mr.arm_body_clearance({'0': less}, PARENTS, ROLES, torso, 'l')['0'][0] < 1.0


def test_the_rest_is_the_same_on_every_take_and_symmetric_on_a_symmetric_body():
    ref = _ref(25.0, apose_deg=45.0, elbow_deg=12.0)
    prof = _profile()
    # two takes: different source rest directions give different retarget offsets on the spine and the arms
    take_a = {'spine_02': list(_q_axis([1, 0, 0], 8.0)), 'upperarm_l': list(_q_axis([0, 1, 0], 30.0)),
              'clavicle_r': list(_q_axis([0, 0, 1], 5.0))}
    take_b = {'spine_02': list(_q_axis([1, 0, 0], -3.0)), 'lowerarm_l': list(_q_axis([1, 0, 0], 40.0)),
              'hand_r': list(_q_axis([0, 1, 0], 20.0))}
    offs_a, rec_a = mr.free_arm_offsets(ref, PARENTS, ORDER, ROLES, take_a, prof, ['l', 'r'])
    offs_b, rec_b = mr.free_arm_offsets(ref, PARENTS, ORDER, ROLES, take_b, prof, ['l', 'r'])
    arm = mr.arm_bones(ROLES, PARENTS)
    assert rec_a == rec_b and {b: offs_a[b] for b in arm} == {b: offs_b[b] for b in arm}
    assert offs_a['spine_02'] != offs_b['spine_02']                  # the take's spine is still the take's
    # on the chest: the arm sits the same whatever the spine does
    pa, pb = (mr.pose_globals(ref, PARENTS, ORDER, o) for o in (offs_a, offs_b))
    assert pa['upperarm_l'] != pb['upperarm_l']                      # the arm moved with the chest in the world
    for b in ('lowerarm_l', 'hand_l', 'middle_01_r'):
        assert _in_chest(pa, b) == pytest.approx(_in_chest(pb, b), abs=1e-9)
    assert rec_a['l']['out_deg'] == rec_a['r']['out_deg'] and rec_a['l']['wrist_deg'] == pytest.approx(
        rec_a['r']['wrist_deg'], abs=1e-9)


def _in_chest(pose, bone):
    """bone's position in the chest's (spine_03's) frame."""
    p, r = pose['spine_03']
    return ac.mat_vec(ac.transpose([list(x) for x in r]), [pose[bone][0][i] - p[i] for i in range(3)])


def test_an_accessory_capsule_is_not_the_body_and_an_arm_the_torso_does_not_push_is_not_padded():
    ref = _ref(0.0, apose_deg=45.0)
    prof = _profile()
    _, base = mr.free_arm_offsets(ref, PARENTS, ORDER, ROLES, {}, prof, ['l'])
    # a tail's collider copy on the waist, wider than the hips (its role 'rest', a secondary chain's): ignored
    tail = _profile()
    tail['colliders']['shapes'].append(dict(_cap('rest_tail_waist', 'pelvis', [0.0, 0.0, 0.0], _X, 30.0, 10.0,
                                                 role='rest'), for_chain='tail'))
    _, with_tail = mr.free_arm_offsets(ref, PARENTS, ORDER, ROLES, {}, tail, ['l'])
    assert with_tail == base
    # the same capsule as the body's own does push the arm out: the role decides, not the name
    wide = _profile()
    wide['colliders']['shapes'].append(_cap('rest_tail_waist', 'pelvis', [0.0, 0.0, 0.0], _X, 30.0, 10.0))
    _, pushed = mr.free_arm_offsets(ref, PARENTS, ORDER, ROLES, {}, wide, ['l'])
    assert pushed['l']['out_deg'] > base['l']['out_deg']
    # a thigh capsule is not the torso
    thigh = _profile()
    thigh['colliders']['shapes'].append(_cap('thigh_l', 'thigh_l', [0.0, 0.0, -20.0], _Z, 40.0, 20.0))
    assert mr.free_arm_offsets(ref, PARENTS, ORDER, ROLES, {}, thigh, ['l'])[1] == base
    # a slim torso: the arm hangs, a turn under REST_SMALL_DEG is said so, nothing is added to reach it
    slim = _profile(hips_radius=3.0)
    _, small = mr.free_arm_offsets(ref, PARENTS, ORDER, ROLES, {}, slim, ['l'])
    assert small['l']['out_deg'] < mr.REST_SMALL_DEG and small['l']['small'] is True
    assert 'none added' in small['l']['reason'] and base['l']['small'] is (base['l']['out_deg'] < mr.REST_SMALL_DEG)


def test_a_torso_capsule_holding_the_shoulder_is_not_cleared_by_the_rest_nor_the_measure():
    # round 22: a chest capsule fitted around the shoulder girdle (radius past the shoulder joint) pinned the rest at
    # REST_MAX_DEG; the rest and the measure now leave out a capsule the arm's own shoulder sits inside
    ref = _ref(0.0, apose_deg=45.0)
    base_off, base = mr.free_arm_offsets(ref, PARENTS, ORDER, ROLES, {}, _profile(), ['l', 'r'])
    chest = _profile()
    chest['colliders']['shapes'].append(_cap('torso_spine_03', 'spine_03', [0.0, 0.0, 5.0], _Z, 16.0, 26.0))
    frame = mr.pose_globals(ref, PARENTS, ORDER)
    for s in 'lr':
        assert mr.shoulder_capsules(frame, PARENTS, ROLES, chest, s) == ['torso_spine_03']
        assert mr.shoulder_capsules(frame, PARENTS, ROLES, _profile(), s) == []
    offs, rec = mr.free_arm_offsets(ref, PARENTS, ORDER, ROLES, {}, chest, ['l', 'r'])
    for s in 'lr':
        assert rec[s]['shoulder_in'] == ['torso_spine_03'] and rec[s]['cleared']
        assert rec[s]['out_deg'] == base[s]['out_deg'] and rec[s]['against'] == base[s]['against']
    assert offs == base_off
    # the same capsule on a body whose shoulder is outside it (a narrower one) still pushes the arm
    narrow = _profile()
    narrow['colliders']['shapes'].append(_cap('torso_spine_03', 'spine_03', [0.0, 0.0, -10.0], _Z, 4.0, 17.0))
    assert mr.shoulder_capsules(frame, PARENTS, ROLES, narrow, 'l') == []
    assert mr.free_arm_offsets(ref, PARENTS, ORDER, ROLES, {}, narrow, ['l'])[1]['l']['out_deg'] > base['l']['out_deg']
    # the measure reads the same clearance with and without the capsule that holds the shoulder
    posed = mr.pose_globals(ref, PARENTS, ORDER, base_off)
    for s in 'lr':
        assert mr.arm_body_clearance({'0': posed}, PARENTS, ROLES, chest, s) == \
            mr.arm_body_clearance({'0': posed}, PARENTS, ROLES, _profile(), s)
    # every torso capsule holding the shoulder (#117: round 23 dropped them all and said no_torso_capsule without
    # measuring): the arm past where it leaves the capsule is measured, already clear of it, so not turned
    only = {'colliders': {'margin_cm': 1.0, 'shapes': [s for s in chest['colliders']['shapes']
                                                       if s['name'] in ('torso_spine_03', 'lowerarm_l', 'lowerarm_r')]}}
    _, rec = mr.arm_rest_pose(frame, PARENTS, ROLES, only, 'l', hang=True)
    assert rec['problems'] == [] and rec['out_deg'] == 0.0 and rec['shoulder_in'] == ['torso_spine_03']
    assert rec['against'] == 'torso_spine_03' and rec['clear_cm'] >= 1.0 and rec['excused_stations'] > 0


FALLBACK_BODY = {'source': 'shapes', 'reason': mr.ARM_BODY_FALLBACK, 'incomplete': {}, 'evidence': {}}
OWN_BODY = {'source': 'body_shapes', 'reason': None, 'incomplete': {}, 'evidence': {}}


def test_the_arm_clears_the_bodys_own_shapes_whatever_the_chains_collide_with():
    # #120: colliders.shapes is the dynamics solver's list (what some secondary chain collides with); the arm reads
    # colliders.body_shapes, and only a profile without it falls back to shapes, saying so
    ref = _ref(0.0, apose_deg=45.0)
    frame = mr.pose_globals(ref, PARENTS, ORDER)
    body = _profile()['colliders']['shapes']
    offs, base = mr.free_arm_offsets(ref, PARENTS, ORDER, ROLES, {}, _profile(), ['l', 'r'])
    assert base['l']['body'] == FALLBACK_BODY
    # chains that collide with nothing: no shapes at all, the full body in body_shapes, the same rest
    bare = {'colliders': {'margin_cm': 1.0, 'shapes': [], 'body_shapes': body}}
    got_offs, got = mr.free_arm_offsets(ref, PARENTS, ORDER, ROLES, {}, bare, ['l', 'r'])
    assert got_offs == offs
    for s in 'lr':
        assert got[s]['body'] == OWN_BODY and got[s]['problems'] == []
        assert {k: got[s][k] for k in ('out_deg', 'cleared', 'against')} == \
            {k: base[s][k] for k in ('out_deg', 'cleared', 'against')}
        assert mr.arm_body_clearance({'0': frame}, PARENTS, ROLES, bare, s) == \
            mr.arm_body_clearance({'0': frame}, PARENTS, ROLES, _profile(), s)
    assert mr.arm_body_bones(bare) == mr.arm_body_bones(_profile()) == ['lowerarm_l', 'lowerarm_r', 'pelvis', 'spine_03']
    assert mr.arm_capsules_missing(bare, PARENTS, ROLES, 'l') is None
    # the view is the readers' only change: a view of a view is itself, and the carried arms' list is still shapes
    view = mr.arm_body_view(bare)
    assert mr.arm_body_view(view) == view and 'body_shapes' not in view['colliders']
    assert mr.swing_capsules(bare) == []


def test_a_body_missing_a_segment_is_a_problem_not_a_smaller_body():
    # review of 29ee9ea: the mere presence of body_shapes selected it, empty or short. A partial intake (the hips not
    # measured, a shape with no owner transform) must say so wherever the arm is read
    ref = _ref(0.0, apose_deg=45.0)
    frame = mr.pose_globals(ref, PARENTS, ORDER)
    shapes = _profile()['colliders']['shapes']
    torso, hips = (dict(s, segment=s['name']) for s in shapes[:2])
    unplaced = {k: v for k, v in hips.items() if k != 'local'}
    cases = {
        'missing': {'body_shapes': [torso] + shapes[2:], 'body_segments': ['torso', 'hips'],
                    'body_missing': {'hips': 'not measured'}},
        'unplaced': {'body_shapes': [torso, unplaced] + shapes[2:], 'body_segments': ['torso', 'hips']},
        'absent': {'body_shapes': [torso] + shapes[2:], 'body_segments': ['torso', 'hips']},
        'empty': {'body_shapes': []}}
    for name, extra in cases.items():
        prof = {'colliders': dict({'margin_cm': 1.0, 'shapes': shapes}, **extra)}
        view = mr.arm_body_view(prof)
        bad = view['colliders']['arm_body']['incomplete']
        assert bad and view['colliders']['arm_body']['reason'].startswith(mr.ARM_BODY_INCOMPLETE), name
        if name != 'empty':
            assert 'hips' in bad, name
            assert all('local' in s for s in view['colliders']['shapes'])        # an unplaced shape is not read
        assert mr.arm_body_problems(prof) == [mr.ARM_BODY_INCOMPLETE]
        _, rec = mr.arm_rest_pose(frame, PARENTS, ROLES, mr.torso_profile(prof, PARENTS, ROLES), 'l')
        assert mr.ARM_BODY_INCOMPLETE in rec['problems'], name
        got = mr.arm_pose_measure({'0': frame}, PARENTS, ROLES, prof)
        assert all(mr.ARM_BODY_INCOMPLETE in a['problems'] for a in got['arms'].values()), name
    # a segment measured with no vertex on it (Aurora's 5.9 cm spine_02) has no surface to miss: complete
    novert = {'colliders': {'margin_cm': 1.0, 'shapes': shapes, 'body_shapes': [torso] + shapes[2:],
                            'body_segments': ['torso', 'hips'], 'body_empty': {'hips': 'no vertex on it (0 samples)'}}}
    assert mr.arm_body_problems(novert) == [] and mr.arm_body_view(novert)['colliders']['arm_body']['incomplete'] == {}
    # the run's write check fails on it
    frames, rest_local, axes, prof, _ = _bumped()
    short = {'colliders': {'margin_cm': 1.0, 'shapes': [], 'body_shapes': prof['colliders']['shapes'],
                           'body_missing': {'hips': 'not measured'}}}
    _, rec = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, axes, ['l'], profile=short)
    assert mr.ARM_BODY_INCOMPLETE in rec['l']['clearance']['problems']
    assert rec['l']['body']['incomplete'] == {'hips': 'not measured'}


def test_a_chest_proxy_wider_than_the_trunk_below_the_armpit_neither_pushes_the_rest_nor_eases_the_turn():
    # Phase's chest capsule (26 cm: a backpack and a hood on spine_03) in shapes; body_shapes has the trunk the arm
    # passes. The rest and the own-axis ease read body_shapes: the wide proxy moves neither.
    ref = _ref(0.0, apose_deg=45.0)
    base_offs, base = mr.free_arm_offsets(ref, PARENTS, ORDER, ROLES, {}, _profile(), ['l'])
    proxy = _cap('torso_spine_03', 'spine_03', [0.0, 0.0, -10.0], _Z, 4.0, 17.0)   # outside the shoulder, round the arm
    wide = _profile()
    wide['colliders']['shapes'].append(proxy)
    assert mr.free_arm_offsets(ref, PARENTS, ORDER, ROLES, {}, wide, ['l'])[1]['l']['out_deg'] > base['l']['out_deg']
    fitted = _profile()
    fitted['colliders']['body_shapes'] = list(fitted['colliders']['shapes'])
    fitted['colliders']['shapes'] = fitted['colliders']['shapes'] + [proxy]
    offs, rec = mr.free_arm_offsets(ref, PARENTS, ORDER, ROLES, {}, fitted, ['l'])
    assert offs == base_offs and rec['l']['out_deg'] == base['l']['out_deg']
    # ...and the same proxy in body_shapes does push it: the list read decides, not its presence
    both = _profile()
    both['colliders']['body_shapes'] = both['colliders']['shapes'] + [proxy]
    assert mr.free_arm_offsets(ref, PARENTS, ORDER, ROLES, {}, both, ['l'])[1]['l']['out_deg'] > base['l']['out_deg']
    # the ease: the bump on the own-axis hand is in shapes only (the solver's list), not the body: no ease
    frames, rest_local, axes, prof, fixed = _bumped()
    caps = prof['colliders']['shapes']
    split = {'colliders': {'margin_cm': 1.0, 'shapes': caps, 'body_shapes': caps[1:] + [_far_ball()]}}
    model, rec = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, axes, ['l'], profile=split)
    assert rec['l']['attenuation']['frames'] == 0 and model.frames_at({'l': 1.0, 'r': 1.0}) == fixed
    assert rec['l']['body'] == OWN_BODY
    # positive control: the bump in body_shapes and not in shapes is eased (an ease that skipped whenever body_shapes
    # exists would pass the half above)
    flip = {'colliders': {'margin_cm': 1.0, 'shapes': caps[1:] + [_far_ball()], 'body_shapes': caps}}
    model, rec = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, axes, ['l'], profile=flip)
    assert rec['l']['attenuation']['frames'] > 0 and model.frames_at({'l': 1.0, 'r': 1.0}) != fixed


def _far_ball():
    """a body capsule nowhere near the arm (a torso to measure by, which never binds)"""
    return _cap('far', 'pelvis', [0.0, -200.0, 0.0], _Z, 0.0, 1.0)


def test_the_ease_still_catches_a_body_shape_no_chain_collides_with():
    # the bump is the body's (body_shapes) and no chain collides with anything (shapes empty): still eased
    frames, rest_local, axes, prof, _ = _bumped()
    bare = {'colliders': {'margin_cm': 1.0, 'shapes': [], 'body_shapes': prof['colliders']['shapes']}}
    before = mr.arm_body_clearance(frames, PARENTS, ROLES, bare, 'l')
    model, rec = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, axes, ['l'], profile=bare)
    assert rec['l']['attenuation']['frames'] > 0 and rec['l']['attenuation']['weights']['6'] < 1.0
    after = mr.arm_body_clearance(model.frames_at({'l': 1.0, 'r': 1.0}), PARENTS, ROLES, bare, 'l')
    for k in frames:
        assert after[k][0] >= min(1.0, before[k][0]) - 1e-6, k


def test_the_arm_pose_measure_reads_the_body_shapes_numerically():
    # the same pose against a 10 cm hips capsule (the solver's) and a 6 cm one (the body's): the measure reads the
    # body's, 4 cm further from the arm
    frame = mr.pose_globals(_ref(0.0), PARENTS, ORDER)
    solver, body = _profile(hips_radius=10.0), _profile(hips_radius=6.0)
    both = {'colliders': dict(solver['colliders'], body_shapes=body['colliders']['shapes'])}
    got = mr.arm_pose_measure({'0': frame}, PARENTS, ROLES, both)
    old = mr.arm_pose_measure({'0': frame}, PARENTS, ROLES, solver)
    assert got['body'] == OWN_BODY and old['body'] == FALLBACK_BODY
    for s in 'lr':
        c, o = got['arms'][s]['clearance_cm'], old['arms'][s]['clearance_cm']
        assert c['against'] == o['against'] == 'hips'
        assert c['min'] == pytest.approx(o['min'] + 4.0, abs=1e-3)
        assert c['min'] == pytest.approx(mr.arm_pose_measure({'0': frame}, PARENTS, ROLES, body)['arms'][s]
                                         ['clearance_cm']['min'], abs=1e-9)


def _chest(radius, margin=1.0):
    """a chest capsule on spine_03 that holds both shoulders (15 cm off its axis), the forearm capsules, nothing
    else: every torso capsule of this body holds the shoulder (#117)"""
    return {'colliders': {'margin_cm': margin, 'shapes': [
        _cap('chest', 'spine_03', [0.0, 0.0, 5.0], _Z, 16.0, radius),
        _cap('lowerarm_l', 'lowerarm_l', [0.0, 0.0, -12.0], _Z, 20.0, 4.0),
        _cap('lowerarm_r', 'lowerarm_r', [0.0, 0.0, -12.0], _Z, 20.0, 4.0)]}}


def _across(deg=120.0):
    """the reference with the left upper arm 20 deg out and its elbow bent `deg` inward (about +Y: the forearm toward
    -X, up): the hand across the belly, back inside a chest capsule the arm has left at the elbow"""
    ref = _ref(0.0, apose_deg=20.0)
    ref['lowerarm_l'] = (ref['lowerarm_l'][0], [list(r) for r in ac.matrix_from_quat(_q_axis([0, 1, 0], deg))])
    return mr.pose_globals(ref, PARENTS, ORDER)


def test_a_forearm_and_hand_back_inside_a_capsule_that_holds_the_shoulder_are_measured():
    # #117 (1): holding the shoulder says something about the pivot only; past where the arm leaves the capsule its
    # forearm and hand are tested against it like any other
    prof = _chest(17.0)
    prof['colliders']['shapes'].append(_cap('hips', 'pelvis', [0.0, 0.0, 0.0], _X, 16.0, 10.0))
    frame = _across()
    assert mr.shoulder_capsules(frame, PARENTS, ROLES, prof, 'l') == ['chest']
    got = mr.arm_body_clearance({'0': frame}, PARENTS, ROLES, prof, 'l')
    assert got['0'][1] == 'chest' and got['0'][0] < -5.0              # the hand is across the belly, in the chest
    m = mr.arm_pose_measure({'0': frame}, PARENTS, ROLES, prof)['arms']['l']['clearance_cm']
    assert m['against'] == 'chest' and m['min'] < -5.0 and m['frames_under_margin'] == 1


def test_a_rest_whose_every_torso_capsule_holds_the_shoulder_still_clears_the_arm_past_where_it_leaves_them():
    # #117 (2): one trunk-long capsule, the body's only one, holds the shoulder (2 cm in); the hanging forearm runs
    # down inside it, no further off its axis than the shoulder, 6 cm into it: the arm is turned out until it
    # clears the 3 cm margin, not left hanging with nothing measured
    frame = mr.pose_globals(_ref(0.0, apose_deg=45.0), PARENTS, ORDER)
    trunk = _chest(17.0, margin=3.0)
    trunk['colliders']['shapes'][0] = _cap('chest', 'spine_03', [0.0, 0.0, -15.0], _Z, 50.0, 17.0)
    out, rec = mr.arm_rest_pose(frame, PARENTS, ROLES, trunk, 'l', hang=True)
    assert rec['shoulder_in'] == ['chest'] and rec['problems'] == []
    assert rec['from_cm'] == pytest.approx(-6.0, abs=0.01) and rec['against'] == 'chest'
    assert 0.0 < rec['out_deg'] < mr.REST_MAX_DEG and rec['cleared'] and rec['clear_cm'] >= 3.0
    assert rec['excused_stations'] > 0                  # turned out, the arm crosses the surface on its way out
    # the short chest the hanging arm leaves (the round-22 case): excused on the way out, then measured clear
    _, rec = mr.arm_rest_pose(frame, PARENTS, ROLES, _chest(17.0, margin=3.0), 'l', hang=True)
    assert rec['shoulder_in'] == ['chest'] and rec['problems'] == [] and rec['out_deg'] == 0.0
    assert rec['against'] == 'chest' and rec['clear_cm'] >= 3.0 and rec['excused_stations'] > 0


def _buried(hips_gap=None):
    """a chest capsule (radius 25, long, its axis 10 cm from the left shoulder) that holds the whole left arm bent 30
    deg forward: its forearm and hand stations 10..19 cm off the axis, each further out than the one before, none
    out of it; with hips_gap, a small hips capsule that far from the hand's last station"""
    hung = mr.pose_globals(_ref(0.0, elbow_deg=30.0), PARENTS, ORDER)
    shapes = [_cap('chest', 'spine_03', [5.0, 0.0, -25.0], _Z, 70.0, 25.0),
              _cap('lowerarm_l', 'lowerarm_l', [0.0, 0.0, -12.0], _Z, 20.0, 3.0),
              _cap('lowerarm_r', 'lowerarm_r', [0.0, 0.0, -12.0], _Z, 20.0, 3.0)]
    if hips_gap is not None:
        tip = mr._arm_stations(hung, [p for p in mr.arm_parts({'colliders': {'shapes': shapes}}, ROLES, PARENTS,
                                                               {'0': hung}) if p['side'] == 'l'])[-1][0]
        shapes.append(_cap('hips', 'pelvis', [tip[0] + 3.0 + hips_gap + 4.0, tip[1], tip[2] - 100.0], _Z, 1.0, 4.0))
    return hung, {'colliders': {'margin_cm': 1.0, 'shapes': shapes}}


def test_an_arm_that_never_leaves_the_capsule_holding_its_shoulder_is_measured_inside_it():
    # review of f41d6f2 (1): moving outward is not leaving. The leaving run is excused only once a station past it
    # is clear of the capsule; an arm that ends still inside is measured there, and the rest turns it out
    hung, prof = _buried(hips_gap=5.0)
    caps = mr.body_capsules(prof, PARENTS, ROLES)
    parts = [p for p in mr.arm_parts(prof, ROLES, PARENTS, {'0': hung}) if p['side'] == 'l']
    chest = [c for c in caps if c[0] == 'chest']
    (gap, against), ex = mr.arm_capsule_gaps(hung, PARENTS, ROLES, chest, parts, 'l', 1.0)
    assert against == 'chest' and gap < -5.0 and not ex                 # buried: measured, nothing excused
    _, rec = mr.arm_rest_pose(hung, PARENTS, ROLES, prof, 'l')
    assert rec['from_cm'] < -5.0 and rec['out_deg'] > 0.0               # turned out of the chest, not left at 0
    m = mr.arm_pose_measure({'0': hung}, PARENTS, ROLES, prof)['arms']['l']['clearance_cm']
    assert m['against'] == 'chest' and m['min'] < -5.0 and m['frames_unmeasured'] == 0


def test_a_capsule_that_holds_the_whole_arm_is_measured_as_penetration_frame_by_frame():
    # #117 (3), with review (1): an arm wholly inside the capsule holding its shoulder is a penetration, measured
    # on every frame; an arm that leaves it has its way out excused, counted, and the rest measured
    hung = mr.pose_globals(_ref(0.0), PARENTS, ORDER)
    whole = _chest(60.0)                                              # holds the shoulder, the forearm and the hand
    got = mr.arm_body_clearance({'0': hung}, PARENTS, ROLES, whole, 'l')
    assert got['0'][1] == 'chest' and got['0'][0] < -20.0
    _, rec = mr.arm_rest_pose(hung, PARENTS, ROLES, whole, 'l', hang=True)
    assert rec['problems'] == ['not_clear_at_max'] and rec['out_deg'] == mr.REST_MAX_DEG
    out = mr.pose_globals(_ref(0.0, apose_deg=90.0), PARENTS, ORDER)       # the arm held out level: it leaves
    c = mr.arm_pose_measure({'0': hung, '1': out}, PARENTS, ROLES, whole)['arms']['l']['clearance_cm']
    assert (c['frames'], c['frames_unmeasured'], c['frame']) == (2, 0, 0) and c['min'] < -20.0
    assert c['excused_stations'] > 0 and c['frames_excusing'] == 1


def test_overlapping_capsules_holding_the_shoulder_excuse_each_station_once():
    # review (6): a station excused against two capsules is one station
    ref = _ref(0.0, apose_deg=45.0)
    frame = mr.pose_globals(ref, PARENTS, ORDER, mr.free_arm_offsets(ref, PARENTS, ORDER, ROLES, {}, _profile(),
                                                                     ['l', 'r'])[0])        # its rest, leaving the chest
    one = _chest(26.0)
    two = _chest(26.0)
    two['colliders']['shapes'].append(_cap('chest2', 'spine_03', [0.0, 0.0, 5.0], _Z, 16.0, 26.0))
    ex1, ex2 = {}, {}
    mr.arm_body_clearance({'0': frame}, PARENTS, ROLES, one, 'l', ex1)
    mr.arm_body_clearance({'0': frame}, PARENTS, ROLES, two, 'l', ex2)
    assert ex1['0'] > 0 and ex2 == ex1


def test_the_forearm_stations_run_along_the_capsule_from_its_elbow_end():
    # review (8): the stations keep their order along the capsule (its end nearer the elbow first), not a sort by
    # distance from the elbow, which interleaves a capsule centred on the joint
    frame = mr.pose_globals(_ref(0.0), PARENTS, ORDER)
    for shift in (-12.0, -2.0):                                      # the capsule from the elbow down; across it
        prof = {'colliders': {'shapes': [_cap('lowerarm_l', 'lowerarm_l', [0.0, 0.0, shift], _Z, 20.0, 4.0)]}}
        parts = [p for p in mr.arm_parts(prof, ROLES, PARENTS, {'0': frame}) if p['side'] == 'l']
        st = [p for p, _ in mr._arm_stations(frame, parts)]
        fore = st[:mr.PROP_SAMPLES]
        steps = [math.dist(fore[i], fore[i + 1]) for i in range(len(fore) - 1)]
        assert steps == pytest.approx([steps[0]] * len(steps)), shift
        assert fore[0][2] > fore[-1][2]                              # from the elbow end down the forearm


def test_one_frame_missing_a_capsule_bone_keeps_the_frames_measured_and_the_codes_say_which_failure():
    # review (6): a capsule bone missing on one frame does not throw away the others; no body capsule and nothing
    # measured are two problems
    frame = mr.pose_globals(_ref(0.0), PARENTS, ORDER)
    prof = _profile()
    prof['colliders']['shapes'].append(_cap('belly', 'belly_bone', [0.0, 0.0, 0.0], _Z, 1.0, 1.0))
    parents = dict(PARENTS, belly_bone='spine_01')
    with_belly = dict(frame, belly_bone=([0.0, 50.0, 110.0], I3))
    m = mr.arm_pose_measure({'0': with_belly, '1': frame}, parents, ROLES, prof)['arms']['l']
    c = m['clearance_cm']
    assert c['min'] is not None and c['frame'] == 0 and c['frames_unsampled'] == 1 and 'not sampled' in c['error']
    assert mr.ARM_UNMEASURED not in m['problems']
    none = mr.arm_pose_measure({'0': frame}, parents, ROLES, prof)['arms']['l']
    assert mr.ARM_UNMEASURED in none['problems'] and mr.ARM_NO_TORSO not in none['problems']
    bare = {'colliders': {'shapes': [s for s in prof['colliders']['shapes'] if s['owner'].startswith('lowerarm')]}}
    m = mr.arm_pose_measure({'0': frame}, PARENTS, ROLES, bare)['arms']['l']
    assert mr.ARM_NO_TORSO in m['problems'] and mr.ARM_UNMEASURED not in m['problems']


def test_only_a_body_with_no_carry_gets_a_rest_and_every_proven_off_turns_it_off():
    import argparse
    import mocap_retarget_run as run
    on = argparse.Namespace(mocap_arms=False, zero_offsets=False, arm_rest=True)
    held = {'held_props': [{'bone': 'weapon', 'hand': 'hand_r', 'capsule': {'a_local': [0, 0, 0], 'b_local': [0, 0, 1],
                                                                         'radius_cm': 1.0}}]}
    assert run.rest_arm_sides(None, on, ROLES, {}) == ['l', 'r']                      # unarmed: both arms
    assert run.rest_arm_sides(None, on, ROLES, held) == ['l']                          # the hand with a prop: none
    assert run.rest_arm_sides('/Game/Idle', on, ROLES, held) == []                    # armed: the carry sets both
    for off in ({'mocap_arms': True}, {'zero_offsets': True}, {'arm_rest': False}):
        assert run.rest_arm_sides(None, argparse.Namespace(**dict(vars(on), **off)), ROLES, {}) == []
    assert run.rest_arm_sides(None, argparse.Namespace(), ROLES, {}) == ['l', 'r']   # a caller's Namespace without the flags
    # the armed bodies of the approved takes have a carry clip: their arms (and so their armed hands) are not touched
    carry = run._carry_config()
    for body in ('ParagonAurora', 'ParagonGrux'):
        clip, _ = mr.carry_entry(carry.get(body))
        assert clip and run.rest_arm_sides(clip, on, ROLES, {}) == []


def test_a_hand_is_occupied_by_its_declared_prop_with_or_without_a_fitted_capsule():
    # review of 4b824a3: swing_props needs the capsule's geometry, so a profile from before the fit (Khaimera's
    # weapon_l / weapon_r) read as two free hands and would have taken the rest, the own axis and the performer's elbow
    import argparse
    import json
    import mocap_retarget_run as run
    on = argparse.Namespace(mocap_arms=False, zero_offsets=False, arm_rest=True)
    bare = {'held_props': [{'bone': 'weapon', 'hand': 'hand_r', 'verts': 500}]}           # declared, no capsule
    assert mr.swing_props(bare, ROLES) == []                                                # no geometry to swing
    assert run.rest_arm_sides(None, on, ROLES, bare) == ['l']                               # but the hand is held
    both = {'held_props': [{'bone': 'weapon_l', 'hand': 'hand_l'}, {'bone': 'weapon_r', 'hand': 'hand_r'}]}
    assert run.rest_arm_sides(None, on, ROLES, both) == []
    grip = {'held_props': [{'bone': 'blade', 'hand': 'grip_r'}]}        # a hand no role names: both arms held
    assert run.rest_arm_sides(None, on, ROLES, grip) == []
    # the shipped profile with unfitted props: no free arm
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'HeroProfiles',
                           'ParagonKhaimera.json'), encoding='utf-8') as fh:
        prof = json.load(fh)
    assert prof['held_props'] and not any(p.get('capsule') for p in prof['held_props'])
    assert run.rest_arm_sides(None, on, prof['roles'], prof) == []


def test_the_source_side_pairs_only_the_free_arms_neutral():
    import mocap_retarget_run as run
    cmu = {'thorax': None, 'lclavicle': 'thorax', 'lhumerus': 'lclavicle', 'lradius': 'lhumerus', 'lwrist': 'lradius',
           'lhand': 'lwrist', 'rclavicle': 'thorax', 'rhumerus': 'rclavicle', 'rradius': 'rhumerus', 'rwrist': 'rradius',
           'rhand': 'rwrist'}
    neutral = {b: [1.0, 0.0, 0.0, 0.0] for b in cmu if b != 'thorax'}
    assert set(run.free_arm_rest(neutral, cmu, ['l'])) == {'lclavicle', 'lhumerus', 'lradius', 'lwrist', 'lhand'}
    assert set(run.free_arm_rest(neutral, cmu, ['l', 'r'])) == set(neutral)
    assert run.free_arm_rest(neutral, cmu, []) == {}


def _fingered(metacarpals=True):
    """(parents, order, ref_local builder): the body with each hand's fingers renamed (finger_<name>_0N_<side>), under
    metacarpals or straight off the hand, and a thumb that starts by the wrist; the four fingers' knuckles sit
    symmetric about the hand's axis (-Z), the thumb off to the side."""
    t = {b: v for b, v in _T.items() if not b.startswith('middle_')}
    for s in 'lr':
        h = 'hand_' + s
        for name, y in (('index', 3.0), ('middle', 1.0), ('ring', -1.0), ('pinky', -3.0)):
            top = h
            if metacarpals:
                t['finger_%s_meta_%s' % (name, s)] = (h, [0.0, y * 0.5, -2.0])
                top, knuckle = 'finger_%s_meta_%s' % (name, s), [0.0, y * 0.5, -6.0]
            else:
                knuckle = [0.0, y, -8.0]
            t['finger_%s_01_%s' % (name, s)] = (top, knuckle)
            t['finger_%s_02_%s' % (name, s)] = ('finger_%s_01_%s' % (name, s), [0.0, 0.0, -4.0])
            t['finger_%s_03_%s' % (name, s)] = ('finger_%s_02_%s' % (name, s), [0.0, 0.0, -3.0])
        x = 1.0 if s == 'l' else -1.0
        t['finger_thumb_01_' + s] = (h, [-x * 2.0, 3.0, -1.5])
        t['finger_thumb_02_' + s] = ('finger_thumb_01_' + s, [0.0, 2.0, -3.0])
        t['finger_thumb_03_' + s] = ('finger_thumb_02_' + s, [0.0, 1.0, -2.5])
        t['socket_' + s] = (h, [x * 6.0, 0.0, -1.0])            # an empty attach bone: a lone bone, not a finger
    parents = {b: p for b, (p, _) in t.items()}
    order = []
    while len(order) < len(t):
        order += [b for b, p in parents.items() if b not in order and (p is None or p in order)]

    def ref(wrist_out_deg=0.0):
        out = {b: (list(v), [list(r) for r in I3]) for b, (_, v) in t.items()}
        for s, x in (('l', 1.0), ('r', -1.0)):
            out['hand_' + s] = (out['hand_' + s][0],
                                [list(r) for r in ac.matrix_from_quat(_q_axis([0, 1, 0], -x * wrist_out_deg))])
        return out
    return parents, order, ref


@pytest.mark.parametrize('metacarpals', [False, True])
def test_the_hands_axis_comes_from_its_finger_chains_by_hierarchy_not_by_name(metacarpals):
    parents, order, ref = _fingered(metacarpals)
    frame = mr.pose_globals(ref(30.0), parents, order)
    axis, used = mr.hand_axis(frame, parents, 'hand_l')
    assert sorted(used) == ['finger_%s_01_l' % n for n in ('index', 'middle', 'pinky', 'ring')]   # the thumb is out
    out, rec = mr.arm_rest_pose(frame, parents, ROLES, _profile(), 'l')
    assert rec['wrist_deg'] == pytest.approx(30.0, abs=1e-6) and 'no_hand_axis' not in rec['problems']
    straight, _ = mr.hand_axis(out, parents, 'hand_l')
    fore = [out['hand_l'][0][i] - out['lowerarm_l'][0][i] for i in range(3)]
    assert mr._vec_angle(straight, [c / mr._norm(fore) for c in fore]) < 1e-6
    m = mr.arm_pose_measure({'0': frame}, parents, ROLES, _profile())
    assert m['arms']['l']['wrist_deg']['mean'] == pytest.approx(30.0, abs=1e-3) and m['arms']['l']['problems'] == []


def test_a_hand_with_no_finger_chain_is_said_so_in_the_rest_and_the_measure():
    parents = {b: p for b, p in PARENTS.items() if not b.startswith('middle_')}
    order = [b for b in ORDER if b in parents]
    ref = {b: v for b, v in _ref(30.0).items() if b in parents}
    frame = mr.pose_globals(ref, parents, order)
    assert mr.hand_axis(frame, parents, 'hand_l') is None
    _, rec = mr.arm_rest_pose(frame, parents, ROLES, _profile(), 'l')
    assert rec['wrist_deg'] is None and 'no_hand_axis' in rec['problems']
    m = mr.arm_pose_measure({'0': frame}, parents, ROLES, _profile())
    assert m['arms']['l']['wrist_deg'] is None and 'no_hand_axis' in m['arms']['l']['problems']


def test_an_arm_with_no_forearm_capsule_is_said_so_in_the_rest_and_the_measure():
    prof = _profile()
    prof['colliders']['shapes'] = [c for c in prof['colliders']['shapes'] if c['owner'] != 'lowerarm_l']
    frame = mr.pose_globals(_ref(0.0, apose_deg=45.0), PARENTS, ORDER)
    _, rec = mr.arm_rest_pose(frame, PARENTS, ROLES, prof, 'l', hang=True)
    assert rec['clear_cm'] is None and rec['problems'] == ['no_forearm_capsule']
    m = mr.arm_pose_measure({'0': frame}, PARENTS, ROLES, prof)
    assert m['arms']['l']['clearance_cm'] is None and 'no_forearm_capsule' in m['arms']['l']['problems']
    assert m['arms']['r']['problems'] == []
    torso_less = {'colliders': {'margin_cm': 1.0, 'shapes': [c for c in _profile()['colliders']['shapes']
                                                             if c['owner'].startswith('lowerarm')]}}
    _, rec = mr.arm_rest_pose(frame, PARENTS, ROLES, torso_less, 'l', hang=True)
    assert rec['problems'] == ['no_torso_capsule']


def test_an_arm_the_torso_still_holds_at_the_most_turn_is_said_so():
    frame = mr.pose_globals(_ref(0.0), PARENTS, ORDER)
    _, rec = mr.arm_rest_pose(frame, PARENTS, ROLES, _profile(hips_radius=25.0), 'l')
    assert rec['cleared'] is False and rec['problems'] == ['not_clear_at_max']


def test_the_run_prints_each_arms_named_problem():
    import mocap_retarget_run as run
    arm_rest = {'sides': ['l', 'r'], 'arms': {'l': {'problems': ['no_hand_axis', 'not_clear_at_max'], 'out_deg': 30.0,
                                                    'wrist_deg': None, 'clear_cm': -2.0},
                                              'r': {'problems': [], 'out_deg': 18.0, 'wrist_deg': 20.0,
                                                    'clear_cm': 1.1}}}
    measure = {'arms': {'l': {'problems': ['no_forearm_capsule']}, 'r': {'problems': []}}}
    lines = run.arm_rest_lines('ParagonX', arm_rest, measure)
    text = '\n'.join(lines)
    assert 'no_hand_axis' in text and 'not_clear_at_max' in text and 'no_forearm_capsule' in text
    assert any(line.startswith('ParagonX') and ' r ' in line and '18' in line for line in lines)


# --- a free arm's own axis (round 24) ----------------------------------------------------------------------------

FREE_TWIST = [40.0 * math.sin(2 * math.pi * f / 24) for f in range(24)]
DOWN = [0.0, 0.0, -1.0]


def _free_bake(sides='l', elbow_deg=12.0):
    """(rest pose, rest locals of every arm bone, bake, pairing axes, rest record): the A-pose body at its free-arm rest
    (turned out off the torso's axis), and a ONE_TO_ONE bake of a performer whose humerus hangs straight down at its
    neutral and twists +-40 deg about itself: T(k) = G(k) T_ref, G the twist about the performer's axis (-Z)."""
    ref = _ref(25.0, apose_deg=45.0, elbow_deg=elbow_deg)
    offs, rest = mr.free_arm_offsets(ref, PARENTS, ORDER, ROLES, {}, _profile(), ['l', 'r'])
    pose = mr.pose_globals(ref, PARENTS, ORDER, offs)
    rest_local = {b: mr._local_rot(pose, b, PARENTS) for b in mr.arm_bones(ROLES, PARENTS)}
    frames = {}
    for k, tw in enumerate(FREE_TWIST):
        fr = dict(pose)
        for s in sides:
            ua = 'upperarm_' + s
            fr = mr._turned_about(fr, mr._below(PARENTS, ua, list(pose)), pose[ua][0], mr._rodrigues(DOWN, math.radians(tw)))
        frames[str(k)] = fr
    axes = {s: {'axis': ac.mat_vec(ac.transpose(pose['upperarm_' + s][1]), DOWN), 'reason': None} for s in 'lr'}
    return pose, rest_local, frames, axes, rest


def _elbow_dir(fr, s):
    return _vec(fr, 'upperarm_' + s, 'lowerarm_' + s)


def test_a_free_arms_twist_plays_about_its_own_axis_instead_of_sweeping_its_rest_round_the_performers():
    # round 23 (07_01 walk, "the right shoulder over-rotates on the backswing"): the rest turns the arm off the take's
    # neutral, so the performer's humerus twist, carried 1:1 about the performer's axis, swept her elbow round a cone
    pose, rest_local, frames, axes, rest = _free_bake()
    cone = max(mr._vec_angle(_elbow_dir(frames[k], 'l'), _elbow_dir(pose, 'l')) for k in frames)
    out_rad = math.radians(rest['l']['out_deg'])
    assert rest['l']['out_deg'] > 5.0                                # the rest is off the performer's axis
    assert cone == pytest.approx(math.degrees(2.0 * math.asin(math.sin(out_rad) * math.sin(math.radians(20.0)))),
                                 abs=1e-3)                          # 40 deg of twist sweeps a cone that wide
    model, rec = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, axes, ['l'])
    assert rec['l']['applied'] and rec['l']['cone_deg'] == pytest.approx(rest['l']['out_deg'], abs=1e-6)
    out = model.frames_at({'l': 1.0, 'r': 1.0})
    own = _elbow_dir(pose, 'l')
    for f, tw in enumerate(FREE_TWIST):
        k = str(f)
        assert mr._vec_angle(_elbow_dir(out[k], 'l'), own) < 1e-6, k            # the upper arm stays on its rest
        want = ac.mat_mul(mr._rodrigues(own, math.radians(tw)), pose['upperarm_l'][1])     # twisted by the input's
        for ra, rb in zip(out[k]['upperarm_l'][1], want):
            assert list(ra) == pytest.approx(list(rb), abs=1e-9), k
        for b in ('clavicle_r', 'upperarm_r', 'lowerarm_r', 'hand_r', 'middle_01_r'):
            assert out[k][b] == frames[k][b]                                    # the other arm: the bake's own
    assert set(model.rotations({'l': 1.0, 'r': 1.0})) == {'clavicle_l', 'upperarm_l', 'lowerarm_l', 'hand_l'}
    assert 'upperarm_l' in model.turns                              # the motion check takes the rule back out


def test_a_free_arm_without_a_pairing_axis_or_with_the_performers_own_is_left_as_the_bake():
    pose, rest_local, frames, axes, _ = _free_bake('lr')
    axes['r'] = {'axis': None, 'reason': 'the upper arm\'s chain is not ONE_TO_ONE'}
    model, rec = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, axes, ['l', 'r'])
    assert rec['r'] == {'applied': False, 'cone_deg': None, 'reason': 'the upper arm\'s chain is not ONE_TO_ONE'}
    assert set(model.rotations({'l': 1.0, 'r': 1.0})) == {'clavicle_l', 'upperarm_l', 'lowerarm_l', 'hand_l'}
    own = {'l': {'axis': ac.mat_vec(ac.transpose(pose['upperarm_l'][1]), _elbow_dir(pose, 'l')), 'reason': None}}
    model, rec = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, own, ['l'])
    assert not rec['l']['applied'] and rec['l']['cone_deg'] == pytest.approx(0.0, abs=1e-6) and rec['l']['reason']
    assert model.rotations({'l': 1.0, 'r': 1.0}) == {} and model.frames_at({'l': 1.0, 'r': 1.0}) == frames
    _, rec = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, axes, [])
    assert rec == {}


def _old_reaxed(q, src, own):
    """_reaxed as of f41d6f2 (the short-way power): the reference its continuous form must equal bit for bit where
    the turn stays under a half turn"""
    c = math.hypot(q[0], sum(q[i + 1] * src[i] for i in range(3)))
    sw = math.degrees(2.0 * math.acos(min(1.0, c)))
    lo, hi = mr.HANDOFF_SWING_DEG
    x = min(1.0, max(0.0, (hi - sw) / (hi - lo)))
    if x <= 0.0:
        return list(q)
    h = mr._twist_rad(q, src) / 2.0
    turn = mr._qmul([math.cos(h)] + [-v * math.sin(h) for v in src], [math.cos(h)] + [v * math.sin(h) for v in own])
    return mr._qmul(q, mr._pow_q(turn, x * x * (3.0 - 2.0 * x)))


def _rot_between(a, b):
    return math.degrees(2.0 * math.acos(min(1.0, abs(sum(x * y for x, y in zip(a, b))))))


def test_the_own_axis_turn_is_continuous_where_the_two_axes_are_more_than_a_right_angle_apart():
    # review (2): src (1, 0, 0), own 120 deg from it, a 112.5 deg swing about Y: two twists 0.02 deg apart gave
    # outputs 180 deg apart (the turn passed a half turn and its fractional power took the other way round)
    src, own = [1.0, 0.0, 0.0], [-0.5, math.sqrt(3.0) / 2.0, 0.0]
    swing = mr._axis_angle_q([0.0, 1.0, 0.0], math.radians(112.5))
    outs = [mr._reaxed(mr._qmul(swing, mr._axis_angle_q(src, math.radians(t))), src, own) for t in (109.46, 109.48)]
    assert _rot_between(*outs) < 0.1
    prev, worst = None, 0.0
    for i in range(-18000, 18001, 7):                                 # every 0.07 deg of twist, both signs
        r = mr._reaxed(mr._qmul(swing, mr._axis_angle_q(src, math.radians(i / 100.0))), src, own)
        worst = max(worst, 0.0 if prev is None else _rot_between(prev, r))
        prev = r
    assert worst < 0.5


def test_the_own_axis_turn_is_unchanged_bit_for_bit_while_the_axes_are_less_than_a_right_angle_apart():
    # the carried arms of the cast read their own axis 3.6 to 55.4 deg off the performer's (the r2 records): their
    # keys must not move
    src = [0.0, 0.0, -1.0]
    for off in (3.6, 20.0, 55.4, 89.0):
        own = [math.sin(math.radians(off)), 0.0, -math.cos(math.radians(off))]
        for sw_deg in (0.0, 40.0, 100.0, 120.0, 134.0):
            for tw in range(-180, 181, 15):
                for ax in ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.6, 0.8, 0.0]):
                    q = mr._qmul(mr._axis_angle_q(ax, math.radians(sw_deg)), mr._axis_angle_q(src, math.radians(tw)))
                    assert mr._reaxed(q, src, own) == _old_reaxed(q, src, own), (off, sw_deg, tw, ax)


def test_a_free_arm_whose_lower_arm_does_not_hang_from_it_or_has_no_length_gets_no_own_axis_and_says_why():
    # review (5): a twist bone between the upper and the lower arm, or a lower arm on its upper arm's joint
    pose, rest_local, frames, axes, _ = _free_bake()
    parents = dict(PARENTS, upperarm_twist_l='upperarm_l', lowerarm_l='upperarm_twist_l')
    tw_frames = {k: dict(fr, upperarm_twist_l=(fr['upperarm_l'][0], fr['upperarm_l'][1])) for k, fr in frames.items()}
    tw_rest = dict(rest_local, upperarm_twist_l=I3)
    model, rec = mr.free_arm_align(tw_frames, parents, ROLES, tw_rest, axes, ['l'])
    assert not rec['l']['applied'] and rec['l']['cone_deg'] is None and 'hang' in rec['l']['reason']
    assert model.rotations({'l': 1.0, 'r': 1.0}) == {}
    flat = {k: dict(fr, lowerarm_l=(fr['upperarm_l'][0], fr['lowerarm_l'][1])) for k, fr in frames.items()}
    model, rec = mr.free_arm_align(flat, PARENTS, ROLES, rest_local, axes, ['l'])
    assert not rec['l']['applied'] and rec['l']['cone_deg'] is None and 'length' in rec['l']['reason']


def test_a_body_holding_a_prop_with_no_carry_clip_rests_and_turns_only_its_empty_hand():
    # review (7), the contract: a free side is an arm with nothing in its hand on a body with no carry clip; the hand
    # holding a prop is left as the bake (it has no rest to turn off, so no cone to take out)
    import argparse
    import mocap_retarget_run as run
    on = argparse.Namespace(mocap_arms=False, zero_offsets=False, arm_rest=True)
    held = dict(_profile(), held_props=[{'bone': 'weapon', 'hand': 'hand_r', 'capsule': {
        'a_local': [0, 0, 0], 'b_local': [0, 0, 1], 'radius_cm': 1.0}}])
    sides = run.rest_arm_sides(None, on, ROLES, held)
    assert sides == ['l']
    pose, rest_local, frames, axes, _ = _free_bake('lr')
    ops = _KeyedOps(frames)
    rec, model = run.free_arm_write(ops, '/Game/X', len(frames), held, ROLES, PARENTS, rest_local, axes, sides)
    assert set(rec['arms']) == {'l'} and set(rec['keys_written']) == {'clavicle_l', 'upperarm_l', 'lowerarm_l', 'hand_l'}


def _bumped(frame='6'):
    """the free bake, and a profile whose only body capsule (a 0.5 cm ball on the pelvis) sits on the own-axis hand's
    finger tip at `frame` (its widest twist, the own-axis hand 6 cm from the baked one there)"""
    pose, rest_local, frames, axes, rest = _free_bake()
    full, _ = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, axes, ['l'])
    fixed = full.frames_at({'l': 1.0, 'r': 1.0})
    tip = fixed[frame]['middle_01_l'][0]
    pelvis = frames[frame]['pelvis'][0]
    prof = {'colliders': {'margin_cm': 1.0, 'shapes': [
        _cap('bump', 'pelvis', [tip[i] - pelvis[i] for i in range(3)], _Z, 0.0, 0.5),
        _cap('lowerarm_l', 'lowerarm_l', [0.0, 0.0, -12.0], _Z, 20.0, 4.0),
        _cap('lowerarm_r', 'lowerarm_r', [0.0, 0.0, -12.0], _Z, 20.0, 4.0)]}}
    return frames, rest_local, axes, prof, fixed


def _given_back(model, full, bone):
    """per frame, in frame order: deg between the bone as the model plays it and as `full` has it"""
    got = model.frames_at({'l': 1.0, 'r': 1.0})
    return [mr._rot_angle(ac.mat_mul(mr._m(got[str(f)][bone][1]), ac.transpose(mr._m(full[str(f)][bone][1]))))
            for f in range(len(full))]


def test_the_own_axis_eases_off_where_it_would_take_the_hand_into_the_body_and_records_it():
    # review (3): the own axis may not take a frame's forearm or hand from at-or-over the margin to under it, nor
    # deepen a shortfall the bake already had; there it is scaled down, smoothly over neighbouring frames
    frames, rest_local, axes, prof, fixed = _bumped()
    before = mr.arm_body_clearance(frames, PARENTS, ROLES, prof, 'l')
    full = mr.arm_body_clearance(fixed, PARENTS, ROLES, prof, 'l')
    assert before['6'][0] > 1.0 and full['6'][0] < 0.0               # the bake is clear there, the full turn is not
    model, rec = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, axes, ['l'], profile=prof)
    att = rec['l']['attenuation']
    w = att['weights']
    assert att['frames'] > 0 and w['6'] < 1.0
    after = mr.arm_body_clearance(model.frames_at({'l': 1.0, 'r': 1.0}), PARENTS, ROLES, prof, 'l')
    for k in frames:
        assert after[k][0] >= min(prof['colliders']['margin_cm'], before[k][0]) - 1e-6, k
    # GUARD_RATE: the turn given back (along the path its scale takes: the whole turn less the turn played) changes no
    # faster than the rate per frame, but on an edge where the bound actually cut it (a frame given its whole turn)
    step = mr.GUARD_RATE_DEG_PER_S * mr.STAGE_DT
    theta = [model.own_axis_turn_deg(str(f), 'upperarm_l') for f in range(len(frames))]
    back = [theta[f] * (1.0 - model._ease.get((str(f), 'upperarm_l'), 1.0)) for f in range(len(frames))]
    for i in range(len(back) - 1):
        if abs(back[i + 1] - back[i]) > step + 1e-6:
            cut = [j for j in (i, i + 1) if str(j) in att['clipped']]
            assert cut and all(abs(back[j] - theta[j]) < 1e-6 for j in cut), i
    assert att['infeasible'] == [] and rec['l']['steps']['problem'] is None
    # the matrix angle the bone moved by is the path's while that is under a half turn
    moved = _given_back(model, fixed, 'upperarm_l')
    for f in range(len(frames)):
        assert theta[f] < 180.0 and moved[f] == pytest.approx(back[f], abs=1e-5), f
    assert max(back) == pytest.approx(att['most_deg'], abs=1e-3) and min(back) < 1e-6     # the rest: the full turn
    import mocap_retarget_run as run
    assert 'eased on %d frame(s)' % att['frames'] in '\n'.join(run.arm_rest_lines('X', {'own_axis': {'arms': rec}}, None))
    # no capsule in the way: the full turn on every frame, said so
    model, rec = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, axes, ['l'],
                                   profile={'colliders': {'margin_cm': 1.0, 'shapes': prof['colliders']['shapes'][1:]}})
    assert rec['l']['attenuation']['frames'] == 0 and model.frames_at({'l': 1.0, 'r': 1.0}) == fixed


# --- a free arm's elbow (FREE_ELBOW) -----------------------------------------------------------------------------
# the performer's in-plane elbow flexion per frame: down to 4 deg past straight on frames 16-20, never past it elsewhere
FREE_FLEX = [20.0 + 24.0 * math.sin(2 * math.pi * f / 24) for f in range(24)]
NEUTRAL_FLEX = 33.0          # the take's neutral elbow (the rest's is the reference's 12: a 21 deg pairing offset)


def _src(flex):
    """source_elbow_hinge's record of an arm that bends `flex` (deg per frame)"""
    return {'flex': {str(f): v for f, v in enumerate(flex)}, 'method': mr.SOURCE_ELBOW_METHOD, 'dominance': 1.0,
            'peak_deg': max(flex), 'past_straight_deg': max(0.0, -min(flex)), 'reason': None}


def _hinge_normal(pose, s):
    """the rest's hinge normal in the upper arm's frame"""
    u, f = _vec(pose, 'upperarm_' + s, 'lowerarm_' + s), _vec(pose, 'lowerarm_' + s, 'hand_' + s)
    n = mr._cross3(u, f)
    return ac.mat_vec(ac.transpose(pose['upperarm_' + s][1]), [c / mr._norm(n) for c in n])


def _signed_elbow(fr, s, n_local):
    """(in-plane flexion, out-of-plane deg) of one frame's elbow in the plane of n_local (upper arm frame)"""
    u, f = _vec(fr, 'upperarm_' + s, 'lowerarm_' + s), _vec(fr, 'lowerarm_' + s, 'hand_' + s)
    n = ac.mat_vec(fr['upperarm_' + s][1], n_local)
    d = sum(n[i] * u[i] for i in range(3))
    n = [n[i] - d * u[i] for i in range(3)]
    n = [c / mr._norm(n) for c in n]
    v = mr._cross3(n, u)
    return (math.degrees(math.atan2(sum(f[i] * v[i] for i in range(3)), sum(f[i] * u[i] for i in range(3)))),
            math.degrees(math.asin(max(-1.0, min(1.0, sum(f[i] * n[i] for i in range(3)))))))


def _offset_elbow_bake(tilt_deg=28.0):
    """the free bake with its forearm played as a ONE_TO_ONE pairing of the neutral (NEUTRAL_FLEX) onto the rest
    (12 deg) plays it: the performer's turn off the neutral, FREE_FLEX - NEUTRAL_FLEX, about the source's hinge axis
    carried through the pairing, tilt_deg off the rest's normal"""
    pose, rest_local, frames, axes, rest = _free_bake()
    n_local = _hinge_normal(pose, 'l')
    f_local = ac.mat_vec(ac.transpose(pose['upperarm_l'][1]), _vec(pose, 'lowerarm_l', 'hand_l'))
    t = math.radians(tilt_deg)
    tilted = [math.cos(t) * n_local[i] + math.sin(t) * f_local[i] for i in range(3)]
    out = {}
    for k, fr in frames.items():
        axis = ac.mat_vec(fr['upperarm_l'][1], tilted)
        turn = mr._rodrigues([c / mr._norm(axis) for c in axis], math.radians(FREE_FLEX[int(k)] - NEUTRAL_FLEX))
        out[k] = mr._turned_about(fr, mr._below(PARENTS, 'lowerarm_l', list(fr)), fr['lowerarm_l'][0], turn)
    return pose, rest_local, out, axes, n_local


def test_a_free_arm_plays_the_performers_elbow_flexion_in_its_own_hinge_plane():
    # round 25 (07_01 walk, "right shoulder still over-rotates backwards"): the pairing played the performer's elbow
    # less the neutral's bend over the rest's, about a tilted axis, so it bent sideways and passed straight where the
    # performer never does
    pose, rest_local, frames, axes, n_local = _offset_elbow_bake()
    bake = {k: _signed_elbow(fr, 'l', n_local) for k, fr in frames.items()}
    assert max(abs(bake[str(f)][0] - FREE_FLEX[f]) for f in range(24)) > 15.0           # the offset is there
    assert max(abs(v[1]) for v in bake.values()) > 3.0                                 # and the sideways bend
    assert len([k for k, v in bake.items() if v[0] < 0.0]) > len([f for f in FREE_FLEX if f < 0.0])
    model, rec = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, axes, ['l'], source_flex={'l': _src(FREE_FLEX)})
    el = rec['l']['elbow']
    assert el['applied'] and el['rest_deg'] == pytest.approx(12.0, abs=1e-3) and el['method'] == 'dominant_bend'
    assert el['reason'] == 'the performer\'s flexion in the rest\'s hinge plane' and 'guard' not in el
    out = model.frames_at({'l': 1.0, 'r': 1.0})
    for f, want in enumerate(FREE_FLEX):
        inpl, outp = _signed_elbow(out[str(f)], 'l', n_local)
        assert inpl == pytest.approx(want, abs=0.5) and abs(outp) < 0.5, f
        assert (inpl < 0.0) == (want < 0.0), f                                          # past straight only there
        for b in ('clavicle_r', 'upperarm_r', 'lowerarm_r', 'hand_r'):
            assert out[str(f)][b] == frames[str(f)][b]                                 # the other arm: the bake's
    assert 'lowerarm_l' in model.rotations({'l': 1.0, 'r': 1.0}) and 'lowerarm_l' in model.turns
    # the upper arm's own axis is the same rule as without the elbow
    plain, _ = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, axes, ['l'])
    po = plain.frames_at({'l': 1.0, 'r': 1.0})
    for k in frames:                    # (a frame the own axis leaves alone is rebuilt for the elbow: 1e-16 apart)
        for ra, rb in zip(out[k]['upperarm_l'][1], po[k]['upperarm_l'][1]):
            assert list(ra) == pytest.approx(list(rb), abs=1e-12), k


def _ball_on_tip(fixed, frames, frame):
    tip, pelvis = fixed[frame]['middle_01_l'][0], frames[frame]['pelvis'][0]
    return {'colliders': {'margin_cm': 1.0, 'shapes': [
        _cap('bump', 'pelvis', [tip[i] - pelvis[i] for i in range(3)], _Z, 0.0, 0.5),
        _cap('lowerarm_l', 'lowerarm_l', [0.0, 0.0, -12.0], _Z, 20.0, 4.0),
        _cap('lowerarm_r', 'lowerarm_r', [0.0, 0.0, -12.0], _Z, 20.0, 4.0)]}}


@pytest.mark.parametrize('own_axis', [True, False])
def test_the_performers_elbow_never_takes_the_hand_deeper_into_the_body_than_the_bake(own_axis):
    # review of 4b824a3: a ball on the finger tip as the performer's elbow puts it at frame 0 (where the twist is 0,
    # so the own axis turns nothing): the elbow, not the own axis, brings the hand into it, 6.2 cm clear on the bake
    # and 4.5 cm inside with the elbow played. The bake itself is the reference, with or without an own-axis rule.
    # (Here the hand passes the ball where the performer's elbow is near straight and the bake's 14-20 deg past it,
    # so the last resort, past straight as far as the bake, is what restores frames 15-21.)
    pose, rest_local, frames, axes, n_local = _offset_elbow_bake()
    full, _ = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, axes, ['l'], source_flex={'l': _src(FREE_FLEX)})
    prof = _ball_on_tip(full.frames_at({'l': 1.0, 'r': 1.0}), frames, '0')
    bake = mr.arm_body_clearance(frames, PARENTS, ROLES, prof, 'l')
    played = mr.arm_body_clearance(full.frames_at({'l': 1.0, 'r': 1.0}), PARENTS, ROLES, prof, 'l')
    assert bake['0'][0] > 1.0 and played['0'][0] < 0.0                 # clear on the bake, inside with the elbow
    use = axes if own_axis else {'l': {'axis': None, 'reason': 'no pairing axis'}}
    model, rec = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, use, ['l'], profile=prof,
                                   source_flex={'l': _src(FREE_FLEX)})
    assert ('upperarm_l' in model._align) == own_axis
    g = rec['l']['elbow']['guard']
    assert g['frames'] > 0 and (g['deg'].get('0') or g['sideways'].get('0')) and g['unresolved'] == []
    after = model.frames_at({'l': 1.0, 'r': 1.0})
    got = mr.arm_body_clearance(after, PARENTS, ROLES, prof, 'l')
    for k in frames:
        assert got[k][0] >= min(1.0, bake[k][0]) - 1e-6, k
    clr = rec['l']['clearance']
    assert clr['worse_than_bake'] == [] and clr['unmeasured'] == [] and clr['problems'] == []
    assert set(g['past_straight']) <= {str(f) for f in range(13, 23)}  # the last resort only where the bake is past
    _guard_steps_bounded(frames, after, n_local, g)
    assert rec['l']['steps']['problem'] is None
    import mocap_retarget_run as run
    text = '\n'.join(run.arm_rest_lines('X', {'own_axis': {'arms': rec}}, None))
    assert 'arm l elbow: the performer\'s flexion in its own hinge plane (rest 12.0' in text
    assert 'eased on %d frame(s)' % g['frames'] in text.split('arm l elbow:')[1]


def _elbow_ball(frame):
    """the offset bake, and a ball on the finger tip where the performer's elbow alone (no own axis) puts it"""
    pose, rest_local, frames, axes, n_local = _offset_elbow_bake()
    none = {'l': {'axis': None, 'reason': 'no pairing axis'}}
    full, _ = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, none, ['l'], source_flex={'l': _src(FREE_FLEX)})
    return pose, rest_local, frames, axes, n_local, _ball_on_tip(full.frames_at({'l': 1.0, 'r': 1.0}), frames, frame)


def _guard_steps_bounded(frames, after, n_local, g):
    """measured on the played elbow: its in-plane flexion less the performer's and its bend out of the hinge plane
    each change no faster than GUARD_RATE per frame, but on an edge where that leg's bound actually cut it (the
    record's 'clipped', and the played value there is 0 or the bound: straight, the bake's flexion or its whole
    sideways bend). The sideways bend is never more than the bake's nor the other way. Returns those edges
    [(frame, 'flex' | 'side')]."""
    step = mr.GUARD_RATE_DEG_PER_S * mr.STAGE_DT
    rows = []
    for f in range(24):
        inpl, outp = _signed_elbow(after[str(f)], 'l', n_local)
        b_in, b_out = _signed_elbow(frames[str(f)], 'l', n_local)
        rows.append((inpl - FREE_FLEX[f], outp, b_in, b_out))
        assert abs(outp) <= abs(b_out) + 0.01 and outp * b_out >= -1e-4, f        # the bake's own way, no further
    assert g['infeasible'] == {'side': [], 'flex': []}
    held = []
    for i in range(23):
        for c, name in ((0, 'flex'), (1, 'side')):
            if abs(rows[i + 1][c] - rows[i][c]) <= step + 1e-4:
                continue
            cut = [j for j in (i, i + 1) if str(j) in g['clipped'][name]]
            assert cut, (i, name)
            for j in cut:
                v, b_in, b_out = rows[j][c], rows[j][2], rows[j][3]
                bounds = [0.0] + ([b_out] if c else [b_in - FREE_FLEX[j], -FREE_FLEX[j]])
                assert min(abs(v - x) for x in bounds) < 0.01, (i, name, j, v, bounds)
            held.append((i, name))
    return held


@pytest.mark.parametrize('own_axis', [True, False])
def test_a_guard_engaging_for_a_few_frames_steps_no_faster_than_its_rate_and_keeps_the_hinge(own_axis):
    # w25 render (review of ffe0eec): the weight spread over 6 stage frames stepped the elbow up to 27 deg in one
    # review frame. The give-back now changes at most GUARD_RATE per frame on each leg, the forearm leaves its hinge
    # plane no further than the bake's own sideways bend (and only where it gives that back), its flexion is the
    # performer's less the give-back, never past straight
    pose, rest_local, frames, axes, n_local, prof = _elbow_ball('6')
    bake = mr.arm_body_clearance(frames, PARENTS, ROLES, prof, 'l')
    use = axes if own_axis else {'l': {'axis': None, 'reason': 'no pairing axis'}}
    model, rec = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, use, ['l'], profile=prof,
                                   source_flex={'l': _src(FREE_FLEX)})
    g = rec['l']['elbow']['guard']
    assert 0 < g['frames'] < 24 and g['unresolved'] == [] and g['past_straight'] == {}
    after = model.frames_at({'l': 1.0, 'r': 1.0})
    got = mr.arm_body_clearance(after, PARENTS, ROLES, prof, 'l')
    for k in frames:
        assert got[k][0] >= min(1.0, bake[k][0]) - 1e-6, k
    dev = [g['deg'].get(str(f), 0.0) for f in range(24)]
    side = [g['sideways'].get(str(f), 0.0) for f in range(24)]
    # over the rate only where the performer's elbow runs into straight at 4-5 deg a frame (14-16) and the played one
    # is held at straight there: the floor is what cut it
    held = _guard_steps_bounded(frames, after, n_local, g)
    assert held and set(held) <= {(13, 'flex'), (14, 'flex'), (15, 'flex')}
    st = rec['l']['steps']
    assert st['problem'] is None and st['unexplained'] == 0
    assert {(int(o['frame']), o['cause']) for o in st['over_rate'] if o['channel'].startswith('elbow')} \
        == {(i, 'clip') for i, _ in held}
    for f in range(24):
        inpl, outp = _signed_elbow(after[str(f)], 'l', n_local)
        assert (side[f] == 0.0) == (abs(outp) < 0.01), f                 # out of the plane only where given back
        assert inpl == pytest.approx(FREE_FLEX[f] + dev[f], abs=0.01), f  # the performer's, less the give-back
        assert inpl >= -1e-6 or FREE_FLEX[f] < 0.0, f                   # never past straight where the source is not
        assert (abs(inpl - FREE_FLEX[f]) < 0.01 and abs(outp) < 0.01) == (dev[f] == 0.0 and side[f] == 0.0), f


def test_the_elbows_give_back_is_the_least_that_restores_the_frame():
    # w25 render: not a drop to the bake's elbow; one tolerance less give-back on the frame that needed the most puts
    # the hand back under min(margin, the bake's)
    pose, rest_local, frames, axes, n_local, prof = _elbow_ball('6')
    bake = mr.arm_body_clearance(frames, PARENTS, ROLES, prof, 'l')
    none = {'l': {'axis': None, 'reason': 'no pairing axis'}}
    model, rec = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, none, ['l'], profile=prof,
                                   source_flex={'l': _src(FREE_FLEX)})
    g = rec['l']['elbow']['guard']
    la = 'lowerarm_l'
    if g['deg']:                        # the last leg to give back: its largest (a need, the envelope's peak)
        k = max(g['deg'], key=lambda q: abs(g['deg'][q]))
        table, key, val = model._elbow[la], k, g['deg'][k]
    else:
        k = max(g['sideways'], key=lambda q: abs(g['sideways'][q]))
        table, key, val = model._elbow_out, (k, la), g['sideways'][k]
    after = model.frames_at({'l': 1.0, 'r': 1.0}, keys=[k])[k]
    assert mr._rot_angle(ac.mat_mul(ac.transpose(mr._m(frames[k][la][1])), mr._m(after[la][1]))) > 1.0  # not the bake's
    played = table[key]
    table[key] = played - math.copysign(2.0 * mr.GUARD_TOL_DEG, val)
    less = mr.arm_body_clearance(model.frames_at({'l': 1.0, 'r': 1.0}, keys=[k]), PARENTS, ROLES, prof, 'l')
    assert less[k][0] < min(1.0, bake[k][0]) - 1e-6                             # a hair less does not restore it
    table[key] = played
    now = mr.arm_body_clearance(model.frames_at({'l': 1.0, 'r': 1.0}, keys=[k]), PARENTS, ROLES, prof, 'l')
    assert now[k][0] >= min(1.0, bake[k][0]) - 1e-6


def test_the_own_axis_ease_reads_the_arm_with_the_guarded_elbow():
    # frame 6: the widest twist; a ball on the tip the own axis puts there: the own axis eases off, judged against
    # the arm with the performer's elbow and no own axis, and the elbow still plays the performer's
    pose, rest_local, frames, axes, n_local = _offset_elbow_bake()
    full, _ = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, axes, ['l'], source_flex={'l': _src(FREE_FLEX)})
    prof = _ball_on_tip(full.frames_at({'l': 1.0, 'r': 1.0}), frames, '6')
    model, rec = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, axes, ['l'], profile=prof,
                                   source_flex={'l': _src(FREE_FLEX)})
    att = rec['l']['attenuation']
    assert att['frames'] > 0 and att['weights']['6'] < 1.0 and att['unresolved'] == []
    assert rec['l']['elbow']['guard']['frames'] == 0                    # the elbow alone keeps the hand out
    model._ease, eased = {(k, 'upperarm_l'): 0.0 for k in frames}, dict(model._ease)
    ref = mr.arm_body_clearance(model.frames_at({'l': 1.0, 'r': 1.0}), PARENTS, ROLES, prof, 'l')
    model._ease = eased
    after = model.frames_at({'l': 1.0, 'r': 1.0})
    got = mr.arm_body_clearance(after, PARENTS, ROLES, prof, 'l')
    bake = mr.arm_body_clearance(frames, PARENTS, ROLES, prof, 'l')
    for f in range(24):
        assert got[str(f)][0] >= min(1.0, ref[str(f)][0], bake[str(f)][0]) - 1e-6, f
        assert _signed_elbow(after[str(f)], 'l', n_local)[0] == pytest.approx(FREE_FLEX[f], abs=0.5), f
    assert rec['l']['clearance']['problems'] == []


def test_a_free_arm_whose_hand_ends_deeper_than_the_bake_is_named_and_fails_the_check():
    import mocap_retarget_run as run
    pose, rest_local, frames, axes, n_local = _offset_elbow_bake()
    full, _ = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, axes, ['l'], source_flex={'l': _src(FREE_FLEX)})
    prof = _ball_on_tip(full.frames_at({'l': 1.0, 'r': 1.0}), frames, '0')
    real = mr.free_elbow_guard
    try:                                # a guard that lets everything through: the last read still sees it
        mr.free_elbow_guard = lambda *a, **k: {}
        model, rec = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, axes, ['l'], profile=prof,
                                       source_flex={'l': _src(FREE_FLEX)})
    finally:
        mr.free_elbow_guard = real
    clr = rec['l']['clearance']
    assert clr['problems'] == [mr.FREE_ARM_WORSE_THAN_BAKE] and '0' in clr['worse_than_bake']
    text = '\n'.join(run.arm_rest_lines('X', {'own_axis': {'arms': rec}}, None))
    assert 'PROBLEMS free_arm_worse_than_bake' in text
    chk = run.free_arm_check({'applied': True, 'arms': rec, 'readback_worst_deg': 0.0,
                              'keys_written': {}}, model, model.frames_at({'l': 1.0, 'r': 1.0}))
    assert not chk['passed'] and any(mr.FREE_ARM_WORSE_THAN_BAKE in p for p in chk['problems'])


def test_a_free_arm_with_no_hinge_plane_or_no_source_elbow_keeps_the_bakes_elbow_and_says_why():
    pose, rest_local, frames, axes, _ = _offset_elbow_bake()
    plain, _ = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, axes, ['l'])
    declined = dict(_src(FREE_FLEX), flex=None, reason='the source elbow bends both ways')
    for src, word in (({'l': _src(FREE_FLEX[:5])}, 'not the bake\'s'),     # frames that are not the bake's
                      ({'l': declined}, 'bends both ways'),                 # the source side declined
                      ({}, 'no source elbow read'),                         # an empty mapping: said per arm
                      ({'r': _src(FREE_FLEX)}, 'no source elbow read')):
        model, rec = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, axes, ['l'], source_flex=src)
        assert not rec['l']['elbow']['applied'] and word in rec['l']['elbow']['reason'], src
        assert model.frames_at({'l': 1.0, 'r': 1.0}) == plain.frames_at({'l': 1.0, 'r': 1.0})
    # a straight rest elbow (the reference's) has no plane to bend in
    ref = _ref(25.0, apose_deg=45.0, elbow_deg=0.0)
    offs, _ = mr.free_arm_offsets(ref, PARENTS, ORDER, ROLES, {}, _profile(), ['l', 'r'])
    straight = mr.pose_globals(ref, PARENTS, ORDER, offs)
    rl = {b: mr._local_rot(straight, b, PARENTS) for b in mr.arm_bones(ROLES, PARENTS)}
    fr = {k: straight for k in frames}
    model, rec = mr.free_arm_align(fr, PARENTS, ROLES, rl, axes, ['l'], source_flex={'l': _src(FREE_FLEX)})
    assert not rec['l']['elbow']['applied'] and 'no hinge plane' in rec['l']['elbow']['reason']
    assert 'lowerarm_l' not in model.rotations({'l': 1.0, 'r': 1.0})


def test_the_rate_fit_says_where_needs_of_both_signs_outrun_the_rate():
    # review of 012b7aa (1): +10 and -10 on adjacent 120 fps keys; summing a positive and a negative envelope gave
    # +0.75 / -0.75 (both needs missed, 1.5 deg in one frame). The clearance wins and the frames are named.
    keys = [str(f) for f in range(6)]
    reach = {k: 20.0 if k in ('0', '1', '2') else -20.0 for k in keys}
    dev, clipped, infeasible = mr._rate_fit(keys, {'2': 10.0, '3': -10.0}, reach, 0.75)
    assert dev['2'] == 10.0 and dev['3'] == -10.0 and {'2', '3'} <= set(infeasible)
    assert dev['1'] == pytest.approx(9.25) and dev['4'] == pytest.approx(-9.25) and clipped == []
    vals = [dev.get(k, 0.0) for k in keys]          # the one step above the rate: between the two signs
    assert [i for i in range(5) if abs(vals[i + 1] - vals[i]) > 0.75 + 1e-12] == [2]
    # far enough apart, the same needs ramp down to 0 and back up at the rate, nothing named
    dev, clipped, infeasible = mr._rate_fit([str(f) for f in range(40)], {'5': 10.0, '34': -10.0},
                                            {str(f): 20.0 if f < 20 else -20.0 for f in range(40)}, 0.75)
    assert infeasible == [] and clipped == [] and '19' not in dev and '20' not in dev
    vals = [dev.get(str(f), 0.0) for f in range(40)]
    assert max(abs(vals[i + 1] - vals[i]) for i in range(39)) <= 0.75 + 1e-12


def test_the_rate_fit_steps_by_key_time_not_by_position():
    # review of 012b7aa (2): keys 0 and 4 are four 120 fps frames apart: 10 - 4 x 0.75 = 7 there, not 9.25
    dev, _, _ = mr._rate_fit(['0', '4', '8'], {'0': 10.0}, {'0': 20.0, '4': 20.0, '8': 20.0}, 0.75)
    assert dev == {'0': 10.0, '4': pytest.approx(7.0), '8': pytest.approx(4.0)}
    # a bound that cuts the ramp is named; the frame plays the bound
    dev, clipped, _ = mr._rate_fit(['0', '1', '2'], {'0': 10.0}, {'0': 20.0, '1': 3.0, '2': 20.0}, 0.75)
    assert clipped == ['1'] and dev['1'] == 3.0 and dev['2'] == pytest.approx(8.5)


def test_a_guard_step_no_bound_explains_is_a_problem_the_check_fails_on():
    # review of 012b7aa (9): the stage reads the keys as written on its own grid; a step above the rate where no
    # clip or need pair accounts for it is FREE_ARM_GUARD_STEP, printed and failing the check
    import mocap_retarget_run as run
    pose, rest_local, frames, axes, n_local, prof = _elbow_ball('6')
    model, rec = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, axes, ['l'], profile=prof,
                                   source_flex={'l': _src(FREE_FLEX)})
    st = rec['l']['steps']
    assert st['problem'] is None and st['eased']['side'] + st['eased']['flex'] > 0
    text = '\n'.join(run.arm_rest_lines('X', {'own_axis': {'arms': rec}}, None))
    assert 'arm l guard steps per stage frame (rate 0.75): elbow in-plane' in text and 'PROBLEMS' not in text
    model._elbow_out[('20', 'lowerarm_l')] = 4.0                            # a bend nothing asked for, in one frame
    g = rec['l']['elbow']['guard']
    st = mr.free_arm_steps(model, ROLES, 'l', _src(FREE_FLEX)['flex'], g, rec['l']['attenuation'], 0.75)
    assert st['problem'] == mr.FREE_ARM_GUARD_STEP and st['unexplained'] == 2
    assert st['elbow_out_of_plane']['deg'] == pytest.approx(4.0, abs=0.01) and st['elbow_out_of_plane']['frame'] == '19'
    rec['l']['steps'] = st
    chk = run.free_arm_check({'applied': True, 'arms': rec, 'readback_worst_deg': 0.0, 'keys_written': {}}, model,
                             model.frames_at({'l': 1.0, 'r': 1.0}))
    assert not chk['passed'] and any(mr.FREE_ARM_GUARD_STEP in p for p in chk['problems'])
    assert 'PROBLEMS free_arm_guard_step' in '\n'.join(run.arm_rest_lines('X', {'own_axis': {'arms': rec}}, None))


def test_a_frame_the_last_read_could_not_measure_is_named_not_read_as_clear():
    # review of 012b7aa (7): the final read compared only the frames both sides had
    import mocap_retarget_run as run
    pose, rest_local, frames, axes, n_local, prof = _elbow_ball('6')
    real, ease, state = mr.arm_body_clearance, mr.free_arm_ease, {'last': False}

    def ease_then_flag(*a, **k):
        out = ease(*a, **k)
        state['last'] = True
        return out

    def drop_on_last(*a, **k):
        got = real(*a, **k)
        if state['last']:
            got.pop('3', None)
        return got
    try:
        mr.arm_body_clearance, mr.free_arm_ease = drop_on_last, ease_then_flag
        model, rec = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, axes, ['l'], profile=prof,
                                       source_flex={'l': _src(FREE_FLEX)})
    finally:
        mr.arm_body_clearance, mr.free_arm_ease = real, ease
    clr = rec['l']['clearance']
    assert clr['unmeasured'] == ['3'] and clr['problems'] == [mr.ARM_UNMEASURED] and clr['frames'] == 24
    chk = run.free_arm_check({'applied': True, 'arms': rec, 'readback_worst_deg': 0.0, 'keys_written': {}}, model,
                             model.frames_at({'l': 1.0, 'r': 1.0}))
    assert not chk['passed'] and any(mr.ARM_UNMEASURED in p for p in chk['problems'])


def test_the_own_axis_turn_is_measured_along_its_path_past_a_half_turn():
    # review of 012b7aa (6): the scale runs along C^x on C's own sign, which goes past a half turn where the matrix
    # angle folds back; the give-back is (1 - scale) of the path's turn
    src = [1.0, 0.0, 0.0]
    own = [math.cos(math.radians(150.0)), math.sin(math.radians(150.0)), 0.0]
    seen = None
    for a in range(5, 360, 5):
        q = mr._axis_angle_q(src, math.radians(a))
        th = mr._reaxed_path_deg(q, src, own)
        if th > 190.0:
            seen = (q, th)
            break
    assert seen is not None
    q, th = seen
    full = mr._qmul(mr._qconj(q), mr._reaxed(q, src, own))
    assert mr._rot_angle(ac.matrix_from_quat(full)) == pytest.approx(360.0 - th, abs=1e-6)   # the folded angle
    for e in (0.25, 0.5, 0.75):
        part = mr._qmul(mr._qconj(q), mr._reaxed(q, src, own, scale=e))
        got = math.degrees(2.0 * math.atan2(mr._norm(part[1:]), part[0]))
        assert got == pytest.approx(e * th, abs=1e-6), e


def test_the_guards_rate_is_per_frame_of_the_bakes_own_grid():
    # review of 012b7aa (2): the guards step over the bake's frames, so the bake's grid sets their dt
    import mocap_retarget_run as run
    pose, rest_local, frames, axes, n_local = _offset_elbow_bake()
    n = len(frames)
    rec, _ = run.free_arm_write(_KeyedOps(frames), '/Game/X', n, _profile(), ROLES, PARENTS, rest_local, axes, ['l'],
                                dt=1.0 / 30.0)
    assert rec['dt_s'] == pytest.approx(DT) and rec['dt_from'] == 'the bake\'s grid'


def test_a_carried_arms_hinge_is_unchanged_by_a_free_arms_elbow():
    # the armed arms' stage sets the hinge with no elbow: hinge_map's in-plane flexion, as before, even on a model
    # whose rules carried a free elbow first
    pose, rest_local, frames, _, _ = _offset_elbow_bake()
    fresh = mr.ArmSwing(frames, PARENTS, ROLES, rest_local)
    fresh.set_rules(ROLES, hinge=['l'])
    reused = mr.ArmSwing(frames, PARENTS, ROLES, rest_local)
    reused.set_rules(ROLES, elbow={'l': dict(zip(reused.keys, FREE_FLEX))})
    reused._elbow_out = {(k, 'lowerarm_l'): 3.0 for k in reused.keys}
    reused.set_rules(ROLES, hinge=['l'])
    assert reused._elbow == {} and reused._elbow_out == {}
    assert reused.frames_at({'l': 1.0, 'r': 1.0}) == fresh.frames_at({'l': 1.0, 'r': 1.0})
    n_local = _hinge_normal(pose, 'l')
    _, _, knee, depth = fresh._hinge['lowerarm_l']
    out = fresh.frames_at({'l': 1.0, 'r': 1.0})
    for k, fr in frames.items():
        want = mr.hinge_map(fresh.flexion(k, 'lowerarm_l', mr._m(fresh.baked_q_m(k, 'lowerarm_l')))[0], knee, depth)
        assert _signed_elbow(out[k], 'l', n_local)[0] == pytest.approx(want, abs=1e-6), k


def test_the_source_elbow_is_read_signed_from_the_forearm_not_the_wrist_bone():
    # the CMU chain runs radius -> wrist -> hand: the wrist's own bend must not read as the elbow's
    roles = {'upperarm_l': 'hum', 'lowerarm_l': 'rad', 'hand_l': 'hand'}
    parents = {'hum': None, 'rad': 'hum', 'wrist': 'rad', 'hand': 'wrist'}
    frames = {}
    for f, th in enumerate(FREE_FLEX):
        tw = mr._rodrigues(DOWN, math.radians(40.0 * math.sin(f)))          # the humerus twisting
        el = ac.mat_vec(tw, [0.0, 0.0, -28.0])
        fd = ac.mat_vec(tw, [0.0, math.sin(math.radians(th)), -math.cos(math.radians(th))])
        wr = [el[i] + 24.0 * fd[i] for i in range(3)]
        bent = ac.mat_vec(mr._rodrigues([1.0, 0.0, 0.0], math.radians(35.0)), fd)   # the wrist bent 35 deg
        frames[str(f)] = {'hum': ([0.0, 0.0, 0.0], tw), 'rad': (el, I3), 'wrist': (wr, I3),
                          'hand': ([wr[i] + 8.0 * bent[i] for i in range(3)], I3)}
    got = mr.source_elbow_hinge(frames, roles, parents, [str(f) for f in range(24)])
    assert list(got) == ['l', 'r'] and got['r']['flex'] is None and 'no upper arm' in got['r']['reason']
    assert [got['l']['flex'][str(f)] for f in range(24)] == pytest.approx(FREE_FLEX, abs=1e-9)
    assert got['l']['method'] == 'dominant_bend' and got['l']['reason'] is None
    assert got['l']['peak_deg'] == pytest.approx(44.0, abs=1e-3) and got['l']['past_straight_deg'] == pytest.approx(
        4.0, abs=1e-3)
    assert list(mr.source_elbow_hinge(frames, roles, parents, sides='l')) == ['l']   # only the side asked for


def _anatomical_arm(side, flex):
    """a source arm of `side` hanging down beside the chest, its humerus twisted 10-40 deg (mirrored between the
    sides), its forearm bent toward the humerus' FRONT (+X of its frame, the body's front at no twist) by each
    frame's flex: anatomical flexion > 0, past straight (bent back) < 0, known independently of any frame's bend.
    CMU-like names, a wrist bone between radius and hand."""
    out = 1.0 if side == 'l' else -1.0
    roles = {'upperarm_' + side: side + 'humerus', 'lowerarm_' + side: side + 'radius', 'hand_' + side: side + 'hand'}
    parents = {side + 'humerus': None, side + 'radius': side + 'humerus', side + 'wrist': side + 'radius',
               side + 'hand': side + 'wrist'}
    frames = {}
    for k, th in flex.items():
        tw = mr._rodrigues(DOWN, math.radians(out * (25.0 + 15.0 * math.sin(int(k)))))
        sh = [0.0, out * 20.0, 140.0]
        el = [sh[0], sh[1], sh[2] - 28.0]
        fd = ac.mat_vec(tw, [math.sin(math.radians(th)), 0.0, -math.cos(math.radians(th))])   # the hinge rides it
        wr = [el[i] + 24.0 * fd[i] for i in range(3)]
        frames[k] = {side + 'humerus': (sh, tw), side + 'radius': (el, tw), side + 'wrist': (wr, I3),
                     side + 'hand': ([wr[i] + 8.0 * fd[i] for i in range(3)], I3)}
    return frames, roles, parents


@pytest.mark.parametrize('side', ['l', 'r'])
@pytest.mark.parametrize('neutral, odd', [(-0.5, -8.0), (-2.0, 30.0)])
def test_the_flexion_side_is_the_takes_and_no_neutral_frames_bend_flips_it(side, neutral, odd):
    # review of 4b824a3, reproduced on it: a neutral 0.5 deg past straight read -8 as +8 (the unsigned fallback), one
    # 2 deg past straight read +30 as -30 and the whole take with it (its bend set the sign). The take's balance
    # sets the side, and the anatomy checks it: the neutral (frame '0' here, the arms' medoid on the run) is one
    # frame among the rest
    truth = {'0': neutral, '1': odd}
    truth.update({str(f): 35.0 + 25.0 * math.sin(f / 3.0) for f in range(2, 24)})
    frames, roles, parents = _anatomical_arm(side, truth)
    got = mr.source_elbow_hinge(frames, roles, parents, [str(f) for f in range(24)], sides=side)[side]
    assert got['reason'] is None and got['method'] == 'dominant_bend' and got['dominance'] > 0.9
    for k, want in truth.items():
        assert got['flex'][k] == pytest.approx(want, abs=1e-6), k                   # sign and size: the anatomy's
    assert got['flex']['0'] < 0.0 and (got['flex']['1'] < 0.0) == (odd < 0.0)


@pytest.mark.parametrize('side', ['l', 'r'])
def test_a_source_elbow_with_no_knowable_flexion_side_is_declined_with_its_reason(side):
    keys = [str(f) for f in range(24)]
    cases = (({k: 8.0 + 4.0 * math.sin(int(k)) for k in keys}, 'no further than an elbow hyperextends'),  # straight
             ({k: (40.0 if int(k) % 2 else -30.0) for k in keys}, 'bends both ways'),                    # split
             ({k: (40.0 if int(k) % 2 else -40.0) for k in keys}, 'never bends to one side'),            # even
             (dict({k: 40.0 for k in keys}, **{'3': -25.0}), 'further than an elbow hyperextends'))      # not a hinge
    for truth, word in cases:
        frames, roles, parents = _anatomical_arm(side, truth)
        got = mr.source_elbow_hinge(frames, roles, parents, keys, sides=side)[side]
        assert got['flex'] is None and word in got['reason'], word
    frames, roles, parents = _anatomical_arm(side, {k: 40.0 for k in keys})
    frames['5'][side + 'radius'] = (list(frames['5'][side + 'humerus'][0]), frames['5'][side + 'radius'][1])
    got = mr.source_elbow_hinge(frames, roles, parents, keys, sides=side)[side]
    assert got['flex'] is None and 'no length at frame 5' in got['reason']               # a zero-length humerus


class _KeyedOps:
    """A sequence that plays the keys it is given: 'set_rotations' replaces the named bones' local rotation keys
    (each frame's [w, x, y, z]) and every later 'sample' rebuilds the pose from the locals (translations the bake's)
    down the hierarchy, independently of the model that planned them. mangle(payload) -> payload stands in for a
    writer that serialises the keys wrongly."""

    def __init__(self, frames, mangle=None, readback=0.0):
        self.frames, self.calls, self.mangle, self.keys = frames, [], mangle, {}
        self.readback = readback            # the read-back error the writer reports (deg)

    def _pose(self, k):
        fr = self.frames[k]
        out = {}
        for b in ORDER:
            if b not in fr:
                continue
            p = PARENTS[b]
            if p is None or p not in fr:
                out[b] = fr[b]
                continue
            pr_t = ac.transpose(fr[p][1])
            loc_t = ac.mat_vec(pr_t, [fr[b][0][i] - fr[p][0][i] for i in range(3)])
            loc_r = ac.mat_mul(pr_t, [list(r) for r in fr[b][1]])
            q = (self.keys.get(b) or {}).get(int(k))
            if q is not None:
                loc_r = ac.matrix_from_quat(q)
            pp, prr = out[p]
            out[b] = ([pp[i] + v for i, v in enumerate(ac.mat_vec(prr, loc_t))], ac.mat_mul(prr, loc_r))
        return out

    def run_file(self, path, timeout=None, **cfg):
        self.calls.append(cfg)
        if cfg['MOCAP_RETARGET_ACTION'] == 'sample':
            return {'frames': len(self.frames) - 1, 'length_s': (len(self.frames) - 1) * DT,
                    'samples': {f: {b: {'t': list(fr[b][0]), 'q': ac.quat_from_matrix([list(r) for r in fr[b][1]])}
                                    for b in cfg['BONES']} for f, fr in ((f, self._pose(f)) for f in self.frames)}}
        if cfg['MOCAP_RETARGET_ACTION'] == 'set_rotations':
            keys = cfg['ROTATIONS'] if self.mangle is None else self.mangle(cfg['ROTATIONS'])
            for b, by in keys.items():
                self.keys[b] = {int(k): q for k, q in by.items()}
            return {'readback_worst_deg': self.readback}
        raise AssertionError(cfg['MOCAP_RETARGET_ACTION'])


def test_the_run_writes_a_free_arms_own_axis_and_checks_it_landed():
    # review (4): the fake plays the serialised keys and the check reads the pose it rebuilds, so keys written
    # reversed, shifted by a frame or onto the wrong bone fail
    import mocap_retarget_run as run
    pose, rest_local, frames, axes, _ = _free_bake()
    bones = sorted(set(mr.swing_bones(_profile(), ROLES, PARENTS, [])))

    def written(mangle=None):
        ops = _KeyedOps(frames, mangle)
        rec, model = run.free_arm_write(ops, '/Game/X', len(frames), _profile(), ROLES, PARENTS, rest_local, axes,
                                        ['l'])
        after = run._frames(ops.run_file(run.RETARGET, MOCAP_RETARGET_ACTION='sample', SEQUENCE='/Game/X',
                                         BONES=bones, FRAMES=list(range(len(frames)))))
        return ops, rec, run.free_arm_check(rec, model, after)

    ops, rec, good = written()
    assert rec['applied'] and rec['arms']['l']['applied'] and good['passed'], good
    write = [c for c in ops.calls if c['MOCAP_RETARGET_ACTION'] == 'set_rotations'][0]
    assert write['SEQUENCE'] == '/Game/X' and set(write['ROTATIONS']) == {'clavicle_l', 'upperarm_l', 'lowerarm_l',
                                                                           'hand_l'}
    n = len(frames)
    for mangle in (lambda p: {b: {n - 1 - int(k): q for k, q in by.items()} for b, by in p.items()},     # reversed
                   lambda p: {b: {(int(k) + 1) % n: q for k, q in by.items()} for b, by in p.items()},   # shifted
                   lambda p: dict(p, upperarm_l=p['lowerarm_l'], lowerarm_l=p['upperarm_l'])):           # swapped
        _, _, bad = written(mangle)
        assert not bad['passed'] and 'did not land' in bad['problems'][0]
    _, _, bad = written(lambda p: {})                               # nothing landed: the bake as it was
    assert not bad['passed']
    text = '\n'.join(run.arm_rest_lines('ParagonX', {'own_axis': bad}, None))     # printed, never silent
    assert 'arm l own axis' in text and 'did not land' in text
    # no free arm, or nothing to turn: nothing written, and the check passes
    ops = _Ops(frames)
    rec, model = run.free_arm_write(ops, '/Game/X', len(frames), _profile(), ROLES, PARENTS, rest_local, axes, [])
    assert not rec['applied'] and model is None and ops.calls == [] and run.free_arm_check(rec, model, frames)['passed']
    ops = _Ops(frames)
    flat = {'l': {'axis': None, 'reason': 'x'}}
    rec, model = run.free_arm_write(ops, '/Game/X', len(frames), _profile(), ROLES, PARENTS, rest_local, flat, ['l'])
    assert not rec['applied'] and not [c for c in ops.calls if c['MOCAP_RETARGET_ACTION'] == 'set_rotations']


def test_the_run_pairs_the_source_elbow_with_the_bake_only_on_one_time_grid():
    # review of 4b824a3: the source's flexion goes onto the bake's frames by index, which is only the same instant
    # when both sequences have as many frames over the same length
    import mocap_retarget_run as run
    pose, rest_local, frames, axes, n_local = _offset_elbow_bake()
    n = len(frames)
    same = {'frames': n - 1, 'length_s': (n - 1) * DT}
    _, plain = run.free_arm_write(_KeyedOps(frames), '/Game/X', n, _profile(), ROLES, PARENTS, rest_local, axes, ['l'])
    for grid, applied in ((same, True), (dict(same, frames=2 * (n - 1)), False),
                          (dict(same, length_s=2 * (n - 1) * DT), False), (None, False)):
        rec, model = run.free_arm_write(_KeyedOps(frames), '/Game/X', n, _profile(), ROLES, PARENTS, rest_local, axes,
                                        ['l'], source_flex={'l': _src(FREE_FLEX)}, source_grid=grid)
        el = rec['arms']['l']['elbow']
        assert el['applied'] == applied, grid
        if not applied:
            assert 'time grid' in el['reason']
            assert model.frames_at({'l': 1.0, 'r': 1.0}) == plain.frames_at({'l': 1.0, 'r': 1.0})   # the bake's elbow
    assert mr.sample_grid({'samples': {}}) is None and not mr.same_grid(same, None)
    assert mr.same_grid(same, dict(same, length_s=same['length_s'] + 0.4 * DT))         # within half a frame


# --- the arm pose measure ----------------------------------------------------------------------------------------

def test_the_arm_pose_measure_reads_the_angle_out_the_wrist_and_the_clearance():
    prof = _profile()
    frame = mr.pose_globals(_ref(30.0), PARENTS, ORDER)
    out, rec = mr.arm_rest_pose(frame, PARENTS, ROLES, prof, 'l')
    m = mr.arm_pose_measure({'0': frame, '1': out}, PARENTS, ROLES, prof)
    assert m['gated'] is False
    left, right = m['arms']['l'], m['arms']['r']
    assert left['upperarm_out_deg']['min'] == pytest.approx(0.0, abs=1e-3)
    assert left['upperarm_out_deg']['max'] == pytest.approx(rec['out_deg'], abs=1e-3)
    assert left['wrist_deg']['max'] == pytest.approx(30.0, abs=1e-3) and left['wrist_deg']['min'] == pytest.approx(0.0, abs=1e-3)
    assert left['wrist_deg']['outward']['max'] == pytest.approx(30.0, abs=1e-3)      # bent outward: positive
    assert right['wrist_deg']['outward']['mean'] == pytest.approx(30.0, abs=1e-3)    # the right side mirrors
    assert left['clearance_cm']['frame'] == 0 and left['clearance_cm']['min'] < 1.0
    assert left['clearance_cm']['frames_under_margin'] == 1 and left['clearance_cm']['margin_cm'] == 1.0
    m2 = mr.arm_pose_measure({'0': frame}, PARENTS, ROLES, {'colliders': {'shapes': []}})
    assert m2['arms']['l']['clearance_cm'] is None                  # no capsule to measure by: none, not a guess


def test_the_arm_pose_measure_says_so_when_a_capsule_bone_was_not_sampled():
    frame = mr.pose_globals(_ref(0.0), PARENTS, ORDER)
    prof = _profile()
    prof['colliders']['shapes'].append(_cap('belly', 'belly_bone', [0.0, 0.0, 0.0], _Z, 1.0, 1.0))
    parents = dict(PARENTS, belly_bone='spine_01')                  # a capsule on a bone the sample lacks
    m = mr.arm_pose_measure({'0': frame}, parents, ROLES, prof)
    assert 'not sampled' in m['arms']['l']['clearance_cm']['error']
    assert m['arms']['l']['upperarm_out_deg']['mean'] == pytest.approx(0.0, abs=1e-6)   # the rest is still read


# --- the planted toes --------------------------------------------------------------------------------------------

def test_touching_windows_merge_and_the_weights_ease_inside_each_window_only():
    assert mr.merge_windows([(30, 40), (3, 10), (11, 20), (18, 25)]) == [(3, 25), (30, 40)]
    w = mr.plant_weights(60, [(10, 20), (21, 45)], DT, ease_s=5 * DT)
    assert all(v == 0.0 for k, v in enumerate(w) if k < 10 or k > 45)
    assert w[10] == 0.0 and w[45] == 0.0 and w[15] == 1.0 and w[20] == 1.0 and w[21] == 1.0   # one contact
    assert 0.0 < w[12] < w[13] < 1.0 and 0.0 < w[43] < 1.0
    short = mr.plant_weights(20, [(5, 9)], DT, ease_s=5 * DT)
    assert max(short) < 1.0 and short[7] == max(short)


def _toe_frames(angles):
    """{frame: {bone: (pos, rot)}}: a foot at rest and its toe bent `angles[k]` deg about X."""
    out = {}
    for k, a in enumerate(angles):
        out[str(k)] = {'lfoot': ([0.0, 0.0, 10.0], I3),
                       'ltoes': ([0.0, 12.0, 2.0], [list(r) for r in ac.matrix_from_quat(_q_axis([1, 0, 0], a))])}
    return out


def _bend(q):
    return 2.0 * math.degrees(math.atan2(q[1], q[0]))


def test_the_toe_plant_takes_the_flutter_out_of_a_contact_keeps_its_roll_and_leaves_the_lift_off_as_it_was():
    n = 240
    win = (40, 160)
    roll = lambda k: 10.0 * (0.5 - 0.5 * math.cos(math.pi * min(1.0, max(0.0, (k - 70) / 60.0))))  # noqa: E731
    flutter = lambda k: (1.5 if k % 2 else -1.5) if win[0] + 8 <= k <= win[1] - 8 else 0.0      # noqa: E731
    lift = lambda k: 0.0 if k <= win[1] else 40.0 * ((k - win[1]) / 30.0) ** 2                   # noqa: E731
    angles = [roll(k) + flutter(k) + lift(k) for k in range(n)]
    frames = _toe_frames(angles)
    parents = {'lfoot': None, 'ltoes': 'lfoot'}
    plan, rec = mr.toe_plant(frames, parents, {'l': 'ltoes', 'r': 'rtoes_absent'}, {'l': [win]}, DT)
    r = rec['ltoes']
    assert r['windows'] == [[40, 160]] and r['reversals']['before'] > 50 and r['reversals']['after'] == 0
    assert r['peak_dps']['after'] < r['peak_dps']['before'] / 3.0
    # nothing outside the contact moves: the lift-off after it is the take's, key for key (no lag)
    assert set(plan['ltoes']) <= set(range(win[0], win[1] + 1))
    fixed = [_bend(plan['ltoes'][k]) if k in plan['ltoes'] else angles[k] for k in range(n)]
    assert all(fixed[k] == angles[k] for k in range(n) if not win[0] <= k <= win[1])
    # the roll (10 deg over half a second) is kept: within a few percent at its top and bottom
    assert max(fixed[win[0] + 10:win[1] - 10]) == pytest.approx(10.0, abs=0.6)
    assert min(fixed[win[0] + 10:win[1] - 10]) == pytest.approx(0.0, abs=0.6)
    assert rec['rtoes_absent']['frames'] == 0 and 'no contact' in rec['rtoes_absent']['reason']


def test_the_toe_plant_leaves_a_quiet_toe_and_a_foot_without_contacts_alone():
    frames = _toe_frames([5.0 * math.sin(2 * math.pi * 0.5 * k * DT) for k in range(200)])
    plan, rec = mr.toe_plant(frames, {'lfoot': None, 'ltoes': 'lfoot'}, {'l': 'ltoes'}, {'l': [(20, 180)]}, DT)
    assert plan == {} or max(rec['ltoes']['max_deg'] for _ in [0]) < 0.05
    plan, rec = mr.toe_plant(frames, {'lfoot': None, 'ltoes': 'lfoot'}, {'l': 'ltoes'}, {}, DT)
    assert plan == {} and rec['ltoes']['frames'] == 0


def _toe_track(fps, win, before, inside, after):
    """angles per key at fps: before(k) up to the window, inside(k) in [a, b], after(k) past it."""
    n = win[1] + int(fps)
    return [before(k) if k < win[0] else inside(k) if k <= win[1] else after(k) for k in range(n)]


def test_the_swing_outside_a_plant_does_not_leak_into_it():
    # the toe swings 40 deg and comes down into the plant over a third of a second, sits at 0 with marker flutter
    # inside it, and lifts back: the planted value is the plant's, not the swing's smoothed in
    fps = 30.0
    win = (30, 70)
    come = lambda k: 40.0 if k < 20 else 40.0 * (30 - k) / 10.0          # noqa: E731
    go = lambda k: min(40.0, 40.0 * (k - 70) / 10.0)                       # noqa: E731
    sit = lambda k: (1.0 if k % 2 else -1.0) if win[0] + 3 <= k <= win[1] - 3 else 0.0   # noqa: E731
    angles = _toe_track(fps, win, come, sit, go)
    plan, _ = mr.toe_plant(_toe_frames(angles), {'lfoot': None, 'ltoes': 'lfoot'}, {'l': 'ltoes'}, {'l': [win]},
                           1.0 / fps)
    fixed = [_bend(plan['ltoes'][k]) if k in plan.get('ltoes', {}) else angles[k] for k in range(len(angles))]
    assert max(abs(fixed[k]) for k in range(win[0], win[1] + 1)) <= 1.0 + 1e-6
    # the same plant with no swing around it: key for key the same toe inside it (the swing reaches nothing in)
    still = _toe_track(fps, win, lambda k: 0.0, sit, lambda k: 0.0)
    plan0, _ = mr.toe_plant(_toe_frames(still), {'lfoot': None, 'ltoes': 'lfoot'}, {'l': 'ltoes'}, {'l': [win]},
                            1.0 / fps)
    fixed0 = [_bend(plan0['ltoes'][k]) if k in plan0.get('ltoes', {}) else still[k] for k in range(len(still))]
    assert all(abs(fixed[k] - fixed0[k]) < 1e-9 for k in range(win[0], win[1] + 1)), \
        max(abs(fixed[k] - fixed0[k]) for k in range(win[0], win[1] + 1))


def _accel(angles, k):
    return angles[k + 1] - 2.0 * angles[k] + angles[k - 1]


@pytest.mark.parametrize('fps', [20.0, 30.0, 120.0])
def test_the_plant_puts_no_step_in_the_toes_speed_at_its_edges(fps):
    # the toe comes down into the plant at 120 deg/s, sits with flutter in its middle and lifts off at the same speed:
    # across each edge the fixed toe's speed changes no more than the take's own does there, give or take 5% of the
    # flutter's own frame-to-frame speed change (3.2 deg per frame per frame) that the ease blends in
    a, b = int(round(1.0 * fps)), int(round(2.0 * fps))
    m = int(round(0.25 * fps))
    come = lambda k: max(0.0, 120.0 * (a - k) / fps)                       # noqa: E731
    go = lambda k: 120.0 * (k - b) / fps                                   # noqa: E731
    sit = lambda k: (0.8 if k % 2 else -0.8) if a + m <= k <= b - m else 0.0     # noqa: E731
    angles = _toe_track(fps, (a, b), come, sit, go)
    plan, _ = mr.toe_plant(_toe_frames(angles), {'lfoot': None, 'ltoes': 'lfoot'}, {'l': 'ltoes'}, {'l': [(a, b)]},
                           1.0 / fps)
    fixed = [_bend(plan['ltoes'][k]) if k in plan.get('ltoes', {}) else angles[k] for k in range(len(angles))]
    e = max(getattr(mr, 'TOE_EASE_MIN_KEYS', 1), int(round(mr.TOE_EASE_S * fps)))
    for k in list(range(a - 1, a + e + 1)) + list(range(b - e, b + 2)):
        assert abs(_accel(fixed, k)) <= abs(_accel(angles, k)) + 0.05 * 3.2, (k, fixed[k - 1:k + 2])


def test_the_ease_spans_at_least_three_keys_and_starts_flat():
    w = mr.plant_weights(40, [(10, 30)], 1.0 / 20.0)                  # 50 ms is one key at 20 fps
    assert w[10] == 0.0 and 0.0 < w[11] < w[12] < 1.0 and w[13] == 1.0
    assert w[11] <= 0.25 + 1e-9                                         # flat out of the edge: a quarter at most


class _Ops:
    def __init__(self, frames, readback=1e-5):
        self.frames, self.readback, self.calls = frames, readback, []

    def run_file(self, path, timeout=None, **cfg):
        self.calls.append(cfg)
        if cfg['MOCAP_RETARGET_ACTION'] == 'sample':
            return {'samples': {f: {b: {'t': list(fr[b][0]), 'q': ac.quat_from_matrix([list(r) for r in fr[b][1]])}
                                    for b in cfg['BONES']} for f, fr in self.frames.items()}}
        if cfg['MOCAP_RETARGET_ACTION'] == 'set_rotations':
            return {'readback_worst_deg': self.readback}
        raise AssertionError(cfg['MOCAP_RETARGET_ACTION'])


def _cmu_toe_frames(angles):
    out = {}
    for k, a in enumerate(angles):
        r = [list(x) for x in ac.matrix_from_quat(_q_axis([1, 0, 0], a))]
        out[str(k)] = {'lfoot': ([0.0, 0.0, 10.0], I3), 'ltoes': ([0.0, 12.0, 2.0], r),
                       'rfoot': ([20.0, 0.0, 10.0], I3), 'rtoes': ([20.0, 12.0, 2.0], r)}
    return out


def test_the_run_writes_the_toe_fix_on_the_take_and_fails_a_fix_that_did_not_land():
    import mocap_retarget_run as run
    parents = {'lfoot': None, 'ltoes': 'lfoot', 'rfoot': None, 'rtoes': 'rfoot'}
    angles = [(1.5 if k % 2 else -1.5) if 20 <= k <= 100 else 0.0 for k in range(120)]
    raw = _cmu_toe_frames(angles)
    windows = {'l': [(10, 110)], 'r': []}
    plan, _ = mr.toe_plant(raw, parents, {'l': 'ltoes', 'r': 'rtoes'}, windows, DT)
    plan = mr.engine_keys(plan)                                      # as the run writes them
    planned =_cmu_toe_frames([_bend(plan['ltoes'][k]) if k in plan['ltoes'] else a for k, a in enumerate(angles)])
    for k, fr in planned.items():                                    # the right toe was not planned: as it was
        fr['rtoes'] = raw[k]['rtoes']
    ops = _Ops(planned)
    rec, samples = run.source_toe_fix(ops, '/Game/Take', raw, parents, 120, DT, windows)
    assert rec['applied'] and rec['passed'], rec
    assert samples is not raw and rec['landed_worst']['deg'] < 1e-6
    write = [c for c in ops.calls if c['MOCAP_RETARGET_ACTION'] == 'set_rotations'][0]
    assert write['SEQUENCE'] == '/Game/Take' and set(write['ROTATIONS']) == {'ltoes'}
    rec, _ = run.source_toe_fix(_Ops(raw), '/Game/Take', raw, parents, 120, DT, windows)
    assert not rec['passed'] and 'did not land' in rec['problems'][0]
    ops = _Ops(raw)
    rec, samples = run.source_toe_fix(ops, '/Game/Take', raw, parents, 120, DT, None)       # no labels / proven-OFF
    assert rec['passed'] and not rec['applied'] and samples is raw and ops.calls == []


def test_the_toe_windows_are_the_labelled_phases_in_the_takes_frames():
    import mocap_retarget_run as run
    labels = {'contacts': [{'foot': 'l', 'landmark': 'both', 'source_frames': [3, 9],
                            'phases': [{'landmark': 'ball', 'source_frames': [3, 5]},
                                       {'landmark': 'both', 'source_frames': [6, 9]}]},
                           {'foot': 'r', 'landmark': 'both', 'source_frames': [12, 14],
                            'phases': [{'landmark': 'heel', 'source_frames': [12, 14]}]}]}
    w = run.plant_windows(labels, list(range(1, 21)))                # take frame k is source frame k + 1
    # the ball down only: a heel-only plant (a heel strike, the toe in the air and free to flick) is left alone
    assert w == {'l': [(2, 4), (5, 8)], 'r': []}
    assert mr.merge_windows(w['l']) == [(2, 8)]
    labels['contacts'][0]['phases'].insert(0, {'landmark': 'heel', 'source_frames': [1, 2]})
    assert run.plant_windows(labels, list(range(1, 21)))['l'] == [(2, 4), (5, 8)]


def test_the_elbow_guard_alone_reads_the_body_shapes():
    # an elbow-only intervention (no own-axis rule): the ball the performer's elbow puts the hand into is guarded
    # when it is the body's, and not when it is only in the solver's list
    pose, rest_local, frames, axes, n_local = _offset_elbow_bake()
    flex = {'l': _src(FREE_FLEX)}
    no_axis = {'l': {'axis': None, 'reason': 'no pairing axis'}}
    full, _ = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, axes, ['l'], source_flex=flex)
    ball = _ball_on_tip(full.frames_at({'l': 1.0, 'r': 1.0}), frames, '0')['colliders']['shapes']
    plain, _ = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, no_axis, ['l'], source_flex=flex)
    on = {'colliders': {'margin_cm': 1.0, 'shapes': ball[1:] + [_far_ball()], 'body_shapes': ball}}
    model, rec = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, no_axis, ['l'], profile=on, source_flex=flex)
    assert 'upperarm_l' not in model._align and rec['l']['body'] == OWN_BODY
    assert rec['l']['elbow']['guard']['frames'] > 0 and rec['l']['clearance']['problems'] == []
    assert model.frames_at({'l': 1.0, 'r': 1.0}) != plain.frames_at({'l': 1.0, 'r': 1.0})
    off = {'colliders': {'margin_cm': 1.0, 'shapes': ball, 'body_shapes': ball[1:] + [_far_ball()]}}
    model, rec = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, no_axis, ['l'], profile=off, source_flex=flex)
    assert rec['l']['elbow']['guard']['frames'] == 0
    assert model.frames_at({'l': 1.0, 'r': 1.0}) == plain.frames_at({'l': 1.0, 'r': 1.0})


# --- the rest pair's aim (w36) ------------------------------------------------------------------------------------
# The source: the same body with every bone at the identity, its take's neutral holding the two arms unlike each other
# (the left upper arm 22 deg out and 12.8 deg back, its elbow bent 57.8 deg; the right 18 deg out and 6 deg forward,
# 31.6 deg), and a take that swings and twists each upper arm about that neutral while the chest turns. The target:
# the symmetric A-pose body whose free-arm rest turns each arm out off the hips.
PAIR_N = 24
PAIR_NEUTRAL = {'l': (22.0, -12.8, 57.8), 'r': (18.0, 6.0, 31.6)}       # out, forward, elbow (deg)


def _pair_m(axis, deg):
    return ac.matrix_from_quat(_q_axis(axis, deg))


def _pair_arm(s, fwd=0.0, out=0.0, twist=0.0, neutral=None):
    """{bone: local 3x3} of one source arm: the neutral, then swung fwd / out and twisted about the humerus."""
    o, f, e = (neutral or PAIR_NEUTRAL)[s]
    x = 1.0 if s == 'l' else -1.0
    ua = ac.mat_mul(_pair_m([0, 1, 0], -x * (o + out)), _pair_m([1, 0, 0], f + fwd))
    ua = ac.mat_mul(ua, _pair_m([0, 0, 1], twist))
    return {'upperarm_' + s: ua, 'lowerarm_' + s: _pair_m([1, 0, 0], e)}


def _pair_source():
    """(source ref_local, source retarget offsets at the neutral, frames {key: pose})"""
    ref = _ref()
    neutral = dict(_pair_arm('l'), **_pair_arm('r'))
    frames = {}
    for k in range(PAIR_N):
        a = 2.0 * math.pi * k / PAIR_N
        locs = dict(_pair_arm('l', 15.0 * math.sin(a), 6.0 * math.cos(a), 25.0 * math.sin(2 * a)),
                    **_pair_arm('r', -15.0 * math.sin(a), 6.0 * math.sin(a), -20.0 * math.cos(a)))
        locs['spine_03'] = ac.mat_mul(_pair_m([0, 0, 1], 12.0 * math.sin(a)), _pair_m([1, 0, 0], 6.0 * math.cos(a)))
        frames[str(k)] = mr.pose_globals(ref, PARENTS, ORDER, mr.arm_pose_offsets(ref, locs))
    return ref, mr.arm_pose_offsets(ref, neutral), frames


def _pair_play(frames, src_pose, tgt_ref, tgt_pose):
    """the ONE_TO_ONE retarget of every bone: T(k) = S(k) S_ref^-1 T_ref, joints placed down the target's hierarchy"""
    out = {}
    for k, fr in frames.items():
        g = {}
        for b in ORDER:
            r = ac.mat_mul(ac.mat_mul(fr[b][1], ac.transpose(src_pose[b][1])), tgt_pose[b][1])
            p = PARENTS[b]
            pos = list(tgt_pose[b][0]) if p is None else [g[p][0][i] + v for i, v in
                                                         enumerate(ac.mat_vec(g[p][1], tgt_ref[b][0]))]
            g[b] = (pos, r)
        out[k] = g
    return out


def _chest_aim(pose, s):
    g = mr.chest_axes(pose, ROLES)
    d = _vec(pose, 'upperarm_' + s, 'lowerarm_' + s)
    return [sum(g[j][i] * d[i] for i in range(3)) for j in range(3)]


def _pair_face(n_local):
    """the facing as source_facing reads it: the performer's hinge normal, held in the humerus' frame, on the pose"""
    def face(pose):
        return {s: ac.mat_vec(pose['upperarm_' + s][1], n_local) for s in 'lr'}, {'read_on': pose}
    return face


@pytest.mark.parametrize('faced', [False, True])
def test_a_free_arm_plays_the_performers_chest_relative_upper_arm_whatever_the_neutral_holds(faced):
    import mocap_retarget_run as run
    src_ref, neutral, frames = _pair_source()
    tgt_ref, prof = _ref(25.0, apose_deg=45.0, elbow_deg=12.0), _profile()
    face = _pair_face([1.0, 0.0, 0.0]) if faced else (lambda pose: (None, None))
    src_off, src_pose, offs, arms, frec, prec = run.arm_rest_pair(
        src_ref, PARENTS, ORDER, neutral, 0.0, 'pelvis', ROLES, tgt_ref, PARENTS, ORDER, ROLES, {}, prof,
        ['l', 'r'], face)
    tgt_pose = mr.pose_globals(tgt_ref, PARENTS, ORDER, offs)
    played = _pair_play(frames, src_pose, tgt_ref, tgt_pose)
    # the rest is symmetric and turned out; the neutral is not: paired with the neutral as it is, each arm would keep
    # its own constant gap
    before = mr.pose_globals(src_ref, PARENTS, ORDER, neutral)
    unpaired = _pair_play(frames, before, tgt_ref, tgt_pose)
    assert arms['l']['out_deg'] > 5.0 and arms['r']['out_deg'] > 5.0      # (faced, each on its own swung humerus)
    gap = {s: [mr._vec_angle(_chest_aim(unpaired[k], s), _chest_aim(frames[k], s)) for k in frames] for s in 'lr'}
    assert min(gap['l']) > 5.0 and min(gap['r']) > 5.0 and abs(gap['l'][0] - gap['r'][0]) > 1.0
    # paired: the source's upper arm swung onto the rest's chest-relative aim (twist kept), the same rest
    assert prec['applied'] and prec['converged']
    for s in 'lr':
        ua, la = 'upperarm_' + s, 'lowerarm_' + s
        assert mr._vec_angle(_chest_aim(src_pose, s), _chest_aim(tgt_pose, s)) < 1e-6
        assert prec['arms'][s]['swing_deg'] > 5.0
        # a swing, no twist: the turn is about the axis square to the humerus before and after, by the angle between
        turn = ac.quat_from_matrix(ac.mat_mul(src_pose[ua][1], ac.transpose(before[ua][1])))
        axis = mr._cross3(_vec(before, ua, la), _vec(src_pose, ua, la))
        assert abs(sum(turn[1 + i] * _vec(before, ua, la)[i] for i in range(3))) < 1e-9
        v = [c / mr._norm(turn[1:]) for c in turn[1:]]
        axis = [c / mr._norm(axis) for c in axis]
        assert mr._vec_angle(v, axis) < 1e-4 or mr._vec_angle([-c for c in v], axis) < 1e-4
        assert mr._vec_angle(_vec(before, ua, la), _vec(src_pose, ua, la)) == pytest.approx(
            prec['arms'][s]['swing_deg'], abs=1e-3)
        assert src_off[la] == neutral[la]                                   # only the upper arm is swung
        assert set(src_off) == set(neutral)
    if faced:       # the facing the rest was solved with is the one read on the swung humerus it ships with
        assert frec['read_on'] is not None and len(prec['moved_deg']) >= 2 and prec['moved_deg'][-1] <= 0.01
    # then the free arm stage, as the run plays it: the own axis (the performer's humerus now along the rest's),
    # the performer's elbow and its clearance guard with the shoulder
    rest_local = {b: mr._local_rot(tgt_pose, b, PARENTS) for b in mr.arm_bones(ROLES, PARENTS)}
    axes = {s: {'axis': ac.mat_vec(ac.transpose(tgt_pose['upperarm_' + s][1]),
                                   _vec(src_pose, 'upperarm_' + s, 'lowerarm_' + s)), 'reason': None} for s in 'lr'}
    flex = mr.source_elbow_hinge(frames, ROLES, PARENTS, sorted(frames, key=int), ['l', 'r'])
    model, rec = mr.free_arm_align(played, PARENTS, ROLES, rest_local, axes, ['l', 'r'], profile=prof,
                                   source_flex=flex, dt=DT, shoulder=True)
    out = model.frames_at({'l': 1.0, 'r': 1.0}, corr=model.corr)
    checked = 0
    for s in 'lr':
        guard = rec[s]['elbow'].get('guard') or {}
        acted = set(guard.get('corrected') or {}) | set((rec[s].get('attenuation') or {}).get('corrected') or {})
        assert set((guard.get('shoulder') or {}).get('deg') or {}) <= acted        # a pushed frame is one acted on
        for k in frames:
            if k in acted:
                continue
            checked += 1        # no push, no elbow leg, no ease: the performer's chest-relative upper arm
            assert mr._vec_angle(_chest_aim(out[k], s), _chest_aim(frames[k], s)) < 1.0, (s, k)
        assert rec[s]['clearance']['problems'] == [] and rec[s]['clearance']['under_margin'] == []
    assert checked >= PAIR_N        # most frames are the guard's to leave alone


def test_an_armed_body_and_a_held_hand_keep_their_pair_byte_for_byte():
    # the carry arms (Aurora, Grux: a carry clip, so no rest side) and a hand holding a prop: nothing swung
    import json
    import mocap_retarget_run as run
    src_ref, neutral, _ = _pair_source()
    tgt_ref, prof = _ref(25.0, apose_deg=45.0, elbow_deg=12.0), _profile()
    carry = {b: list(q) for b, q in mr.arm_pose_offsets(tgt_ref, {b: _pair_m([1, 0, 0], 7.0)
                                                                   for b in mr.arm_bones(ROLES, PARENTS)}).items()}
    snap = json.dumps([neutral, carry], sort_keys=True)
    called = []
    src_off, src_pose, offs, arms, frec, prec = run.arm_rest_pair(
        src_ref, PARENTS, ORDER, neutral, 0.0, 'pelvis', ROLES, tgt_ref, PARENTS, ORDER, ROLES, carry, prof, [],
        lambda pose: called.append(pose) or (None, None))
    assert src_off is neutral and offs is carry and json.dumps([src_off, offs], sort_keys=True) == snap
    assert (arms, frec, prec, called) == ({}, None, None, [])
    assert src_pose == mr.pose_globals(src_ref, PARENTS, ORDER, neutral)
    # one free arm: the other side's bones on both poses as they were
    src_off, _, offs, _, _, prec = run.arm_rest_pair(
        src_ref, PARENTS, ORDER, neutral, 0.0, 'pelvis', ROLES, tgt_ref, PARENTS, ORDER, ROLES, carry, prof, ['l'],
        lambda pose: (None, None))
    held = [b for b in mr.arm_bones(ROLES, PARENTS) if mr._arm_side(b, PARENTS, ROLES) == 'r']
    assert json.dumps({b: src_off.get(b) for b in held}) == json.dumps({b: neutral.get(b) for b in held})
    assert json.dumps({b: offs[b] for b in held}) == json.dumps({b: carry[b] for b in held})
    assert 'upperarm_r' in neutral and 'upperarm_r' in carry
    assert set(prec['arms']) == {'l'} and src_off['upperarm_l'] != neutral['upperarm_l']
    assert json.dumps([neutral, carry], sort_keys=True) == snap                # the inputs untouched
    # a free arm whose upper arm is not retargeted ONE_TO_ONE: the swing is not that pairing's, so none
    src_off, _, _, _, _, prec = run.arm_rest_pair(
        src_ref, PARENTS, ORDER, neutral, 0.0, 'pelvis', ROLES, tgt_ref, PARENTS, ORDER, ROLES, carry, prof,
        ['l', 'r'], lambda pose: (None, None), eligible={'l'})
    assert src_off['upperarm_r'] == neutral['upperarm_r'] and src_off['upperarm_l'] != neutral['upperarm_l']
    assert prec['arms']['r']['swing_deg'] is None and mr.FACING_NOT_ONE_TO_ONE in prec['arms']['r']['reason']


def test_the_pair_without_a_chest_keeps_the_neutral_and_says_why():
    src_ref, neutral, _ = _pair_source()
    pose = mr.pose_globals(src_ref, PARENTS, ORDER, neutral)
    out, rec = mr.rest_pair_aim(pose, pose, PARENTS, dict(ROLES, neck=None), ROLES, ['l', 'r'])
    assert out == {} and all(r['swing_deg'] is None and 'chest' in r['reason'] for r in rec.values())
    out, rec = mr.rest_pair_aim(pose, pose, PARENTS, ROLES, ROLES, ['l'])
    assert rec['l']['swing_deg'] == pytest.approx(0.0, abs=1e-6)
