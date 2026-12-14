"""Host tests for Scripts/mocap_retarget.py."""
import math

import pytest

import mocap_retarget as mr

CMU_BONES = [('root', None), ('lhipjoint', 'root'), ('lfemur', 'lhipjoint'), ('ltibia', 'lfemur'),
             ('lfoot', 'ltibia'), ('ltoes', 'lfoot'), ('rhipjoint', 'root'), ('rfemur', 'rhipjoint'),
             ('rtibia', 'rfemur'), ('rfoot', 'rtibia'), ('rtoes', 'rfoot'), ('lowerback', 'root'),
             ('upperback', 'lowerback'), ('thorax', 'upperback'), ('lowerneck', 'thorax'), ('upperneck', 'lowerneck'),
             ('head', 'upperneck'), ('lclavicle', 'thorax'), ('lhumerus', 'lclavicle'), ('lradius', 'lhumerus'),
             ('lwrist', 'lradius'), ('lhand', 'lwrist'), ('lfingers', 'lhand'), ('lthumb', 'lwrist'),
             ('rclavicle', 'thorax'), ('rhumerus', 'rclavicle'), ('rradius', 'rhumerus'), ('rwrist', 'rradius'),
             ('rhand', 'rwrist'), ('rfingers', 'rhand'), ('rthumb', 'rwrist')]


def _canon(bones=CMU_BONES):
    return {'bones': [{'name': n, 'parent': p} for n, p in bones]}


def test_the_cmu_skeleton_gets_the_hero_chain_names():
    chains = {c[0]: (c[1], c[2]) for c in mr.source_chains(_canon())}
    assert chains == {
        'Spine': ('lowerback', 'thorax'), 'Neck': ('lowerneck', 'upperneck'), 'Head': ('head', 'head'),
        'LeftClavicle': ('lclavicle', 'lclavicle'), 'RightClavicle': ('rclavicle', 'rclavicle'),
        'LeftArm': ('lhumerus', 'lhand'), 'RightArm': ('rhumerus', 'rhand'),
        'LeftLeg': ('lfemur', 'ltoes'), 'RightLeg': ('rfemur', 'rtoes')}
    assert set(chains) == set(mr.core.CHAINS)


def test_a_skeleton_without_a_role_bone_is_refused():
    with pytest.raises(ValueError, match='ltoes'):
        mr.source_chains(_canon([b for b in CMU_BONES if b[0] != 'ltoes']))


def _q(axis, deg):
    h = math.radians(deg) / 2
    return [math.cos(h)] + [math.sin(h) * c for c in axis]


def _spec():
    return mr.retarget_pose_spec('/Game/R', 'MT_TPose', 'target',
                                 {'upperarm_l': _q([1, 0, 0], 40), 'spine_01': [1.0, 0, 0, 0],
                                  'upperarm_r': [-c for c in _q([1, 0, 0], -40)]}, (5.0, 2.0, -3.0))


def test_the_spec_drops_identity_offsets_and_keeps_only_root_z():
    s = _spec()
    assert sorted(s['offsets']) == ['upperarm_l', 'upperarm_r'] and s['root_offset'] == [0.0, 0.0, -3.0]
    assert s['offsets']['upperarm_r'][0] > 0                                   # one sign per rotation


def _described(s):
    return {'retargeter': s['retargeter'] + '.R', 'side': s['side'], 'poses': ['Default Pose', s['name']],
            'current': s['name'], 'offsets': {b: list(q) for b, q in s['offsets'].items()},
            'root_offset': list(s['root_offset'])}


def test_a_matching_read_back_passes_including_a_flipped_quaternion_sign():
    s = _spec()
    d = _described(s)
    d['offsets']['upperarm_l'] = [-c for c in d['offsets']['upperarm_l']]
    assert mr.retarget_pose_mismatch(s, d) == []


@pytest.mark.parametrize('break_it, says', [
    (lambda d: d['offsets'].pop('upperarm_l'), 'upperarm_l'),                    # a declared offset not stored
    (lambda d: d['offsets'].update(head=_q([0, 0, 1], 1)), 'head'),              # an undeclared offset
    (lambda d: d['offsets'].update(upperarm_l=_q([1, 0, 0], 40.01)), 'upperarm_l'),
    (lambda d: d.update(current='Default Pose'), 'current'),
    (lambda d: d.update(poses=['Default Pose']), 'no retarget pose'),
    (lambda d: d.update(side='source'), 'side'),
    (lambda d: d.update(root_offset=[0, 0, 0]), 'root offset'),
    (lambda d: d.update(root_offset=[0, float('nan'), -3]), 'root offset'),
    (lambda d: d['offsets'].update(upperarm_l=[0, 0, 0, 0]), 'not a rotation'),
    (lambda d: d.update(offsets=None), 'no rotation offsets'),
])
def test_a_wrong_read_back_is_named(break_it, says):
    s = _spec()
    d = _described(s)
    break_it(d)
    problems = mr.retarget_pose_mismatch(s, d)
    assert problems and any(says in p for p in problems), problems


def test_a_bad_side_or_degenerate_offset_is_refused_at_declaration():
    with pytest.raises(ValueError):
        mr.retarget_pose_spec('/Game/R', 'P', 'both', {})
    with pytest.raises(ValueError):
        mr.retarget_pose_spec('/Game/R', 'P', 'target', {'b': [0, 0, 0, 0]})


# --- facing, pose offsets, pelvis height ---------------------------------------------------------------------------
import acclaim as ac  # noqa: E402


def _take():
    turn = ac._normalise([math.cos(0.2), 0.0, 0.0, math.sin(0.2)])
    bend = ac._normalise([math.cos(0.3), math.sin(0.3), 0.0, 0.0])
    bones = [{'name': 'root', 'parent': None, 'rest_offset': [0.0, 0.0, 0.0], 'rest_rotation': [1.0, 0, 0, 0]},
             {'name': 'spine', 'parent': 'root', 'rest_offset': [0.0, 0.0, 20.0], 'rest_rotation': [1.0, 0, 0, 0]},
             {'name': 'leg', 'parent': 'root', 'rest_offset': [0.0, 10.0, -50.0], 'rest_rotation': [1.0, 0, 0, 0]},
             {'name': 'toe', 'parent': 'leg', 'rest_offset': [5.0, 0.0, -40.0], 'rest_rotation': [1.0, 0, 0, 0]}]
    q = {'root': [turn, bend], 'spine': [bend, [1.0, 0, 0, 0]], 'leg': [[1.0, 0, 0, 0], bend],
         'toe': [[1.0, 0, 0, 0]] * 2}
    return {'fps': 120, 'bones': bones,
            'frames': {'t_s': [0.0, 1 / 120], 'pelvis_t': [[30, 4, 90], [33, 5, 91]], 'local_q': q}}


def test_yaw_turns_every_joint_about_the_origin_and_plus_90_takes_x_to_y():
    canon = _take()
    turned = mr.yaw_canon(canon, 90.0)
    rz = ac.matrix_from_quat(mr._yaw_quat(90.0))
    assert [round(c, 9) for c in ac.mat_vec(rz, [1.0, 0, 0])] == [0.0, 1.0, 0.0]
    for i in range(2):
        a, b = ac.forward_kinematics(canon, i), ac.forward_kinematics(turned, i)
        for name in a:
            assert max(abs(x - y) for x, y in zip(ac.mat_vec(rz, list(a[name][0])), b[name][0])) < 1e-9
            r = ac.mat_mul(rz, [list(x) for x in a[name][1]])
            assert max(abs(r[i][k] - b[name][1][i][k]) for i in range(3) for k in range(3)) < 1e-9
    assert canon['frames']['pelvis_t'][0] == [30, 4, 90]                         # the input is not mutated


def test_standing_pelvis_height_is_the_hips_over_the_lowest_rest_joint():
    assert mr.standing_pelvis_height(_take()) == pytest.approx(90.0)


ARM = ['clavicle_l', 'upperarm_l', 'lowerarm_l', 'hand_l']
ROLES = {r: r for r in ARM}
PARENTS = {'clavicle_l': None, 'upperarm_l': 'clavicle_l', 'lowerarm_l': 'upperarm_l', 'hand_l': 'lowerarm_l'}


def _a_pose_arm():
    """An A-posed left arm with an authored roll on every bone (+X out to the side, +Y forward, +Z up)."""
    down = ac.axis_rotation('y', 45)                         # tilts +X down toward -Z
    roll = ac.axis_rotation('x', 30)
    return {'clavicle_l': ([2.0, 0.0, 150.0], ac.mat_mul(ac.axis_rotation('z', 10), roll)),
            'upperarm_l': ([15.0, 0.0, 0.0], ac.mat_mul(down, roll)),
            'lowerarm_l': ([28.0, 0.0, 0.0], ac.axis_rotation('z', 15)),
            'hand_l': ([25.0, 0.0, 0.0], roll)}


def _fk(local, offsets=None):
    g = {}
    for b in ARM:
        t, r = local[b]
        if offsets:
            r = ac.mat_mul(r, ac.matrix_from_quat(offsets[b]))       # ref_local * delta (IKRetargetProcessor.cpp:76)
        p = PARENTS[b]
        g[b] = (list(t), r) if p is None else (
            [g[p][0][k] + v for k, v in enumerate(ac.mat_vec(g[p][1], t))], ac.mat_mul(g[p][1], r))
    return g


T_POSE = {('clavicle_l', 'upperarm_l'): [1.0, 0.0, 0.0], ('upperarm_l', 'lowerarm_l'): [1.0, 0.0, 0.0],
          ('lowerarm_l', 'hand_l'): [1.0, 0.0, 0.0]}


def _dirs(g):
    return mr.segment_directions(g, ROLES)


def test_the_offsets_put_every_segment_on_the_source_direction_as_the_engine_applies_them():
    local = _a_pose_arm()
    before = _dirs(_fk(local))
    assert any(max(abs(a - b) for a, b in zip(before[k], T_POSE[k])) > 0.1 for k in T_POSE)   # A-pose differs
    off = mr.pose_offsets(local, PARENTS, ARM, ROLES, T_POSE)
    after = _dirs(_fk(local, off))
    for k, want in T_POSE.items():
        assert max(abs(a - b) for a, b in zip(after[k], want)) < 1e-9, k
    assert off['hand_l'] == pytest.approx([1.0, 0.0, 0.0, 0.0], abs=1e-12)                    # no segment, no turn


def test_each_turn_is_a_minimal_swing_keeping_the_authored_roll():
    """The swing axis is perpendicular to the segment: no twist about the bone's own direction is added."""
    local = _a_pose_arm()
    g0 = _fk(local)
    off = mr.pose_offsets(local, PARENTS, ARM, ROLES, T_POSE)
    g1 = _fk(local, off)
    for bone, joint in (('upperarm_l', 'lowerarm_l'), ('lowerarm_l', 'hand_l')):
        parent = PARENTS[bone]
        # the bone's global change, with its parent's change taken out, is the swing applied to it
        inherited = ac.mat_mul(g1[parent][1], ac.mat_mul(ac.transpose(g0[parent][1]), g0[bone][1]))
        swing = ac.mat_mul(g1[bone][1], ac.transpose(inherited))
        q = ac.quat_from_matrix(swing)
        d = [g0[joint][0][k] - g0[bone][0][k] for k in range(3)]
        d_inh = ac.mat_vec(ac.mat_mul(g1[parent][1], ac.transpose(g0[parent][1])), d)
        n = math.sqrt(sum(c * c for c in d_inh))
        assert abs(sum(a * c / n for a, c in zip(q[1:], d_inh))) < 1e-9, bone


def test_without_the_offsets_the_directions_stay_wrong():
    """The proven-OFF of the pose: zero offsets leave the A-pose, which the motion check must then catch."""
    local = _a_pose_arm()
    zero = {b: [1.0, 0.0, 0.0, 0.0] for b in ARM}
    after = _dirs(_fk(local, zero))
    assert max(abs(a - b) for a, b in zip(after[('upperarm_l', 'lowerarm_l')], T_POSE[('upperarm_l', 'lowerarm_l')])) > 0.3


def test_an_exactly_reversed_segment_is_refused():
    local = _a_pose_arm()
    want = dict(T_POSE)
    g = _fk(local)
    d = _dirs(g)[('lowerarm_l', 'hand_l')]
    want = {('lowerarm_l', 'hand_l'): [-c for c in d]}
    with pytest.raises(ValueError, match='opposite'):
        mr.pose_offsets(local, PARENTS, ARM, ROLES, want)


# --- the motion check ----------------------------------------------------------------------------------------------
LEG = ['thigh_l', 'calf_l', 'foot_l', 'ball_l']
LEG_ROLES = dict({r: r for r in LEG}, pelvis='thigh_l')
LEG_PARENTS = {'thigh_l': None, 'calf_l': 'thigh_l', 'foot_l': 'calf_l', 'ball_l': 'foot_l'}


def _leg(knee_deg, ankle_deg=0.0, roll_deg=0.0):
    """A leg posed by knee and ankle bends about +X, its foot rolled about its own Y; bones point along -Z."""
    rx = lambda d: ac.axis_rotation('x', d)
    local = {'thigh_l': ([10.0, 0.0, 90.0], rx(0)), 'calf_l': ([0.0, 0.0, -45.0], rx(knee_deg)),
             'foot_l': ([0.0, 0.0, -40.0], ac.mat_mul(rx(ankle_deg), ac.axis_rotation('y', roll_deg))),
             'ball_l': ([0.0, 12.0, -5.0], rx(0))}
    return mr.pose_globals(local, LEG_PARENTS, LEG)


def _take_of(frames):
    return {str(i): g for i, g in enumerate(frames)}


def test_a_faithful_bake_passes_the_motion_check():
    src = _take_of([_leg(0), _leg(30, 10), _leg(60, -5)])
    r = mr.motion_check(src, src, _leg(0), _leg(0), LEG_ROLES, LEG_ROLES, band_deg=1.0)
    assert r['passed'] is True and r['frames'] == 3
    assert set(r['segments']) == {'thigh_l->calf_l', 'calf_l->foot_l'}          # feet are not aligned
    assert set(r['end_effectors']) == {'foot_l'}


@pytest.mark.parametrize('target_frames, worst', [
    ([_leg(0)] * 3, 'calf_l->foot_l'),                          # a static bake
    ([_leg(0), _leg(15, 5), _leg(30, -2)], 'calf_l->foot_l'),   # half the motion
])
def test_a_bake_that_does_not_carry_the_motion_fails(target_frames, worst):
    src = _take_of([_leg(0), _leg(30, 10), _leg(60, -5)])
    r = mr.motion_check(src, _take_of(target_frames), _leg(0), _leg(0), LEG_ROLES, LEG_ROLES, band_deg=1.0)
    assert r['passed'] is False and r['segments'][worst]['passed'] is False


def test_a_roll_that_moves_no_joint_fails_on_the_end_effector():
    src = _take_of([_leg(0), _leg(30, 10, roll_deg=20)])
    tgt = _take_of([_leg(0), _leg(30, 10, roll_deg=0)])
    r = mr.motion_check(src, tgt, _leg(0), _leg(0), LEG_ROLES, LEG_ROLES, band_deg=1.0)
    assert r['passed'] is False and r['end_effectors']['foot_l']['max_deg'] == pytest.approx(20.0, abs=1e-6)


def test_a_missing_frame_or_bone_fails_rather_than_being_skipped():
    src = _take_of([_leg(0), _leg(30)])
    r = mr.motion_check(src, _take_of([_leg(0)]), _leg(0), _leg(0), LEG_ROLES, LEG_ROLES, band_deg=1.0)
    assert r['passed'] is False and r['problems']
    cut = _take_of([_leg(0), _leg(30)])
    del cut['1']['foot_l']
    r = mr.motion_check(src, cut, _leg(0), _leg(0), LEG_ROLES, LEG_ROLES, band_deg=1.0)
    assert r['passed'] is False and any('foot_l' in p for p in r['problems'])


def test_pose_globals_applies_offsets_and_the_root_offset_as_the_engine_does():
    local = _a_pose_arm()
    off = mr.pose_offsets(local, PARENTS, ARM, ROLES, T_POSE)
    g = mr.pose_globals(local, PARENTS, ARM, off, root_offset_z=5.0, pelvis='clavicle_l')
    ref = _fk(local, off)
    assert g['clavicle_l'][0][2] == pytest.approx(ref['clavicle_l'][0][2] + 5.0)
    assert g['hand_l'][0][2] == pytest.approx(ref['hand_l'][0][2] + 5.0)   # children keep their locals: they move too


def test_a_target_without_a_role_keeps_that_segment_at_its_reference_pose():
    """Grux has no ball bones (its profile's ball roles are null): the foot keeps its reference rotation."""
    local = {'thigh_l': ([10.0, 0.0, 90.0], ac.axis_rotation('x', 0)), 'calf_l': ([0.0, 0.0, -45.0], ac.axis_rotation('x', 20)),
             'foot_l': ([0.0, 0.0, -40.0], ac.axis_rotation('x', 0))}
    parents = {'thigh_l': None, 'calf_l': 'thigh_l', 'foot_l': 'calf_l'}
    roles = {'thigh_l': 'thigh_l', 'calf_l': 'calf_l', 'foot_l': 'foot_l', 'ball_l': None}
    want = {('thigh_l', 'calf_l'): [0.0, 0.0, -1.0], ('calf_l', 'foot_l'): [0.0, 0.0, -1.0],
            ('foot_l', 'ball_l'): [0.0, 1.0, 0.0]}
    off = mr.pose_offsets(local, parents, ['thigh_l', 'calf_l', 'foot_l'], roles, want)
    assert off['foot_l'] == pytest.approx([1.0, 0.0, 0.0, 0.0], abs=1e-12)
    assert off['calf_l'] != pytest.approx([1.0, 0.0, 0.0, 0.0], abs=1e-6)


# --- the knee the Limb solver is handed (#74) ----------------------------------------------------------------------
KNEE = ['thigh_l', 'calf_l', 'foot_l']
KNEE_ROLES = {r: r for r in KNEE}
KNEE_PARENTS = {'thigh_l': None, 'calf_l': 'thigh_l', 'foot_l': 'calf_l'}


def _cmu_leg(knee_deg, hip_deg=0.0):
    """A source leg straight in its rest pose (CMU's is), the knee a hinge about the thigh's +X."""
    local = {'thigh_l': ([10.0, 0.0, 90.0], ac.axis_rotation('x', -hip_deg)),
             'calf_l': ([0.0, 0.0, -40.0], ac.axis_rotation('x', knee_deg)),
             'foot_l': ([0.0, 0.0, -40.0], ac.axis_rotation('x', 0.0))}
    return mr.pose_globals(local, KNEE_PARENTS, KNEE)


# a target leg with its own authored roll and a reference knee bent in another plane than the source's
TARGET_LEG = {'thigh_l': ([12.0, 3.0, 95.0], ac.axis_rotation('z', 30)),
              'calf_l': ([0.0, 0.0, -46.4], ac.mat_mul(ac.axis_rotation('y', 6), ac.axis_rotation('x', 2))),
              'foot_l': ([0.0, 0.0, -45.3], ac.axis_rotation('x', 0.0))}


def _fk_target(offsets, src_frame, src_pose):
    """The target leg the FK chains hand the Limb solver: each bone's retarget-pose global turned by its source
    bone's global change since the source retarget pose."""
    ret = mr.pose_globals(TARGET_LEG, KNEE_PARENTS, KNEE, offsets)
    rot = {b: ac.mat_mul(ac.mat_mul(src_frame[b][1], ac.transpose(src_pose[b][1])), ret[b][1]) for b in KNEE}
    hip = ret['thigh_l'][0]
    knee = [hip[k] + v for k, v in enumerate(ac.mat_vec(rot['thigh_l'], TARGET_LEG['calf_l'][0]))]
    ankle = [knee[k] + v for k, v in enumerate(ac.mat_vec(rot['calf_l'], TARGET_LEG['foot_l'][0]))]
    return hip, knee, ankle


def _sub(a, b):
    return [x - y for x, y in zip(a, b)]


def _norm(a):
    return math.sqrt(sum(c * c for c in a))


def _off_line(hip, knee, ankle):
    """The knee's offset from the hip-ankle line (the vector SolveTwoBoneIK normalises into its bend direction)."""
    u = [c / _norm(_sub(ankle, hip)) for c in _sub(ankle, hip)]
    v = _sub(knee, hip)
    d = sum(x * y for x, y in zip(v, u))
    return [v[k] - d * u[k] for k in range(3)]


def _ue_two_bone(hip, knee, ankle, goal):
    """5.9 LimbSolver.cpp SolveTwoBoneIK (:223-290) before any bend is cached: (thigh, calf) lengths it leaves.
    The bend direction is the knee's offset from the hip-goal line through GetSafeNormal(UE_KINDA_SMALL_NUMBER),
    which returns zero when the offset's SQUARED length is under 1e-4 (Vector.h:2067): a knee within 0.01 cm."""
    a, c = _norm(_sub(knee, hip)), _norm(_sub(ankle, knee))
    b = _norm(_sub(goal, hip))
    cos_c = (a * a + b * b - c * c) / (2 * a * b)
    u = [x / b for x in _sub(goal, hip)]
    v = _off_line(hip, knee, goal)
    s2 = sum(x * x for x in v)
    bend = [0.0, 0.0, 0.0] if s2 < 1e-4 else [x / math.sqrt(s2) for x in v]
    sin_c = math.sqrt(max(0.0, 1.0 - cos_c * cos_c))
    new_knee = [hip[k] + a * (u[k] * cos_c + bend[k] * sin_c) for k in range(3)]
    return _norm(_sub(new_knee, hip)), _norm(_sub(goal, new_knee))


def _knee_case(bend=True):
    src_pose = _cmu_leg(0.0)
    take = {f: _cmu_leg(k, h) for f, (k, h) in enumerate([(0.0, 5.0), (0.0, 10.0), (20.0, 15.0), (45.0, 20.0)])}
    want = mr.segment_directions(src_pose, KNEE_ROLES)
    if bend:
        want = mr.bend_knees(want, src_pose, take, KNEE_ROLES)
    return src_pose, take, want, mr.pose_offsets(TARGET_LEG, KNEE_PARENTS, KNEE, KNEE_ROLES, want)


def test_a_straight_source_knee_reaches_the_limb_solver_bent_so_it_keeps_the_leg_lengths():
    """#74: copying the source's straight rest leg put the target's retarget-pose knee exactly on the hip-ankle
    line, so every frame the source knee is straight handed the solver no bend direction: the knee landed on the
    line and the thigh came out a*cosC long. The take's knee bend direction keeps it off the line."""
    full = _norm(_sub(TARGET_LEG['calf_l'][0], [0, 0, 0])) + _norm(TARGET_LEG['foot_l'][0])
    for bend in (False, True):
        src_pose, take, _, off = _knee_case(bend)
        for f in (0, 1):                                    # the source knee exactly straight
            hip, knee, ankle = _fk_target(off, take[f], src_pose)
            goal = [hip[k] + 0.97 * full * c / _norm(_sub(ankle, hip)) for k, c in enumerate(_sub(ankle, hip))]
            thigh, calf = _ue_two_bone(hip, knee, ankle, goal)
            if bend:
                assert _norm(_off_line(hip, knee, ankle)) > 10 * 0.01            # ten times the solver's threshold
                assert (thigh, calf) == (pytest.approx(46.4, abs=1e-6), pytest.approx(45.3, abs=1e-6))
            else:                                           # the proven-OFF: the fault as measured on the bake
                assert _norm(_off_line(hip, knee, ankle)) < 1e-9
                assert 46.4 - thigh > 1.0 and 45.3 - calf > 1.0


def test_the_bend_lies_in_the_takes_own_knee_plane_so_a_bending_knee_does_not_pop():
    """The target knee bends the way the source's does: the minimal bend and the take's bend add in one plane, and
    the knee's side never flips between a straight frame and the next (a flip would swing the solved knee across)."""
    src_pose, take, want, off = _knee_case()
    sides = []
    for f in sorted(take):
        hip, knee, ankle = _fk_target(off, take[f], src_pose)
        s_hip, s_knee, s_ankle = take[f]['thigh_l'][0], take[f]['calf_l'][0], take[f]['foot_l'][0]
        t, s = _off_line(hip, knee, ankle), _off_line(s_hip, s_knee, s_ankle)
        sides.append([c / _norm(t) for c in t])
        if _norm(s) > 1e-9:
            # same side as the source's knee, mapped through the thigh's turn since the retarget poses
            assert sum(a * b for a, b in zip(sides[-1], [c / _norm(s) for c in s])) > 0.99
    for a, b in zip(sides, sides[1:]):
        assert sum(x * y for x, y in zip(a, b)) > 0.95
    t_dir, c_dir = want[('thigh_l', 'calf_l')], want[('calf_l', 'foot_l')]
    assert math.degrees(math.acos(sum(a * b for a, b in zip(t_dir, c_dir)))) == pytest.approx(mr.KNEE_BEND_DEG)


def test_the_knee_bend_turns_only_the_calf_and_adds_to_a_bent_rest_knee():
    src_pose = _cmu_leg(0.0)
    take = {0: _cmu_leg(30.0), 1: _cmu_leg(0.0)}
    want = mr.segment_directions(src_pose, KNEE_ROLES)
    got = mr.bend_knees(want, src_pose, take, KNEE_ROLES)
    assert got[('thigh_l', 'calf_l')] == want[('thigh_l', 'calf_l')]
    assert want == mr.segment_directions(src_pose, KNEE_ROLES)                      # the input is not mutated
    bent_rest = _cmu_leg(10.0)
    want = mr.segment_directions(bent_rest, KNEE_ROLES)
    got = mr.bend_knees(want, bent_rest, take, KNEE_ROLES)
    ang = lambda w: math.degrees(math.acos(sum(a * b for a, b in zip(w[('thigh_l', 'calf_l')],
                                                                      w[('calf_l', 'foot_l')]))))
    assert ang(got) == pytest.approx(10.0 + mr.KNEE_BEND_DEG)


def test_a_take_whose_knee_never_bends_is_refused():
    src_pose = _cmu_leg(0.0)
    with pytest.raises(ValueError, match='thigh_l'):
        mr.bend_knees(mr.segment_directions(src_pose, KNEE_ROLES), src_pose, {0: _cmu_leg(0.0, 5.0)}, KNEE_ROLES)


def test_a_body_without_ball_bones_gets_source_legs_ending_at_the_foot():
    no_ball = {'ball_l': None, 'ball_r': None}
    chains = {c[0]: (c[1], c[2]) for c in mr.source_chains(_canon(), mr.source_roles(no_ball))}
    assert chains['LeftLeg'] == ('lfemur', 'lfoot') and chains['RightLeg'] == ('rfemur', 'rfoot')
    with_ball = {c[0]: (c[1], c[2]) for c in mr.source_chains(_canon(), mr.source_roles({'ball_l': 'ball_l',
                                                                                         'ball_r': 'ball_r'}))}
    assert with_ball['LeftLeg'] == ('lfemur', 'ltoes')


def test_one_to_one_only_where_both_chains_have_the_same_bones():
    src_parents = dict(CMU_BONES)
    src = mr.source_chains(_canon(), mr.source_roles({'ball_l': None, 'ball_r': None}))
    tgt_parents = {'pelvis': None, 'thigh_l': 'pelvis', 'calf_l': 'thigh_l', 'foot_l': 'calf_l',
                   'clavicle_l': 'pelvis', 'upperarm_l': 'clavicle_l', 'lowerarm_l': 'upperarm_l',
                   'hand_l': 'lowerarm_l', 'head': 'pelvis'}
    tgt = [('LeftLeg', 'thigh_l', 'foot_l'), ('LeftArm', 'upperarm_l', 'hand_l'), ('Head', 'head', 'head')]
    # leg: femur, tibia, foot against thigh, calf, foot; arm: humerus, radius, wrist, hand against three bones
    assert mr.chain_rotation_modes(src, src_parents, tgt, tgt_parents) == {'LeftLeg': 'ONE_TO_ONE'}
    with pytest.raises(ValueError):
        mr.chain_bones('hand_l', 'thigh_l', tgt_parents)


def test_the_recorded_retarget_evidence_passes_both_bodies_and_fails_every_proven_off():
    import json
    import os
    path = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'Plugins', 'MotionTerminal',
                        'Tests', 'Mocap', 'retarget_evidence_07_01.json')
    with open(path, encoding='utf-8') as fh:
        ev = json.load(fh)
    for body, r in ev['bodies'].items():
        assert r['passed'] is True and r['frames'] == 316 and not r['problems'], body
        assert max(r['segments'].values()) <= r['band_deg'] and max(r['end_effectors'].values()) <= r['band_deg']
        assert r['travel'] and max(r['travel'].values()) <= r['band_deg']          # 07_01 is a walk: it travels
        assert r['root_height_cm']['max_abs'] <= 0.5 and r['target_ground_offset_cm'] < 0  # rooted; pose lowered
    for body, r in ev['proven_off']['zero_offsets'].items():
        assert r['passed'] is False and max(r['segments'].values()) > 45, body
    assert min(ev['proven_off']['every_chain_interpolated']['ParagonGrux'].values()) > 5.0
    assert min(ev['proven_off']['source_leg_to_toes_on_a_body_without_balls']['ParagonGrux'].values()) > 5.0


def _moved(frame, d):
    return {b: ([p[k] + d[k] for k in range(3)], r) for b, (p, r) in frame.items()}


def test_a_body_travelling_another_way_fails_on_travel_where_segments_cannot_see_it():
    """Review of #58: endpoint subtraction cancels whole-body translation; a sideways or static body passed."""
    src = _take_of([_moved(_leg(0), [0, 0, 0]), _moved(_leg(30, 10), [20, 0, 0]), _moved(_leg(60, -5), [40, 0, 0])])
    same = _take_of([_moved(_leg(0), [0, 0, 0]), _moved(_leg(30, 10), [25, 0, 0]), _moved(_leg(60, -5), [50, 0, 0])])
    r = mr.motion_check(src, same, _leg(0), _leg(0), LEG_ROLES, LEG_ROLES, band_deg=1.0)
    assert r['passed'] is True and r['travel']['pelvis']['max_deg'] < 1e-9        # longer strides, same direction
    for wrong in ([0, 0, 0], [0, 1000, 100]):                                      # stays put; goes sideways and up
        tgt = _take_of([_moved(_leg(0), [0, 0, 0]), _moved(_leg(30, 10), wrong), _moved(_leg(60, -5), wrong)])
        r = mr.motion_check(src, tgt, _leg(0), _leg(0), LEG_ROLES, LEG_ROLES, band_deg=1.0)
        assert r['passed'] is False and r['travel']['pelvis']['passed'] is False
        assert all(v['passed'] for v in r['segments'].values())                   # the old rows still pass it


def test_travel_follows_the_hips_not_a_pelvis_bone_that_sits_elsewhere_over_them():
    """Round 19 plant4: the retargeter lands the hips at k x the source's, so a body whose pelvis bone sits 6 cm
    behind its hips (the source's sits on them) has its pelvis bone swing about the hips as it turns; the travel row
    reads the hips, which carry the source's direction exactly, and still fails hips that go another way."""
    import math as _m
    roles = {'pelvis': 'pelvis', 'thigh_l': 'thigh_l', 'thigh_r': 'thigh_r'}
    ident = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))

    def body(hips, yaw, behind, k=1.0):
        c, s = _m.cos(_m.radians(yaw)), _m.sin(_m.radians(yaw))
        fwd, left = [c, s], [-s, c]
        h = [k * hips[0], k * hips[1]]
        return {'pelvis': ([h[0] - behind * fwd[0], h[1] - behind * fwd[1], 100.0], ident),
                'thigh_l': ([h[0] + 10 * left[0], h[1] + 10 * left[1], 90.0], ident),
                'thigh_r': ([h[0] - 10 * left[0], h[1] - 10 * left[1], 90.0], ident)}

    path = [([0.0, 0.0], 0.0), ([6.0, 4.0], 60.0), ([12.0, 9.0], 150.0), ([15.0, 10.0], 230.0)]   # 18 cm, turning
    src = {str(i): body(h, y, 0.0) for i, (h, y) in enumerate(path)}
    tgt = {str(i): body(h, y, 6.0, k=1.06) for i, (h, y) in enumerate(path)}
    r = mr.motion_check(src, tgt, src['0'], tgt['0'], roles, roles, band_deg=1.0)
    assert r['travel']['pelvis']['max_deg'] < 1e-9 and r['travel']['pelvis']['passed'] is True
    # the pelvis bones alone part by the turning offset (what the row read before)
    p = lambda fr: fr['pelvis'][0]
    d = lambda a, b: [a[0] - b[0], a[1] - b[1]]
    ds, dt = d(p(src['1']), p(src['0'])), d(p(tgt['1']), p(tgt['0']))
    off = _m.degrees(abs(_m.atan2(ds[0] * dt[1] - ds[1] * dt[0], ds[0] * dt[0] + ds[1] * dt[1])))
    assert off > 5.0
    side = {str(i): body([h[1], -h[0]], y, 6.0) for i, (h, y) in enumerate(path)}             # hips go sideways
    assert mr.motion_check(src, side, src['0'], side['0'], roles, roles, band_deg=1.0)['travel']['pelvis']['passed'] is False


def test_an_in_place_take_has_no_travel_row_and_still_passes():
    src = _take_of([_leg(0), _leg(30, 10)])
    r = mr.motion_check(src, src, _leg(0), _leg(0), LEG_ROLES, LEG_ROLES, band_deg=1.0)
    assert r['passed'] is True and r['travel'] == {}


def test_two_segments_turning_one_bone_are_refused():
    roles = dict(ROLES, upperarm_l='clavicle_l')
    with pytest.raises(ValueError, match='both turn'):
        mr.pose_offsets(_a_pose_arm(), PARENTS, ARM, roles, T_POSE)


def test_the_ground_offset_puts_the_lowest_sole_point_on_the_floor():
    """A pose whose soles float (Aurora's retarget pose: 8-17 cm up, measured) is lowered by exactly the lowest one."""
    pose = _leg(30)                                     # a bent knee lifts the foot off z = 0
    lm = {s: {'foot_bone': 'foot_l', 'ball_bone': 'ball_l', 'heel': [0.0, -5.0, -6.0], 'ball': [0.0, 3.0, -2.0]}
          for s in 'lr'}
    off = mr.ground_offset(pose, lm)
    heel = pose['foot_l'][0][2] + ac.mat_vec(pose['foot_l'][1], [0.0, -5.0, -6.0])[2]
    ball = pose['ball_l'][0][2] + ac.mat_vec(pose['ball_l'][1], [0.0, 3.0, -2.0])[2]
    assert off == pytest.approx(-min(heel, ball)) and off < 0
    lowered = mr.pose_globals(*_leg_local(30), root_offset_z=off, pelvis='thigh_l')
    assert mr.ground_offset(lowered, lm) == pytest.approx(0.0, abs=1e-9)


def _leg_local(knee):
    rx = lambda d: ac.axis_rotation('x', d)
    local = {'thigh_l': ([10.0, 0.0, 90.0], rx(0)), 'calf_l': ([0.0, 0.0, -45.0], rx(knee)),
             'foot_l': ([0.0, 0.0, -40.0], rx(0)), 'ball_l': ([0.0, 12.0, -5.0], rx(0))}
    return local, LEG_PARENTS, LEG


# --- leg IK foot planting (#60) --------------------------------------------------------------------------------
PARAGON = {'pelvis': 'pelvis', 'spine': ['spine_01', 'spine_02', 'spine_03'], 'neck': 'neck_01', 'head': 'head',
           'clavicle_l': 'clavicle_l', 'clavicle_r': 'clavicle_r', 'upperarm_l': 'upperarm_l',
           'upperarm_r': 'upperarm_r', 'lowerarm_l': 'lowerarm_l', 'lowerarm_r': 'lowerarm_r', 'hand_l': 'hand_l',
           'hand_r': 'hand_r', 'thigh_l': 'thigh_l', 'thigh_r': 'thigh_r', 'calf_l': 'calf_l', 'calf_r': 'calf_r',
           'foot_l': 'foot_l', 'foot_r': 'foot_r', 'ball_l': 'ball_l', 'ball_r': 'ball_r'}
PARAGON_PARENTS = {'root': None, 'pelvis': 'root', 'spine_01': 'pelvis', 'spine_02': 'spine_01',
                   'spine_03': 'spine_02', 'neck_01': 'spine_03', 'neck_02': 'neck_01', 'head': 'neck_02'}
for _s in 'lr':
    PARAGON_PARENTS.update({'clavicle_' + _s: 'spine_03', 'upperarm_' + _s: 'clavicle_' + _s,
                            'lowerarm_' + _s: 'upperarm_' + _s, 'hand_' + _s: 'lowerarm_' + _s,
                            'thigh_' + _s: 'pelvis', 'calf_' + _s: 'thigh_' + _s, 'foot_' + _s: 'calf_' + _s,
                            'ball_' + _s: 'foot_' + _s})


def test_mocap_chains_end_legs_at_the_foot_and_split_the_toes_off():
    with_ball = {c[0]: (c[1], c[2]) for c in mr.mocap_chains(PARAGON, PARAGON_PARENTS)}
    assert with_ball['LeftLeg'] == ('thigh_l', 'foot_l') and with_ball['LeftToe'] == ('ball_l', 'ball_l')
    no_ball = {c[0]: (c[1], c[2]) for c in mr.mocap_chains(dict(PARAGON, ball_l=None, ball_r=None), PARAGON_PARENTS)}
    assert no_ball['RightLeg'] == ('thigh_r', 'foot_r') and 'RightToe' not in no_ball
    src = {c[0]: (c[1], c[2]) for c in mr.mocap_chains(mr.source_roles(PARAGON), dict(CMU_BONES))}
    assert src['LeftLeg'] == ('lfemur', 'lfoot') and src['LeftToe'] == ('ltoes', 'ltoes')


def test_mocap_arms_map_one_to_one_with_the_hand_its_own_chain():
    """#65: a 4-to-3 interpolated arm spread the CMU wrist into Grux's forearm; split so both chains match."""
    tgt = {c[0]: (c[1], c[2]) for c in mr.mocap_chains(PARAGON, PARAGON_PARENTS)}
    src = {c[0]: (c[1], c[2]) for c in mr.mocap_chains(mr.source_roles(PARAGON), dict(CMU_BONES))}
    assert tgt['LeftArm'] == ('upperarm_l', 'lowerarm_l') and tgt['LeftHand'] == ('hand_l', 'hand_l')
    # the source hand chain takes the CMU wrist too: no bone between the forearm and hand chains is left out
    assert src['RightArm'] == ('rhumerus', 'rradius') and src['RightHand'] == ('rwrist', 'rhand')
    assert src['LeftHand'] == ('lwrist', 'lhand')
    tc = [c for c in mr.mocap_chains(PARAGON, PARAGON_PARENTS) if c[0].endswith(('Arm', 'Hand'))]
    sc = [c for c in mr.mocap_chains(mr.source_roles(PARAGON), dict(CMU_BONES)) if c[0].endswith(('Arm', 'Hand'))]
    modes = mr.chain_rotation_modes(sc, dict(CMU_BONES), tc, PARAGON_PARENTS)
    assert modes.get('LeftArm') == modes.get('RightArm') == 'ONE_TO_ONE'
    # 1 target bone against 2 source bones: INTERPOLATED (param 1.0 samples the source's last bone, the hand);
    # ONE_TO_ONE would hand the target hand the wrist (FKChainsOp.cpp:298-301)
    assert 'LeftHand' not in modes and 'RightHand' not in modes
    # the target hand chain is still one bone, so its retargeter warning stays expected
    assert set(mr.core.single_bone_chains(sc, tc)) == {'LeftHand', 'RightHand'}
    # every bone from the upper arm to the hand is in exactly one chain on both sides (the retarget pose's arm
    # bones, arm_bones, then all belong to a chain: the neutral-frame offset on lwrist is the hand chain's start)
    for chains, parents, roles in ((sc, dict(CMU_BONES), mr.CMU_ROLES), (tc, PARAGON_PARENTS, PARAGON)):
        for s in 'lr':
            arm = mr.chain_bones(roles['upperarm_' + s], roles['hand_' + s], parents)
            covered = [b for c in chains for b in mr.chain_bones(c[1], c[2], parents)
                       if c[0] in ('LeftArm', 'LeftHand', 'RightArm', 'RightHand')]
            assert all(covered.count(b) == 1 for b in arm), (arm, covered)


def _rel(a, b):
    """Matrix of UE's A.GetRelativeTransform(B) rotation (A * B^-1 in UE order): B^T A for column matrices."""
    return mr.acclaim.mat_mul(mr.acclaim.transpose(b), a)


def _fk_hand(src_chain, src_parents, src_init, src_cur, tgt_parent_init, tgt_parent_cur, tgt_hand_init):
    """The FK op's rotation for a ONE-bone target chain (the hand) from a source chain, as FKChainsOp.cpp computes
    it: the encoder keeps each chain bone's local rotation against its skeletal parent (:43); the decoder re-roots the
    chain on the target chain parent's current global, offset by the retarget pose (:167-171, :48-61); a one-bone
    target chain (param 1.0) samples the source chain's LAST bone (IKRetargetProcessor.cpp:689-692); the target
    takes that bone's global delta (:343-351). Rotations only, column matrices (global = parent @ local)."""
    mm, tr = mr.acclaim.mat_mul, mr.acclaim.transpose
    parent = src_parents[src_chain[0]]
    rebased = mm(tgt_parent_cur, _rel(src_init[parent], tgt_parent_init))
    for b in src_chain:
        rebased = mm(rebased, _rel(src_cur[b], src_cur[src_parents[b]]))
    delta = mm(rebased, tr(src_init[src_chain[-1]]))
    return mm(delta, tgt_hand_init)


def test_the_hand_chain_carries_the_wrist_through_the_fk_rebase():
    """#65 round 3: with the source hand chain lhand alone, both bodies' hands were off the source by exactly the
    CMU wrist's local rotation since its retarget pose (30.75 / 36.73 deg on 07_01, 71.80 / 63.13 on 93_03). The
    wrist -> hand chain carries it: the target hand's rotation since its retarget pose equals the source hand's."""
    mm, tr, rot = mr.acclaim.mat_mul, mr.acclaim.transpose, mr.acclaim.matrix_from_quat
    parents = dict(CMU_BONES)
    # source retarget pose (init) and a frame (cur): radius, wrist (a twist, as CMU's lwrist ry) and hand locals
    init = {'lhumerus': rot(_q([0, 0, 1], 20))}
    init['lradius'] = mm(init['lhumerus'], rot(_q([1, 0, 0], 30)))
    init['lwrist'] = mm(init['lradius'], rot(_q([0, 1, 0], 5)))
    init['lhand'] = mm(init['lwrist'], rot(_q([1, 0, 0], 10)))
    cur = {'lhumerus': rot(_q([0.6, 0, 0.8], 50))}
    cur['lradius'] = mm(cur['lhumerus'], rot(_q([1, 0, 0], 70)))
    cur['lwrist'] = mm(cur['lradius'], rot(_q([0, 1, 0], 41)))      # 36 deg of twist since the retarget pose
    cur['lhand'] = mm(cur['lwrist'], rot(_q([0.8, 0, 0.6], 25)))
    # a target forearm and hand with their own retarget pose; the arm chain (ONE_TO_ONE) gave the forearm the
    # radius's global delta exactly (the 0.0001 deg rows)
    la0 = rot(_q([0, 0.6, 0.8], 15))
    hand0 = mm(la0, rot(_q([1, 0, 0], -12)))
    la = mm(mm(cur['lradius'], tr(init['lradius'])), la0)
    want = mm(cur['lhand'], tr(init['lhand']))                        # the source hand's delta (motion_check)
    src = {c[0]: c for c in mr.mocap_chains(mr.source_roles(PARAGON), parents)}
    chain = mr.chain_bones(src['LeftHand'][1], src['LeftHand'][2], parents)
    got = mm(_fk_hand(chain, parents, init, cur, la0, la, hand0), tr(hand0))
    assert mr._rot_angle(mm(got, tr(want))) < 1e-9
    # the round-3 chain (lhand alone): off by exactly the wrist's local rotation since its retarget pose
    old = mm(_fk_hand(['lhand'], parents, init, cur, la0, la, hand0), tr(hand0))
    assert mr._rot_angle(mm(old, tr(want))) == pytest.approx(36.0, abs=1e-6)


def test_the_target_rig_gets_a_foot_goal_and_a_limb_solver_per_leg():
    goals, chain_goals, solvers = mr.ik_rig_goals(PARAGON)
    assert goals == [('LeftFootGoal', 'foot_l'), ('RightFootGoal', 'foot_r')]
    assert chain_goals == {'LeftLeg': 'LeftFootGoal', 'RightLeg': 'RightFootGoal'}
    assert [(s['start_bone'], s['goals']) for s in solvers] == [('thigh_l', ['LeftFootGoal']),
                                                               ('thigh_r', ['RightFootGoal'])]


IK = {'legs': ['LeftLeg', 'RightLeg'], 'blend': mr.BLEND, 'ik_enabled': True, 'scale': 1.3,
      'offsets': {'LeftLeg': [0.0, 2.0, 0.0], 'RightLeg': [0.0, -2.0, 0.0]}}


def _ik_read(**over):
    d = {'run_ik': {'LeftLeg': True, 'RightLeg': True, 'Spine': True},
         'blend': {'parent': 'RunIK', 'run_ik_name': 'RunIK', 'enabled': True,
                   'chains': {leg: dict(mr.BLEND) for leg in IK['legs']}, 'index': 2},
         'scale': {'parent': 'RunIK', 'enabled': True, 'index': 3,
                   'chains': {leg: {'scale_horizontal': 1.3, 'scale_vertical': 1.0, 'scale_along_chain': 1.0}
                              for leg in IK['legs']}},
         'offset': {'parent': 'RunIK', 'enabled': True, 'index': 4,
                    'chains': {'LeftLeg': [0.0, 2.0, 0.0], 'RightLeg': [0.0, -2.0, 0.0]}}}
    d.update(over)
    return d


def test_the_foot_planting_read_back_matches_or_says_why():
    assert mr.ik_mismatch(IK, _ik_read()) == []
    off = dict(IK, ik_enabled=False)
    assert any('enable_ik' in g for g in mr.ik_mismatch(off, _ik_read()))       # the proven-OFF reads back too
    bad = _ik_read(blend=dict(_ik_read()['blend'], parent='FK'))
    assert any('child' in g for g in mr.ik_mismatch(IK, bad))
    axis = _ik_read()
    axis['blend']['chains']['LeftLeg']['translation_per_axis_alpha'] = [1.0, 1.0, 1.0]
    assert any('translation_per_axis_alpha' in g for g in mr.ik_mismatch(IK, axis))
    assert mr.ik_mismatch(IK, _ik_read(blend=None)) == ['no Blend to Source op']
    assert any('Scale Goals' in g for g in mr.ik_mismatch(dict(IK, scale=1.0), _ik_read()))
    assert mr.ik_mismatch(IK, _ik_read(scale=None)) == ['no Scale Goals op']


def test_reported_segments_are_shown_but_do_not_fail_the_motion_check():
    src = _take_of([_leg(0), _leg(30, 10)])
    tgt = _take_of([_leg(0), _leg(10, 10)])                      # IK bent the knee less than the source
    r = mr.motion_check(src, tgt, _leg(0), _leg(0), LEG_ROLES, LEG_ROLES, band_deg=1.0)
    assert r['passed'] is False
    r = mr.motion_check(src, tgt, _leg(0), _leg(0), LEG_ROLES, LEG_ROLES, band_deg=1.0,
                        reported=('thigh_l->calf_l', 'calf_l->foot_l'))
    assert all(v['passed'] for v in r['segments'].values()) and r['segments']['calf_l->foot_l']['reported'] is True
    # (the foot's own rotation row still bands: here it turned with the knee; with IK the goal carries the source's)
    assert r['segments']['calf_l->foot_l']['max_deg'] > 1.0          # still reported with its number


def test_leg_ik_reduces_body_slide_and_switching_it_off_brings_the_slide_back():
    """#60: the same 07_01 bodies baked with leg IK on and off; IK on must lower every body's worst slide and put
    more windows within 2 cm; off must show the old numbers (the proven-OFF)."""
    import json
    import os
    path = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'Plugins', 'MotionTerminal',
                        'Tests', 'Mocap', 'ik_evidence.json')
    with open(path, encoding='utf-8') as fh:
        ev = json.load(fh)
    s = ev['cmu07_07_01']['summary']
    for body in ('ParagonAurora', 'ParagonGrux'):
        assert s['ik_on'][body]['max_cm'] < s['ik_off'][body]['max_cm'], body
        assert s['ik_on'][body]['within_2cm'] > s['ik_off'][body]['within_2cm'], body
        assert s['ik_off'][body]['within_2cm'] == 0, body
    assert ev['cmu07_07_01']['ik_off']['ParagonAurora']['r:heel:5-50'] == pytest.approx(4.838, abs=0.01)


def test_posture_bones_keep_their_pose_and_are_checked_as_motion_since_the_retarget_pose():
    """#64: spine, neck and head are not aligned to the source (Grux looked upward); the check compares their
    rotation since each side's retarget pose, so a body with its own hunch passes and a stiff spine fails."""
    assert not any(a.startswith(('spine', 'neck')) for a, _ in mr.SEGMENTS)
    roles = {'spine': ['thigh_l', 'calf_l'], 'neck': 'foot_l', 'head': 'ball_l', 'pelvis': 'thigh_l'}
    src = _take_of([_leg(0), _leg(30, 10)])
    hunched = _take_of([_leg(20), _leg(50, 10)])                 # its own posture, the same motion
    r = mr.motion_check(src, hunched, _leg(0), _leg(20), roles, roles, band_deg=1.0)
    assert {'spine_first', 'spine_last', 'neck', 'head'} <= set(r['end_effectors'])
    assert all(v['passed'] for v in r['end_effectors'].values())
    stiff = _take_of([_leg(20), _leg(20)])                       # the posture kept, the motion lost
    r = mr.motion_check(src, stiff, _leg(0), _leg(20), roles, roles, band_deg=1.0)
    assert r['passed'] is False and not r['end_effectors']['spine_last']['passed']


def test_carry_bones_are_fingers_and_weapons_never_the_arms():
    """Round 2: overwriting clavicle to hand with the idle made the arms stiff; the arms now take the source's
    motion, and only what hangs from the hands (and the weapons) comes from the idle."""
    parents = dict(PARAGON_PARENTS, index_01_l='hand_l', weapon_r='hand_r', weapon_l='root', ik_hand_root='root',
                   ik_hand_l='ik_hand_root', **{'VB root_weapon': 'root'})
    got = mr.carry_bones(parents, PARAGON)
    assert {'index_01_l', 'weapon_r', 'weapon_l', 'ik_hand_root', 'ik_hand_l'} == set(got)
    assert not set(got) & set(mr.arm_bones(PARAGON, parents))


def _rz(d):
    return ac.axis_rotation('z', d)


def test_the_neutral_frame_is_a_real_frame_at_the_middle_of_the_swing():
    """A swing from -30 to +30 deg: the medoid frame is the one near 0, never an extreme; a sustained hold
    elsewhere does not drag it to a pose that was never held."""
    parents = {'chest': None, 'arm': 'chest'}
    swing = [-30, -20, -10, 0, 10, 20, 30, 20, 10, 0, -10, -20]
    frames = {str(i): {'chest': ([0, 0, 0], _rz(0)), 'arm': ([0, 0, 0], _rz(d))} for i, d in enumerate(swing)}
    k = mr.neutral_frame(frames, ['arm'], parents, stride=1)
    assert swing[int(k)] == 0
    # chest-relative: the chest turning with the arm leaves the arm's own pose unchanged
    turned = {f: {'chest': ([0, 0, 0], _rz(40)), 'arm': ([0, 0, 0], ac.mat_mul(_rz(40), v['arm'][1]))}
              for f, v in frames.items()}
    assert swing[int(mr.neutral_frame(turned, ['arm'], parents, stride=1))] == 0


def test_arm_pose_offsets_put_each_bone_at_the_wanted_local_rotation():
    ref = {'arm': ([0, 0, 0], _rz(25))}
    off = mr.arm_pose_offsets(ref, {'arm': _rz(70)})
    got = ac.mat_mul(ref['arm'][1], ac.matrix_from_quat(off['arm']))
    assert [c for r in got for c in r] == pytest.approx([c for r in _rz(70) for c in r])


def _grip_frames(weapon_follows):
    out = {}
    for i, d in enumerate([0, 20, 40, 20, 0]):
        hand = ([30.0, 0.0, 100.0], _rz(d))
        tip = ac.mat_vec(_rz(d), [10.0, 0.0, 0.0]) if weapon_follows else [10.0, 0.0, 0.0]
        out[str(i)] = {'hand_l': ([-30.0, 5.0 * d, 100.0], _rz(0)), 'hand_r': hand,   # both hands move
                       'weapon_r': ([hand[0][0] + tip[0], tip[1], 100.0 + tip[2]], hand[1])}
    return out


def test_the_grip_check_fails_a_weapon_that_does_not_move_with_its_hand():
    roles = {'hand_l': 'hand_l', 'hand_r': 'hand_r'}
    held = mr.grip_check(_grip_frames(True), {'weapon_r': 'hand_r'}, roles, ['weapon_r'], 1.0)
    assert held['passed'] and held['weapons']['weapon_r']['hand'] == 'hand_r'
    dropped = mr.grip_check(_grip_frames(False), {'weapon_r': 'root'}, roles, ['weapon_r'], 1.0)
    assert dropped['passed'] is False and dropped['weapons']['weapon_r']['drift_cm'] > 1.0
    assert mr.grip_check(_grip_frames(True), {}, roles, [], 1.0)['passed'] is False


def test_strap_clearance_finds_a_thigh_reaching_into_a_strap():
    """#70: a strap bone hanging from the pelvis, a thigh capsule (radius 10) owned by the thigh; the thigh swinging
    forward brings the capsule onto the strap."""
    ident = ac.axis_rotation('x', 0)
    profile = {'chains': [{'root': 'belt', 'bones': ['belt', 'strap']}],
               'colliders': {'shapes': [{'name': 'thigh_cap', 'owner': 'thigh', 'type': 'capsule',
                                         'local': {'translation': [0.0, 0.0, -20.0], 'rotation_xyzw': [0, 0, 0, 1],
                                                   'radius_cm': 10.0, 'length_cm': 30.0}}],
                             'chains': {'belt': {'particle_radius_cm': 2.0, 'collides_with': ['thigh_cap']}}}}
    assert mr.clearance_bones(profile) == ['belt', 'strap', 'thigh']
    frames = {}
    for k, y in enumerate([0.0, 10.0, 20.0]):                   # the thigh capsule moves toward the strap at y = 25
        frames[str(k)] = {'belt': ([0.0, 0.0, 100.0], ident), 'strap': ([0.0, 25.0, 80.0], ident),
                          'thigh': ([0.0, y, 100.0], ident)}
    got = mr.strap_clearance(frames, profile, [0.0, 0.5, 1.0])['belt']
    assert got['checks_run'] == 3 and got['min_clearance_cm'] == pytest.approx(25.0 - 20.0 - 10.0 - 2.0)
    assert got['worst_t'] == 1.0


def test_a_stiff_arm_fails_the_arm_rotation_rows():
    """The proven-OFF of round 2's idle overwrite: arms held at the carry while the source swings fail the banded
    arm rotation rows; arms swinging the source's way around a different carry pose pass."""
    roles = {'pelvis': 'thigh_l', 'upperarm_l': 'calf_l'}
    src = _take_of([_leg(0), _leg(30, 10)])
    carried = _take_of([_leg(20), _leg(50, 10)])
    r = mr.motion_check(src, carried, _leg(0), _leg(20), roles, roles, band_deg=1.0, delta_roles=['upperarm_l'])
    assert r['end_effectors']['upperarm_l']['passed']
    stiff = _take_of([_leg(20), _leg(20)])
    r = mr.motion_check(src, stiff, _leg(0), _leg(20), roles, roles, band_deg=1.0, delta_roles=['upperarm_l'])
    assert not r['end_effectors']['upperarm_l']['passed']


def _stance_frames(feet_apart, hips_apart):
    f = {'thigh_l': ([hips_apart / 2, 0.0, 90.0], None), 'thigh_r': ([-hips_apart / 2, 0.0, 90.0], None),
         'foot_l': ([feet_apart / 2, 5.0, 10.0], None), 'foot_r': ([-feet_apart / 2, -20.0, 10.0], None)}
    return {'0': f}, f


def test_stance_offsets_set_feet_apart_for_the_bodys_hips():
    """#66: the source walks with its feet 0.6 of its hip width apart; a body with hips 33 cm apart, whose goals sit
    at 1.3 x the source spacing, moves each foot by half the difference along its hips' axis."""
    roles = {'thigh_l': 'thigh_l', 'thigh_r': 'thigh_r', 'foot_l': 'foot_l', 'foot_r': 'foot_r'}
    src, src_pose = _stance_frames(12.0, 20.0)
    ident = [[1.0, 0, 0], [0, 1.0, 0], [0, 0, 1.0]]
    tgt_pose = {'thigh_l': ([16.5, 0.0, 120.0], ident), 'thigh_r': ([-16.5, 0.0, 120.0], ident),
                'foot_l': ([8.0, 0.0, 10.0], ident), 'foot_r': ([-8.0, 0.0, 10.0], ident)}
    off, plan = mr.stance_offsets(src, roles, src_pose, tgt_pose, roles, 1.3)
    assert plan['want_feet_cm'] == pytest.approx(33.0 * 12.0 / 20.0)
    half = (33.0 * 0.6 - 1.3 * 12.0) / 2
    assert off['LeftLeg'] == pytest.approx([half, 0.0, 0.0]) and off['RightLeg'] == pytest.approx([-half, 0.0, 0.0])
    s = mr.stance(src, roles, src_pose, src, roles, src_pose)
    assert s['source_ratio'] == pytest.approx(0.6) and s['body_over_source'] == pytest.approx(1.0)


def test_stance_offsets_lie_sideways_on_the_planted_goal():
    """Round 19 plant3: Offset Goals turns the offset by the goal's rotation that frame, and a planted source foot is
    turned from its retarget pose (07_01: 25 deg), which the goal inherits; an offset laid sideways in the retarget
    pose's foot frame tipped into the floor. Laid in the planted goal's frame it stays sideways and level there."""
    import math as _m
    roles = {'thigh_l': 'thigh_l', 'thigh_r': 'thigh_r', 'foot_l': 'foot_l', 'foot_r': 'foot_r'}
    c, s_ = _m.cos(_m.radians(25.0)), _m.sin(_m.radians(25.0))
    roll = [[c, 0.0, s_], [0.0, 1.0, 0.0], [-s_, 0.0, c]]               # 25 deg about the travel axis (y)
    ident = [[1.0, 0, 0], [0, 1.0, 0], [0, 0, 1.0]]
    src = {}
    for k, z in enumerate((10.0, 12.0, 15.0, 20.0)):                 # the lowest ankle frame is the planted one
        src[str(k)] = {'thigh_l': ([10.0, 0.0, 90.0], ident), 'thigh_r': ([-10.0, 0.0, 90.0], ident),
                       'foot_l': ([6.0, 5.0, z], roll), 'foot_r': ([-6.0, -20.0, z], roll)}
    src_pose = {b: (p, ident) for b, (p, _) in src['0'].items()}
    tgt_pose = {'thigh_l': ([16.5, 0.0, 120.0], ident), 'thigh_r': ([-16.5, 0.0, 120.0], ident),
                'foot_l': ([8.0, 0.0, 10.0], ident), 'foot_r': ([-8.0, 0.0, 10.0], ident)}
    off, plan = mr.stance_offsets(src, roles, src_pose, tgt_pose, roles, 1.3)
    half = (33.0 * 12.0 / 20.0 - 1.3 * 12.0) / 2
    for chain, sign in (('LeftLeg', 1.0), ('RightLeg', -1.0)):
        world = mr.acclaim.mat_vec(roll, off[chain])                   # as the op turns it on a planted frame
        assert world == pytest.approx([sign * half, 0.0, 0.0], abs=1e-9)
        assert plan['planted'][chain]['frames'] == 1 and plan['planted'][chain]['vertical_cm_max'] < 1e-9
    # the retarget pose's frame would have tipped it: half x sin 25 deg off the level
    tipped = mr.acclaim.mat_vec(roll, [half, 0.0, 0.0])
    assert abs(tipped[2]) == pytest.approx(abs(half) * s_)


# --- the arm swing amount (#65) ----------------------------------------------------------------------------------
# Two arms hanging straight down from shoulders at (+-20, 0, 130); each hand 55 cm below its shoulder, each weapon bone
# (the grip) 10 cm below the hand.
SW_PARENTS = {'root': None, 'pelvis': 'root', 'spine_01': 'pelvis', 'spine_02': 'spine_01', 'spine_03': 'spine_02'}
SW_T = {'root': [0.0, 0.0, 0.0], 'pelvis': [0.0, 0.0, 100.0], 'spine_01': [0.0, 0.0, 10.0],
        'spine_02': [0.0, 0.0, 10.0], 'spine_03': [0.0, 0.0, 10.0]}
for _s, _x in (('l', 10.0), ('r', -10.0)):
    SW_PARENTS.update({'clavicle_' + _s: 'spine_03', 'upperarm_' + _s: 'clavicle_' + _s,
                       'lowerarm_' + _s: 'upperarm_' + _s, 'hand_' + _s: 'lowerarm_' + _s, 'weapon_' + _s: 'hand_' + _s})
    SW_T.update({'clavicle_' + _s: [_x, 0.0, 0.0], 'upperarm_' + _s: [_x, 0.0, 0.0],
                 'lowerarm_' + _s: [0.0, 0.0, -30.0], 'hand_' + _s: [0.0, 0.0, -25.0], 'weapon_' + _s: [0.0, 0.0, -10.0]})
SW_ORDER = list(SW_PARENTS)
SW_ROLES = {'pelvis': 'pelvis', 'spine': ['spine_01', 'spine_02', 'spine_03']}
SW_ROLES.update({'%s_%s' % (k, s): '%s_%s' % (k, s) for k in ('clavicle', 'upperarm', 'lowerarm', 'hand') for s in 'lr'})
SW_LEFT = ['clavicle_l', 'upperarm_l', 'lowerarm_l', 'hand_l']
SW_RIGHT = ['clavicle_r', 'upperarm_r', 'lowerarm_r', 'hand_r']
SW_ARM = SW_LEFT + SW_RIGHT
SWING = [40.0 * math.sin(2 * math.pi * f / 24) for f in range(24)]     # the upper arms, +-40 deg about X
_I3 = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
_rx = lambda d: ac.axis_rotation('x', d)      # noqa: E731
_ry = lambda d: ac.axis_rotation('y', d)      # noqa: E731
GRIP = {'a_local': [0.0, 0.0, 0.0], 'b_local': [0.0, 0.0, 0.0], 'radius_cm': 0.0, 'radius_max_cm': 0.0,
        'length_cm': 0.0, 'samples': 100}          # a weapon that is only its grip point


def _sw_pose(local_rot, trans=SW_T):
    return mr.pose_globals({b: (trans[b], local_rot.get(b, _I3)) for b in SW_ORDER}, SW_PARENTS, SW_ORDER)


def _sw_bake(carry, delta, chest=lambda f: _I3):
    """{frame: {bone: (pos, rot)}}: each arm bone at carry * delta(f, bone), the chest at chest(f)."""
    return {str(f): _sw_pose(dict({b: ac.mat_mul(carry.get(b, _I3), delta(f, b)) for b in SW_ARM},
                                  spine_03=chest(f))) for f in range(len(SWING))}


def _swing_upperarms(f, b):
    return _rx(SWING[f]) if b.startswith('upperarm') else _I3


def _close(a, b, tol=1e-9):
    return max(abs(x - y) for ra, rb in zip(a, b) for x, y in zip(ra, rb)) <= tol


def _capsule(name, bone, centre, axis_xyzw, radius, length):
    return {'name': name, 'owner': bone, 'type': 'capsule', 'role': 'body',
            'local': {'translation': centre, 'rotation_xyzw': axis_xyzw, 'radius_cm': radius, 'length_cm': length}}


ALONG_X = [0.0, math.sin(math.pi / 4), 0.0, math.cos(math.pi / 4)]     # the capsule's Z turned onto X
ALONG_Y = [-math.sin(math.pi / 4), 0.0, 0.0, math.cos(math.pi / 4)]    # the capsule's Z turned onto Y


def _profile(shapes=(), held=(('weapon_l', 'hand_l', GRIP),)):
    return {'colliders': {'margin_cm': 1.0, 'shapes': list(shapes)},
            'held_props': [dict({'bone': b, 'hand': h, 'verts': 500}, **({'capsule': c} if c else {}))
                           for b, h, c in held]}


def _wall(y, radius=20.0, bone='spine_03', centre=None):
    """A capsule along X in front of the left weapon's grip (20, 0, 65), forward distance y."""
    return _capsule('wall', bone, centre or [20.0, y, -65.0], ALONG_X, radius, 10.0)


def _swing(profile, source_travel=1000.0, ratio=1.0, override=None, frames=None, carry=None, window_s=0.0,
           parents=SW_PARENTS, source_accel=None, lift=None, carry_chest=None, retarget_chest=None):
    """arm_swing on the test bake; window_s 0 (the default here): each frame keeps its own push-out correction,
    which the tests check in closed form; the spread has its own tests. lift: the source hands' lift (no lift
    bound when None)."""
    frames = frames or _sw_bake({}, _swing_upperarms)
    carry = carry or {b: _I3 for b in SW_ARM}
    return mr.arm_swing(frames, parents, SW_ROLES, carry, profile, mr.swing_props(profile, SW_ROLES),
                        {'l': source_travel, 'r': source_travel}, ratio, override, window_s=window_s,
                        source_accel=source_accel, source_hand_lift=lift, carry_chest=carry_chest,
                        retarget_chest=retarget_chest)


def _largest(passes):
    return max(i / 100.0 for i in range(101) if passes(i / 100.0))


def _upper_angle(model, rec, f, side='l'):
    """The upper arm's swing about X at frame f on the written arm (degrees, from straight down)."""
    fr = model.frames_at(rec['alpha'], [str(f)], model.corr)[str(f)]
    hand = fr['hand_' + side][0]
    sh = fr['upperarm_' + side][0]
    return math.degrees(math.atan2(hand[1] - sh[1], sh[2] - hand[2]))


def test_alpha_one_is_the_bake_and_alpha_zero_the_carry_pose_each_arm_on_its_own():
    carry = {'clavicle_l': _rz(5), 'upperarm_l': _rx(20), 'lowerarm_l': _rx(40), 'hand_l': _ry(10),
             'upperarm_r': _rx(-15), 'lowerarm_r': _rx(30)}
    delta = lambda f, b: {'clavicle_l': _ry(3 * math.sin(f)), 'upperarm_l': ac.mat_mul(_rx(SWING[f]), _ry(7.0)),  # noqa: E731
                          'lowerarm_l': _rx(0.3 * SWING[f]), 'hand_l': _rz(10 * math.cos(f)),
                          'upperarm_r': _rx(-SWING[f]), 'lowerarm_r': _rx(0.5 * SWING[f])}.get(b, _I3)
    chest = lambda f: _rz(5 * math.sin(f))      # noqa: E731
    bake = _sw_bake(carry, delta, chest)
    model = mr.ArmSwing(bake, SW_PARENTS, SW_ROLES, dict({b: _I3 for b in SW_ARM}, **carry))
    full = model.frames_at(1.0)
    for k, fr in bake.items():
        for b, (p, r) in fr.items():
            assert full[k][b][0] == pytest.approx(p, abs=1e-9) and _close(full[k][b][1], r), (k, b)
    assert model.rotations(1.0) == {}                               # nothing to write
    rot = model.rotations({'l': 0.5, 'r': 1.0})
    assert set(rot) == set(SW_LEFT)                                 # an arm at 1 is not written
    held = model.frames_at({'l': 0.0, 'r': 1.0})
    for k in bake:
        want = _sw_pose(dict(carry, spine_03=chest(int(k)),
                             **{b: ac.mat_mul(carry.get(b, _I3), delta(int(k), b)) for b in SW_RIGHT}))
        for b in SW_ARM + ['weapon_l', 'weapon_r']:
            assert held[k][b][0] == pytest.approx(want[b][0], abs=1e-9) and _close(held[k][b][1], want[b][1]), (k, b)
        assert held[k]['spine_03'] == bake[k]['spine_03']            # only the arms move


def test_travel_grows_with_alpha_and_the_carry_alone_travels_nothing():
    model = mr.ArmSwing(_sw_bake({}, _swing_upperarms, lambda f: _rz(5 * math.sin(f))), SW_PARENTS, SW_ROLES,
                        {b: _I3 for b in SW_ARM})
    got = [mr.swing_travel(model.frames_at(a), SW_PARENTS, SW_ROLES, ['hand_l'])['hand_l']
           for a in (0.0, 0.25, 0.5, 0.75, 1.0)]
    assert got[0] == pytest.approx(0.0, abs=1e-9)
    assert all(a < b for a, b in zip(got, got[1:])), got
    # a +-40 deg arc of radius 55 cm, chest-relative: its chord, along the principal axis
    assert got[-1] == pytest.approx(110.0 * math.sin(math.radians(40.0)), abs=1e-6)


def _wall_limit_deg():
    """The swing angle at which the grip (65 cm from the shoulder) touches the wall's margin (radius 20 + 1 cm,
    axis 50 cm in front at grip height), by bisection."""
    lo, hi = 0.0, 40.0
    for _ in range(60):
        t = (lo + hi) / 2
        d = math.hypot(65 * math.sin(math.radians(t)) - 50, 65 - 65 * math.cos(math.radians(t))) - 20
        lo, hi = (t, hi) if d >= 1.0 else (lo, t)
    return lo


def test_a_swing_through_a_capsule_is_pushed_out_toward_its_carry_and_untouched_elsewhere():
    """The swing brings the grip forward onto a capsule 50 cm in front (radius 20). alpha stays 1 (clearance no
    longer lowers it); on each frame past the wall's limit the grip, a held prop's point, is turned back out on its
    carry's side of the wall (behind it: round 5, not the near way) within PUSH_MAX_DEG, the shoulder doing it;
    the rest of the swing is the bake's bit for bit. With the grip at the hand (no hand lever) the same."""
    limit = _wall_limit_deg()
    bake = _sw_bake({}, _swing_upperarms)
    rec, model = _swing(_profile([_wall(50.0)]), frames=bake)
    left = rec['arms']['l']
    assert rec['alpha'] == {'l': 1.0, 'r': 1.0} and left['bound_by'] == 'none' and left['travel_alpha'] == 1.0
    hit = [f for f, t in enumerate(SWING) if t > limit]
    assert hit and left['push']['corrected_frames'] == hit and left['push']['not_clearable_frames'] == []
    assert left['push']['joints']['upperarm']['turns'] > 0
    for f in hit:   # turned back toward the carry (the wall's carry side is behind it), within PUSH_MAX_DEG
        assert _upper_angle(model, rec, f) < SWING[f] and SWING[f] - _upper_angle(model, rec, f) <= mr.PUSH_MAX_DEG, f
    final = model.frames_at(rec['alpha'], None, model.corr)
    clear = mr.swing_clearance(final, SW_PARENTS, SW_ROLES, mr.swing_capsules(_profile([_wall(50.0)])),
                               mr.swing_props(_profile([_wall(50.0)]), SW_ROLES))
    for f, t in enumerate(SWING):
        if f in hit:
            assert clear[('weapon_l', 0, 'wall', str(f))] == pytest.approx(1.0, abs=mr.PUSH_TOL_CM + 1e-3), f
        else:
            assert final[str(f)] == bake[str(f)]                                          # bit for bit
    at_hand = dict(GRIP, a_local=[0.0, 0.0, 10.0], b_local=[0.0, 0.0, 10.0])               # the hand's own origin
    prof = _profile([_wall(50.0, centre=[20.0, 50.0 * 55.0 / 65.0, -55.0])], held=(('weapon_l', 'hand_l', at_hand),))
    rec, model = _swing(prof, frames=bake)
    for f in rec['arms']['l']['push']['corrected_frames']:
        c = mr.swing_clearance(model.frames_at(rec['alpha'], [str(f)], model.corr), SW_PARENTS, SW_ROLES,
                               mr.swing_capsules(prof), mr.swing_props(prof, SW_ROLES))[('weapon_l', 0, 'wall', str(f))]
        assert c == pytest.approx(1.0, abs=mr.PUSH_TOL_CM + 1e-3)                        # the least turn
    assert rec['arms']['l']['push']['joints']['hand']['max_deg'] == 0.0
    assert rec['arms']['l']['push']['joints']['upperarm']['max_deg'] > 0.0
    assert left['clearance']['passed'] and left['clearance']['full_swing_min']['cm'] < 1.0
    assert left['clearance']['min']['cm'] >= 1.0 - mr.PUSH_TOL_CM - 1e-6
    assert left['push']['min_over_allowance_cm'] >= -mr.PUSH_TOL_CM


def test_the_rule_returns_the_largest_alpha_the_hand_travel_budget_allows():
    """No capsule: the hand's chest-relative travel 110 sin(40 alpha) cm must stay within the source hand's 40 cm x
    the pelvis ratio 1.25 = 50 cm. Travel is the hand's (a hand compared with a hand), not the weapon's."""
    want = _largest(lambda a: 110 * math.sin(math.radians(40 * a)) <= 50.0)
    rec, _ = _swing(_profile(), source_travel=40.0, ratio=1.25)
    left = rec['arms']['l']
    assert left['alpha'] == want and left['bound_by'] == 'travel' and left['push']['frames_corrected'] == 0
    assert left['travel']['hand'] == 'hand_l' and left['travel']['budget_cm'] == pytest.approx(50.0)
    assert left['travel']['before_cm'] == pytest.approx(110 * math.sin(math.radians(40)), abs=1e-3)
    assert left['travel']['after_cm'] <= 50.0 and left['travel']['passed']


def test_a_blade_through_a_capsule_is_caught_where_its_grip_is_clear():
    """A 50 cm pole below the left grip: swinging forward, its lower end passes a capsule in front at hip height
    that the grip never comes within 40 cm of. Grip only: the full swing; the weapon's own capsule: less."""
    front = _capsule('front', 'spine_03', [20.0, 60.0, -90.0], ALONG_X, 10.0, 10.0)
    pole = {'a_local': [0.0, 0.0, 0.0], 'b_local': [0.0, 0.0, -50.0], 'radius_cm': 2.0, 'radius_max_cm': 3.0,
            'length_cm': 54.0, 'samples': 800}
    grip_only, _ = _swing(_profile([front]))
    assert grip_only['alpha']['l'] == 1.0 and grip_only['arms']['l']['clearance']['min']['cm'] > 30.0
    rec, _ = _swing(_profile([front], held=(('weapon_l', 'hand_l', pole),)))
    left = rec['arms']['l']
    assert left['push']['frames_corrected'] > 0 and left['clearance']['passed'] and rec['alpha']['l'] == 1.0
    worst = left['clearance']['full_swing_min']
    assert worst['against'] == 'front' and worst['sample'] > 0 and worst['cm'] < 1.0


def test_a_weapon_bone_with_nothing_skinned_is_not_a_weapon_and_each_arm_has_its_own_alpha():
    """The right hand holds a weapon (a held prop with a capsule); weapon_l is in the skeleton but holds nothing
    (not a held prop): the left arm has no weapon and (no forearm capsule here) no arm pieces either, so it keeps
    its whole swing, whatever is in front of weapon_l. A held prop with no fitted capsule is not used either."""
    right_wall = _capsule('wall_r', 'spine_03', [-20.0, 50.0, -65.0], ALONG_X, 20.0, 10.0)
    profile = _profile([_wall(50.0), right_wall], held=(('weapon_r', 'hand_r', GRIP),))
    assert [p['bone'] for p in mr.swing_props(profile, SW_ROLES)] == ['weapon_r']
    rec, _ = _swing(profile)
    assert rec['arms']['l'] == {'alpha': 1.0, 'bound_by': 'nothing to keep clear', 'weapons': [], 'pieces': []}
    assert rec['arms']['r']['push']['frames_corrected'] > 0
    # both armed: each arm against its own wall; moving the right wall leaves the left arm's push alone
    both = _profile([_wall(50.0), right_wall], held=(('weapon_l', 'hand_l', GRIP), ('weapon_r', 'hand_r', GRIP)))
    rec, m = _swing(both)
    far = _profile([_wall(50.0), dict(right_wall, local=dict(right_wall['local'], translation=[-20.0, 200.0, -65.0]))],
                   held=(('weapon_l', 'hand_l', GRIP), ('weapon_r', 'hand_r', GRIP)))
    rec_far, m_far = _swing(far)
    assert m_far.corr['l'] == m.corr['l'] and m.corr['l'] and m_far.corr['r'] == {}
    assert mr.swing_props(_profile(held=(('weapon_l', 'hand_l', None),)), SW_ROLES) == []


def test_a_weapon_into_the_other_arm_is_pushed_out_of_it():
    """The same capsule as the push-out test, but carried by the RIGHT clavicle (the right arm unmoved): the left
    weapon is pushed out of it on the same frames by the same turn."""
    on_right = _wall(50.0, bone='clavicle_r', centre=[30.0, 50.0, -65.0])
    alone, ma = _swing(_profile([_wall(50.0)]))
    rec, m = _swing(_profile([on_right]))
    assert rec['arms']['l']['push']['corrected_frames'] == alone['arms']['l']['push']['corrected_frames']
    for f in rec['arms']['l']['push']['corrected_frames']:
        assert _upper_angle(m, rec, f) == pytest.approx(_upper_angle(ma, alone, f), abs=1e-6)
    assert rec['alpha'] == {'l': 1.0, 'r': 1.0} and m.corr['r'] == {}


def test_an_override_wins_for_every_armed_arm_and_the_push_still_clears():
    rec, _ = _swing(_profile([_wall(50.0)]), override=0.9)
    assert rec['alpha'] == {'l': 0.9, 'r': 1.0}                     # the unarmed right arm keeps its swing
    left = rec['arms']['l']
    assert left['from_override'] and left['bound_by'] == 'override' and left['clearance']['passed']
    assert mr.carry_entry('/Game/Idle') == ('/Game/Idle', None)
    assert mr.carry_entry(None) == (None, None)
    assert mr.carry_entry({'clip': '/Game/Idle', 'arm_swing': 1.7, 'why': 'w'}) == ('/Game/Idle', 1.0)
    assert mr.carry_entry({'clip': '/Game/Idle', 'arm_swing': -0.2, 'why': 'w'}) == ('/Game/Idle', 0.0)
    for bad in ({'clip': '/Game/Idle', 'arm_swing': 0.5}, {'clip': '/Game/Idle', 'arm_swing': True, 'why': 'w'},
                {'clip': '/Game/Idle', 'swing': 0.5}, {'arm_swing': 0.5, 'why': 'w'}):
        with pytest.raises(ValueError):
            mr.carry_entry(bad)


def test_the_carry_is_the_allowance_where_it_already_clips_and_no_further_out():
    """The hero's own carry holds the weapon 5 cm inside a capsule beside it (a fitted capsule is generous) and the
    swing runs along it: a margin-only rule would push every frame out; against the carry's own depth nothing is
    corrected. A capsule in front that the carry is 4 cm inside: the forward swing, deeper, is pushed back to the
    carry's own depth there (not out to the margin), and the backward half is left alone."""
    side = _capsule('side', 'spine_03', [35.0, 0.0, -65.0], ALONG_Y, 20.0, 120.0)
    rec, model = _swing(_profile([side]))
    base = rec['arms']['l']['clearance']['baseline']
    assert base['below_margin'] == len(SWING) * mr.PROP_SAMPLES and base['min']['cm'] == pytest.approx(-5.0, abs=1e-6)
    assert rec['arms']['l']['push']['frames_corrected'] == 0 and model.corr['l'] == {}
    front = _capsule('front', 'spine_03', [20.0, 26.0, -65.0], ALONG_X, 30.0, 10.0)      # the carry 4 cm inside
    got, model = _swing(_profile([front]))
    push = got['arms']['l']['push']
    assert push['frames_corrected'] > 0 and all(f < 12 for f in push['corrected_frames'])
    clear = mr.swing_clearance(model.frames_at(got['alpha'], None, model.corr), SW_PARENTS, SW_ROLES,
                               mr.swing_capsules(_profile([front])), mr.swing_props(_profile([front]), SW_ROLES))
    for f in push['corrected_frames']:
        assert clear[('weapon_l', 0, 'front', str(f))] == pytest.approx(-4.0, abs=mr.PUSH_TOL_CM + 1e-3)
    assert push['not_clearable_frames'] == [] and got['arms']['l']['clearance']['passed']


def test_a_weapon_is_not_cleared_against_its_own_arm():
    forearm = _capsule('forearm', 'lowerarm_l', [0.0, 0.0, -15.0], [0.0, 0.0, 0.0, 1.0], 10.0, 30.0)
    rec, _ = _swing(_profile([forearm]))
    assert rec['alpha']['l'] == 1.0 and rec['arms']['l']['clearance']['min']['against'] == 'floor'


def test_swing_capsules_drop_the_shrunk_copy_and_place_as_the_dynamics_gate_does():
    import collider_autofit as af
    axis = ac._normalise([0.1, 0.2, 0.3, 0.93])                   # x, y, z, w
    big = _capsule('torso', 'spine_03', [3.0, 4.0, 5.0], axis, 12.0, 20.0)
    small = dict(_capsule('rest_torso', 'spine_03', [3.0, 4.0, 5.0], axis, 7.0, 20.0), role='rest')
    caps = mr.swing_capsules({'colliders': {'shapes': [small, big]}})
    assert [c[0] for c in caps] == ['torso']
    q = ac._normalise([0.9, 0.1, -0.3, 0.2])
    fr = {'0': {'spine_03': ([1.0, 2.0, 120.0], ac.matrix_from_quat(q)), 'weapon_l': ([30.0, 10.0, 110.0], _I3)}}
    prop = {'bone': 'weapon_l', 'side': 'l', 'a': [0.0, 0.0, 0.0], 'b': [0.0, 0.0, 0.0], 'radius': 0.0}
    got = mr.swing_clearance(fr, SW_PARENTS, SW_ROLES, caps, [prop])[('weapon_l', 0, 'torso', '0')]
    tm = [1.0, 2.0, 120.0, q[1], q[2], q[3], q[0]]
    assert got == pytest.approx(af.posed_distance([30.0, 10.0, 110.0], big, tm), abs=1e-9)


def test_the_dynamics_hand_colliders_are_not_retarget_obstacles():
    # collider_autofit fits a capsule on each hand for the secondary chains; the retarget keeps its own hand piece
    # (arm_parts) and never kept a weapon off the other hand, so those shapes (and a rest copy of one) stay out
    fore = _capsule('lowerarm_r', 'lowerarm_r', [0.0, 0.0, -15.0], [0.0, 0.0, 0.0, 1.0], 5.0, 30.0)
    hand = dict(_capsule('hand_r', 'hand_r', [0.0, 0.0, -3.0], [0.0, 0.0, 0.0, 1.0], 6.0, 7.0), role='hand')
    rest = dict(_capsule('rest_h_01_hand_r', 'hand_r', [0.0, 0.0, -3.0], [0.0, 0.0, 0.0, 1.0], 2.0, 7.0), role='rest')
    prof = {'roles': {'hand_r': 'hand_r', 'lowerarm_r': 'lowerarm_r'}, 'colliders': {'shapes': [fore, hand, rest]}}
    assert [c[0] for c in mr.swing_capsules(prof)] == ['lowerarm_r']
    assert [c[0] for c in mr.swing_capsules(dict(prof, roles={}))] == ['hand_r', 'lowerarm_r']   # the rule's own work


def test_weapon_against_weapon_is_the_closest_surface_distance_between_their_capsules():
    assert mr.seg_seg_dist([0, 0, 0], [10, 0, 0], [5, 3, -5], [5, 3, 5]) == pytest.approx(3.0)
    assert mr.seg_seg_dist([0, 0, 0], [10, 0, 0], [12, 0, 0], [20, 0, 0]) == pytest.approx(2.0)
    assert mr.seg_seg_dist([0, 0, 0], [10, 0, 0], [0, 4, 0], [10, 4, 0]) == pytest.approx(4.0)      # parallel
    fr = {'0': {'weapon_l': ([0.0, 0.0, 0.0], _I3), 'weapon_r': ([5.0, 3.0, 0.0], _I3)}}
    props = [{'bone': 'weapon_l', 'side': 'l', 'a': [0, 0, 0], 'b': [10, 0, 0], 'radius': 0.5},
             {'bone': 'weapon_r', 'side': 'r', 'a': [0, 0, -5], 'b': [0, 0, 5], 'radius': 1.0}]
    assert mr.weapon_gap(fr, props) == {'cm': 1.5, 'pair': ['weapon_l', 'weapon_r'], 'frame': 0}
    assert mr.weapon_gap(fr, props[:1]) is None


def test_the_weapon_extent_for_framing_is_each_stations_sphere():
    """The camera's points: each station's sphere bounds, so the tips reach past the axis ends by the end radius and
    a wide head bulges sideways where the haft does not."""
    q = ac.quat_from_matrix([list(r) for r in _rz(90)])
    props = [{'bone': 'weapon_r', 'side': 'r', 'a': [0.0, 0.0, 0.0], 'b': [40.0, 0.0, 0.0], 'radius': 3.0,
              'radii': [1.0, 1.0, 1.0, 1.0, 12.0]}]                      # the axis turns onto +Y, the head at its end
    got = mr.prop_end_points({'weapon_r': {'t': [1.0, 2.0, 3.0], 'q': q}}, props)
    assert len(got) == 5 * 6
    assert min(p[1] for p in got) == pytest.approx(1.0) and max(p[1] for p in got) == pytest.approx(54.0)
    assert max(p[2] for p in got) == pytest.approx(15.0)                       # the head's bulge
    assert max(p[2] for p in got[:24]) == pytest.approx(4.0)                    # along the haft: 1 cm


def test_a_thin_haft_passes_where_one_radius_failed_and_the_wide_head_still_collides():
    """#65: a 50 cm pole below the left grip, 2 cm thick with a 12 cm head at its end. A capsule just past the haft's
    middle at the end of the forward swing: the single radius (the head's, along the whole pole) fails it, the
    radius profile clears it. A capsule on the head's path still holds the swing back."""
    profile = {'a_local': [0.0, 0.0, 0.0], 'b_local': [0.0, 0.0, -50.0], 'radius_cm': 12.0, 'radius_max_cm': 12.0,
               'length_cm': 74.0, 'samples': 900, 'radii_cm': [2.0, 2.0, 2.0, 2.0, 12.0]}
    single = dict(profile, radii_cm=None)

    def cap(name, dist_from_shoulder):          # on the path of that pole point, 8 deg past the swing's end
        a = math.radians(48.0)
        return _capsule(name, 'spine_03', [20.0, dist_from_shoulder * math.sin(a), -dist_from_shoulder * math.cos(a)],
                        ALONG_X, 5.0, 10.0)
    haft = cap('haft_side', 90.0)               # the middle station: 25 cm down the pole, 90 cm from the shoulder
    head = cap('head_side', 115.0)              # the head station
    one, _ = _swing(_profile([haft], held=(('weapon_l', 'hand_l', single),)))
    assert one['arms']['l']['push']['frames_corrected'] > 0
    assert one['arms']['l']['clearance']['full_swing_min']['against'] == 'haft_side'
    rec, _ = _swing(_profile([haft], held=(('weapon_l', 'hand_l', profile),)))
    assert rec['arms']['l']['push']['frames_corrected'] == 0 and rec['arms']['l']['clearance']['min']['cm'] >= 1.0
    rec, _ = _swing(_profile([head], held=(('weapon_l', 'hand_l', profile),)))
    left = rec['arms']['l']
    assert left['push']['frames_corrected'] > 0 and left['clearance']['full_swing_min']['sample'] == 4   # the head
    assert rec['weapons']['weapon_l']['radii_cm'] == [2.0, 2.0, 2.0, 2.0, 12.0]


def _component_bake(src, src_pose, tgt_pose):
    """A target bake whose every bone turns exactly as the source's since the retarget poses (what the FK chains
    give, measured within 0.008 deg): R_t = (R_s R_s0^T) R_t0, placed by the target's own bone offsets."""
    out = {}
    for k, s in src.items():
        g = {}
        for b in SW_ORDER:
            r = ac.mat_mul(ac.mat_mul([list(x) for x in s[b][1]], ac.transpose([list(x) for x in src_pose[b][1]])),
                           [list(x) for x in tgt_pose[b][1]])
            p = SW_PARENTS[b]
            g[b] = (list(SW_T[b]) if p is None else
                    [g[p][0][i] + v for i, v in enumerate(ac.mat_vec(g[p][1], SW_T[b]))], r)
        out[k] = g
    return out


def test_the_motion_check_scales_each_arm_by_its_own_alpha_and_rejects_any_other_amount():
    """A source (its own bone lengths, its own neutral pose) and an armed body with another carry pose: the bake
    turns every target bone as the source's; each arm's swing scaled by its own alpha passes the banded arm rows,
    the same amounts swapped between the arms fail, and so does one amount for both."""
    src_t = {b: [0.8 * c for c in v] for b, v in SW_T.items()}
    neutral = {'upperarm_l': _rx(-10), 'lowerarm_l': _rx(15), 'clavicle_l': _rz(-4), 'upperarm_r': _rx(8)}
    motion = lambda f, b: {'clavicle_l': _ry(5 * math.sin(f)),                           # noqa: E731
                           'upperarm_l': ac.mat_mul(_rx(SWING[f]), _ry(10 * math.cos(f))),
                           'lowerarm_l': _rx(20 * math.sin(f) + 10), 'hand_l': _rz(15 * math.sin(f)),
                           'upperarm_r': ac.mat_mul(_rx(-SWING[f]), _rz(8 * math.sin(f))),
                           'lowerarm_r': _rx(15 * math.cos(f)), 'hand_r': _ry(12 * math.sin(f))}.get(b, _I3)
    chest = lambda f: _rz(6 * math.sin(f))       # noqa: E731
    src = {str(f): _sw_pose(dict({b: ac.mat_mul(neutral.get(b, _I3), motion(f, b)) for b in SW_ARM},
                                 spine_03=chest(f)), src_t) for f in range(len(SWING))}
    src_pose = _sw_pose(neutral, src_t)
    carry = {'clavicle_l': _rz(5), 'upperarm_l': _rx(25), 'lowerarm_l': _rx(50), 'hand_l': _ry(12),
             'upperarm_r': _rx(-20), 'lowerarm_r': _rx(35)}
    tgt_pose = _sw_pose(carry)
    bake = _component_bake(src, src_pose, tgt_pose)
    model = mr.ArmSwing(bake, SW_PARENTS, SW_ROLES, dict({b: _I3 for b in SW_ARM}, **carry))
    segs = tuple('%s->%s' % s for s in mr.SEGMENTS if s[0].startswith(('clavicle', 'upperarm', 'lowerarm')))
    check = lambda tgt, a: mr.motion_check(src, tgt, src_pose, tgt_pose, SW_ROLES, SW_ROLES, 0.01,  # noqa: E731
                                           reported=segs, arm_alpha=a,
                                           delta_roles=[r for r in mr.ARM_DELTA if not r.startswith('hand')])
    assert check(bake, 1.0)['passed']
    per_arm = {'l': 0.4, 'r': 0.7}
    r = check(model.frames_at(per_arm), per_arm)
    assert r['passed'], r['end_effectors']
    assert max(v['max_deg'] for v in r['end_effectors'].values()) < 1e-6
    r = check(model.frames_at(per_arm), {'l': 0.7, 'r': 0.4})       # swapped
    assert not r['end_effectors']['upperarm_l']['passed'] and not r['end_effectors']['upperarm_r']['passed']
    r = check(model.frames_at(per_arm), 0.4)                         # one amount for both: the right arm fails
    assert r['end_effectors']['upperarm_l']['passed'] and not r['end_effectors']['hand_r']['passed']


class _SwingOps:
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


def test_the_run_writes_only_the_reduced_arm_and_checks_the_written_bake_and_leaves_an_unarmed_body_alone():
    import mocap_retarget_run as run
    bake = _sw_bake({}, _swing_upperarms)
    arm_plan = {'carry_local_q': {b: [1.0, 0.0, 0.0, 0.0] for b in SW_ARM}}
    args = (SW_ROLES, SW_PARENTS)
    travel = {'l': 1e3, 'r': 1e3}
    wall = _profile([_wall(50.0)])
    props = mr.swing_props(wall, SW_ROLES)
    for plan, held, full in ((None, props, False), (arm_plan, props, True)):
        ops = _SwingOps(bake)                                        # no carry pose, the proven-OFF
        rec, model = run.arm_swing_write(ops, '/Game/X', 24, wall, *args, plan, held, travel, 1.0, None, full)
        assert ops.calls == [] and rec['applied'] is False and rec['alpha'] == {'l': 1.0, 'r': 1.0}
        assert model is None and run.arm_swing_check(rec, model, wall, *args, held, bake)['passed']
    ops = _SwingOps(bake)                                            # nothing held, no arm capsule: nothing to clear
    rec, model = run.arm_swing_write(ops, '/Game/X', 24, wall, *args, arm_plan, [], travel, 1.0, None)
    assert [c['MOCAP_RETARGET_ACTION'] for c in ops.calls] == ['sample'] and rec['applied'] is False
    assert run.arm_swing_check(rec, model, wall, *args, [], bake)['passed']
    ops = _SwingOps(bake)
    rec, model = run.arm_swing_write(ops, '/Game/X', 24, wall, *args, arm_plan, props, travel, 1.0, None)
    assert rec['applied'] and model.corr['l'] and rec['alpha'] == {'l': 1.0, 'r': 1.0}
    rot = [c for c in ops.calls if c['MOCAP_RETARGET_ACTION'] == 'set_rotations'][0]['ROTATIONS']
    assert set(rot) == set(SW_LEFT) and all(len(by) == 24 for by in rot.values())
    written = model.frames_at(rec['alpha'], None, model.corr)
    # the written keys are the plan's: an arm posed from them is the corrected arm
    again = mr.ArmSwing(bake, SW_PARENTS, SW_ROLES, {b: _I3 for b in SW_ARM})
    for f in ('0', '6'):
        for b in SW_LEFT:
            par = written[f][SW_PARENTS[b]][1]
            loc = ac.mat_mul(ac.transpose([list(x) for x in par]), [list(x) for x in written[f][b][1]])
            assert _close(loc, ac.matrix_from_quat(rot[b][int(f)]), 1e-9), (f, b)
    assert again.frames_at(1.0)['0'] == bake['0']
    assert run.arm_swing_check(rec, model, wall, *args, props, written)['passed']
    out = run.arm_swing_check(rec, model, wall, *args, props, bake)       # the write did not land
    assert not out['passed'] and out['problems']
    moved = {k: dict(fr, spine_03=(fr['spine_03'][0], _rz(-30.0))) if k == '3' else fr for k, fr in written.items()}
    assert not run.arm_swing_check(rec, model, wall, *args, props, moved)['passed']   # any key off the plan
    rec['readback_worst_deg'] = 0.5
    assert not run.arm_swing_check(rec, model, wall, *args, props, written)['passed']
    ops = _SwingOps(bake)                                            # at 1 and clear: sampled, nothing written
    rec, _ = run.arm_swing_write(ops, '/Game/X', 24, _profile(), *args, arm_plan, props, travel, 1.0, None)
    assert rec['alpha'] == {'l': 1.0, 'r': 1.0} and not rec['applied']
    assert [c['MOCAP_RETARGET_ACTION'] for c in ops.calls] == ['sample']


# --- the lift bound (round 4: "the left arm weapon is swung up too high"; round 5: "grux's left weapon seems to be
# going too high on the upswing") -----------------------------------------------------------------------------------
# The lift is an angle: a point's elevation seen from its shoulder (chest frame), its most above the carry's. The upper
# arm's +-40 deg swing about X raises every point of a rigid arm by 40 alpha deg, whatever the carry holds it at.
def _fwd_carry(phi):
    return dict({b: _I3 for b in SW_ARM}, upperarm_l=_rx(phi))


def _elev(fr, point, shoulder='upperarm_l'):
    """Elevation (deg) of a world point seen from the shoulder, the chest unturned (the tests' chest is upright)."""
    d = [point[i] - fr[shoulder][0][i] for i in range(3)]
    return math.degrees(math.asin(d[2] / math.sqrt(sum(c * c for c in d))))


def _far(fr, bone, local):
    return [fr[bone][0][i] + v for i, v in enumerate(ac.mat_vec(fr[bone][1], local))]


def test_a_hanging_source_hand_lifts_by_its_swing_angle_and_the_chest_tilt_is_left_out():
    """The source hand hanging, swung +-40 deg: its elevation from the shoulder rises 40 deg above its neutral
    (frame 0, straight down), with or without the chest pitching +-15 deg under it (alpha cannot change the chest)."""
    for chest in (lambda f: _I3, lambda f: _rx(15.0 * math.sin(2 * math.pi * f / 24))):
        got = mr.source_hand_lift(_sw_bake({}, _swing_upperarms, chest), SW_PARENTS, SW_ROLES, '0')
        assert got['l'] == pytest.approx(40.0, abs=1e-6) and got['r'] == pytest.approx(40.0, abs=1e-6)
    # a neutral frame at the top: the lift is above THAT elevation
    assert mr.source_hand_lift(_sw_bake({}, _swing_upperarms), SW_PARENTS, SW_ROLES, '6')['l'] == pytest.approx(0.0,
                                                                                                                abs=1e-9)


def test_the_lift_is_an_angle_so_a_forward_carry_or_a_longer_arm_raises_it_no_further():
    """Round 5: the cm bound scaled the source's rise by the pelvis ratio, so a longer-armed body (Grux: arm 1.67x,
    pelvis 1.30x) or a forward-held carry read the same raise as a bigger one. As an angle, a carry held 30 deg
    forward on an arm twice the source's swings the same +-40 deg: lift 40, inside 40 x (1 + tol), alpha 1 whatever
    the ratio."""
    long_t = dict(SW_T, **{b: [2.0 * v for v in SW_T[b]] for b in SW_T if b.startswith(('lowerarm', 'hand', 'weapon'))})
    carry = _fwd_carry(30.0)
    bake = {str(f): _sw_pose(dict({b: ac.mat_mul(carry.get(b, _I3), _swing_upperarms(f, b)) for b in SW_ARM}), long_t)
            for f in range(24)}
    for ratio in (1.0, 1.3):
        rec, model = _swing(_profile(), ratio=ratio, carry=carry, frames=bake, lift={'l': 40.0, 'r': 1e3})
        lift = rec['arms']['l']['lift']
        assert rec['alpha']['l'] == 1.0 and rec['arms']['l']['bound_by'] == 'none'
        assert lift['after_deg'] == pytest.approx(40.0, abs=1e-4) and lift['bound_deg'] == pytest.approx(44.0)
        assert lift['source_lift_deg'] == 40.0 and 'ratio' not in lift and lift['passed'] and lift['met']


def _elbow_bake(carry, up=40.0, lever=100.0):
    """The upper arm swinging +-40 and the elbow flexing forward on the forward swing (30 deg at its top), a prop held
    forward from the grip (`lever` cm) and `up` cm up (above the hand when up > 10: the grip hangs 10 below it): the
    elbow tilts the prop's far end far more than it lifts the hand."""
    def delta(f, b):
        if b.startswith('upperarm'):
            return _rx(SWING[f])
        if b.startswith('lowerarm'):
            return _rx(max(0.0, SWING[f]) * 0.75)
        return _I3
    prop = dict(GRIP, a_local=[0.0, 0.0, 0.0], b_local=[0.0, lever, up])
    return _sw_bake(carry, delta), prop


def _rises(model, prop, a, e):
    """(hand rise, far end rise) above the carry (deg, the tests' own measure) with the left arm at alpha a and its
    elbow and wrist at a x e."""
    saved = dict(model.distal)
    model.distal = dict(saved, l=e)
    fr = model.frames_at({'l': a})
    model.distal = saved
    c0 = model.frames_at(0.0)['0']
    hand = max(_elev(f, f['hand_l'][0]) for f in fr.values()) - _elev(c0, c0['hand_l'][0])
    head = (max(_elev(f, _far(f, 'weapon_l', prop['b_local'])) for f in fr.values())
            - _elev(c0, _far(c0, 'weapon_l', prop['b_local'])))
    return hand, head


def _b2_e(model, prop, a):
    """The tests' own B2 search: the largest e with far(e) <= max(hand(e), far(0)) x (1 + tol)."""
    far0 = _rises(model, prop, a, 0.0)[1]
    return _largest(lambda e: (lambda h: h[1] <= max(h[0], far0) * (1.0 + mr.SWING_LIFT_TOL) + 1e-9)(
        _rises(model, prop, a, e)))


def test_the_elbow_and_wrist_of_an_arm_holding_a_prop_up_add_no_lift_past_its_hand():
    """Round 5, Grux's walk: the elbow's flexion lifts a hanging hand a few deg but tilts a prop held up and forward
    by its whole length, which alpha (the whole arm) can only lower with the shoulder. The prop's far end sits above
    the hand at the carry, so the arm is gated: e is the largest step at which the far end lifts no more than
    max(the hand's lift, its own lift from the shoulder alone) x (1 + tol), at the travel alpha; the upper arm keeps
    alpha; the written keys play the elbow and wrist at alpha x e; the record keeps e, the gate, the rises and the
    elbow's and wrist's travel kept."""
    bake, prop = _elbow_bake({})
    profile = _profile(held=(('weapon_l', 'hand_l', prop),))
    rec, model = _swing(profile, frames=bake, lift={'l': 50.0, 'r': 1e3})
    hand1, head1 = _rises(model, prop, 1.0, 1.0)
    assert head1 > hand1 * (1.0 + mr.SWING_LIFT_TOL)                    # the elbow tilts the far end past the hand
    want = _b2_e(model, prop, 1.0)
    assert 0.0 < want < 1.0
    d = rec['arms']['l']['distal']
    assert d['gated'] and d['gated_by'] == ['weapon_l'] and d['e'] == want == d['e_ungated']
    assert d['carry_height_cm']['weapon_l'] > d['carry_height_cm']['hand']
    assert model.distal == {'l': want} and d['met'] and d['at_alpha'] == 1.0
    assert rec['distal'] == {'l': want} and rec['summary']['l']['distal_e'] == want
    assert d['before']['far_rise_deg']['weapon_l'] == pytest.approx(head1, abs=1e-4)
    assert d['far_rise_deg']['weapon_l'] == pytest.approx(_rises(model, prop, 1.0, want)[1], abs=1e-4)
    assert d['shoulder_only_far_rise_deg']['weapon_l'] == pytest.approx(_rises(model, prop, 1.0, 0.0)[1], abs=1e-4)
    # the elbow's travel kept: its swing scaled by e (its path is e of the full path), the wrist does not move here
    assert d['travel_kept']['elbow'] == pytest.approx(want, abs=1e-3) and d['travel_kept']['wrist'] == 1.0
    keys = model.rotations(rec['alpha'], model.corr)
    for f in (3, 6, 9):
        want_q = ac.quat_from_matrix(_rx(max(0.0, SWING[f]) * 0.75 * want))
        assert mr._norm(mr._rotvec_deg(mr._qmul(keys['lowerarm_l'][f], mr._qconj(want_q)))) < 1e-6
        assert mr._norm(mr._rotvec_deg(mr._qmul(keys['upperarm_l'][f], mr._qconj(
            ac.quat_from_matrix(_rx(SWING[f])))))) < 1e-6
    # the lift then runs with e: the hand and the far end both inside the source's 50 deg x (1 + tol), alpha 1
    lift = rec['arms']['l']['lift']
    assert rec['alpha']['l'] == 1.0 and lift['met'] and lift['passed'] and lift['points'] == ['hand', 'weapon_l']
    assert lift['after_deg'] == pytest.approx(max(_rises(model, prop, 1.0, want)), abs=1e-4)
    # a source that lifts less: the lift bound sets alpha on top of e (the largest step whose rises fit)
    rec2, model2 = _swing(profile, frames=bake, lift={'l': 40.0, 'r': 1e3})
    e2 = rec2['arms']['l']['distal']['e']
    a2 = _largest(lambda a: max(_rises(model2, prop, a, e2)) <= 40.0 * (1.0 + mr.SWING_LIFT_TOL) + 1e-9)
    assert rec2['alpha']['l'] == a2 and mr.SWING_LIFT_FLOOR < a2 < 1.0 and rec2['arms']['l']['bound_by'] == 'lift'
    # the full swing (the record's before) is the bake's, every joint at 1
    assert rec['arms']['l']['lift']['before_deg'] == pytest.approx(head1, abs=1e-4)


def test_an_arm_whose_prop_hangs_below_its_hand_keeps_its_elbow_and_records_the_would_be_share():
    """The same swing with the prop held forward and down (its far end below the hand at the carry: a hanging
    sword): not gated, e = 1 and the arm bit-identical to alpha alone; the e the bound would give it is recorded."""
    bake, prop = _elbow_bake({}, up=-30.0)
    profile = _profile(held=(('weapon_l', 'hand_l', prop),))
    rec, model = _swing(profile, frames=bake, lift={'l': 60.0, 'r': 1e3})
    d = rec['arms']['l']['distal']
    assert not d['gated'] and d['gated_by'] == [] and d['e'] == 1.0 and 'l' not in model.distal
    assert d['carry_height_cm']['weapon_l'] < d['carry_height_cm']['hand']
    assert d['e_ungated'] == _b2_e(model, prop, rec['arms']['l']['travel_alpha'])
    assert d['travel_kept'] == {'elbow': 1.0, 'wrist': 1.0}
    off, m_off = _swing(profile, frames=bake)                       # no lift bound: no distal stage at all
    assert model.frames_at(rec['alpha']) == m_off.frames_at(rec['alpha'])


def test_an_empty_arm_an_override_and_a_run_without_the_lift_keep_the_whole_arm_at_alpha():
    """e applies to an armed arm under the lift bound only: the empty right arm, a carry.json override and a run with
    no source lift keep the elbow and wrist at alpha (no distal record, the model's share empty)."""
    bake, prop = _elbow_bake({})
    profile = _profile(held=(('weapon_l', 'hand_l', prop),),
                       shapes=[_capsule('fore_r', 'lowerarm_r', [0.0, 0.0, -12.0], [0.0, 0.0, 0.0, 1.0], 3.0, 20.0)])
    rec, model = _swing(profile, frames=bake, lift={'l': 50.0, 'r': 50.0})
    assert rec['arms']['r']['distal'] is None and 'r' not in model.distal and rec['arms']['l']['distal']['e'] < 1.0
    for kw in ({'override': 0.9, 'lift': {'l': 50.0, 'r': 1e3}}, {'lift': None}):
        rec, model = _swing(profile, frames=bake, **kw)
        assert rec['arms']['l']['distal'] is None and model.distal == {} and rec['distal'] == {}


def test_the_lift_check_allows_what_the_push_out_added_on_top_of_the_alpha():
    """A forearm turned out of the thigh tilts a sword's tip up: the lift bound governs the swing amount, so the
    check allows the push-out's own addition (recorded per arm as push_deg), and nothing more."""
    carry = _fwd_carry(60.0)
    rec, model = _swing(_profile(), carry=carry, frames=_sw_bake(carry, _swing_upperarms), lift={'l': 5.0, 'r': 1e3})
    m = model.lift['l']
    assert m['push_deg'] == 0.0                 # nothing to clear: no push-out, nothing added
    full = mr.lift_check(model.frames_at(1.0), model.lift)['l']
    assert not full['passed']
    over = full['lift_deg'] - m['bound_deg']
    m['push_deg'] = over + 1e-3
    assert mr.lift_check(model.frames_at(1.0), model.lift)['l']['passed']
    m['push_deg'] = over - 1e-3
    assert not mr.lift_check(model.frames_at(1.0), model.lift)['l']['passed']


def test_a_hanging_carry_inside_the_lift_bound_is_bit_identical():
    """Both arms hanging and swinging as their source did: the lift is the source's, inside the bound, so the arm
    is what the travel bound alone made it, keys and all, whether travel reduces it or not."""
    bake = _sw_bake({}, _swing_upperarms)
    src = mr.source_hand_lift(bake, SW_PARENTS, SW_ROLES, '0')
    for travel, ratio in ((1e3, 1.0), (40.0, 1.25)):
        off, m_off = _swing(_profile(), source_travel=travel, ratio=ratio, frames=bake)
        on, m_on = _swing(_profile(), source_travel=travel, ratio=ratio, frames=bake, lift=src)
        assert on['alpha'] == off['alpha'] and m_on.corr == m_off.corr
        assert m_on.rotations(on['alpha'], m_on.corr) == m_off.rotations(off['alpha'], m_off.corr)
        assert m_on.frames_at(on['alpha'], None, m_on.corr) == m_off.frames_at(off['alpha'], None, m_off.corr)
        left = on['arms']['l']                  # the armed arm (the right holds nothing and has no pieces)
        assert left['lift_alpha'] == 1.0 and left['lift']['passed'] and left['lift']['met']
        assert left['bound_by'] == off['arms']['l']['bound_by'] and on['arms']['r'] == off['arms']['r']
        assert off['arms']['l']['lift'] is None and off['arms']['l']['lift_alpha'] is None


def test_an_overhead_source_gesture_stays_overhead():
    """The source raises its hanging arm to 150 deg and back; the body playing the same raise lifts its hand by the
    same 150 deg, inside its bound: alpha 1, the hand still goes overhead."""
    raise_ = [150.0 * math.sin(math.pi * f / 23) for f in range(24)]
    bake = {str(f): _sw_pose({'upperarm_l': _rx(raise_[f]), 'upperarm_r': _rx(-raise_[f])}) for f in range(24)}
    src = mr.source_hand_lift(bake, SW_PARENTS, SW_ROLES, '0')
    assert src['l'] == pytest.approx(max(raise_), abs=1e-6)
    rec, model = _swing(_profile(), ratio=1.2, frames=bake, lift=src)
    assert rec['alpha'] == {'l': 1.0, 'r': 1.0}
    assert rec['arms']['l']['bound_by'] == 'none' and rec['arms']['l']['lift']['passed']
    top = max(fr['hand_l'][0][2] - fr['upperarm_l'][0][2] for fr in model.frames_at(rec['alpha']).values())
    assert top == pytest.approx(-55.0 * math.cos(math.radians(max(raise_))), abs=1e-6) and top > 40.0


def test_the_lift_bound_stops_at_its_floor_and_records_the_arm_unmet():
    """Carry 60 deg forward against a source that barely lifts (5 deg): no alpha above the floor fits. The arm keeps
    the floor, not 0 (the animator rejected arms at 0 and 0.015 as completely stiff), the record says unmet, the lift
    still over the bound, and the run's check reports it under 'lift_unmet' without failing the arm."""
    import mocap_retarget_run as run
    carry = _fwd_carry(60.0)
    bake = _sw_bake(carry, _swing_upperarms)
    assert 40.0 * mr.SWING_LIFT_FLOOR > 5.0 * (1.0 + mr.SWING_LIFT_TOL)
    rec, model = _swing(_profile(), carry=carry, frames=bake, lift={'l': 5.0, 'r': 1e3})
    left = rec['arms']['l']
    assert rec['alpha']['l'] == mr.SWING_LIFT_FLOOR and left['lift_alpha'] == mr.SWING_LIFT_FLOOR
    assert left['bound_by'] == 'lift' and left['lift']['met'] is False and left['lift']['passed'] is False
    assert left['lift']['after_deg'] == pytest.approx(40.0 * mr.SWING_LIFT_FLOOR, abs=1e-4)
    # travel already below the floor, where the lift fits: travel's alpha, met (the floor bounds the lift bound only)
    low, _ = _swing(_profile(), source_travel=10.0, carry=carry, frames=bake, lift={'l': 5.0, 'r': 1e3})
    left = low['arms']['l']
    assert left['bound_by'] == 'travel' and low['alpha']['l'] == left['travel_alpha'] < mr.SWING_LIFT_FLOOR
    assert left['lift_alpha'] == mr.SWING_LIFT_FLOOR and left['lift']['met'] and left['lift']['passed']
    args = (SW_ROLES, SW_PARENTS)
    plan = {'carry_local_q': {b: ac.quat_from_matrix([list(r) for r in carry[b]]) for b in SW_ARM}}
    props = mr.swing_props(_profile(), SW_ROLES)
    for lift, ok in (({'l': 5.0, 'r': 1e3}, False), ({'l': 30.0, 'r': 1e3}, True)):
        ops = _SwingOps(bake)
        rec, model = run.arm_swing_write(ops, '/Game/X', 24, _profile(), *args, plan, props, {'l': 1e3, 'r': 1e3},
                                         1.0, None, False, 1.0 / 120.0, None, lift)
        assert rec['applied']
        written = model.frames_at(rec['alpha'], None, model.corr)
        out = run.arm_swing_check(rec, model, _profile(), *args, props, written)
        assert out['passed'], out['problems']
        assert out['after']['lift']['l']['passed'] is ok
        if not ok:   # left at the floor: reported as unmet, not failed (alpha goes no lower, the arm is not frozen)
            assert out['lift_unmet'] == ['l'] and not out['problems']
        else:   # the bake before the bound (the full swing) fails the same row
            assert out['lift_unmet'] == []
            full = run.arm_swing_check(rec, model, _profile(), *args, props, bake)
            assert not full['after']['lift']['l']['passed'] and any('above its carry' in p for p in full['problems'])
    # a carry.json override wins for the armed arm, over the lift as over the travel: its lift is reported, not failed
    rec, model = run.arm_swing_write(_SwingOps(bake), '/Game/X', 24, _profile(), *args, plan, props,
                                     {'l': 1e3, 'r': 1e3}, 1.0, 0.9, False, 1.0 / 120.0, None, {'l': 5.0, 'r': 1e3})
    out = run.arm_swing_check(rec, model, _profile(), *args, props, model.frames_at(rec['alpha'], None, model.corr))
    assert rec['alpha']['l'] == 0.9 and out['passed'] and out['after']['lift']['l']['passed'] is False


# --- the carry's attitude to gravity (round 4: the bake's chest tilted 32 deg off the carry clip's raised the axe) ---
def _height(fr, bone):
    return fr[bone][0][2] - fr['spine_03'][0][2]


def test_a_tilted_retarget_pose_chest_puts_the_forward_held_carry_hand_back_at_the_carry_clips_height():
    """The carry clip's chest upright, holding the left arm 30 deg forward (hand 55 cos 30 below the chest); the
    target retarget pose's chest pitched 30 deg, and the take plays a +-5 deg sway on it: without the turn the carry
    hand sits at 55 cos 60 below the chest; with it, back at the carry clip's height on average, the sway still moving
    it. The clavicle (the arm's first written bone) is turned, the turn is tilt only, and the right arm (hanging) is
    turned the same way back to hanging."""
    carry = _fwd_carry(30.0)
    pitch = lambda f: _rx(30.0 + 5.0 * math.sin(2 * math.pi * f / 24))     # noqa: E731
    bake = _sw_bake(carry, _swing_upperarms, pitch)
    prof = _profile(held=(('weapon_l', 'hand_l', GRIP), ('weapon_r', 'hand_r', GRIP)))
    off, m_off = _swing(prof, carry=carry, frames=bake)
    on, m_on = _swing(prof, carry=carry, frames=bake, carry_chest={'spine_03': _I3},
                      retarget_chest={'spine_03': _rx(30.0)})
    want = -55.0 * math.cos(math.radians(30.0))
    held_off = [_height(fr, 'hand_l') for fr in m_off.frames_at(0.0).values()]
    held_on = [_height(fr, 'hand_l') for fr in m_on.frames_at(0.0).values()]
    assert sum(held_off) / 24 == pytest.approx(-55.0 * math.cos(math.radians(60.0)), abs=0.5)
    assert sum(held_on) / 24 == pytest.approx(want, abs=0.2)
    assert max(held_on) - min(held_on) > 1.0                                # the sway is kept, not cancelled
    right = [_height(fr, 'hand_r') for fr in m_on.frames_at(0.0).values()]
    assert sum(right) / 24 == pytest.approx(-55.0, abs=0.2)                 # hanging again
    att = on['arms']['l']['attitude']
    assert att['deg'] == pytest.approx(30.0, abs=1e-9) and on['attitude']['l']['chest'] == 'spine_03'
    assert on['attitude_deg'] == {'l': att['deg'], 'r': att['deg']} and on['summary']['l']['attitude_deg'] == att['deg']
    q = att['q']
    assert abs(q[3]) < 1e-9 and abs(q[2]) < 1e-9                             # about chest X only: no heading
    rot = m_on.rotations(on['alpha'], m_on.corr)
    assert {'clavicle_l', 'clavicle_r'} <= set(rot)                         # written though alpha is 1
    full_on, full_off = m_on.frames_at(1.0), m_off.frames_at(1.0)
    for k in full_on:                                                       # only the clavicle carries the turn
        for b in ('upperarm_l', 'lowerarm_l', 'hand_l'):
            assert _close(mr._local_rot(full_on[k], b, SW_PARENTS), mr._local_rot(full_off[k], b, SW_PARENTS))
        assert not _close(mr._local_rot(full_on[k], 'clavicle_l', SW_PARENTS),
                          mr._local_rot(full_off[k], 'clavicle_l', SW_PARENTS), 1e-3)
    assert off['arms']['l']['attitude'] is None and off['attitude'] == {}
    # the run: the carry clip's chest read from the same clip and frame as the carry pose, composed down from the root
    import mocap_retarget_run as run
    ident = [1.0, 0.0, 0.0, 0.0]
    local = dict({b: ident for b in SW_PARENTS}, spine_02=ac.quat_from_matrix([list(r) for r in _rx(12.0)]))
    assert _close(mr.component_rot(local, SW_PARENTS, 'spine_03'), _rx(12.0))
    plan = {'carry_local_q': {b: ac.quat_from_matrix([list(r) for r in carry[b]]) for b in SW_ARM},
            'carry_chest_q': {'spine_03': ident},
            'retarget_chest_q': {'spine_03': ac.quat_from_matrix([list(r) for r in _rx(30.0)])}}
    props = mr.swing_props(prof, SW_ROLES)
    rec, model = run.arm_swing_write(_SwingOps(bake), '/Game/X', 24, prof, SW_ROLES, SW_PARENTS, plan, props,
                                     {'l': 1e3, 'r': 1e3}, 1.0, None)
    assert rec['applied'] and set(model.attitude) == {'l', 'r'} and rec['alpha'] == on['alpha']
    written = model.frames_at(rec['alpha'], None, model.corr)
    assert run.arm_swing_check(rec, model, prof, SW_ROLES, SW_PARENTS, props, written)['passed']


def test_equal_chests_and_a_pure_heading_difference_are_bit_identical():
    """The retarget pose's chest at the carry clip's attitude: no turn, everything as without one, whatever the take's
    chest does (here a 25 deg pitch). The same with the two chests differing only about world up (heading: the
    retarget pose facing 40 deg, the carry clip -15): the arm follows the body's facing, nothing is compensated."""
    prof = _profile(held=(('weapon_l', 'hand_l', GRIP), ('weapon_r', 'hand_r', GRIP)))
    carry = _fwd_carry(30.0)
    bake = _sw_bake(carry, _swing_upperarms, lambda f: _rx(25.0))
    for carry_chest, retarget_chest in ((_rx(10.0), _rx(10.0)), (_rz(-15.0), _rz(40.0))):
        off, m_off = _swing(prof, carry=carry, frames=bake, source_travel=40.0, ratio=1.25)
        on, m_on = _swing(prof, carry=carry, frames=bake, source_travel=40.0, ratio=1.25,
                          carry_chest={'spine_03': carry_chest}, retarget_chest={'spine_03': retarget_chest})
        assert m_on.attitude == {} and on['alpha'] == off['alpha'] and on['arms']['l']['attitude']['q'] is None
        assert m_on.frames_at(on['alpha'], None, m_on.corr) == m_off.frames_at(off['alpha'], None, m_off.corr)
        assert m_on.rotations(on['alpha'], m_on.corr) == m_off.rotations(off['alpha'], m_off.corr)


def test_a_take_whose_chest_leans_over_time_keeps_that_lean_in_the_arm():
    """The same character (retarget pose chest pitched 30 deg against an upright carry clip) on two takes: one
    steady, one whose performer leans a further 0 -> 40 deg over the take. The turn is the same constant on both (the
    take does not enter it), so on the leaning take the carry hand still follows the lean: frame by frame it is where
    the steady take's would be with the extra lean, not held level."""
    prof = _profile(held=(('weapon_l', 'hand_l', GRIP), ('weapon_r', 'hand_r', GRIP)))
    carry = _fwd_carry(30.0)
    lean = lambda f: 40.0 * f / 23.0                                          # noqa: E731
    chests = {'carry_chest': {'spine_03': _I3}, 'retarget_chest': {'spine_03': _rx(30.0)}}
    steady, m_s = _swing(prof, carry=carry, frames=_sw_bake(carry, _swing_upperarms, lambda f: _rx(30.0)), **chests)
    leaning, m_l = _swing(prof, carry=carry, frames=_sw_bake(carry, _swing_upperarms, lambda f: _rx(30.0 + lean(f))),
                          **chests)
    assert m_l.attitude == m_s.attitude and leaning['attitude_deg'] == steady['attitude_deg']
    held = m_l.frames_at(0.0)
    for f in (0, 12, 23):
        assert _height(held[str(f)], 'hand_l') == pytest.approx(-55.0 * math.cos(math.radians(30.0 + lean(f))),
                                                                 abs=1e-6)
    assert _height(held['23'], 'hand_l') - _height(held['0'], 'hand_l') > 20.0  # the lean moved the arm


def test_the_motion_check_takes_the_attitude_turn_back_out_and_still_bands_the_swing():
    """A bake whose left arm is turned 20 deg at the clavicle in the chest's frame: the arm rows fail as they are,
    pass with the turn named, and a swing of the wrong amount under the turn still fails."""
    src_t = {b: [0.8 * c for c in v] for b, v in SW_T.items()}
    motion = lambda f, b: _rx(SWING[f]) if b == 'upperarm_l' else _I3        # noqa: E731
    src = {str(f): _sw_pose({b: motion(f, b) for b in SW_ARM}, src_t) for f in range(len(SWING))}
    src_pose = _sw_pose({}, src_t)
    carry = {'upperarm_l': _rx(25), 'lowerarm_l': _rx(50)}
    tgt_pose = _sw_pose(carry)
    bake = _component_bake(src, src_pose, tgt_pose)
    model = mr.ArmSwing(bake, SW_PARENTS, SW_ROLES, dict({b: _I3 for b in SW_ARM}, **carry))
    p = ac.quat_from_matrix(ac.mat_mul(_ry(20.0), _rx(10.0)))
    model.set_attitude({'l': p})
    roles = [r for r in mr.ARM_DELTA if not r.startswith('hand')]
    segs = tuple('%s->%s' % s for s in mr.SEGMENTS if s[0].startswith(('clavicle', 'upperarm', 'lowerarm')))
    check = lambda tgt, a, att: mr.motion_check(src, tgt, src_pose, tgt_pose, SW_ROLES, SW_ROLES, 0.01,  # noqa: E731
                                                reported=segs, arm_alpha=a, delta_roles=roles, attitude=att)
    named = {'l': {'chest': 'spine_03', 'q': p}}
    assert not check(model.frames_at(1.0), 1.0, None)['passed']
    r = check(model.frames_at(0.6), 0.6, named)
    assert r['passed'] and max(v['max_deg'] for v in r['end_effectors'].values()) < 1e-6
    assert not check(model.frames_at(0.6), 0.9, named)['end_effectors']['upperarm_l']['passed']


def test_the_principal_axis_is_the_largest_variance_whatever_the_farthest_point():
    """A lone far point on X, the spread on Y: the range is along Y (18 cm), not the far point's 10 cm."""
    pts = [[10.0, 0.0, 0.0]] + [[0.0, 9.0, 0.0], [0.0, -9.0, 0.0]] * 50
    assert mr.principal_range(pts) == pytest.approx(18.0, abs=1e-9)
    tilted = [ac.mat_vec(ac.mat_mul(_rz(30), _rx(50)), p) for p in pts]
    assert mr.principal_range(tilted) == pytest.approx(18.0, abs=1e-9)
    assert mr.principal_range([[1.0, 2.0, 3.0]] * 4) == 0.0


def test_a_swing_through_a_half_turn_scales_smoothly_without_a_snap():
    """Baked upper-arm deltas of 179 then 181 deg (2 deg of motion): the short-way slerp would flip to -89.5 deg on
    the second frame at alpha 0.5. The delta track is sign-continuous, so alpha 0.5 moves 1 deg, and the written
    keys stay on one hemisphere."""
    angles = [175.0, 177.0, 179.0, 181.0, 183.0]
    frames = {str(f): _sw_pose({'upperarm_l': _rx(a)}) for f, a in enumerate(angles)}
    model = mr.ArmSwing(frames, SW_PARENTS, SW_ROLES, {b: _I3 for b in SW_ARM})
    half = model.frames_at(0.5)
    for f in range(1, len(angles)):
        a, b = half[str(f - 1)]['upperarm_l'][1], half[str(f)]['upperarm_l'][1]
        assert mr._rot_angle(ac.mat_mul(b, ac.transpose(a))) == pytest.approx(1.0, abs=1e-6)
    keys = model.rotations(0.5)['upperarm_l']
    assert all(sum(x * y for x, y in zip(keys[f - 1], keys[f])) > 0.99 for f in range(1, len(angles)))


def test_the_joint_with_the_least_turn_is_taken(monkeypatch):
    """The forearm bent forward, a 50 cm pole standing up from the grip, a capsule pushing its tip forward: each of
    hand, shoulder and elbow alone clears it with its own turn; with all three planned the least of those turns is
    taken, by that joint, and the others stay untouched."""
    bent = _sw_bake({}, lambda f, b: _rx(90.0) if b == 'lowerarm_l' else _I3)
    pole = dict(GRIP, a_local=[0.0, 0.0, 0.0], b_local=[0.0, 50.0, 0.0], radius_cm=1.0)
    tip = mr.prop_samples(bent['0']['weapon_l'][0], bent['0']['weapon_l'][1],
                          {'a': pole['a_local'], 'b': pole['b_local'], 'radius': 1.0})[-1]
    prof = _profile([_capsule('post', 'spine_03', [tip[0], tip[1] - 11.0, tip[2] - 130.0], ALONG_X, 10.0, 6.0)],
                    held=(('weapon_l', 'hand_l', pole),))
    names = [r.rstrip('_') for r in mr.PUSH_JOINT_ROLES]
    alone = {}
    for j in (0, 1, 2):
        monkeypatch.setattr(mr, 'PUSH_WEAPON_JOINTS', (j,))
        rec, _ = _swing(prof, frames=bent)
        assert rec['arms']['l']['clearance']['passed'], names[j]
        alone[j] = rec['arms']['l']['push']['joints'][names[j]]['max_deg']
    monkeypatch.setattr(mr, 'PUSH_WEAPON_JOINTS', (2, 0, 1))
    rec, _ = _swing(prof, frames=bent)
    joints = rec['arms']['l']['push']['joints']
    least = min(alone, key=alone.get)
    assert len(set(round(v, 3) for v in alone.values())) == 3               # three different answers to choose from
    assert joints[names[least]]['max_deg'] == pytest.approx(alone[least], abs=1e-6)
    assert all(joints[names[j]]['max_deg'] == 0.0 for j in alone if j != least)


def test_a_frame_no_turn_can_clear_is_recorded_not_looped_on():
    """A weapon below the floor with the arm hanging straight down (frame 0): the floor's normal runs along the
    whole arm, so neither the shoulder nor the elbow has a lever on it; the frame is recorded as not clearable and
    reported by the run's check, not failed, and the swing's other frames, which do give a lever, are lifted out."""
    low = dict(SW_T, pelvis=[0.0, 0.0, 30.0])                    # the grip at z = -5
    frames = {str(f): _sw_pose({'upperarm_l': _rx(SWING[f])}, low) for f in range(len(SWING))}
    rec, model = _swing(_profile(), frames=frames)
    push = rec['arms']['l']['push']
    assert 0 in push['not_clearable_frames'] and rec['feasible'] is False and push['residual_frames'] == []
    lifted = [f for f in push['corrected_frames'] if f not in push['not_clearable_frames']]
    assert lifted
    import mocap_retarget_run as run
    written = model.frames_at(rec['alpha'], None, model.corr)
    out = run.arm_swing_check(dict(rec, applied=True, readback_worst_deg=0.0), model, _profile(), SW_ROLES,
                              SW_PARENTS, mr.swing_props(_profile(), SW_ROLES), written)
    assert out['passed'] and 0 in out['not_clearable']['l']


def test_the_elbow_turns_where_the_shoulder_has_no_lever():
    """The forearm bent forward 90 deg on the bake (straight down in the carry): the grip sits inside a capsule on
    the line from the shoulder to the grip, so pushing it out along that line gives the shoulder no lever; the
    elbow, off that line, turns it out."""
    bent = _sw_bake({}, lambda f, b: _rx(90.0) if b == 'lowerarm_l' else _I3)
    fr = bent['0']
    s, p = fr['upperarm_l'][0], fr['hand_l'][0]          # the point: the hand's own origin (no hand lever either)
    q = [s[i] + 0.7 * (p[i] - s[i]) for i in range(3)]
    radius = 0.3 * math.dist(s, p) + 0.5
    on_line = _capsule('on_line', 'spine_03', [q[0], q[1], q[2] - 130.0], ALONG_X, radius, 2.0)
    at_hand = dict(GRIP, a_local=[0.0, 0.0, 10.0], b_local=[0.0, 0.0, 10.0])
    rec, model = _swing(_profile([on_line], held=(('weapon_l', 'hand_l', at_hand),)), frames=bent)
    push = rec['arms']['l']['push']
    assert push['frames_corrected'] == len(SWING) and push['joints']['lowerarm']['turns'] > 0
    assert push['not_clearable_frames'] == [] and rec['arms']['l']['clearance']['passed']
    assert push['joints']['lowerarm']['max_deg'] > push['joints']['upperarm']['max_deg']
    assert push['joints']['hand']['max_deg'] == 0.0


def test_a_held_prop_is_pushed_out_on_the_side_its_carry_holds_it_not_the_near_way():
    """Round 5, Charleston, Aurora: \"weapon should be pointed a bit more forward\". A capsule just behind the hanging
    grip (its carry, in front of the axis): on the back swing the grip passes into it and, on frames 13 and 23, out
    behind its axis. The near way would push it further back; it goes back out in front, on its carry's side, and
    the frames where it entered from the front are pushed forward as before."""
    behind = _capsule('behind', 'spine_03', [20.0, -8.0, -65.0], ALONG_X, 6.0, 10.0)
    bake = _sw_bake({}, _swing_upperarms)
    for f in (13, 23):                                          # behind the axis on the bake
        assert bake[str(f)]['weapon_l'][0][1] < -8.0
    rec, model = _swing(_profile([behind]), frames=bake)
    push = rec['arms']['l']['push']
    assert 13 in push['corrected_frames'] and 23 in push['corrected_frames'] and not push['not_clearable_frames']
    final = model.frames_at(rec['alpha'], None, model.corr)
    for f in push['corrected_frames']:
        y = final[str(f)]['weapon_l'][0][1]
        assert y > -8.0 + 6.0 + 1.0 - mr.PUSH_TOL_CM - 1e-3, (f, y)       # in front: its carry's side, clear


# --- every arm keeps clear of the body (#65, rounds 3-4) ---------------------------------------------------------
def test_the_spread_holds_each_correction_over_its_window_and_leaves_far_frames_alone():
    keys = [str(f) for f in range(40)]
    q = _qx(6.0)
    raw = {'20': [q, [1.0, 0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]]}
    out = mr.spread_corrections(raw, keys, 3)
    assert set(out) == {str(f) for f in range(14, 27)}                 # hold +-3, Hann +-3
    ang = lambda f: math.sqrt(sum(c * c for c in mr._q_rotvec(out[str(f)][0])))   # noqa: E731
    # the needing frame keeps all of it, its neighbours ease in and out
    assert ang(20) == pytest.approx(6.0) and ang(19) == pytest.approx(ang(21)) and ang(14) < ang(17) < ang(19) <= 6.0
    assert all(out[k][1] == [1.0, 0.0, 0.0, 0.0] and out[k][2] == [1.0, 0.0, 0.0, 0.0] for k in out)   # the rest had nothing
    assert mr.spread_corrections(raw, keys, 0) == raw


def test_an_arms_pieces_are_its_forearm_capsule_and_its_hand_to_the_middle_finger():
    forearm = _capsule('lowerarm_l', 'lowerarm_l', [0.0, 0.0, -12.5], [0.0, 0.0, 0.0, 1.0], 4.0, 25.0)
    parents = dict(SW_PARENTS, middle_01_l='hand_l')
    frames = {'0': dict(_sw_pose({}), middle_01_l=([20.0, 0.0, 65.0], _I3))}      # 10 cm below hand_l (20, 0, 75)
    parts = mr.arm_parts({'colliders': {'shapes': [forearm]}}, SW_ROLES, parents, frames)
    assert [(p['bone'], p['piece'], p['side']) for p in parts] == [('lowerarm_l', 'forearm', 'l'),
                                                                   ('hand_l', 'hand', 'l')]
    assert parts[0]['a'] == pytest.approx([0.0, 0.0, -25.0]) and parts[0]['b'] == pytest.approx([0.0, 0.0, 0.0])
    assert parts[1]['b'] == pytest.approx([0.0, 0.0, -10.0]) and parts[1]['radius'] == 4.0 == parts[0]['radius']
    assert mr.arm_parts({'colliders': {'shapes': []}}, SW_ROLES, parents, frames) == []   # nothing to size them by
    assert 'middle_01_l' in mr.swing_bones({'colliders': {'shapes': [forearm]}}, SW_ROLES, parents, [])


def _empty_arm_profile(extra=(), hip_radius=8.0):
    forearm = _capsule('lowerarm_l', 'lowerarm_l', [0.0, 0.0, -12.5], [0.0, 0.0, 0.0, 1.0], 4.0, 25.0)
    hip = _capsule('hip', 'spine_03', [10.0, 35.0, -50.0], ALONG_X, hip_radius, 10.0)   # in front of the left hand's path
    return _profile([forearm, hip] + list(extra), held=())


def test_an_empty_arm_swings_through_and_is_pushed_out_only_where_it_would_go_in():
    """No weapon: the left forearm and hand swing forward into a capsule in front at the swing's forward end. alpha
    stays 1; only those frames are turned out, the backward half is the bake's, and every frame clears."""
    rec, model = _swing(_empty_arm_profile())
    left = rec['arms']['l']
    assert rec['alpha']['l'] == 1.0 and left['weapons'] == [] and left['clearance']['passed']
    assert {p['piece'] for p in left['pieces']} == {'forearm', 'hand'}
    push = left['push']
    assert 6 in push['corrected_frames'] and all(f < 12 for f in push['corrected_frames'])
    assert left['clearance']['full_swing_min']['cm'] < 1.0 and left['clearance']['full_swing_min']['against'] == 'hip'
    rng = left['swing_range_deg']                      # it still swings: most of the full swing, none of it stiff
    assert rng['carry'] == pytest.approx(0.0, abs=1e-6) and 0.5 * rng['full_swing'] < rng['written'] < rng['full_swing']
    assert rng['full_swing'] == pytest.approx(80.0, abs=0.5)                       # +-40 deg


def test_the_spread_correction_never_leaves_a_frame_short():
    """With a spread window the correction reaches neighbouring frames, and every frame that needed one still
    clears (the recheck adds its own need where the spread fell short)."""
    rec, _ = _swing(_empty_arm_profile(hip_radius=12.0), window_s=3.0 / 120.0)
    alone, _ = _swing(_empty_arm_profile(hip_radius=12.0))
    push, own = rec['arms']['l']['push'], alone['arms']['l']['push']
    assert set(own['corrected_frames']) < set(push['corrected_frames'])
    assert push['not_clearable_frames'] == [] and push['residual_frames'] == []
    assert push['min_over_allowance_cm'] >= -mr.PUSH_TOL_CM and rec['arms']['l']['clearance']['passed']


def test_an_arms_own_pieces_are_not_kept_off_the_other_arm_but_a_weapon_is():
    """A capsule carried by the right clavicle on the left hand's path: the empty left arm ignores it (arms meeting
    are the performer's contacts); holding a weapon at the same grip, the weapon is pushed out of it."""
    on_right = _capsule('right_thing', 'clavicle_r', [20.0, 40.0, -55.0], ALONG_X, 8.0, 10.0)
    forearm = _capsule('lowerarm_l', 'lowerarm_l', [0.0, 0.0, -12.5], [0.0, 0.0, 0.0, 1.0], 4.0, 25.0)
    rec, model = _swing(_profile([forearm, on_right], held=()))
    assert model.corr['l'] == {} and all(k[2] != 'right_thing' for k in model.need)
    armed, model = _swing(_profile([forearm, on_right], held=(('weapon_l', 'hand_l', GRIP),)))
    assert model.corr['l'] and any(k[2] == 'right_thing' for k in model.need)


def _two_swings(f, b):
    """The upper arms swinging +-40 deg twice over 48 frames (a 24-frame period)."""
    return _rx(40.0 * math.sin(2 * math.pi * f / 24)) if b.startswith('upperarm') else _I3


def _bake_n(n, delta):
    return {str(f): _sw_pose({b: delta(f, b) for b in SW_ARM}) for f in range(n)}


def test_the_spread_window_is_half_the_arm_swing_and_the_jerk_row_is_reported():
    """Round 5 (the walk's sword jitter: a 0.1 s window left step-shaped corrections in the 4-6 Hz band): an arm with
    a usable swing period spreads over half of it (swing_half_period_s, the bake's hand), not the shortest rung a jerk
    band allows; the jerk against the source hand is still measured and reported for that window. An arm with no
    usable period (one swing only) takes the round-4 ladder: its rungs in order, the shortest inside the band."""
    carry = {b: _I3 for b in SW_ARM}
    frames = _bake_n(48, _two_swings)
    keys = sorted(frames, key=int)
    own = mr.piece_accel(frames, keys, 'hand_l', 'spine_03', 1.0 / 120.0)
    push = mr.arm_swing(frames, SW_PARENTS, SW_ROLES, carry, _empty_arm_profile(), [], {'l': 1e3, 'r': 1e3},
                        1.0, dt=1.0 / 120.0, source_accel={'l': own, 'r': own})[0]['arms']['l']['push']
    want = mr.swing_half_period_s(frames, keys, 'spine_03', 'hand_l', 1.0 / 120.0)
    assert want is not None and push['window_s'] == want and push['tried'][0]['window_s'] == want
    assert push['tried'][0]['jerk_over'] is not None
    one = _sw_bake({}, _swing_upperarms)
    k1 = sorted(one, key=int)
    assert mr.swing_half_period_s(one, k1, 'spine_03', 'hand_l', 1.0 / 120.0) is None
    own1 = mr.piece_accel(one, k1, 'hand_l', 'spine_03', 1.0 / 120.0)
    push = mr.arm_swing(one, SW_PARENTS, SW_ROLES, carry, _empty_arm_profile(), [], {'l': 1e3, 'r': 1e3},
                        1.0, dt=1.0 / 120.0, source_accel={'l': own1, 'r': own1})[0]['arms']['l']['push']
    rungs = [t['window_s'] for t in push['tried']]
    assert rungs == list(mr.PUSH_WINDOWS_S)[:len(rungs)] and push['window_s'] in rungs


def test_each_arm_records_the_run_s_weapon_jerk_row_on_the_arm_it_ships():
    """round 16: the stage's own jerk record per arm is the run's weapon_jerk row (an empty arm's hand against its
    source hand) on the final arm, so the own axis' comparison scores the bound the run gates"""
    carry = {b: _I3 for b in SW_ARM}
    frames = _bake_n(48, _two_swings)
    keys = sorted(frames, key=int)
    calm = [0.5 * a for a in mr.piece_accel(frames, keys, 'hand_l', 'spine_03', 1.0 / 120.0)]
    rec, model = mr.arm_swing(frames, SW_PARENTS, SW_ROLES, carry, _empty_arm_profile(), [], {'l': 1e3, 'r': 1e3},
                              1.0, dt=1.0 / 120.0, source_accel={'l': calm, 'r': calm})
    final = model.frames_at(rec['alpha'], None, model.corr)
    over, worst = mr.jerk_over(mr.piece_accel(final, keys, 'hand_l', 'spine_03', 1.0 / 120.0), calm, keys)
    got = rec['arms']['l']['jerk']
    assert got['of_band'] == worst['of_band'] and got['frames_over'] == len(over) and got['bones'] == ['hand_l']
    assert mr.arm_score(rec, 'l')['jerk_of_band'] == (round(worst['of_band'] - 1.0, 4) if over else 0.0)


def test_the_half_period_of_a_swing_is_the_take_over_its_mean_crossings():
    """Two full swings over 48 frames: the hand's counted crossings of its mean come 12 frames apart, the half period
    (the take's start is no crossing). No usable period (None, the caller falls back to the round-4 ladder): one swing (one counted
    crossing), a hand that does not move, a jitter under TRAVEL_MIN_CM about a still mean, no frames. Never longer
    than the ladder's longest window."""
    dt = 1.0 / 120.0
    two = _bake_n(48, _two_swings)
    got = mr.swing_half_period_s(two, sorted(two, key=int), 'spine_03', 'hand_l', dt)
    assert got == pytest.approx(12.0 * dt, abs=2.0 * dt)
    one = _sw_bake({}, _swing_upperarms)
    keys = sorted(one, key=int)
    assert mr.swing_half_period_s(one, keys, 'spine_03', 'hand_l', dt) is None
    still = _sw_bake({}, lambda f, b: _I3)
    assert mr.swing_half_period_s(still, keys, 'spine_03', 'hand_l', dt) is None
    noise = _bake_n(48, lambda f, b: _rx(3.0 * (-1) ** f) if b.startswith('upperarm') else _I3)   # +-2.9 cm
    assert mr.swing_half_period_s(noise, sorted(noise, key=int), 'spine_03', 'hand_l', dt) is None
    assert mr.swing_half_period_s(two, [], 'spine_03', 'hand_l', dt) is None
    slow = _bake_n(480, lambda f, b: _rx(40.0 * math.sin(2 * math.pi * f / 240)) if b.startswith('upperarm') else _I3)
    assert mr.swing_half_period_s(slow, sorted(slow, key=int), 'spine_03', 'hand_l', dt) == mr.PUSH_WINDOWS_S[-1]


def test_a_dip_never_trades_one_hit_for_a_worse_one(monkeypatch):
    """_dip_choice scans fixed probes between the floor and the arm's alpha (clearance need not improve monotonically
    as alpha falls). A probe is a candidate only when no obstacle is hit deeper than undipped; of those the largest
    that clears wins; where none clears, the same probes under the floor, the largest that clears (flagged below the
    floor: Grux's Charleston frame 119 clears at 0.5, nothing from 0.68 up); else the least deep above the floor when
    less deep than undipped; otherwise no dip (round 5: the floor was committed where nothing cleared and moved
    Grux's axe from his calf into his neck and head)."""
    def run(depth):
        monkeypatch.setattr(mr, '_probe_worst', lambda push, s, k, a: depth(round(a, 6)))
        return mr._dip_choice(None, 'l', '0', 0.8, 0.01, 0.68)
    # probes: 0.68, 0.71, 0.74, 0.77 (the floor and 1/4, 1/2, 3/4 of the way to 0.8); under it 0.51, 0.34, 0.17, 0
    clear = {0.71: {'calf': 0.0}, 0.74: {'calf': 0.0}}
    assert run(lambda a: clear.get(a, {'calf': 5.0})) == (0.74, 0.0, 5.0, False)       # the largest that clears
    less = {0.8: 5.0, 0.77: 4.0, 0.74: 2.0, 0.71: 3.0, 0.68: 9.0}
    assert run(lambda a: {'calf': less.get(a, 6.0)}) == (0.74, 2.0, 5.0, False)
    # out of the calf but into the head at every probe: the head is hit deeper than undipped, no dip
    assert run(lambda a: {'calf': 5.0} if a == 0.8 else {'calf': 0.0, 'head': 8.0})[0] is None
    # the head less deep than undipped and the calf cleared: that probe is taken
    assert run(lambda a: {'calf': 5.0, 'head': 3.0} if a == 0.8 else {'calf': 0.0, 'head': 2.0})[0] == 0.77
    assert run(lambda a: {'calf': 5.0})[0] is None                                       # equal is no better
    # nothing clears from the floor up, 0.51 and 0.34 do: the largest under the floor, flagged
    assert run(lambda a: {'calf': 0.0} if a <= 0.51 else {'calf': 5.0}) == (0.51, 0.0, 5.0, True)


def test_the_frames_exempt_as_not_clearable_still_report_their_worst_hit_and_obstacle():
    """The run's gate exempts a frame the push-out recorded as not clearable, every obstacle on it; the record and the
    log still give, per arm, the deepest point past its allowance on those frames and what it hit (round 5: a
    head hit there must never be silent)."""
    import mocap_retarget_run as run
    need = {('axe', 3, 'calf_l', '7'): 1.0, ('axe', 3, 'head', '7'): 1.0, ('axe', 3, 'head', '8'): 1.0,
            ('sword', 0, 'thigh_r', '7'): 1.0}
    got = {('axe', 3, 'calf_l', '7'): -4.0, ('axe', 3, 'head', '7'): -9.0, ('axe', 3, 'head', '8'): -30.0,
           ('sword', 0, 'thigh_r', '7'): -2.0}
    out = run.exempted_worst(got, need, {'axe': 'l', 'sword': 'r'}, {('l', '7'), ('r', '7')})
    assert out['l'] == {'frames': 1, 'depth_cm': 10.0, 'obstacle': 'head', 'piece': 'axe', 'frame': 7}
    assert out['r']['obstacle'] == 'thigh_r' and out['r']['depth_cm'] == 3.0      # frame 8 is not exempt: the gate's


def test_the_motion_check_judges_a_distal_share_against_the_steps_it_intends():
    """Round 5: Grux's walk failed its hand_l and lowerarm_l rows (32.8 and 22.6 deg) against the source because its
    distal share plays his elbow and wrist at alpha x 0.11 on purpose. The check scales the source's forearm and hand
    steps by alpha x e for that arm (its intended target) and says so in the row; the upper arm keeps alpha."""
    pose = _sw_pose({})
    bent = _sw_pose({'upperarm_l': _rx(20.0), 'lowerarm_l': _rx(30.0)})
    got = mr._scaled_arm_deltas(bent, pose, SW_ROLES, 1.0, {}, {'l': 0.5})
    ang = lambda m: mr._norm(mr._rotvec_deg(ac.quat_from_matrix(m)))          # noqa: E731
    assert ang(got['upperarm_l']) == pytest.approx(20.0, abs=1e-6)
    assert ang(got['lowerarm_l']) == pytest.approx(35.0, abs=1e-6)             # 20 + 30 x 0.5
    assert ang(mr._scaled_arm_deltas(bent, pose, SW_ROLES, 1.0, {})['lowerarm_l']) == pytest.approx(50.0, abs=1e-6)
    frames = {str(f): bent for f in range(3)}
    row = mr.motion_check(frames, frames, pose, pose, SW_ROLES, SW_ROLES, 5.0, distal={'l': 0.5})
    assert row['distal_share'] == {'l': 0.5}


def test_a_key_the_engine_stores_as_identity_is_planned_as_identity():
    """Round 5, the 07_01 walk's source fix: rwrist frame 129 planned [1, 0, 9e-05, 0] (0.0104 deg) came back as the
    identity and failed the 0.001 deg read-back band. engine_keys writes such a key as the identity (sign kept);
    anything at or past the engine's tolerance is untouched."""
    plan = {'rwrist': {129: [1.0, 0.0, 9e-05, 0.0], 130: [0.99977, 0.0, 0.02161, 0.0], 7: [-1.0, 5e-05, 0.0, 0.0]},
            'rhand': {129: [0.99999999, 0.0, 0.0, mr.ENGINE_IDENTITY_TOL]}}
    got = mr.engine_keys(plan)
    assert got['rwrist'][129] == [1.0, 0.0, 0.0, 0.0] and got['rwrist'][7] == [-1.0, 0.0, 0.0, 0.0]
    assert got['rwrist'][130] == plan['rwrist'][130] and got['rhand'][129] == plan['rhand'][129]
    assert plan['rwrist'][129] == [1.0, 0.0, 9e-05, 0.0]                          # the input is not changed


def test_the_dip_holds_every_need_eases_in_and_out_and_never_rises_above_the_base():
    keys = [str(f) for f in range(60)]
    base = {k: 0.8 for k in keys}
    needs = {'30': 0.3, '31': 0.4}
    env = mr.swing_dip(base, needs, keys, 6)
    assert env['30'] <= 0.3 + 1e-12 and env['31'] <= 0.4 + 1e-12
    assert all(env[k] <= base[k] + 1e-12 for k in keys)
    assert env['0'] == pytest.approx(0.8) and env['59'] == pytest.approx(0.8)      # far frames untouched
    lowered = [int(k) for k in keys if env[k] < 0.8 - 1e-9]
    assert lowered == list(range(min(lowered), max(lowered) + 1)) and 18 <= min(lowered) and max(lowered) <= 43
    # no step: neighbouring frames differ by a fraction of the dip, the ease-in and -out flat at their ends
    steps = [abs(env[keys[i + 1]] - env[keys[i]]) for i in range(59)]
    assert max(steps) < 0.5 * (0.8 - 0.3) / 2.0
    assert mr.swing_dip(base, needs, keys, 0) == {k: needs.get(k, 0.8) for k in keys}


def test_a_frame_no_turn_clears_dips_the_swing_smoothly_until_it_clears(monkeypatch):
    """#80: the wall in the swing's path at its top, with the push-out allowed only 3 deg of turn: the frames near
    the top cannot be cleared by a turn. The arm's alpha dips there, as little as clears them (bisected on the step
    grid), eased over its spread window; every frame ends within its allowance, the dip is recorded and the arm is
    bound by it."""
    monkeypatch.setattr(mr, 'PUSH_MAX_DEG', 3.0)
    bake = _sw_bake({}, _swing_upperarms)
    rec, model = _swing(_profile([_wall(50.0)]), frames=bake, window_s=None)
    left = rec['arms']['l']
    dip = left['dip']
    assert dip and dip['frames'] and dip['min_alpha'] < 1.0
    a = mr.arm_alphas(rec['alpha'])['l']
    assert isinstance(a, dict) and min(a.values()) == pytest.approx(dip['min_alpha'], abs=1e-4)
    assert left['push']['not_clearable_frames'] == [] and left['push']['residual_frames'] == []
    assert left['clearance']['passed'] and left['bound_by'] == 'dip'
    steps = [abs(mr.alpha_at(a, str(f + 1)) - mr.alpha_at(a, str(f))) for f in range(23)]
    assert max(steps) < 1.0 - dip['min_alpha']                    # eased, not a step to the dip


def test_the_motion_check_follows_an_envelope_frame_by_frame():
    src = _sw_bake({}, _swing_upperarms)
    pose = _sw_pose({})
    model = mr.ArmSwing(src, SW_PARENTS, SW_ROLES, {b: _I3 for b in SW_ARM})
    env = {str(f): 1.0 - 0.5 * math.sin(math.pi * f / 23) for f in range(len(SWING))}
    tgt = model.frames_at({'l': env})
    check = lambda a: mr.motion_check(src, tgt, pose, pose, SW_ROLES, SW_ROLES, 0.01, arm_alpha=a,  # noqa: E731
                                      reported=tuple('%s->%s' % s for s in mr.SEGMENTS),
                                      delta_roles=[r for r in mr.ARM_DELTA if not r.startswith('hand')])
    assert check({'l': env, 'r': 1.0})['passed']
    assert not check({'l': 0.75, 'r': 1.0})['passed']                   # one amount for the clip: off the envelope
    assert set(model.rotations({'l': env})) == set(SW_LEFT)


def test_the_motion_check_reports_the_pushed_out_frames_and_bands_the_rest():
    """The push-out turns the arm off the source on its corrected frames by design: there the arm rows are
    reported (corrected_max_deg), not banded; a correction on a frame not listed fails the band."""
    src = _sw_bake({}, _swing_upperarms)
    pose = _sw_pose({})
    rec, model = _swing(_profile([_wall(50.0)]), frames=src)
    tgt = model.frames_at(rec['alpha'], None, model.corr)
    fixed = rec['arms']['l']['push']['corrected_frames']
    check = lambda c: mr.motion_check(src, tgt, pose, pose, SW_ROLES, SW_ROLES, 0.01, corrected=c,  # noqa: E731
                                      reported=tuple('%s->%s' % s for s in mr.SEGMENTS),
                                      delta_roles=[r for r in mr.ARM_DELTA if not r.startswith('hand')])
    ok = check({'l': fixed})
    assert ok['passed'] and ok['end_effectors']['upperarm_l']['corrected_max_deg'] > 1.0
    assert ok['end_effectors']['upperarm_l']['max_deg'] < 1e-6
    assert not check({'l': fixed[1:]})['passed'] and not check(None)['passed']


# --- the source arms' reversal fix and the weapon jerk row (#65, round 3) ----------------------------------------
# CMU 07_01's rhand local track, frames 234-253 (the take's own keys, [w, x, y, z]): the round-2 weapon twitch. It
# turns 16 deg in one frame and 15 deg straight back two frames later (frames 243-245).
WALK_RHAND = [[0.937351, 0.201901, 0.059784, 0.277553], [0.937804, 0.210901, 0.060504, 0.269040],
              [0.936441, 0.234441, 0.063384, 0.253176], [0.935085, 0.215207, 0.063160, 0.274433],
              [0.938016, 0.214977, 0.060732, 0.264994], [0.940936, 0.223192, 0.058763, 0.247733],
              [0.942585, 0.229662, 0.057397, 0.235571], [0.943784, 0.225378, 0.056168, 0.235206],
              [0.941597, 0.221124, 0.058062, 0.247240], [0.937930, 0.107571, 0.037569, 0.327574],
              [0.928377, 0.058991, 0.023269, 0.366191], [0.949054, 0.145958, 0.042451, 0.276027],
              [0.953958, 0.183614, 0.044827, 0.232896], [0.949299, 0.207690, 0.050440, 0.230549],
              [0.946348, 0.228767, 0.053628, 0.221845], [0.946953, 0.230163, 0.052972, 0.217942],
              [0.947750, 0.218537, 0.052218, 0.226461], [0.948515, 0.201287, 0.050765, 0.239220],
              [0.950532, 0.192540, 0.048392, 0.238904], [0.951579, 0.191372, 0.047431, 0.235849]]
DT = 1.0 / 120.0


def _qx(deg):
    return ac.quat_from_matrix([list(r) for r in _rx(deg)])


def test_the_walks_hand_twitch_is_a_reversal_at_speed_and_the_fix_removes_it():
    before = mr.reversals(ac._sign_continuous(WALK_RHAND), DT)
    assert max(s for _, s, _ in before) > 800.0 and 10 in [k for k, _, _ in before]     # out and back at 886 deg/s
    fixed, moved, passes, left = mr.despike_track(WALK_RHAND, DT)
    assert left == [] and mr.reversals(fixed, DT) == []
    assert 0 not in moved and len(WALK_RHAND) - 1 not in moved                           # the ends stay
    assert max(moved, key=moved.get) == 10 and 15.0 < moved[10] < 25.0                     # the excursion
    assert all(k in range(1, 14) for k in moved)                                         # nothing past it moves
    # the twitch's angular acceleration drops several times
    assert max(mr._world_accel(fixed, DT)) * 3 < max(mr._world_accel(ac._sign_continuous(WALK_RHAND), DT))


def test_a_fast_monotone_turn_and_a_turn_through_rest_are_never_moved():
    fast = [_qx(12.5 * k) for k in range(40)]                         # 1500 deg/s, one way
    rest = [_qx(30.0 * math.sin(2 * math.pi * 2.0 * k * DT)) for k in range(120)]   # 2 Hz, +-30 deg
    for track in (fast, rest):
        fixed, moved, passes, left = mr.despike_track(track, DT)
        assert moved == {} and passes == 0 and left == []
    spiked = [list(q) for q in rest]
    spiked[30] = _qx(30.0 * math.sin(2 * math.pi * 2.0 * 30 * DT) + 6.0)              # one frame 6 deg off
    fixed, moved, _, left = mr.despike_track(spiked, DT)
    assert left == [] and 30 in moved and all(abs(k - 30) <= 3 for k in moved)
    assert mr._rot_angle(ac.mat_mul(ac.matrix_from_quat(fixed[30]),
                                    ac.transpose(ac.matrix_from_quat(rest[30])))) < 1.5


def _arm_frames(hand_q, chest_q=lambda k: [1.0, 0.0, 0.0, 0.0], bones=('chest', 'hand'), weapon=None):
    """{frame: {bone: (pos, rot)}}: a chest at the origin and a hand below it at local rotation hand_q[k] (a weapon
    riding the hand at weapon[k] in the hand's frame, when given)."""
    out = {}
    for k, q in enumerate(hand_q):
        c = ac.matrix_from_quat(chest_q(k))
        h = ac.mat_mul(c, ac.matrix_from_quat(q))
        fr = {bones[0]: ([0.0, 0.0, 100.0], c), bones[1]: ([0.0, 0.0, 70.0], h)}
        if weapon is not None:
            fr['weapon_r'] = ([0.0, 0.0, 60.0], ac.mat_mul(h, ac.matrix_from_quat(weapon[k])))
        out[str(k)] = fr
    return out


def test_the_source_fix_plans_only_the_moved_local_keys_of_each_bone():
    chest = lambda k: _qx(20.0 * math.sin(k / 3.0))                  # noqa: E731  the parent moves, smoothly
    frames = _arm_frames(WALK_RHAND, chest)
    plan, rec = mr.source_despike(frames, {'chest': None, 'hand': 'chest'}, ['chest', 'hand'], DT)
    assert set(plan) == {'hand'} and rec['chest']['frames'] == 0     # the chest's own track has no reversal
    fixed, moved, _, _ = mr.despike_track(WALK_RHAND, DT)
    assert sorted(plan['hand']) == sorted(moved) and rec['hand']['worst_frame'] == 10
    for k, q in plan['hand'].items():
        assert abs(sum(a * b for a, b in zip(q, fixed[k]))) == pytest.approx(1.0, abs=1e-9)


def test_the_run_fixes_the_source_before_the_retarget_and_fails_a_fix_that_did_not_land():
    import mocap_retarget_run as run
    parents = {'chest': None, 'hand': 'chest'}
    raw = _arm_frames(WALK_RHAND)
    plan, _ = mr.source_arm_smooth(raw, parents, ['hand'], DT, mr.source_despike(raw, parents, ['hand'], DT)[0])
    planned = _arm_frames([plan['hand'].get(k, q) for k, q in enumerate(WALK_RHAND)])
    ops = _SwingOps(planned)                                         # the write landed: the re-sample is the plan
    rec, samples = run.source_arm_fix(ops, '/Game/Take', raw, parents, ['hand'], len(WALK_RHAND), DT)
    assert rec['passed'] and rec['applied'] and samples is not raw and rec['landed_worst']['deg'] < 1e-6
    write = [c for c in ops.calls if c['MOCAP_RETARGET_ACTION'] == 'set_rotations'][0]
    assert write['SEQUENCE'] == '/Game/Take' and write['ROTATIONS'] == plan
    assert 10 in write['ROTATIONS']['hand'] and rec['smooth']['bones']['hand']['cutoff_hz'] > 0  # despike + smooth
    rec, _ = run.source_arm_fix(_SwingOps(raw), '/Game/Take', raw, parents, ['hand'], len(WALK_RHAND), DT)
    assert not rec['passed'] and 'did not land' in rec['problems'][0]  # the re-sample still has the twitch
    assert rec['landed_worst']['frame'] == 10
    clean = _arm_frames([_swing_x(k, amp=25.0, hz=1.0) for k in range(120)])
    rec, samples = run.source_arm_fix(_SwingOps(clean), '/Game/Take', clean, parents, ['hand'], 120, DT)
    assert rec['passed'] and not rec['applied'] and samples is clean   # a clean take: nothing written


# --- the source arms' step-and-hold fix (#77) ---------------------------------------------------------------------
# CMU 07_01's lhand local track, frames 24-45 (the take's own keys, [w, x, y, z]): the round-3 left-hand weapon
# twitch. It jumps 9.9 deg out in one frame (30 -> 31), holds, crosses its path, holds, and jumps 14.2 deg back onto
# it (38 -> 39); the reversal fix leaves it in.
WALK_LHAND = [[0.974899, -0.091359, -0.018944, 0.202153], [0.977207, -0.083692, -0.016648, 0.194384],
              [0.979143, -0.074438, -0.014331, 0.188503], [0.981073, -0.064739, -0.012016, 0.182097],
              [0.980532, -0.065259, -0.012299, 0.184790], [0.977856, -0.073625, -0.014708, 0.195346],
              [0.978280, -0.070257, -0.013970, 0.194517], [0.988859, 0.000680, 0.000102, 0.148854],
              [0.989244, 0.033060, 0.004759, 0.142413], [0.986560, 0.001254, 0.000208, 0.163397],
              [0.976343, -0.077206, -0.015922, 0.201348], [0.956006, -0.125673, -0.034547, 0.262803],
              [0.932667, -0.117065, -0.042495, 0.338560], [0.934282, -0.146697, -0.050406, 0.321025],
              [0.944986, -0.142799, -0.043972, 0.290991], [0.977885, -0.087049, -0.016862, 0.189418],
              [0.977574, -0.094806, -0.018152, 0.187167], [0.978403, -0.099713, -0.018358, 0.180134],
              [0.979570, -0.103145, -0.018078, 0.171690], [0.979898, -0.105611, -0.018136, 0.168276],
              [0.980452, -0.102463, -0.017459, 0.167063], [0.981528, -0.095252, -0.016027, 0.165146]]


def _max_step(track):
    return max(mr._norm(s) for s in mr._steps(track))


def _angle(a, b):
    return mr._norm(mr._rotvec_deg(mr._qmul(b, mr._qconj(a))))


def test_the_walks_left_hand_is_a_step_and_hold_the_reversal_fix_leaves_and_the_bridge_removes():
    desp = mr.despike_track(WALK_LHAND, DT)[0]
    assert _max_step(desp[6:16]) > 14.0                                  # the reversal fix leaves the jumps in
    fixed, spans, lone = mr.unhold_track(desp, DT)
    assert spans == [(6, 15)]                                            # frames 30 .. 39: keys 31 .. 38 bridged
    assert all(fixed[k] == desp[k] for k in range(len(desp)) if not 6 < k < 15)
    assert _max_step(fixed) < 2.0 and _max_step(fixed[6:16]) < 1.0      # 14.2 deg -> under the take's own steps
    assert mr.holds(fixed, DT)[0] == [] and mr.reversals(fixed, DT) == []


def _swing_x(k, amp=25.0, hz=1.5):
    return _qx(amp * math.sin(2 * math.pi * hz * k * DT))


def test_a_synthetic_step_and_hold_is_bridged_back_onto_the_motion():
    """A 1.5 Hz +-25 deg swing (up to 2 deg a frame) whose keys 40-47 are held off it, first on one side, then on
    the other (the walk's shape): the span is found during the motion and its keys come back within 0.25 deg of the
    swing; every other key is returned bit for bit."""
    true = [_swing_x(k) for k in range(120)]
    side_a, side_b = mr._q_from_rotvec_deg([0.0, 8.0, 4.0]), mr._q_from_rotvec_deg([0.0, -9.0, -6.0])
    faulty = [list(q) for q in true]
    for k in range(40, 48):
        faulty[k] = mr._qmul(side_a, true[40]) if k < 43 else mr._qmul(side_b, true[43])
    assert mr.reversals(faulty, DT) == []                                 # nothing the reversal fix would move
    fixed, spans, lone = mr.unhold_track(faulty, DT)
    assert spans == [(39, 48)] and lone == []
    assert max(_angle(fixed[k], true[k]) for k in range(40, 48)) < 0.25
    assert all(fixed[k] == faulty[k] for k in range(120) if not 39 < k < 48)
    plan, rec = mr.source_despike(_arm_frames(faulty), {'chest': None, 'hand': 'chest'}, ['hand'], DT)
    assert sorted(plan['hand']) == list(range(40, 48)) and rec['hand']['holds'] == [(39, 48)]


def test_a_fast_swing_and_a_hand_coming_to_rest_are_left_bit_identical():
    fast = [_swing_x(k, amp=60.0, hz=3.0) for k in range(120)]           # up to 9.4 deg a frame, out and back
    angle = []
    for k in range(120):                                                 # 8 deg a frame, then stopping in 2 frames
        speed = 8.0 if k < 30 else (4.0 if k == 30 else (1.0 if k == 31 else 0.0))
        angle.append((angle[-1] if angle else 0.0) + speed)
    rest = [_qx(a) for a in angle]
    abrupt = [_qx(8.0 * min(k, 30)) for k in range(120)]                 # 8 deg a frame, then still in one frame
    back = [_qx(8.0 * min(k, 30) - 8.0 * max(0, min(k - 60, 30))) for k in range(120)]   # out, rest, back again
    for track in (fast, rest, abrupt, back):
        assert mr.holds(track, DT) == ([], [])
        fixed, spans, lone = mr.unhold_track(track, DT)
        assert spans == [] and fixed == ac._sign_continuous(track)
        plan, rec = mr.source_despike(_arm_frames(track), {'chest': None, 'hand': 'chest'}, ['hand'], DT)
        assert plan == {} and rec['hand']['frames'] == 0


def test_a_jump_that_never_comes_back_is_left_and_recorded():
    true = [_swing_x(k) for k in range(120)]
    offset = mr._q_from_rotvec_deg([0.0, 10.0, 0.0])
    shifted = [q if k < 40 else mr._qmul(offset, q) for k, q in enumerate(true)]
    fixed, spans, lone = mr.unhold_track(shifted, DT)
    assert spans == [] and lone == [39] and fixed == ac._sign_continuous(shifted)


# --- the source arms' noise low-pass (round 4: "the right arm weapon is still jittering") ---------------------------
def _noisy(track, deg, seed):
    """Each key turned by a random rotation of about `deg` rms (white, three axes)."""
    import random
    rng = random.Random(seed)
    s = deg / math.sqrt(3.0)
    return [mr._qmul(mr._q_from_rotvec_deg([rng.gauss(0.0, s) for _ in range(3)]), q) for q in track]


def _fit_1hz(angles, hz):
    """(amplitude, phase in frames) of the least-squares sinusoid at hz through angles (one per frame)."""
    w = [2 * math.pi * hz * k * DT for k in range(len(angles))]
    ss = sum(math.sin(x) ** 2 for x in w)
    cc = sum(math.cos(x) ** 2 for x in w)
    sc = sum(math.sin(x) * math.cos(x) for x in w)
    ys, yc = sum(a * math.sin(x) for a, x in zip(angles, w)), sum(a * math.cos(x) for a, x in zip(angles, w))
    det = ss * cc - sc * sc
    a, b = (ys * cc - yc * sc) / det, (yc * ss - ys * sc) / det        # angles ~ a sin + b cos
    return math.hypot(a, b), math.atan2(b, a) / (2 * math.pi * hz * DT)


def _x_angle(q):
    return mr._rotvec_deg(q)[0]


def test_white_noise_on_a_1hz_arm_swing_is_removed_and_the_swing_kept_in_amplitude_and_phase():
    """A +-30 deg, 1 Hz swing about the chest over 3 s, with 1.5 deg rms of white noise on every key (the walk's
    measured hand noise): the low-pass takes out most of the noise, and the swing comes out within 2% in amplitude
    and within one frame in phase."""
    n, hz = 360, 1.0
    true = [_swing_x(k, amp=30.0, hz=hz) for k in range(n)]
    noisy = _noisy(true, 1.5, seed=11)
    plan, rec = mr.source_arm_smooth(_arm_frames(noisy), {'chest': None, 'hand': 'chest'}, ['hand'], DT)
    out = [plan['hand'].get(k, q) for k, q in enumerate(noisy)]
    err_before = math.sqrt(sum(_angle(a, b) ** 2 for a, b in zip(true, noisy)) / n)
    err_after = math.sqrt(sum(_angle(a, b) ** 2 for a, b in zip(true, out)) / n)
    assert err_after < 0.4 * err_before                                  # most of the noise is gone
    amp0, ph0 = _fit_1hz([_x_angle(q) for q in true], hz)
    amp1, ph1 = _fit_1hz([_x_angle(q) for q in out], hz)
    assert abs(amp1 / amp0 - 1.0) < 0.02 and abs(ph1 - ph0) < 1.0
    lo, hi = mr.SMOOTH_HZ
    assert lo <= rec['bones']['hand']['cutoff_hz'] <= hi and rec['bones']['hand']['frames'] > 0.9 * n


def test_a_fast_dance_swing_passes_the_low_pass_almost_untouched():
    """The Charleston's real fast motion (2-6 Hz): at the cutoff its residual chose (10.5 Hz) a clean 6 Hz +-20 deg
    swing keeps 99% of its amplitude, and even at the clamp's floor (the lowest cutoff the plan can choose) a 4 Hz one
    keeps 98%; neither moves in time."""
    for hz, fc, keep in ((6.0, 10.5, 0.01), (4.0, mr.SMOOTH_HZ[0], 0.02)):
        true = [_swing_x(k, amp=20.0, hz=hz) for k in range(360)]
        out = mr.smooth_track(true, fc, 1.0 / DT)
        amp0, ph0 = _fit_1hz([_x_angle(q) for q in true], hz)
        amp1, ph1 = _fit_1hz([_x_angle(q) for q in out], hz)
        assert abs(amp1 / amp0 - 1.0) < keep and abs(ph1 - ph0) < 0.1


def test_winters_residual_analysis_recovers_the_cutoff_and_the_noise_of_a_synthetic_track():
    """A track whose content stops at a known frequency (equal-energy sines from 1 Hz up to it) plus white noise:
    the residual line's intercept is the noise's rms, and the cutoff comes out just above the content's top."""
    import random
    fs = 1.0 / DT
    for top in (5, 9):
        rng = random.Random(top)
        x = [sum(10.0 / f * math.sin(2 * math.pi * f * k / fs + f) for f in range(1, top + 1)) + rng.gauss(0.0, 0.2)
             for k in range(360)]
        fc, noise, res = mr.winter_cutoff([x], fs)
        assert top <= fc <= top + 2.5 and abs(noise / 0.2 - 1.0) < 0.15
        assert res[fc - fc % mr.WINTER_STEP_HZ] >= noise            # the residual is still above the noise below it


def test_the_low_pass_neither_rings_nor_drifts_at_the_clip_edges():
    """Odd reflection about the end key: a swing under way at the edge, a constant pose and a steady turn come
    through with no ringing and no offset at the ends; a hand stopping dead overshoots by a fraction of a percent."""
    fs = 1.0 / DT
    x = [30.0 * math.sin(2 * math.pi * k / 120.0) for k in range(240)]        # at full speed at both edges
    y = mr.lowpass(x, 8.0, fs)
    assert max(abs(a - b) for a, b in zip(x, y)) < 0.01
    assert mr.lowpass([7.0] * 50, 8.0, fs) == pytest.approx([7.0] * 50, abs=1e-9)
    ramp = [0.3 * k - 4.0 for k in range(50)]                                # 36 units a second, 49 frames
    assert mr.lowpass(ramp, 8.0, fs) == pytest.approx(ramp, abs=1e-3)
    assert mr.lowpass([0.0, 1.0, 2.0], 8.0, fs) == pytest.approx([0.0, 1.0, 2.0], abs=1e-3)   # shorter than the pad
    with pytest.raises(ValueError):
        mr.lowpass(ramp, 6.0, 10.0)                                           # past a 10 fps series' Nyquist
    stop = [min(k, 120) / 120.0 for k in range(240)]                          # moving, then still in one frame
    y = mr.lowpass(stop, 8.0, fs)
    assert max(y) - 1.0 < 0.003 and min(y) > -0.003
    edge = [30.0 * math.cos(2 * math.pi * k / 120.0) for k in range(240)]    # at a turning point at both edges
    y = mr.lowpass(edge, 8.0, fs)
    err = [abs(a - b) for a, b in zip(edge, y)]
    assert max(err) < 0.15                                    # one lobe at the edge, 0.3% of the swing
    assert max(err[15:-15]) < 0.15 * max(err) and max(err[40:-40]) < 1e-3     # what follows it dies out at once


def test_the_arm_low_pass_runs_over_the_whole_chain_at_one_cutoff_and_keeps_the_despike_keys():
    """Two bones of one arm (an upper arm and a hand under it) get one cutoff between them; the plan returned holds
    the despike's moved keys (smoothed) as well; a chain of its own (another arm) gets its own cutoff."""
    parents = {'chest': None, 'upper': 'chest', 'hand': 'upper', 'other': 'chest'}
    n = 240
    up = _noisy([_swing_x(k, amp=20.0, hz=1.0) for k in range(n)], 1.0, seed=3)
    hand = _noisy([_qx(10.0)] * n, 1.0, seed=4)
    other = _noisy([_swing_x(k, amp=40.0, hz=1.0) for k in range(n)], 0.2, seed=5)
    frames = {}
    for k in range(n):
        c = ac.matrix_from_quat([1.0, 0.0, 0.0, 0.0])
        u = ac.matrix_from_quat(up[k])
        frames[str(k)] = {'chest': ([0.0, 0.0, 100.0], c), 'upper': ([0.0, 10.0, 100.0], u),
                          'hand': ([0.0, 10.0, 70.0], ac.mat_mul(u, ac.matrix_from_quat(hand[k]))),
                          'other': ([0.0, -10.0, 100.0], ac.matrix_from_quat(other[k]))}
    despiked = {'hand': {100: _qx(10.0)}}
    plan, rec = mr.source_arm_smooth(frames, parents, ['upper', 'hand', 'other'], DT, despiked)
    arms = rec['arms']
    assert sorted(arms) == ['other', 'upper'] and arms['upper']['bones'] == ['upper', 'hand']
    assert rec['bones']['upper']['cutoff_hz'] == rec['bones']['hand']['cutoff_hz'] == arms['upper']['cutoff_hz']
    assert 100 in plan['hand'] and set(plan) == {'upper', 'hand', 'other'}
    slow, rec = mr.source_arm_smooth(frames, parents, ['upper', 'hand', 'other'], 1.0 / 30.0, despiked)
    assert slow == despiked and 'skipped' in rec                     # too slow a take to tell noise from motion


def test_the_prop_jitter_row_fails_a_noisy_weapon_and_passes_a_clean_one():
    """A 100 cm blade riding a hand that sways +-15 deg at 0.75 Hz about the chest: clean, its tip shakes nothing
    above the cutoff; with the walk's 1.5 deg of white noise on the hand it shakes centimetres, at the bake's rate and
    at the review's, against that slow motion, and fails. The weapon jerk row, banded by a source hand as noisy,
    passes the same noisy weapon."""
    roles, parents = {'clavicle_r': 'clavicle_r'}, {'clavicle_r': 'spine_03'}
    prop = {'bone': 'weapon_r', 'side': 'r', 'a': [0.0, 0.0, 5.0], 'b': [0.0, 0.0, -100.0]}
    n = 360
    clean = [_swing_x(k, amp=15.0, hz=0.75) for k in range(n)]
    noisy = _noisy(clean, 1.5, seed=21)
    grip = [_qx(90.0)] * n

    def bake(track):
        return _arm_frames(track, bones=('spine_03', 'hand_r'), weapon=grip)
    good = mr.prop_jitter(bake(clean), [prop], roles, parents, DT, {'r': 8.0})
    row = good['props']['weapon_r']
    assert good['passed'] and good['stride'] == 4 and row['rel'] < 0.05
    assert row['bake_cm'] < 0.05 and row['review_cm'] < 0.05
    bad = mr.prop_jitter(bake(noisy), [prop], roles, parents, DT, 8.0)
    row = bad['props']['weapon_r']
    assert not bad['passed'] and row['rel'] > mr.PROP_JITTER_REL
    assert row['worst_abs_cm']['bake'] > 1.0 and row['worst_abs_cm']['review'] > 1.0
    src_roles, src_parents = {'clavicle_r': 'rclavicle', 'hand_r': 'rhand'}, {'rclavicle': 'thorax'}
    jerk = mr.weapon_jerk(bake(noisy), _arm_frames(noisy, bones=('thorax', 'rhand')), [prop], roles, parents,
                          src_roles, src_parents, DT)
    assert jerk['passed']                                        # the relative row cannot see a copied noise


def _blade_row(track, cutoff=8.0, prop=None):
    roles, parents = {'clavicle_r': 'clavicle_r'}, {'clavicle_r': 'spine_03'}
    prop = prop or {'bone': 'weapon_r', 'side': 'r', 'a': [0.0, 0.0, 5.0], 'b': [0.0, 0.0, -100.0]}
    frames = _arm_frames(track, bones=('spine_03', 'hand_r'), weapon=[_qx(90.0)] * len(track))
    return mr.prop_jitter(frames, [prop], roles, parents, DT, {'r': cutoff})


def test_the_prop_jitter_gate_is_relative_to_the_props_speed_at_review_sampling():
    """The same 0.6 deg of hand noise on a blade: over the band on a slow 0.5 Hz +-10 deg sway, inside it on a fast
    2 Hz +-40 deg swing (the high band scales with the motion it rides on). The gate is the review-rate ratio
    (rms above the cutoff x 2 pi fc / rms speed) of the worse end; the absolute cm at both rates is reported beside
    it, not gated: the fast swing passes with more than 0.4 cm of it."""
    n = 360
    slow = _blade_row(_noisy([_swing_x(k, amp=10.0, hz=0.5) for k in range(n)], 0.6, seed=3))
    fast = _blade_row(_noisy([_swing_x(k, amp=40.0, hz=2.0) for k in range(n)], 0.6, seed=3))
    s, f = slow['props']['weapon_r'], fast['props']['weapon_r']
    assert slow['threshold_rel'] == mr.PROP_JITTER_REL and slow['threshold_cm_gated'] is False
    assert not slow['passed'] and s['rel'] > mr.PROP_JITTER_REL
    assert fast['passed'] and f['rel'] <= mr.PROP_JITTER_REL and f['review_cm'] > mr.PROP_JITTER_CM
    for row in (s, f):     # numerator and denominator from the reported end, at review sampling
        assert row['rel'] == pytest.approx(row['review_cm'] * 2 * math.pi * row['cutoff_hz'] / row['speed_cms'],
                                           rel=1e-2)
        assert row['rel'] == max(e['rel'] for e in row['ends'].values()) and row['ends'][row['end']]['rel'] == row['rel']
        assert row['worst_abs_cm']['review'] >= row['review_cm'] and 'bake_cm' in row


def test_the_worse_end_is_chosen_by_its_own_ratio_not_by_mixed_ends():
    """A prop whose far end swings fast with more absolute jitter and whose near end (5 cm out along the swing's
    own axis, so the swing hardly moves it) jitters less but against almost no motion: the near end is the worse by
    ratio and is the one reported, its jitter over its own speed."""
    n = 360
    track = _noisy([_swing_x(k, amp=40.0, hz=2.0) for k in range(n)], 0.6, seed=8)
    prop = {'bone': 'weapon_r', 'side': 'r', 'a': [5.0, 0.0, 0.0], 'b': [0.0, 0.0, -100.0]}
    row = _blade_row(track, prop=prop)['props']['weapon_r']
    ends = row['ends']
    assert ends['b']['review_cm'] > ends['a']['review_cm'] and ends['a']['rel'] > ends['b']['rel']
    assert row['end'] == 'a' and row['rel'] == ends['a']['rel'] and row['speed_cms'] == ends['a']['speed_cms']


def test_a_prop_that_does_not_move_passes_the_jitter_row():
    still = _blade_row([[1.0, 0.0, 0.0, 0.0]] * 120)
    row = still['props']['weapon_r']
    assert still['passed'] and row['rel'] == 0.0 and row['speed_cms'] < mr.PROP_JITTER_STILL_CMS


def test_the_prop_jitter_row_needs_a_cutoff_the_review_can_hold():
    roles, parents = {'clavicle_r': 'clavicle_r'}, {'clavicle_r': 'spine_03'}
    prop = {'bone': 'weapon_r', 'side': 'r', 'a': [0.0, 0.0, 0.0], 'b': [0.0, 0.0, -100.0]}
    frames = _arm_frames([_swing_x(k) for k in range(120)], bones=('spine_03', 'hand_r'), weapon=[_qx(0.0)] * 120)
    assert mr.prop_jitter(frames, [prop], roles, parents, DT, {'l': 8.0})['problems'] == [
        'weapon_r: no cutoff for side r']
    row = mr.prop_jitter(frames, [prop], roles, parents, DT, 16.0)           # above the 30 fps review's 15 Hz
    assert not row['passed'] and 'cannot hold' in row['problems'][0]


def test_the_weapon_jerk_row_passes_a_weapon_riding_the_source_hand_and_fails_a_twitch_added_after():
    """The bake's hand plays the fixed source's, halved (an arm swing of 0.5 about the chest) with a weapon rigid on
    it: within the band. The same with the source's twitch left in the bake (the round-2 bakes): over the band at
    the twitch. Against the raw source, which has the twitch, that bake passes: the row measures what the bake adds
    to its source."""
    roles, parents = {'clavicle_r': 'clavicle_r'}, {'clavicle_r': 'spine_03'}
    src_roles, src_parents = {'clavicle_r': 'rclavicle', 'hand_r': 'rhand'}, {'rclavicle': 'thorax'}
    fixed = mr.despike_track(WALK_RHAND, DT)[0]
    grip = [_qx(90.0)] * len(WALK_RHAND)

    def bake(track):
        return _arm_frames([mr._pow_q(q, 0.5) for q in ac._sign_continuous(track)], bones=('spine_03', 'hand_r'),
                           weapon=grip)
    source = _arm_frames(fixed, bones=('thorax', 'rhand'))
    props = [{'bone': 'weapon_r', 'side': 'r'}]
    args = (props, roles, parents, src_roles, src_parents, DT)
    good = mr.weapon_jerk(bake(fixed), source, *args)
    assert good['passed'] and good['weapons']['weapon_r']['source_hand'] == 'rhand'
    bad = mr.weapon_jerk(bake(WALK_RHAND), source, *args)
    row = bad['weapons']['weapon_r']
    assert not bad['passed'] and row['worst']['of_band'] > 1.0 and 10 in row['over']
    assert mr.weapon_jerk(bake(WALK_RHAND), _arm_frames(WALK_RHAND, bones=('thorax', 'rhand')), *args)['passed']
    short = dict(list(source.items())[:-1])
    assert not mr.weapon_jerk(bake(fixed), short, *args)['passed']


# --- a flat blade's station (#75) ---------------------------------------------------------------------------------
def _blade_prop(width, thick, axis_u=(1.0, 0.0, 0.0), radii=None):
    """A weapon along -Z of weapon_l, one station per 10 cm over 40 cm, every station `width` across its blade (the
    width axis axis_u, in the bone's frame) and `thick` through it."""
    radii = radii or [width] * 5
    cap = {'a_local': [0.0, 0.0, 0.0], 'b_local': [0.0, 0.0, -40.0], 'radius_cm': width, 'radius_max_cm': width,
           'length_cm': 40.0, 'samples': 500, 'radii_cm': radii,
           'sections': [{'width_cm': width, 'thickness_cm': thick, 'width_axis_local': list(axis_u)}] * len(radii)}
    return cap


def _blade_frames(rot=_I3):
    return {'0': {'weapon_l': ([0.0, 0.0, 100.0], rot), 'spine_03': ([0.0, 0.0, 0.0], _I3)}}


def test_a_flat_station_reaches_its_thickness_through_the_blade_and_its_width_across_it():
    """A capsule 30 cm along +Y of the blade's last station (z = 60): with the blade's width along X the capsule
    faces it flat (the thickness reaches); turned so its width runs along Y the edge points at it (the width
    reaches); a round section is the station's sphere."""
    wall = mr.swing_capsules({'colliders': {'shapes': [_capsule('wall', 'spine_03', [0.0, 30.0, 60.0], ALONG_X,
                                                                5.0, 10.0)]}})
    def at(cap):
        prof = _profile(held=(('weapon_l', 'hand_l', cap),))
        props = mr.swing_props(prof, SW_ROLES)
        return mr.swing_clearance(_blade_frames(), SW_PARENTS, SW_ROLES, wall, props)[('weapon_l', 4, 'wall', '0')]
    assert at(_blade_prop(20.0, 2.0)) == pytest.approx(30.0 - 5.0 - 2.0)               # broadside: thickness
    assert at(_blade_prop(20.0, 2.0, axis_u=(0.0, 1.0, 0.0))) == pytest.approx(30.0 - 5.0 - 20.0)   # edge on
    round_ = _blade_prop(20.0, 20.0)
    sphere = dict(round_, sections=None)
    assert at(round_) == pytest.approx(at(sphere)) == pytest.approx(5.0)
    floor = mr.swing_clearance(_blade_frames(ac.mat_mul(_rx(90.0), _I3)), SW_PARENTS, SW_ROLES, [],
                               mr.swing_props(_profile(held=(('weapon_l', 'hand_l', _blade_prop(20.0, 2.0)),)),
                                              SW_ROLES))
    # the weapon turned onto +Y, its width still along X and its thickness now vertical: 2 cm reaches the floor
    assert floor[('weapon_l', 0, 'floor', '0')] == pytest.approx(100.0 - 2.0)


def test_the_flat_station_gap_is_a_lower_bound_on_the_true_one():
    """Against a brute-force sampling of the ellipsoid's surface, at many placements: never above the true gap, and
    equal to it broadside and edge-on."""
    import random
    rnd = random.Random(7)
    rw, rt = 25.0, 3.0
    for _ in range(200):
        u = ac._normalise([rnd.uniform(-1, 1) for _ in range(3)])
        axis = [0.0, 0.0, 1.0]
        u = ac._normalise([u[0], u[1], 0.0])                         # the width axis across the weapon's axis
        w = [axis[1] * u[2] - axis[2] * u[1], axis[2] * u[0] - axis[0] * u[2], axis[0] * u[1] - axis[1] * u[0]]
        a = [rnd.uniform(-80, 80), rnd.uniform(-80, 80), rnd.uniform(-80, 80)]
        b = [a[i] + rnd.uniform(-30, 30) for i in range(3)]
        q = mr._seg_closest([0.0, 0.0, 0.0], a, b)
        d = math.sqrt(sum(c * c for c in q))
        if d < rw + 1.0:
            continue
        bound = d - mr.section_reach(rw, rt, w, [c / d for c in q])
        true = min(mr._seg_dist([rw * math.cos(t) * math.cos(f) * u[i] + rt * math.sin(t) * w[i] +
                                 rw * math.cos(t) * math.sin(f) * axis[i] for i in range(3)], a, b)
                   for t in [k * math.pi / 40 for k in range(-20, 21)] for f in [k * math.pi / 40 for k in range(80)])
        assert bound <= true + 1e-6


def test_the_axe_head_that_pinned_a_round_station_clears_as_a_blade():
    """#75: the swing brings a wide flat head (20 cm across, 2 cm through) forward onto a capsule it meets
    broadside. As a round station (its radius 20 cm every way) the full swing goes deeper into it than as a blade."""
    def head(sections):
        cap = _blade_prop(20.0, 2.0, axis_u=(1.0, 0.0, 0.0))
        cap['b_local'] = [0.0, 0.0, -10.0]
        return cap if sections else dict(cap, sections=None)
    front = _capsule('front', 'spine_03', [20.0, 60.0, -65.0], ALONG_X, 15.0, 10.0)
    round_, _ = _swing(_profile([front], held=(('weapon_l', 'hand_l', head(False)),)))
    blade, _ = _swing(_profile([front], held=(('weapon_l', 'hand_l', head(True)),)))
    assert round_['arms']['l']['push']['frames_corrected'] > 0
    assert blade['arms']['l']['clearance']['full_swing_min']['cm'] > round_['arms']['l']['clearance']['full_swing_min']['cm']
    assert blade['weapons']['weapon_l']['sections'][0][:2] == (20.0, 2.0)
    bad = _blade_prop(20.0, 2.0, radii=[20.0] * 4)
    bad['sections'] = bad['sections'][:3]                          # not one per station: round stations
    assert mr.swing_props(_profile(held=(('weapon_l', 'hand_l', bad),)), SW_ROLES)[0]['sections'] is None


# --- the hand's own cutoff (round 5) -------------------------------------------------------------------------------

def _band_noise(n, lo, hi, deg, seed):
    """White noise band-passed to lo..hi Hz (two lowpasses' difference), scaled to `deg` rms."""
    import random
    rng = random.Random(seed)
    w = [rng.gauss(0.0, 1.0) for _ in range(n)]
    x = [a - b for a, b in zip(mr.lowpass(w, hi, 1.0 / DT), mr.lowpass(w, lo, 1.0 / DT))]
    s = math.sqrt(sum(v * v for v in x) / n)
    return [deg * v / s for v in x]


def test_the_filter_response_and_its_inverse_match_the_filter_itself():
    """lowpass_gain is the amplitude the two-pass low-pass keeps of a sinusoid; keep_cutoff inverts it: at 120 fps the
    lowest cutoff that keeps 95% of a 4 Hz motion is 5.16 Hz."""
    fs = 1.0 / DT
    for f, fc in ((4.0, 6.0), (4.0, 5.0), (8.0, 8.4), (2.0, 4.0)):
        x = [math.sin(2 * math.pi * f * k / fs) for k in range(1200)]
        y = mr.lowpass(x, fc, fs)
        amp = math.sqrt(2 * sum(v * v for v in y[300:900]) / 600)
        assert amp == pytest.approx(mr.lowpass_gain(f, fc, fs), abs=0.005)
    fc = mr.keep_cutoff(4.0, 0.95, fs)
    assert fc == pytest.approx(5.164, abs=0.01) and mr.lowpass_gain(4.0, fc, fs) == pytest.approx(0.95, abs=1e-9)


def _hand_track(n, noise_deg, seed):
    """A walking hand relative to its forearm: +-12 deg at 0.75 Hz and +-4 deg at 1.5 Hz, plus `noise_deg` rms of
    marker noise confined to 5-12 Hz (the CMU hand's coloured noise), on one axis."""
    sig = [12.0 * math.sin(2 * math.pi * 0.75 * k * DT) + 4.0 * math.sin(2 * math.pi * 1.5 * k * DT + 1.0)
           for k in range(n)]
    nz = _band_noise(n, 5.0, 12.0, noise_deg, seed) if noise_deg else [0.0] * n
    return [_qx(a + b) for a, b in zip(sig, nz)]


def _fast_hand(n):
    """A hand whose motion reaches up the spectrum (a dance's): a sine every 0.5 Hz from 0.5 to 14 Hz, its amplitude
    falling tenfold every 8 Hz (from 10 deg), so its power falls steadily all the way, with no plateau."""
    ang = [sum(10.0 * 10 ** (-f / 8.0) * math.sin(2 * math.pi * f * k * DT + f) for f in [0.5 * i for i in range(1, 29)])
           for k in range(n)]
    return [_qx(a) for a in ang]


def test_a_plateau_in_the_hands_spectrum_is_a_knee_and_a_steadily_falling_one_is_not():
    """Coloured noise flat over 5-12 Hz on a slow hand: strong evidence of a knee where the motion meets the plateau.
    A hand whose power falls steadily up to 12 Hz (fast motion): no knee is claimed."""
    n = 360
    comps = lambda t: [[q[i] for q in ac._sign_continuous(t)] for i in range(4)]   # noqa: E731
    knee, rec = mr.spectral_knee(comps(_hand_track(n, 1.2, seed=7)), 1.0 / DT)
    assert knee is not None and 2.0 <= knee <= 6.5 and rec['evidence'] >= mr.KNEE_EVIDENCE
    knee, rec = mr.spectral_knee(comps(_fast_hand(n)), 1.0 / DT)
    assert knee is None and rec['evidence'] < mr.KNEE_EVIDENCE


def _cmu_arm(n, hand_noise, seed, fore_noise=0.4, hand=None):
    """A CMU-shaped right arm (clavicle, humerus, radius, wrist, hand) under a fixed thorax: the humerus swings
    +-20 deg at 0.75 Hz with white noise, the hand carries _hand_track's motion and noise (split over wrist and hand)."""
    parents = {'thorax': None, 'rclavicle': 'thorax', 'rhumerus': 'rclavicle', 'rradius': 'rhumerus',
               'rwrist': 'rradius', 'rhand': 'rwrist'}
    hum = _noisy([_qx(20.0 * math.sin(2 * math.pi * 0.75 * k * DT)) for k in range(n)], fore_noise, seed + 1)
    rad = _noisy([_qx(30.0)] * n, fore_noise, seed + 2)
    hand = hand or _hand_track(n, hand_noise, seed)
    wrist = [_qx(5.0)] * n
    hand = [mr._qmul(mr._qconj(_qx(5.0)), q) for q in hand]           # wrist * hand = the hand track
    local = {'thorax': [[1.0, 0.0, 0.0, 0.0]] * n, 'rclavicle': [[1.0, 0.0, 0.0, 0.0]] * n, 'rhumerus': hum,
             'rradius': rad, 'rwrist': wrist, 'rhand': hand}
    frames = {}
    for k in range(n):
        fr = {}
        for b in ('thorax', 'rclavicle', 'rhumerus', 'rradius', 'rwrist', 'rhand'):
            r = ac.matrix_from_quat(local[b][k])
            p = parents[b]
            fr[b] = ([0.0, 0.0, 100.0], r if p is None else ac.mat_mul(fr[p][1], r))
        frames[str(k)] = fr
    return frames, parents


def test_the_hand_gets_its_own_lower_cutoff_where_its_spectrum_has_a_plateau_and_the_arm_keeps_its_own():
    n = 360
    frames, parents = _cmu_arm(n, 1.2, seed=11)
    bones = ['rclavicle', 'rhumerus', 'rradius', 'rwrist', 'rhand']
    distal = mr.distal_bones({'clavicle_r': 'rclavicle', 'lowerarm_r': 'rradius', 'hand_r': 'rhand'}, parents)
    assert distal == ['rwrist', 'rhand']
    plain, prec = mr.source_arm_smooth(frames, parents, bones, DT)
    plan, rec = mr.source_arm_smooth(frames, parents, bones, DT, distal=distal)
    arm = rec['arms']['rclavicle']
    d = arm['distal']
    assert d['reason'].startswith('knee') and d['bones'] == ['rwrist', 'rhand']
    floor = mr.keep_cutoff(mr.DISTAL_MOTION_HZ, mr.DISTAL_KEEP, 1.0 / DT)
    assert d['cutoff_hz'] == round(max(floor, d['knee']['knee_hz']), 3) < arm['cutoff_hz']
    assert d['floor_hz'] == round(floor, 3)
    assert rec['bones']['rhand']['cutoff_hz'] == rec['bones']['rwrist']['cutoff_hz'] == d['cutoff_hz']
    assert rec['bones']['rhand']['chain_cutoff_hz'] == arm['cutoff_hz'] == prec['arms']['rclavicle']['cutoff_hz']
    for b in ('rclavicle', 'rhumerus', 'rradius'):                       # the proximal arm: bit for bit as before
        assert plan.get(b) == plain.get(b) and rec['bones'][b]['cutoff_hz'] == arm['cutoff_hz']
    # the hand relative to the forearm: the noise band falls, the walk's motion stays
    def hand_rel(p):
        return [mr._qmul((p.get('rwrist') or {}).get(k, ac.quat_from_matrix(mr._local_rot(frames[str(k)], 'rwrist', parents))),
                         (p.get('rhand') or {}).get(k, ac.quat_from_matrix(mr._local_rot(frames[str(k)], 'rhand', parents))))
                for k in range(n)]
    true = _hand_track(n, 0.0, seed=11)
    err = lambda t: math.sqrt(sum(_angle(a, b) ** 2 for a, b in zip(true, t)) / n)     # noqa: E731
    assert err(hand_rel(plan)) < 0.6 * err(hand_rel(plain))
    band = d['band_deg']                                                 # the report-only row
    assert band['gated'] is False and band['band_hz'] == list(mr.DISTAL_BAND_HZ)
    assert band['after'] < 0.5 * band['at_arm_cutoff'] < band['raw']
    amp0, ph0 = _fit_1hz([_x_angle(q) for q in true], 0.75)
    amp1, ph1 = _fit_1hz([_x_angle(q) for q in hand_rel(plan)], 0.75)
    assert abs(amp1 / amp0 - 1.0) < 0.01 and abs(ph1 - ph0) < 0.2


def test_a_hand_in_fast_motion_keeps_the_arms_cutoff_and_says_why():
    """No plateau (the dance's hands): the segment is filtered with its arm, exactly as without the rule."""
    n = 360
    frames, parents = _cmu_arm(n, 0.0, seed=13, hand=_fast_hand(n))
    bones = ['rclavicle', 'rhumerus', 'rradius', 'rwrist', 'rhand']
    plain, _ = mr.source_arm_smooth(frames, parents, bones, DT)
    plan, rec = mr.source_arm_smooth(frames, parents, bones, DT, distal=['rwrist', 'rhand'])
    d = rec['arms']['rclavicle']['distal']
    assert d['cutoff_hz'] == rec['arms']['rclavicle']['cutoff_hz'] and d['reason'].startswith('no knee')
    assert plan == plain
