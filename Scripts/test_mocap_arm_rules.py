"""The arm stage's joint rules (round 8): the elbow hinge, the twist share and the carry aim (mocap_retarget,
ArmSwing.set_rules), the carry.json aim entry, the motion check taking the rules back out, and the whip span
carried to the take's end."""
import math

import pytest

import acclaim as ac
import mocap_retarget as mr

_I3 = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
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
_rx = lambda d: ac.axis_rotation('x', d)      # noqa: E731
_rz = lambda d: ac.axis_rotation('z', d)      # noqa: E731


def pose(local):
    return mr.pose_globals({b: (T[b], local.get(b, _I3)) for b in ORDER}, PARENTS, ORDER)


def bake(local_of_frame, n):
    return {str(f): pose(local_of_frame(f)) for f in range(n)}


def flexion(fr, s):
    """unsigned elbow flexion from positions (deg)"""
    return mr.elbow_flexion({'0': fr}, ['0'], 'upperarm_' + s, 'lowerarm_' + s, 'hand_' + s)[0]


def _signed(model, fr, s):
    la = 'lowerarm_' + s
    k = model.keys[0]
    loc = ac.mat_mul(ac.transpose([list(r) for r in fr['upperarm_' + s][1]]), [list(r) for r in fr[la][1]])
    return model.flexion(k, la, loc)[0]


# --- the elbow hinge ---------------------------------------------------------------------------------------------

CARRY_FLEX = 7.5
DELTAS = [15.0 * math.cos(2 * math.pi * f / 48) for f in range(48)]      # the source's elbow motion off neutral


def _elbow_bake():
    """the left elbow at the carry (7.5 deg) plus a swing of -15..+15 deg about the hinge: past straight by 7.5"""
    return bake(lambda f: {'lowerarm_l': _rx(CARRY_FLEX - DELTAS[f]), 'lowerarm_r': _rx(40.0)}, len(DELTAS))


def _elbow_model():
    frames = _elbow_bake()
    carry = {b: _I3 for b in ARM}
    carry.update(lowerarm_l=_rx(CARRY_FLEX), lowerarm_r=_rx(40.0))
    return frames, mr.ArmSwing(frames, PARENTS, ROLES, carry)


def test_an_elbow_never_passes_straight_and_is_untouched_above_the_knee():
    frames, m = _elbow_model()
    m.set_rules(ROLES, hinge='lr')
    raw = [CARRY_FLEX - d for d in DELTAS]
    assert min(raw) < -7.0                                       # the input bends the wrong way
    out = m.frames_at(1.0)
    got = [_signed(m, out[str(f)], 'l') for f in range(len(DELTAS))]
    knee = m._hinge['lowerarm_l'][2]
    assert knee == pytest.approx(CARRY_FLEX)                     # min(the 7.5 deg overshoot, the carry's 7.5)
    for want, g in zip(raw, got):
        if want >= knee:
            assert g == pytest.approx(want, abs=1e-9)           # above the knee: the input's elbow
        else:
            assert 0.0 <= g < knee                                # below it: compressed, never past straight
            assert g == pytest.approx(mr.hinge_map(want, knee, m._hinge['lowerarm_l'][3]), abs=1e-9)
    order = sorted(range(len(raw)), key=lambda i: raw[i])
    assert all(got[a] <= got[b] + 1e-12 for a, b in zip(order, order[1:]))     # the order of the bends is kept
    # the forearm turns in the hinge plane only: the unsigned angle equals the signed one
    for f in range(len(DELTAS)):
        assert flexion(out[str(f)], 'l') == pytest.approx(got[f], abs=1e-6)
    # the right arm (40 deg, never near the knee) and every frame above the knee are the bake's own, bit for bit
    assert set(m.rotations(1.0)) == {'clavicle_l', 'upperarm_l', 'lowerarm_l', 'hand_l'}
    for f in range(len(DELTAS)):
        k = str(f)
        if raw[f] >= knee:
            assert out[k] == frames[k], k
        for b in ('clavicle_r', 'upperarm_r', 'lowerarm_r', 'hand_r', 'weapon_r'):
            assert out[k][b] == frames[k][b]
    turns = m.joint_turns(1.0)
    assert set(turns) == {'lowerarm_l'}
    assert sorted(turns['lowerarm_l'], key=int) == [str(f) for f in range(len(raw)) if raw[f] < knee]


def test_a_straight_carry_has_no_hinge_plane_and_the_rules_off_are_the_stage_as_before():
    frames = _elbow_bake()
    m = mr.ArmSwing(frames, PARENTS, ROLES, {b: _I3 for b in ARM})      # straight carry elbows
    n, flex = m.hinge_plane('l', ROLES)
    assert n is None and flex == pytest.approx(0.0, abs=1e-9)
    m.set_rules(ROLES, hinge='lr')
    assert m._hinge == {} and m.rotations(1.0) == {}
    frames, m = _elbow_model()
    m.set_rules(ROLES, hinge='lr')
    m.rules = False                                             # damp_whip's view: the stage without the rules
    assert m.frames_at(1.0) == {k: dict(v) for k, v in frames.items()}


# --- the twist share ---------------------------------------------------------------------------------------------

TWIST = [35.0 * math.sin(2 * math.pi * f / 48) for f in range(48)]
SWINGX = [20.0 * math.cos(2 * math.pi * f / 48) for f in range(48)]


def _twist_model():
    """the left upper arm swinging about X and twisting about its own axis (Z: the elbow hangs on -Z), the elbow
    bent 50 deg at the carry"""
    frames = bake(lambda f: {'upperarm_l': ac.mat_mul(_rx(SWINGX[f]), _rz(TWIST[f])), 'lowerarm_l': _rx(50.0)}, 48)
    carry = {b: _I3 for b in ARM}
    carry['lowerarm_l'] = _rx(50.0)
    return frames, mr.ArmSwing(frames, PARENTS, ROLES, carry)


def _twist_of(fr):
    loc = ac.mat_mul(ac.transpose([list(r) for r in fr['clavicle_l'][1]]), [list(r) for r in fr['upperarm_l'][1]])
    return math.degrees(mr._twist_rad(ac.quat_from_matrix(loc), [0.0, 0.0, -1.0]))


def test_the_twist_is_played_at_its_share_and_the_bone_axis_is_kept():
    frames, m = _twist_model()
    w = {str(f): 0.25 + 0.5 * f / 47.0 for f in range(48)}
    m.set_rules(ROLES, twist={'l': w})
    out = m.frames_at(1.0)
    for f in range(48):
        k = str(f)
        assert _twist_of(out[k]) == pytest.approx(w[k] * _twist_of(frames[k]), abs=1e-6), k
        # the elbow (the upper arm's axis) is where the input put it
        assert out[k]['lowerarm_l'][0] == pytest.approx(frames[k]['lowerarm_l'][0], abs=1e-9)
    # at w = 1 nothing changes; the share follows alpha (the twist of delta^alpha, scaled)
    _, m1 = _twist_model()
    m1.set_rules(ROLES, twist={'l': {str(f): 1.0 for f in range(48)}})
    assert m1.rotations(1.0) == {} and m1.frames_at(1.0) == frames
    half = m.frames_at(0.5)
    plain = _twist_model()[1].frames_at(0.5)
    for f in (6, 12, 30):
        k = str(f)
        assert _twist_of(half[k]) == pytest.approx(w[k] * _twist_of(plain[k]), abs=1e-6)


def _straight_twist_model(carry_flex=3.0):
    """the left upper arm swinging and twisting as in _twist_model, the elbow near straight (Aurora's sword arm)"""
    frames = bake(lambda f: {'upperarm_l': ac.mat_mul(_rx(SWINGX[f]), _rz(TWIST[f])), 'lowerarm_l': _rx(carry_flex)},
                  48)
    carry = {b: _I3 for b in ARM}
    carry['lowerarm_l'] = _rx(carry_flex)
    return frames, mr.ArmSwing(frames, PARENTS, ROLES, carry)


def _same_world(a, b, bones, tol=1e-9):
    for bone in bones:
        assert a[bone][0] == pytest.approx(b[bone][0], abs=tol), bone
        for ra, rb in zip(a[bone][1], b[bone][1]):
            assert list(ra) == pytest.approx(list(rb), abs=tol), bone


def test_the_twist_handed_off_leaves_the_upper_arm_and_the_forearm_and_hand_are_the_input_own():
    """a near-straight elbow (3 deg) against a source elbow at 20: the upper arm keeps lever x its twist, the rest
    goes to the forearm about the same axis, so the forearm, hand and weapon land exactly where the input put them"""
    frames, m = _straight_twist_model()
    lever = mr.twist_lever(20.0, 3.0)
    assert lever == pytest.approx(math.sin(math.radians(3.0)) / math.sin(math.radians(20.0)))
    m.set_rules(ROLES, twist={'l': {str(f): 1.0 for f in range(48)}}, lever={'l': {str(f): lever for f in range(48)}})
    out = m.frames_at(1.0)
    for f in range(48):
        k = str(f)
        assert _twist_of(out[k]) == pytest.approx(lever * _twist_of(frames[k]), abs=1e-6), k
        _same_world(out[k], frames[k], ('lowerarm_l', 'hand_l', 'weapon_l'))
    # the upper arm's axis (the elbow's place) is kept, the right arm is the bake's own
    for f in (0, 12, 30):
        k = str(f)
        for b in ('clavicle_r', 'upperarm_r', 'lowerarm_r', 'hand_r'):
            assert out[k][b] == frames[k][b]
    turns = m.joint_turns(1.0)
    assert set(turns) == {'upperarm_l', 'lowerarm_l'}
    # a lever of 1 hands nothing off: the bake's own, bit for bit
    _, m1 = _straight_twist_model()
    m1.set_rules(ROLES, twist={'l': {str(f): 1.0 for f in range(48)}}, lever={'l': {str(f): 1.0 for f in range(48)}})
    assert m1.rotations(1.0) == {} and m1.frames_at(1.0) == frames


def test_the_hand_off_goes_on_top_of_the_share_and_follows_alpha():
    """w < 1 and lever < 1 together: the upper arm twists w x lever of its delta's twist; the forearm and hand are
    those of the arm at the share alone (lever 1), at any alpha"""
    frames, m = _straight_twist_model()
    w = {str(f): 0.4 + 0.5 * f / 47.0 for f in range(48)}
    lev = {str(f): 0.2 + 0.3 * math.sin(f / 7.0) ** 2 for f in range(48)}
    m.set_rules(ROLES, twist={'l': w}, lever={'l': lev})
    _, share_only = _straight_twist_model()
    share_only.set_rules(ROLES, twist={'l': w})
    _, plain = _straight_twist_model()
    for alpha in (1.0, 0.6):
        out, ref, raw = m.frames_at(alpha), share_only.frames_at(alpha), plain.frames_at(alpha)
        for f in (3, 17, 29, 41):
            k = str(f)
            assert _twist_of(out[k]) == pytest.approx(w[k] * lev[k] * _twist_of(raw[k]), abs=1e-6), (alpha, k)
            _same_world(out[k], ref[k], ('lowerarm_l', 'hand_l', 'weapon_l'), 1e-6)


def test_the_hand_off_keeps_the_forearm_under_a_correction_and_the_push_out_plans_without_it():
    """a push-out correction on the elbow (in the upper arm's frame) and on the shoulder: with the hand-off composed
    last the forearm, hand and weapon are those of the arm without it; the push-out measures the arm as it plays and
    plans in the arm without it"""
    frames, m = _straight_twist_model()
    lev = {str(f): 0.1 for f in range(48)}
    one = {str(f): 1.0 for f in range(48)}
    m.set_rules(ROLES, twist={'l': one}, lever={'l': lev})
    _, ref = _straight_twist_model()
    ref.set_rules(ROLES, twist={'l': one})
    c = {'l': {str(f): [ac.quat_from_matrix(_rz(10.0)), ac.quat_from_matrix(_rx(15.0)), list(mr._IDENT_Q)]
               for f in range(0, 48, 5)}}
    out, want = m.frames_at(0.8, None, c), ref.frames_at(0.8, None, c)
    for f in range(0, 48, 5):
        _same_world(out[str(f)], want[str(f)], ('lowerarm_l', 'hand_l', 'weapon_l'), 1e-6)
    push = mr._Push(m, PARENTS, ROLES, [], [], {}, 0.8)
    push.corr = c
    for f in (0, 10, 25):
        k = str(f)
        fr = push.frame(k)
        _same_world(fr, out[k], ('upperarm_l', 'lowerarm_l', 'hand_l'), 1e-9)
        _same_world(push.plan_frame(k, fr), want[k], ('upperarm_l', 'lowerarm_l', 'hand_l'), 1e-6)
    assert m.handoff


def _off_plane(model, fr, s='l'):
    n, _ = model.hinge_plane(s, ROLES)
    fv = ac.mat_vec(ac.transpose([list(r) for r in fr['upperarm_' + s][1]]),
                    [fr['hand_' + s][0][i] - fr['lowerarm_' + s][0][i] for i in range(3)])
    return abs(math.degrees(math.asin(sum(a * b for a, b in zip(fv, n)) / mr._norm(fv))))


def test_the_lever_is_raised_to_the_elbow_as_it_plays_at_any_alpha():
    """the carry bends the elbow 60 deg and the input straightens it past straight (-10): at alpha 1 the hinge plays
    it straight (lever 0), at alpha 0.5 it bends 25 deg. With the source's 13 deg elbow, a 90 deg twist handed off
    there would take the forearm 17 deg out of its hinge plane; raised to the played elbow's lever it stays in it, and
    at alpha 1 the forearm leaves it by no more than a quarter of the source's lever on the twist"""
    n = 24
    frames = bake(lambda f: {'upperarm_l': _rz(90.0 * f / (n - 1)), 'lowerarm_l': _rx(-10.0)}, n)
    carry = {b: _I3 for b in ARM}
    carry['lowerarm_l'] = _rx(60.0)
    m = mr.ArmSwing(frames, PARENTS, ROLES, carry)
    m.set_rules(ROLES, hinge='l')
    played = mr.played_flexion(m, ROLES, 'l')
    assert max(played) < 0.5
    lev = {k: mr.twist_lever(13.0, p) for k, p in zip(m.keys, played)}
    one = {k: 1.0 for k in m.keys}
    src = {k: 13.0 for k in m.keys}
    m.set_rules(ROLES, hinge='l', twist={'l': one}, lever={'l': lev}, source_flex={'l': src})
    half = m.frames_at(0.5)
    assert _off_plane(m, half[m.keys[-1]]) < 1e-6
    bound = math.degrees(math.radians(90.0) * math.sin(math.radians(13.0)) / 4.0)
    full = m.frames_at(1.0)
    assert max(_off_plane(m, full[k]) for k in m.keys) <= bound
    # without the raise (no source flexion given) the same lever breaks the hinge at alpha 0.5
    m.set_rules(ROLES, hinge='l', twist={'l': one}, lever={'l': lev})
    assert _off_plane(m, m.frames_at(0.5)[m.keys[-1]]) > 10.0


def test_the_hand_off_fades_out_before_the_swing_twist_split_turns_over():
    """a shoulder swinging 175 -> 183 deg off its carry, the elbow near straight: the split's twist jumps by a full
    turn through 180, and the hand-off would play that jump; past HANDOFF_SWING_DEG it hands nothing off"""
    angles = [175.0, 177.0, 179.0, 181.0, 183.0]
    frames = bake(lambda f: {'upperarm_l': _rx(angles[f]), 'lowerarm_l': _rx(3.0)}, len(angles))
    carry = {b: _I3 for b in ARM}
    carry['lowerarm_l'] = _rx(3.0)
    m = mr.ArmSwing(frames, PARENTS, ROLES, carry)
    keys = [str(f) for f in range(len(angles))]
    m.set_rules(ROLES, twist={'l': {k: 1.0 for k in keys}}, lever={'l': {k: 0.26 for k in keys}})
    assert mr.HANDOFF_SWING_DEG[1] < 175.0
    out = m.rotations(1.0)
    steps = [mr._rot_angle(ac.mat_mul(ac.matrix_from_quat(out['upperarm_l'][f + 1]),
                                      ac.transpose(ac.matrix_from_quat(out['upperarm_l'][f]))))
             for f in range(len(angles) - 1)]
    assert max(steps) < 2.0 + 1e-6
    # inside the fade the hand-off is partial and continuous: a 112.5 deg swing hands off half of it
    frames = bake(lambda f: {'upperarm_l': ac.mat_mul(_rx(112.5), _rz(20.0)), 'lowerarm_l': _rx(3.0)}, 1)
    m = mr.ArmSwing(frames, PARENTS, ROLES, carry)
    m.set_rules(ROLES, twist={'l': {'0': 1.0}}, lever={'l': {'0': 0.0}})
    assert abs(math.degrees(m._handoff_rad('0', 'upperarm_l', 1.0, None))) == pytest.approx(10.0, abs=1e-6)


def test_the_lever_is_the_target_elbow_over_the_source_and_meets_the_share_at_equal_bends():
    assert mr.twist_lever(20.0, 3.0) == pytest.approx(0.153, abs=1e-3)
    assert mr.twist_lever(13.3, 0.1) == pytest.approx(0.0076, abs=1e-3)       # Aurora's backswing end, 07_01
    assert mr.twist_lever(10.0, 50.0) == 1.0 and mr.twist_lever(30.0, 30.0) == 1.0
    assert mr.twist_lever(0.0, 5.0) == 1.0                                      # a straight source: nothing seen
    for s, t in ((15.0, 47.0), (20.0, 3.0), (40.0, 40.0), (5.0, 60.0)):
        a, b = math.sin(math.radians(s)), math.sin(math.radians(t))
        assert mr.twist_share(s, t) * mr.twist_lever(s, t) == pytest.approx(min(a / b, b / a))


def test_the_played_flexion_is_the_hinge_output_where_the_elbow_is_a_hinge():
    """the input passes 7.5 deg through straight (its unsigned flexion reads 7.5 the wrong way); the played elbow is
    the hinge's: never past straight, at or under the knee there"""
    frames, m = _elbow_model()
    m.set_rules(ROLES, hinge='lr')
    played = mr.played_flexion(m, ROLES, 'l')
    unsigned = mr.elbow_flexion(frames, m.keys, 'upperarm_l', 'lowerarm_l', 'hand_l')
    out = m.frames_at(1.0)
    for i, k in enumerate(m.keys):
        assert played[i] == pytest.approx(_signed(m, out[k], 'l'), abs=1e-6), k
    deepest = min(range(len(DELTAS)), key=lambda i: CARRY_FLEX - DELTAS[i])
    assert unsigned[deepest] == pytest.approx(7.5, abs=1e-6) and played[deepest] == pytest.approx(0.0, abs=1e-9)
    # no hinge on the arm: the input's unsigned flexion
    frames, m2 = _elbow_model()
    m2.set_rules(ROLES)
    assert mr.played_flexion(m2, ROLES, 'l') == pytest.approx(unsigned)


def test_the_motion_check_takes_the_hand_off_back_out():
    """the source is the input arm; the target hands its twist off: its upper arm row fails as it is and passes with
    the turns named"""
    frames, m = _straight_twist_model()
    src_pose = pose({'lowerarm_l': _rx(3.0)})
    m.set_rules(ROLES, twist={'l': {str(f): 1.0 for f in range(48)}}, lever={'l': {str(f): 0.1 for f in range(48)}})
    out = m.frames_at(1.0)
    turns = m.joint_turns(1.0)
    roles = [r for r in mr.ARM_DELTA if not r.startswith('hand')]
    segs = tuple('%s->%s' % s for s in mr.SEGMENTS if s[0].startswith(('clavicle', 'upperarm', 'lowerarm')))
    check = lambda tr: mr.motion_check(frames, out, src_pose, src_pose, ROLES, ROLES, 0.01, reported=segs,  # noqa
                                       delta_roles=roles, turns=tr)
    assert not check(None)['passed']
    r = check(turns)
    assert r['passed'] and max(v['max_deg'] for v in r['end_effectors'].values()) < 1e-6


def test_the_share_is_the_source_elbow_lever_over_the_target_and_never_above_one():
    assert mr.twist_share(10.0, 50.0) == pytest.approx(math.sin(math.radians(10.0)) / math.sin(math.radians(50.0)))
    assert mr.twist_share(15.0, 47.0) == pytest.approx(0.354, abs=1e-3)       # Grux's backswing end, 07_01
    assert mr.twist_share(50.0, 10.0) == 1.0 and mr.twist_share(30.0, 30.0) == 1.0
    assert mr.twist_share(0.0, 0.0) == 0.0                                      # nothing to see on either side
    assert mr.twist_share(5.0, 0.0) == 1.0                                      # a straight target: no lever

# --- the carry aim -----------------------------------------------------------------------------------------------

SWORD = {'bone': 'weapon_r', 'side': 'r', 'a': [0.0, 0.0, 0.0], 'b': [-70.0, 0.0, -70.0]}   # right and down


def test_the_aim_turns_the_prop_toward_forward_about_up_and_keeps_its_elevation():
    fr = pose({})
    up = [0.0, 0.0, 1.0]
    lat, fwd = mr.body_axes(fr, 'spine_03', ROLES, up)
    assert lat == pytest.approx([-1.0, 0.0, 0.0]) and fwd == pytest.approx([0.0, 1.0, 0.0])
    az, el = mr.prop_azimuth(fr, 'spine_03', SWORD, up, lat, fwd)
    assert az == pytest.approx(90.0) and el == pytest.approx(-45.0)
    q, rec = mr.carry_aim_turn(fr, 'spine_03', 'lowerarm_r', 'hand_r', [SWORD], ROLES, up, 30.0)
    assert rec['azimuth_before_deg'] == pytest.approx(90.0) and rec['azimuth_after_deg'] == pytest.approx(60.0)
    assert rec['elevation_after_deg'] == pytest.approx(-45.0)
    _, far = mr.carry_aim_turn(fr, 'spine_03', 'lowerarm_r', 'hand_r', [SWORD], ROLES, up, 200.0)
    assert far['turned_deg'] == pytest.approx(90.0) and far['azimuth_after_deg'] == pytest.approx(0.0, abs=1e-6)
    # on the model: the hand turned by Q in its parent's frame on every frame, the sword riding it
    frames = bake(lambda f: {'upperarm_r': _rx(10.0 * f)}, 4)
    m = mr.ArmSwing(frames, PARENTS, ROLES, {b: _I3 for b in ARM})
    m.set_rules(ROLES, aim={'r': q})
    out = m.frames_at(0.0)
    for k in out:
        assert mr.prop_azimuth(out[k], 'spine_03', SWORD, up, lat, fwd)[0] == pytest.approx(60.0)
    assert set(m.rotations(1.0)) == {'clavicle_r', 'upperarm_r', 'lowerarm_r', 'hand_r'}


def test_a_carry_entry_takes_an_aim_with_a_why():
    clip = '/Game/Idle'
    assert mr.carry_aim(clip) is None and mr.carry_aim(None) is None
    assert mr.carry_aim({'clip': clip, 'aim_deg': 30, 'why': 'w'}) == 30.0
    assert mr.carry_entry({'clip': clip, 'aim_deg': 30, 'why': 'w'}) == (clip, None)
    assert mr.carry_entry({'clip': clip, 'aim_deg': 30, 'arm_swing': 0.5, 'why': 'w'}) == (clip, 0.5)
    for bad in ({'clip': clip, 'aim_deg': 30}, {'clip': clip, 'aim_deg': 'x', 'why': 'w'},
                {'clip': clip, 'aim_deg': float('nan'), 'why': 'w'}, {'clip': clip, 'aim': 30, 'why': 'w'}):
        with pytest.raises(ValueError):
            mr.carry_aim(bad)
        with pytest.raises(ValueError):
            mr.carry_entry(bad)


def test_the_repo_carry_json_reads_for_every_hero():
    import json
    import os
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'Plugins', 'MotionTerminal', 'Tests', 'Mocap',
                        'carry.json')
    carry = {k: v for k, v in json.load(open(path, encoding='utf-8')).items() if k != 'about'}
    for hero, v in carry.items():
        clip, _ = mr.carry_entry(v)
        assert clip.startswith('/Game/'), hero
        a = mr.carry_aim(v)
        assert a is None or 0.0 < a <= 90.0, hero


# --- the motion check --------------------------------------------------------------------------------------------

def test_the_motion_check_takes_the_rule_turns_back_out_and_still_bands_the_swing():
    """The source's elbow swings -15..15 deg off its retarget pose; the target's retarget pose holds it at 7.5, so
    the bake passes straight and the hinge turns it back: its rows fail as they are and pass with the turns named; a
    wrong swing under them still fails."""
    src = _elbow_bake()
    src_pose = pose({'lowerarm_l': _rx(CARRY_FLEX), 'lowerarm_r': _rx(40.0)})
    frames, m = _elbow_model()
    m.set_rules(ROLES, hinge='lr', aim={'l': ac.quat_from_matrix(_rz(20.0))})
    out = m.frames_at(1.0)
    turns = m.joint_turns(1.0)
    assert set(turns) == {'lowerarm_l', 'hand_l'}
    roles = [r for r in mr.ARM_DELTA if not r.startswith('hand')]
    segs = tuple('%s->%s' % s for s in mr.SEGMENTS if s[0].startswith(('clavicle', 'upperarm', 'lowerarm')))
    check = lambda tgt, tr: mr.motion_check(src, tgt, src_pose, src_pose, ROLES, ROLES, 0.01, reported=segs,  # noqa
                                            delta_roles=roles, turns=tr)
    assert not check(out, None)['passed']
    r = check(out, turns)
    assert r['passed'] and max(v['max_deg'] for v in r['end_effectors'].values()) < 1e-6
    wrong = {k: v for k, v in turns.items() if k != 'hand_l'}
    assert not check(out, wrong)['end_effectors']['hand_l']['passed']


# --- the upper arm's own axis (round 15) -------------------------------------------------------------------------

def _axis_turn(axis, deg):
    n = math.sqrt(sum(c * c for c in axis))
    return mr._rodrigues([c / n for c in axis], math.radians(deg))


OWN = [0.0, 0.0, -1.0]                                                          # the upper arm's own axis (T)
SRC_AXIS = [0.0, math.sin(math.radians(20.0)), -math.cos(math.radians(20.0))]   # the performer's, 20 deg off it
CONE_TWIST = [40.0 * math.sin(2 * math.pi * f / 24) for f in range(24)]


def _same_rotation(a, b):
    return min(max(abs(x - y) for x, y in zip(a, b)), max(abs(x + y) for x, y in zip(a, b)))


def test_a_turn_about_the_source_axis_plays_about_the_upper_arms_own_and_a_swing_is_kept():
    twist = ac.quat_from_matrix(_axis_turn(SRC_AXIS, 40.0))
    assert _same_rotation(mr._reaxed(twist, SRC_AXIS, OWN), ac.quat_from_matrix(_axis_turn(OWN, 40.0))) < 1e-12
    swing = ac.quat_from_matrix(_rx(25.0))                  # about X, square to the source axis: no twist about it
    assert _same_rotation(mr._reaxed(swing, SRC_AXIS, OWN), swing) < 1e-12
    both = mr._qmul(swing, twist)                           # swing after twist: only the twist's axis moves
    assert _same_rotation(mr._reaxed(both, SRC_AXIS, OWN),
                          mr._qmul(swing, ac.quat_from_matrix(_axis_turn(OWN, 40.0)))) < 1e-12


def _cone_bake():
    """the left upper arm twisting +-40 deg about an axis 20 deg off its own (its elbow sweeps a cone), elbows at 30"""
    return bake(lambda f: {'upperarm_l': _axis_turn(SRC_AXIS, CONE_TWIST[f]), 'lowerarm_l': _rx(30.0),
                           'lowerarm_r': _rx(30.0)}, len(CONE_TWIST))


def test_the_upper_arm_twists_about_its_own_axis_instead_of_sweeping_a_cone():
    frames = _cone_bake()
    carry = {b: _I3 for b in ARM}
    carry.update(lowerarm_l=_rx(30.0), lowerarm_r=_rx(30.0))
    m = mr.ArmSwing(frames, PARENTS, ROLES, carry)

    def elbow_off(fr):                                      # the elbow's direction off the carry's, from the shoulder
        d = [fr['lowerarm_l'][0][i] - fr['upperarm_l'][0][i] for i in range(3)]
        return mr._vec_angle([c / 30.0 for c in d], OWN)
    assert max(elbow_off(frames[k]) for k in frames) > 13.0     # the cone: 2 asin(sin 20 sin 20) = 13.4 deg at 40
    m.set_rules(ROLES, align={'l': SRC_AXIS})
    out = m.frames_at(1.0)
    for f, tw in enumerate(CONE_TWIST):
        k = str(f)
        assert elbow_off(out[k]) < 1e-6, k                                 # the upper arm's direction stays put
        for ra, rb in zip(out[k]['upperarm_l'][1], _axis_turn(OWN, tw)):   # ...and twists by the input's angle
            assert list(ra) == pytest.approx(list(rb), abs=1e-9), k
        loc = ac.mat_mul(ac.transpose([list(r) for r in out[k]['upperarm_l'][1]]), [list(r) for r in out[k]['lowerarm_l'][1]])
        for ra, rb in zip(loc, _rx(30.0)):                                 # the elbow below it is the input's
            assert list(ra) == pytest.approx(list(rb), abs=1e-9), k
        for b in ('clavicle_r', 'upperarm_r', 'lowerarm_r', 'hand_r', 'weapon_r'):
            assert out[k][b] == frames[k][b]                               # the other arm: the bake's own
        for ra, rb in zip(out[k]['hand_l'][1], frames[k]['hand_l'][1]):    # the hand turns as the bake's: its own
            assert list(ra) == pytest.approx(list(rb), abs=1e-9), k        # delta (no twist read onto it)
    turns = m.joint_turns(1.0)
    assert set(turns) == {'upperarm_l', 'hand_l'}
    assert sorted(turns['upperarm_l'], key=int) == [str(f) for f, tw in enumerate(CONE_TWIST) if abs(tw) > 1e-9]
    assert set(m.rotations(1.0)) == {'clavicle_l', 'upperarm_l', 'lowerarm_l', 'hand_l'}
    m.set_rules(ROLES, align={'l': OWN})                                   # an axis that is the upper arm's: no rule
    assert m._align == {} and m.frames_at(1.0) == frames


def test_the_twist_share_reads_the_twist_about_the_upper_arms_own_axis():
    frames = _cone_bake()
    carry = {b: _I3 for b in ARM}
    carry.update(lowerarm_l=_rx(30.0), lowerarm_r=_rx(30.0))
    m = mr.ArmSwing(frames, PARENTS, ROLES, carry)
    half = {str(f): 0.5 for f in range(len(CONE_TWIST))}
    m.set_rules(ROLES, twist={'l': half}, align={'l': SRC_AXIS})
    out = m.frames_at(1.0)
    for f, tw in enumerate(CONE_TWIST):
        for ra, rb in zip(out[str(f)]['upperarm_l'][1], _axis_turn(OWN, 0.5 * tw)):
            assert list(ra) == pytest.approx(list(rb), abs=1e-9), f


def _one_to_one_source(frames):
    """the performer's humerus turned with the target's upper arm, as a ONE_TO_ONE chain does"""
    src = {}
    for k, fr in frames.items():
        p, rot = fr['upperarm_l']
        d = ac.mat_vec([list(r) for r in rot], SRC_AXIS)
        src[k] = {'lhumerus': (list(p), _I3), 'lradius': ([p[i] + 29.0 * d[i] for i in range(3)], _I3)}
    return src


def test_the_axis_comes_from_the_retarget_pair_of_poses_and_no_clip_moves_it():
    """T(k) = S(k) S_ref^-1 T_ref: the axis read off the two poses is the one every frame of the bake shows"""
    frames = _cone_bake()
    src = _one_to_one_source(frames)
    got = mr.pairing_axes(src['0'], frames['0'], ROLES, {'l'})
    assert got['l']['axis'] == pytest.approx(SRC_AXIS, abs=1e-9) and got['l']['reason'] is None
    assert got['r'] == {'axis': None, 'reason': 'the upper arm\'s chain is not ONE_TO_ONE'}
    per_frame = mr.source_axes(frames, src, ROLES)['l']
    assert per_frame['axis'] == pytest.approx(SRC_AXIS, abs=1e-9) and per_frame['spread_deg'] < 1e-6
    chk = mr.axis_check(got, frames, src, ROLES)['l']
    assert chk['bake_off_deg'] < 1e-6 and chk['axis'] == got['l']['axis']
    # a frame that does not follow the chain moves the bake's check, never the axis played
    p = src['5']['lhumerus'][0]
    src['5']['lradius'] = ([p[0] + 5.0, p[1], p[2] - 29.0], _I3)
    chk = mr.axis_check(got, frames, src, ROLES)['l']
    assert chk['axis'] == got['l']['axis'] and chk['bake_spread_deg'] > 5.0


def test_a_humerus_without_length_or_axes_that_cancel_give_no_axis_and_say_why():
    frames = _cone_bake()
    src = _one_to_one_source(frames)
    flat = {b: (list(src['0']['lhumerus'][0]), _I3) for b in ('lhumerus', 'lradius')}
    got = mr.pairing_axes(flat, frames['0'], ROLES, {'l'})['l']
    assert got == {'axis': None, 'reason': 'the source humerus has no length'}
    assert mr.source_axes({'0': frames['0']}, {'0': flat}, ROLES)['l']['axis'] is None
    two = {'0': frames['0'], '1': frames['0']}
    p = src['0']['lhumerus'][0]
    opp = {'0': {'lhumerus': (p, _I3), 'lradius': ([p[0], p[1], p[2] - 29.0], _I3)},
           '1': {'lhumerus': (p, _I3), 'lradius': ([p[0], p[1], p[2] + 29.0], _I3)}}
    assert mr.source_axes(two, opp, ROLES)['l'] == {'axis': None, 'spread_deg': None, 'frames': 2,
                                                     'reason': 'the per-frame axes cancel'}


def test_the_reading_fades_out_where_the_swing_twist_split_is_singular():
    eps = 1e-7
    src, own = [0.0, 0.0, 1.0], [0.0, math.sin(math.radians(20.0)), math.cos(math.radians(20.0))]
    q1, q2 = [eps, math.sqrt(1 - eps * eps), 0.0, 0.0], [0.0, math.sqrt(1 - eps * eps), 0.0, eps]
    assert _same_rotation(mr._reaxed(q1, src, own), mr._reaxed(q2, src, own)) < 1e-6      # was 40 deg apart
    assert mr._reaxed(q1, src, own) == q1                                    # a half-turn swing: played as given
    lo, hi = mr.HANDOFF_SWING_DEG
    # under the fade's start the full reading; inside it a part of it; the turn never jumps along a swing's sweep
    tw = ac.quat_from_matrix(_axis_turn(src, 40.0))
    prev, steps = None, []
    for deg in [x * 0.5 for x in range(0, 361)]:
        q = mr._qmul(ac.quat_from_matrix(_rx(deg)), tw)
        r = mr._reaxed(q, src, own)
        turn = mr._qmul(mr._qconj(q), r)
        if deg <= lo:
            full = mr._qmul(mr._qmul([math.cos(math.radians(20.0)), 0.0, 0.0, -math.sin(math.radians(20.0))],
                                     [math.cos(math.radians(20.0))] + [c * math.sin(math.radians(20.0)) for c in own]),
                            [1.0, 0.0, 0.0, 0.0])
            assert _same_rotation(turn, full) < 1e-9, deg
        if deg >= hi:
            assert _same_rotation(turn, [1.0, 0.0, 0.0, 0.0]) < 1e-9, deg
        if prev is not None:
            steps.append(mr._norm(mr._q_rotvec(mr._qmul(r, mr._qconj(prev)))))
        prev = r
    assert max(steps) < 3.0                                  # 0.5 deg of swing per step, the fade's slope on top


def test_the_written_keys_stay_continuous_through_a_half_turn_with_the_own_axis_read():
    angles = [80.0 + 2.0 * f for f in range(56)]              # the swing through the fade's band and the half turn
    frames = bake(lambda f: {'upperarm_l': ac.mat_mul(_rx(angles[f]), _axis_turn(SRC_AXIS, 30.0)),
                             'lowerarm_l': _rx(40.0)}, len(angles))
    carry = {b: _I3 for b in ARM}
    carry.update(lowerarm_l=_rx(40.0))
    m = mr.ArmSwing(frames, PARENTS, ROLES, carry)
    m.set_rules(ROLES, align={'l': SRC_AXIS})
    keys = m.rotations(1.0)['upperarm_l']
    steps = [mr._norm(mr._q_rotvec(mr._qmul(keys[f + 1], mr._qconj(keys[f])))) for f in range(len(angles) - 1)]
    assert max(steps) < 6.0                                  # 2 deg of input per frame; never the 40 deg jump
    for f in range(len(angles) - 1):
        assert sum(a * b for a, b in zip(keys[f], keys[f + 1])) > 0.0        # each key on its predecessor's side


def test_a_swing_carrying_a_twist_about_the_source_axis_keeps_the_swing_and_loses_the_cone():
    sw = [25.0 * math.sin(2 * math.pi * f / 24) for f in range(24)]          # about X, square to the source axis
    frames = bake(lambda f: {'upperarm_l': ac.mat_mul(_rx(sw[f]), _axis_turn(SRC_AXIS, CONE_TWIST[f])),
                             'lowerarm_l': _rx(30.0)}, 24)
    carry = {b: _I3 for b in ARM}
    carry.update(lowerarm_l=_rx(30.0))
    m = mr.ArmSwing(frames, PARENTS, ROLES, carry)
    m.set_rules(ROLES, align={'l': SRC_AXIS})
    out = m.frames_at(1.0)
    for f in range(24):
        want = ac.mat_mul(_rx(sw[f]), _axis_turn(OWN, CONE_TWIST[f]))
        for ra, rb in zip(out[str(f)]['upperarm_l'][1], want):
            assert list(ra) == pytest.approx(list(rb), abs=1e-9), f


def _all_rules_model():
    """the cone on the upper arm and the elbow passing straight below it: the own axis, the share, the hand-off, the
    hinge and an aim all act, at alpha 0.8, with a damped local on some frames"""
    n = 24
    frames = bake(lambda f: {'upperarm_l': _axis_turn(SRC_AXIS, CONE_TWIST[f]),
                             'lowerarm_l': _rx(CARRY_FLEX - 15.0 * math.cos(2 * math.pi * f / n))}, n)
    carry = {b: _I3 for b in ARM}
    carry.update(lowerarm_l=_rx(CARRY_FLEX))
    m = mr.ArmSwing(frames, PARENTS, ROLES, carry)
    keys = [str(f) for f in range(n)]
    m.set_rules(ROLES, hinge='l', twist={'l': {k: 0.6 for k in keys}}, aim={'l': ac.quat_from_matrix(_rz(15.0))},
                lever={'l': {k: 0.5 for k in keys}}, source_flex={'l': {k: 40.0 for k in keys}},
                align={'l': SRC_AXIS})
    m.whip = {'l': {k: (0.8, {'upperarm_l': ac.mat_mul(_axis_turn(SRC_AXIS, 0.7 * CONE_TWIST[int(k)]), _rx(2.0))})
                    for k in keys[5:9]}}
    return m, keys


def test_every_rule_taken_back_out_leaves_the_corrected_local_exactly_with_a_push_out_between():
    """review round 15: final = X (C L) on every bone, frame and rule mix, so the motion check's stripping leaves the
    push-out's own turn (was 6.6 deg off with the own axis under a 30 deg correction)"""
    m, keys = _all_rules_model()
    corr = {'l': {k: (ac.quat_from_matrix(_rx(30.0)), ac.quat_from_matrix(_rz(-12.0)), ac.quat_from_matrix(_rx(8.0)))
                 for k in keys}}
    for b in ('upperarm_l', 'lowerarm_l', 'hand_l'):
        for k in keys:
            got = {}
            final = m._local(k, b, 0.8, corr, got)
            m.rules = False
            bare = m._local(k, b, 0.8, corr)
            m.rules = True
            x = ac.matrix_from_quat(got[b]) if b in got else _I3
            left = ac.mat_mul(ac.mat_mul(ac.transpose(x), final), ac.transpose(bare))
            assert mr._rot_angle(left) < 1e-5, (b, k)            # acos's own noise near 1: ~1e-6
    assert {'upperarm_l', 'lowerarm_l', 'hand_l'} <= set(m.joint_turns(0.8, corr))


def test_the_record_s_parts_are_the_own_axis_and_the_share_apart():
    m, keys = _all_rules_model()
    for k in keys:
        p = {}
        m._local(k, 'upperarm_l', 0.8, None, parts=p)
        tw = m._twist_now(k, 'upperarm_l', 0.8)
        assert p.get('share', 0.0) == pytest.approx(abs(math.degrees(0.4 * tw)), abs=1e-9), k
        assert (p.get('align', 0.0) > 1e-6) == (abs(CONE_TWIST[int(k)]) > 1e-9), k


# --- the reading against the retarget's: every bound, per arm ------------------------------------------------------

def _arm_rec(clear=None, whip_unmet=False, whip_after=1, travel_over=0.0, lift_over=0.0, jerk=0.94):
    a = {'feasible': clear is None, 'push': {'min_over_allowance_cm': 1.0 if clear is None else -clear},
         'travel': {'passed': travel_over <= 0, 'after_cm': 10.0 + travel_over, 'budget_cm': 10.0},
         'lift': {'passed': lift_over <= 0, 'after_deg': 30.0 + lift_over, 'bound_deg': 30.0},
         'jerk': {'of_band': jerk, 'frame': 352, 'frames_over': 1 if jerk > 1.0 else 0},
         'rules': {}}
    w = {'whip_unmet': whip_unmet, 'run_after': mr.WHIP_DAMP_RUN + (2 if whip_unmet else 0),
         'after_push': {'run': whip_after}}
    return a, w


def test_the_score_reads_every_bound_the_stage_holds_an_arm_to():
    a, w = _arm_rec(clear=0.4, whip_unmet=True, whip_after=3, travel_over=2.5, lift_over=1.25, jerk=1.0063)
    got = mr.arm_score({'arms': {'l': a}, 'whip': {'arms': {'l': w}}}, 'l')
    assert got == {'clearance_cm': 0.4, 'whip_run': 2, 'whip_after_push': 3 - mr.WHIP_DAMP_RUN, 'travel_cm': 2.5,
                   'lift_deg': 1.25, 'jerk_of_band': 0.0063}
    a, w = _arm_rec()
    assert mr._misses(mr.arm_score({'arms': {'l': a}, 'whip': {'arms': {'l': w}}}, 'l')) == 0
    assert mr._better({'x': 0, 'y': 1}, {'x': 1, 'y': 1}) and not mr._better({'x': 1, 'y': 0}, {'x': 0, 'y': 1})
    assert mr._better({'x': 0.2}, {'x': 0.4}) and not mr._better({'x': 0.4}, {'x': 0.4})


def _coupled(spec):
    """an _arm_swing stand-in with the real record layout: spec(axes) -> {side: _arm_rec kwargs}; the arms read about
    their own axis are the sides whose given axis is not None"""
    calls = []

    def run(*a, source_axis=None, **kw):
        axes = {s for s, v in (source_axis or {}).items() if v.get('axis') is not None}
        calls.append(sorted(axes))
        arms, whip = {}, {}
        for s, k in spec(axes).items():
            arms[s], whip[s] = _arm_rec(**k)
            if s in (source_axis or {}):
                arms[s]['rules']['align'] = {'applied': s in axes, 'axis_off_deg': 20.0}
        return {'arms': arms, 'whip': {'arms': whip}}, object()
    return run, calls


AXES = {'l': {'axis': OWN, 'reason': None}, 'r': {'axis': OWN, 'reason': None}}


def _swing(monkeypatch, spec):
    run, calls = _coupled(spec)
    monkeypatch.setattr(mr, '_arm_swing', run)
    rec, _ = mr.arm_swing(None, None, None, None, None, None, None, 1.0, source_axis=AXES)
    return rec, calls


def test_a_clean_reading_runs_once_and_says_so(monkeypatch):
    rec, calls = _swing(monkeypatch, lambda axes: {'l': {}, 'r': {}})
    assert calls == [['l', 'r']]
    al = rec['arms']['l']['rules']['align']
    assert al['applied'] and al['kept'] == 'own_axis' and al['scores']['as_retargeted'] is None


def test_each_arm_keeps_the_reading_unless_the_retarget_s_is_strictly_better_for_it(monkeypatch):
    # the left arm reaches the body read about its own axis; the right is clean either way: the mix keeps the right's
    rec, calls = _swing(monkeypatch, lambda axes: {'l': {'clear': 0.4} if 'l' in axes else {}, 'r': {}})
    assert calls == [['l', 'r'], [], ['r']]
    l, r = rec['arms']['l']['rules']['align'], rec['arms']['r']['rules']['align']
    assert (l['applied'], l['kept'], r['applied'], r['kept']) == (False, 'as_retargeted', True, 'own_axis')
    assert l['scores']['own_axis']['clearance_cm'] == 0.4 and l['scores']['as_retargeted']['clearance_cm'] == 0.0
    assert 'mixed' in l['scores'] and rec['align_runs'][-1]['own_axis'] == ['r']


def test_an_arm_over_the_run_s_jerk_band_only_when_read_takes_the_retarget_s_reading(monkeypatch):
    """round 16, the 93_03 Charleston bake: Aurora's empty left hand read about its own axis turned 1.0063x as hard as
    the run's weapon jerk row allows (0.9444x as retargeted) and the run failed; the comparison did not score it"""
    rec, calls = _swing(monkeypatch, lambda axes: {'l': {'jerk': 1.0063} if 'l' in axes else {}, 'r': {}})
    assert calls == [['l', 'r'], [], ['r']]
    al = rec['arms']['l']['rules']['align']
    assert not al['applied'] and al['kept'] == 'as_retargeted'
    assert al['scores']['own_axis']['jerk_of_band'] == 0.0063 and al['scores']['as_retargeted']['jerk_of_band'] == 0.0


def test_a_whip_left_over_only_after_the_push_out_still_counts(monkeypatch):
    rec, calls = _swing(monkeypatch, lambda axes: {'l': {'whip_after': 3} if 'l' in axes else {}, 'r': {}})
    assert calls == [['l', 'r'], [], ['r']] and not rec['arms']['l']['rules']['align']['applied']


def test_a_mix_that_breaks_the_other_arm_is_rejected_for_the_better_whole_run(monkeypatch):
    # the left's reading puts the right arm's weapon into the body; alone the left is clean either way, so it keeps
    # the reading, the right does not: the mix still breaks the right, so the whole retarget's run is kept
    rec, calls = _swing(monkeypatch, lambda axes: {'l': {}, 'r': {'clear': 0.3} if 'l' in axes else {}})
    assert calls == [['l', 'r'], [], ['l']]
    assert rec['align_runs'][-1].get('rejected')
    assert not rec['arms']['l']['rules']['align']['applied'] and not rec['arms']['r']['rules']['align']['applied']
    assert rec['arms']['r']['feasible']


def test_a_failure_the_reading_did_not_cause_keeps_the_reading(monkeypatch):
    rec, calls = _swing(monkeypatch, lambda axes: {'l': {'clear': 0.4}, 'r': {}})
    assert calls == [['l', 'r'], []]
    al = rec['arms']['l']['rules']['align']
    assert al['applied'] and al['kept'] == 'own_axis' and al['scores']['as_retargeted']['clearance_cm'] == 0.4


# --- the whip span at the take's end -----------------------------------------------------------------------------

def test_a_span_ending_within_a_reversal_gap_of_the_take_end_is_carried_to_it():
    def run(*peaks):
        return list(zip(peaks, peaks[1:]))
    fs = 120.0
    m = [{'_runs': [run(10, 40, 70, 100)]}]
    gap = int(mr.WHIP_GAP_S * fs)
    assert mr.whip_spans(m, 1, fs) == [(40, 100)]
    assert mr.whip_spans(m, 1, fs, 100 + gap) == [(40, 100 + gap - 1)]       # 0.59 s short of the end: carried
    assert mr.whip_spans(m, 1, fs, 101 + gap) == [(40, 100)]                 # 0.6 s: released as before


# --- the rules' consistency (round 8) --------------------------------------------------------------

def test_an_aim_that_turns_nothing_leaves_the_arm_untouched():
    frames = bake(lambda f: {'upperarm_r': _rx(10.0 * f)}, 4)
    m = mr.ArmSwing(frames, PARENTS, ROLES, {b: _I3 for b in ARM})
    m.set_rules(ROLES, aim={'r': [1.0, 0.0, 0.0, 0.0]})
    assert m._aim == {} and m.rotations(1.0) == {} and m.frames_at(1.0) == frames


def test_the_written_keys_are_the_played_arm_through_a_half_turn_with_a_twist_share():
    """a shoulder swinging 175 -> 183 deg (its delta through a half turn) with a twist on one frame: every written
    key is the local the model plays, never the other hemisphere's 180 deg flip"""
    angles = [175.0, 177.0, 179.0, 181.0, 183.0]
    frames = bake(lambda f: {'upperarm_l': ac.mat_mul(_rx(angles[f]), _rz(6.0 if f == 0 else 0.0)),
                             'lowerarm_l': _rx(40.0)}, len(angles))
    carry = {b: _I3 for b in ARM}
    carry['lowerarm_l'] = _rx(40.0)
    m = mr.ArmSwing(frames, PARENTS, ROLES, carry)
    m.set_rules(ROLES, twist={'l': {str(f): 0.5 for f in range(len(angles))}})
    played = m.frames_at(1.0)
    keys = m.rotations(1.0)
    for f in range(len(angles)):
        k = str(f)
        loc = ac.mat_mul(ac.transpose([list(r) for r in played[k]['clavicle_l'][1]]),
                         [list(r) for r in played[k]['upperarm_l'][1]])
        assert mr._rot_angle(ac.mat_mul(ac.matrix_from_quat(keys['upperarm_l'][f]), ac.transpose(loc))) < 1e-4, k
        if f:                                                    # no twist off the input there: the input's arm
            assert played[k]['lowerarm_l'][0] == pytest.approx(frames[k]['lowerarm_l'][0], abs=1e-9)


def test_a_damped_arm_with_an_aim_is_measured_as_it_ships():
    """damp_whip with the rules on: the aim is taken out of the locals it damps and put back on top, so its record's
    run is the run of the arm as it plays (aim included) and the aim is applied once"""
    import test_mocap_whip as W
    frames = W.bake(W.back_and_forth())
    q = ac.quat_from_matrix(_rz(25.0))
    plain, aimed = W._model(frames), W._model(frames)
    aimed.set_rules(W.ROLES, aim={'l': q})
    rec = mr.damp_whip(aimed, 1.0, W.PROPS, W.DT)['arms']['l']
    assert rec['damped'] and rec['run_after'] <= mr.WHIP_DAMP_RUN
    shipped = aimed.frames_at(1.0)
    assert mr.whip_measure(shipped, aimed.keys, W.PROPS[0], 'spine_03', W.DT)['run'] == rec['run_after']
    # the hand's local on every frame, damped or not, is the aim once on top of the aim-free arm's
    mr.damp_whip(plain, 1.0, W.PROPS, W.DT)
    saved = aimed._aim
    aimed._aim = {}
    free = aimed.frames_at(1.0)
    aimed._aim = saved
    Q = ac.matrix_from_quat(q)
    for k in ('0', '200', '300'):
        loc = lambda fr: ac.mat_mul(ac.transpose([list(r) for r in fr['lowerarm_l'][1]]),  # noqa: E731
                                    [list(r) for r in fr['hand_l'][1]])
        assert mr._rot_angle(ac.mat_mul(loc(shipped[k]), ac.transpose(ac.mat_mul(Q, loc(free[k]))))) < 1e-4, k   # acos's floor

def test_a_forearm_turned_out_of_its_hinge_plane_is_taken_back_into_it():
    """the carry bends the elbow about X; the input's forearm turns about Y as well (the retarget copying a turn about
    axes that are not the hinge's): the forearm is put back in the plane at its in-plane flexion, by the shortest turn"""
    ys = [20.0 * math.sin(2 * math.pi * f / 24) for f in range(24)]
    frames = bake(lambda f: {'lowerarm_l': ac.mat_mul(_rx(30.0), ac.axis_rotation('y', ys[f]))}, 24)
    carry = {b: _I3 for b in ARM}
    carry['lowerarm_l'] = _rx(30.0)
    m = mr.ArmSwing(frames, PARENTS, ROLES, carry)
    m.set_rules(ROLES, hinge='l')
    out = m.frames_at(1.0)
    n, _ = m.hinge_plane('l', ROLES)
    for f in range(24):
        k = str(f)
        for fr, check in ((frames[k], False), (out[k], True)):
            ps = fr['upperarm_l'][1]
            fv = ac.mat_vec(ac.transpose([list(r) for r in ps]),
                            [fr['hand_l'][0][i] - fr['lowerarm_l'][0][i] for i in range(3)])
            off = math.degrees(math.asin(sum(a * b for a, b in zip(fv, n)) / mr._norm(fv)))
            if check:
                assert abs(off) < 1e-6, k
            elif abs(ys[f]) > 5:
                assert abs(off) > 3.0, k                    # the input really leaves the plane
        loc_in = ac.mat_mul(ac.transpose([list(r) for r in frames[k]['upperarm_l'][1]]),
                            [list(r) for r in frames[k]['lowerarm_l'][1]])
        assert _signed(m, out[k], 'l') == pytest.approx(m.flexion(k, 'lowerarm_l', loc_in)[0], abs=1e-6)

def test_a_fast_elbow_eased_over_its_whole_overshoot_turns_the_hand_no_harder_than_the_input():
    """the 93_03 real bake (round 8): Aurora's left elbow, carry 23 deg, passes 24 deg through straight at speed; a
    5 deg knee stopped it there 1.35x harder than the run's jerk gate allows (weapon_jerk, the empty hand). The knee is
    the arm's deepest overshoot, no wider than its carry: the hand's turn accelerates no more than the input's x 1.5
    (the gate's gain), where a 5 deg knee breaks that"""
    n, hz = 120, 1.5
    flex = [23.0 - 47.0 * (1.0 - math.cos(2 * math.pi * hz * f / 120.0)) / 2.0 for f in range(n)]
    frames = bake(lambda f: {'lowerarm_l': _rx(flex[f])}, n)
    carry = {b: _I3 for b in ARM}
    carry['lowerarm_l'] = _rx(23.0)
    m = mr.ArmSwing(frames, PARENTS, ROLES, carry)
    m.set_rules(ROLES, hinge='l')
    assert m._hinge['lowerarm_l'][2] == pytest.approx(23.0, abs=1e-6)     # min(overshoot 24, carry 23)
    keys = m.keys
    acc = lambda fr: max(mr.piece_accel(fr, keys, 'hand_l', 'spine_03', 1 / 120.0))      # noqa: E731
    a_in = acc(frames)
    assert acc(m.frames_at(1.0)) <= 1.5 * a_in
    n_, hand, _, depth = m._hinge['lowerarm_l']
    m._hinge['lowerarm_l'] = (n_, hand, mr.ELBOW_KNEE_DEG, depth)
    assert acc(m.frames_at(1.0)) > 1.5 * a_in                                 # the narrow knee: the failure
    # an elbow that never passes straight keeps the 5 deg knee (and is untouched above it)
    _, m2 = _elbow_model()
    m2.set_rules(ROLES, hinge='lr')
    assert m2._hinge['lowerarm_r'][2] == mr.ELBOW_KNEE_DEG

def test_the_hinge_map_meets_the_input_at_the_knee_and_reaches_straight_flat_at_the_deepest_pass():
    knee, depth, h = 23.0, 24.0, 1e-6
    assert mr.hinge_map(30.0, knee, depth) == 30.0
    assert mr.hinge_map(knee, knee, depth) == pytest.approx(knee)
    assert (mr.hinge_map(knee, knee, depth) - mr.hinge_map(knee - h, knee, depth)) / h == pytest.approx(1.0, abs=1e-4)
    assert mr.hinge_map(-depth, knee, depth) == pytest.approx(0.0, abs=1e-12)
    assert (mr.hinge_map(-depth + h, knee, depth) - mr.hinge_map(-depth, knee, depth)) / h == pytest.approx(0.0, abs=1e-4)
    assert mr.hinge_map(-40.0, knee, depth) == 0.0                       # deeper than the input went: held straight
    grid = [-depth + i * (knee + depth) / 200.0 for i in range(201)]
    vals = [mr.hinge_map(x, knee, depth) for x in grid]
    assert all(b >= a for a, b in zip(vals, vals[1:])) and min(vals) >= 0.0
    # its curvature is about half the exponential's at the knee (1 / knee)
    curv = max(abs(mr.hinge_map(x + 0.01, knee, depth) - 2 * mr.hinge_map(x, knee, depth)
                   + mr.hinge_map(x - 0.01, knee, depth)) / 1e-4 for x in grid[1:-1])
    assert curv < 0.6 / knee
    # a pass more than twice the knee deep, or none: the exponential, never 0
    assert mr.hinge_map(-30.0, 5.0, 30.0) == pytest.approx(5.0 * math.exp(-7.0))
    assert mr.hinge_map(2.0, 5.0, 0.0) == pytest.approx(5.0 * math.exp(-0.6))


# --- the hand's own delta (round 19) -------------------------------------------------------------------------------

SLIDE = [45.0 * math.sin(2 * math.pi * f / 24) ** 3 for f in range(24)]   # the twist the fit slides, in bursts


def _slide_bake(slide=True, axis=OWN):
    """the left upper arm swinging about X and twisting about `axis` in bursts (the performer's humerus axis), the
    elbow bent 50 deg, and the hand rolled back by the same twist (the CMU fit near a straight elbow): the hand's own
    turn carries none of it"""
    def local(f):
        tw = SLIDE[f] if slide else 0.0
        fore = _rx(50.0)
        back = ac.mat_mul(ac.mat_mul(ac.transpose(fore), _axis_turn(axis, -tw)), fore)   # F^-1 Tw^-1 F
        return {'upperarm_l': ac.mat_mul(_rx(SWINGX[2 * f]), _axis_turn(axis, tw)), 'lowerarm_l': fore,
                'hand_l': back}
    frames = bake(local, len(SLIDE))
    carry = {b: _I3 for b in ARM}
    carry['lowerarm_l'] = _rx(50.0)
    return frames, mr.ArmSwing(frames, PARENTS, ROLES, carry)


def _turn_between(a, b):
    return mr._rot_angle(ac.mat_mul([list(r) for r in a], ac.transpose([list(r) for r in b])))


@pytest.mark.parametrize('axis, e, aim, least', [(OWN, 1.0, None, 20.0), (SRC_AXIS, 0.26, None, 3.0),
                                                 (SRC_AXIS, 0.26, 30.0, 3.0)])
def test_the_hand_turns_with_none_of_a_twist_its_wrist_undid_at_any_share_and_distal_amount(axis, e, aim, least):
    """the 07_01 walk: the share plays the upper arm's twist at w (Grux's right), and with the own axis read and the
    distal share at e (Grux's left), with a carry aim on top; the hand then turns exactly as the arm without the twist
    does, its place still the share's"""
    frames, m = _slide_bake(axis=axis)
    assert max(_turn_between(frames[k]['hand_l'][1], _slide_bake(False)[0][k]['hand_l'][1]) for k in frames) < 1e-5
    w = {k: 0.3 for k in frames}
    align = {'l': axis} if axis is not OWN else None
    aim_q = {'l': ac.quat_from_matrix(_rx(aim))} if aim else None
    m.set_rules(ROLES, twist={'l': w}, align=align, aim=aim_q)
    m.distal['l'] = e
    _, plain = _slide_bake(False)                         # the same swing, no twist: the hand's turn as it should be
    plain.set_rules(ROLES, twist={'l': w}, align=align, aim=aim_q)
    plain.distal['l'] = e
    keys = m.rotations(1.0)['hand_l']                      # the keys written are the frames played, every frame
    out = m.frames_at(1.0)
    for k in frames:
        loc = ac.mat_mul(ac.transpose([list(r) for r in out[k]['lowerarm_l'][1]]), [list(r) for r in out[k]['hand_l'][1]])
        assert _turn_between(loc, ac.matrix_from_quat(keys[int(k)])) < 1e-5, k
    out, want = m.frames_at(1.0), plain.frames_at(1.0)
    saved, m._exch = m._exch, {}                          # the stage before: the hand plays its counter-roll at e
    before = m.frames_at(1.0)
    m._exch = saved
    worst = 0.0
    for k in frames:
        for ra, rb in zip(out[k]['hand_l'][1], want[k]['hand_l'][1]):
            assert list(ra) == pytest.approx(list(rb), abs=1e-9), k
        assert out[k]['hand_l'][0] == pytest.approx(before[k]['hand_l'][0], abs=1e-9)    # the share's place
        assert _twist_of(out[k]) == pytest.approx(0.3 * SLIDE[int(k)], abs=1e-6)          # the share's twist
        worst = max(worst, _turn_between(before[k]['hand_l'][1], want[k]['hand_l'][1]))
    assert worst > least                                  # before: the counter-roll undid a twist no longer there
    assert 'hand_l' in m.joint_turns(1.0)


def test_the_hand_s_own_delta_is_the_bake_s_hand_where_nothing_changes_the_twist():
    frames, m = _slide_bake()
    m.set_rules(ROLES, twist={'l': {k: 1.0 for k in frames}})
    for k in frames:
        assert m._hand_parts(k, 'hand_l', 1.0, 1.0, None) == (None, None), k
        for ra, rb in zip(m._local(k, 'hand_l', 1.0), m.baked_q_m(k, 'hand_l')):
            assert list(ra) == pytest.approx(list(rb), abs=1e-12), k
    assert m.rotations(1.0) == {} and m.frames_at(1.0) == frames


def test_the_hand_s_own_delta_is_the_bake_s_where_the_own_axis_has_faded_out_near_a_half_turn():
    """the own axis reads no twist past HANDOFF_SWING_DEG of swing; the hand's own delta reads the same split there,
    so it turns nothing on such a frame (no frame the stage leaves as the bake's gets a hand key it does not play)"""
    n = 12
    sw = [120.0 + 50.0 * f / (n - 1) for f in range(n)]        # 120 .. 170 deg of swing about X, square to both axes
    frames = bake(lambda f: {'upperarm_l': ac.mat_mul(_rx(sw[f]), _axis_turn(SRC_AXIS, 20.0)), 'lowerarm_l': _rx(30.0),
                             'hand_l': ac.mat_mul(ac.mat_mul(ac.transpose(_rx(30.0)), _axis_turn(SRC_AXIS, -20.0)),
                                                  _rx(30.0))}, n)
    carry = {b: _I3 for b in ARM}
    carry['lowerarm_l'] = _rx(30.0)
    m = mr.ArmSwing(frames, PARENTS, ROLES, carry)
    m.set_rules(ROLES, align={'l': SRC_AXIS})
    past = [str(f) for f in range(n) if sw[f] >= mr.HANDOFF_SWING_DEG[1] + 1e-9]
    assert past
    for k in past:
        assert ('l', k) not in m._need
        assert m._hand_parts(k, 'hand_l', 1.0, 1.0, None) == (None, None), k
    out, keys = m.frames_at(1.0), m.rotations(1.0)
    for k in frames:                                            # what is written is what is played, every frame
        loc = ac.mat_mul(ac.transpose([list(r) for r in out[k]['lowerarm_l'][1]]), [list(r) for r in out[k]['hand_l'][1]])
        assert _turn_between(loc, ac.matrix_from_quat(keys['hand_l'][int(k)])) < 1e-5, k