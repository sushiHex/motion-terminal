"""Review of 451a069 (the rest pair always on, the shoulder push frame by frame): the gate reads the absolute margin
against the bake the pair before the swing would have made; the swing only where the push runs; the pair settles per
arm on the pose that ships, or that arm is not swung; a free arm not retargeted ONE_TO_ONE is refused with the push
on. (The push's rate and its short frames are test_mocap_facing's.) The synthetic body is test_mocap_free_arm's."""
import argparse
import itertools
import math

import pytest

import acclaim as ac
import mocap_retarget as mr
import mocap_retarget_run as run
from test_mocap_free_arm import (DT, ORDER, PAIR_N, PARENTS, ROLES, _KeyedOps, _pair_face, _pair_play, _pair_source,
                                 _profile, _ref)


def _world():
    src_ref, neutral, frames = _pair_source()
    return src_ref, neutral, frames, _ref(25.0, apose_deg=45.0, elbow_deg=12.0), _profile()


def _pair(face, sides=('l', 'r'), **kw):
    src_ref, neutral, frames, tgt_ref, prof = _world()
    out = run.arm_rest_pair(src_ref, PARENTS, ORDER, neutral, 0.0, 'pelvis', ROLES, tgt_ref, PARENTS, ORDER, ROLES,
                            {}, prof, list(sides), face, **kw)
    return (src_ref, neutral, frames, tgt_ref, prof) + tuple(out)


def _args(**kw):
    return argparse.Namespace(**dict({'arm_shoulder': True}, **kw))


def _hinge(frames):
    return mr.source_elbow_hinge(frames, ROLES, PARENTS, sorted(frames, key=int), ['l', 'r'])


# --- 1. the reference: the bake the pair before the swing would have made ------------------------------------------

@pytest.mark.parametrize('n_local', [[1.0, 0.0, 0.0], None])
def test_the_shipped_estimate_is_the_bake_the_pair_before_the_swing_makes(n_local):
    face = _pair_face(n_local) if n_local else (lambda pose: (None, None))
    src_ref, neutral, frames, tgt_ref, prof, src_off, src_pose, offs, arms, frec, prec = _pair(face)
    assert prec['swung'] == ['l', 'r'] and set(prec['shipped_shift']) == {'l', 'r'}
    played = _pair_play(frames, src_pose, tgt_ref, mr.pose_globals(tgt_ref, PARENTS, ORDER, offs))
    # the pair before the swing: the neutral, and the rest the facing read on it asks for, before its facing
    before = mr.pose_globals(src_ref, PARENTS, ORDER, neutral)
    facing = face(before)[0]
    first, farms = mr.free_arm_offsets(tgt_ref, PARENTS, ORDER, ROLES, {}, prof, ['l', 'r'], facing)
    for s in 'lr':
        u = (farms[s].get('facing') or {}).get('unfaced_local_q')
        if n_local:
            assert u                                        # faced: the reference is before the facing too
        if u:
            first = dict(first, **mr.arm_pose_offsets(tgt_ref, {b: ac.matrix_from_quat(q) for b, q in u.items()}))
    shipped = _pair_play(frames, before, tgt_ref, mr.pose_globals(tgt_ref, PARENTS, ORDER, first))
    for s in 'lr':
        est = mr.pair_estimate(played, PARENTS, ROLES, s, prec['shipped_shift'][s])
        chain = mr.chain_bones('upperarm_' + s, 'hand_' + s, PARENTS)
        for k in frames:
            for b in chain:                                 # the ONE_TO_ONE chain: exact
                assert est[k][b][0] == pytest.approx(list(shipped[k][b][0]), abs=1e-9), (s, k, b)
                assert mr._rot_angle(ac.mat_mul(est[k][b][1], ac.transpose(shipped[k][b][1]))) < 1e-5, (s, k, b)
        # and it is not the swung bake: the swing moved the arm
        assert max(mr._norm([played[k]['hand_' + s][0][i] - shipped[k]['hand_' + s][0][i] for i in range(3)])
                   for k in frames) > 1.0


def test_the_stage_keeps_to_the_shipped_reference_and_gates_the_absolute_margin():
    src_ref, neutral, frames, tgt_ref, prof, src_off, src_pose, offs, arms, frec, prec = _pair(
        _pair_face([1.0, 0.0, 0.0]))
    tgt_pose = mr.pose_globals(tgt_ref, PARENTS, ORDER, offs)
    played = _pair_play(frames, src_pose, tgt_ref, tgt_pose)
    rest_local = {b: mr._local_rot(tgt_pose, b, PARENTS) for b in mr.arm_bones(ROLES, PARENTS)}
    flex = _hinge(frames)
    seen = []
    real = mr.pair_estimate

    def spy(*a, **k):
        seen.append(a[3])
        return real(*a, **k)
    mr_pair = mr.pair_estimate
    try:
        mr.pair_estimate = spy
        model, rec = mr.free_arm_align(played, PARENTS, ROLES, rest_local, {}, ['l', 'r'], profile=prof,
                                       source_flex=flex, dt=DT, shoulder={'l', 'r'}, shipped=prec['shipped_shift'])
    finally:
        mr.pair_estimate = mr_pair
    assert sorted(seen) == ['l', 'r']                       # the reference is the shipped estimate, per arm
    body = mr._body_only(prof)
    out = model.frames_at({'l': 1.0, 'r': 1.0}, corr=model.corr)
    for s in 'lr':
        clr = rec[s]['clearance']
        now = mr.arm_body_clearance(out, PARENTS, ROLES, body, s)
        assert clr['under_margin'] == sorted((k for k in now if now[k][0] < 1.0), key=int)
        assert clr['below_floor'] == {} and clr['problems'] == []
        assert all(now[k][0] >= 1.0 for k in now), s        # no tolerance: none under the margin
    # what landed, read the same way: the landed check's reference is the shipped estimate, the margin absolute
    model.sent_keys = None
    got = run.free_arm_check({'applied': False, 'arms': rec}, model, out, prof, ROLES, shipped=prec['shipped_shift'],
                             swung={'l', 'r'})
    assert got['passed'], got['problems']
    assert {lc['reference'] for lc in got['landed_clearance'].values()} == {'shipped_estimate'}
    # a hand put a hair under the margin on what landed fails, frame and depth named
    k = min(now, key=lambda j: now[j][0])
    moved = dict(out)
    shift = None
    hand, pelvis = out[k]['hand_r'][0], out[k]['pelvis'][0]
    to = [pelvis[0] - hand[0], pelvis[1] - hand[1], 0.0]
    to = [c / mr._norm(to) for c in to]
    for step in range(1, 4000):                             # the hand walked toward the hips until it is under
        trial = dict(out[k])
        for b in mr._below(PARENTS, 'hand_r', list(out[k])):
            trial[b] = ([out[k][b][0][i] + 0.005 * step * to[i] for i in range(3)], out[k][b][1])
        g = mr.arm_body_clearance({k: trial}, PARENTS, ROLES, body, 'r')[k][0]
        if g < 1.0:
            moved[k], shift = trial, g
            break
    assert shift is not None
    bad = run.free_arm_check({'applied': False, 'arms': rec}, model, moved, prof, ROLES, shipped=prec['shipped_shift'],
                             swung={'l', 'r'})
    assert not bad['passed'] and any(mr.FREE_ARM_UNDER_MARGIN in p and ('%s %.4f cm under' % (k, 1.0 - shift)) in p
                                     for p in bad['problems'])


def _staged():
    src_ref, neutral, frames, tgt_ref, prof, src_off, src_pose, offs, arms, frec, prec = _pair(
        _pair_face([1.0, 0.0, 0.0]))
    tgt_pose = mr.pose_globals(tgt_ref, PARENTS, ORDER, offs)
    played = _pair_play(frames, src_pose, tgt_ref, tgt_pose)
    rest_local = {b: mr._local_rot(tgt_pose, b, PARENTS) for b in mr.arm_bones(ROLES, PARENTS)}
    model, rec = mr.free_arm_align(played, PARENTS, ROLES, rest_local, {}, ['l', 'r'], profile=prof,
                                   source_flex=_hinge(frames), dt=DT, shoulder={'l', 'r'},
                                   shipped=prec['shipped_shift'])
    model.sent_keys = None
    return prof, prec, model, rec, model.frames_at({'l': 1.0, 'r': 1.0}, corr=model.corr)


def test_a_swung_arm_with_no_reference_for_the_bake_before_the_swing_fails():
    prof, prec, model, rec, out = _staged()
    got = run.free_arm_check({'applied': False, 'arms': rec}, model, out, prof, ROLES,
                             shipped={'r': prec['shipped_shift']['r']}, swung={'l', 'r'})
    assert not got['passed'] and any(p.startswith('free arm l: %s, swung with no reference' % mr.ARM_UNMEASURED)
                                     for p in got['problems'])
    assert not any(p.startswith('free arm r: %s, swung' % mr.ARM_UNMEASURED) for p in got['problems'])


def test_the_push_steps_are_read_again_on_what_landed():
    prof, prec, model, rec, out = _staged()
    ok = run.free_arm_check({'applied': False, 'arms': rec}, model, out, prof, ROLES, shipped=prec['shipped_shift'],
                            swung={'l', 'r'})
    assert ok['passed'], ok['problems']
    assert ok['landed_clearance']['l']['shoulder_step'] is not None
    # the left arm as landed turned 0.5 deg more at its shoulder on one frame than the plan had (what the engine's
    # storage of a key can do): a step the bound does not allow, or a turn off the push's axis, named on what landed
    k = model.keys[len(model.keys) // 2]
    fr = dict(out[k])
    o = fr['upperarm_l'][0]
    turn = mr._axis_angle_q([0.0, 0.6, 0.8], math.radians(0.5))
    R = ac.matrix_from_quat(turn)
    for b in mr._below(PARENTS, 'upperarm_l', list(fr)) + ['upperarm_l']:
        p, r = fr[b]
        fr[b] = ([o[i] + ac.mat_vec(R, [p[j] - o[j] for j in range(3)])[i] for i in range(3)],
                 ac.mat_mul(R, mr._m(r)))
    bad = dict(out)
    bad[k] = fr
    got = run.free_arm_check({'applied': False, 'arms': rec}, model, bad, prof, ROLES, shipped=prec['shipped_shift'],
                             swung={'l', 'r'})
    assert any(p.startswith('free arm l: %s on what landed, the shoulder push' % mr.FREE_ARM_GUARD_STEP)
               for p in got['problems']), got['problems']


@pytest.mark.parametrize('gap, short', [(1.005, False), (0.995, True)])
def test_a_frame_the_pad_alone_lacks_is_not_short(monkeypatch, gap, short):
    prof, prec, model, rec, out = _staged()
    monkeypatch.setattr(mr, 'arm_body_clearance', lambda fr, *a, **k: {f: (gap, 'waist') for f in fr})
    sh = mr.shoulder_push(model, PARENTS, ROLES, mr._body_only(prof), 'l', 1.0, DT)
    assert bool(sh['short']) == short
    if not short:   # over the margin already, the pad out of reach: nothing pushed, nothing said
        assert sh['need_frames'] == 0 and sh['left'] == []
    else:
        assert sh['short'] == sorted(model.keys, key=int) and sh['left'] == sorted(model.keys, key=int)


# --- 2. the swing only where the push runs --------------------------------------------------------------------------

def test_the_swing_runs_only_where_the_push_will():
    src_ref, neutral, frames, tgt_ref, prof = _world()
    hinge = _hinge(frames)
    n = PAIR_N
    on, why, bad = run.push_arms(_args(), ['l', 'r'], {'l', 'r'}, hinge, n, tgt_ref, PARENTS, ORDER, ROLES, True)
    assert on == {'l', 'r'} and why == {} and bad == []
    # --no-arm-shoulder: no push, so no swing on either arm
    on, why, bad = run.push_arms(_args(arm_shoulder=False), ['l', 'r'], {'l', 'r'}, hinge, n, tgt_ref, PARENTS, ORDER,
                                 ROLES, True)
    assert on == set() and set(why) == {'l', 'r'} and '--no-arm-shoulder' in why['l'] and bad == []
    # the left elbow declined (its source flexion not read): the left is neither pushed nor swung
    declined = dict(hinge, l={'flex': None, 'reason': 'no source elbow on this take'})
    on, why, bad = run.push_arms(_args(), ['l', 'r'], {'l', 'r'}, declined, n, tgt_ref, PARENTS, ORDER, ROLES, True)
    assert on == {'r'} and 'elbow would not play' in why['l']
    # the source keys short of their grid: no elbow pairs by index, so none
    on, why, _ = run.push_arms(_args(), ['l', 'r'], {'l', 'r'}, hinge, n, tgt_ref, PARENTS, ORDER, ROLES, False)
    assert on == set() and mr.FACING_COVERAGE in why['r']


@pytest.mark.parametrize('path', ['no_shoulder', 'elbow_declined'])
def test_an_arm_the_push_will_not_run_on_ships_the_pair_before_the_swing(path):
    src_ref, neutral, frames, tgt_ref, prof = _world()
    hinge = _hinge(frames)
    if path == 'no_shoulder':
        args, use = _args(arm_shoulder=False), hinge
    else:
        args, use = _args(), dict(hinge, l={'flex': None, 'reason': 'no source elbow on this take'})
    on, why, _ = run.push_arms(args, ['l', 'r'], {'l', 'r'}, use, PAIR_N, tgt_ref, PARENTS, ORDER, ROLES, True)
    face = _pair_face([1.0, 0.0, 0.0])
    *_, src_off, src_pose, offs, arms, frec, prec = _pair(face, eligible=on, unswung=why)
    # nothing swung at all: the pair as before the swing, rest and source
    *_, src0, pose0, offs0, arms0, _, prec0 = _pair(face, eligible=set())
    unswung = ['l', 'r'] if path == 'no_shoulder' else ['l']
    for s in unswung:
        ua = 'upperarm_' + s
        assert src_off[ua] == neutral[ua] and prec['arms'][s]['swing_deg'] is None
        assert prec['arms'][s]['reason'] == why[s] and s not in prec['shipped_shift'] and s not in prec['swung']
        held = [b for b in mr.arm_bones(ROLES, PARENTS) if mr._arm_side(b, PARENTS, ROLES) == s]
        for b in held:                                       # the turned-out rest of the pair before the swing
            assert offs[b] == pytest.approx(offs0[b], abs=1e-12), b
        assert arms[s]['out_deg'] == arms0[s]['out_deg']
    if path == 'elbow_declined':
        assert prec['swung'] == ['r'] and src_off['upperarm_r'] != neutral['upperarm_r']
    # the stage pushes only the swung arms, and a swung arm it did not push fails the landed check
    tgt_pose = mr.pose_globals(tgt_ref, PARENTS, ORDER, offs)
    played = _pair_play(frames, src_pose, tgt_ref, tgt_pose)
    rest_local = {b: mr._local_rot(tgt_pose, b, PARENTS) for b in mr.arm_bones(ROLES, PARENTS)}
    model, rec = mr.free_arm_align(played, PARENTS, ROLES, rest_local, {}, ['l', 'r'], profile=prof, source_flex=use,
                                   dt=DT, shoulder=set(prec['swung']), shipped=prec['shipped_shift'])
    for s in 'lr':
        pushed = (rec[s].get('elbow') or {}).get('guard', {}).get('shoulder') is not None
        assert pushed == (s in prec['swung']), s
    model.sent_keys = None
    out = model.frames_at({'l': 1.0, 'r': 1.0}, corr=model.corr)
    lie = run.free_arm_check({'applied': False, 'arms': rec}, model, out, prof, ROLES, swung={'l', 'r'})
    assert any(mr.SWUNG_WITHOUT_PUSH in p and p.startswith('free arm l') for p in lie['problems'])


def test_a_swung_arm_whose_elbow_the_bake_declines_is_dropped_before_any_stage_writes():
    src_ref, neutral, frames, tgt_ref, prof = _world()
    hinge = _hinge(frames)
    tgt_pose = mr.pose_globals(tgt_ref, PARENTS, ORDER)
    rest = {b: mr._local_rot(tgt_pose, b, PARENTS) for b in mr.arm_bones(ROLES, PARENTS)}
    bake = {k: v for k, v in frames.items()}
    n = len(bake)
    grid = {'frames': n - 1, 'length_s': (n - 1) * DT}
    assert run.faced_elbow_refusal(_KeyedOps(bake), '/Game/X', n, ROLES, PARENTS, prof, rest, grid, {}, hinge,
                                   {'l'}) == []
    wrong = dict(hinge, l=dict(hinge['l'], flex={str(int(k) + 100): v for k, v in hinge['l']['flex'].items()}))
    got = run.bake_precheck(_KeyedOps(bake), '/Game/X', n, ROLES, PARENTS, prof, rest, grid, {}, wrong, {'l'})
    assert got and mr.SWUNG_WITHOUT_PUSH in got[0] and 'swung' in got[0]


# --- 4. the pair settles per arm on the pose that ships, or that arm is not swung -----------------------------------

UNSETTLED = [0.342, 0.0, 0.94]          # the review's E5 / exp3: the left's facing flips round to round


def test_an_arm_whose_pair_does_not_settle_is_not_swung_and_says_why():
    face = _pair_face(UNSETTLED)
    src_ref, neutral, frames, tgt_ref, prof, src_off, src_pose, offs, arms, frec, prec = _pair(face)
    assert prec['arms']['l']['swing_deg'] is None and prec['arms']['l']['reason'].startswith(mr.PAIR_UNSETTLED)
    assert src_off['upperarm_l'] == neutral['upperarm_l'] and 'l' not in prec['shipped_shift']
    assert prec['swung'] == ['r'] and prec['converged'] and prec['moved_by_arm']['r'][-1] <= mr.PAIR_AIM_TOL_DEG
    # the facing on record is the one read on the source pose that ships
    assert frec['read_on'] is src_pose
    # the right is swung onto its rest's aim; the left keeps the rest the pair before the swing has
    tgt_pose = mr.pose_globals(tgt_ref, PARENTS, ORDER, offs)
    assert mr._vec_angle(_aim(src_pose, 'r'), _aim(tgt_pose, 'r')) < 1e-6
    *_, src0, pose0, offs0, arms0, _, _ = _pair(face, eligible=set())
    for b in mr.arm_bones(ROLES, PARENTS):
        if mr._arm_side(b, PARENTS, ROLES) == 'l':
            assert offs[b] == pytest.approx(offs0[b], abs=1e-12), b
    text = '\n'.join(run.arm_rest_lines('X', {'arms': arms, 'pair': prec, 'sides': ['l', 'r']}, None))
    assert 'X arm l pair: NOT swung (%s' % mr.PAIR_UNSETTLED in text and 'X arm r pair: swung' in text


def _aim(pose, s):
    g = mr.chest_axes(pose, ROLES)
    d = [pose['lowerarm_' + s][0][i] - pose['upperarm_' + s][0][i] for i in range(3)]
    return [sum(g[j][i] * d[i] for i in range(3)) for j in range(3)]


def test_every_hinge_normal_settles_or_ships_that_arm_unswung():
    for ax_, az in itertools.product(range(0, 180, 40), range(0, 360, 60)):
        a, z = math.radians(ax_), math.radians(az)
        n_local = [math.sin(a) * math.cos(z), math.sin(a) * math.sin(z), math.cos(a)]
        *_, src_off, src_pose, offs, arms, frec, prec = _pair(_pair_face(n_local))
        tgt_pose = mr.pose_globals(_ref(25.0, apose_deg=45.0, elbow_deg=12.0), PARENTS, ORDER, offs)
        assert prec['converged'], n_local
        for s in 'lr':
            if s in prec['swung']:
                assert prec['moved_by_arm'][s][-1] <= mr.PAIR_AIM_TOL_DEG, (n_local, s)
                assert mr._vec_angle(_aim(src_pose, s), _aim(tgt_pose, s)) < 1e-6, (n_local, s)
            else:
                assert prec['arms'][s]['reason'].startswith(mr.PAIR_UNSETTLED), (n_local, s)


# --- 5. a free arm not retargeted ONE_TO_ONE is refused with the push on --------------------------------------------

def test_a_free_arm_not_retargeted_one_to_one_is_refused_with_the_push_on():
    src_ref, neutral, frames, tgt_ref, prof = _world()
    hinge = _hinge(frames)
    on, why, bad = run.push_arms(_args(), ['l', 'r'], {'r'}, hinge, PAIR_N, tgt_ref, PARENTS, ORDER, ROLES, True)
    assert on == set() and bad and mr.FREE_ARM_NOT_ONE_TO_ONE in bad[0] and 'arm(s) l' in bad[0]
    assert '--no-arm-shoulder' in bad[0]
    # with the push off it runs as before the push: nothing refused, nothing swung
    on, why, bad = run.push_arms(_args(arm_shoulder=False), ['l', 'r'], {'r'}, hinge, PAIR_N, tgt_ref, PARENTS, ORDER,
                                 ROLES, True)
    assert on == set() and bad == []
    # the run refuses before anything is written: the refusal joins the rest's, ahead of the retargeter's realize
    import inspect
    src = inspect.getsource(run._run)
    assert 'refused = not_one + rest_refusal(arm_rest)' in src
    assert src.index('refused = not_one') < src.index('ap.realize(ops, retargeter_with_poses')


# --- the rest's pre-bake clearance check: retired for a swung arm ---------------------------------------------------

def test_the_rests_clearance_refusal_is_retired_for_a_swung_arm_only():
    arm = {'problems': [mr.ARM_REST_NOT_CLEAR], 'reason': 'no turn-out clears', 'clear_cm': -2.0}
    rest = {'arms': {'l': dict(arm), 'r': dict(arm)}, 'pair': {'swung': ['l']}}
    got = run.rest_refusal(rest)
    assert len(got) == 1 and got[0].startswith('arm r rest: %s' % mr.ARM_REST_NOT_CLEAR)
    # unmeasured still refuses, swung or not
    rest['arms']['l'] = {'problems': [], 'clear_cm': None, 'clear_unknown': True, 'reason': 'no capsule'}
    got = run.rest_refusal(rest)
    assert any(g.startswith('arm l rest: %s' % mr.ARM_UNMEASURED) for g in got)
