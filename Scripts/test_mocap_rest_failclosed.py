"""Second review of 3b89fec (the review of 19027d1 answered): fail-closed behaviour of a free arm's faced rest and the
checks that must reject a wrong pose. Each test reproduces one finding on 3b89fec; the synthetic body is
test_mocap_free_arm's."""
import copy
import inspect
import json
import math
import os

import pytest

import acclaim as ac
import mocap_retarget as mr
import mocap_retarget_run as run
from test_mocap_free_arm import (DT, FREE_FLEX, ORDER, PARENTS, ROLES, _KeyedOps, _cap, _Z, _elbow_ball, _profile,
                                 _q_axis, _ref, _src)
from test_mocap_facing import NONE, _fr50, _landed, _moved, _pose, _normal

GOLDEN = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'testdata', 'free_arm_off_cd8f324.json')


def _torso(prof=None):
    return mr.torso_profile(prof or _profile(), PARENTS, ROLES)


# --- 1. an unmeasurable rest is not faced; the refusal comes before any asset write ------------------------------

def test_an_unmeasurable_rest_is_todays_rest_with_the_facing_declined_and_said_why():
    prof = _profile()
    prof['colliders']['shapes'] = [c for c in prof['colliders']['shapes'] if c['name'] != 'lowerarm_l']
    fr, n = _fr50()
    out, rec = mr.arm_rest_pose(fr, PARENTS, ROLES, _torso(prof), 'l', hang=True, facing=n)
    off, orec = mr.arm_rest_pose(fr, PARENTS, ROLES, _torso(prof), 'l', hang=True)
    assert out == off and rec['out_deg'] == orec['out_deg']
    assert rec['facing']['deg'] is None and rec['facing']['reason'].startswith(mr.FACING_UNMEASURED)
    # today's rest, never faced; and (fifth review of f329764) refused, with the facing on or off: its clearance is
    # not measured, so nothing proves it clear and the landed gate could not either
    for r in (rec, orec):
        got = run.rest_refusal({'arms': {'l': r}})
        assert r.get('clear_unknown') and got and mr.ARM_UNMEASURED in got[0] and 'no_forearm_capsule' in got[0]


def test_the_refusal_is_decided_before_the_retargeter_is_written_and_the_failed_row_keeps_the_rest():
    src = inspect.getsource(run._run)
    assert src.index('rest_refusal(arm_rest)') < src.index('retargeter_with_poses(')
    refused = src[src.index('if bake.get(\'problems\'):'):]
    refused = refused[:refused.index('else:')]
    assert "row['arm_rest'] = arm_rest" in refused


def test_a_rest_that_clears_neither_way_stops_at_todays_pose_not_a_new_one():
    prof = _torso()
    fr, n = _fr50()
    out, rec = mr.arm_rest_pose(fr, PARENTS, ROLES, prof, 'l', facing=n, most=0.0)
    off, _ = mr.arm_rest_pose(fr, PARENTS, ROLES, prof, 'l', most=0.0)
    assert mr.ARM_REST_NOT_CLEAR in rec['problems'] and rec['facing']['deg'] is None
    assert out == off


# --- 2. the push is written as recorded --------------------------------------------------------------------------

def test_the_push_as_written_is_the_push_recorded_frame_by_frame():
    pose, rest_local, frames, axes, n_local, prof = _elbow_ball('6')
    model, rec = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, NONE, ['l'], profile=prof,
                                   source_flex={'l': _src(FREE_FLEX)}, shoulder=True)
    sh = rec['l']['elbow']['guard']['shoulder']
    assert sh['deg'] and set(sh['deg']) == set(model.corr['l'])         # every written frame, none dropped
    played = mr.played_shoulder(model, ROLES, 'l')[0]
    for k in model.keys:
        assert played[k] == pytest.approx(sh['deg'].get(k, 0.0), abs=1e-3), k


# --- 3. the motion check takes the correction out in the parent the writer used -----------------------------------

def _helper_between(deg=80.0):
    """the elbow-ball bake with a helper bone between clavicle and upper arm, turned deg about Z"""
    pose, rest_local, frames, axes, n_local, prof = _elbow_ball('6')
    h = ac.matrix_from_quat(_q_axis([0, 0, 1], deg))
    parents = dict(PARENTS, upperarm_l='shoulder_l', shoulder_l='clavicle_l')

    def add(fr):
        out = dict(fr)
        out['shoulder_l'] = (list(fr['upperarm_l'][0]), ac.mat_mul(fr['clavicle_l'][1], h))
        return out
    frames = {k: add(v) for k, v in frames.items()}
    pose = add(pose)
    rest_local = dict(rest_local, shoulder_l=h,
                      upperarm_l=ac.mat_mul(ac.transpose(h), rest_local['upperarm_l']))
    return pose, rest_local, frames, axes, parents, prof


def test_the_motion_check_takes_the_shoulder_out_in_the_upper_arms_real_parent():
    pose, rest_local, frames, axes, parents, prof = _helper_between()
    model, rec = mr.free_arm_align(frames, parents, ROLES, rest_local, NONE, ['l'],
                                   source_flex={'l': _src(FREE_FLEX)})
    ax = mr.shoulder_frames(model, ROLES, 'l')
    # a known shoulder turn on every frame, written in the upper arm's real parent (shoulder_corr: P = the helper)
    model.corr = {'l': {k: [mr.shoulder_corr(ax, k, 6.0)] + [list(mr._IDENT_Q)] * 2 for k in model.keys}}
    turns = model.joint_turns({'l': 1.0, 'r': 1.0}, model.corr, whole_corr=True)
    played = model.frames_at({'l': 1.0, 'r': 1.0}, corr=model.corr)
    plain = frames      # every rule and the shoulder taken back out: the bake
    segs = tuple('%s->%s' % sg for sg in mr.SEGMENTS if sg[0].startswith(('clavicle', 'upperarm', 'lowerarm')))
    check = lambda p: mr.motion_check(plain, played, pose, pose, ROLES, ROLES, 0.5, reported=segs,  # noqa: E731
                                      delta_roles=['upperarm_l', 'lowerarm_l'], turns=turns, parents=p)
    got = check(parents)
    assert got['end_effectors']['upperarm_l']['max_deg'] < 1e-4, got['end_effectors']['upperarm_l']
    assert got['end_effectors']['hand_l']['max_deg'] < 1e-4
    # taken out in the clavicle's frame (the role before, 3b89fec's): off by the helper's conjugation
    assert check(None)['end_effectors']['upperarm_l']['max_deg'] > 1.0


# --- 4. the landed gate per part and per collider; the own axis' ease keeps to the same bake ----------------------

def test_the_landed_gate_compares_each_part_against_each_collider():
    frames, prof, rec, model, after = _landed()
    # what came in is what landed (nothing written): only the moved hand can be worse
    came = copy.copy(model)     # the stage's model (the push's steps are read off it), what came in its frames
    came.frames = after
    rec = dict(rec, applied=False)
    k = '15'
    fr = after[k]
    pel = fr['pelvis'][0]
    mid = [fr['lowerarm_l'][0][i] + ac.mat_vec(fr['lowerarm_l'][1], [0.0, 0.0, -12.0])[i] for i in range(3)]
    far = [fr['hand_l'][0][i] + 40.0 * (1.0 if i == 1 else 0.0) for i in range(3)]
    two = copy.deepcopy(prof)
    two['colliders']['shapes'] += [
        _cap('post', 'pelvis', [mid[i] - pel[i] for i in range(3)], _Z, 1.0, 18.0),    # the forearm deep in it
        _cap('block', 'pelvis', [far[i] - pel[i] for i in range(3)], _Z, 1.0, 6.0)]     # 40 cm off the hand
    ok = run.free_arm_check(rec, came, after, two, ROLES)
    assert ok['passed'], ok['problems']
    moved = _moved(after, k, [far[i] - fr['hand_l'][0][i] for i in range(3)])            # the hand into the block
    inc = mr.arm_body_clearance(after, PARENTS, ROLES, mr._body_only(two), 'l')[k]
    fin = mr.arm_body_clearance(moved, PARENTS, ROLES, mr._body_only(two), 'l')[k]
    assert inc[1] == fin[1] == 'post' and fin[0] == pytest.approx(inc[0], abs=1e-6)     # the least gap: unchanged
    bad = run.free_arm_check(rec, came, moved, two, ROLES)
    lc = bad['landed_clearance']['l']
    assert not bad['passed'] and lc['worse_than_bake'] == [k] and lc['worse_parts'][k] == ['block/hand']


def _post_behind_the_forearm():
    """the elbow-ball body with a 'post' capsule behind the forearm, away from where the performer's elbow takes the
    hand (into the 'bump'): the forearm is the arm's closest part on every frame, the stage only ever lifts it off the
    post, while the hand goes 4.5 cm into the bump at frame 6 unguarded"""
    pose, rest_local, frames, axes, n_local, prof = _elbow_ball('6')
    free, _ = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, NONE, ['l'], source_flex={'l': _src(FREE_FLEX)})
    fp, bk = free.frames_at({'l': 1.0, 'r': 1.0})['6'], frames['6']
    pel = frames['0']['pelvis'][0]
    mid = [(bk['lowerarm_l'][0][i] + bk['hand_l'][0][i]) / 2.0 for i in range(3)]
    d = [fp['hand_l'][0][i] - bk['hand_l'][0][i] for i in range(3)]
    d = [c / math.sqrt(sum(x * x for x in d)) for c in d]
    c = [mid[i] - 5.0 * d[i] for i in range(3)]
    prof['colliders']['shapes'].append(_cap('post', 'pelvis', [c[i] - pel[i] for i in range(3)], _Z, 0.5, 11.0))
    return rest_local, frames, prof


def test_the_guards_restore_a_hand_behind_a_closer_forearm(monkeypatch):
    rest_local, frames, prof = _post_behind_the_forearm()
    body = mr._body_only(prof)
    margin = prof['colliders']['margin_cm']
    det = {}
    bake = mr.arm_body_clearance(frames, PARENTS, ROLES, body, 'l', detail=det)
    assert {v[1] for v in bake.values()} == {'post'}

    def played_by(model):
        d = {}
        now = mr.arm_body_clearance(model.frames_at({'l': 1.0, 'r': 1.0}, corr=model.corr), PARENTS, ROLES, body,
                                    'l', detail=d)
        return now, d
    real = mr._gauge_of
    # the least gap alone (3b89fec's guards): the forearm stays closest and only lifts off the post, so nothing is
    # guarded and the hand ends in the bump
    monkeypatch.setattr(mr, '_gauge_of', lambda e, m: mr.ClearanceGauge(e[0], None, m))
    model, rec = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, NONE, ['l'], profile=prof,
                                   source_flex={'l': _src(FREE_FLEX)})
    now, d = played_by(model)
    assert {v[1] for v in now.values()} == {'post'}
    assert d['6']['bump/hand'] < -4.0 < det['6']['bump/hand']
    # per part and capsule: the hand is restored on every frame, to min(margin, its own bake gap)
    monkeypatch.setattr(mr, '_gauge_of', real)
    model, rec = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, NONE, ['l'], profile=prof,
                                   source_flex={'l': _src(FREE_FLEX)})
    now, d = played_by(model)
    for k in model.keys:
        for p, g in d[k].items():
            if p in det[k]:
                assert g >= min(margin, det[k][p]) - 1e-3, (k, p, g, det[k][p])
    assert rec['l']['clearance']['worse_than_bake'] == []
    landed = run.free_arm_check({'applied': False, 'arms': rec}, model,
                                model.frames_at({'l': 1.0, 'r': 1.0}, corr=model.corr), prof, ROLES)
    assert landed['passed'], landed['problems']


def test_the_own_axis_ease_keeps_to_the_bake_the_other_guards_keep_to(monkeypatch):
    seen = []
    real = mr.free_arm_ease

    def spy(model, parents, roles, profile, sides, dt=mr.STAGE_DT, base=None, pushed=()):
        seen.append(base)
        return real(model, parents, roles, profile, sides, dt, base=base, pushed=pushed)
    monkeypatch.setattr(mr, 'free_arm_ease', spy)
    real_guard, guards = mr.free_elbow_guard, []

    def guard(model, parents, roles, profile, sides, base, dt=mr.STAGE_DT, shoulder=False):
        guards.append(base)
        return real_guard(model, parents, roles, profile, sides, base, dt, shoulder=shoulder)
    monkeypatch.setattr(mr, 'free_elbow_guard', guard)
    pose, rest_local, frames, axes, n_local, prof = _elbow_ball('6')
    mr.free_arm_align(frames, PARENTS, ROLES, rest_local, axes, ['l'], profile=prof,
                      source_flex={'l': _src(FREE_FLEX)}, shoulder=True)
    assert seen[-1] is guards[-1]                   # the very reference the elbow guard kept to
    # with the facing and the shoulder off: cd8f324's own reference (the proven-OFF unchanged)
    mr.free_arm_align(frames, PARENTS, ROLES, rest_local, axes, ['l'], profile=prof,
                      source_flex={'l': _src(FREE_FLEX)})
    assert seen[-1] is None


# --- 5. the shoulder's slew on the final arm; a zero-length upper arm -------------------------------------------

def test_the_push_as_played_holds_the_absolute_bound_on_the_final_arm():
    pose, rest_local, frames, axes, n_local, prof = _elbow_ball('6')
    prof['colliders']['shapes'][0]['radius_cm'] = 10.0
    prof['colliders']['shapes'][0]['local']['radius_cm'] = 10.0
    model, rec = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, NONE, ['l'], profile=prof,
                                   source_flex={'l': _src(FREE_FLEX)}, shoulder=True)
    assert model.corr.get('l')
    st = rec['l']['steps']
    th = mr.played_shoulder(model, ROLES, 'l')[0]
    played = model.frames_at({'l': 1.0, 'r': 1.0}, corr=model.corr)
    for a, b in zip(model.keys, model.keys[1:]):
        # 90 deg/s, and 25 cm/s at the wrist's lever (its distance to the shoulder joint), each read here
        lever = max(mr._norm([played[k]['hand_l'][0][i] - played[k]['upperarm_l'][0][i] for i in range(3)])
                    for k in (a, b))
        bound = min(90.0, math.degrees(25.0 / lever)) * mr.STAGE_DT * (int(b) - int(a))
        assert abs(th[b] - th[a]) <= bound + 1e-6, a
    assert st['problem'] is None and not [o for o in st['over_rate'] if o['channel'].startswith('shoulder')]
    # the same push held to a self-derived bound would pass a step of any speed: the read is against the absolute one
    k = max(th, key=lambda j: abs(th[j]))
    axes_ = mr.shoulder_frames(model, ROLES, 'l')
    model.corr['l'][k] = [mr.shoulder_corr(axes_, k, th[k] + 3.0)] + [list(mr._IDENT_Q)] * 2
    bad = mr.free_arm_steps(model, ROLES, 'l', {kk: FREE_FLEX[int(kk)] for kk in model.keys},
                            rec['l']['elbow']['guard'], rec['l'].get('attenuation'), mr.GUARD_RATE_DEG_PER_S * mr.STAGE_DT)
    assert bad['problem'] == mr.FREE_ARM_GUARD_STEP
    assert any(o['channel'] == 'shoulder' and o['cause'] == 'unexplained' for o in bad['over_rate'])


def test_a_zero_length_upper_arm_is_declined_not_divided_by():
    ref = _ref(25.0)
    ref['lowerarm_l'] = ([0.0, 0.0, 0.0], ref['lowerarm_l'][1])
    fr = mr.pose_globals(ref, PARENTS, ORDER)
    out, rec = mr.arm_rest_pose(fr, PARENTS, ROLES, _torso(), 'l', hang=True, facing=[1.0, 0.0, 0.0])
    assert mr.ARM_DEGENERATE in rec['problems'] and out == fr


# --- 6. both switches off against cd8f324's own output --------------------------------------------------------------

def _off_outputs():
    """what --no-arm-facing --no-arm-shoulder makes on the synthetic body: the rest offsets and records (the chest
    leaned), and the free-arm stage's records and keys (with and without a pairing axis)"""
    ref = _ref(25.0, apose_deg=45.0, elbow_deg=12.0)
    out = {}
    for name, q in (('lean_x', _q_axis([1, 0, 0], 15.0)), ('lean_y', _q_axis([0, 1, 0], 15.0))):
        off, rec = mr.free_arm_offsets(ref, PARENTS, ORDER, ROLES, {'spine_02': q}, _profile(), ['l', 'r'])
        out['rest_' + name] = {'offsets': off, 'record': rec}
    for name, use in (('stage_none', None), ('stage_axis', 'axis')):
        pose, rest_local, frames, axes, n_local, prof = _elbow_ball('6')
        model, rec = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, axes if use else NONE, ['l'],
                                       profile=prof, source_flex={'l': _src(FREE_FLEX)})
        out[name] = {'record': rec, 'keys': model.rotations({'l': 1.0, 'r': 1.0}, getattr(model, 'corr', None))}
    return out


def _canon(x):
    # 'corrected' (each guarded frame explained: the pair, its gaps, direct or ramped, the leg) is the one record
    # key added since cd8f324, a diagnostic; so is 'body' (#120: which list the arms' body was read from and why,
    # mocap_retarget.arm_body_view's provenance): everything else must be what cd8f324 made
    if isinstance(x, dict):
        return {str(k): _canon(v) for k, v in x.items()
                if k != 'corrected' and not (k == 'body' and isinstance(v, dict) and 'source' in v)}
    if isinstance(x, (list, tuple)):
        return [_canon(v) for v in x]
    if isinstance(x, float):
        return round(x, 9) + 0.0
    return x


def test_both_switches_off_make_what_cd8f324_made():
    with open(GOLDEN, encoding='utf-8') as fh:
        want = json.load(fh)
    got = json.loads(json.dumps(_canon(_off_outputs()), sort_keys=True))
    assert got == want


def test_the_run_records_no_facing_with_the_facing_off():
    src = inspect.getsource(run._run)
    at = src.index("arm_rest['facing']")
    assert 'if on:' in src[at - 200:at]


# --- 7. what the later stages need is decided before the rest is faced ---------------------------------------------

def test_a_forearm_the_elbow_stage_cannot_play_is_not_faced():
    parents = dict(PARENTS, wrist_l='lowerarm_l', hand_l='wrist_l')
    fr = _pose(elbow_deg=20.0, wrist_out_deg=25.0)
    fr = dict(fr, wrist_l=(list(fr['hand_l'][0]), fr['lowerarm_l'][1]))
    n = _normal(mr.facing_turned(fr, PARENTS, ROLES, 'l', -50.0), 'l')
    out, rec = mr.arm_rest_pose(fr, parents, ROLES, _torso(), 'l', facing=n)
    off, _ = mr.arm_rest_pose(fr, parents, ROLES, _torso(), 'l')
    assert rec['facing']['deg'] is None and rec['facing']['reason'].startswith(mr.FACING_NOT_DIRECT)
    assert out == off


def test_a_faced_arm_whose_elbow_is_then_declined_fails_the_check():
    frames, prof, rec, model, after = _landed()
    chain = ['upperarm_l', 'lowerarm_l', 'hand_l']
    same = {b: list(ac.quat_from_matrix(model.carry[b])) for b in chain}
    arms = {'l': dict(rec['arms']['l'], elbow=dict(rec['arms']['l']['elbow'], applied=False,
                                                    reason='the bake\'s time grid is not the source\'s'))}
    r = run.free_arm_check(dict(rec, arms=arms), model, after, prof, ROLES, unfaced={'l': same})
    assert not r['passed'] and any(mr.FACED_WITHOUT_ELBOW in p for p in r['problems'])
    r = run.free_arm_check(dict(rec, arms=arms), model, after, prof, ROLES)         # not faced: today's
    assert r['passed']


# --- 8. keys as numbers, an empty read, no pelvis collider ----------------------------------------------------------

def _int_keyed(frames):
    return {int(k): v for k, v in frames.items()}


def test_number_keyed_frames_play_the_elbow_and_check_cleanly():
    pose, rest_local, frames, axes, n_local, prof = _elbow_ball('6')
    flex = _src(FREE_FLEX)
    flex = dict(flex, flex={int(k): v for k, v in flex['flex'].items()})
    model, rec = mr.free_arm_align(_int_keyed(frames), PARENTS, ROLES, rest_local, NONE, ['l'], profile=prof,
                                   source_flex={'l': flex}, shoulder=True)
    assert rec['l']['elbow']['applied'], rec['l']['elbow']['reason']
    played = model.frames_at({'l': 1.0, 'r': 1.0}, corr=model.corr)
    r = run.free_arm_check({'applied': False, 'arms': rec}, model, _int_keyed(played), prof, ROLES)
    assert r['passed'], r['problems']


def test_an_empty_landed_read_fails_with_a_reason():
    frames, prof, rec, model, after = _landed()
    r = run.free_arm_check(rec, model, {}, prof, ROLES)
    assert not r['passed'] and any(mr.ARM_UNMEASURED in p for p in r['problems'])


def test_a_profile_with_no_pelvis_collider_still_samples_the_pelvis():
    pose, rest_local, frames, axes, n_local, prof = _elbow_ball('6')
    prof['colliders']['shapes'] = [c for c in prof['colliders']['shapes'] if c['owner'] != 'pelvis']
    prof['colliders']['shapes'].append(_cap('torso', 'spine_03', [0.0, 0.0, 0.0], _Z, 24.0, 11.0))
    ops = _KeyedOps(frames)
    bones = sorted(set(mr.swing_bones(prof, ROLES, PARENTS, [])))
    grid = mr.sample_grid(ops.run_file(run.RETARGET, MOCAP_RETARGET_ACTION='sample', SEQUENCE='/Game/X',
                                       BONES=bones, FRAMES=list(range(len(frames)))))
    rec, model = run.free_arm_write(ops, '/Game/X', len(frames), prof, ROLES, PARENTS, rest_local, NONE, ['l'],
                                    source_flex={'l': _src(FREE_FLEX)}, source_grid=grid, dt=DT, shoulder=True)
    assert 'l' in rec['arms']


# --- 9. one baseline: today's rest ----------------------------------------------------------------------------------

def test_the_fallback_and_the_reference_are_the_rest_the_facing_off_ships():
    ref = _ref(25.0, apose_deg=45.0, elbow_deg=12.0)
    spine = {'spine_02': _q_axis([1, 0, 0], 15.0)}
    off, orec = mr.free_arm_offsets(ref, PARENTS, ORDER, ROLES, dict(spine), _profile(), ['l', 'r'])
    ret = mr.pose_globals(ref, PARENTS, ORDER, off)
    n = _normal(mr.facing_turned(ret, PARENTS, ROLES, 'l', 35.0), 'l')
    on, rec = mr.free_arm_offsets(ref, PARENTS, ORDER, ROLES, dict(spine), _profile(), ['l', 'r'], {'l': n, 'r': None})
    for s in 'lr':
        assert rec[s]['facing']['unfaced_out_deg'] == orec[s]['out_deg'], s
    assert on['upperarm_r'] == off['upperarm_r'] and on['hand_r'] == off['hand_r']
    pose = mr.pose_globals(ref, PARENTS, ORDER, off)
    want = {b: list(ac.quat_from_matrix(mr._local_rot(pose, b, PARENTS)))
            for b in mr.chain_bones('upperarm_l', 'hand_l', PARENTS)}
    got = rec['l']['facing']['unfaced_local_q']
    for b in want:
        assert got[b] == pytest.approx(want[b], abs=1e-9), b
