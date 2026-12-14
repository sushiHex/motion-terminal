"""Fourth review of aedb43e: a faced arm the elbow stage cannot play is dropped before any stage writes, an exception
in that check included; a faced arm's reference is the unfaced estimate on every frame or the verdict is unknown; the
landed arm's joint positions are checked and non-finite geometry fails; the stricter of two gauges combines each
pair's floor; a pair both measured and excused keeps its excuse. Each test reproduces one finding on aedb43e; the
synthetic body is test_mocap_free_arm's. (The revision folder's ownership rule is test_mocap_failclosed_fifth's.)"""
import copy
import inspect

import acclaim as ac
import mocap_retarget as mr
import mocap_retarget_run as run
from test_mocap_facing import _fr50, _landed, _moved
from test_mocap_free_arm import DT, FREE_FLEX, I3, PARENTS, ROLES, _KeyedOps, _offset_elbow_bake, _profile, _src
from test_mocap_rest_failclosed import _torso


# --- 2. the bake precheck is the elbow stage's own decision, and an exception in it drops the bake ------------------

def _faced_world(flex=None, rest=None):
    pose, rest_local, frames, axes, n_local = _offset_elbow_bake()
    n = len(frames)
    grid = {'frames': n - 1, 'length_s': (n - 1) * DT}
    faced = {'l': {'upperarm_l': [1.0, 0.0, 0.0, 0.0]}}
    return (_KeyedOps(frames), n, rest or rest_local, grid, faced, {'l': flex or _src(FREE_FLEX)}, frames, axes)


def test_a_faced_arm_whose_flexion_frames_are_not_the_bakes_is_dropped_before_any_stage_writes():
    ops, n, rest, grid, faced, flex, frames, axes = _faced_world()
    assert run.faced_elbow_refusal(ops, '/Game/X', n, ROLES, PARENTS, _profile(), rest, grid, faced, flex) == []
    wrong = dict(flex['l'], flex={str(int(k) + 100): v for k, v in flex['l']['flex'].items()})
    got = run.faced_elbow_refusal(ops, '/Game/X', n, ROLES, PARENTS, _profile(), rest, grid, faced, {'l': wrong})
    assert got and mr.FACED_WITHOUT_ELBOW in got[0] and 'frames' in got[0]
    # the stage itself declines the same arm for the same reason
    rec, _ = run.free_arm_write(_KeyedOps(frames), '/Game/X', n, _profile(), ROLES, PARENTS, rest, axes, ['l'],
                                source_flex={'l': wrong}, source_grid=grid)
    assert not rec['arms']['l']['elbow']['applied']


def test_a_faced_arm_with_no_hinge_plane_is_dropped_too():
    ops, n, rest, grid, faced, flex, frames, axes = _faced_world()
    straight = dict(rest, lowerarm_l=[list(r) for r in I3])
    got = run.faced_elbow_refusal(ops, '/Game/X', n, ROLES, PARENTS, _profile(), straight, grid, faced, flex)
    assert got and 'hinge plane' in got[0]
    rec, _ = run.free_arm_write(_KeyedOps(frames), '/Game/X', n, _profile(), ROLES, PARENTS, straight, axes, ['l'],
                                source_flex=flex, source_grid=grid)
    assert not rec['arms']['l']['elbow']['applied']


def test_an_exception_in_the_bake_precheck_is_a_refusal_not_a_skipped_deletion():
    class _Broken:
        def run_file(self, *a, **k):
            raise RuntimeError('the editor dropped the sample')
    _, n, rest, grid, faced, flex, _, _ = _faced_world()
    got = run.bake_precheck(_Broken(), '/Game/X', n, ROLES, PARENTS, _profile(), rest, grid, faced, flex)
    assert got and 'could not be checked' in got[0] and 'dropped the sample' in got[0]
    src = inspect.getsource(run._run)
    at = src.index('bake_precheck(')
    assert 'ap.delete_asset(ops, baked)' in src[at:at + 300]
    assert at < src.index('carry_clip and not bake.get(') and at < src.index('pivot_write(')


# --- 3. a faced arm's reference on every frame; an unknown rest fails ----------------------------------------------

def test_a_faced_arm_whose_estimate_lacks_a_frame_is_unknown_not_the_faced_bake(monkeypatch):
    frames, prof, rec, model, after = _landed()
    chain = ['upperarm_l', 'lowerarm_l', 'hand_l']
    same = {b: list(ac.quat_from_matrix(model.carry[b])) for b in chain}
    real = mr.unfaced_estimate

    def short(*a, **kw):
        out = dict(real(*a, **kw))
        out.pop('3', None)
        return out
    monkeypatch.setattr(mr, 'unfaced_estimate', short)
    r = run.free_arm_check(rec, model, after, prof, ROLES, unfaced={'l': same})
    lc = r['landed_clearance']['l']
    assert not r['passed'] and lc['verdict'] == 'unknown' and lc['unknown_frames'] == ['3']
    assert lc['reference'] == 'unfaced_estimate'


def test_a_rest_whose_clearance_where_it_ships_is_unknown_fails_the_row(monkeypatch):
    fr, n = _fr50()
    real = mr.arm_body_clearance

    def blind(frames, *a, **kw):
        if any('__shipping__' in f for f in frames.values()):
            return {}
        return real(frames, *a, **kw)
    monkeypatch.setattr(mr, 'arm_body_clearance', blind)
    _, rec = mr.arm_rest_pose(fr, PARENTS, ROLES, _torso(), 'l', facing=n, assemble=lambda f: dict(f, __shipping__=None))
    assert rec.get('clear_unknown')
    got = run.rest_refusal({'arms': {'l': rec}})
    assert got and mr.ARM_UNMEASURED in got[0]


# --- 4. positions: the landed arm's joints where the plan put them, and finite -------------------------------------

def test_a_landed_hand_displaced_with_its_rotations_intact_fails():
    frames, prof, rec, model, after = _landed()
    assert run.free_arm_check(rec, model, after, prof, ROLES)['passed']
    away = _moved(after, '5', [100.0, 0.0, 0.0])
    r = run.free_arm_check(rec, model, away, prof, ROLES)
    assert not r['passed'] and any('hand_l' in p and 'position' in p for p in r['problems'])
    assert r['landed_positions']['worst']['frame'] == '5'


def test_non_finite_landed_geometry_fails():
    frames, prof, rec, model, after = _landed()
    bad = copy.deepcopy(after)
    bad['4']['hand_l'] = ([float('nan'), 0.0, 0.0], bad['4']['hand_l'][1])
    r = run.free_arm_check(rec, model, bad, prof, ROLES)
    assert not r['passed'] and any(mr.ARM_NON_FINITE in p for p in r['problems'])
    rot = copy.deepcopy(after)
    rot['4']['spine_03'] = (rot['4']['spine_03'][0], [[float('inf'), 0, 0], [0, 1, 0], [0, 0, 1]])
    r = run.free_arm_check(rec, model, rot, prof, ROLES)
    assert not r['passed'] and any(mr.ARM_NON_FINITE in p for p in r['problems'])


# --- 5. the stricter of two gauges, pair by pair ---------------------------------------------------------------------

def test_the_stricter_gauge_keeps_a_one_sided_missing_pair_at_the_margin():
    a = mr.ClearanceGauge({'0': (0.3, 'chest')}, {'0': {'chest/hand': 0.3}}, 1.0)
    b = mr.ClearanceGauge({'0': (4.0, 'hips')}, {'0': {'hips/hand': 4.0}}, 1.0)      # b reads no chest/hand gap
    both = mr.ClearanceGauge.stricter(a, b)
    fl, why = mr.part_floor('chest/hand', both.detail['0'], both.excused.get('0'), 1.0)
    assert fl == 1.0 and why == mr.PART_NO_CONTACT
    rel = both.relate({'0': (0.5, 'chest')}, {'0': {'chest/hand': 0.5, 'hips/hand': 4.0}})
    assert rel['0'][0] < min(1.0, both.before['0'][0]) - 1e-6 and rel['0'][1] == 'chest/hand'
    # a frame only one gauge read: that one's pairs as they are
    c = mr.ClearanceGauge({'1': (0.3, 'chest')}, {'1': {'chest/hand': 0.3}}, 1.0)
    assert mr.ClearanceGauge.stricter(c, b).detail['1'] == {'chest/hand': 0.3}


# --- 6. a pair both measured and excused keeps both -------------------------------------------------------------------

def test_a_pair_measured_and_excused_keeps_its_excuse_in_the_record():
    why = 'excused: the arm leaving chest, which holds its shoulder'
    fl, w = mr.part_floor('chest/hand', {'chest/hand': 0.6}, {'chest/hand': why}, 1.0)
    assert fl == 0.6 and w is not None and why in w
    bad = mr.parts_worse({'chest/hand': 0.2}, {'chest/hand': 0.6}, {'chest/hand': why}, 1.0)
    assert bad['chest/hand']['ref_cm'] == 0.6 and why in bad['chest/hand']['why']
    g = mr.ClearanceGauge({'0': (0.6, 'chest')}, {'0': {'chest/hand': 0.6}}, 1.0, {'0': {'chest/hand': why}})
    g.relate({'0': (0.2, 'chest')}, {'0': {'chest/hand': 0.2}})
    assert g.why['0']['ref_cm'] == 0.6 and why in g.why['0']['why']
    other = mr.ClearanceGauge({'0': (0.6, 'chest')}, {'0': {'chest/hand': 0.6}}, 1.0)
    both = mr.ClearanceGauge.stricter(g, other)
    assert both.detail['0'] == {'chest/hand': 0.6} and why in both.excused['0']['chest/hand']
