"""Third review of 1999039: the per-part verdict fails closed on pairs the reference has no gap for and on frames it
cannot read; a run never destroys a previous result and drops a faced arm's bake before any stage writes to it; the
own axis' ease reports what it could not reach; every guarded frame is explained. Each test reproduces one finding
on 1999039; the synthetic body is test_mocap_free_arm's."""
import copy
import inspect

import mocap_retarget as mr
import mocap_retarget_run as run
from test_mocap_free_arm import FREE_FLEX, PARENTS, ROLES, _src
from test_mocap_facing import NONE, _fr50, _landed
from test_mocap_rest_failclosed import _post_behind_the_forearm, _torso


# --- 1. a pair the reference has no gap for: the margin is its floor, in the guards and the gate alike -------------

def test_a_new_contact_with_no_reference_gap_is_worse_in_the_gauge_and_the_gate():
    ref = {'0': {'hips/hand': 5.0, 'hips/forearm': 4.0}}
    gauge = mr.ClearanceGauge({'0': (4.0, 'hips')}, ref, 1.0)
    now = {'0': {'hips/hand': 5.0, 'hips/forearm': 4.0, 'chest/forearm': -2.0}}
    rel = gauge.relate({'0': (-2.0, 'chest')}, now)
    assert rel['0'][0] < gauge.before['0'][0] - 1e-6 and rel['0'][1] == 'chest/forearm'
    assert gauge.why['0']['why'] == mr.PART_NO_CONTACT and gauge.why['0']['floor_cm'] == 1.0
    bad = mr.parts_worse(now['0'], ref['0'], {}, 1.0)
    assert list(bad) == ['chest/forearm'] and bad['chest/forearm']['floor_cm'] == 1.0


def test_a_pair_excused_on_the_reference_carries_its_excuse_when_it_is_measured():
    why = 'excused: the arm leaving chest, which holds its shoulder'
    bad = mr.parts_worse({'chest/forearm': 0.5}, {}, {'chest/forearm': why}, 1.0)
    assert bad['chest/forearm']['why'] == why
    gauge = mr.ClearanceGauge({'0': (3.0, 'hips')}, {'0': {}}, 1.0, {'0': {'chest/forearm': why}})
    gauge.relate({'0': (0.5, 'chest')}, {'0': {'chest/forearm': 0.5}})
    assert gauge.why['0']['why'] == why


def test_the_landed_gate_reads_the_shared_rule():
    src = inspect.getsource(run.free_arm_check)
    assert 'mr.parts_worse(' in src and 'detail_excused=' in src


# --- 2. coverage: a frame the reference or the landed read cannot measure is unknown, and fails ------------------

def test_a_frame_the_reference_cannot_read_is_unknown_and_fails():
    frames, prof, rec, model, after = _landed()
    came = {k: dict(v) for k, v in model.frames.items()}
    del came['3']['hand_l']                               # the reference loses frame 3's hand
    m = copy.copy(model)                                  # the stage's model (the push's steps are read off it)
    m.frames = came
    r = run.free_arm_check(dict(rec, applied=False), m, after, prof, ROLES)
    lc = r['landed_clearance']['l']
    assert not r['passed'] and lc['verdict'] == 'unknown' and lc['unknown_frames'] == ['3']


def test_an_arm_with_no_reference_read_at_all_is_unknown_not_clear():
    frames, prof, rec, model, after = _landed()
    none = {'colliders': dict(prof['colliders'], shapes=[c for c in prof['colliders']['shapes']
                                                          if not c['owner'].startswith('lowerarm')])}
    r = run.free_arm_check(rec, model, after, none, ROLES)
    lc = r['landed_clearance']['l']
    assert not r['passed'] and lc['verdict'] == 'unknown' and len(lc['unknown_frames']) == len(model.keys)


def test_a_rest_not_measurable_where_it_ships_publishes_no_clearance(monkeypatch):
    fr, n = _fr50()
    real = mr.arm_body_clearance

    def blind(frames, *a, **kw):        # the shipping pose (marked) reads nothing
        if any('__shipping__' in f for f in frames.values()):
            return {}
        return real(frames, *a, **kw)
    monkeypatch.setattr(mr, 'arm_body_clearance', blind)
    out, rec = mr.arm_rest_pose(fr, PARENTS, ROLES, _torso(), 'l', facing=n,
                                assemble=lambda f: dict(f, __shipping__=None))
    assert rec['cleared'] is None and rec['clear_cm'] is None and rec.get('clear_unknown')
    assert rec['solve_clear_cm'] is not None


# --- 3. assets: a previous result survives; a faced arm with no elbow is dropped before any stage writes ----------

class _Dest:
    def __init__(self, held, grid=None):
        self.held, self.grid, self.calls = held, grid, []

    def py(self, code):
        self.calls.append(('py', code))
        return {'complete': True, 'registry': list(self.held), 'disk': []}

    def run_file(self, path, timeout=None, **cfg):
        self.calls.append(('run_file', cfg.get('MOCAP_RETARGET_ACTION')))
        return {'ok': True, 'samples': {'0': {}}, **(self.grid or {})}


def test_a_run_refuses_a_revision_holding_packages_it_did_not_record_unless_told_to_replace_them(tmp_path):
    # (fifth review: the rule is the revision's package record; a recorded result is the run's to remake)
    record = str(tmp_path / 'assets.json')
    ops = _Dest(['/Game/MT/Mocap/b/r3/Kh/RTG_b_to_Kh', '/Game/MT/Mocap/b/r3/Kh/Kh_take'])
    try:
        run.destination_guard(ops, '/Game/MT/Mocap/b/r3', record=record)
        raise AssertionError('started on a revision holding unrecorded packages')
    except RuntimeError as exc:
        assert '2 package(s) the pipeline did not record' in str(exc)
    assert run.destination_guard(ops, '/Game/MT/Mocap/b/r3', replace=True, record=record)['foreign'] == sorted(ops.held)
    assert run.destination_guard(_Dest([]), '/Game/MT/Mocap/b/r4', record=record)['assets'] == []
    src = inspect.getsource(run.run)
    assert src.index('destination_guard(') < src.index('_run(')
    assert '--replace' in inspect.getsource(run.main)


def test_a_faced_arm_on_a_bake_of_another_grid_is_refused_before_any_stage_writes():
    from test_mocap_free_arm import DT, FREE_FLEX, PARENTS, _KeyedOps, _offset_elbow_bake, _profile
    _, rest, frames, _, _ = _offset_elbow_bake()
    n = len(frames)
    faced = {'l': {'upperarm_l': [1.0, 0.0, 0.0, 0.0]}}
    flex = {'l': _src(FREE_FLEX)}
    src_grid = {'frames': n - 1, 'length_s': (n - 1) * DT}
    other = dict(src_grid, frames=2 * (n - 1))
    got = run.faced_elbow_refusal(_KeyedOps(frames), '/Game/X', n, ROLES, PARENTS, _profile(), rest, other, faced,
                                  flex)
    assert got and mr.FACED_WITHOUT_ELBOW in got[0] and 'time grid' in got[0]
    assert run.faced_elbow_refusal(_KeyedOps(frames), '/Game/X', n, ROLES, PARENTS, _profile(), rest, src_grid,
                                   faced, flex) == []
    idle = _KeyedOps(frames)
    assert run.faced_elbow_refusal(idle, '/Game/X', n, ROLES, PARENTS, _profile(), rest, other, {'l': None},
                                   flex) == [] and not idle.calls
    assert run.faced_elbow_refusal(_KeyedOps(frames), '/Game/X', n, ROLES, PARENTS, _profile(), rest, src_grid,
                                   faced, {'l': dict(flex['l'], flex=None)})
    src = inspect.getsource(run._run)
    at = src.index('bake_precheck(')
    assert at < src.index('carry_clip and not bake.get(') and at < src.index('pivot_write(')
    assert 'ap.delete_asset(ops, baked)' in src[at:at + 400]


# --- 4. the ease's unresolved frames are a named problem -----------------------------------------------------------

def test_the_ease_leaving_frames_unresolved_fails_with_its_own_problem():
    frames, prof, rec, model, after = _landed()
    arms = {'l': dict(rec['arms']['l'], attenuation=dict(rec['arms']['l'].get('attenuation') or {},
                                                         unresolved=['5', '6']))}
    r = run.free_arm_check(dict(rec, arms=arms), model, after, prof, ROLES)
    assert not r['passed'] and any(mr.FREE_ARM_EASE_UNRESOLVED in p for p in r['problems'])


# --- 5. every guarded frame explained ---------------------------------------------------------------------------

def test_each_guarded_frame_says_which_pair_asked_and_which_were_ramped():
    rest_local, frames, prof = _post_behind_the_forearm()
    model, rec = mr.free_arm_align(frames, PARENTS, ROLES, rest_local, NONE, ['l'], profile=prof,
                                   source_flex={'l': _src(FREE_FLEX)})
    cor = rec['l']['elbow']['guard']['corrected']
    direct = [e for es in cor.values() for e in es if e['direct']]
    ramped = [e for es in cor.values() for e in es if not e['direct']]
    assert direct and {e['pair'] for e in direct} == {'bump/hand'}
    for e in direct:
        assert e['leg'] in ('elbow_side', 'elbow_flex') and e['cm'] < e['floor_cm'] <= 1.0 and e['ref_cm'] > 1.0
    assert all(e['pair'] is None for e in ramped)
    assert set(cor) >= {'5', '6', '7'}
