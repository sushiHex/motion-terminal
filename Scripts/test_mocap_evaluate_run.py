"""Host tests for Scripts/mocap_evaluate_run.py: the source take and its landmark approximation, the injected slide
(the evaluate stage's proven-OFF), parity pairs, and the committed 07_01 evidence."""
import json
import math
import os

import pytest

import acclaim as ac
import mocap_evaluate as ev
import mocap_evaluate_run as mer

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MOCAP = os.path.join(REPO, 'Plugins', 'MotionTerminal', 'Tests', 'Mocap')


def _canon(n=40):
    """root -> l/r hip -> foot -> toes; the right foot planted, the left swinging; the body walks +X 1 cm a frame."""
    bones = [{'name': 'root', 'parent': None, 'rest_offset': [0.0, 0.0, 0.0], 'rest_rotation': [1.0, 0, 0, 0]}]
    for s, y in (('l', 10.0), ('r', -10.0)):
        bones += [{'name': s + 'foot', 'parent': 'root', 'rest_offset': [0.0, y, -80.0], 'rest_rotation': [1.0, 0, 0, 0]},
                  {'name': s + 'toes', 'parent': s + 'foot', 'rest_offset': [12.0, 0.0, -6.0],
                   'rest_rotation': [1.0, 0, 0, 0]}]
    swing = lambda k: ac._normalise([math.cos(0.01 * k), 0.0, math.sin(0.01 * k), 0.0])
    q = {b['name']: [[1.0, 0, 0, 0]] * n for b in bones}
    q['lfoot'] = [swing(k) for k in range(n)]
    return {'fps': 120, 'bones': bones,
            'frames': {'source_frame': list(range(1, n + 1)), 't_s': [k / 120 for k in range(n)],
                       'pelvis_t': [[0.0, 0.0, 86.0] for _ in range(n)], 'local_q': q}}


BANDS = {'status': 'test', 'bands': {'slide_cm': [0.0, 2.0], 'ground_min_cm': [-1.5, 3.0],
                                     'ground_max_cm': [-1.5, 6.0], 'sampler_parity_cm': [0.0, 0.1]},
         'tolerances': {'clearance_cm': 0.01, 'source_excess_cm': 1.0}}
LABELS = {'clip': 'c', 'contacts': [{'foot': 'r', 'landmark': 'both', 'source_frames': [5, 30]}], 'airborne': []}


def _rows(take):
    return {(r['measurement'], r['foot'], r['landmark']): r
            for r in ev.measure_take(take, LABELS, BANDS, declared=[1, 40]) if r['measurement'] in ('slide',
                                                                                                    'ground_min')}


def test_the_source_landmarks_sit_on_the_rest_ground_under_the_ankle_and_toes():
    canon = _canon()
    lm = mer.source_landmarks(canon)
    take = mer.source_take(canon, 'c')
    first = take['samples'][0]['landmarks']['r']
    # the rest ground is the lowest rest joint (the toes, 86 cm below the hips): standing, the right foot's points
    # are on it, the heel straight below the ankle
    assert first['ball']['clearance_cm'] == pytest.approx(0.0, abs=1e-9)
    assert first['heel']['clearance_cm'] == pytest.approx(0.0, abs=1e-9)
    assert first['heel']['position'][:2] == pytest.approx([0.0, -10.0])
    assert lm['l']['foot_bone'] == 'lfoot' and lm['l']['ball_bone'] == 'ltoes'


def test_a_planted_foot_passes_and_the_injected_slide_fails_it_for_slide():
    canon = _canon()
    clean = _rows(mer.source_take(canon, 'c'))
    assert clean[('slide', 'r', 'heel')]['state'] == 'accepted' and clean[('slide', 'r', 'heel')]['measured'] < 1e-9
    slid = _rows(mer.source_take(mer.inject_slide(canon, [5, 30], 6.0), 'c'))
    for lm in ('heel', 'ball'):
        r = slid[('slide', 'r', lm)]
        assert r['state'] == 'rejected' and r['measured'] == pytest.approx(6.0)
        assert slid[('ground_min', 'r', lm)]['state'] == 'accepted'          # only the slide changed
    assert canon['frames']['pelvis_t'][20][0] == 0.0                         # the input is not mutated


def test_the_injected_slide_ramps_inside_the_window_and_holds_after_it():
    out = mer.inject_slide(_canon(), [5, 30], 6.0)
    x = [p[0] for p in out['frames']['pelvis_t']]
    sf = out['frames']['source_frame']
    assert x[sf.index(5)] == 0.0 and x[sf.index(30)] == pytest.approx(6.0) and x[-1] == pytest.approx(6.0)
    assert x[sf.index(17)] == pytest.approx(6.0 * 12 / 25)


def test_parity_pairs_compare_each_landmark_from_both_readings():
    canon = _canon()
    lm = mer.source_landmarks(canon)
    take = mer.source_take(canon, 'c')
    sampled = {str(k): s['bones'] for k, s in enumerate(take['samples'])}
    posed = {'0': sampled['0'], '20': {b: dict(v, t=[v['t'][0] + 0.05, v['t'][1], v['t'][2]])
                                       for b, v in sampled['20'].items()}}
    pairs = mer.parity_pairs(canon, sampled, posed, lm)
    assert len(pairs) == 8 and {p['source_frame'] for p in pairs} == {1, 21}
    d = {p['source_frame']: math.dist(p['sampled'], p['posed']) for p in pairs}
    assert d[1] == pytest.approx(0.0) and d[21] == pytest.approx(0.05)


def test_the_committed_labels_and_bands_are_valid_inputs():
    with open(os.path.join(MOCAP, 'labels', 'cmu07', '07_01.json'), encoding='utf-8') as fh:
        labels = json.load(fh)
    with open(os.path.join(MOCAP, 'thresholds.json'), encoding='utf-8') as fh:
        bands = json.load(fh)
    ev.check_labels(labels)
    ev.check_bands(bands)
    assert labels['status'].startswith('confirmed') and bands['status'].startswith('confirmed')
    assert bands.get('chosen_by')                         # who chose the bands travels into every record


def test_the_recorded_07_01_evaluation():
    with open(os.path.join(MOCAP, 'evaluate_evidence_07_01.json'), encoding='utf-8') as fh:
        e = json.load(fh)
    take, off = e['take'], e['proven_off_injected_slide']
    assert all(r['measured'] is not None for b in take['subjects'].values() for r in b['rows'])
    for body in ('ParagonAurora', 'ParagonGrux'):
        assert take['subjects'][body]['parity_cm'] <= 0.1                    # the sampler agrees with a posed mesh
    # the injection turns only the injected window's slide rows red, for slide
    clean = {r['row']: r for r in take['subjects']['source']['rows']}
    slid = {r['row']: r for r in off['subjects']['source']['rows']}
    changed = sorted(k for k in clean if clean[k]['state'] != slid[k]['state'])
    assert changed == ['slide:r:ball:5-50', 'slide:r:heel:5-50']
    assert all(slid[k]['state'] == 'rejected' and slid[k]['measured'] > 6.0 for k in changed)


def test_a_retarget_row_vouches_only_for_its_own_bake_of_this_take():
    row = {'baked': '/Game/MT/Mocap/b/r1/A/A_c_Anim', 'source_import': {'canon_sha256': 'c' * 64}}
    assert mer.row_problem(row, '/Game/MT/Mocap/b/r1/A/A_c_Anim', 'c' * 64) is None
    assert 'not' in mer.row_problem(row, '/Game/MT/Mocap/b/r1/A/A_other_Anim', 'c' * 64)
    assert 'canonical' in mer.row_problem(row, '/Game/MT/Mocap/b/r1/A/A_c_Anim', 'd' * 64)


def test_a_posed_probe_that_never_moved_is_caught():
    sampled = {'0': {'foot': {'t': [0, 0, 0]}}, '10': {'foot': {'t': [30, 0, 0]}}}
    assert mer.stale_pose(sampled, {'0': {'foot': {'t': [0, 0, 0]}}, '10': {'foot': {'t': [30, 0, 0]}}}) is None
    assert 'did not move' in mer.stale_pose(sampled, {'0': {'foot': {'t': [0, 0, 0]}}, '10': {'foot': {'t': [0, 0, 0]}}})
    still = {'0': {'foot': {'t': [0, 0, 0]}}, '10': {'foot': {'t': [0.2, 0, 0]}}}         # the take holds still
    assert mer.stale_pose(still, {'0': {'foot': {'t': [0, 0, 0]}}, '10': {'foot': {'t': [0, 0, 0]}}}) is None


def test_a_posed_read_that_lags_its_frame_is_read_again_and_one_that_never_moves_still_fails():
    """r47 (07_01): the probe read frame 0's pose a second after frame 105 was set while the editor ticked at 9.5 fps.
    A lagging read is read again (up to POSED_READS); a probe stuck at one pose reads the same every time and
    stale_pose still catches it."""
    sampled = {'0': {'foot': {'t': [0, 0, 0]}}, '10': {'foot': {'t': [30, 0, 0]}}}

    class Probe:
        def __init__(self, lag):
            self.lag, self.pose, self.reads = lag, [0, 0, 0], 0

        def run_file(self, script, **kw):
            if kw['MOCAP_EVAL_ACTION'] == 'posed_set':
                self.want, self.left = sampled[str(kw['FRAME'])]['foot']['t'], self.lag
                return {}
            self.reads += 1
            if self.left is not None:
                if self.left <= 0:
                    self.pose = list(self.want)
                self.left -= 1
            return {'bones': {'foot': {'t': list(self.pose)}}}

    late = Probe(lag=2)                                    # catches up on the third read
    got = mer.read_posed(late, 'me', 'mesh', 'seq', ['foot'], [0, 10], sampled, 'Body', sleep=lambda s: None)
    assert got['10']['foot']['t'] == [30, 0, 0] and mer.stale_pose(sampled, got) is None
    stuck = Probe(lag=None)                                # never re-evaluated
    got = mer.read_posed(stuck, 'me', 'mesh', 'seq', ['foot'], [0, 10], sampled, 'Body', sleep=lambda s: None)
    assert stuck.reads == 1 + mer.POSED_READS and 'did not move' in mer.stale_pose(sampled, got)


def test_the_time_state_probe_annotates_a_stale_pose_and_never_raises():
    state = {'ok': True, 'custom_time_step': 'MoviePipelineCustomTimeStep', 'use_fixed_time_step': True,
             'fixed_delta_time': 0.0333, 'delta_time': 0.0, 'current_time': 12.5}

    class Ops:
        def __init__(self, got=None, boom=None):
            self.got, self.boom, self.scripts = got, boom, []

        def py(self, script, timeout=None):
            self.scripts.append(script)
            if self.boom:
                raise self.boom
            return self.got

    ops = Ops(state)
    note = mer.time_state_note(ops)
    assert 'MoviePipelineCustomTimeStep' in note and "'delta_time': 0.0" in note
    assert 'hasattr(RS, ' in ops.scripts[0]                        # an older binary answers None, not an exception
    assert 'predates the probe' in mer.time_state_note(Ops(None))
    assert 'unreadable' in mer.time_state_note(Ops(boom=RuntimeError('editor gone')))
