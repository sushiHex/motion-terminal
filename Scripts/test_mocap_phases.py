"""Host tests for Scripts/mocap_phases.py: the heel/ball split of each labelled contact window, and its validator."""
import copy
import json
import os

import pytest

import mocap_evaluate as ev
import mocap_evaluate_run as mer
import mocap_phases as mp

FPS = 120.0
MOCAP = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'Plugins', 'MotionTerminal', 'Tests', 'Mocap')


def _take(heel, ball, first=0):
    """A take whose planted foot stands still at the given per-frame heel / ball clearances (cm)."""
    samples = []
    for k, (h, b) in enumerate(zip(heel, ball)):
        lm = {'heel': {'position': [0.0, 0.0, h], 'clearance_cm': h},
              'ball': {'position': [10.0, 0.0, b], 'clearance_cm': b}}
        samples.append({'source_frame': first + k, 'landmarks': {'r': lm, 'l': lm}})
    return {'samples': samples}


def _draft(monkeypatch, heel, ball, **kw):
    monkeypatch.setattr(mer, 'source_take', lambda canon, clip: _take(heel, ball))
    contacts = [{'foot': 'r', 'landmark': 'both', 'source_frames': [0, len(heel) - 1]}]
    return mp.draft_phases({'fps': FPS}, contacts, 'c', **kw)[0]


def _walk():
    # heel strike (heel down, toes up) 10 frames, flat 20, heel lifting over the ball 20
    heel = [0.2] * 10 + [0.3] * 20 + [0.3 + 0.4 * k for k in range(1, 21)]
    ball = [3.0] * 10 + [0.0] * 20 + [0.0] * 20
    return heel, ball


def test_walk_contact_is_heel_then_flat_then_ball(monkeypatch):
    c = _draft(monkeypatch, *_walk())
    # the heel stays under 1 cm through lift step k = 1 (0.7 cm) and passes it at k = 2 (1.1 cm), frame 31
    assert [(p['landmark'], p['source_frames']) for p in c['phases']] == [
        ('heel', [0, 9]), ('both', [10, 30]), ('ball', [31, 49])]
    assert c['landmark'] == 'both' and c['source_frames'] == [0, 49]   # the confirmed fields are untouched


def test_phases_are_contiguous_and_cover_the_window(monkeypatch):
    c = _draft(monkeypatch, *_walk())
    nxt = c['source_frames'][0]
    for p in c['phases']:
        assert p['source_frames'][0] == nxt
        nxt = p['source_frames'][1] + 1
    assert nxt - 1 == c['source_frames'][1]
    ev.check_labels({'contacts': [c]})


def test_a_too_short_run_is_merged_into_its_neighbour(monkeypatch):
    heel, ball = _walk()
    for k in range(20, 23):                        # 3 frames of heel lift in the flat run: jitter, not a roll
        heel[k] = 2.0
    c = _draft(monkeypatch, heel, ball)
    assert [p['landmark'] for p in c['phases']] == ['heel', 'both', 'ball']
    assert c['phases'][1]['source_frames'][0] == 10 and c['phases'][1]['source_frames'][1] >= 29


def test_a_window_shorter_than_the_minimum_is_one_phase(monkeypatch):
    c = _draft(monkeypatch, [0.2] * 4, [0.0] * 4)
    assert c['phases'] == [{'landmark': 'both', 'source_frames': [0, 3]}]


def test_a_fast_landmark_is_not_down(monkeypatch):
    # the ball slides at 120 cm/s on the ground: only the still heel is planted
    n = 20
    take = _take([0.2] * n, [0.0] * n)
    for k, s in enumerate(take['samples']):
        s['landmarks']['r']['ball'] = {'position': [10.0 + k, 0.0, 0.0], 'clearance_cm': 0.0}
    monkeypatch.setattr(mer, 'source_take', lambda canon, clip: take)
    c = mp.draft_phases({'fps': FPS}, [{'foot': 'r', 'landmark': 'both', 'source_frames': [0, n - 1]}], 'c')[0]
    assert c['phases'] == [{'landmark': 'heel', 'source_frames': [0, n - 1]}]


def test_a_window_without_samples_is_refused(monkeypatch):
    monkeypatch.setattr(mer, 'source_take', lambda canon, clip: _take([0.2] * 5, [0.0] * 5))
    with pytest.raises(ValueError):
        mp.draft_phases({'fps': FPS}, [{'foot': 'r', 'landmark': 'both', 'source_frames': [0, 9]}], 'c')


def _labels(phases):
    return {'contacts': [{'foot': 'r', 'landmark': 'both', 'source_frames': [0, 9], 'phases': phases}]}


def test_validator_accepts_a_covering_split():
    ev.check_labels(_labels([{'landmark': 'heel', 'source_frames': [0, 3]}, {'landmark': 'ball', 'source_frames': [4, 9]}]))


@pytest.mark.parametrize('phases', [
    [{'landmark': 'heel', 'source_frames': [0, 3]}, {'landmark': 'ball', 'source_frames': [5, 9]}],      # gap
    [{'landmark': 'heel', 'source_frames': [0, 5]}, {'landmark': 'ball', 'source_frames': [5, 9]}],      # overlap
    [{'landmark': 'heel', 'source_frames': [1, 9]}],                                                      # starts late
    [{'landmark': 'heel', 'source_frames': [0, 8]}],                                                      # ends early
    [{'landmark': 'toe', 'source_frames': [0, 9]}],                                                       # bad landmark
    [],
])
def test_validator_rejects_a_broken_split(phases):
    with pytest.raises(ev.EvaluationError):
        ev.check_labels(_labels(phases))


def test_the_label_files_still_validate_and_carry_phases():
    for rel in ('cmu07/07_01.json', 'cmu93/93_03.json'):
        with open(os.path.join(MOCAP, 'labels', rel), encoding='utf-8') as fh:
            labels = json.load(fh)
        ev.check_labels(labels)
        assert labels['status'].startswith('confirmed')
        assert labels['phases_status'].startswith('draft: heel/ball split')
        assert all('phases' in c for c in labels['contacts'])
