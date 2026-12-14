"""The retarget stage's time, attributed (mocap_retarget_run.timed): a RETARGET_TIME line per hero per step, the same
rows on the stage's record, the call counts, the opt-in profile, and no change to anything a step computes."""
import os
import pstats

import pytest

import mocap_intake as mi
import mocap_retarget as mr
import mocap_retarget_run as run
import test_mocap_pivot as tp


def _pivot(ops, wrap):
    canon = {'frames': {'source_frame': [100, 101, 102, 103, 104]}}
    labels = {'contacts': [{'foot': 'r', 'landmark': 'both', 'source_frames': [101, 104],
                            'phases': [{'landmark': 'ball', 'source_frames': [101, 104]}]}]}

    def call():
        return run.pivot_write(ops, labels, canon, '/Game/X', tp.ROLES, tp.PARENTS, tp.LANDMARKS, 5)
    if not wrap:
        return call()
    with run.timed('X', 'pivot_write'):
        return call()


def test_a_timed_step_prints_its_line_and_changes_nothing_it_computes(capsys):
    samples = tp.body_frames([0.0, 0.1, 0.2, 0.3, 0.4], [0.0, 0.1, 0.2, 0.3, 0.4])
    bare_ops, timed_ops = tp.FakeOps(samples), tp.FakeOps(samples)
    bare = _pivot(bare_ops, wrap=False)
    del run.TIMES[:]
    with_timing = _pivot(timed_ops, wrap=True)
    assert with_timing == bare and timed_ops.calls == bare_ops.calls
    line = [ln for ln in capsys.readouterr().out.splitlines() if ln.startswith('RETARGET_TIME ')]
    assert len(line) == 1 and line[0].split()[1:3] == ['X', 'pivot_write']
    assert 'io=' in line[0] and 'calls=' in line[0]
    row = run.TIMES[0]
    assert (row['hero'], row['step']) == ('X', 'pivot_write')
    assert row['seconds'] >= row['io_seconds'] >= 0.0


def test_the_editor_share_is_what_the_host_spent_in_editor_calls(capsys):
    import editor_ops
    ops = editor_ops.EditorOps.__new__(editor_ops.EditorOps)
    ops.client = type('C', (), {'run_file': lambda self, path, timeout=None, **cfg: {'ok': path}})()
    del run.TIMES[:]
    with run.timed('X', 'io'):
        assert ops.run_file('a.py') == {'ok': 'a.py'}
        assert ops.run_file('b.py') == {'ok': 'b.py'}
    assert run.TIMES[0]['io_calls'] == 2 and 0.0 <= run.TIMES[0]['io_seconds'] <= run.TIMES[0]['seconds']


def test_the_counts_are_the_change_over_the_step(capsys):
    del run.TIMES[:]
    mr.tally('frames_at')
    with run.timed('X', 'step'):
        mr.tally('frames_at')
        mr.tally('frames_at')
        mr.tally('push_iter')
    assert run.TIMES[-1]['counts'] == {'frames_at': 2, 'push_iter': 1}
    out = capsys.readouterr().out
    assert 'frames_at=2 push_iter=1' in out


def test_a_step_that_raises_is_still_timed_and_the_error_passes(capsys):
    del run.TIMES[:]
    with pytest.raises(ValueError):
        with run.timed('X', 'step'):
            raise ValueError('x')
    assert run.TIMES[-1]['step'] == 'step'


def test_the_stage_record_carries_the_rows(tmp_path, monkeypatch):
    def fake(args):
        with run.timed('X', 'bake'):
            pass
        return True
    monkeypatch.setattr(mi, '_editor', lambda: None)
    monkeypatch.setattr(mi, '_retarget', fake)
    ctx = {'batch': 'B1', 'revision': 1, 'bodies': ['A'], 'out_root': str(tmp_path), 'tests_root': str(tmp_path)}
    out = mi.retarget(ctx, {'convert': {'paths': {'canon': 'c', 'fbx': 'f', 'record': 'r'}, 'clip': 'walk'}})
    assert [(r['hero'], r['step']) for r in out['timing']] == [('X', 'bake')]


def test_the_profile_env_var_dumps_stats_and_without_it_nothing_is_written(tmp_path, monkeypatch):
    monkeypatch.delenv(run.PROFILE_ENV, raising=False)
    assert run._profile_start() is None
    run._profile_stop(None)
    assert os.listdir(str(tmp_path)) == []
    target = tmp_path / 'sub' / 'retarget.prof'
    monkeypatch.setenv(run.PROFILE_ENV, str(target))
    prof = run._profile_start()
    sum(range(1000))
    run._profile_stop(prof)
    assert os.path.isfile(str(target)) and pstats.Stats(str(target)).total_calls > 0
