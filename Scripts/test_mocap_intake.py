"""The mocap operation (mocap_intake): stage order, resume, "not run", the cleanup after a failed import, the command
table entry. The stage bodies are fakes: nothing here needs Blender or the editor."""
import json
import os

import pytest

import asset_pipeline as ap
import mocap_intake as mi
import mocap_receive as mr
import mt
import stage_runner as sr
import unreal_mcp


@pytest.fixture
def world(tmp_path, monkeypatch):
    tests_root, out_root = str(tmp_path / 'tests'), str(tmp_path / 'out')
    os.makedirs(os.path.join(tests_root, 'labels', 'B1'))
    for rel, text in (('labels/B1/walk.json', '{}'), ('thresholds.json', '{}')):
        with open(os.path.join(tests_root, *rel.split('/')), 'w') as fh:
            fh.write(text)
    ran, fail = [], {}

    def fake(name):
        def run(ctx, records):
            ran.append(name)
            if fail.get(name):
                raise fail[name]
            return {'stage': name, 'needs': sorted(records)}
        return run
    monkeypatch.setattr(mr, 'receive_stage', lambda: sr.Stage('receive', fake('receive')))
    for name, attr in (('convert', 'convert'), ('import', 'import_take'), ('retarget', 'retarget'),
                       ('evaluate', 'evaluate')):
        monkeypatch.setattr(mi, attr, fake(name))
    ctx = mi.context('B1', 1, tests_root, out_root, config={'manifest': 'unused.json', 'bodies': ['A']})
    return ctx, ran, fail


def _operate(ctx, **kw):
    return mi.operate('B1', 1, ctx=ctx, log=lambda *_: None, **kw)


def test_the_stages_run_in_order_and_the_record_file_is_the_receive_modules_path(world):
    ctx, ran, _ = world
    code, states = _operate(ctx)
    assert code == 0 and ran == list(mi.STAGE_NAMES)
    assert [n for n, _ in states] == list(mi.STAGE_NAMES) and {s for _, s in states} == {'done'}
    assert os.path.isfile(mr.ledger_path(ctx['out_root'], 'B1', 1))
    assert [s.name for s in mi.stages()] == list(mi.STAGE_NAMES)


def test_resume_continues_from_the_failed_stage(world):
    ctx, ran, fail = world
    fail['retarget'] = RuntimeError('motion check failed')
    code, states = _operate(ctx)
    assert code == 1 and ran == ['receive', 'convert', 'import', 'retarget']
    assert dict(states) == {'receive': 'done', 'convert': 'done', 'import': 'done', 'retarget': 'failed',
                            'evaluate': 'pending'}
    fail.clear()
    del ran[:]
    code, states = _operate(ctx, resume=True)
    assert code == 0 and ran == ['retarget', 'evaluate']


def test_stage_starts_there_and_refuses_to_build_on_nothing(world):
    ctx, ran, _ = world
    _operate(ctx)
    del ran[:]
    assert _operate(ctx, start='import')[0] == 0 and ran == ['import', 'retarget', 'evaluate']
    os.remove(mr.ledger_path(ctx['out_root'], 'B1', 1))
    del ran[:]
    code, _ = _operate(ctx, start='retarget')
    assert code == 1 and ran == []


def test_a_stage_that_cannot_run_is_not_run_never_passed_and_stops_the_rest(world):
    ctx, ran, fail = world
    fail['import'] = mi.NotRun('no editor reachable')
    code, states = _operate(ctx)
    assert code == mi.NOT_RUN_EXIT and ran == ['receive', 'convert', 'import']
    assert dict(states) == {'receive': 'done', 'convert': 'done', 'import': 'not run', 'retarget': 'pending',
                            'evaluate': 'pending'}
    fail.clear()
    del ran[:]
    assert _operate(ctx, resume=True)[0] == 0 and ran == ['import', 'retarget', 'evaluate']


@pytest.mark.parametrize('stage', ['import_take', 'retarget', 'evaluate'])
def test_the_editor_stages_are_not_run_without_the_editor(stage, tmp_path, monkeypatch):
    import editor_ops

    def refuse(*a, **k):
        raise unreal_mcp.NotReachable('connection refused')
    monkeypatch.setattr(editor_ops, 'shared', refuse)
    monkeypatch.setattr(mi, '_retarget', lambda a: pytest.fail('the retarget must not start'))
    monkeypatch.setattr(mi, '_evaluate', lambda a: pytest.fail('the evaluation must not start'))
    paths = {'canon': 'c', 'fbx': 'f', 'record': 'r'}
    ctx = {'batch': 'B1', 'revision': 1, 'bodies': ['A'], 'out_root': str(tmp_path), 'tests_root': str(tmp_path),
           'invocation': 'x'}
    records = {'convert': {'paths': paths, 'clip': 'walk'}, 'retarget': {'rows': 'r'}}
    monkeypatch.setattr(mi, '_read_json', lambda p: {})
    with pytest.raises(mi.NotRun):
        getattr(mi, stage)(ctx, records)


def test_convert_without_blender_is_not_run(monkeypatch):
    monkeypatch.setattr(mi.mocap_fbx, 'find_blender', lambda: None)
    receipt = {'revision': 1, 'clips': [{'id': 'walk'}]}
    with pytest.raises(mi.NotRun, match='no Blender'):
        mi.convert({}, {'receive': receipt})


def test_convert_takes_one_clip_only():
    with pytest.raises(RuntimeError, match='one clip'):
        mi.convert({}, {'receive': {'revision': 1, 'clips': [{}, {}]}})


def _import_world(tmp_path, monkeypatch, passed):
    from test_mocap_failclosed_fifth import _Editor
    ops = _Editor()
    monkeypatch.setattr(mi, '_editor', lambda: ops)
    monkeypatch.setattr(mi, '_short', lambda body: body)
    record = {'sha256': {'canonical': 'c'}}
    monkeypatch.setattr(mi, '_read_json', lambda p: record)
    written = []
    monkeypatch.setattr(mi, '_write_json', lambda p, v: written.append(v))
    monkeypatch.setattr(mi.mocap_import, 'compare', lambda *a: {'passed': passed})
    monkeypatch.setattr(mi.mocap_import, 'with_import',
                        lambda r, res: dict(r, unreal_expectation={'status': 'verified'}))
    ctx = {'batch': 'B1', 'revision': 2, 'out_root': str(tmp_path)}
    return ops, ctx, {'convert': {'paths': {'canon': 'c', 'fbx': 'f', 'record': 'r'}, 'clip': 'c'}}, written


def test_a_failed_comparison_deletes_what_the_import_made_and_writes_nothing(tmp_path, monkeypatch):
    ops, ctx, records, written = _import_world(tmp_path, monkeypatch, passed=False)
    with pytest.raises(RuntimeError, match='does not equal'):
        mi.import_take(ctx, records)
    assert ops.actions == ['import'] and ops.assets == set() and written == []
    assert sorted(ops.deleted) == sorted(ops.imported('/Game/MT/Mocap/B1/r2'))


def test_a_passed_comparison_keeps_the_import_and_records_it(tmp_path, monkeypatch):
    ops, ctx, records, written = _import_world(tmp_path, monkeypatch, passed=True)
    out = mi.import_take(ctx, records)
    made = ops.imported('/Game/MT/Mocap/B1/r2')
    assert ops.actions == ['import'] and out == {'dest': '/Game/MT/Mocap/B1/r2', 'expectation': 'verified',
                                                 'assets': made}
    assert written[0]['unreal_expectation']['status'] == 'verified'
    assert ap.read_owned(mi._assets(ctx)) == set(made)


def test_a_retarget_that_fails_its_check_fails_the_stage(tmp_path, monkeypatch):
    monkeypatch.setattr(mi, '_editor', lambda: None)
    monkeypatch.setattr(mi, '_retarget', lambda args: False)
    ctx = {'batch': 'B1', 'revision': 1, 'bodies': ['A'], 'out_root': str(tmp_path), 'tests_root': str(tmp_path)}
    with pytest.raises(RuntimeError, match='motion check'):
        mi.retarget(ctx, {'convert': {'paths': {'canon': 'c', 'fbx': 'f', 'record': 'r'}, 'clip': 'walk'}})


def test_the_retarget_pivots_on_the_evaluations_labels(tmp_path, monkeypatch):
    """#60: the run gets the same labels file the evaluation judges against, with the pivot on, and a labels edit
    changes the retarget stage's inputs (the phases drive the pivot)."""
    seen = []
    monkeypatch.setattr(mi, '_editor', lambda: None)
    monkeypatch.setattr(mi, '_retarget', lambda args: seen.append(args) or True)
    ctx = {'batch': 'B1', 'revision': 1, 'bodies': ['A'], 'out_root': str(tmp_path), 'tests_root': str(tmp_path)}
    mi.retarget(ctx, {'convert': {'paths': {'canon': 'c', 'fbx': 'f', 'record': 'r'}, 'clip': 'walk'}})
    assert seen[0].labels == mi._labels(ctx, 'walk') and seen[0].no_pivot is False
    assert mi._retarget_inputs(ctx)['labels'] == {}            # no labels folder: recorded as none
    os.makedirs(str(tmp_path / 'labels' / 'B1'))
    path = str(tmp_path / 'labels' / 'B1' / 'walk.json')
    with open(path, 'w') as fh:
        fh.write('{"contacts": []}')
    before = mi._retarget_inputs(ctx)
    with open(path, 'w') as fh:
        fh.write('{"contacts": [], "phases_status": "draft"}')
    after = mi._retarget_inputs(ctx)
    assert set(before['labels']) == {'walk.json'} and before != after


@pytest.mark.parametrize('changed', ['carry', 'profile', 'extras'])
def test_a_change_to_anything_the_retarget_reads_makes_the_stage_stale(tmp_path, monkeypatch, changed):
    """The code and the profile's sections: test_retarget_stale."""
    carry = tmp_path / 'carry.json'
    carry.write_text('{"floor_clear_cm": 1}')
    repo = tmp_path / 'repo'
    (repo / 'HeroProfiles' / 'dynamics').mkdir(parents=True)
    (repo / 'HeroProfiles' / 'A.json').write_text('{"primary": {"mesh": "m"}}')
    monkeypatch.setattr(mi, 'CARRY', str(carry))
    monkeypatch.setattr(mi.mr, 'REPO', str(repo))
    ctx = {'batch': 'B1', 'revision': 1, 'bodies': ['A'], 'out_root': str(tmp_path), 'tests_root': str(tmp_path)}
    before = mi._retarget_inputs(ctx)
    if changed == 'carry':
        carry.write_text('{"floor_clear_cm": 2}')
    elif changed == 'profile':
        (repo / 'HeroProfiles' / 'A.json').write_text('{"primary": {"mesh": "n"}}')
    else:
        (repo / 'HeroProfiles' / 'dynamics' / 'A.json').write_text('{}')
    assert mi._retarget_inputs(ctx) != before


def test_a_resume_that_asks_to_record_the_arms_re_runs_the_retarget(tmp_path):
    ctx = {'batch': 'B1', 'revision': 1, 'bodies': ['A'], 'out_root': str(tmp_path), 'tests_root': str(tmp_path)}
    assert mi._retarget_inputs(ctx) != mi._retarget_inputs(dict(ctx, record_arms=True))
    assert mi._retarget_inputs(ctx) != mi._retarget_inputs(dict(ctx, record_legs=True))


@pytest.mark.parametrize('switch', ['arm_facing', 'arm_shoulder'])
def test_the_free_arm_switches_reach_the_retarget_and_its_resume_key(tmp_path, monkeypatch, switch):
    """review of 19027d1: an OFF run must not be taken for a finished ON run on --resume, and the stage must run what
    the operation was asked for."""
    ctx = {'batch': 'B1', 'revision': 1, 'bodies': ['A'], 'out_root': str(tmp_path), 'tests_root': str(tmp_path)}
    assert mi._retarget_inputs(ctx) != mi._retarget_inputs(dict(ctx, **{switch: False}))
    assert mi._retarget_inputs(ctx) == mi._retarget_inputs(dict(ctx, **{switch: True}))     # on is the default
    seen = []
    monkeypatch.setattr(mi, '_editor', lambda: None)
    monkeypatch.setattr(mi, '_retarget', lambda args: seen.append(args) or True)
    for on in (True, False):
        mi.retarget(dict(ctx, **{switch: on}), {'convert': {'paths': {'canon': 'c', 'fbx': 'f', 'record': 'r'},
                                                            'clip': 'walk'}})
        assert getattr(seen[-1], switch) is on
    got = []
    monkeypatch.setattr(mi, 'operate', lambda *a, **kw: got.append(kw) or (0, []))
    mi.main(['B1', '1', '--no-' + switch.replace('_', '-')])
    assert got[-1][switch] is False


def test_a_rejected_evaluation_is_a_finished_stage(tmp_path, monkeypatch):
    monkeypatch.setattr(mi, '_editor', lambda: None)
    monkeypatch.setattr(mi, '_evaluate', lambda args: {'decisions': {'walk': 'rejected'}, 'sign_off': 'x',
                                                       '_brief': 'written'})
    ctx = {'batch': 'B1', 'revision': 1, 'bodies': ['A'], 'out_root': str(tmp_path), 'tests_root': str(tmp_path),
           'invocation': 'i'}
    out = mi.evaluate(ctx, {'convert': {'paths': {'canon': 'c'}, 'clip': 'walk'}, 'retarget': {'rows': 'r'}})
    assert out['decisions'] == {'walk': 'rejected'} and out['brief'] == 'written'


def _batch(tmp_path, config, name='B1'):
    os.makedirs(str(tmp_path / 'batches'), exist_ok=True)
    with open(str(tmp_path / 'batches' / (name + '.json')), 'w') as fh:
        json.dump(config, fh)


def test_the_batch_config_names_the_manifest_and_the_cast(tmp_path):
    _batch(tmp_path, {'manifest': 'deliveries/B1/manifest.json', 'bodies': ['X', 'Y', 'Z']})
    ctx = mi.context('B1', 3, str(tmp_path), str(tmp_path / 'out'))
    assert ctx['bodies'] == ['X', 'Y', 'Z']
    assert ctx['manifest'] == os.path.join(mr.REPO, 'deliveries', 'B1', 'manifest.json')
    with pytest.raises(SystemExit):
        mi.load_config(str(tmp_path), 'nope')


def test_a_batch_without_a_cast_fails_with_a_message_not_a_hidden_list(tmp_path):
    _batch(tmp_path, {'manifest': 'm.json'})
    with pytest.raises(SystemExit) as exc:
        mi.context('B1', 1, str(tmp_path), str(tmp_path / 'out'))
    assert 'bodies' in str(exc.value) and 'B1.json' in str(exc.value)
    for bad in ([], 'ParagonX', ['A', 'A'], ['A', ''], [1]):
        with pytest.raises(SystemExit):
            mi.context('B1', 1, str(tmp_path), str(tmp_path), config={'manifest': 'm.json', 'bodies': bad})


def test_the_stage_scripts_default_to_the_batchs_cast_and_an_explicit_list_wins(tmp_path, monkeypatch):
    import mocap_cast
    import mocap_evaluate_run
    import mocap_retarget_run
    import mocap_review
    monkeypatch.setattr(mocap_cast, 'TESTS_ROOT', str(tmp_path))
    _batch(tmp_path, {'manifest': 'm.json', 'bodies': ['X', 'Y', 'Z']})
    seen = []
    monkeypatch.setattr(mocap_review, 'run', lambda a: seen.append(a.bodies) or 0)
    monkeypatch.setattr(mocap_retarget_run, 'run', lambda a: seen.append(a.bodies) or True)
    monkeypatch.setattr(mocap_evaluate_run, 'run', lambda a: seen.append(a.bodies) or {'decisions': {}, 'sign_off': 0})
    mocap_review.main(['B1', '1', 'clip'])
    mocap_review.main(['B1', '1', 'clip', '--bodies', 'Q'])
    mocap_retarget_run.main(['--fbx', 'f', '--canon', 'c', '--record', 'r', '--batch', 'B1'])
    mocap_retarget_run.main(['--fbx', 'f', '--canon', 'c', '--record', 'r', '--batch', 'B1', '--bodies', 'Q', 'R'])
    mocap_evaluate_run.main(['--canon', 'c', '--batch', 'B1'])
    mocap_evaluate_run.main(['--canon', 'c', '--batch', 'B1', '--bodies', 'Q'])
    assert seen == [['X', 'Y', 'Z'], ['Q'], ['X', 'Y', 'Z'], ['Q', 'R'], ['X', 'Y', 'Z'], ['Q']]
    _batch(tmp_path, {'manifest': 'm.json'}, name='B2')
    with pytest.raises(SystemExit):
        mocap_review.main(['B2', '1', 'clip'])
    assert len(seen) == 6                                       # nothing ran


def test_no_stage_script_names_a_cast_member_and_the_shipped_batches_agree():
    import ast
    import glob
    import mocap_cast
    assert mocap_cast.TESTS_ROOT == mr.TESTS_ROOT
    for path in glob.glob(os.path.join(mt.HERE, 'mocap_*.py')) + glob.glob(os.path.join(mt.HERE, 'leg_replay.py')):
        if os.path.basename(path).startswith('test_'):
            continue
        with open(path, encoding='utf-8') as fh:
            tree = ast.parse(fh.read())
        named = sorted({n.value for n in ast.walk(tree) if isinstance(n, ast.Constant) and isinstance(n.value, str)
                        and n.value.startswith('Paragon') and ' ' not in n.value})
        assert not named, '%s names a hero in code: %s' % (os.path.basename(path), named)
    for batch in ('cmu07', 'cmu93'):
        cast = mocap_cast.batch_bodies(batch)
        assert len(cast) == len(set(cast)) >= 3
        for body in cast:
            assert os.path.isfile(os.path.join(mr.REPO, 'HeroProfiles', body + '.json')), body


def test_the_command_table_has_the_mocap_operation():
    assert mt.command(['mocap', 'cmu07', '1', '--resume']) == [
        os.path.join(mt.HERE, 'mocap_intake.py'), 'cmu07', '1', '--resume']
    assert os.path.isfile(os.path.join(mt.HERE, 'mocap_intake.py')) and 'mt.py mocap' in mt.__doc__


def test_every_stage_runs_on_only_the_records_it_declares(tmp_path, monkeypatch):
    """stage_runner hands a stage the records of its `needs` only; a stage reading another one's record failed on
    the first real batch (retarget read 'convert' while needing only 'import')."""
    ops, _, _, _ = _import_world(tmp_path, monkeypatch, passed=True)
    monkeypatch.setattr(mi, '_retarget', lambda args: True)
    monkeypatch.setattr(mi, '_evaluate', lambda args: {'decisions': {}, 'sign_off': {}, '_brief': None})
    full = {'convert': {'paths': {'canon': 'c', 'fbx': 'f', 'record': 'r'}, 'clip': 'walk'},
            'import': {'dest': 'd'}, 'retarget': {'rows': 'r'}}
    ctx = {'batch': 'B1', 'revision': 1, 'bodies': ['A'], 'out_root': str(tmp_path), 'tests_root': str(tmp_path),
           'invocation': 'i'}
    for stage in mi.stages():
        if stage.name in ('receive', 'convert'):
            continue
        stage.run(ctx, {n: full[n] for n in stage.needs})


def test_the_charleston_take_ran_every_stage_through_the_operation():
    """#47: CMU 93_03 through `mt.py mocap cmu93 1`, every stage done, both bodies' retarget passing over all 442
    samples, every contact row measured."""
    import json
    import os
    path = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'Plugins', 'MotionTerminal',
                        'Tests', 'Mocap', 'evaluate_evidence_93_03.json')
    with open(path, encoding='utf-8') as fh:
        ev = json.load(fh)
    assert set(ev['stages'].values()) == {'done'}
    for body, m in ev['retarget_motion'].items():
        assert m['passed'] and m['frames'] == 442 and m['root_height_cm'] <= 0.5, body
    assert all(r['measured'] is not None for s in ev['subjects'].values() for r in s['rows'])
    assert all(ev['subjects'][b]['parity_cm'] <= 0.1 for b in ev['retarget_motion'])
