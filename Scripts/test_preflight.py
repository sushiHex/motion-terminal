import json
import os

import pytest

import mocap_intake as mi
import mocap_receive as mr
import preflight as pf
import stage_runner as sr


# --- the git-backed checks ------------------------------------------------------------------------------------

def _status(monkeypatch, lines):
    monkeypatch.setattr(pf, '_git_status', lambda *paths: list(lines))


def test_tree_passes_when_clean_and_fails_on_any_change_naming_the_files(monkeypatch):
    _status(monkeypatch, [])
    assert pf.check_tree() == (pf.OK, 'clean')
    _status(monkeypatch, [' M Scripts/a.py', '?? new.txt'])
    state, detail = pf.check_tree()
    assert state == pf.FAIL and 'M Scripts/a.py' in detail and '?? new.txt' in detail and 'commit' in detail


def test_tree_check_against_a_real_repository(tmp_path, monkeypatch):
    monkeypatch.setattr(pf, 'REPO', str(tmp_path))
    pf.quiet_subprocess.run(['git', 'init', '-q'], cwd=str(tmp_path), capture_output=True)
    assert pf.check_tree()[0] == pf.OK
    (tmp_path / 'left.txt').write_text('x')
    assert pf.check_tree()[0] == pf.FAIL


def test_config_passes_when_unmodified_and_names_the_restore_command_when_not(monkeypatch):
    _status(monkeypatch, [])
    assert pf.check_config()[0] == pf.OK
    _status(monkeypatch, [' M Config/DefaultEngine.ini'])
    state, detail = pf.check_config()
    assert state == pf.FAIL and 'git checkout -- Config/DefaultEngine.ini' in detail


def test_editor_check_follows_the_process_check_editor_session_uses(monkeypatch):
    monkeypatch.setattr(pf.editor_session, '_running', lambda: False)
    assert pf.check_editor()[0] == pf.OK
    monkeypatch.setattr(pf.editor_session, '_running', lambda: True)
    state, detail = pf.check_editor()
    assert state == pf.FAIL and 'editor stop' in detail


# --- the profile marker ----------------------------------------------------------------------------------------

def _profile(folder, name, strap):
    (folder / (name + '.json')).write_text(json.dumps({'secondary': {'strap_cloth': strap}}))


def test_profiles_fail_on_a_leftover_build_marker_and_pass_without_one(tmp_path):
    _profile(tmp_path, 'HeroA', {'enabled': True, 'knot': 'held'})
    (tmp_path / 'HeroB.json').write_text(json.dumps({'secondary': {}}))
    assert pf.check_profiles(str(tmp_path)) == (pf.OK, 'no build marker')
    _profile(tmp_path, 'HeroC', {'enabled': False, pf.strap_cloth.BUILDING: True})
    state, detail = pf.check_profiles(str(tmp_path))
    assert state == pf.FAIL and 'HeroC' in detail and 'HeroA' not in detail and '--enable' in detail


# --- the content references ------------------------------------------------------------------------------------

def _asset(content, rel, *strings):
    """A fake package under `content`: NUL-terminated strings between binary filler, as a name table stores them."""
    path = content / rel
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(b'\xc1\x83\x2a\x9e\x00\x01' + b''.join(s.encode() + b'\x00\x12\x34\x56\x78' for s in strings))
    return 'Content/' + rel


def test_content_fails_on_a_missing_dependency_and_names_asset_package_count_and_fix(tmp_path):
    content = tmp_path / 'Content'
    rel = _asset(content, 'MT/ABP.uasset', '/Game/MT/ABP', '/Game/Anims/Idle', '/Game/Anims/Walk')
    state, detail = pf.check_content(str(content), [rel])
    assert state == pf.FAIL and 'Content/MT/ABP.uasset' in detail and '2 missing' in detail
    assert '/Game/Anims/Idle' in detail and '/Game/Anims/Walk' in detail and 'docs/guide.md' in detail


def test_content_lists_at_most_three_packages_and_counts_the_other_assets(tmp_path):
    content = tmp_path / 'Content'
    rels = [_asset(content, 'A.uasset', *('/Game/X/P%d' % i for i in range(5))), _asset(content, 'B.uasset', '/Game/Y')]
    state, detail = pf.check_content(str(content), rels)
    assert state == pf.FAIL and '5 missing' in detail and '/Game/X/P2' in detail and '/Game/X/P3' not in detail
    assert '1 more asset' in detail


def test_content_passes_when_every_dependency_is_a_uasset_or_umap_on_disk(tmp_path):
    content = tmp_path / 'Content'
    (content / 'Anims').mkdir(parents=True)
    (content / 'Anims' / 'Idle.uasset').write_bytes(b'x')
    (content / 'Maps').mkdir()
    (content / 'Maps' / 'Arena.umap').write_bytes(b'x')
    rel = _asset(content, 'MT/ABP.uasset', '/Game/Anims/Idle', '/Game/Maps/Arena')
    assert pf.check_content(str(content), [rel])[0] == pf.OK


def test_content_ignores_the_own_package_and_strips_object_and_subobject_suffixes(tmp_path):
    content = tmp_path / 'Content'
    (content / 'Anims').mkdir(parents=True)
    (content / 'Anims' / 'Idle.uasset').write_bytes(b'x')
    rel = _asset(content, 'MT/ABP.uasset', '/Game/MT/ABP.ABP_C', '/Game/MT/ABP.ABP:Layer', '/Game/Anims/Idle.Idle')
    assert pf.check_content(str(content), [rel])[0] == pf.OK
    _asset(content, 'MT/ABP.uasset', '/Game/Anims/Gone.Gone')
    state, detail = pf.check_content(str(content), [rel])
    assert state == pf.FAIL and '1 missing package(s): /Game/Anims/Gone;' in detail


def test_content_cuts_a_reference_at_list_separators_and_payloads(tmp_path):
    content = tmp_path / 'Content'
    rel = _asset(content, 'Maps/Lvl.umap', '/Game/Maps/Lvl.Lvl:PersistentLevel.A_0,/Script/Engine.StaticMeshActor,BAAA=,None')
    assert pf.package_references(str(content / 'Maps' / 'Lvl.umap')) == {'/Game/Maps/Lvl'}
    assert pf.check_content(str(content), [rel])[0] == pf.OK


def test_content_reads_utf16_names_too(tmp_path):
    content = tmp_path / 'Content'
    (content / 'MT').mkdir(parents=True)
    (content / 'MT' / 'A.uasset').write_bytes(b'\x00\x00' + '/Game/Wide/Gone'.encode('utf-16-le') + b'\x00\x00')
    assert '/Game/Wide/Gone' in pf.package_references(str(content / 'MT' / 'A.uasset'))


def test_content_passes_a_tracked_asset_with_no_game_reference_and_skips_one_missing_from_disk(tmp_path):
    content = tmp_path / 'Content'
    rel = _asset(content, 'MT/Plain.uasset', '/Script/Engine', '/Engine/Foo/Bar', 'StaticMesh')
    assert pf.check_content(str(content), [rel, 'Content/MT/Absent.uasset'])[0] == pf.OK


def test_tracked_content_lists_only_tracked_packages_of_a_real_repository(tmp_path, monkeypatch):
    monkeypatch.setattr(pf, 'REPO', str(tmp_path))
    run = lambda *a: pf.quiet_subprocess.run(['git'] + list(a), cwd=str(tmp_path), capture_output=True, check=True)
    run('init', '-q')
    content = tmp_path / 'Content'
    tracked = _asset(content, 'MT/A.uasset', '/Game/Nowhere/Gone')
    _asset(content, 'Ignored/B.uasset', '/Game/Nowhere/Gone')
    (content / 'MT' / 'notes.txt').write_text('x')
    run('add', tracked, 'Content/MT/notes.txt')
    assert pf._tracked_content() == [tracked]
    assert pf.check_content()[0] == pf.FAIL


# --- the mocap clip and Blender --------------------------------------------------------------------------------

@pytest.fixture
def clip(tmp_path, monkeypatch):
    """A five-stage chain with the real stage names whose inputs the test can change, and a ledger of one finished run."""
    state = {'convert': 1}
    chain = [sr.Stage('receive', lambda c, r: {}),
             sr.Stage('convert', lambda c, r: {}, needs=['receive'], inputs=lambda c: state['convert']),
             sr.Stage('import', lambda c, r: {}, needs=['convert']),
             sr.Stage('retarget', lambda c, r: {}, needs=['convert', 'import']),
             sr.Stage('evaluate', lambda c, r: {}, needs=['convert', 'retarget'])]
    ctx = {'out_root': str(tmp_path), 'batch': 'b', 'revision': 1}
    monkeypatch.setattr(mi, 'stages', lambda: chain)
    monkeypatch.setattr(mi, 'context', lambda batch, revision: ctx)
    sr.run(chain, ctx, mr.ledger_path(str(tmp_path), 'b', 1), log=lambda *_: None)
    return state


def test_a_clip_with_every_stage_fresh_passes(clip):
    (state, detail), start = pf.check_clip('b', 1, 'retarget')
    assert state == pf.OK and 'fresh' in detail and start == 3


def test_a_stale_convert_fails_a_session_that_starts_at_retarget_and_names_the_stage(clip):
    clip['convert'] = 2
    (state, detail), start = pf.check_clip('b', 1, 'retarget')
    assert state == pf.FAIL and 'stage convert is stale' in detail and '--stage convert' in detail and start == 3


def test_a_stale_convert_with_no_start_stage_resumes_from_it_and_is_not_a_failure(clip):
    clip['convert'] = 2
    (state, detail), start = pf.check_clip('b', 1)
    assert state == pf.OK and 'first stale stage convert' in detail and start == 1


def test_an_unknown_stage_or_an_unreadable_batch_fails(clip, monkeypatch):
    assert pf.check_clip('b', 1, 'fly')[0][0] == pf.FAIL
    monkeypatch.setattr(mi, 'context', lambda batch, revision: (_ for _ in ()).throw(SystemExit('no batch config')))
    (state, detail), start = pf.check_clip('b', 1, 'retarget')
    assert state == pf.FAIL and 'no batch config' in detail and start is None


def test_blender_is_needed_only_when_convert_or_earlier_will_run(monkeypatch):
    monkeypatch.setattr(pf.mocap_fbx, 'find_blender', lambda: None)
    assert pf.check_blender(False) == (pf.OK, 'not needed')
    state, detail = pf.check_blender(True)
    assert state == pf.FAIL and pf.mocap_fbx.ENV in detail
    monkeypatch.setattr(pf.mocap_fbx, 'find_blender', lambda: 'C:/Blender/blender.exe')
    assert pf.check_blender(True) == (pf.OK, 'C:/Blender/blender.exe')


# --- the whole run ---------------------------------------------------------------------------------------------

def _all_clear(monkeypatch):
    monkeypatch.setattr(pf, 'check_tree', lambda: (pf.OK, 'clean'))
    monkeypatch.setattr(pf, 'check_editor', lambda: (pf.OK, 'none running'))
    monkeypatch.setattr(pf, 'check_config', lambda: (pf.OK, 'unmodified'))
    monkeypatch.setattr(pf, 'check_profiles', lambda: (pf.OK, 'no build marker'))
    monkeypatch.setattr(pf, 'check_content', lambda: (pf.OK, 'every referenced /Game package exists'))


def _run(clips=()):
    lines = []
    return pf.run(clips, log=lines.append), lines


def test_run_prints_one_line_per_check_and_passes_when_all_pass(monkeypatch):
    _all_clear(monkeypatch)
    code, lines = _run()
    assert code == 0
    assert lines == ['PREFLIGHT tree ok clean', 'PREFLIGHT editor ok none running', 'PREFLIGHT config ok unmodified',
                     'PREFLIGHT profiles ok no build marker',
                     'PREFLIGHT content ok every referenced /Game package exists', 'PREFLIGHT blender ok not needed', 'PREFLIGHT PASS']


def test_run_fails_closed_on_each_failing_check(monkeypatch):
    for name in ('check_tree', 'check_editor', 'check_config', 'check_profiles', 'check_content'):
        _all_clear(monkeypatch)
        monkeypatch.setattr(pf, name, lambda: (pf.FAIL, 'broken'))
        code, lines = _run()
        assert code == 1 and lines[-1] == 'PREFLIGHT FAIL'
        assert sum(ln.startswith('PREFLIGHT') and ' FAIL ' in ln for ln in lines) == 1
    _all_clear(monkeypatch)
    monkeypatch.setattr(pf, 'check_tree', lambda: (_ for _ in ()).throw(RuntimeError('git missing')))
    code, lines = _run()
    assert code == 1 and 'could not be checked: git missing' in lines[0]


def test_stale_convert_needs_blender_and_passes_only_with_it(clip, monkeypatch):
    _all_clear(monkeypatch)
    clip['convert'] = 2
    monkeypatch.setattr(pf.mocap_fbx, 'find_blender', lambda: None)
    code, lines = _run([('b', 1, None)])
    assert code == 1 and any(ln.startswith('PREFLIGHT blender FAIL') for ln in lines)
    monkeypatch.setattr(pf.mocap_fbx, 'find_blender', lambda: 'blender.exe')
    code, lines = _run([('b', 1, None)])
    assert code == 0 and 'PREFLIGHT blender ok blender.exe' in lines


def test_fresh_stages_resumed_past_convert_need_no_blender(clip, monkeypatch):
    _all_clear(monkeypatch)
    monkeypatch.setattr(pf.mocap_fbx, 'find_blender', lambda: None)
    code, lines = _run([('b', 1, 'retarget')])
    assert code == 0 and 'PREFLIGHT blender ok not needed' in lines


def test_stale_convert_before_a_retarget_start_fails_even_with_blender(clip, monkeypatch):
    _all_clear(monkeypatch)
    clip['convert'] = 2
    monkeypatch.setattr(pf.mocap_fbx, 'find_blender', lambda: 'blender.exe')
    code, lines = _run([('b', 1, 'retarget')])
    assert code == 1 and any(ln.startswith('PREFLIGHT clip FAIL') and 'convert' in ln for ln in lines)


def test_main_parses_clips_and_returns_the_exit_code(monkeypatch):
    seen = []
    monkeypatch.setattr(pf, 'run', lambda clips: seen.append(clips) or 1)
    assert pf.main(['--clip', 'b', '2', 'import', '--clip', 'c', '3']) == 1
    assert seen == [[('b', 2, 'import'), ('c', 3, None)]]
    with pytest.raises(SystemExit):
        pf.parse_clips([['b']])
