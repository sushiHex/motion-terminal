"""Host tests for the check that a bake-only reference is comparable to the review being measured."""
from types import SimpleNamespace

import pytest

import mocap_review as mv

GARMENT = {'collision_asset': None, 'ccd': True, 'substeps': 2, 'garment': {'stiff': 1.0}}
SHORTS = ['grux', 'aur']


BAKES = {'grux': 'c' * 64, 'aur': 'd' * 64}


def run(**over):
    base = {'fps': 30, 'preroll': 45, 'revision': 9, 'stock_cloth': False, 'cloth': {'grux': GARMENT, 'aur': None},
            'bakes': dict(BAKES)}
    base.update(over)
    return base


def reference(**over):
    ref = {'_run': {'fps': 30, 'preroll': 45, 'revision': 9, 'stock_cloth': False, 'cloth': {'grux': None, 'aur': None},
                    'bakes': dict(BAKES)},
           'grux': [], 'aur': []}
    ref['_run'].update(over)
    return ref


def test_a_reference_rendered_the_same_way_is_comparable():
    assert mv.reference_mismatch(reference(), run(), SHORTS) is None


def test_the_cloth_arguments_do_not_make_a_bake_only_reference_incomparable():
    # the bake alone never has garment or cloth applied, so a --cloth/--garment/--stock-cloth run compares against it
    assert mv.reference_mismatch(reference(), run(stock_cloth=True), SHORTS) is None


@pytest.mark.parametrize('field,value', [('fps', 60), ('preroll', 0), ('revision', 8)])
def test_each_setting_that_differs_names_itself(field, value):
    why = mv.reference_mismatch(reference(**{field: value}), run(), SHORTS)
    assert why and field in why


def test_a_body_the_reference_has_no_samples_for_is_not_comparable():
    ref = reference()
    del ref['aur']
    why = mv.reference_mismatch(ref, run(), SHORTS)
    assert why and 'aur' in why


@pytest.mark.parametrize('missing', ['fps', 'preroll', 'revision'])
def test_a_field_an_older_samples_file_does_not_record_is_not_comparable(missing):
    ref = reference()
    del ref['_run'][missing]
    why = mv.reference_mismatch(ref, run(), SHORTS)
    assert why and missing in why


def test_a_samples_file_with_no_run_block_is_not_comparable():
    ref = reference()
    del ref['_run']
    assert 'older samples file' in mv.reference_mismatch(ref, run(), SHORTS)


def test_run_settings_record_the_pre_roll_in_frames_and_the_applied_cloth():
    args = SimpleNamespace(fps=30, preroll=1.5, revision=9, stock_cloth=False)
    rows = [{'short': 'grux', 'cloth': None}]
    assert mv.run_settings(rows, args) == {'fps': 30, 'preroll': 45, 'revision': 9, 'stock_cloth': False,
                                           'bakes': {'grux': None}, 'bake_unread': {}, 'cloth': {'grux': None}}
    rows[0]['bake_id'] = 'ab' * 32
    assert mv.run_settings(rows, args)['bakes'] == {'grux': 'ab' * 32}


def test_a_reference_of_another_bake_of_the_take_is_not_comparable():
    # round 18: the pelvis reach re-baked the walk; the bake-only render from the bake before it still matched on
    # fps, pre-roll and revision, so the plate yield read its track there and the render failed only at its end
    new, old = 'a' * 64, 'b' * 64
    assert mv.reference_mismatch(reference(bakes={'grux': new, 'aur': new}), run(bakes={'grux': new, 'aur': new}),
                                 SHORTS) is None
    why = mv.reference_mismatch(reference(bakes={'grux': old, 'aur': new}), run(bakes={'grux': new, 'aur': new}),
                                SHORTS)
    assert why and 'bake of grux changed' in why
    why = mv.reference_mismatch(reference(bakes={}), run(bakes={'grux': new, 'aur': new}), SHORTS)
    assert why and 'does not record the bake of grux' in why
    # a run that could not identify a body's bake fails closed: an old reference cannot pass for it
    why = mv.reference_mismatch(reference(bakes={'grux': old, 'aur': new}),
                                run(bakes={'grux': None, 'aur': new},
                                    bake_unread={'grux': 'its animation /Game/X has unsaved changes in the editor'}),
                                SHORTS)
    assert why and 'cannot identify the bake of grux' in why and 'unsaved changes' in why
    # nor can a run that read no bakes at all (an older call site)
    no_bakes = run()
    del no_bakes['bakes']
    assert 'cannot identify the bake of grux' in mv.reference_mismatch(reference(), no_bakes, SHORTS)


@pytest.mark.parametrize('saved', [True, False])
def test_a_bake_write_the_editor_does_not_save_fails_the_write(saved):
    """The retarget's key writes save the bake; a refused save is an error, not a bake left edited in memory only."""
    import mocap_retarget as mr
    ctrl = SimpleNamespace(open_bracket=lambda *a: None, close_bracket=lambda *a: None)
    seq = SimpleNamespace(controller=ctrl, get_path_name=lambda: '/Game/X.X')
    fake = SimpleNamespace(
        load_asset=lambda p: seq, Text=str, AnimPoseEvaluationOptions=lambda: None,
        AnimPoseExtensions=SimpleNamespace(get_anim_pose_at_frame=lambda *a: None), AnimPoseSpaces=None,
        AnimationLibrary=SimpleNamespace(get_num_frames=lambda s: 0),
        EditorAssetLibrary=SimpleNamespace(save_asset=lambda p, only_if_is_dirty=False: saved))
    out = mr.editor_set_rotations(fake, '/Game/X', {})
    assert ('error' in out) is (not saved)


def test_bake_identity_fails_closed_on_an_unsaved_or_unfiled_bake(tmp_path):
    folder = tmp_path / 'Content' / 'MT' / 'Mocap'
    folder.mkdir(parents=True)
    (folder / 'Grux_07_01_Anim.uasset').write_bytes(b'one')
    anim = '/Game/MT/Mocap/Grux_07_01_Anim'
    got, why = mv.bake_identity(str(tmp_path), anim, [])
    assert got == mv.bake_id(str(tmp_path), anim) and why is None
    got, why = mv.bake_identity(str(tmp_path), anim, ['/Game/Other', anim])
    assert got is None and 'unsaved' in why                 # in memory it is not the file hashed
    got, why = mv.bake_identity(str(tmp_path), '/Game/MT/Mocap/Nothing', [])
    assert got is None and 'no package file' in why
    got, why = mv.bake_identity(str(tmp_path), '/Engine/X', [])
    assert got is None and 'not under /Game' in why
    rows = [{'short': 'grux', 'cloth': None, 'bake_id': None, 'bake_unread': why}]
    settings = mv.run_settings(rows, SimpleNamespace(fps=30, preroll=1.5, revision=9, stock_cloth=False))
    assert settings['bake_unread'] == {'grux': why}
    assert 'not under /Game' in mv.reference_mismatch(reference(bakes={'grux': 'a' * 64}), settings, ['grux'])


def test_bake_id_is_the_saved_package(tmp_path):
    folder = tmp_path / 'Content' / 'MT' / 'Mocap'
    folder.mkdir(parents=True)
    (folder / 'Grux_07_01_Anim.uasset').write_bytes(b'one')
    a = mv.bake_id(str(tmp_path), '/Game/MT/Mocap/Grux_07_01_Anim')
    assert a and len(a) == 64
    assert mv.bake_id(str(tmp_path), '/Game/MT/Mocap/Grux_07_01_Anim') == a
    (folder / 'Grux_07_01_Anim.uexp').write_bytes(b'two')                 # a split package: both halves count
    b = mv.bake_id(str(tmp_path), '/Game/MT/Mocap/Grux_07_01_Anim')
    assert b != a
    (folder / 'Grux_07_01_Anim.uasset').write_bytes(b'one, re-baked')
    assert mv.bake_id(str(tmp_path), '/Game/MT/Mocap/Grux_07_01_Anim') not in (a, b)
    assert mv.bake_id(str(tmp_path), '/Game/MT/Mocap/Nothing') is None
    assert mv.bake_id(str(tmp_path), '/Engine/X') is None
