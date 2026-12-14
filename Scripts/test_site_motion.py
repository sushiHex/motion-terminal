"""site_motion's measurement and checks, without the engine: hem and chain-tip distances from the animation, the floors
a clip's secondary motion must reach, the one-frame step check, the heatmap strip and the page's numbers."""
import json
import math

import pytest

import dyn_heat
import site_motion as sm

FPS = 60


def _row(out, hem=None, tip=0.0, ctrl=0.0, tele=0.0, heat=None, mesh_x=0.0, t=None):
    """A row whose garment hem sits `hem` cm (along x) off its skinned pose and whose hair tip sits `tip` cm off the
    reference's."""
    dyn = {'tips': {'hair_back_01': [tip, 0.0, 150.0], 'breast_l': [0.0, 0.0, 130.0]},
           'tips_ref': {'hair_back_01': [0.0, 0.0, 150.0], 'breast_l': [0.0, 0.0, 130.0]},
           'ctrl_cm': ctrl, 'curves': {'MT_DynTeleport': tele, 'MT_DynRigTick': float(out)}}
    if hem is not None:
        dyn['hem'] = [{'asset': 'dress_one', 'final': [10.0 + hem, 0.0, 60.0], 'skinned': [10.0, 0.0, 60.0]},
                      {'asset': 'dress_three', 'final': [0.0, 0.0, 60.0], 'skinned': [0.0, 0.0, 60.0]}]
    r = {'out': out, 't': out / float(FPS) if t is None else t, 'dyn': dyn, 'mesh_w': [mesh_x, 0.0, 0.0],
         'xy': [mesh_x, 0.0]}
    if heat is not None:
        r['heat'] = {'ok': True, 'max_cm': heat, 'cloth_rms_cm': heat / 2.0}
    return r


def _run(n=60, hem=lambda k: 6.0 + 4.0 * math.sin(k / 5.0), tip=lambda k: 3.0 + 2.0 * math.sin(k / 3.0), **kw):
    return [_row(k, hem(k), tip(k), mesh_x=7.5 * k, **kw) for k in range(n)]


def test_hem_and_tip_distances():
    r = _row(0, hem=5.0, tip=3.0)
    assert sm.hem_cm(r) == pytest.approx(5.0)                    # the larger of the two garments
    assert sm.tip_cm(r) == {'breast_l': 0.0, 'hair_back_01': pytest.approx(3.0)}
    assert sm.hem_cm({'dyn': {}}) is None and sm.tip_cm({}) == {}


def test_summary_of_a_moving_garment():
    s = sm.summary(_run(), FPS)
    assert s['frames'] == 60 and 5.0 < s['hem_mean_cm'] < 7.5 and s['hem_peak_cm'] == pytest.approx(10.0, abs=0.01)
    assert s['tip_peak_cm'] == pytest.approx(5.0, abs=0.01) and s['tip_part'] == 'hair_back_01'
    assert s['tip_speed_cms'] > 10.0
    # the hem's offset changes by about 4/5 cm per frame at its fastest: tens of cm/s, not zero
    assert 20.0 < s['hem_speed_cms'] < 60.0
    assert s['ctrl_peak_cm'] == 0.0 and s['teleports'] == 0 and s['heat_peak_cm'] is None


def test_a_stiff_run_fails_its_floor_and_a_moving_one_passes():
    moving = sm.summary(_run(), FPS)
    assert sm.motion_problem('locomotion', moving) is None
    # the first contract take: the dress hung on its skinned pose, the hair on its animation
    stiff = sm.summary(_run(hem=lambda k: 0.4, tip=lambda k: 0.3), FPS)
    why = sm.motion_problem('locomotion', stiff)
    assert why.startswith('secondary motion below the floor') and 'hem_mean_cm 0.40 < 3.0' in why
    assert 'tip_peak_cm 0.30 < 2.0' in why
    assert sm.motion_problem('idle', stiff) is None              # an idle is meant to be quiet: reported only
    assert sm.motion_problem('locomotion', stiff, dynamics=False) is None     # the Template's own pawn


def test_no_data_a_mismatched_reference_or_a_teleport_fail():
    assert 'no secondary motion' in sm.motion_problem('locomotion', sm.summary([{'out': 0}], FPS))
    bad_ref = sm.summary(_run(ctrl=1.5), FPS)
    assert 'reference pawn' in sm.motion_problem('locomotion', bad_ref)
    tele = sm.summary(_run(tele=1.0), FPS)
    assert 'teleport' in sm.motion_problem('locomotion', tele)
    no_ref = _run()
    for r in no_ref:
        del r['dyn']['ctrl_cm']
    assert 'no body-bone distance' in sm.motion_problem('locomotion', sm.summary(no_ref, FPS))


def test_the_launch_frames_69_cm_jump_is_caught():
    rows = [_row(k, 5.0, mesh_x=-0.43) for k in range(1165, 1175)]
    assert sm.step_problem(rows, FPS, lambda t: 0.0, 380.0) is None
    for r in rows[6:]:                                           # out 1171 of the first Aurora take, and after it
        r['mesh_w'] = [-69.12, 0.0, 4.86]
    why = sm.step_problem(rows, FPS, lambda t: 0.0, 380.0)
    assert 'output 1171' in why and '68.' in why
    # the run's own 7.5 cm per frame at 450 cm/s is not a jump; a gap in the outputs is not judged
    assert sm.step_problem(_run(), FPS, lambda t: 450.0, 380.0) is None
    assert sm.step_problem([_row(0), _row(5, mesh_x=500.0)], FPS, lambda t: 0.0, 380.0) is None


def test_a_launch_rises_without_failing_and_a_held_back_pawn_fails():
    rise = [_row(k) for k in range(3)]
    for k, r in enumerate(rise):
        r['mesh_w'] = [0.0, 0.0, 6.2 * k]                         # 380 cm/s up: 6.2 cm on the first 60 Hz step
    assert sm.step_problem(rise, FPS, lambda t: 0.0, 380.0) is None
    # root motion or a collision holding the pawn while 450 cm/s is written: it stands still
    held = [_row(k, mesh_x=0.0) for k in range(5)]
    why = sm.step_problem(held, FPS, lambda t: 450.0, 380.0)
    assert 'travelled 0.00 cm' in why and 'something else moves it' in why
    half = [_row(k, mesh_x=3.75 * k) for k in range(5)]
    assert 'travelled 3.75' in sm.step_problem(half, FPS, lambda t: 450.0, 380.0)


def test_a_garment_held_off_its_skin_but_not_moving_fails():
    # a constant 4 cm hem offset and 3 cm tip offset clear the distance floors but show no motion
    held = sm.summary(_run(hem=lambda k: 4.0, tip=lambda k: 3.0), FPS)
    assert held['hem_speed_cms'] == 0.0 and held['tip_speed_cms'] == 0.0
    why = sm.motion_problem('locomotion', held)
    assert 'hem_speed_cms 0.00 < 15.0' in why and 'tip_speed_cms 0.00 < 10.0' in why


def test_the_hem_halves_count_where_the_mean_cancels():
    r = _row(0, hem=0.0)
    r['dyn']['hem'][0]['sides'] = [{'final': [6.0, 0.0, 0.0], 'skinned': [0.0, 0.0, 0.0]},
                                   {'final': [-6.0, 0.0, 0.0], 'skinned': [0.0, 0.0, 0.0]}]
    assert sm.hem_cm(r) == pytest.approx(6.0) and set(sm.hem_offsets(r)) >= {'dress_one#0', 'dress_one#1'}


def test_missing_evidence_a_stalled_rig_or_a_new_instance_fail():
    rows = _run()
    del rows[10]['dyn']['tips_ref']['hair_back_01']
    why = sm.motion_problem('idle', sm.summary(rows, FPS, ['breast_l', 'hair_back_01']))
    assert 'lack evidence' in why and 'output 10' in why
    rows = _run()
    del rows[3]['dyn']['hem']
    assert 'no hem data' in sm.motion_problem('idle', sm.summary(rows, FPS, hem_expected=True))
    rows = _run()
    for r in rows:
        r['dyn']['curves']['MT_DynRigTick'] = 50.0
    assert 'did not advance' in sm.motion_problem('locomotion', sm.summary(rows, FPS))
    rows = _run()
    for k, r in enumerate(rows):
        r['dyn']['pp_instance'] = 'ABP_0' if k < 30 else 'ABP_1'
    assert 'replaced' in sm.motion_problem('locomotion', sm.summary(rows, FPS))
    rows = _run()
    rows[4]['dyn']['ctrl_deg'] = 3.0
    assert '3.00 deg' in sm.motion_problem('locomotion', sm.summary(rows, FPS))


def test_the_strip_is_one_entry_per_shown_frame_on_the_heat_ramp(tmp_path):
    rows = [_row(k, hem=2.0 * (k % 10), tip=1.0, heat=float(k % 25)) for k in range(100, 160)]
    outs = list(range(100, 160, 2))
    data = sm.strip_data(rows, outs, dyn_heat.SCALE_CM)
    assert [e['out'] for e in data] == outs and data[0]['hem_cm'] == 0.0 and data[1]['heat_max_cm'] == 2.0
    assert data[5]['level']['hem_cm'] == pytest.approx(min(1.0, 0.0 / 20.0)) and 0.0 <= data[3]['level']['heat_max_cm'] <= 1
    assert all(set(e['level']) == {k for k, _ in sm.STRIP_ROWS} for e in data)
    gap = sm.strip_data(rows, [100, 999], dyn_heat.SCALE_CM)
    assert gap[1]['hem_cm'] is None and gap[1]['level']['hem_cm'] is None      # not measured is not zero
    path, w, h = sm.strip_image(data, str(tmp_path / 's.png'), dyn_heat.over, width=300)
    from PIL import Image
    img = Image.open(path)
    assert img.size == (300, h) and h == len(sm.STRIP_ROWS) * 18 + (len(sm.STRIP_ROWS) - 1) * 2
    # a frame at level 1 is the ramp's top colour, a frame at 0 the bare texture grey
    assert img.getpixel((0, 0)) == dyn_heat.over(0.0)
    json.dumps(data)


def test_the_page_numbers_are_strings_with_units_and_say_what_they_measure():
    s = sm.summary(_run(heat=12.0), FPS)
    block = sm.site_motion(s, dyn_heat.SCALE_CM, {'heat_clip': 'heat.mp4'})
    assert all(isinstance(n[k], str) for n in block['numbers'] for k in n)
    assert {n['unit'] for n in block['numbers']} == {'cm', 'cm/s'}
    assert 'animation alone' in block['measures'] and '20 cm' in block['heat_caption']
    assert block['heat_clip'] == 'heat.mp4' and all(isinstance(v, str) for k, v in block.items() if k != 'numbers')
    assert sm.headline(None)[0]['value'] == 'n/a'
