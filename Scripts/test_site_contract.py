"""site_contract's rules, without the engine: the contract list against the guide, reply parsing, the schedule, what a
frame must read as for each state, the still's stability rule, the loop choice and the camera."""
import math
import os
import re

import numpy as np
import pytest

import site_contract as sc

GUIDE = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'docs', 'guide.md')


def _row(out, state='Idle', speed=0.0, falling=False, slot=0.0, z=89.0, **extra):
    v = {n: 0.0 for n in sc.CONTRACT_NAMES}
    v.update(Speed=speed, IsFalling=falling, GroundedFlag=0.0 if falling else 1.0, UpperBodyState=0, FootIKAlpha=1.0)
    v.update(extra)
    return {'out': out, 'vars': v, 'state': state, 'slot': slot, 'z': z}


def _frames(state, lo_s, hi_s, **kw):
    return [_row(n, state, **kw) for n in range(int(lo_s * sc.FPS), int(hi_s * sc.FPS))]


# --- the contract --------------------------------------------------------------------------------------------------

def test_the_contract_is_the_guides_ten():
    text = open(GUIDE, encoding='utf-8').read()
    loco = re.search(r'\*\*Locomotion \(three\):\*\*(.*?)derived', text, re.S).group(1)
    game = re.search(r'\*\*Gameplay inputs \(seven\):\*\*(.*?)\n  -', text, re.S).group(1)
    derived = re.findall(r'`(\w+)`', loco)
    written = re.findall(r'`(\w+)`', game)
    assert len(sc.CONTRACT) == 10
    assert [n for n, who, _ in sc.CONTRACT if who == 'derived'] == derived
    assert [n for n, who, _ in sc.CONTRACT if who == 'written'] == written


def test_foot_ik_alpha_is_read_but_is_not_one_of_the_ten():
    assert 'FootIKAlpha' in sc.WITNESS_VARS and 'FootIKAlpha' not in sc.CONTRACT_NAMES


@pytest.mark.parametrize('reply,want', [
    ('Speed = 450.000000', 450.0), ('IsFalling = true', True), ('IsFalling = false', False),
    ('UpperBodyState = 1', 1), ('AimYaw = -12.500000', -12.5)])
def test_parse_reply_reads_values(reply, want):
    name = reply.split(' =')[0]
    got = sc.parse_reply(name, reply)
    assert got == want and type(got) is type(want)


@pytest.mark.parametrize('name,reply', [
    ('Speed', "ERROR: no property 'Speed'"), ('Speed', 'IsFalling = true'), ('Speed', 'Speed = nan'),
    ('Speed', 'Speed = inf'), ('Speed', 'Speed = '), ('Speed', None)])
def test_a_failed_read_is_never_a_number(name, reply):
    assert sc.parse_reply(name, reply) is None
    assert sc.fmt(name, None) == 'n/a'


def test_dominant_state_keeps_the_weight_and_ignores_other_machines():
    dump = ("machine 'TurnInPlace' (index 1, weight 1.0):\n  state 'Turn' weight 1.000\n"
            "machine 'Locomotion' (index 0, weight 1.0):\n  state 'Jump' weight 0.300\n  state 'Fall' weight 0.700\n")
    assert sc.dominant_state(dump) == ('Fall', 0.7)
    assert sc.dominant_state('machines: none') == (None, 0.0)


# --- the schedule --------------------------------------------------------------------------------------------------

def test_the_take_fits_the_sequence_and_the_windows_are_ordered():
    s = sc.SCHEDULE
    assert sc.total_frames() <= 1600                    # Seq_Army plays 0..1600 at 60 fps
    assert s['idle'][1] <= s['run_ramp'][0]
    assert s['run_ramp'][1] <= s['locomotion'][0] and s['locomotion'][1] <= s['attacks'][0]
    assert s['action'][0] <= s['attacks'][0] and s['attacks'][-1] < s['action'][1] <= s['decel'][0]
    assert s['decel'][1] < s['airborne'][0]
    assert s['airborne'][0] < s['launch'] < s['airborne'][1] <= s['end']


S = sc.SCHEDULE
LOCO_MID = sum(S['locomotion']) / 2
ACTION_MID = sum(S['action']) / 2


def test_speed_is_zero_outside_the_run_and_the_run_inside_it():
    assert sc.speed_at(None) == 0.0 and sc.speed_at(S['idle'][0] + 0.5) == 0.0
    assert sc.speed_at(sum(S['run_ramp']) / 2) == pytest.approx(sc.RUN_CM_S / 2)
    assert sc.speed_at(LOCO_MID) == sc.speed_at(ACTION_MID) == sc.RUN_CM_S
    assert sc.speed_at(S['launch']) == 0.0          # the jump is a standing jump


def test_the_settle_covers_the_first_takes_fall():
    # the first Aurora take began 70 cm up and landed (Land state over) about 1.6 s into the output
    assert S['settle_end'] >= 1.8 and S['idle'][0] >= S['settle_end']
    lo, hi = sc.loop_frames('idle')
    assert (S['idle'][1] - S['idle'][0]) * sc.FPS >= hi


def test_the_run_travels_and_stays_on_the_stage_floor():
    # held in place the cloth and chains saw no travel; the run now carries the pawn through the world
    d = sc.travel_cm()
    ramp = sc.RUN_CM_S * (S['run_ramp'][1] - S['run_ramp'][0]) / 2
    full = sc.RUN_CM_S * (S['decel'][0] - S['run_ramp'][1])
    assert d == pytest.approx(2 * ramp + full, rel=0.01)
    assert -sc.STAGE_FLOOR_HALF_CM < sc.START_X_CM and sc.START_X_CM + d < sc.STAGE_FLOOR_HALF_CM - 500.0
    assert not hasattr(sc, 'in_place') and 'inplace' not in S


def test_the_idle_window_holds_a_long_loop():
    # the first idle loop's seam read 7.9 times a frame step: a 2.4 s cap could not hold a whole cycle of the idle
    lo, hi = sc.loop_frames('idle')
    assert hi >= int(3.5 * sc.FPS) and (S['idle'][1] - S['idle'][0]) * sc.FPS >= hi
    assert sc.SEAM_MAX == 2.0


def test_the_camera_follows_the_pawn_on_the_ground_plane():
    c = sc.camera(181.2, at=(sc.START_X_CM, 0.0))
    loc, look = sc.follow(c, (sc.START_X_CM, 0.0))
    assert loc == pytest.approx(c['loc']) and look == pytest.approx(c['look'])
    loc, look = sc.follow(c, (sc.START_X_CM + 1234.0, -20.0))
    assert loc == pytest.approx((c['loc'][0] + 1234.0, c['loc'][1] - 20.0, c['loc'][2]))
    assert look == pytest.approx((c['look'][0] + 1234.0, c['look'][1] - 20.0, c['look'][2]))


def test_reach_comes_from_measured_extents_else_half_the_prop():
    sword = {'a': [0.0, -17.354, 0.186], 'b': [0.0, 100.621, 0.512]}       # Aurora's held prop capsule (profile)
    assert sc.reach([sword]) == pytest.approx(0.5 * 117.98, abs=0.05)
    assert sc.reach([]) == 0.0
    rows = [{'extent': {'weapon_b': [0.0, 0.0, 330.0], 'head': [0.0, 0.0, 250.0]}}, {'extent': {}}]
    assert sc.reach([sword], rows, 181.2, 73.7) == pytest.approx(330.0 - 254.9 + sc.REACH_MARGIN_CM)
    c0, c1 = sc.camera(181.2, 73.7), sc.camera(181.2, 73.7, reach_cm=59.0)
    assert c1['cover_v_cm'] == pytest.approx((181.2 + 73.7 + 59.0) / 0.78, abs=0.1) and c1['reach_cm'] == 59.0
    assert c1['distance_cm'] > c0['distance_cm']


def test_each_attack_fires_once_and_the_launch_once():
    fired, a = set(), S['attacks']
    assert sc.attacks_due(None, fired) == [] and sc.attacks_due(a[0] - 0.5, fired) == []
    assert sc.attacks_due(a[1] + 0.2, fired) == [0, 1]
    fired.update([0, 1])
    assert sc.attacks_due(a[1] + 0.3, fired) == []
    L = S['launch']
    assert not sc.launch_due(L - 1.0, False) and sc.launch_due(L, False) and not sc.launch_due(L + 0.5, True)


def test_apex():
    assert sc.apex_cm(380.0) == pytest.approx(73.67, abs=0.01)


# --- what a frame reads as -----------------------------------------------------------------------------------------

def test_qualifies_by_the_graphs_own_read():
    run = sc.RUN_CM_S
    assert sc.qualifies(_row(0), 'idle')
    assert not sc.qualifies(_row(0, speed=5.0), 'idle')
    assert sc.qualifies(_row(0, 'Locomotion', run), 'locomotion')
    assert not sc.qualifies(_row(0, 'Idle', run), 'locomotion')          # driven, but the machine stayed in Idle
    assert sc.qualifies(_row(0, 'Fall', 0.0, True), 'airborne')
    assert not sc.qualifies(_row(0, 'Land', 0.0, True), 'airborne')
    assert sc.qualifies(_row(0, 'Locomotion', run, slot=0.9), 'action')
    # the trigger was written but no montage reached the slot (a skeleton the montage is not authored on)
    assert not sc.qualifies(_row(0, 'Locomotion', run, slot=0.0, UpperBodyState=1), 'action')


def test_a_failed_read_never_qualifies():
    r = _row(0)
    r['vars']['Speed'] = None
    assert not sc.qualifies(r, 'idle')
    r = _row(0)
    r['slot'] = None
    assert not sc.qualifies(r, 'idle')


IDLE_MID = int(round(sum(S['idle']) / 2 * sc.FPS))


def _idle_take():
    return _frames('Idle', 0.0, S['idle'][1] + 0.5)


def test_the_still_is_the_window_middle_when_everything_is_stable():
    still = sc.pick_still(_idle_take(), 'idle')
    assert still['out'] == IDLE_MID


def test_the_still_skips_a_frame_whose_neighbour_shows_another_number():
    rows = _idle_take()
    rows[IDLE_MID + 1]['vars']['AimYaw'] = 3.0                # a shown digit changes on the next frame
    still = sc.pick_still(rows, 'idle')
    assert still['out'] not in (IDLE_MID, IDLE_MID + 1, IDLE_MID + 2)
    assert abs(still['out'] - IDLE_MID) <= 2


LAUNCH_OUT = int(round(S['launch'] * sc.FPS))


def _jump():
    """A ballistic jump: Speed is |v| of the 3D velocity, so it changes on every airborne frame."""
    rows = _frames('Idle', S['airborne'][0] - 1.0, S['launch'])
    for n in range(LAUNCH_OUT, LAUNCH_OUT + 50):
        t = (n - LAUNCH_OUT) / float(sc.FPS)
        vz = sc.LAUNCH_CM_S - sc.GRAVITY_CM_S2 * t
        z = 89.0 + sc.LAUNCH_CM_S * t - 0.5 * sc.GRAVITY_CM_S2 * t * t
        rows.append(_row(n, 'Jump' if n < LAUNCH_OUT + 20 else 'Fall', abs(vz), True, z=z))
    return rows + _frames('Idle', (LAUNCH_OUT + 50) / sc.FPS, S['airborne'][1] + 0.5)


def test_the_airborne_still_is_the_apex_although_speed_changes_every_frame():
    rows = _jump()
    apex = LAUNCH_OUT + int(round(sc.LAUNCH_CM_S / sc.GRAVITY_CM_S2 * sc.FPS))
    still = sc.pick_still(rows, 'airborne')
    assert still is not None and still['state'] in ('Jump', 'Fall')
    assert abs(still['out'] - apex) <= 1
    rep = sc.state_report(rows, 'airborne')
    assert rep['captured'] and rep['unstable'] == ['Speed']


def test_a_frame_missing_any_of_the_ten_is_not_captured():
    rows = _idle_take()
    for r in rows:
        r['vars']['AimPitch'] = None
    rep = sc.state_report(rows, 'idle')
    assert not rep['captured'] and rep['qualifying'] == 0


def _run_take():
    return _frames('Locomotion', S['action'][0] - 0.5, S['action'][1] + 0.5, speed=sc.RUN_CM_S)


def test_no_action_frames_is_reported_with_what_was_seen():
    rep = sc.state_report(_run_take(), 'action')
    assert not rep['captured'] and rep['still'] is None
    assert 'no frame reads as action' in rep['why'] and "('Locomotion', 0.0)" in rep['why']


def test_action_still_is_the_heaviest_stable_slot_weight():
    rows = _run_take()
    for r in rows:
        k = r['out'] - int(S['attacks'][1] * sc.FPS)
        if 0 <= k < 60:
            r['slot'] = 1.0 if 15 <= k < 45 else 0.6
    still = sc.pick_still(rows, 'action')
    assert still['slot'] == 1.0
    assert sc.state_report(rows, 'action')['captured']


def test_rendered_drops_warm_up_rows_and_keeps_the_last_of_a_repeat():
    rows = [_row(-1), _row(None), _row(0, speed=1.0), _row(0, speed=2.0)]
    by = sc.rendered(rows)
    assert list(by) == [0] and by[0]['vars']['Speed'] == 2.0


# --- the loop ------------------------------------------------------------------------------------------------------

def test_choose_loop_finds_a_whole_cycle():
    period = 37
    frames = [np.full((8, 8), 100.0 + 50.0 * math.sin(2 * math.pi * k / period), np.float32) for k in range(200)]
    seam, i, j = sc.choose_loop(frames, 10, 190, 30, 80)
    assert seam == pytest.approx(0.0, abs=1e-3)
    assert (j - i + 1) % period == 0


def test_choose_loop_refuses_a_short_window():
    frames = [np.zeros((2, 2), np.float32)] * 20
    assert sc.choose_loop(frames, 1, 10, 30, 40) is None


def test_loop_lengths():
    assert sc.loop_frames('airborne') is None
    lo, hi = sc.loop_frames('action')
    assert lo <= int(2.5 * sc.FPS) <= hi                 # one attack period


# --- the camera and the page record ---------------------------------------------------------------------------------

def test_camera_fills_the_frame_with_the_body_and_its_apex():
    c = sc.camera(181.2, apex=73.7, fill=0.78, focal_mm=35.0, azimuth_deg=30.0)
    span = 181.2 + 73.7
    assert c['cover_v_cm'] == pytest.approx(span / 0.78, abs=0.1)
    assert c['distance_cm'] == pytest.approx(span / 0.78 * 35.0 / 13.365, abs=0.2)
    x, y, z = c['loc']
    assert x > 0 and y < 0 and math.degrees(math.atan2(-y, x)) == pytest.approx(30.0, abs=0.01)
    assert 0.0 < c['look'][2] < span


def test_project_puts_the_aim_point_at_the_centre_and_left_on_the_left():
    c = sc.camera(181.2)
    import math as m
    lx, ly, lz = c['look']
    x, y, z = c['loc']
    yaw = m.degrees(m.atan2(ly - y, lx - x))
    pitch = m.degrees(m.atan2(lz - z, m.hypot(lx - x, ly - y)))
    hfov = 2 * m.degrees(m.atan(sc.FILMBACK_MM[0] / 2 / c['focal_mm']))
    u, v = sc.project(c['look'], c['loc'], pitch, yaw, hfov)
    assert abs(u) < 1e-9 and abs(v) < 1e-9
    # +Y and +X of the aim point are to the camera's left for a camera at -Y looking toward the origin
    u2, _ = sc.project((0.0, 300.0, lz), c['loc'], pitch, yaw, hfov)
    assert u2 < -0.3
    assert sc.project((x + 100.0, y - 100.0, z), c['loc'], pitch, yaw, hfov) is None     # behind


def _framed_row(mesh_xy, c):
    import math as m
    x, y, z = c['loc']
    lx, ly, lz = c['look']
    cam = {'loc': list(c['loc']), 'yaw': m.degrees(m.atan2(ly - y, lx - x)),
           'pitch': m.degrees(m.atan2(lz - z, m.hypot(lx - x, ly - y))),
           'hfov': 2 * m.degrees(m.atan(sc.FILMBACK_MM[0] / 2 / c['focal_mm']))}
    return dict(_row(0), cam=cam, mesh_w=[mesh_xy[0], mesh_xy[1], 0.0])


def test_framing_passes_a_centred_pawn_and_refuses_the_first_takes_offset():
    c = sc.camera(181.2)
    assert sc.framing(_framed_row((0.0, 0.0), c), 181.2)['ok']
    # the first Aurora stills put her about 0.86 of the crop's half width left of centre (mesh near y +300)
    bad = sc.framing(_framed_row((0.0, 300.0), c), 181.2)
    assert not bad['ok'] and bad['u'] < -0.35 and 'not near its centre' in bad['why']
    assert not sc.framing(_row(0), 181.2)['ok']                       # a row with no camera is never framed


def test_framing_fails_a_weapon_tip_out_of_the_top_of_the_crop():
    c = sc.camera(181.2)
    row = _framed_row((0.0, 0.0), c)
    row['extent'] = {'head': [0.0, 0.0, 170.0], 'weapon_b': [0.0, 0.0, 200.0]}
    assert sc.framing(row, 181.2)['ok'] and sc.outside(row) == []
    # the first airborne still: the blade raised above the head at the jump's apex, past the frame's top
    row['extent']['weapon_b'] = [0.0, 0.0, 330.0]
    got = sc.framing(row, 181.2)
    assert not got['ok'] and 'weapon_b leaves the crop' in got['why'] and got['outside'][0][0] == 'weapon_b'
    assert got['outside'][0][2] > 1.0
    assert sc.clip_outside([_framed_row((0.0, 0.0), c), dict(row, out=7)]) == {'out': 7, 'points': got['outside']}
    assert sc.clip_outside([_framed_row((0.0, 0.0), c)]) is None


def test_the_reference_pawn_is_picked_apart_from_the_shown_one():
    shown = {'class': 'P', 'label': sc.LABEL, 'pawn': True, 'ref': False}
    ref = {'class': 'P', 'label': sc.REF_LABEL, 'pawn': True, 'ref': True}
    floor = {'class': 'StaticMeshActor', 'label': 'F', 'pawn': False, 'ref': False}
    assert sc.pick_tagged_pawn([floor, ref, shown]) == 2 and sc.pick_tagged_pawn([floor, ref, shown], ref=True) == 1
    with pytest.raises(ValueError, match='reference'):
        sc.pick_tagged_pawn([floor, shown], ref=True)


def test_qualifying_span_is_the_longest_unbroken_run():
    rows = _idle_take()
    lo, hi = (int(S['idle'][0] * sc.FPS), int(S['idle'][1] * sc.FPS) - 1)
    for r in rows:
        if r['out'] < lo + 20:
            r['state'] = 'Land'                       # the tail of a landing inside the idle window
        if r['out'] == lo + 70:
            r['vars']['Speed'] = 3.0                  # one stray frame
    assert sc.qualifying_span(rows, 'idle') == (lo + 71, hi)


def test_editor_stop_cleans_the_contract_take_like_the_dynamics_drive():
    import editor_session
    tags = dict(editor_session.DRIVE_TAGS)
    assert tags['MT_KDD'] == '_MT_KDD_LEVEL_WAS_CLEAN'
    assert tags[sc.LABEL] == '_MT_SITE_CONTRACT_LEVEL_WAS_CLEAN'
    src = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'pie_site_contract_drive.py'),
               encoding='utf-8').read()
    assert "WAS_CLEAN = '_MT_SITE_CONTRACT_LEVEL_WAS_CLEAN'" in src


def test_site_record_carries_strings_only():
    rows = _frames('Locomotion', S['locomotion'][0] - 0.5, S['locomotion'][1] + 0.5, speed=sc.RUN_CM_S)
    still = sc.pick_still(rows, 'locomotion')
    first = int(S['locomotion'][0] * sc.FPS)
    rec = sc.site_record('locomotion', rows, still, (first, first + 59), web_fps=30)
    assert rec['still']['Speed'] == '450' and rec['still']['IsFalling'] == 'false' and rec['still']['slot'] == '0.00'
    assert len(rec['loop']['frames']) == 30
    assert rec['derived'] == ['Speed', 'IsFalling', 'GroundedFlag'] and len(rec['written']) == 7

    def strings(x):
        if isinstance(x, dict):
            return all(strings(v) for v in x.values())
        if isinstance(x, list):
            return all(strings(v) for v in x)
        return isinstance(x, (str, int))
    assert strings(rec['still']) and strings(rec['loop']['frames'])
    assert all(isinstance(v, str) for v in rec['still'].values())


def _take(tmp_path, total=4, files=None):
    import json as _json
    for n in (range(total) if files is None else files):
        (tmp_path / ('frame_%04d.png' % n)).write_bytes(b'')
    rec = {'final': True, 'error': None, 'total': total, 'rows': [_row(n) for n in range(total)], 'config': {},
           'events': {}, 'contract': []}
    (tmp_path / 'contract_frames.json').write_text(_json.dumps(rec), encoding='utf-8')


def test_load_record_accepts_a_complete_take(tmp_path):
    import site_contract_capture as cap
    _take(tmp_path)
    assert cap.load_record(str(tmp_path), cap.frame_names(str(tmp_path)))['total'] == 4


@pytest.mark.parametrize('files', [[1, 2, 3], [0, 1, 2], [0, 1, 2, 3, 4], [0]])
def test_load_record_refuses_a_missing_or_extra_frame_file(tmp_path, files):
    import site_contract_capture as cap
    _take(tmp_path, 4, files)
    with pytest.raises(SystemExit, match='not frame_0000'):
        cap.load_record(str(tmp_path), cap.frame_names(str(tmp_path)))


def test_the_pawn_is_the_one_tagged_pawn_not_the_tagged_floor():
    pawn = {'class': 'BP_MT_TestPawn_Aurora_C', 'label': sc.LABEL, 'pawn': True}
    floor = {'class': 'StaticMeshActor', 'label': sc.LABEL + '_FloorExtension', 'pawn': False}
    assert sc.pick_tagged_pawn([floor, pawn]) == 1


@pytest.mark.parametrize('found', [[], [{'class': 'StaticMeshActor', 'label': 'F', 'pawn': False}],
                                   [{'class': 'A', 'label': 'x', 'pawn': True}, {'class': 'B', 'label': 'y', 'pawn': True}]])
def test_a_wrong_pawn_count_names_what_was_found(found):
    with pytest.raises(ValueError) as e:
        sc.pick_tagged_pawn(found)
    for f in found:
        assert f['class'] in str(e.value) and f['label'] in str(e.value)


def test_the_floor_is_tagged_only_so_cleanup_by_tag_removes_it():
    src = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'pie_site_contract_drive.py'),
               encoding='utf-8').read()
    assert 'floor.tags = [unreal.Name(TAG)]' in src and 'pick_tagged_pawn' in src


def test_record_problem_names_why_a_finished_render_is_not_a_take():
    assert sc.record_problem({'final': True, 'error': None}) is None
    assert 'stopped with an error: boom' in sc.record_problem({'final': False, 'error': 'boom'})
    assert 'not final' in sc.record_problem({'final': False})
    assert sc.record_problem(None)


def test_a_render_that_finished_over_a_driver_error_is_a_failure(tmp_path):
    import site_contract_capture as cap
    (tmp_path / cap.RECORD).write_text('{"final": false, "error": "RuntimeError(1)"}', encoding='utf-8')
    assert 'RuntimeError(1)' in sc.record_problem(cap.read_record(str(tmp_path)))
    assert cap.read_record(str(tmp_path / 'none')) is None


def test_a_state_not_captured_keeps_no_files_from_an_earlier_take_from_an_earlier_take(tmp_path):
    import site_contract_capture as cap
    raw, out = tmp_path / 'raw', tmp_path / 'out'
    raw.mkdir()
    _take(raw)
    (out / 'action').mkdir(parents=True)
    (out / 'action' / 'still.png').write_bytes(b'old')
    assert cap.cut(str(raw), str(out), ['action']) is False
    assert not (out / 'action').exists()


def _clip_rows(n=10, hem=6.0, tip=3.0, x0=0.0, step=7.5):
    rows = []
    for k in range(n):
        out = int(S['locomotion'][0] * sc.FPS) + 30 + k            # inside the run: 450 cm/s written
        r = _row(out, 'Locomotion', sc.RUN_CM_S)
        wobble = 1.0 + 0.5 * math.sin(k)            # a garment moving on the body, not merely held off it
        r.update(t=out / sc.FPS, mesh_w=[x0 + step * k, 0.0, 0.0], xy=[x0 + step * k, 0.0],
                 dyn={'tips': {'hair': [tip * wobble, 0.0, 0.0]}, 'tips_ref': {'hair': [0.0, 0.0, 0.0]},
                      'ctrl_cm': 0.0, 'curves': {'MT_DynRigTick': float(k + 2), 'MT_DynTeleport': 0.0},
                      'hem': [{'asset': 'dress_one', 'final': [hem * wobble, 0.0, 0.0], 'skinned': [0.0, 0.0, 0.0]}]})
        rows.append(r)
    return rows


def test_a_clip_is_refused_for_a_seam_a_jump_or_stiff_cloth():
    import site_contract_capture as cap
    import site_motion as sm
    ok = _clip_rows()
    rep = {'loop': {'seam_vs_step': 1.2}, 'motion': sm.summary(ok, sc.FPS)}
    assert cap.clip_problem('locomotion', rep, ok, ok, True) is None
    assert 'seam reads 7.9 times' in cap.clip_problem('idle', dict(rep, loop={'seam_vs_step': 7.94}), ok, ok, True)
    jumped = _clip_rows()
    jumped[5]['mesh_w'] = [-69.0, 0.0, 0.0]
    assert 'in one frame' in cap.clip_problem('locomotion', rep, jumped, jumped, True)
    stiff = _clip_rows(hem=0.3, tip=0.2)
    why = cap.clip_problem('locomotion', dict(rep, motion=sm.summary(stiff, sc.FPS)), stiff, stiff, True)
    assert why.startswith('secondary motion below the floor')
    assert cap.clip_problem('locomotion', dict(rep, motion=sm.summary(stiff, sc.FPS)), stiff, stiff, False) is None


def test_a_hero_subject_carries_the_reviews_cloth_spec_and_what_to_measure():
    import site_contract_capture as cap
    subj = cap.subject('ParagonAurora')
    assert subj['cloth'] and subj['cloth']['garment']['angular_velocity_scale'] == 1.0     # the profile's, not 0.0675
    assert 'hair_back_01' in subj['tips'] and 'pelvis' in subj['ctrl']
    assert [p['bone'] for p in subj['props']] == ['weapon'] and 'head' in subj['extent_bones']
    cfg = cap.config(subj)
    assert cfg['start'] == [sc.START_X_CM, 0.0] and cfg['ref_lane_y'] == sc.REF_LANE_Y_CM and cfg['reach_from'] == 'prop'
    assert cfg['camera']['at'] == (sc.START_X_CM, 0.0) and cfg['camera']['reach_cm'] > 50.0
    manny = cap.config(cap.subject('Manny'))
    assert manny['ref_lane_y'] is None and manny['cloth'] is None and manny['camera']['reach_cm'] == 0.0


def test_the_heat_cut_lines_up_with_the_plain_cut_and_writes_strip_numbers_and_caption(tmp_path, monkeypatch):
    import json as _json
    import site_contract_capture as cap
    raw, out = tmp_path / 'raw', tmp_path / 'out'
    raw.mkdir()
    (out / 'locomotion').mkdir(parents=True)
    total = 20
    rows = []
    for n in range(total):
        r = _clip_rows(1, hem=4.0 + n % 5)[0]
        r.update(out=n, heat={'ok': True, 'max_cm': float(n), 'cloth_rms_cm': n / 2.0})
        rows.append(r)
        (raw / ('frame_%04d.png' % n)).write_bytes(b'')
    (raw / cap.RECORD).write_text(_json.dumps({'final': True, 'error': None, 'total': total, 'rows': rows,
                                               'config': {'heat': True}, 'events': {}, 'contract': []}), encoding='utf-8')
    (out / 'report.json').write_text(_json.dumps({'states': {
        'locomotion': {'captured': True, 'loop': {'first_out': 4, 'last_out': 15}},
        'idle': {'captured': False}}}), encoding='utf-8')
    (out / 'locomotion' / 'site.json').write_text(_json.dumps({'state': 'locomotion'}), encoding='utf-8')
    plain = [{k: v for k, v in r.items() if k != 'heat'} for r in rows]
    (out / 'locomotion' / 'contract.json').write_text(_json.dumps({'rows': plain[4:16]}), encoding='utf-8')
    encoded = []
    monkeypatch.setattr(cap, 'encode', lambda raw_dir, names, i, j, mp4: encoded.append((i, j, os.path.basename(mp4))))
    assert cap.cut_heat(str(raw), str(out), ['locomotion', 'idle']) is True
    assert encoded == [(4, 15, 'heat.mp4')]                       # the plain loop's frames, nothing else
    strip = _json.load(open(out / 'locomotion' / 'heat_strip.json'))
    assert [f['out'] for f in strip['frames']] == list(range(4, 16, 2)) and strip['scale_cm'] == 20.0
    assert (out / 'locomotion' / 'heat_strip.png').exists() and (out / 'heat_legend.png').exists()
    site = _json.load(open(out / 'locomotion' / 'site.json'))
    m = site['motion']
    assert m['heat_clip'] == 'heat.mp4' and m['heat_peak_cm'] == '15.0 cm' and 'animation alone' in m['heat_caption']
    assert site['state'] == 'locomotion'                         # the plain cut's strings are kept
    assert m['heat_vs_plain'] == '0.00 cm'
    # a heat take whose cloth moved differently from the plain take's is not a picture of the plain clip
    rows[9]['dyn']['hem'][0]['final'] = [30.0, 0.0, 0.0]
    (raw / cap.RECORD).write_text(_json.dumps({'final': True, 'error': None, 'total': total, 'rows': rows,
                                               'config': {'heat': True}, 'events': {}, 'contract': []}), encoding='utf-8')
    assert cap.cut_heat(str(raw), str(out), ['locomotion']) is False
    rows[9]['dyn']['hem'][0]['final'] = plain[9]['dyn']['hem'][0]['final']
    # a heat take with an unmeasured frame in the window is refused, not drawn neutral
    rows[7]['heat'] = {'ok': False, 'error': 'x'}
    (raw / cap.RECORD).write_text(_json.dumps({'final': True, 'error': None, 'total': total, 'rows': rows,
                                               'config': {'heat': True}, 'events': {}, 'contract': []}), encoding='utf-8')
    assert cap.cut_heat(str(raw), str(out), ['locomotion']) is False


def test_the_crossfade_plan_blends_the_tail_toward_the_frames_before_the_first():
    plan = sc.crossfade_plan(100, 199, 4)
    assert len(plan) == 100 and plan[0] == (100, None, 0.0) and plan[95] == (195, None, 0.0)
    assert plan[96:] == [(196, 96, 0.2), (197, 97, 0.4), (198, 98, 0.6), (199, 99, 0.8)]
    assert sc.crossfade_plan(5, 8, 0) == [(5, None, 0.0), (6, None, 0.0), (7, None, 0.0), (8, None, 0.0)]
    with pytest.raises(ValueError):
        sc.crossfade_plan(0, 7, 4)
    f = [np.full((2, 2), float(n), np.float32) for n in range(10)]
    out = sc.blended(f, [(6, None, 0.0), (8, 2, 0.25)])
    assert out[0][0, 0] == 6.0 and out[1][0, 0] == pytest.approx(8 * 0.75 + 2 * 0.25)


def _drift(n):
    """A window like Aurora's idle: a slow sway far longer than the window (it never comes back) under a small fast
    one that sets the frame step."""
    return [np.full((4, 4), 100.0 + 0.02 * k + 0.5 * math.sin(2 * math.pi * k / 7), np.float32) for k in range(n)]


def test_a_window_with_no_true_loop_is_cross_blended_and_a_true_loop_is_not():
    import site_contract_capture as cap
    # a true loop: plain, chosen on pixels (no rows), wrap about one step
    rec, plan = cap.choose([np.full((4, 4), 100.0 + 50.0 * math.sin(2 * math.pi * k / 40), np.float32)
                            for k in range(240)], [None] * 240, (40, 200))
    assert rec['chosen_on'] == 'pixels' and not rec.get('crossfade_frames') and rec['wrap_vs_step'] <= sc.SEAM_MAX
    assert all(o is None for _, o, _w in plan)
    # Aurora's idle: a slow drift that never returns; the unblended wrap is many steps, the blended one about one
    rec, plan = cap.choose(_drift(240), [None] * 240, (96, 234))
    assert rec['crossfade_frames'] == sc.CROSSFADE_FRAMES and rec['wrap_unblended_vs_step'] > sc.SEAM_MAX
    assert rec['wrap_vs_step'] <= sc.SEAM_MAX and rec['blend_step_max_vs_step'] <= sc.SEAM_MAX
    assert sum(1 for _, o, _w in plan if o is not None) == sc.CROSSFADE_FRAMES
    assert cap.clip_problem('idle', {'loop': rec}, [], [], False) is None


def test_the_loop_is_chosen_on_the_pose_when_the_rows_carry_it():
    import site_contract_capture as cap
    rows = []
    for k in range(200):
        a = 2 * math.pi * k / 50
        rows.append({'out': k, 'mesh_w': [7.5 * k, 0.0, 0.0],
                     'extent': {'head': [7.5 * k + math.sin(a), 0.0, 160.0], 'hand_r': [7.5 * k, math.cos(a), 90.0]}})
    # the pixels say nothing useful (a constant drift); the pose comes back every 50 frames
    rec, _ = cap.choose(_drift(200), rows, (40, 120))
    assert rec['chosen_on'] == 'pose' and rec['frames'] % 50 == 0


def test_the_action_tab_names_the_missing_attack_content():
    assert sc.action_missing({}) is None
    why = sc.action_missing({'attack_montage': {'path': sc.ATTACK_MONTAGE, 'loaded': True, 'skeleton': None}})
    assert '/Game/Characters/Mannequins' in why and 'refused' in why
    assert sc.action_missing({'attack_montage': {'path': 'x', 'loaded': True, 'skeleton': '/Game/S'}}) is None


def test_the_drive_turns_off_the_render_game_modes_hidden_pawn():
    # MoviePipelineGameMode spawns ADefaultPawn (a 35 cm sphere) at the stage's PlayerStart and only hides it: the run
    # stopped at x -69.76 against it, and the first take's launch was pushed 69 cm aside by it
    src = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'pie_site_contract_drive.py'),
               encoding='utf-8').read()
    assert 'def _quiet_other_pawns(world):' in src and 'set_actor_enable_collision(False)' in src
    assert '_quiet_other_pawns(world)' in src.split('def _tick')[1]


def test_fmt():
    assert sc.fmt('Speed', 449.6) == '450' and sc.fmt('GroundedFlag', 1.0) == '1' and sc.fmt('GroundedFlag', 0.5) == '0.50'
    assert sc.fmt('AimYaw', -0.01) == '0.0' and sc.fmt('WeaponIKAlpha', 0.004) == '0.00'
    assert sc.fmt('IsFalling', True) == 'true' and sc.fmt('UpperBodyState', 1) == '1'
