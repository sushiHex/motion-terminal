"""cloth_motion: drag lean, a garment between the legs and jiggle, read from synthetic review samples."""
import math

import pytest

import cloth_motion as cm

DT = 1.0 / 30.0


def _tm(p):
    return list(p) + [0.0, 0.0, 0.0, 1.0]


def _row(k, travel_y, extra=None, cloth=None):
    """A body walking along +Y at travel_y: pelvis 100 cm up, thighs 15 cm either side of it."""
    tm = {'pelvis': _tm([0.0, travel_y, 100.0]), 'thigh_l': _tm([-15.0, travel_y, 90.0]),
          'thigh_r': _tm([15.0, travel_y, 90.0])}
    tm.update({b: _tm(p) for b, p in (extra or {}).items()})
    row = {'k': k, 'tm': tm, 'dt': DT, 'loc': [0.0, 0.0, 0.0]}
    if cloth is not None:
        row['cloth_motion'] = {'ok': True, 'sections': cloth}
    return row


def _hem(final, skinned, section=4):
    return {'section': section, 'asset': 'Skirt', 'moving': 100, 'pinned': 0, 'hem': 20,
            'hem_final': final, 'hem_skinned': skinned}


def test_the_travel_axis_comes_from_the_pelvis_and_ignores_the_clips_wrap():
    rows = [_row(k, 5.0 * k) for k in range(30)] + [_row(30, 0.0)]       # the last frame wraps back to the start
    fwd, speed = cm.axes(rows)
    assert fwd == pytest.approx([0.0, 1.0, 0.0])
    assert speed == pytest.approx(150.0)
    assert cm.axes([_row(k, 0.0) for k in range(10)])[0] is None           # in place: no direction to trail along


def test_a_hem_left_behind_on_a_walk_reads_as_trail_and_lean():
    rows = []
    for k in range(30):
        y = 5.0 * k
        rows.append(_row(k, y, cloth=[_hem([5.0, y - 20.0, 40.0], [5.0, y, 40.0])]))   # 20 cm behind, 60 cm below
    got = cm.sections(rows)['4']
    assert got['asset'] == 'Skirt' and got['frames'] == 30
    assert got['trail_cm']['mean'] == pytest.approx(20.0)
    assert got['lean_deg']['mean'] == pytest.approx(math.degrees(math.atan2(20.0, 60.0)), abs=0.01)
    assert got['crossed_frames'] == 0 and got['inward_cm']['mean'] == pytest.approx(0.0)


def test_two_hem_halves_drawn_in_toward_each_other_read_inward_though_their_mean_stays():
    rows = []
    for k in range(10):
        sides = [{'count': 10, 'final': [-8.0, 0.0, 40.0], 'skinned': [-18.0, 0.0, 40.0]},
                 {'count': 10, 'final': [8.0, 0.0, 40.0], 'skinned': [18.0, 0.0, 40.0]}]
        hem = dict(_hem([0.0, 0.0, 40.0], [0.0, 0.0, 40.0]), hem_sides=sides)
        rows.append(_row(k, 0.0, cloth=[hem]))
    got = cm.sections(rows)['4']
    assert got['inward_cm']['mean'] == pytest.approx(10.0) and got['crossed_frames'] == 0


def test_a_strip_pulled_across_the_legs_mid_plane_reads_inward_and_crossed():
    tip = 'strip_03'
    off = [_row(k, 0.0, {tip: [-20.0, 10.0, 40.0]}) for k in range(20)]        # the bake: on the left thigh's front
    on = [_row(k, 0.0, {tip: [-20.0 if k < 10 else 4.0, 10.0, 40.0]}) for k in range(20)]   # half the take: across
    got = cm.chains(on, off, [tip])[tip]
    assert got['crossed_frames'] == 10
    assert got['inward_cm']['max'] == pytest.approx(24.0) and got['inward_cm']['min'] == pytest.approx(0.0)
    assert got['trail_cm'] is None                                               # in place: no trail is read
    assert cm.chains(on, [], [tip]) == {}                                         # no bake, nothing to compare


def test_jiggle_reads_the_wobble_rate_not_the_slow_swing():
    n = 120
    slow = [10.0 * math.sin(2 * math.pi * 0.5 * k * DT) for k in range(n)]
    fast = [s + 1.0 * math.sin(2 * math.pi * 6.0 * k * DT) for k, s in enumerate(slow)]
    got = cm.jiggle(fast, DT)
    assert got['hz'] == pytest.approx(6.0, abs=1.0)
    assert 0.3 < got['rms_cm'] < 1.0
    assert cm.jiggle(slow, DT)['rms_cm'] < 0.1                     # a slow swing alone is not a jiggle
    assert cm.jiggle([1.0] * 5, DT) is None


def test_steps_report_the_world_step_and_whether_the_component_moved():
    rows = [_row(k, 0.0) for k in range(5)]
    rows[2]['dt'] = 1.0 / 60.0
    rows[-1]['loc'] = [0.0, 30.0, 0.0]
    got = cm.steps(rows)
    assert got['dt_min'] == pytest.approx(1.0 / 60.0) and got['dt_max'] == pytest.approx(DT)
    assert got['moved_cm'] == pytest.approx(30.0)
    assert cm.steps([{'k': 0, 'tm': {}}]) is None                  # a driver from before the steps were recorded


def _grux_row(k, hem_y, sides_x=(-8.0, 8.0)):
    """A body facing +Y as Grux's component space has it (thigh_l at +X), knees 10 cm in front of the hips, a flap hem
    hung across the mid-plane at hem_y."""
    tm = {'pelvis': _tm([0.0, 0.0, 120.0]), 'thigh_l': _tm([16.0, 0.0, 112.0]), 'thigh_r': _tm([-16.0, 0.0, 112.0]),
          'calf_l': _tm([20.0, 10.0, 55.0]), 'calf_r': _tm([-20.0, 10.0, 55.0])}
    sides = [{'count': 10, 'final': [x, hem_y, 40.0], 'skinned': [x, 22.0, 40.0]} for x in sides_x]
    hem = dict(_hem([0.0, hem_y, 40.0], [0.0, 22.0, 40.0]), hem_sides=sides)
    return {'k': k, 'tm': tm, 'dt': DT, 'loc': [0.0, 0.0, 0.0], 'cloth_motion': {'ok': True, 'sections': [hem]}}


def test_a_panel_hung_across_the_mid_plane_is_read_by_its_hem_in_front_of_the_legs():
    # in front of the knees (y 22 against 10) on 7 frames, pulled back behind them (y 0) on 3: the mid-plane crossing
    # is the flap's own shape, the hem behind the legs is what the eye sees
    rows = [_grux_row(k, 22.0) for k in range(7)] + [_grux_row(k, 0.0) for k in range(7, 10)]
    got = cm.sections(rows)['4']
    assert got['centred'] is True and got['behind_legs_frames'] == 3
    assert got['ahead_cm']['max'] == pytest.approx(12.0) and got['ahead_cm']['min'] == pytest.approx(-10.0)


def test_a_panel_hung_to_one_side_is_not_centred():
    rows = [_grux_row(k, 22.0, sides_x=(4.0, 12.0)) for k in range(10)]
    assert cm.sections(rows)['4']['centred'] is False


def test_chain_tips_are_the_collider_tails_else_the_last_bone():
    prof = {'chains': [{'root': 'belt', 'bones': ['belt', 'a', 'b']}, {'root': 'hair', 'bones': ['hair', 'h2']}],
            'colliders': {'chains': {'belt': {'tails': [{'bone': 'a'}, {'bone': 'b'}]}}}}
    assert cm.chain_tips(prof) == ['a', 'b', 'h2']
