"""dyn_confine: a chain resting on one side of the legs' mid-plane is held on that side, and only side to side."""
import math

import pytest

import dyn_confine as dc

IDENT = [0.0, 0.0, 0.0, 1.0]


def _turn_z(deg):
    h = math.radians(deg) / 2.0
    return [0.0, 0.0, math.sin(h), math.cos(h)]


def test_particles_are_split_by_the_side_they_rest_on_and_the_middle_is_left_free():
    rest = {'Bone:fr_l': [-20.0, 10.0, 60.0], 'Bone:fr_r': [20.0, 10.0, 60.0], 'Bone:mid': [2.0, -10.0, 60.0]}
    got = dc.sides(rest, [0.0, 0.0, 90.0], [1.0, 0.0, 0.0], clear_cm=5.0)
    assert got == {'l': ['Bone:fr_l'], 'r': ['Bone:fr_r']}


def test_the_plane_lies_on_the_mid_plane_facing_each_side_in_the_pelvis_frame():
    rest = {'Bone:a': [-20.0, 0.0, 60.0], 'Bone:b': [25.0, 5.0, 50.0]}
    pelvis = ([0.0, 3.0, 100.0], _turn_z(90.0))            # the pelvis turned: the plane must be in its frame
    plans = dc.plan(rest, 'pelvis', pelvis, [-15.0, 0.0, 95.0], [15.0, 0.0, 95.0], 5.0, 6.0, 'belt')
    assert [p['side'] for p in plans] == ['l', 'r'] and [p['particles'] for p in plans] == [['Bone:a'], ['Bone:b']]
    for p in plans:
        assert p['bone'] == 'pelvis' and p['strength_hz'] == 6.0 and p['name'] == 'confine_belt_' + p['side']
        # back to component space: the point is on the mid-plane (x = 0) and +Z faces the particles' side
        point = [dc.qrot(pelvis[1], p['translation'])[i] + pelvis[0][i] for i in range(3)]
        normal = dc.qrot(pelvis[1], dc.qrot(p['rotation_xyzw'], [0.0, 0.0, 1.0]))
        assert point[0] == pytest.approx(0.0, abs=1e-3)
        assert normal == pytest.approx([-1.0 if p['side'] == 'l' else 1.0, 0.0, 0.0], abs=1e-5)
        for name in p['particles']:                         # every confined particle rests inside its half-space
            assert (rest[name][0] - point[0]) * normal[0] > 0


def test_the_limit_is_side_to_side_only():
    # a plane whose normal is lateral leaves fore-aft (Y) and vertical (Z) motion untouched
    plans = dc.plan({'Bone:a': [-20.0, 0.0, 60.0]}, 'pelvis', ([0.0, 0.0, 100.0], IDENT),
                    [-15.0, 0.0, 95.0], [15.0, 0.0, 95.0], 5.0, 6.0, 'belt')
    normal = dc.qrot(plans[0]['rotation_xyzw'], [0.0, 0.0, 1.0])
    assert normal[1] == pytest.approx(0.0, abs=1e-6) and normal[2] == pytest.approx(0.0, abs=1e-6)


def test_no_mid_plane_no_confiner():
    assert dc.plan({'Bone:a': [1.0, 0.0, 0.0]}, 'pelvis', ([0.0] * 3, IDENT), [0.0, 0.0, 90.0], [0.0, 0.0, 80.0],
                   5.0, 6.0, 'belt') == []


def test_q_z_to_maps_z_onto_any_direction_including_straight_down():
    for d in ([1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0], [0.6, 0.0, 0.8]):
        assert dc.qrot(dc.q_z_to(d), [0.0, 0.0, 1.0]) == pytest.approx(d, abs=1e-6)


def test_at_rest_moves_each_plane_out_to_its_innermost_particle_less_the_clearance():
    # a front strip hanging on the leg's line is pushed inward by the knee; on the mid-plane it can still slide into
    # the slot between the legs, at its rest it cannot come nearer the middle than it hangs (less its radius)
    rest = {'Bone:l1': [-20.0, 0.0, 60.0], 'Bone:l2': [-29.0, 0.0, 20.0], 'Bone:r1': [14.0, 0.0, 60.0],
            'Bone:mid': [2.0, 0.0, 60.0]}
    pelvis = ([0.0, 3.0, 100.0], _turn_z(30.0))
    mid = dc.plan(rest, 'pelvis', pelvis, [-15.0, 0.0, 95.0], [15.0, 0.0, 95.0], 5.0, 4.0, 'belt')
    held = dc.plan(rest, 'pelvis', pelvis, [-15.0, 0.0, 95.0], [15.0, 0.0, 95.0], 5.0, 4.0, 'belt', at='rest')
    assert [p['offset_cm'] for p in mid] == [0.0, 0.0]
    assert [(p['side'], p['offset_cm'], p['particles']) for p in held] == [
        ('l', 15.0, ['Bone:l1', 'Bone:l2']), ('r', 9.0, ['Bone:r1'])]
    for p in held:
        point = [dc.qrot(pelvis[1], p['translation'])[i] + pelvis[0][i] for i in range(3)]
        normal = dc.qrot(pelvis[1], dc.qrot(p['rotation_xyzw'], [0.0, 0.0, 1.0]))
        assert point[0] == pytest.approx(-15.0 if p['side'] == 'l' else 9.0, abs=1e-3)
        for name in p['particles']:                         # the rest pose stays clear of the plane by its radius
            assert (rest[name][0] - point[0]) * normal[0] >= 5.0 - 1e-3


def test_a_part_is_confined_whole_to_one_side_or_not_at_all():
    rest = {'Bone:a1': [-20.0, 0.0, 60.0], 'Bone:a2': [-25.0, 0.0, 20.0],      # strip a: clear on the left
            'Bone:b1': [-20.0, 0.0, 60.0], 'Bone:b2': [3.0, 0.0, 20.0],       # strip b: its end hangs in the middle
            'Bone:c1': [-20.0, 0.0, 60.0], 'Bone:c2': [20.0, 0.0, 20.0],      # strip c: hung across both sides
            'Bone:d1': [20.0, 0.0, 60.0]}                                    # strip d: clear on the right
    parts = {'Bone:a1': 'a', 'Bone:a2': 'a', 'Bone:b1': 'b', 'Bone:b2': 'b', 'Bone:c1': 'c', 'Bone:c2': 'c',
             'Bone:d1': 'd'}
    assert dc.sides(rest, [0.0, 0.0, 90.0], [1.0, 0.0, 0.0], 5.0, parts) == {
        'l': ['Bone:a1', 'Bone:a2'], 'r': ['Bone:d1']}
    # without parts every particle is its own part (the strip down the middle splits)
    assert dc.sides(rest, [0.0, 0.0, 90.0], [1.0, 0.0, 0.0], 5.0)['r'] == ['Bone:c2', 'Bone:d1']
    # a chain with no part clear on either side gets no confiner
    assert dc.plan({'Bone:b2': [3.0, 0.0, 20.0]}, 'pelvis', ([0.0, 0.0, 100.0], IDENT), [-15.0, 0.0, 95.0],
                   [15.0, 0.0, 95.0], 5.0, 2.0, 'belt', 'rest') == []


def test_the_plane_is_solved_after_the_leg_so_it_puts_back_a_share_of_what_the_leg_pushed_past_it():
    dt = 1.0 / 60.0
    assert dc.pass_alpha(4.0, dt) == pytest.approx(0.149, abs=1e-3)
    assert dc.leg_overlap_cm(4.0, dt, 7.28) == pytest.approx(1.08, abs=0.01)    # round 10: -1.52 cm into calf_r
    assert dc.step_share(4.0, dt, 16) == pytest.approx(0.925, abs=1e-3)
    assert dc.step_share(4.0, dt, 3) == pytest.approx(0.384, abs=1e-3)


def test_at_is_checked():
    dc.check({'strength_hz': 4.0, 'at': 'rest'})
    dc.check({'strength_hz': 4.0, 'at': 'mid'})
    with pytest.raises(ValueError):
        dc.plan({'Bone:a': [-20.0, 0.0, 60.0]}, 'pelvis', ([0.0] * 3, IDENT), [-15.0, 0.0, 95.0], [15.0, 0.0, 95.0],
                5.0, 4.0, 'belt', at='legs')


@pytest.mark.parametrize('bad', [{}, {'strength_hz': 0.0}, {'strength_hz': -1.0}, {'strength_hz': float('nan')},
                                 {'strength_hz': 2.0, 'extra': 1}, {'strength_hz': 2.0, 'at': 'legs'},
                                 {'at': 'rest'}])
def test_a_confine_entry_is_checked(bad):
    with pytest.raises(ValueError):
        dc.check(bad)
