"""cloth_repaint.plan frees only the particles a leg walks through deeper than their max distance leaves room for."""
import cloth_repaint as cr

THIGH = {'bone': 'thigh_l', 'role': 'thigh_l', 'elements': [{
    'type': 'tapered', 'center': [0.0, 0.0, -20.0], 'rotation_xyzw': [0.0, 0.0, 0.0, 1.0], 'length_cm': 40.0,
    'radius_cm': 10.0, 'radius_end_cm': 10.0}]}
WAIST = {'bone': 'pelvis', 'role': 'pelvis', 'elements': [{
    'type': 'tapered', 'center': [0.0, 0.0, 0.0], 'rotation_xyzw': [0.0, 0.0, 0.0, 1.0], 'length_cm': 10.0,
    'radius_cm': 30.0, 'radius_end_cm': 30.0}]}


def _sample(k, xyz, md):
    tm = {'thigh_l': [0.0, 0.0, 100.0, 0.0, 0.0, 0.0, 1.0], 'pelvis': [0.0, 0.0, 110.0, 0.0, 0.0, 0.0, 1.0]}
    return {'k': k, 'tm': tm, 'cloth_state': {'assets': [{'name': 'Flap', 'xyz': xyz, 'max_distance': md}]}}


def test_a_pinned_particle_the_thigh_walks_through_is_given_room_and_the_rest_keep_their_paint():
    # 0: pinned on the thigh's axis on frame 1 (10 cm inside); 1: free (80 cm), as deep; 2: pinned, outside the thigh
    # but inside the waist body (the belt row): never planned; 3: 1 cm, 15 cm off the axis (outside)
    md = [0.0, 80.0, 0.0, 1.0]
    out = [0.0, 30.0, 80.0, 0.0, 30.0, 80.0, 0.0, 0.0, 112.0, 15.0, 0.0, 80.0]
    deep = [0.0, 0.0, 80.0, 0.0, 0.0, 80.0, 0.0, 0.0, 112.0, 15.0, 0.0, 80.0]
    got = cr.plan([('walk', [_sample(0, out, md), _sample(1, deep, md)])], [THIGH, WAIST])
    assert list(got['Flap']) == [0]
    p = got['Flap'][0]
    assert p['before'] == 0.0 and p['deepest_cm'] == 10.0 and p['body'] == 'thigh_l' and p['where'] == ['walk', 1]
    assert p['after'] == 13.0                                     # 10 deep + 1 thickness + 2 margin
    entry = cr.profile_entry(got, ['walk'], 'why')
    assert entry['assets'] == {'Flap': {'particles': {'0': [0.0, 13.0]}}} and entry['from'] == ['walk']


def test_no_particles_recorded_plans_nothing():
    assert cr.plan([('walk', [{'k': 0, 'tm': {}}])], [THIGH]) == {}
