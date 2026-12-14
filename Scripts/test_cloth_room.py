"""cloth_room: the cloth bodies refitted around the skin with room for the rows hung from the pinned ones, the feet
added, and the profile record hit_reaction_core.cloth_collision_spec builds from."""
import math

import cloth_attach as ca
import cloth_room as cr
import hit_reaction_core as core

Q = [0.0, 0.0, 0.0, 1.0]
REF = {'pelvis': [0.0, 0.0, 100.0] + Q, 'spine_01': [0.0, 0.0, 115.0] + Q, 'thigh_l': [10.0, 0.0, 95.0] + Q,
       'calf_l': [10.0, 0.0, 50.0] + Q, 'foot_l': [10.0, 0.0, 8.0] + Q, 'ball_l': [10.0, 15.0, 2.0] + Q}
HIER = {'parents': {'pelvis': None, 'spine_01': 'pelvis', 'thigh_l': 'pelvis', 'calf_l': 'thigh_l', 'foot_l': 'calf_l',
                    'ball_l': 'foot_l'},
        'bones': ['pelvis', 'spine_01', 'thigh_l', 'calf_l', 'foot_l', 'ball_l']}
PROFILE = {'rig': 'X', 'roles': {'pelvis': 'pelvis', 'spine': ['spine_01'], 'thigh_l': 'thigh_l', 'calf_l': 'calf_l',
                                 'foot_l': 'foot_l'},
           'scale': {'height_cm': 200.0}, 'secondary': {'parts': []}}


def _tube(a, b, rx, ry, rings=12, around=36):
    out = []
    for i in range(rings + 1):
        c = [a[k] + (b[k] - a[k]) * i / rings for k in range(3)]
        out += [[c[0] + rx * math.cos(2 * math.pi * j / around), c[1] + ry * math.sin(2 * math.pi * j / around), c[2]]
                for j in range(around)]
    return out


def _skin(bones):
    b = bones[0]
    if b == 'pelvis':
        return _tube([0, 0, 100], [0, 0, 115], 18.0, 14.0)
    if b == 'thigh_l':
        return _tube([10, 0, 95], [10, 0, 50], 9.0, 9.0)
    if b == 'calf_l':
        return _tube([10, 0, 50], [10, 0, 8], 7.0, 7.0)
    if b == 'foot_l':                                # a foot along +Y, heel to toes, flat
        return [[10 + x, y, z] for x in (-4, 0, 4) for y in range(-6, 22, 2) for z in (2, 6, 10)]
    return []


def test_every_cloth_role_and_the_foot_get_bodies_and_the_spec_builds_them():
    got = cr.fit(PROFILE, HIER, _skin, REF, [], {})
    assert set(got) == {'pelvis', 'thigh_l', 'calf_l', 'foot_l'}
    assert 'old' in got['thigh_l'] and 'old' not in got['foot_l']         # the foot is new
    prof = dict(PROFILE, secondary=dict(PROFILE['secondary'], cloth_room=cr.profile_entry(got, ['walk'], 12.0)))
    spec = core.cloth_collision_spec(prof, REF)
    roles = [b['role'] for b in spec['bodies']]
    assert roles == ['pelvis', 'thigh_l', 'calf_l', 'foot_l']
    foot = spec['bodies'][-1]
    assert foot['bone'] == 'foot_l' and all(e['type'] == 'tapered' and e['from'] == 'room:foot' for e in foot['elements'])
    # the foot runs along its long axis: heel to toes, about 25 cm
    a, b = got['foot_l']['segment']
    assert 20.0 < math.dist(a, b) < 28.0 and abs(b[1] - a[1]) > 18.0
    # each element is in its bone's frame: posed back by the reference pose, the body covers its skin
    assert got['thigh_l']['fit']['uncovered']['max_cm'] < 0.5


def test_a_hung_row_in_front_of_the_hip_gets_room_and_the_old_body_did_not_give_it():
    # a row 1 cm off the thigh's front skin at the hip, as the thigh sees it over a take
    path = [([10.0 + x, 10.0, 90.0], 1.0) for x in (-3.0, 0.0, 3.0)]
    prof = dict(PROFILE, colliders={'fitted': {'thigh_l': {'skin': {'near': [10.0, -2.0, 95.0], 'far': [10.0, 0.0, 50.0],
                                                                    'radius_cm': [16.0, 9.0]}}}})
    got = cr.fit(prof, HIER, _skin, REF, [], {'thigh_l': path})
    t = got['thigh_l']
    assert t['old']['path_depth_cm'] > 3.0          # the cover-of-the-glute body held it deep
    assert t['path_depth_cm'] <= 1.05               # the refit leaves it at most its thickness in
    assert cr.lines('X', got)


def test_the_rows_hung_from_the_pins_are_the_movable_particles_near_them():
    lay = {'local': [[0.0, 0.0, 0.0], [0.0, 0.0, -5.0], [0.0, 0.0, -20.0], [30.0, 0.0, 0.0]], 'attach': [0]}
    assert ca.room_particles(lay, [0.0, 15.0, 80.0, 0.0]) == [1]
    assert ca.room_particles(lay, [15.0, 15.0, 80.0, 15.0]) == []           # nothing pinned: nothing hangs


def test_the_attach_path_is_the_hung_rows_as_the_bone_sees_them_in_the_reference_pose():
    pts = [[0.0, 20.0, -10.0], [4.0, 20.0, -10.0], [0.0, 20.0, -15.0], [4.0, 20.0, -15.0]]
    md = [0.0, 0.0, 15.0, 15.0]

    def sample(k, thigh):
        flat = [c for p in pts for c in [p[0], p[1], p[2] + 100.0]]
        return {'k': k, 'tm': {'pelvis': [0.0, 0.0, 100.0] + Q, 'thigh_l': thigh},
                'cloth_state': {'assets': [{'name': 'Flap', 'xyz': flat, 'max_distance': md}]}}
    ss = [sample(0, [0.0, 0.0, 95.0] + Q), sample(1, [0.0, 5.0, 95.0] + Q)]   # the thigh moves 5 cm forward
    got = ca.attach_path(ss, 'Flap', {}, 'thigh_l', [0.0, 0.0, 95.0] + Q)
    assert len(got) == 4                                                         # 2 hung particles x 2 frames
    ys = sorted(round(p[1], 3) for p in got)
    assert ys == [15.0, 15.0, 20.0, 20.0]       # frame 1: the thigh came 5 cm toward them, so 5 cm nearer it
