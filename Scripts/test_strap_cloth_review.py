"""strap_cloth_review: the review's reading of straps drawn as cloth (bone reports without them, garment analyses
without their assets, the free end's angle and speed, the strap through a garment panel)."""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import strap_cloth_review as scr  # noqa: E402


def test_bone_view_drops_the_cloth_chains_and_keeps_the_rest():
    prof = {'chains': [{'root': 'belt', 'bones': ['belt', 'big_pack_l', 'loin_cloth_fr_l_01', 'loin_cloth_fr_l_02',
                                                   'loin_cloth_bk_r_01']}],
            'colliders': {'chains': {'belt': {'tails': [{'bone': 'big_pack_l'}, {'bone': 'loin_cloth_fr_l_03'},
                                                        {'bone': 'loin_cloth_bk_r_03'}]}}}}
    got = scr.bone_view(prof, ['loin_cloth_fr_l'])
    assert got['chains'][0]['bones'] == ['belt', 'big_pack_l', 'loin_cloth_bk_r_01']
    assert [t['bone'] for t in got['colliders']['chains']['belt']['tails']] == ['big_pack_l', 'loin_cloth_bk_r_03']
    assert len(prof['chains'][0]['bones']) == 5                       # the profile itself untouched
    assert scr.bone_view(prof, None) is prof
    alone = {'chains': [{'root': 'strap_01', 'bones': ['strap_01', 'strap_02']}],
             'colliders': {'chains': {'strap_01': {'tails': [{'bone': 'strap_02'}]}}}}
    got = scr.bone_view(alone, ['strap'])                             # a chain left empty is gone, not indexed
    assert got['chains'] == [] and got['colliders']['chains'] == {}


def test_without_assets_filters_the_cloth_state_only():
    s = [{'k': 0, 'tm': {}, 'cloth_state': {'ok': True, 'assets': [{'name': 'Grux_APEX'}, {'name': 'MT_Strap_x'}]}},
         {'k': 1}]
    got = scr.without_assets(s, ['MT_Strap_x'])
    assert [a['name'] for a in got[0]['cloth_state']['assets']] == ['Grux_APEX'] and got[1] is s[1]
    assert len(s[0]['cloth_state']['assets']) == 2
    assert scr.without_assets(s, []) is s


def _strap(n=11, step=5.0):
    """A strap hanging from (0, 0, 100) along -Z: particle i at depth i * step; the top particle held."""
    rest = [[0.0, 0.0, 100.0 - i * step] for i in range(n)]
    md = [0.0] + [float(2 * i * step) for i in range(1, n)]
    return rest, md


def _swung(rest, deg):
    t = math.radians(deg)
    return [[(100.0 - p[2]) * math.sin(t), 0.0, 100.0 - (100.0 - p[2]) * math.cos(t)] for p in rest]


def _flat(pts):
    return [c for p in pts for c in p]


def test_free_end_reads_the_angle_from_vertical_and_the_speed():
    rest, md = _strap()
    samples = []
    for k, deg in enumerate((0.0, 30.0, 90.0)):
        samples.append({'k': k, 'dt': 1.0 / 30.0, 'cloth_state': {'assets': [
            {'name': 'S', 'xyz': _flat(rest), 'max_distance': md, 'sim_xyz': _flat(_swung(rest, deg))}]}})
    got = scr.free_end(samples, 'S', whole=True)
    assert scr.free_end(samples, 'S') == got                         # a single line of particles: one piece either way
    rows = got[0]
    assert [r[0] for r in rows] == [0, 1, 2] and [r[1] for r in rows] == [0.0, 30.0, 90.0]
    assert rows[0][2] is None
    end = 50.0                                                        # the free end: the last particle, 50 cm down
    want = 2 * end * math.sin(math.radians(15.0)) * 30.0               # the chord from 0 to 30 deg, per 1/30 s
    assert math.isclose(rows[1][2], round(want, 1), abs_tol=0.11) and rows[1][3] == rows[1][2]   # the top is still


def _panel():
    """A 5 x 5 panel in the X-Z plane at y = 0, 2 cm apart, hanging below z = 100."""
    return [[x * 2.0, 0.0, 100.0 - z * 2.0] for z in range(5) for x in range(5)]


def test_pass_through_counts_strap_particles_behind_the_panel_they_hang_in_front_of():
    panel = _panel()
    skinned = [[4.0, 2.0, 96.0], [2.0, 2.0, 94.0], [30.0, 2.0, 96.0]]        # all in front of the piece (+y)
    frames = [[[4.0, 2.0, 96.0], [2.0, 1.0, 94.0], [30.0, -1.0, 96.0]],       # none through (the third is off it)
              [[4.0, -1.0, 96.0], [2.0, -0.5, 94.0], [30.0, -1.0, 96.0]]]     # two through
    samples = []
    for k, sim in enumerate(frames):
        samples.append({'k': k, 'tm': {'pelvis': [4.0, -10.0, 96.0, 0.0, 0.0, 0.0, 1.0]}, 'cloth_state': {'assets': [
            {'name': 'G', 'xyz': _flat(panel), 'max_distance': [0.0] * 25, 'sim_xyz': _flat(panel)},
            {'name': 'S', 'xyz': _flat(skinned), 'max_distance': [0.0, 1.0, 1.0], 'sim_xyz': _flat(sim)}]}})
    got = scr.pass_through(samples, ['S'], 'G')
    assert got == {'S': {0: {'frames': [1], 'max_particles': 2, 'particles_frames': 2, 'measured_frames': 2,
                             'eligible': 4}}}
    lines = scr.format_lines('Grux', {'S': scr.free_end(samples, 'S', whole=True)}, got)
    assert any('wrong side of garment piece 0: 1 of 2 frames [1], at most 2 particles' in line for line in lines)
    for s in samples:                                                 # no simulation recorded: unmeasured, not clean
        s['cloth_state']['assets'][1].pop('sim_xyz')
    lines = scr.format_lines('Grux', {}, scr.pass_through(samples, ['S'], 'G'))
    assert any('UNMEASURED' in line for line in lines)


def test_free_end_speed_uses_the_time_between_kept_samples():
    rest, md = _strap()
    samples = [{'k': 0, 't': 0.0, 'cloth_state': {'assets': [
                   {'name': 'S', 'xyz': _flat(rest), 'max_distance': md, 'sim_xyz': _flat(rest)}]}},
               {'k': 1, 't': 0.1, 'dt': 1.0 / 30.0, 'cloth_state': {'assets': [
                   {'name': 'S', 'xyz': _flat(rest), 'max_distance': md,
                    'sim_xyz': _flat([[p[0] + 1.0, p[1], p[2]] for p in rest])}]}}]
    rows = scr.free_end(samples, 'S', whole=True)[0]
    assert rows[1][2] == 10.0                                         # 1 cm over 0.1 s, not over the tick's 1/30 s


def test_capsule_depth_measures_as_chaos_tapered_capsule_does():
    cap = ('thigh', [0.0, 0.0, 10.0], 4.0, [0.0, 0.0, -10.0], 8.0)
    assert math.isclose(scr.capsule_depth([0.0, 0.0, 0.0], cap), 6.0)          # mid radius 6, on the axis
    assert math.isclose(scr.capsule_depth([0.0, 0.0, 16.0], cap), -2.0)        # past the small end's cap
    assert math.isclose(scr.capsule_depth([0.0, 0.0, -18.0], cap), 0.0)        # on the big end's cap
    # beside the cone: the axis distance minus the radius interpolated at the projection (TaperedCapsule.h 113-121),
    # not the Euclidean distance to the cone's slanted side
    assert math.isclose(scr.capsule_depth([20.0, 0.0, 0.0], cap), -14.0)
    assert math.isclose(scr.capsule_depth([3.0, 4.0, 5.0], ('s', [0.0, 0.0, 5.0], 7.0, [0.0, 0.0, 5.0], 7.0)), 2.0)


def test_held_rows_are_read_against_the_bodies_posed_by_the_frame():
    # one body on bone 'b', a capsule along the bone's local Z of radius 5 at both ends, 20 long
    bodies = {'thigh_l': {'bone': 'b', 'elements': [
        {'center': [0.0, 0.0, 0.0], 'rotation_xyzw': [0.0, 0.0, 0.0, 1.0], 'length_cm': 20.0,
         'radius_cm': 5.0, 'radius_end_cm': 5.0}]}}
    xyz = [[3.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 2.0, 30.0]]
    md = [0.0, 0.0, 5.0]                                   # two held, one free
    frame = {'k': 7, 'tm': {'b': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]}, 'cloth_state': {'assets': [
        {'name': 'S', 'xyz': _flat(xyz), 'max_distance': md, 'sim_xyz': _flat([[5.6, 0.0, 0.0]] + xyz[1:])}]}}
    (k, deep, role, inside, sim), = scr.held_in_bodies([frame], 'S', bodies)
    assert (k, role, inside) == (7, 'thigh_l', 1) and math.isclose(deep, 2.0) and math.isclose(sim, -0.6)
    # the bone moved 10 cm along X: the second held row is now at the axis, the first outside
    moved = dict(frame, tm={'b': [10.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]})
    (_k, deep, _role, inside, _sim), = scr.held_in_bodies([moved], 'S', bodies)
    assert inside == 1 and math.isclose(deep, 5.0)
    assert scr.held_in_bodies([dict(frame, tm={})], 'S', bodies) == []          # no posed body: no reading
