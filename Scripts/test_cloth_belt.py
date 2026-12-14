"""cloth_belt: the belt where a garment hangs from it, read from the probe's weight brackets; how much of the garment
runs through the belt over recorded particles; the flare (the belt below the attach line turned outward) and its plan."""
import json
import math
import re

import pytest

import cloth_belt as cb

PELVIS = [0.0, 0.0, 100.0, 0.0, 0.0, 0.0, 1.0]
PROFILE = {'roles': {'pelvis': 'pelvis', 'thigh_l': 'thigh_l', 'thigh_r': 'thigh_r', 'spine': ['spine_01']},
           'secondary': {'parts': [{'kind': 'chain', 'parent': 'pelvis', 'root': 'belt', 'id': 'belt'},
                                   {'kind': 'chain', 'parent': 'head', 'root': 'hair_01', 'id': 'hair'}]}}


def _garment():
    """A front piece 20 cm before the pelvis: 5 columns 5 cm apart, rows at drops 0 (pinned), 5, 10, 20, 30."""
    pts, md = [], []
    for drop in (0.0, 5.0, 10.0, 20.0, 30.0):
        for x in (-10.0, -5.0, 0.0, 5.0, 10.0):
            pts.append([x, 20.0, 100.0 - drop])
            md.append(0.0 if drop == 0.0 else 10.0)
    return pts, md


def _plate(inner=22.0, outer=24.0, low=92.0, high=106.0):
    """A plate before the garment's top: its lower edge 8 cm below the attach line, 2..4 cm out from the garment."""
    out = []
    for x in range(-12, 13):
        for z in range(int(low), int(high) + 1, 2):
            for y in (inner, outer):
                out += [float(x), y, float(z)]
    return out


def _record(plate=None, per_bone=None):
    pts, md = _garment()
    assets = [{'name': 'Flap', 'xyz': [c for p in pts for c in p], 'max_distance': md, 'thickness_cm': 1.0}]
    plate = _plate() if plate is None else plate
    ref = {'pelvis': PELVIS, 'belt': PELVIS, 'thigh_l': [10.0, 0.0, 95.0, 0.0, 0.0, 0.0, 1.0]}
    return cb.build_record(assets, per_bone or {'belt': [plate] * len(cb.THRESHOLDS)}, ref, PROFILE)


def _rot_z(deg):
    h = math.radians(deg) / 2.0
    return [0.0, 0.0, math.sin(h), math.cos(h)]


def _sample(k, theta_deg, pelvis=PELVIS):
    """The garment swung out by theta about its top row; everything carried by the pelvis transform `pelvis`."""
    pts, md = _garment()
    t = math.radians(theta_deg)
    sim = []
    for p in pts:
        drop = 100.0 - p[2]
        sim.append([p[0], 20.0 + drop * math.sin(t), 100.0 - drop * math.cos(t)])

    def carry(p):
        return cb.from_local(cb.to_local(p, PELVIS), pelvis)
    a = {'name': 'Flap', 'xyz': [c for p in pts for c in carry(p)], 'sim_xyz': [c for p in sim for c in carry(p)],
         'max_distance': md, 'authored': {'thickness': 1.0}}
    return {'k': k, 'tm': {'pelvis': pelvis, 'belt': pelvis}, 'cloth_state': {'assets': [a]}}


def test_the_weight_brackets_give_each_bone_its_share():
    a, b = [0.0, 0.0, 0.0], [1.0, 0.0, 0.0]
    # a: on 'belt' at every threshold (1.0); b: on 'belt' to 0.5 and on 'pelvis' to 0.25 (the bracket middles 0.625
    # and 0.375, normalised)
    got = cb.weights({'belt': [a + b, a + b, a + b, a + b, a, a, a], 'pelvis': [b, b, b]})
    assert got[(0.0, 0.0, 0.0)] == {'belt': 1.0}
    assert got[(1.0, 0.0, 0.0)]['belt'] == pytest.approx(0.625, abs=1e-3)
    assert got[(1.0, 0.0, 0.0)]['pelvis'] == pytest.approx(0.375, abs=1e-3)


def test_the_hub_is_the_root_of_a_chain_hung_from_a_body_bone():
    assert cb.hub_roots(PROFILE) == ['belt']          # the hair chain hangs from the head, no body role here


def test_the_record_finds_the_belts_lower_edge_before_the_garment():
    rec = _record()
    (pan,) = rec['assets']['Flap']
    assert pan['frame']['out'] == [0.0, 1.0, 0.0]
    assert len(pan['belt']) == len(_plate()) // 3
    assert pan['bones'] == {'belt': len(_plate()) // 3}
    bins = pan['bins']
    assert bins and all(b['up'] == pytest.approx(-8.0) for b in bins)
    assert all(b['inner'] == pytest.approx(2.0) and b['outer'] == pytest.approx(4.0) for b in bins)
    assert set(rec['ref_tms']) == {'pelvis', 'belt'}
    assert any('CLOTH_BELT edge Flap' in line and 'behind' in line for line in cb.probe_lines(rec, {'Flap': 1.0}))


def test_a_vertex_mostly_on_the_body_is_not_the_belt():
    plate = _plate()
    # on 'belt' to the 0.25 bracket, on the pelvis to the 0.75 one: 0.375 / (0.375 + 0.825), under BELT_SHARE
    rec = _record(per_bone={'belt': [plate] * 3, 'pelvis': [plate] * 5})
    pan = rec['assets']['Flap'][0]
    assert pan['belt'] == [] and pan['bones'] == {'pelvis': len(plate) // 3}


def test_a_sample_inside_a_layer_reads_its_depth_and_two_layers_leave_the_gap_between_them_clear():
    g = cb.grid([[0.0, o, 0.0] for o in (2.0, 3.0, 4.0, 10.0, 11.0)])
    assert cb.into([0.0, 3.0, 0.0], g, 1.0) == pytest.approx(2.0)          # 2 cm to either widened face
    assert cb.into([0.0, 1.5, 0.0], g, 1.0) == pytest.approx(0.5)
    assert cb.into([0.0, 7.0, 0.0], g, 1.0) is None                        # between the plate and the band
    assert cb.into([0.0, 9.5, 0.0], g, 1.0) == pytest.approx(0.5)
    assert cb.into([5.0, 3.0, 0.0], g, 1.0) is None                        # no belt beside it


@pytest.mark.parametrize('theta, inside', [(0.0, False), (16.0, True)])
def test_the_garment_swung_out_through_the_plate_is_counted(theta, inside):
    rep = cb.report([_sample(k, theta) for k in range(3)], _record())['Flap'][0]
    assert rep['frames'] == 3 and rep['unposed'] == 0 and rep['angle_deg'] == 0.0
    assert rep['into_frames'] == (3 if inside else 0)
    if inside:
        # never deeper than half the plate's widened thickness: (4 + 1 - (2 - 1)) / 2
        assert 0.0 < rep['depth_cm']['max'] <= 2.0 + 1e-6 and rep['area_cm2']['mean'] > 0
    else:
        assert rep['depth_cm'] is None


def test_far_in_front_of_the_plate_is_not_inside_it():
    # round 15's first measure read a column 43.6 cm in front of the plate as 46 cm "into" it
    rep = cb.report([_sample(0, 70.0)], _record())['Flap'][0]
    d = rep['depth_cm']
    assert d is None or d['max'] <= 2.0 + 1e-6


def test_the_relation_is_read_in_the_pelvis_frame_whatever_the_take_does():
    rec = _record()
    moved = [50.0, 30.0, 104.0] + _rot_z(90.0)
    still = cb.report([_sample(0, 16.0)], rec)['Flap'][0]
    assert cb.report([_sample(0, 16.0, pelvis=moved)], rec)['Flap'][0]['area_cm2'] == still['area_cm2']


def test_a_frame_without_a_belt_bone_is_counted_unposed():
    rec = _record()
    s = _sample(0, 10.0)
    del s['tm']['belt']
    rep = cb.report([s], rec)['Flap'][0]
    assert rep['unposed'] == 1 and rep['frames'] == 0
    assert 'unposed' in cb.format_report('X', {'Flap': [rep]})[0]


def test_the_flare_turns_the_belt_below_the_attach_line_out_and_keeps_its_distance_to_it():
    assert cb.flared([0.0, 2.0, 1.0], 20.0) == [0.0, 2.0, 1.0]             # above the line: unchanged
    f = cb.flared([0.0, 2.0, -8.0], 20.0)
    assert f[1] > 2.0 and math.hypot(f[1], f[2]) == pytest.approx(math.hypot(2.0, 8.0))
    assert cb.flare_weight(0.0, -10.0, 10.0) == 1.0 and cb.flare_weight(12.5, -10.0, 10.0) == pytest.approx(0.5)
    assert cb.flare_weight(-16.0, -10.0, 10.0) == 0.0


def test_the_flare_offsets_move_only_the_belt_below_the_line_within_the_piece():
    rec = _record()
    offs = cb.flare_offsets(rec, {'Flap/0': 10.0})
    assert cb.hinge(rec['assets']['Flap'][0]) == (pytest.approx(2.0), pytest.approx(6.0))   # the plate's top, back face
    assert offs and all(p[2] < 106.0 for p, _o in offs)                    # below the hinge (z 106)
    assert all(o[1] >= 0.0 for _p, o in offs)                              # outward (+Y here)
    deep = max(offs, key=lambda po: po[1][1])
    assert deep[0][2] == 92.0                                              # the lowest moves the most
    assert cb.flare_offsets(rec, {}) == []


def test_the_report_measures_the_belt_as_flared():
    rec = _record()
    s = [_sample(0, 16.0)]
    assert cb.report(s, rec)['Flap'][0]['into_frames'] == 1
    assert cb.report(s, rec, angles={'Flap/0': 16.0})['Flap'][0]['into_frames'] == 0


def test_the_plan_never_lets_the_simulated_overlap_pick_the_angle():
    # the skinned pose clears the plate; the simulated garment swung through it would want a turn: none is taken
    rec = _record()
    chosen = cb.plan([('walk', [_sample(k, 16.0) for k in range(2)])], rec, step=2.0, most=20.0)
    row = chosen['Flap/0']
    by = {r['deg']: r for r in row['table']}
    assert by[0.0]['rest_area'] == 0 and by[0.0]['area_mean'] > 0
    assert row['angle_deg'] == 0.0 and row['cleared'] and row['tip_cm'] == 0.0
    assert any('simulated' in line for line in cb.plan_lines('Rig', chosen))


def test_the_plan_takes_the_smallest_bounded_angle_that_clears_the_skinned_pose():
    # the plate's back face 0.5 cm in front of the garment: with the 1 cm thickness the skinned pose is inside it
    rec = _record(plate=_plate(inner=20.5, outer=22.5))
    runs = [('walk', [_sample(0, 0.0)])]
    chosen = cb.plan(runs, rec, step=1.0, most=20.0, tip_max=100.0)
    row = chosen['Flap/0']
    by = {r['deg']: r for r in row['table']}
    assert by[0.0]['rest_area'] > 0 and row['cleared'] and row['angle_deg'] > 0
    assert by[row['angle_deg']]['rest_area'] == 0
    assert all(by[d]['rest_area'] > 0 for d in by if d < row['angle_deg'])
    assert row['tip_cm'] == by[row['angle_deg']]['tip_cm'] > 0
    # bounded below what clears it: the least the bound allows, said so
    tight = cb.plan(runs, rec, step=1.0, most=20.0, tip_max=by[row['angle_deg'] - 1.0]['tip_cm'])['Flap/0']
    assert not tight['cleared'] and 0 < tight['angle_deg'] < row['angle_deg']
    entry = cb.profile_entry(rec, chosen, ['walk'])
    assert entry['angles'] == {'Flap/0': row['angle_deg']} and len(entry['positions']) == len(entry['offsets']) > 0
    assert entry['set'] == cb.SET_ID and entry['from'] == ['walk'] and entry['cleared'] == {'Flap/0': True}


def test_the_plates_lower_half_is_below_midway_from_its_hinge_to_its_lowest_vertex():
    rec = _record()
    pan = rec['assets']['Flap'][0]
    low = cb.lower_half(pan)
    cs = [cb.coords(pan['belt'][j]['p'], pan['frame']) for j in low]
    # the plate runs from its hinge (up 6) down to its edge (up -8): its lower half is below up -1
    assert low and all(c[2] < -1.0 for c in cs)
    assert min(c[2] for c in cs) == pytest.approx(-8.0)
    # the garment swung through the plate's bottom is counted in the lower half, and before / after are both read
    rep = cb.report([_sample(0, 16.0)], rec)['Flap'][0]
    assert rep['lower']['into_frames'] == 1 and rep['lower']['area_cm2']['mean'] > 0
    assert 'authored' not in rep and rep['angle_range_deg'] == [0.0, 0.0]
    flared = cb.report([_sample(0, 16.0)], rec, angles={'Flap/0': 16.0})['Flap'][0]
    assert flared['authored']['lower']['into_frames'] == 1 and flared['lower']['into_frames'] == 0


_S45 = math.sqrt(0.5)
THIGH = [{'bone': 'thigh_l', 'center': [0.0, 0.0, 0.0], 'rotation_xyzw': [0.0, _S45, 0.0, _S45],   # its axis along x
          'length_cm': 30.0, 'radius_cm': 5.0, 'radius_end_cm': 5.0}]


def _yielding(monkeypatch, most=40.0):
    """The record with a plate turn of 12 deg and a plate yield of 2 thicknesses (1 cm) up to `most`, one thigh body."""
    monkeypatch.setattr(cb, 'yield_bodies', lambda profile: [dict(b) for b in THIGH])
    rec = _record()
    prof = {'rig': 'R', 'secondary': {'plate_turn': cb.turn_entry(rec, 12.0),
                                      'plate_yield': cb.yield_entry(2.0, 1.0, step=5.0, most=most)}}
    return rec, prof, cb.yield_spec(rec, prof)


def _thigh_at(y, z):
    return {'belt': PELVIS, 'pelvis': PELVIS, 'thigh_l': [0.0, float(y), float(z), 0.0, 0.0, 0.0, 1.0]}


def test_the_plate_yield_draws_rungs_of_the_plate_turns_own_flare(monkeypatch):
    rec, prof, spec = _yielding(monkeypatch)
    flare = cb.turn_flare(prof['secondary']['plate_turn'])
    assert [r['deg'] for r in spec['rungs']] == [12.0, 17.0, 22.0, 27.0, 32.0, 37.0, 40.0]     # the top is max_deg
    assert spec['rungs'][0] == {'deg': 12.0, 'set': flare['set'], 'offsets': flare['offsets']}  # rung 0: the turn's
    assert [r['set'] for r in spec['rungs']] == [cb.SET_ID + i for i in range(7)]
    assert spec['positions'] == flare['positions'] and spec['clear_cm'] == 2.0 and spec['pieces'] == ['Flap/0']
    # the facet margins: the plate's points 1 cm apart, faces taken up to 2 cm edges, the 5 cm body: 5 - sqrt(25 - 4/3)
    assert spec['margins'] == [pytest.approx(5.0 - math.sqrt(25.0 - 4.0 / 3.0), abs=1e-3)] * len(spec['probe'])
    assert spec['want_cm'] == 2.0 and spec['facet_cm'] == max(spec['margins'])
    assert spec['rungs'][3]['offsets'] == [o for _p, o in cb.flare_offsets(rec, {'Flap/0': 27.0})]
    # the probe is the plate's lower half, each point with its own weights, the bones it and the bodies need
    low = {tuple(rec['assets']['Flap'][0]['belt'][j]['p']) for j in cb.lower_half(rec['assets']['Flap'][0])}
    assert {tuple(spec['positions'][i]) for i in spec['probe']} == low
    assert spec['bones'] == ['belt', 'thigh_l'] and set(spec['ref_tms']) == {'belt'}


def test_the_plate_keeps_its_turn_until_a_thigh_comes_within_the_clearance(monkeypatch):
    _rec, _prof, spec = _yielding(monkeypatch)
    want = spec['want_cm']
    away = cb.yield_pose(spec, _thigh_at(28, 84))
    assert away == {'deg': 12.0, 'weights': [1.0] + [0.0] * 6, 'clear_cm': pytest.approx(3.66 - 0.135, abs=0.01),
                    'want_cm': want, 'capped': False, 'pieces': ['Flap/0']}
    # the thigh 1.75 cm off the plate at its turn (1.62 less the facet margin): the least blend that clears, between
    # the two rungs bracketing it, its clearance measured on the blend drawn
    tms = _thigh_at(28, 86)
    got = cb.yield_pose(spec, tms)
    assert not got['capped'] and 12.0 < got['deg'] and got['clear_cm'] >= want
    r = next(i for i, w in enumerate(got['weights']) if w > 0)
    assert got['weights'][r] + got['weights'][r + 1] == pytest.approx(1.0) and sum(got['weights']) == pytest.approx(1.0)
    drawn = {i: w for i, w in enumerate(got['weights']) if w}
    assert cb.blend_clearance(spec, tms, drawn) == pytest.approx(got['clear_cm'], abs=1e-3)
    assert all(cb.yield_clearance(spec, tms, i) < want for i in range(r + 1))
    assert cb.yield_clearance(spec, tms, r + 1) >= want
    d0, d1 = spec['rungs'][r]['deg'], spec['rungs'][r + 1]['deg']
    assert got['deg'] == pytest.approx(d0 + got['weights'][r + 1] * (d1 - d0), abs=1e-3)
    # a slightly smaller blend falls short: the least, to the bisection's step
    less = {r: drawn[r] + 0.01, r + 1: drawn[r + 1] - 0.01}
    assert cb.blend_clearance(spec, tms, less) < want
    # no rung clears: drawn at the top, said capped, its clearance the top rung's (short); a bone not sampled: none
    top = cb.yield_pose(spec, _thigh_at(30, 90))
    assert top['capped'] and top['deg'] == 40.0 and top['weights'][-1] == 1.0 and top['clear_cm'] < want
    assert cb.yield_pose(spec, {'belt': PELVIS}) is None


def test_a_clearance_that_dips_and_recovers_between_rungs_still_draws_a_clear_plate(monkeypatch):
    # the thigh where the plate's clearance is not monotonic in its angle: -0.16, -0.17 (a dip), -0.10, +0.01 (clear),
    # -0.02 (a dip again), +0.09, +0.22 cm over the rungs 12..40 deg; asked for 0 cm, no facet margins
    _rec, _prof, spec = _yielding(monkeypatch)
    spec = dict(spec, want_cm=0.0, margins=[0.0] * len(spec['probe']))
    tms = _thigh_at(28, 88)
    c = [cb.yield_clearance(spec, tms, i) for i in range(len(spec['rungs']))]
    assert c[1] < c[0] < 0.0 and c[2] < 0.0 <= c[3] and c[4] < 0.0 <= c[5]          # the dips the case is about
    got = cb.yield_pose(spec, tms)
    assert not got['capped'] and 22.0 < got['deg'] <= 27.0                           # between rungs 2 and 3
    drawn = {i: w for i, w in enumerate(got['weights']) if w}
    assert set(drawn) <= {2, 3} and cb.blend_clearance(spec, tms, drawn) >= 0.0      # clear as drawn, not as assumed


def test_a_smoothed_track_is_never_under_the_rule_and_moves_gently():
    # the round-14 walk's tick: the rule at the plate's 25 deg until a thigh comes, then 30.5 / 30.7 / 26.7 for three
    # frames (5.5 deg in one frame)
    needs = [25.0] * 10 + [30.5, 30.7, 26.7] + [25.0] * 10
    track = cb.smooth_track(needs, 4)
    assert all(t >= n - 1e-9 for t, n in zip(track, needs))                         # the clearance kept, every frame
    steps = [abs(b - a) for a, b in zip(track, track[1:])]
    assert max(steps) < 1.5 and max(abs(b - a) for a, b in zip(needs, needs[1:])) == 5.5
    assert track[10 - 9] == 25.0 and track[2] > 25.0                  # it eases out up to 2 x 4 frames ahead
    assert max(track) == pytest.approx(30.7) and track.index(max(track)) == 11        # and peaks where the rule does
    assert cb.smooth_track(needs, 0) == needs and cb.smooth_track([], 4) == []
    assert cb.smooth_track([25.0] * 6, 3) == [25.0] * 6
    # a rise the length of the window: the take's first and last frames are covered as well
    edge = [40.0, 25.0, 25.0, 25.0, 25.0, 25.0, 25.0, 60.0]
    assert all(t >= n for t, n in zip(cb.smooth_track(edge, 3), edge))


def test_a_floor_draws_the_plate_at_or_above_it_and_never_short_of_the_clearance(monkeypatch):
    _rec, _prof, spec = _yielding(monkeypatch)
    want = spec['want_cm']
    away = _thigh_at(28, 84)                                                        # clear at the turn's 12 deg
    assert cb.yield_pose(spec, away, None) == cb.yield_pose(spec, away)
    assert cb.yield_pose(spec, away, 10.0)['deg'] == 12.0                             # under the turn: the turn's
    got = cb.yield_pose(spec, away, 19.5)                                             # between rungs 17 and 22
    assert got['deg'] == pytest.approx(19.5, abs=1e-3) and got['floor_deg'] == 19.5 and not got['capped']
    assert got['weights'][1] == pytest.approx(0.5) and got['weights'][2] == pytest.approx(0.5)
    assert cb.yield_pose(spec, away, 22.0)['weights'][2] == 1.0                      # on a rung: that rung alone
    # the thigh close: the rule needs more than a low floor, so the floor changes nothing; a high one is drawn
    near = _thigh_at(28, 86)
    need = cb.yield_pose(spec, near)
    low = cb.yield_pose(spec, near, 12.5)
    assert low['deg'] == pytest.approx(need['deg'], abs=0.01) and low['clear_cm'] >= want
    assert need['deg'] < 39.0
    high = cb.yield_pose(spec, near, need['deg'] + 1.0)
    assert high['deg'] == pytest.approx(need['deg'] + 1.0, abs=1e-3) and high['clear_cm'] >= want
    top = cb.yield_pose(spec, near, 45.0)                                             # past the top: the top shape
    assert top['deg'] == 40.0 and top['weights'][-1] == 1.0
    assert cb.yield_pose(spec, _thigh_at(30, 90), 45.0)['capped']                    # and capped where it cannot clear


def test_yield_targets_read_the_whole_take_and_need_every_frame(monkeypatch):
    _rec, _prof, spec = _yielding(monkeypatch)
    frames = [(k, _thigh_at(28, 86 if k == 12 else 84)) for k in range(24)]
    assert cb.yield_targets(spec, frames, 30.0) == {}                                 # no smooth_s: none
    smooth = dict(spec, smooth_s=0.1)
    assert cb.smooth_frames(smooth, 30.0) == 3 and cb.smooth_frames(spec, 30.0) == 0
    got = cb.yield_targets(smooth, frames, 30.0)
    need = {k: cb.yield_pose(spec, t)['deg'] for k, t in frames}
    assert sorted(got) == list(range(24)) and all(got[k] >= need[k] - 1e-6 for k in got)
    # the thigh comes on frame 12 only: the track leaves the turn's angle 6 frames ahead and peaks at the rule's angle
    assert got[5] == got[19] == 12.0 and got[6] > 12.0 and got[12] == pytest.approx(need[12], abs=1e-3)
    with pytest.raises(ValueError, match='every frame'):
        cb.yield_targets(smooth, frames[:4] + frames[5:], 30.0)
    with pytest.raises(ValueError, match='lacks a bone'):
        cb.yield_targets(smooth, [(0, {'belt': PELVIS})], 30.0)


def test_the_facet_margin_grows_with_a_points_spacing_and_the_bodies_curvature():
    # a triangle's centre against a sphere its corners touch: exactly the loss the bound gives
    tri = [[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [1.0, math.sqrt(3.0), 0.0]]
    centre = [1.0, math.sqrt(3.0) / 3.0, 0.0]
    r = 5.0
    c = [1.0, math.sqrt(3.0) / 3.0, -math.sqrt(r * r - 4.0 / 3.0)]                    # every corner on the sphere
    assert all(math.dist(v, c) == pytest.approx(r) for v in tri)
    assert r - math.dist(centre, c) == pytest.approx(cb.facet_loss(2.0, r))
    grid = [[float(x), 0.0, float(z)] for x in range(3) for z in range(3)]           # 1 cm apart: faces of 2 cm edges
    assert cb.facet_margins(grid, 5.0) == [pytest.approx(cb.facet_loss(2.0, 5.0))] * 9
    assert cb.facet_loss(2.0, 50.0) < cb.facet_loss(2.0, 5.0) < cb.facet_loss(4.0, 5.0)   # flatter less, sparser more
    lone = grid + [[10.0, 0.0, 0.0]]                                                  # a point 8 cm from the rest
    assert cb.facet_margins(lone, 5.0)[-1] == cb.facet_loss(16.0, 5.0) == 5.0         # held by the whole radius
    assert cb.facet_margins(lone, 5.0)[:9] == cb.facet_margins(grid, 5.0)            # the others keep their own
    assert cb.facet_margins(grid + [list(grid[0])], 5.0)[-1] == cb.facet_margins(grid, 5.0)[0]     # seam copies
    assert cb.facet_margins(grid[:1], 5.0) == [0.0]


def test_the_profiles_plate_yield_is_checked(monkeypatch):
    rec, prof, _spec = _yielding(monkeypatch)
    assert cb.plate_yield({}) is None and cb.plate_yield(prof) is prof['secondary']['plate_yield']
    entry = prof['secondary']['plate_yield']
    for bad in ({'secondary': {'plate_yield': entry}},                                      # no plate turn to yield from
                dict(prof, secondary=dict(prof['secondary'], plate_yield=dict(entry, clear_cm=3.0))),
                dict(prof, secondary=dict(prof['secondary'], plate_yield=dict(entry, max_deg=12.0))),
                dict(prof, secondary=dict(prof['secondary'], plate_yield=dict(entry, max_deg=cb.YIELD_LIMIT_DEG + 1))),
                dict(prof, secondary=dict(prof['secondary'], plate_yield=dict(entry, step_deg=True))),
                dict(prof, secondary=dict(prof['secondary'], plate_yield=dict(entry, step_deg=0.01)))):  # too many
        with pytest.raises(ValueError):
            cb.plate_yield(bad)
    assert cb.yield_spec(rec, {'secondary': {}}) is None
    # an entry handed to yield_spec directly (the CLI's ladder) is checked the same way
    turn = prof['secondary']['plate_turn']
    for n, most in ((2.0, float('inf')), (2.0, float('nan')), (-1.0, 40.0), (0.0, 40.0), (float('inf'), 40.0),
                    (2.0, 12.0), (2.0, 5.0)):
        with pytest.raises(ValueError):
            cb.check_yield(cb.yield_entry(n, 1.0, most=most), turn)
        with pytest.raises(ValueError):
            cb.yield_spec(rec, prof, cb.yield_entry(n, 1.0, most=most))
    assert cb.check_yield(cb.yield_entry(1.5, 1.0, most=30.0), turn)['clear_cm'] == 1.5
    # the smoothing: optional, seconds in [0, YIELD_SMOOTH_MAX_S], carried into the spec
    smooth = cb.yield_entry(2.0, 1.0, most=30.0, smooth_s=0.133)
    assert cb.check_yield(smooth, turn)['smooth_s'] == 0.133 and 'smooth_s' not in cb.yield_entry(2.0, 1.0, most=30.0)
    assert cb.yield_spec(rec, prof, smooth)['smooth_s'] == 0.133 and cb.yield_spec(rec, prof)['smooth_s'] == 0.0
    for bad in (-0.1, cb.YIELD_SMOOTH_MAX_S + 0.01, float('nan'), True, '0.1'):
        with pytest.raises(ValueError, match='smooth_s'):
            cb.check_yield(dict(smooth, smooth_s=bad), turn)


def test_a_body_without_a_fitted_shape_cannot_be_yielded_to():
    # a profile without a fit: the thigh bodies are aim shares, which the plate cannot place
    with pytest.raises(ValueError, match='aim share'):
        cb.yield_bodies({'rig': 'R', 'roles': {'thigh_l': 'thigh_l', 'calf_l': 'calf_l', 'pelvis': 'pelvis'},
                         'scale': {'height_cm': 180.0}})


def test_the_report_reads_each_frame_at_the_angle_it_was_drawn_at():
    rec = _record()
    samples = [_sample(k, 30.0) for k in range(2)]
    fixed = cb.report(samples, rec, angles={'Flap/0': 12.0})['Flap'][0]
    rule = {'pieces': ['Flap/0'], 'k': {0: 12.0, 1: 40.0}}
    given = cb.report(samples, rec, angles={'Flap/0': 12.0}, frame_angles=rule)['Flap'][0]
    assert fixed['angle_range_deg'] == [12.0, 12.0] and given['angle_range_deg'] == [12.0, 40.0]
    # the driver's own record on a sample is read the same way, and the authored belt (0 deg) is never re-angled
    drawn = [dict(s, plate_yield={'deg': d, 'pieces': ['Flap/0']}) for s, d in zip(samples, (12.0, 40.0))]
    rec_read = cb.report(drawn, rec, angles={'Flap/0': 12.0})['Flap'][0]
    assert rec_read['angle_range_deg'] == [12.0, 40.0]
    assert rec_read['hidden'] == given['hidden'] and rec_read['authored'] == fixed['authored']
    # {} reads the render's one angle over a yield render; a record or a rule for another piece is not this one's
    assert cb.report(drawn, rec, angles={'Flap/0': 12.0}, frame_angles={})['Flap'][0] == fixed
    other = [dict(s, plate_yield={'deg': 40.0, 'pieces': ['Other/1']}) for s in samples]
    assert cb.report(other, rec, angles={'Flap/0': 12.0})['Flap'][0] == fixed
    assert cb.report(samples, rec, angles={'Flap/0': 12.0},
                     frame_angles={'pieces': ['Other/1'], 'k': {1: 40.0}})['Flap'][0] == fixed
    at40 = cb.report(samples[1:], rec, angles={'Flap/0': 40.0})['Flap'][0]
    assert cb.report(samples[1:], rec, angles={'Flap/0': 12.0}, frame_angles=rule)['Flap'][0]['hidden'] == \
        at40['hidden']


def test_a_notch_in_the_top_rows_has_no_cloth_to_meet_the_edge():
    # two middle columns' top three rows (drops 0, 5, 10) removed: a notch 15 cm wide where the median gap is 5
    pts, _md = _garment()
    rl = {i: p[0] for i, p in enumerate(pts)}
    keep = [i for i, p in enumerate(pts) if not (p[0] in (0.0, 5.0) and 100.0 - p[2] <= 10.0)]
    rws = [[i for i in keep if pts[i][2] == z] for z in (100.0, 95.0, 90.0, 80.0, 70.0)]
    hole = cb.hole_cm(rws, rl)
    assert hole == pytest.approx(10.0)
    local = {i: [p[0], p[1] - 20.0, p[2] - 100.0] for i, p in enumerate(pts)}
    assert cb.column_out(rws, rl, local, 2.5, -8.0, hole) is None              # in the notch: nothing there
    assert cb.column_out(rws, rl, local, 2.5, -15.0, hole) is None             # the column there starts at -20
    assert cb.column_out(rws, rl, local, 2.5, -25.0, hole) == pytest.approx(0.0)
    assert cb.column_out(rws, rl, local, -7.5, -8.0, hole) == pytest.approx(0.0)
    assert cb.column_out(rws, rl, local, -5.0, -8.0, hole) == pytest.approx(0.0)  # the notch's own edge particle
    # the surface has no samples in the notch above -20
    surf = cb.surface(rws, rl, local, -30.0, 5.0, hole)
    assert not any(0.5 < p[0] < 4.5 and p[2] > -19.0 for p in surf)


def test_a_folded_column_is_read_at_every_crossing():
    pts, md = _garment()
    rl = {i: p[0] for i, p in enumerate(pts)}
    rws = [[i for i in range(len(pts)) if pts[i][2] == z] for z in (100.0, 95.0, 90.0, 80.0, 70.0)]
    # rows (lat, out, up): down to -10 at out 0, back up to -5 at out 6, down again past -8 at out 2
    local = {}
    for i, p in enumerate(pts):
        row = [r for r, ids in enumerate(rws) if i in ids][0]
        local[i] = [p[0], [0.0, 0.0, 0.0, 6.0, 2.0][row], [0.0, -5.0, -10.0, -5.0, -20.0][row]]
    got = cb.crossings(rws, rl, local, 0.0, -8.0)
    assert [round(o, 3) for _x, o in got] == [0.0, 2.4, 5.2]


def test_the_editor_script_compiles_without_a_nested_scope():
    # the editor may run a script with separate globals and locals: no comprehension, lambda or def may read its names
    src = cb.EDITOR % {'mesh': '/Game/X.X', 'bones': ['pelvis'], 'ths': list(cb.THRESHOLDS),
                       'boxes': [[0.0, 0.0, 0.0, 1.0, 1.0, 1.0]]}
    compile(src, 'editor', 'exec')
    assert not re.search(r'[\[{(][^\]})]* for ', src)
    assert 'lambda' not in src and 'def ' not in src


def test_the_editor_box_holds_every_corner_of_the_panel_box():
    fr = {'origin': [0.0, 20.0, 100.0], 'out': [0.0, 1.0, 0.0], 'lat': [-1.0, 0.0, 0.0], 'up': [0.0, 0.0, 1.0]}
    bx = [(-5.0, 5.0), (-2.0, 3.0), (-10.0, 4.0)]
    assert cb.aabb([(fr, bx)]) == [-5.0, 18.0, 90.0, 5.0, 23.0, 104.0]


def test_a_render_already_made_is_measured_with_the_flare_it_was_rendered_with(tmp_path, monkeypatch):
    rec = _record()
    monkeypatch.setattr(cb, 'load', lambda rig: rec)
    d = tmp_path / 'walk_review'
    d.mkdir()
    ss = [dict(_sample(k, 16.0), dt=1.0 / 30.0, curves={}) for k in range(3)]
    run = {'cloth': {'Flap': {'offsets': {'angles': {'Flap/0': 16.0}}}}}
    (d / 'samples.json').write_text(json.dumps({'Flap': ss, '_run': run}))
    lines = cb.measure('Rig', 'Flap', [str(d)])
    # the belt as rendered, then as authored (the before)
    assert len(lines) == 2 and lines[0].startswith('walk_review: Flap belt vs cloth Flap panel 0, plate at 16.0 to 16.0')
    assert 'through the belt anywhere on 0 frames' in lines[0]
    assert 'as authored (0 deg)' in lines[1] and 'through the belt anywhere on 3 frames' in lines[1]
    monkeypatch.setattr(cb, 'load', lambda rig: None)
    with pytest.raises(SystemExit):
        cb.measure('Rig', 'Flap', [str(d)])


# ---- the plate turn ---------------------------------------------------------------------------------------------------

def _turned_rest(pan, deg):
    piv, span = cb.hinge(pan), cb.bend_span(pan)
    rest = {int(k): (pan['rest_lat'][k], pan['rest_out'][k], pan['rest_up'][k]) for k in pan['rest_lat']}
    return rest, {i: cb.turned(c, deg, piv, span)[0] for i, c in rest.items()}


def test_the_bend_span_is_the_plates_depth_below_the_attach_line():
    pan = _record()['assets']['Flap'][0]
    assert cb.hinge(pan) == (pytest.approx(2.0), pytest.approx(6.0))        # the plate's back face, its top
    assert cb.bend_span(pan) == pytest.approx(8.0)                          # its edge 8 cm below the attach line
    assert cb.bend_span(dict(pan, belt=[])) is None


@pytest.mark.parametrize('deg', [10.0, 25.0])
def test_the_bend_keeps_lateral_edges_and_column_arc_lengths(deg):
    pan = _record()['assets']['Flap'][0]
    rest, new = _turned_rest(pan, deg)
    by_up = {}
    for i, c in rest.items():
        by_up.setdefault(round(c[2], 3), []).append(i)
    for ids in by_up.values():                                              # a row: its lateral edges exact
        for a, b in zip(ids, ids[1:]):
            assert math.dist(new[a], new[b]) == pytest.approx(math.dist(rest[a], rest[b]), abs=1e-9)
    # the column's arc length, walked finely from above the attach line to below the span, is its rest length
    piv, span = cb.hinge(pan), cb.bend_span(pan)
    ss = [-3.0 + 0.01 * k for k in range(3601)]
    pts = [cb.column_point(s, deg, piv, span)[:2] for s in ss]
    arc = sum(math.dist(p, q) for p, q in zip(pts, pts[1:]))
    assert arc == pytest.approx(ss[-1] - ss[0], rel=1e-5)
    # down a column every chord is at most its rest length (the chord of its arc), never stretched
    for x in {c[0] for c in rest.values()}:
        col = sorted((i for i, c in rest.items() if c[0] == x), key=lambda i: -rest[i][2])
        for a, b in zip(col, col[1:]):
            assert math.dist(new[a], new[b]) <= math.dist(rest[a], rest[b]) + 1e-6
            assert math.dist(new[a], new[b]) >= 0.98 * math.dist(rest[a], rest[b])


def test_above_the_attach_line_the_bend_is_the_plates_own_rigid_turn_and_below_the_span_it_hangs_straight():
    pan = _record()['assets']['Flap'][0]
    piv, span = cb.hinge(pan), cb.bend_span(pan)
    for c in ([3.0, 0.0, 0.0], [-4.0, 0.0, 3.5], [1.0, -1.5, 2.0], [0.0, 1.0, 5.9]):
        got, phi = cb.turned(c, 18.0, piv, span)
        assert got == pytest.approx(cb.flared(c, 18.0, piv), abs=1e-9) and phi == pytest.approx(math.radians(18.0))
    lo = [cb.column_point(s, 18.0, piv, span) for s in (span + 1.0, span + 10.0)]
    assert lo[0][0] == pytest.approx(lo[1][0], abs=1e-9) and lo[0][2] == 0.0          # vertical again, carried out
    assert lo[0][1] - lo[1][1] == pytest.approx(9.0)
    assert cb.turned([0.0, 0.0, -20.0], 0.0, piv, span)[0] == pytest.approx([0.0, 0.0, -20.0])


def _skin(p, m):
    """A point through a rigid bone matrix m = (3x3 rotation rows, translation)."""
    r, t = m
    return [sum(r[i][k] * p[k] for k in range(3)) + t[i] for i in range(3)]


def test_the_offsets_drive_each_particle_as_if_its_rest_position_had_moved():
    rec = _record()
    pan = rec['assets']['Flap'][0]
    entry = cb.turn_entry(rec, 18.0)
    (asset, a), = entry['assets'].items()
    assert asset == 'Flap' and len(a['particles']) == len(a['offsets']) == len(a['rotations']) == len(pan['rest_lat'])
    pts, _md = _garment()
    fr = pan['frame']
    rest, new = _turned_rest(pan, 18.0)
    for i, d, rv in zip(a['particles'], a['offsets'], a['rotations']):
        # the component-space offset is the turned point less the rest one
        moved = cb._add(fr['origin'], cb._add(cb._scale(fr['lat'], new[i][0]), cb._add(
            cb._scale(fr['out'], new[i][1]), cb._scale(fr['up'], new[i][2]))))
        assert cb._add(pts[i], d) == pytest.approx(moved, abs=1e-4)
        # its normal's turn is about -lat by the column's own turn
        phi = cb.turned(rest[i], 18.0, cb.hinge(pan), cb.bend_span(pan))[1]
        assert rv == pytest.approx(cb._scale(fr['lat'], -phi), abs=1e-6)
    # the callback's sum_k w_k M_k d, for a particle on one rigid bone: skin(p) + R d == skin(p + d), and in the
    # rigid part (the top row, at the attach line) that is the plate's own turn about the bone-carried hinge
    c, s = math.cos(0.7), math.sin(0.7)
    m = ([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], [3.0, -2.0, 5.0])
    piv = cb.hinge(pan)
    for i, d in zip(a['particles'], a['offsets']):
        r_d = [sum(m[0][j][k] * d[k] for k in range(3)) for j in range(3)]
        assert cb._add(_skin(pts[i], m), r_d) == pytest.approx(_skin(cb._add(pts[i], d), m), abs=1e-6)
        if rest[i][2] == 0.0:
            plate = cb.flared(list(rest[i]), 18.0, piv)
            local = cb._add(fr['origin'], cb._add(cb._scale(fr['lat'], plate[0]), cb._add(
                cb._scale(fr['out'], plate[1]), cb._scale(fr['up'], plate[2]))))
            assert _skin(cb._add(pts[i], d), m) == pytest.approx(_skin(local, m), abs=1e-4)


def test_the_turn_entry_carries_the_flare_at_the_same_angle_and_reports_its_lengths():
    rec = _record()
    entry = cb.turn_entry(rec, 18.0)
    assert entry['flare']['angles'] == {'Flap/0': 18.0}
    assert entry['flare']['offsets'] == [o for _p, o in cb.flare_offsets(rec, {'Flap/0': 18.0})]
    assert entry['tip_cm'] == pytest.approx(cb.tip_cm(rec, 'Flap/0', 18.0), abs=0.01)
    piece = entry['pieces']['Flap/0']
    assert piece['span_cm'] == pytest.approx(8.0) and piece['moved'] == len(rec['assets']['Flap'][0]['rest_lat']) and piece['max_offset_cm'] > 0
    t = piece['table']
    assert t['by'].startswith('pairs within') and t['compressed'] <= 0.0 and t['stretched'] <= 1e-6
    assert t['tether_grows_cm'] <= 1e-6 and t['hem_move_cm'][0] > 0
    with pytest.raises(ValueError):
        cb.turn_entry(rec, cb.TURN_MAX_DEG + 1.0)
    assert cb.turn_entry(rec, 40.0, bound=cb.TURN_OVERRIDE_MAX_DEG)['theta_deg'] == 40.0
    assert cb.turn_entry(rec, 0.0)['assets'] == {}
    with pytest.raises(ValueError):
        cb.turn_entry(rec, 10.0, keys=['Flap/7'])


def test_the_triangles_give_the_piece_its_edges():
    pts, md = _garment()
    tris = [0, 1, 5, 1, 6, 5, 0, 1, 99]                                   # the last has a corner off the piece
    rec = cb.build_record([{'name': 'Flap', 'xyz': [c for p in pts for c in p], 'max_distance': md,
                            'thickness_cm': 1.0, 'indices': tris}], {'belt': [_plate()] * len(cb.THRESHOLDS)},
                          {'pelvis': PELVIS, 'belt': PELVIS}, PROFILE)
    pan = rec['assets']['Flap'][0]
    assert pan['edges'] == [[0, 1], [0, 5], [1, 5], [1, 6], [5, 6]]
    assert cb.turn_table(pan, 18.0)['by'] == 'triangles' and cb.turn_table(pan, 18.0)['edges'] == 5
    assert 'edges' not in _record()['assets']['Flap'][0]


def test_the_profiles_plate_turn_is_checked_and_its_spec_is_what_the_drive_sends():
    assert cb.plate_turn({}) is None
    entry = cb.turn_entry(_record(), 12.0)
    assert cb.plate_turn({'secondary': {'plate_turn': entry}}) is entry
    for bad in (dict(entry, theta_deg=cb.TURN_MAX_DEG + 1), dict(entry, theta_deg=True),
                dict(entry, assets={'Flap': dict(entry['assets']['Flap'], particles=[0, 0])}),
                dict(entry, flare=dict(entry['flare'], offsets=[]))):
        with pytest.raises(ValueError):
            cb.plate_turn({'secondary': {'plate_turn': bad}})
    spec = cb.turn_spec(entry, 'profile')
    assert spec['theta_deg'] == 12.0 and spec['source'] == 'profile' and spec['assets'] == entry['assets']
    assert spec['pieces']['Flap/0']['span_cm'] == pytest.approx(8.0) and cb.turn_spec(None, 'x') is None
    lines = cb.turn_lines('Rig', entry)
    assert lines[0].startswith('CLOTH_BELT turn Rig plate  12.0 deg, garment  12.0 deg (vertical bend): the plate tip')
    assert 'bend span 8.0' in lines[1]
    # the plate alone and the garment alone are each a plate turn; neither at 0 is none
    alone = cb.turn_entry(_record(), 12.0, cloth_deg=0.0)
    assert alone['assets'] == {} and cb.turn_spec(alone, 'profile') is None and cb.turn_flare(alone)['positions']
    assert cb.plate_turn({'secondary': {'plate_turn': alone}}) is alone
    cloth_only = cb.turn_entry(_record(), 0.0, cloth_deg=12.0)
    assert cb.turn_flare(cloth_only) is None and cb.plate_turn({'secondary': {'plate_turn': cloth_only}}) is cloth_only
    with pytest.raises(ValueError):
        cb.plate_turn({'secondary': {'plate_turn': cb.turn_entry(_record(), 0.0, cloth_deg=0.0)}})
    with pytest.raises(ValueError):
        cb.turn_entry(_record(), 12.0, bend='S')


@pytest.mark.parametrize('deg', [10.0, 25.0])
def test_the_plane_bend_comes_back_onto_the_authored_plane_keeping_arc_length(deg):
    pan = _record()['assets']['Flap'][0]
    piv, span = cb.hinge(pan), cb.bend_span(pan)
    beta = cb.return_beta(deg, piv, span)
    assert beta > 0 and cb.return_beta(0.0, piv, span) == 0.0
    end = cb.column_point(span, deg, piv, span, beta=beta)
    assert end[0] == pytest.approx(0.0, abs=1e-6) and end[2] == 0.0         # on its plane, hanging straight
    below = cb.column_point(span + 7.0, deg, piv, span, beta=beta)
    assert below[0] == pytest.approx(0.0, abs=1e-6)
    ss = [-3.0 + 0.01 * k for k in range(int((span + 6.0) / 0.01) + 1)]
    pts = [cb.column_point(s, deg, piv, span, beta=beta)[:2] for s in ss]
    assert sum(math.dist(p, q) for p, q in zip(pts, pts[1:])) == pytest.approx(ss[-1] - ss[0], rel=1e-5)
    entry = cb.turn_entry(_record(), deg, bend='plane')
    t = entry['pieces']['Flap/0']['table']
    assert t['hem_move_cm'][0] == pytest.approx(0.0, abs=1e-3) and t['turn_deg'][1] < 0.0 < t['turn_deg'][0]
    assert t['stretched'] <= 1e-6 and entry['pieces']['Flap/0']['beta_deg'] > 0


def test_the_plate_is_hidden_where_cloth_lies_further_out_than_its_front():
    # a plate face 2 cm out between up -8 and 0, its back face at 1 cm; cloth samples in front at one cell only
    plate = [[float(x) + 0.5, o, float(z) + 0.5] for x in range(-3, 3) for z in range(-8, 0) for o in (1.0, 2.0)]
    cells = cb.front_cells(plate)
    assert len(cells) == 48 and all(c[1] == 2.0 for c in cells.values())
    assert cb.hidden(cells, cb.grid([[0.5, 1.5, -3.5]])) == 0                 # cloth behind the front: unseen
    assert cb.hidden(cells, cb.grid([[0.5, 2.5, -3.5]])) == 9                 # in front: the cells within 1 cm
    assert cb.hidden(cells, cb.grid([[10.0, 9.0, -3.5]])) == 0                # beside it, not in front of it


def test_the_report_reads_the_plate_hidden_behind_the_cloth():
    rec = _record()
    swung = cb.report([_sample(k, 30.0) for k in range(2)], rec)['Flap'][0]['hidden']
    hung = cb.report([_sample(k, 0.0) for k in range(2)], rec)['Flap'][0]['hidden']
    assert hung['frames'] == 0 and hung['lower_cm2']['max'] == 0
    assert swung['frames'] == 2 and swung['lower_cm2']['mean'] > 0 and 0 < swung['lower_share']['mean'] <= 1.0
    assert 'hides the plate\'s lower half' in cb.format_report('Flap', cb.report([_sample(0, 30.0)], rec))[0]
