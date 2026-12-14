"""cloth_falloff: the anim drive hold that falls off from the attachment (pure parts; no editor)."""
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cloth_falloff as cf  # noqa: E402


def _strip(n=21, length=100.0):
    """A vertical strip: particle 0 at the top held, the rest free going down."""
    pts = [[0.0, 0.0, -length * i / (n - 1)] for i in range(n)]
    md = [0.0] + [50.0] * (n - 1)
    return pts, md


def test_the_fit_and_its_inverse_match_the_solver_curve():
    # PBDStiffness.h 115-122: (1000^v - 1) / 999, 0 -> 0 and 1 -> 1, steep
    assert cf.fit(0.0) == 0.0 and abs(cf.fit(1.0) - 1.0) < 1e-12
    assert 0.03 < cf.fit(0.5) < 0.032
    for v in (0.0, 0.1, 0.37, 0.8, 1.0):
        assert abs(cf.inv_fit(cf.fit(v)) - v) < 1e-9


def test_the_hold_is_full_at_the_attachment_smooth_and_zero_from_end_on():
    assert cf.hold(0.0, 0.4) == 1.0 and cf.hold(0.4, 0.4) == 0.0 and cf.hold(0.9, 0.4) == 0.0
    hs = [cf.hold(i / 100.0, 0.4) for i in range(41)]
    assert all(a >= b for a, b in zip(hs, hs[1:]))
    # zero slope at both ends (smoothstep): the first and last steps are tiny against the middle one
    assert hs[0] - hs[1] < 0.01 and hs[39] - hs[40] < 0.01 and hs[19] - hs[20] > 0.03


def _solver_level(w):
    # PBDWeightMap.h 177-181: clamp to 0..1, index = (uint8)(w * 15) (single-particle valence)
    return int(min(1.0, max(0.0, w)) * 15)


def test_the_painted_pull_falls_as_the_hold_not_as_the_raw_weight():
    # what the solver applies is fit(high * level / 15) at the level it indexes: at or above fit(high) * hold, and
    # within one level of it
    high, end = 0.6, 0.5
    for i in range(51):
        s = i / 50.0
        w = cf.weight(s, end, high)
        assert 0.0 <= w <= 1.0
        lvl = _solver_level(w)
        want = cf.fit(high) * cf.hold(s, end)
        got = cf.fit(high * lvl / 15.0)
        assert got >= want - 1e-12                                     # never weaker than asked
        assert lvl == 0 or cf.fit(high * (lvl - 1) / 15.0) < want      # and the least such level
    # past the end exactly 0 (a free particle is not driven at all)
    assert cf.weight(0.5, end, high) == 0.0 and cf.weight(0.9, end, high) == 0.0
    # raw smoothstep weights would have put most of the pull at the very top: the inverse spreads it out
    assert cf.weight(0.25, end, high) > 1.0 - cf.smoothstep(0.25 / end)


def test_each_painted_weight_lands_on_its_own_level_in_the_solver():
    for lvl in range(16):
        assert _solver_level(cf.painted(lvl)) == lvl
        if 0 < lvl < 15:                              # a float a hair under still lands on its level
            assert _solver_level(cf.painted(lvl) - 1e-6) == lvl
    assert cf.painted(0) == 0.0 and cf.painted(15) == 1.0


def test_the_effective_table_is_the_solvers_mapping():
    t = cf.table(0.6, 4, 8)
    assert len(t) == 16 and t[0][2] == 0.0 and abs(t[15][1] - 0.6) < 1e-12
    # exponent = (1/120 s) * 120 / 8 iterations = 1/8: eight iterations compound to the per-substep fit
    lvl, v, f, per_it = t[15]
    assert abs(1.0 - (1.0 - per_it) ** 8 - f) < 1e-9
    assert cf.table(1.0, 4, 8)[15][3] == 1.0


def test_distances_run_from_the_held_particles_per_piece():
    pts, md = _strip()
    s = cf.distances(pts, md, [list(range(len(pts)))])
    assert s[0] == 0.0 and abs(s[-1] - 1.0) < 1e-12 and abs(s[10] - 0.5) < 1e-12
    # two pieces, each normalised on its own
    pts2 = pts + [[50.0, 0.0, -z * 0.5] for z in range(5)]
    md2 = md + [0.0, 50.0, 50.0, 50.0, 50.0]
    s2 = cf.distances(pts2, md2, [list(range(21)), list(range(21, 26))])
    assert abs(s2[25] - 1.0) < 1e-12 and s2[21] == 0.0
    # a piece with nothing held takes its top tenth
    s3 = cf.distances(pts, [50.0] * len(pts), [list(range(len(pts)))])
    assert s3[0] == 0.0 and abs(s3[-1] - 1.0) < 1e-12


def _rows_strap(rows=20, across=4, spacing=5.0, width=1.0):
    """A strap whose rows are farther apart (spacing) than its vertices across (width): a nearest-neighbour split
    cuts it into its rows. The top row held."""
    pts, md = [], []
    for r in range(rows):
        for a in range(across):
            pts.append([a * width, 0.0, -r * spacing])
            md.append(0.0 if r == 0 else 50.0)
    return pts, md


def test_a_row_cut_off_by_the_split_is_measured_from_the_held_particles_not_its_own_top():
    import cloth_attach
    pts, md = _rows_strap()
    pieces = cloth_attach.panels(pts)
    assert len(pieces) == 20                      # the split cuts every row off (what painted round 15's straps)
    s = cf.distances(pts, md, pieces)
    assert s[0] == 0.0 and abs(s[-1] - 1.0) < 1e-9
    assert all(s[i] > s[i - 4] for i in range(8, len(pts), 4))   # grows down the strap, row after row
    w = cf.weights(pts, md, pieces, 0.25, 0.45)
    lowest_driven = max(i // 4 for i in range(len(pts)) if md[i] > 0 and w[i] > 0)
    assert lowest_driven <= 0.25 * 19 + 1          # the drive ends at the quarter, not in every row
    assert cf.reach(pts, md, w) <= 0.25 + cf.REACH_TOL
    # a piece with nothing held when the asset holds nothing at all still takes its own top tenth
    s2 = cf.distances(pts, [50.0] * len(pts), pieces)
    assert s2[0] == 0.0


def test_the_old_per_row_rule_would_paint_past_end_and_the_check_refuses_it():
    pts, md = _rows_strap()
    rows = [list(range(r * 4, r * 4 + 4)) for r in range(20)]
    # the round-15 paint: every row its own attachment at its top (here: its own first particle)
    w = [1.0 if md[i] < 0.1 else (cf.weight(0.0, 0.25, 0.45) if i % 4 == 0 else 0.0) for i in range(len(pts))]
    assert cf.reach(pts, md, w) == 1.0
    garment = {'assets': [{'name': 'S', 'xyz': [c for p in pts for c in p], 'max_distance': md}]}
    with pytest.raises(SystemExit, match='past its end'):
        cf.reach_lines('Grux', garment, {'S': {'end': 0.25, 'stiffness': 0.45, 'damping': 0.0}},
                       {'S': {'AnimDriveStiffness': w}})
    good = cf.paint_plan(garment, {'S': {'end': 0.25, 'stiffness': 0.45, 'damping': 0.0}}, whole={'S'})
    lines = cf.reach_lines('Grux', garment, {'S': {'end': 0.25, 'stiffness': 0.45, 'damping': 0.0}}, good)
    assert len(lines) == 1 and 'end 0.25' in lines[0]


def test_a_piece_with_its_own_held_particles_keeps_its_own_measure_beside_a_cut_off_one():
    pts, md = _strip(n=3, length=10.0)                 # held top, free at 5 and 10 cm below
    s_alone = cf.distances(pts, md, [[0, 1, 2]])
    far = pts + [[0.0, 0.0, -60.0]]                    # a piece cut off far below, nothing held in it
    s = cf.distances(far, md + [50.0], [[0, 1, 2], [3]])
    assert s[:3] == s_alone and s[3] == 1.0


def test_the_digest_carries_the_paint_rule():
    # a map painted by the round-15 rule (same spec) is not accepted as painted by this one: paint again
    assets = {'A': {'end': 0.25, 'stiffness': 0.45, 'damping': 0.0}}
    import hashlib
    import json
    old = hashlib.sha256(json.dumps(assets, sort_keys=True).encode('utf-8')).hexdigest()[:16]
    assert cf.digest(assets) != old
    with pytest.raises(ValueError, match='not the ones painted'):
        cf.runtime({'assets': assets, 'painted': {'digest': old}})


def test_the_strap_assets_are_painted_as_one_piece():
    pts, md = _rows_strap()
    garment = {'assets': [{'name': 'S', 'xyz': [c for p in pts for c in p], 'max_distance': md}]}
    spec = {'S': {'end': 0.5, 'stiffness': 0.45, 'damping': 0.0}}
    whole = cf.paint_plan(garment, spec, whole={'S'})['S']['AnimDriveStiffness']
    assert whole == cf.weights(pts, md, [list(range(len(pts)))], 0.5, 0.45)
    assert cf.reach(pts, md, whole) <= 0.5 + cf.REACH_TOL


def test_reach_is_none_without_held_or_painted_free_particles():
    pts, md = _strip()
    assert cf.reach(pts, [50.0] * len(pts), [1.0] * len(pts)) is None
    assert cf.reach(pts, md, [1.0] + [0.0] * (len(pts) - 1)) is None


def test_weights_hold_kinematic_particles_at_one_and_free_the_end():
    pts, md = _strip()
    w = cf.weights(pts, md, [list(range(len(pts)))], 0.5, 0.5)
    assert w[0] == 1.0 and w[-1] == 0.0
    assert all(a >= b for a, b in zip(w[1:], w[2:]))


def test_the_spec_is_checked():
    good = {'assets': {'A': {'end': 0.4, 'stiffness': 0.3, 'damping': 0.5}}}
    assert cf.check_spec(good) == {'A': {'end': 0.4, 'stiffness': 0.3, 'damping': 0.5}}
    assert cf.check_spec(None) == {} and cf.check_spec({}) == {}
    for bad in ({'assets': {'A': {'end': 0.0, 'stiffness': 0.3, 'damping': 0.5}}},
                {'assets': {'A': {'end': 0.4, 'stiffness': 1.3, 'damping': 0.5}}},
                {'assets': {'A': {'end': 0.4, 'stiffness': 0.3}}},
                {'assets': {'A': {'end': 0.4, 'stiffness': True, 'damping': 0.5}}},
                {'asset': {}}, []):
        with pytest.raises(ValueError):
            cf.check_spec(bad)


def test_the_runtime_ranges_need_the_spec_that_was_painted():
    assets = {'A': {'end': 0.4, 'stiffness': 0.3, 'damping': 0.5}}
    assert cf.runtime(None) is None and cf.runtime({'assets': {}}) is None
    with pytest.raises(ValueError, match='not the ones painted'):
        cf.runtime({'assets': assets})
    with pytest.raises(ValueError, match='not the ones painted'):
        cf.runtime({'assets': assets, 'painted': {'digest': cf.digest({'A': dict(assets['A'], end=0.5)})}})
    got = cf.runtime({'assets': assets, 'painted': {'digest': cf.digest(assets)}})
    assert got == {'A': {'anim_drive_stiffness': [0.0, 0.3], 'anim_drive_damping': [0.0, 0.5]}}


def test_a_plain_paint_paints_the_recorded_falloff_and_a_given_one_wins():
    import json
    assets = {'A': {'end': 0.25, 'stiffness': 0.45, 'damping': 0.0}}
    prof = {'secondary': {'cloth_falloff': {'assets': assets}}}
    assert json.loads(cf.paint_text(['--paint'], prof)) == {'assets': assets}
    assert json.loads(cf.paint_text(['--paint', '--x'], prof)) == {'assets': assets}
    assert cf.paint_text(['--paint', '{}'], prof) == '{}'
    with pytest.raises(SystemExit, match='records none'):
        cf.paint_text(['--paint'], {'secondary': {}})


def test_only_a_falloff_recorded_as_painted_is_painted():
    assets = {'A': {'end': 0.25, 'stiffness': 0.45, 'damping': 0.0}}
    assert cf.falloff_painted({}) is None
    assert cf.falloff_painted({'secondary': {'cloth_falloff': {'assets': assets}}}) is None        # after a rebuild
    painted = {'assets': assets, 'painted': {'mesh': '/Game/MT/G/SK', 'digest': cf.digest(assets)}}
    assert cf.falloff_painted({'secondary': {'cloth_falloff': painted}}) == '/Game/MT/G/SK'


def _maps(nonzero, values=10, particles=10):
    m = {'present': True, 'values': values, 'particles': particles, 'nonzero': nonzero, 'min': 0.0, 'max': 1.0}
    return {'anim_drive_stiffness': dict(m), 'anim_drive_damping': dict(m)}


def _state(**cloths):
    return {'k': 0, 'solver': {'cloths': [dict(c, asset=a) for a, c in cloths.items()]}}


def test_the_readback_passes_an_asked_range_over_a_painted_map():
    want = {'A': {'anim_drive_stiffness': [0.0, 0.3], 'anim_drive_damping': [0.0, 0.5]}}
    st = _state(A={'anim_drive_stiffness': [0.0, 0.3], 'anim_drive_damping': [0.0, 0.5], 'weight_maps': _maps(4)},
                B={'anim_drive_stiffness': [0.0, 1.0], 'anim_drive_damping': [0.0, 1.0], 'weight_maps': _maps(0, 0)})
    ok, lines = cf.check_lines('Grux', want, st)
    assert ok and len(lines) == 1 and 'as asked' in lines[0]


def test_the_readback_fails_a_range_not_in_force_an_unpainted_map_and_an_old_binary():
    want = {'A': {'anim_drive_stiffness': [0.0, 0.3], 'anim_drive_damping': [0.0, 0.5]}}
    ok, lines = cf.check_lines('Grux', want, _state(A={'anim_drive_stiffness': [0.0, 1.0],
                                                      'anim_drive_damping': [0.0, 0.5], 'weight_maps': _maps(4)}))
    assert not ok and 'asked' in lines[0]
    ok, lines = cf.check_lines('Grux', want, _state(A={'anim_drive_stiffness': [0.0, 0.3],
                                                      'anim_drive_damping': [0.0, 0.5], 'weight_maps': _maps(0, 0)}))
    assert not ok and 'not painted' in lines[0]
    ok, lines = cf.check_lines('Grux', want, _state(A={'anim_drive_stiffness': [0.0, 0.3],
                                                      'anim_drive_damping': [0.0, 0.5]}))
    assert not ok and 'rebuild the plugin' in lines[0]
    ok, lines = cf.check_lines('Grux', want, _state(B={}))
    assert not ok and 'not in the solver' in lines[0]
    # stiffness only: a damping range of [0, 0] needs no painted damping map
    only = {'A': {'anim_drive_stiffness': [0.0, 0.3], 'anim_drive_damping': [0.0, 0.0]}}
    maps = _maps(4)
    maps['anim_drive_damping'] = dict(maps['anim_drive_damping'], nonzero=0)
    ok, lines = cf.check_lines('Grux', only, _state(A={'anim_drive_stiffness': [0.0, 0.3],
                                                      'anim_drive_damping': [0.0, 0.0], 'weight_maps': maps}))
    assert ok, lines


def test_a_painted_map_with_nothing_asked_fails():
    # the authored [0, 1] would drive the painted particles at full
    st = _state(A={'anim_drive_stiffness': [0.0, 1.0], 'anim_drive_damping': [0.0, 1.0], 'weight_maps': _maps(4)})
    ok, lines = cf.check_lines('Grux', None, st)
    assert not ok and 'no falloff asked' in lines[0]
    # a painted map under a zero range is inert: passes
    st = _state(A={'anim_drive_stiffness': [0.0, 0.0], 'anim_drive_damping': [0.0, 0.0], 'weight_maps': _maps(4)})
    assert cf.check_lines('Grux', None, st) == (True, [])


def test_the_paint_plan_paints_the_spec_empties_only_its_own_and_leaves_the_rest(monkeypatch):
    pts, md = _strip()
    flat = [c for p in pts for c in p]
    garment = {'assets': [{'name': 'A', 'xyz': flat, 'max_distance': md},
                          {'name': 'B', 'xyz': flat, 'max_distance': md},
                          {'name': 'C', 'xyz': flat, 'max_distance': md}]}
    plan = cf.paint_plan(garment, {'A': {'end': 0.5, 'stiffness': 0.4, 'damping': 0.6}}, ours={'B'})
    assert plan['B'] == {'AnimDriveStiffness': [], 'AnimDriveDamping': []}
    assert 'C' not in plan                                   # not painted by this tool: its own maps are kept
    assert len(plan['A']['AnimDriveStiffness']) == len(pts) and plan['A']['AnimDriveStiffness'][0] == 1.0
    assert plan['A']['AnimDriveStiffness'][-1] == 0.0
    with pytest.raises(ValueError, match='not clothing assets'):
        cf.paint_plan(garment, {'D': {'end': 0.5, 'stiffness': 0.4, 'damping': 0.6}})
