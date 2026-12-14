"""strap_cloth: the probe's pure reading of a strap's geometry and of the sections it sits in."""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import strap_cloth as sc  # noqa: E402
import strap_ribbon as sr  # noqa: E402


def ribbon(length=120.0, step=5.0, width=2.0, x0=0.0, z0=0.0):
    """A hanging ribbon along -Z: rows every `step`, two vertices across X; quads split into two triangles."""
    pts, tris = [], []
    n = int(round(length / step)) + 1
    for r in range(n):
        z = z0 - r * step
        pts += [[x0, 0.0, z], [x0 + width, 0.0, z]]
    for r in range(n - 1):
        a, b, c, d = 2 * r, 2 * r + 1, 2 * r + 2, 2 * r + 3
        tris += [[a, b, c], [b, d, c]]
    return pts, tris


def test_chain_of_drops_the_index():
    assert sc.chain_of('loin_cloth_fr_l_02') == 'loin_cloth_fr_l'
    assert sc.chain_of('belt') == 'belt'


def test_wrap_spacing_is_the_chord_of_the_sagitta():
    assert math.isclose(sc.wrap_spacing_cm(14.73, 1.0), 2 * math.sqrt(2 * 14.73 - 1), rel_tol=1e-9)
    assert sc.wrap_spacing_cm(0.0) == 0.0
    assert sc.wrap_spacing_cm(10.0, 2.0) > sc.wrap_spacing_cm(10.0, 1.0)


def test_measure_reads_length_width_rows_and_spacing():
    pts, tris = ribbon()
    m = sc.measure(pts, tris)
    assert m['welded'] == 50 and m['rows'] == 25
    assert math.isclose(m['length_cm'], 120.0, abs_tol=0.01)
    assert math.isclose(m['width_cm'], 2.0, abs_tol=0.01)
    assert m['thickness_cm'] < 0.01
    assert m['spacing_max_cm'] == 5.0 and m['across'] == 2.0
    assert m['coincident_triangles'] == 0 and m['degenerate_triangles'] == 0
    assert math.isclose(m['edge_along_max_cm'], 5.0, abs_tol=0.01)


def test_measure_sees_a_double_sided_ribbon_and_a_coarse_one():
    pts, tris = ribbon()
    back = [[t[0] + len(pts), t[2] + len(pts), t[1] + len(pts)] for t in tris]   # the same faces, reversed, own verts
    m = sc.measure(pts + [list(p) for p in pts], tris + back)
    assert m['welded'] == 50 and m['coincident_triangles'] == len(tris)
    coarse = sc.measure(*ribbon(length=126.0, step=42.0))
    assert coarse['rows'] == 4 and coarse['spacing_max_cm'] == 42.0


def test_analyse_sections_splits_straps_and_finds_their_border():
    a, ta = ribbon(length=40.0, step=4.0, x0=0.0)
    b, tb = ribbon(length=40.0, step=4.0, x0=30.0)
    belt = [[-5.0, 0.0, 3.0], [40.0, 0.0, 3.0]]          # two belt vertices above, joined to each strap's top row
    pts = a + b + belt
    off = len(a)
    tris = ta + [[i + off for i in t] for t in tb]
    ib = len(a) + len(b)
    tris += [[ib, 0, 1], [ib + 1, off, off + 1]]
    share = [1.0] * (len(a) + len(b)) + [0.0, 0.0]
    top = ['loin_cloth_fr_l_01'] * len(a) + ['loin_cloth_fr_r_02'] * len(b) + ['belt', 'belt']
    got = {'ok': True, 'sections': [
        {'section': 2, 'material_slot': 'Belt', 'vertices': 900, 'triangles': 1200, 'unique_positions': 700,
         'degenerate_triangles': 0, 'cloth_asset': '', 'disabled': False, 'picked': len(a) + len(b),
         'verts': list(range(len(pts))), 'xyz': [c for p in pts for c in p], 'share': share, 'top_bone': top,
         'tris': [i for t in tris for i in t]},
        {'section': 0, 'picked': 0}]}
    straps, sections = sc.analyse_sections(got)
    assert sorted(s['chain'] for s in straps) == ['loin_cloth_fr_l', 'loin_cloth_fr_r']
    for s in straps:
        assert s['section'] == 2 and s['rows'] == 11 and s['border'] == 2 and s['border_below_top_cm'] == 0.0
    assert [s['section'] for s in sections] == [2]
    lines = sc.verdict(straps, sections, [{'name': 'Grux_APEX', 'particles': 150, 'on_bones': 0}], 14.73)
    assert all(ok for ok, _l in lines), lines


def _section(pts, tris, share, top):
    return {'section': 3, 'material_slot': 'Belt', 'vertices': 99, 'triangles': 99, 'unique_positions': 99,
            'degenerate_triangles': 0, 'cloth_asset': '', 'disabled': False, 'picked': sum(x >= 0.5 for x in share),
            'verts': list(range(len(pts))), 'xyz': [c for p in pts for c in p], 'share': share, 'top_bone': top,
            'tris': [i for t in tris for i in t]}


def test_a_seam_split_ribbon_is_one_strap_and_an_unattached_one_fails():
    pts, tris = ribbon(length=20.0, step=4.0)
    split, split_tris = [], []
    for t in tris:                                   # every triangle on its own coincident copies (a UV seam everywhere)
        split_tris.append([len(split) + k for k in range(3)])
        split += [list(pts[i]) for i in t]
    got = {'ok': True, 'sections': [_section(split, split_tris, [1.0] * len(split),
                                             ['loin_cloth_bk_r_01'] * len(split))]}
    straps, sections = sc.analyse_sections(got)
    assert len(straps) == 1 and straps[0]['welded'] == 12 and straps[0]['border'] == 0
    lines = sc.verdict(straps, sections, [], 14.73)
    assert [ok for ok, line in lines if 'join the rest' in line] == [False]


def test_measure_counts_a_degenerate_triangle_the_factory_would_refuse():
    pts = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0], [0.0, 0.0, -1.0]]
    m = sc.measure(pts, [[0, 1, 2], [0, 1, 3]])            # the first is colinear: zero area
    assert m['degenerate_triangles'] == 1


def test_verdict_fails_a_coarse_strap_a_bound_section_and_a_covering_asset():
    straps = [dict(sc.measure(*ribbon(length=126.0, step=42.0)), chain='loin_cloth_bk_l', section=4)]
    sections = [{'section': 4, 'material_slot': 'Cloth', 'cloth_asset': 'Grux_APEX', 'disabled': False,
                 'degenerate_triangles': 3}]
    lines = sc.verdict(straps, sections, [{'name': 'Grux_APEX', 'particles': 150, 'on_bones': 12}], 14.73)
    assert [ok for ok, _l in lines] == [False] * 5          # span, no border, bound section, degenerate, covering


def box_strap(length=100.0, step=2.5, width=2.0, depth=0.5, z0=110.0):
    """A strap with a thickness: per row a closed 4-vertex loop (width x depth), hanging along -Z from z0."""
    pts = []
    for r in range(int(round(length / step)) + 1):
        z = z0 - r * step
        pts += [[0.0, 0.0, z], [width, 0.0, z], [width, depth, z], [0.0, depth, z]]
    return pts


def box_tube_tris(rows):
    """Triangles over box_strap's loops: the four sides between rows and both end caps (a closed surface)."""
    tris = []
    for r in range(rows - 1):
        for j in range(4):
            a, b = 4 * r + j, 4 * r + (j + 1) % 4
            tris += [[a, b, b + 4], [a, b + 4, a + 4]]
    for r in (0, rows - 1):
        tris += [[4 * r, 4 * r + 1, 4 * r + 2], [4 * r, 4 * r + 2, 4 * r + 3]]
    return tris


def test_measure_tells_a_closed_strap_from_an_open_ribbon_and_the_verdict_fails_the_closed_one():
    pts = box_strap(length=20.0)
    tube = sc.measure(pts, box_tube_tris(len(pts) // 4))
    assert tube['closed'] is True and tube['boundary_edges'] == 0
    assert tube['triangles'] == 2 * tube['welded'] - 4                                # a sphere's count, F = 2V - 4
    flat = sc.measure(*ribbon(length=20.0, step=4.0))
    assert flat['closed'] is False and flat['boundary_edges'] > 0
    open_tube = sc.measure(pts, box_tube_tris(len(pts) // 4)[:-4])                    # no caps: open at both ends
    assert open_tube['closed'] is False
    straps = [dict(tube, chain='loin_cloth_fr_l', section=None), dict(flat, chain='loin_cloth_bk_l', section=None)]
    lines = [(ok, l) for ok, l in sc.verdict(straps, [], [], 14.73) if 'closed surface' in l]
    assert [(ok, 'loin_cloth_fr_l' in l) for ok, l in lines] == [(False, True)]


def test_the_probe_passes_a_closed_strap_that_has_its_ribbon():
    pts = box_strap(length=20.0)
    tris = box_tube_tris(len(pts) // 4)
    got = {'ok': True, 'sections': [_section(pts, tris, [1.0] * len(pts), ['loin_cloth_fr_l_01'] * len(pts))]}
    straps, sections = sc.analyse_sections(got)
    assert straps[0]['closed'] is True and straps[0]['ribbon']['kind'] == 'tube'
    assert straps[0]['ribbon']['row_count'] == 9 and 'xyz' not in straps[0]['ribbon']
    lines = [(ok, l) for ok, l in sc.verdict(straps, sections, [], 14.73) if 'ribbon' in l]
    assert [ok for ok, _l in lines] == [True] and 'tube drawn on it' in lines[0][1]
    # a closed strap whose ribbon cannot be derived still fails, with the reason
    straps[0]['ribbon'] = {'kind': 'error', 'why': 'the strap reads as 1 row'}
    lines = [(ok, l) for ok, l in sc.verdict(straps, sections, [], 14.73) if 'closed surface' in l]
    assert [ok for ok, _l in lines] == [False] and '1 row' in lines[0][1]


def test_the_spec_carries_each_tube_straps_ribbon_and_a_sheet_passes_through():
    spec = _spec()
    rib = spec['straps'][1]['ribbon']
    assert rib['kind'] == 'tube' and rib['rule'] == sr.RULE and rib['row_count'] == 41
    assert len(rib['xyz']) == 82 and len(rib['rows']) == 82 and len(rib['tris']) == 80
    flat, ftris = ribbon(length=40.0, step=4.0)
    sheet = _skin_section(1, 'M03_Accessory', '', flat, tris=ftris)
    assert sc.strap_ribbon_spec(sheet)['kind'] == 'sheet' and 'xyz' not in sc.strap_ribbon_spec(sheet)
    with pytest.raises(ValueError, match='no strap triangles'):
        sc.strap_ribbon_spec(_skin_section(1, 'M03_Accessory', '', flat))
    # the mismatch reads the asset's particles against the ribbon, not against the section's welded vertices
    d = _described(spec)
    d['assets'][2]['xyz'] = d['assets'][2]['xyz'][:-3]
    d['assets'][2]['max_distance'] = d['assets'][2]['max_distance'][:-1]
    assert any('not the 82-particle ribbon' in g for g in sc.mismatch(spec, d))


def test_the_knot_is_held_and_the_falloff_is_measured_from_where_the_free_strap_starts():
    import cloth_falloff as cf
    rib = dict(_spec()['straps'][1]['ribbon'], knot_rows=5)
    pts = rib['xyz']
    plain, rec0 = sc.paint_for(pts, [], 0.25)
    md, rec = sc.paint_for(pts, [], 0.25, rib)
    knot = [i for i, r in enumerate(rib['rows']) if r < 5]
    assert all(md[i] == 0.0 for i in knot) and rec['knot_rows'] == 5
    assert rec['knot_held'] == sum(1 for i in knot if plain[i] > 0) > 0 and rec0['knot_held'] == 0
    assert all(m == p for i, (m, p) in enumerate(zip(md, plain)) if i not in knot)          # below the knot: as before
    # the mismatch reads the same rule: a duplicate painted without the knot is refused
    spec = _spec()
    spec['straps'][1]['ribbon']['knot_rows'] = 5
    d = _described(spec)
    assert any('paint differs' in g for g in sc.mismatch(spec, d))
    d['assets'][2]['max_distance'] = md
    assert not [g for g in sc.mismatch(spec, d) if 'loin_cloth_fr_l' in g and 'paint' in g]
    # the falloff's s runs from the held particles: with the knot held, 0 at the knot's last row and 1 at the tip, so
    # its end is a share of the free strap below the knot
    s = cf.distances(pts, md, [list(range(len(pts)))])
    first_free = [i for i, r in enumerate(rib['rows']) if r == 5]
    assert all(s[i] < 0.05 for i in first_free) and max(s) == 1.0
    assert all(s[i] == 0.0 for i in knot)


def test_knot_free_leaves_every_knot_to_the_cloth_and_changes_the_spec():
    import asset_pipeline
    spec = _spec()
    for st in spec['straps']:
        st['ribbon']['knot_rows'] = 4
    held = asset_pipeline.digest(spec)
    free = sc.free_knots(spec)
    assert all(st['ribbon']['knot_rows'] == 0 for st in free['straps']) and free['knot'] == 'free'
    assert asset_pipeline.digest(free) != held
    rib = free['straps'][1]['ribbon']
    assert sc.paint_for(rib['xyz'], [], 0.25, rib)[1]['knot_held'] == 0


def test_bending_by_elements_is_specified_built_and_checked():
    b = sc.bending_spec({'stiffness': 0.9})
    assert b == {'elements': True, 'stiffness': 0.9, 'flatness': 1.0, 'buckling_ratio': 0.0, 'buckling_stiffness': 0.9}
    for bad in ({}, {'stiffness': 1.2}, {'stiffness': 0.5, 'wobble': 1}, {'stiffness': True}):
        with pytest.raises(ValueError):
            sc.bending_spec(bad)
    spec = _spec()
    assert sc.bending_gaps(spec, None) == []                                   # nothing asked
    spec['bending'] = b
    good = {'ChaosClothConfig': {'bUseBendingElements': 'True', 'BendingStiffnessWeighted': '(Low=0.900000,High=0.900000)',
                                 'FlatnessRatio': '(Low=1.000000,High=1.000000)', 'BucklingRatio': '0.000000',
                                 'BucklingStiffnessWeighted': '(Low=0.900000,High=0.900000)'}}
    configs = {'ok': True, 'assets': {st['asset']: good for st in spec['straps']}}
    assert sc.bending_gaps(spec, configs) == []
    springs = dict(good['ChaosClothConfig'], bUseBendingElements='False', FlatnessRatio='(Low=0.000000,High=1.000000)')
    configs['assets'][spec['straps'][1]['asset']] = {'ChaosClothConfig': springs}
    gaps = sc.bending_gaps(spec, configs)
    assert any('does not bend by elements' in g for g in gaps) and any('FlatnessRatio 0.0, want 1.0' in g for g in gaps)
    d = _described(spec)
    d['configs'] = configs
    assert any(g.startswith('bending: ') for g in sc.mismatch(spec, d))
    rec = sc.record(spec, {'path': 'p', 'spec_digest': 'd'}, {}, False, 'why')
    assert rec['bending'] == b and 'knot' not in rec
    assert sc.record(sc.free_knots(spec), {'path': 'p', 'spec_digest': 'd'}, {}, False, 'why')['knot'] == 'free'


def test_a_plain_build_takes_its_options_from_the_profiles_record():
    b = sc.bending_spec({'stiffness': 0.99, 'flatness': 1})
    # no record and no flag: as before (not enabled, the knot held, bending by springs)
    assert sc.build_options(None, []) == (False, False, None)
    # the record's own options, as a build writes them (record: 'enabled', 'knot', 'bending' with its 'elements')
    rec = {'enabled': True, 'knot': 'free', 'bending': dict(b), 'mesh': 'm'}
    assert sc.build_options(rec, []) == (True, True, b)
    # a flag given wins over the record
    assert sc.build_options(rec, ['--disable', '--knot-held', '--bending', 'none']) == (False, False, None)
    got = sc.build_options(rec, ['--bending', '{"stiffness": 0.9}'])
    assert got[2]['stiffness'] == 0.9 and got[:2] == (True, True)
    assert sc.build_options({}, ['--enable', '--knot-free']) == (True, True, None)
    for bad in (['--enable', '--disable'], ['--knot-free', '--knot-held'], ['--bending']):
        with pytest.raises(ValueError):
            sc.build_options(rec, bad)


def test_a_rebuild_keeps_the_asked_falloff_and_drops_what_was_painted_on_the_old_assets():
    spec = {'assets': {'A': {'end': 0.25, 'stiffness': 0.45, 'damping': 0.0}},
            'painted': {'mesh': '/Game/MT/G/SK', 'digest': 'x', 'assets': ['A']}}
    prof = {'secondary': {'cloth_falloff': spec}}
    assert sc.unpainted(prof, '/Game/MT/G/SK') == {'assets': spec['assets']}
    assert sc.unpainted(prof, '/Game/MT/Other/SK') == spec            # painted on another mesh: left as it is
    assert sc.unpainted({'secondary': {}}, '/Game/MT/G/SK') is None


def test_the_committed_profile_records_the_accepted_strap_set_up():
    # round 18's accepted renders (r45): built with --enable --knot-free --bending {"stiffness": 0.99, "flatness": 1},
    # the strap config, the falloff, the ride, the collision and the garment, all from the profile with no flag
    import json
    import cloth_falloff
    import dyn_behaviours
    import mocap_review
    here = os.path.dirname(os.path.abspath(__file__))
    with open(os.path.join(here, '..', 'HeroProfiles', 'ParagonGrux.json'), encoding='utf-8') as f:
        prof = json.load(f)
    rec = sc.enabled_setting(prof)
    assert rec and rec['mesh'] == sc.duplicate_path('Grux')
    assert sc.build_options(rec, []) == (True, True, sc.bending_spec({'stiffness': 0.99, 'flatness': 1}))
    want = {'damping': 0.05, 'local_damping': 0.0, 'gravity_scale': 2.0, 'friction': 0.3,
            'fictitious_angular_scale': 0.0, 'linear_velocity_scale': 0.375, 'angular_velocity_scale': 1.0,
            'stiffness_edge': 1.0, 'stiffness_area': 0.0, 'stiffness_bending': 0.99}
    straps = sc.record_assets(rec)
    assert len(straps) == 4 and mocap_review.strap_config_run(None, rec) == {a: want for a in straps}
    fo = mocap_review.falloff_run(prof, rec['mesh'], mocap_review.strap_config_run(None, rec))
    assert fo == {a: {'anim_drive_stiffness': [0.0, 0.45], 'anim_drive_damping': [0.0, 0.0]} for a in straps}
    assert cloth_falloff.falloff_painted(prof) == rec['mesh']
    # the ride and the garment's scales were accepted on the duplicate's renders alone: in force on it only
    dup = sc.on_mesh(prof, rec['mesh'])
    assert dyn_behaviours.cloth_ride(dup) == [dyn_behaviours.RIDE_ALL]
    assert dyn_behaviours.ride_free(dup) is False and dyn_behaviours.ride_limit(dup) is None
    g = dyn_behaviours.garment(dup)
    assert (g['linear_velocity_scale'], g['angular_velocity_scale'], g['fictitious_angular_scale'],
            g['max_distance_scale']) == (0.75, 1.0, 1.0, 2.0)
    assert dyn_behaviours.cloth_ride(prof) == [] and dyn_behaviours.ride_free(prof) is True
    assert 'linear_velocity_scale' not in dyn_behaviours.garment(prof)
    own = dyn_behaviours.cloth_own_bodies(prof)
    plan = dyn_behaviours.cloth_collision_plan(own, ['Grux_APEX'] + straps, rec['mesh'])
    assert plan['path'] == 'asset' and not plan['add_source']
    # the licensed mesh keeps the collision source
    assert dyn_behaviours.cloth_collision_plan(own, ['Grux_APEX'], '/Game/ParagonGrux/G')['path'] == 'source'
    # every hand-set key is its counted override's value, so a re-intake writes the same thing back
    for key in ('garment', 'cloth_collision'):
        assert prof['secondary'][key] == prof['overrides']['secondary.' + key]['value']
    assert 'cloth_ride' not in prof['secondary'] and 'secondary.cloth_ride' not in prof['overrides']
    # the duplicate-only settings are counted overrides too: a re-intake writes them back into the record
    for key in sc.DUPLICATE_KEYS:
        assert rec[key] == prof['overrides']['secondary.strap_cloth.' + key]['value']
    assert prof['override_count'] == len(prof['overrides'])


def _dressed_grux():
    import json
    here = os.path.dirname(os.path.abspath(__file__))
    with open(os.path.join(here, '..', 'HeroProfiles', 'ParagonGrux.json'), encoding='utf-8') as f:
        return json.load(f)


def test_the_duplicate_only_settings_reach_its_renders_and_nothing_else():
    """Round 18's garment scales and cloth ride were accepted on renders of the strap cloth duplicate: a review or site
    render of the licensed mesh (or none named) gets the garment and ride it had before; one of the duplicate gets
    the accepted ones."""
    import mocap_review
    prof = _dressed_grux()
    rec = sc.enabled_setting(prof)
    hero = {'cloth_collision_asset': '/Game/MT/Grux/PA_MT_Grux_ClothCollision', 'rig': 'ParagonGrux',
            'mesh': '/Game/ParagonGrux/Characters/Heroes/Grux/Meshes/Grux'}
    licensed = mocap_review.cloth_spec(prof, hero, True, None, {'plate_turn': 0.0}, mesh=hero['mesh'])
    unnamed = mocap_review.cloth_spec(prof, hero, True, None, {'plate_turn': 0.0})
    dup = mocap_review.cloth_spec(prof, hero, True, None, {'plate_turn': 0.0}, mesh=rec['mesh'] + '.SK_MT_Grux_StrapCloth')
    for spec in (licensed, unnamed):
        assert 'ride' not in spec
        assert not {'linear_velocity_scale', 'angular_velocity_scale', 'fictitious_angular_scale',
                    'max_distance_scale'} & set(spec['garment'])
        assert spec['garment']['gravity_scale'] == 3.0
    assert dup['ride']['assets'] == ['*'] and dup['ride']['push_free'] is False and 'held_limit' not in dup['ride']
    assert (dup['garment']['linear_velocity_scale'], dup['garment']['max_distance_scale']) == (0.75, 2.0)
    assert dup['garment']['gravity_scale'] == 3.0                      # the rest of the garment as on his own mesh
    # a review's own flags still win on the duplicate
    assert 'ride' not in mocap_review.cloth_spec(prof, hero, True, None, {'plate_turn': 0.0}, 'none', mesh=rec['mesh'])
    tuned = mocap_review.cloth_spec(prof, hero, True, {'linear_velocity_scale': 0.5}, {'plate_turn': 0.0},
                                    mesh=rec['mesh'])
    assert tuned['garment']['linear_velocity_scale'] == 0.5
    # a disabled record reaches nothing, even when its mesh is named
    off = dict(prof, secondary=dict(prof['secondary'], strap_cloth=dict(rec, enabled=False)))
    assert sc.on_mesh(off, rec['mesh']) is off
    # a rebuild carries the duplicate-only settings over
    built = sc.record({'straps': [], 'configs_from': 'Grux_APEX'}, {'path': rec['mesh'], 'spec_digest': 'd'}, {},
                      True, 'why', keep=rec)
    assert built['component_garment'] == rec['component_garment'] and built['cloth_ride'] == rec['cloth_ride']


@pytest.mark.parametrize('weights,want', [
    ({'loin_cloth_bk_l_01': 0.7, 'loin_cloth_bk_l_02': 0.3}, {'belt': 1.0}),          # pure strap: as before the split
    ({'loin_cloth_bk_l_01': 0.6, 'pelvis': 0.3, 'thigh_l': 0.1}, {'pelvis': 0.75, 'thigh_l': 0.25}),   # mixed
    ({'pelvis': 1.0}, {'pelvis': 1.0}),                                                # never on the strap: untouched
])
def test_the_body_side_of_a_split_border_vertex_leaves_the_strap_bones(weights, want):
    bones = ['loin_cloth_bk_l_01', 'loin_cloth_bk_l_02', 'loin_cloth_bk_l_03']
    got = sc.body_side_weights(weights, bones, 'belt')
    assert got.keys() == want.keys() and all(got[b] == pytest.approx(w) for b, w in want.items())
    assert sum(got.values()) == pytest.approx(1.0)
    # the build's check: no vertex anywhere left at DOMINANCE or more on the chain's bones
    assert sum(w for b, w in got.items() if b in bones) < sc.DOMINANCE


def test_a_partial_build_that_would_leave_the_profile_naming_other_straps_is_refused():
    prof = _dressed_grux()
    every = sc.record_assets(sc.setting(prof))
    assert sc.partial_build_refusal(prof, every) is None
    why = sc.partial_build_refusal(prof, ['MT_Strap_loin_cloth_bk_l'])
    assert why and 'MT_Strap_loin_cloth_fr_r' in why and 'Grux_APEX' not in why
    # a profile that names no other strap anywhere builds one alone
    bare = {'secondary': {'cloth_collision': {'assets': {'Grux_APEX': True}}}}
    assert sc.partial_build_refusal(bare, ['MT_Strap_loin_cloth_bk_l']) is None
    falloff_only = {'secondary': {'cloth_falloff': {'assets': {'MT_Strap_x': {}}}}}
    assert 'MT_Strap_x' in sc.partial_build_refusal(falloff_only, ['MT_Strap_y'])


def test_a_failed_rebuild_leaves_the_review_off_and_a_retry_rebuilds_enabled():
    prof = {'secondary': {'strap_cloth': {'enabled': True, 'mesh': 'm', 'knot': 'free'}}}
    sc.mark_building(prof)
    rec = sc.setting(prof)
    assert sc.enabled_setting(prof) is None                       # the review renders his own mesh meanwhile
    assert sc.build_options(rec, [])[0] is True                   # a plain retry rebuilds it enabled
    sc.mark_building(prof)                                        # a second failure keeps what it was
    assert sc.build_options(sc.setting(prof), [])[0] is True
    assert sc.build_options(sc.setting(prof), ['--disable'])[0] is False
    # the record a successful build writes has no build marker
    built = sc.record({'straps': [], 'configs_from': 'Grux_APEX'}, {'path': 'm', 'spec_digest': 'd'}, {}, True, 'w',
                      keep=sc.setting(prof))
    assert sc.BUILDING not in built and built['enabled'] is True


def test_the_ribbon_binding_is_checked_against_the_ribbon_asked_for():
    rib = _spec()['straps'][1]['ribbon']
    good = {'particles': 82, 'triangles': 80, 'binding': {'render_vertices': 164, 'mapped': 164,
                                                          'max_offset_cm': 0.25}}
    assert sc.ribbon_binding_gaps(rib, good) == []
    far = dict(good, binding=dict(good['binding'], max_offset_cm=1.5))
    assert any('off the ribbon' in g for g in sc.ribbon_binding_gaps(rib, far))
    assert any('asked 82 / 80' in g for g in sc.ribbon_binding_gaps(rib, dict(good, particles=164)))
    assert any('render vertices bound' in g for g in sc.ribbon_binding_gaps(rib, dict(good, binding={})))


def test_review_mesh_is_the_duplicate_only_when_enabled():
    hero = {'mesh': '/Game/Licensed/Grux', 'profile': {'secondary': {}}}
    assert sc.review_mesh(hero) == '/Game/Licensed/Grux'
    hero['profile']['secondary']['strap_cloth'] = {'enabled': False, 'mesh': sc.duplicate_path('Grux')}
    assert sc.review_mesh(hero) == '/Game/Licensed/Grux'
    hero['profile']['secondary']['strap_cloth']['enabled'] = True
    assert sc.review_mesh(hero) == '/Game/MT/Grux/SK_MT_Grux_StrapCloth'


def test_cross_sections_read_the_strap_not_its_hang():
    xs = sc.cross_sections(box_strap(), 2.5)
    assert len(xs) == 41
    assert all(math.isclose(x['width_cm'], 2.0, abs_tol=0.01) and math.isclose(x['thickness_cm'], 0.5, abs_tol=0.01)
               for x in xs)
    assert sc.collision_thickness(1.0, xs) == 0.25          # half the strap's thickness, under the garment's 1 cm
    flat = sc.cross_sections(ribbon(length=40.0, step=4.0, width=0.5)[0], 4.0)     # two edge vertices a row
    assert len(flat) == 11 and all(x['verts'] == 2 and x['thickness_cm'] == 0.0 for x in flat)
    assert sc.collision_thickness(1.0, flat) == 0.25        # a flat ribbon: half its width


def test_held_band_holds_the_rows_the_belt_covers_from_outside():
    pts = box_strap()                                       # x 0..2, y 0..0.5 (outward is +y), z 10..110
    centre = [1.0, -20.0, 110.0]                            # the belt's centre, behind the strap
    band, rec = sc.held_band(pts, [], 2.5, 100.0)
    assert band == 3.75 and '2 rows' in rec['why']           # rows at 0 and 2.5 cm, half a spacing past the last
    assert sum(m == 0.0 for m in sc.plan_pins(pts, band, 0.25)) == 8
    vt = sc.vertex_triangles
    front = [[1.0, 3.0, z] for z in (110.0, 107.5, 105.0, 102.5)] + [[1.0, 3.0, 95.0]]   # the last after a gap
    others = [[1.0, -2.0, 100.0], [4.0, 0.25, 96.0]]        # behind the strap, and beside it
    band, rec = sc.held_band(pts, vt(front + others), 2.5, 100.0, belt_centre=centre)
    assert band == 8.75 and 'covers 8.75' in rec['why']       # four covered rows, the gap ends the cover
    assert rec['front'] == 5 and rec['beside_or_behind'] == 2 and rec['near_cm'] == 15.0
    band, rec = sc.held_band(pts, vt(others), 2.5, 100.0, belt_centre=centre)
    assert band == 3.75 and rec['covered_cm'] == 0.0 and rec['near_cm'] == 14.0      # near but not cover
    far = [[1.0, 6.0, z] for z in (110.0, 107.5, 105.0, 102.5)]                      # a belt farther out still covers
    assert sc.held_band(pts, vt(far), 2.5, 100.0, belt_centre=centre)[0] == 8.75
    plate = [[[-1.0, 4.0, 111.0], [3.0, 4.0, 111.0], [1.0, 4.0, 100.0]]]            # one tall triangle: rows to 100
    band, rec = sc.held_band(pts, plate, 2.5, 100.0, belt_centre=centre)
    assert band == 11.25 and rec['front'] == 1
    band, rec = sc.held_band(pts, vt([[1.0, 3.0, 50.0]]), 2.5, 100.0, belt_centre=centre)   # 60 cm down: not the belt
    assert band == 3.75 and rec['front'] == 0
    band, rec = sc.held_band(pts, [], 2.5, 10.0)
    assert band == 2.5 and 'capped' in rec['why']



def test_plan_pins_holds_the_top_and_frees_the_rest_by_distance():
    pts = box_strap()
    md = sc.plan_pins(pts, 5.0, 0.25)
    held = [p for p, m in zip(pts, md) if m == 0.0]
    assert len(held) == 12 and min(p[2] for p in held) == 105.0        # rows at 110, 107.5, 105
    below = {p[2]: m for p, m in zip(pts, md) if m > 0}
    assert below[102.5] == math.ceil(2 * 2.5 + 0.25) and below[10.0] == math.ceil(2 * 95.0 + 0.25)
    upside = [[p[0], p[1], 220.0 - p[2]] for p in pts]                  # a strap read the other way up: top is top
    assert sum(m == 0.0 for m in sc.plan_pins(upside, 5.0, 0.25)) == 12


def _skin_section(section, slot, cloth, pts, share=1.0, bone='loin_cloth_fr_l_01', tris=None):
    out = {'section': section, 'material_slot': slot, 'cloth_asset': cloth, 'picked': len(pts) if share else 0,
           'vertices': len(pts), 'degenerate_triangles': 0, 'verts': list(range(len(pts))),
           'xyz': [c for p in pts for c in p], 'share': [share] * len(pts), 'top_bone': [bone] * len(pts)}
    if tris is not None:
        out['tris'] = [i for t in tris for i in t]
    return out


STRAPS = {'loin_cloth_fr_l': box_strap(), 'loin_cloth_bk_r': [[p[0] + 30.0, p[1], p[2]] for p in box_strap()]}


def _licensed_skin(chain):
    return {'ok': True, 'sections': [
        {'section': 0, 'material_slot': 'M00_Head', 'cloth_asset': '', 'picked': 0},
        _skin_section(1, 'M03_Accessory', '', STRAPS[chain], tris=box_tube_tris(len(STRAPS[chain]) // 4)),
        {'section': 2, 'material_slot': 'M04_Cloth', 'cloth_asset': 'Grux_APEX', 'picked': 0}]}


HERO = {'mesh': '/Game/Licensed/Grux', 'profile': {'chains': [
    {'root': 'belt', 'bones': ['belt', 'loin_cloth_fr_l_01', 'loin_cloth_fr_l_02', 'loin_cloth_bk_r_01']}]}}
CHAINS = {'loin_cloth_fr_l': ['loin_cloth_fr_l_02', 'loin_cloth_fr_l_01'], 'loin_cloth_bk_r': ['loin_cloth_bk_r_01']}


def _spec():
    return sc.experiment_spec(HERO, CHAINS, {c: _licensed_skin(c) for c in CHAINS})


def test_experiment_spec_names_each_strap_its_section_and_the_garment():
    spec = _spec()
    assert [st['chain'] for st in spec['straps']] == ['loin_cloth_bk_r', 'loin_cloth_fr_l']
    fr = spec['straps'][1]
    assert fr['section'] == 1 and fr['bones'] == ['loin_cloth_fr_l_01', 'loin_cloth_fr_l_02']
    assert fr['slot'] == fr['asset'] == 'MT_Strap_loin_cloth_fr_l' and fr['strap']['welded'] == 164
    assert spec['configs_from'] == 'Grux_APEX' and spec['belt_bone'] == 'belt'
    assert spec['before'][2] == ['M04_Cloth', 'Grux_APEX']
    two = _licensed_skin('loin_cloth_fr_l')
    two['sections'][0]['picked'] = 3
    try:
        sc.experiment_spec(HERO, {'loin_cloth_fr_l': ['loin_cloth_fr_l_01']}, {'loin_cloth_fr_l': two})
        raise AssertionError('two sections accepted')
    except ValueError:
        pass


def _described(spec, paint=None, pts=None, cloth=None, picked=None, bound='belt'):
    """The duplicate as the readers would describe it: every strap in its own section 3.., bound to `bound`, painted
    by the rule. 'skin' reads each chain's own bones (nothing left on them once bound to the belt), 'skin_all' the
    chain's bones and the belt (the strap's section)."""
    pts = dict(STRAPS, **(pts or {}))
    skins, skins_all = {}, {}
    for st in spec['straps']:
        secs = [dict(s, picked=0) for s in _licensed_skin(st['chain'])['sections']]
        own = []
        for i, other in enumerate(spec['straps']):
            mine = other['chain'] == st['chain']
            s = _skin_section(3 + i, other['slot'], (cloth or {}).get(other['chain'], other['asset']),
                              pts[other['chain']], share=1.0 if mine else 0.0, bone=bound)
            if mine and picked is not None:
                s['picked'] = picked
            own.append(s)
        skins_all[st['chain']] = secs + own
        skins[st['chain']] = secs + [dict(s, picked=0) if bound == 'belt' else s for s in own]
    skins_all, skins = skins_all, skins
    assets = [{'name': 'Grux_APEX', 'xyz': [], 'max_distance': [], 'thickness_cm': 1.0}]
    for st in spec['straps']:
        # the asset simulates the ribbon of the strap as described (box_strap's 4-vertex rings: a closed tube)
        p = sr.derive(pts[st['chain']], box_tube_tris(len(pts[st['chain']]) // 4))['xyz']
        md = sc.paint_for(p, [], 0.25)[0] if paint is None else paint
        assets.append({'name': st['asset'], 'xyz': [c for q in p for c in q], 'max_distance': md, 'thickness_cm': 0.25})
    first = skins[spec['straps'][0]['chain']]
    return {'sections': [[s['material_slot'], s.get('cloth_asset') or ''] for s in first], 'skin': skins,
            'skin_all': skins_all, 'assets': assets, 'belt_tris': []}


def test_mismatch_accepts_the_spec_and_names_what_differs():
    spec = _spec()
    assert sc.mismatch(spec, _described(spec)) == []
    gaps = sc.mismatch(spec, _described(spec, paint=[0.0] * 164))
    assert any('paint differs' in g for g in gaps) and any('not all' in g for g in gaps)
    moved = _described(spec)
    moved['sections'][2] = ['M04_Cloth', '']                          # the garment lost its binding
    assert any('before the split changed' in g for g in sc.mismatch(spec, moved))
    gaps = sc.mismatch(spec, _described(spec, cloth={'loin_cloth_fr_l': ''}, picked=100))
    assert any('carries' in g for g in gaps) and any('100 of 164' in g for g in gaps)
    # a strap moved 10 m and repainted by the same rule is still not the licensed strap
    far = {'loin_cloth_fr_l': [[p[0] + 1000.0, p[1], p[2]] for p in box_strap()]}
    assert any('not the licensed strap loin_cloth_fr_l' in g for g in sc.mismatch(spec, _described(spec, pts=far)))
    # a strap left on its own bones still rides the rig's swing: refused
    gaps = sc.mismatch(spec, _described(spec, bound='loin_cloth_fr_l_01'))
    assert any('not wholly to belt' in g for g in gaps) and any('still on loin_cloth_fr_l bones' in g for g in gaps)
    assert spec['rebind_to'] == 'belt' and sc._all_bones(spec, spec['straps'][1])[-1] == 'loin_cloth_fr_l_02'


def test_belt_triangles_and_the_seam_held():
    belt = [[1.0, 3.0, 110.0], [1.0, 3.0, 108.0], [3.0, 3.0, 110.0], [0.0, 0.0, 110.0]]   # the last: a seam vertex
    sec = dict(_skin_section(3, 'M03_Accessory', '', belt, bone='belt'), tris=[0, 1, 2, 0, 1, 3])
    sec['share'][3] = 0.2
    assert sc.belt_triangles({'sections': [sec]}) == [belt[:3]]                 # every corner on the belt
    assert sc.belt_triangles({'sections': [sec]}, ['M03_Accessory']) == []
    pts = box_strap()
    md, rec = sc.paint_for(pts, [[[0.0, 0.0, 60.0]] * 3], 0.25)                # a belt vertex where the strap is
    assert rec['seam_held'] == 1 and md[pts.index([0.0, 0.0, 60.0])] == 0.0


def test_belt_points_leave_the_straps_own_sections_out():
    skin = {'sections': [_skin_section(3, 'M03_Accessory', '', [[0.0, 0.0, 0.0]], bone='belt'),
                         _skin_section(9, 'MT_Strap_x', 'MT_Strap_x', [[1.0, 1.0, 1.0]], bone='belt')]}
    assert sc.belt_points(skin) == [[0.0, 0.0, 0.0], [1.0, 1.0, 1.0]]
    assert sc.belt_points(skin, ['MT_Strap_x']) == [[0.0, 0.0, 0.0]]


def test_record_lists_every_strap_and_review_reads_one_or_many():
    spec = _spec()
    log = {c: {'paint': {'band_cm': 3.75}, 'thickness_cm': 0.25} for c in CHAINS}
    rec = sc.record(spec, {'path': '/Game/MT/Grux/SK_MT_Grux_StrapCloth', 'spec_digest': 'd'}, log, False, 'why')
    assert rec['assets'] == ['MT_Strap_loin_cloth_bk_r', 'MT_Strap_loin_cloth_fr_l'] and not rec['enabled']
    assert rec['straps']['loin_cloth_fr_l']['paint'] == {'band_cm': 3.75} and rec['configs_from'] == 'Grux_APEX'
    assert sc.record_assets(rec) == rec['assets'] and sc.record_assets({'asset': 'X'}) == ['X']
    assert sc.enabled_setting({'secondary': {'strap_cloth': rec}}) is None


def test_the_build_sets_the_collision_bodies_on_every_clothing_asset_and_checks_them_mapped():
    pa = '/Game/MT/Grux/PA_MT_Grux_ClothCollision'
    spec = sc.experiment_spec(dict(HERO, cloth_collision_asset=pa), CHAINS, {c: _licensed_skin(c) for c in CHAINS})
    assert spec['collision'] == {'bodies': pa, 'assets': ['Grux_APEX', 'MT_Strap_loin_cloth_bk_r',
                                                          'MT_Strap_loin_cloth_fr_l']}
    assert _spec()['collision'] is None                                  # a hero without the bodies: nothing set
    d = _described(spec)
    assert any('collision: ' in g and 'no readback' in g for g in sc.mismatch(spec, d))
    d['collision'] = {'ok': True, 'assets': [{'name': n, 'physics_asset': pa + '.PA_MT_Grux_ClothCollision',
                                              'bodies': 7, 'mapped_bodies': 7, 'shapes': 7, 'mapped_shapes': 7}
                                             for n in spec['collision']['assets']]}
    assert sc.mismatch(spec, d) == []
    d['collision']['assets'][0]['mapped_shapes'] = 6                     # one body left fixed in component space
    assert any('6 of 7 shapes' in g for g in sc.mismatch(spec, d))
    log = {'_collision': {'before': {'Grux_APEX': '/Game/Licensed/Grux_Extents', 'MT_Strap_loin_cloth_bk_r': None}}}
    rec = sc.record(spec, {'path': '/Game/MT/Grux/SK_MT_Grux_StrapCloth', 'spec_digest': 'd'}, log, False, 'why')
    assert rec['collision']['bodies'] == pa and rec['collision']['before']['Grux_APEX'] == '/Game/Licensed/Grux_Extents'
    assert 'collision' not in sc.record(_spec(), {'path': 'p', 'spec_digest': 'd'}, {}, False, 'why')


def test_chosen_chains():
    prof = {'chains': [{'bones': ['belt', 'loin_cloth_fr_l_01', 'loin_cloth_bk_r_01']}]}
    assert sorted(sc.chosen_chains(prof, [])) == ['loin_cloth_bk_r', 'loin_cloth_fr_l']
    assert list(sc.chosen_chains(prof, ['--chain', 'loin_cloth_fr_l'])) == ['loin_cloth_fr_l']
    try:
        sc.chosen_chains(prof, ['--chains', 'loin_cloth_fr_l,nope'])
        raise AssertionError('an unknown chain accepted')
    except SystemExit:
        pass


STRAP_ASSETS = ['MT_Strap_loin_cloth_bk_r', 'MT_Strap_loin_cloth_fr_l']


def test_the_strap_config_applies_to_every_strap_and_refuses_what_is_not_per_asset():
    assert sc.strap_config(None, STRAP_ASSETS) is None and sc.strap_config({}, STRAP_ASSETS) is None
    got = sc.strap_config({'damping': 0.05, 'local_damping': 0.3}, STRAP_ASSETS)
    assert got == {a: {'damping': 0.05, 'local_damping': 0.3} for a in STRAP_ASSETS}
    # solver-wide (iterations, substeps), asset-build-only (mass), mesh-wide (max distance scale), a typo, half a
    # setter's group, a value that is not a number
    for bad in ({'iterations': 8}, {'substeps': 4}, {'density': 0.5}, {'max_distance_scale': 0.5},
                {'dampng': 0.1, 'local_damping': 0.0}, {'damping': 0.05}, {'tether_stiffness': 0.5},
                {'anim_drive_stiffness': 0.1}, {'linear_velocity_scale': 0.375},
                {'gravity_scale': '2'}, {'gravity_scale': True}):
        with pytest.raises(ValueError):
            sc.strap_config(bad, STRAP_ASSETS)
    with pytest.raises(ValueError, match='unknown strap config keys'):
        sc.strap_config({'iterations': 8}, STRAP_ASSETS)


def test_the_strap_config_refuses_non_finite_values_and_values_the_engine_would_clamp():
    import json
    for text in ('{"gravity_scale": NaN}', '{"gravity_scale": Infinity}', '{"gravity_scale": 1e309}',
                 '{"friction": -Infinity}'):
        with pytest.raises(ValueError, match='finite'):
            sc.strap_config(json.loads(text), STRAP_ASSETS)
    # the tether scale the constraint would clamp to 10 (PBDLongRangeConstraintsBase.h 28-29), and the config's own
    # ranges (ChaosClothConfig.h)
    for bad in ({'tether_stiffness': 1.0, 'tether_scale': 100.0}, {'tether_stiffness': 1.0, 'tether_scale': 0.0},
                {'damping': 1.5, 'local_damping': 0.0}, {'friction': 11.0}, {'thickness': -1.0},
                {'stiffness_edge': 1.0, 'stiffness_bending': 1.2, 'stiffness_area': 1.0},
                {'anim_drive_stiffness': 0.5, 'anim_drive_damping': -0.1}):
        with pytest.raises(ValueError, match='outside the engine'):
            sc.strap_config(bad, STRAP_ASSETS)
    # the bounds themselves are in range; the gravity scale has no engine range, only finiteness
    assert sc.strap_config({'tether_stiffness': 1.0, 'tether_scale': 10.0, 'friction': 10.0, 'gravity_scale': -4.0},
                           STRAP_ASSETS)


def test_a_per_asset_override_wins_over_the_every_strap_keys_and_names_only_straps():
    cfg = {'gravity_scale': 2.0, 'damping': 0.05, 'local_damping': 0.3,
           'per_asset': {'MT_Strap_loin_cloth_fr_l': {'gravity_scale': 1.5, 'local_damping': 0.5,
                                                      'friction': 0.2}}}
    got = sc.strap_config(cfg, STRAP_ASSETS)
    assert got['MT_Strap_loin_cloth_bk_r'] == {'gravity_scale': 2.0, 'damping': 0.05, 'local_damping': 0.3}
    # the override completes its group from the every-strap keys (damping stays 0.05 beside its local damping 0.5)
    assert got['MT_Strap_loin_cloth_fr_l'] == {'gravity_scale': 1.5, 'damping': 0.05, 'local_damping': 0.5,
                                               'friction': 0.2}
    # an override alone configures only its strap
    assert sc.strap_config({'per_asset': {'MT_Strap_loin_cloth_fr_l': {'friction': 0.2}}}, STRAP_ASSETS) == {
        'MT_Strap_loin_cloth_fr_l': {'friction': 0.2}}
    with pytest.raises(ValueError, match='not strap assets'):
        sc.strap_config({'per_asset': {'Grux_APEX': {'friction': 0.2}}}, STRAP_ASSETS)
    with pytest.raises(ValueError, match='unknown strap config keys'):
        sc.strap_config({'per_asset': {'MT_Strap_loin_cloth_fr_l': {'iterations': 2}}}, STRAP_ASSETS)
    with pytest.raises(ValueError, match='go together'):
        sc.strap_config({'per_asset': {'MT_Strap_loin_cloth_fr_l': {'damping': 0.2}}}, STRAP_ASSETS)


def _cloth(asset, **kw):
    """One cloth of ClothRuntimeState's solver readback (HeroDynamicsTools.cpp ClothRuntimeState)."""
    c = {'asset': asset, 'damping': 0.02, 'local_damping': 0.0, 'gravity_scale': 3.0, 'friction': 0.05,
         'thickness': 0.4, 'linear_velocity_scale': [0.375] * 3, 'angular_velocity_scale': 0.75,
         'fictitious_angular_scale': 0.0, 'edge_stiffness': [1.0, 1.0], 'bending_spring_stiffness': [1.0, 1.0],
         'area_stiffness': [1.0, 1.0], 'tether_stiffness': [1.0, 1.0], 'tether_scale': [1.0, 1.0], 'mass_mode': 2,
         'mass_value': 0.35, 'point_based_wind': True}
    c.update(kw)
    return c


def test_the_log_line_is_the_readback_not_the_request():
    want = sc.strap_config({'damping': 0.1, 'local_damping': 0.3, 'gravity_scale': 1.5}, STRAP_ASSETS)
    state = {'solver': {'cloths': [_cloth('Grux_APEX'),
                                   _cloth(STRAP_ASSETS[0], damping=0.1, local_damping=0.3, gravity_scale=1.5),
                                   _cloth(STRAP_ASSETS[1], damping=0.1, local_damping=0.3, gravity_scale=1.5)]}}
    ok, lines = sc.config_lines('Grux', want, state)
    assert ok and len(lines) == 2
    assert lines[0].startswith('STRAP_CONFIG Grux MT_Strap_loin_cloth_bk_r damping=0.1 local_damping=0.3 '
                               'gravity_scale=1.5 friction=0.05 thickness=0.4 ')
    assert 'linear_velocity_scale=0.375/0.375/0.375' in lines[0] and 'mass_value=0.35' in lines[0]
    assert lines[0].endswith("(the running cloth's config as read back, not its constraints): as asked")
    # the cloth still runs the garment's gravity: the line shows what is in force and fails
    state['solver']['cloths'][2]['gravity_scale'] = 3.0
    ok, lines = sc.config_lines('Grux', want, state)
    assert not ok and 'gravity_scale=3 ' in lines[1] and 'gravity_scale asked 1.5, in force 3' in lines[1]


def test_one_assets_ccd_is_a_bool_and_the_readback_checks_it():
    # continuous collision per cloth (SetCollision's UseCCD on that cloth's config): true or false, never a number
    want = sc.strap_config({'per_asset': {STRAP_ASSETS[0]: {'ccd': False}}}, STRAP_ASSETS)
    assert want == {STRAP_ASSETS[0]: {'ccd': False}}
    for bad in ({'ccd': 0}, {'ccd': 'false'}, {'ccd': None}):
        with pytest.raises(ValueError, match='true or false'):
            sc.strap_config(bad, STRAP_ASSETS)
    ok, lines = sc.config_lines('Phase', want, {'solver': {'cloths': [_cloth(STRAP_ASSETS[0], ccd=False)]}})
    assert ok and ' ccd=False ' in lines[0]
    ok, lines = sc.config_lines('Phase', want, {'solver': {'cloths': [_cloth(STRAP_ASSETS[0], ccd=True)]}})
    assert not ok and 'ccd asked False, in force True' in lines[0]
    ok, lines = sc.config_lines('Phase', want, {'solver': {'cloths': [_cloth(STRAP_ASSETS[0])]}})
    assert not ok and 'ccd not held by the config' in lines[0]


def test_the_readback_fails_a_key_the_config_does_not_hold_and_a_strap_not_running():
    want = sc.strap_config({'stiffness_edge': 1.0, 'stiffness_bending': 0.2, 'stiffness_area': 1.0,
                            'anim_drive_stiffness': 0.05, 'anim_drive_damping': 1.0}, STRAP_ASSETS[:1])
    # a strap built to bend by elements: no setter writes their stiffness, so the asked value must be the built one
    elements = _cloth(STRAP_ASSETS[0], bending_element_stiffness=[0.5, 0.5], bending_spring_stiffness=None)
    del elements['bending_spring_stiffness']
    ok, lines = sc.config_lines('Grux', want, {'solver': {'cloths': [elements]}})
    assert not ok and 'stiffness_bending asked 0.2/0.2, but the strap bends by elements built at 0.5/0.5' in lines[0]
    assert 'anim_drive_stiffness not held by the config' in lines[0]
    built = _cloth(STRAP_ASSETS[0], bending_element_stiffness=[0.2, 0.2], bending_spring_stiffness=None,
                   anim_drive_stiffness=[0.05, 0.05], anim_drive_damping=[1.0, 1.0])
    del built['bending_spring_stiffness']
    assert sc.config_lines('Grux', want, {'solver': {'cloths': [built]}})[0]
    held = _cloth(STRAP_ASSETS[0], bending_spring_stiffness=[0.2, 0.2], anim_drive_stiffness=[0.05, 0.05],
                  anim_drive_damping=[1.0, 1.0])
    assert sc.config_lines('Grux', want, {'solver': {'cloths': [held]}})[0]
    # an older binary (no asset on its cloths) and no solver at all: unread is a failure, never a pass
    ok, lines = sc.config_lines('Grux', want, {'solver': {'cloths': [{'friction': 0.05}]}})
    assert not ok and 'rebuild the plugin' in lines[0]
    ok, lines = sc.config_lines('Grux', want, {})
    assert not ok and 'not in the solver' in lines[0]


def test_the_config_is_kept_across_a_rebuild_and_the_old_garment_key_is_refused():
    spec = _spec()
    cfg = {'gravity_scale': 2.0}
    rec = sc.record(spec, {'path': 'p', 'spec_digest': 'd'}, {}, True, 'why', cfg)
    assert rec['config'] == cfg and sc.config_of(rec) == cfg
    assert 'config' not in sc.record(spec, {'path': 'p', 'spec_digest': 'd'}, {}, True, 'why')
    with pytest.raises(ValueError):                    # a kept config naming a strap the rebuild no longer makes
        sc.record(spec, {'path': 'p', 'spec_digest': 'd'}, {}, True, 'why',
                  {'per_asset': {'MT_Strap_gone': {'friction': 0.2}}})
    with pytest.raises(ValueError, match=r'"garment" key: rename it to "config" \(secondary.strap_cloth.config'):
        sc.config_of({'garment': {'damping': 0.1}})
    assert sc.config_of(None) is None


def test_missing_frames_take_a_failed_first_frame_as_warm_up():
    samples = [{'k': 0, 'pen': {'ok': False, 'error': 'no cloth simulation data for asset 0 this frame'}},
               {'k': 1, 'pen': {}}, {'k': 2, 'pen': {}}]
    assert sc.missing_frames(samples, [(2,)]) == ([0], [1])
    samples[0]['pen'] = {'ok': False, 'error': 'something else'}
    assert sc.missing_frames(samples, [(2,)]) == ([], [0, 1])


def test_held_bones_and_the_editor_project_check():
    pts = box_strap(length=5.0)
    bones = ['a'] * 4 + ['b'] * 4 + ['c'] * 4
    assert sc.held_bones(pts[:8], pts, bones) == {'a': 4, 'b': 4}
    assert sc.held_bones([[50.0, 0.0, 0.0]], pts, bones) == {'?': 1}
    assert sc.same_project('C:/repo/', 'C:\\repo') and not sc.same_project('C:/other', 'C:/repo')
    assert not sc.same_project(None, 'C:/repo')


def test_section_rows_read_the_strap_section_of_each_frame():
    samples = [{'k': k, 'pen': {'sections': [
        {'asset': 'Grux_APEX', 'max_raw_cm': 9.0},
        {'asset': 'MT_Strap_loin_cloth_fr_l', 'held_max_raw_cm': 0.5 * k, 'held_worst': {'body_bone': 'thigh_l'},
         'held_inside': k, 'max_raw_cm': 1.0, 'over_tol_raw': 0}]}} for k in range(40)]
    rows = sc.section_rows(samples, 'MT_Strap_loin_cloth_fr_l', sc.frames_arg('27-36'))
    assert [r[0] for r in rows] == list(range(27, 37)) and rows[0][1:3] == (13.5, 'thigh_l')
    assert rows[0][5] is None                       # no free vertex tested: unmeasured, not 0
    samples[30]['pen']['sections'][1]['tested'] = 12
    assert sc.section_rows(samples, 'MT_Strap_loin_cloth_fr_l', {30})[0][4:6] == (12, 1.0)
    assert sc.frames_arg('5') == {5}


def test_strap_bones_and_thigh_radius_read_the_profile():
    prof = {'chains': [{'bones': ['belt', 'loin_cloth_fr_l_02', 'loin_cloth_fr_l_01', 'loin_cloth_bk_r_01']}],
            'colliders': {'fitted': {'thigh_l': {'radius_p50_cm': 14.73}, 'thigh_r': {'radius_p50_cm': 15.0}}}}
    assert sc.strap_bones(prof, 'loin_cloth_') == {'loin_cloth_bk_r': ['loin_cloth_bk_r_01'],
                                                   'loin_cloth_fr_l': ['loin_cloth_fr_l_01', 'loin_cloth_fr_l_02']}
    assert sc.thigh_radius_cm(prof) == 14.73
    assert sc.thigh_radius_cm({}) is None
