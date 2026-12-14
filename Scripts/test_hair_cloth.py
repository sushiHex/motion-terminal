"""The hair cloth's generic parts (hair_cloth.py): the entry, the anim drive model, the bodies, the section, the paint,
staleness, the review wiring and the measure. No editor."""
import copy
import json
import math
import os

import pytest

import dyn_hero
import hair_cloth as hc
import mocap_review
import review_session


def _phase():
    with open(os.path.join(dyn_hero.PROFILES, 'ParagonPhase.json'), encoding='utf-8') as f:
        return json.load(f)


def _with_entry(profile, **entry):
    p = copy.deepcopy(profile)
    p.setdefault('secondary', {})[hc.ENTRY] = dict({'chains': ['hair_strand1_01', 'hair_strand2_01']}, **entry)
    return p


def _hero(profile):
    return {'rig': 'ParagonPhase', 'short': 'Phase', 'mesh': profile['primary']['mesh'], 'profile': profile,
            'cloth_collision_asset': '/Game/MT/Phase/PA_MT_Phase_ClothCollision'}


# ---- the entry ---------------------------------------------------------------------------------------------------

def test_the_entry_fills_the_build_defaults_and_is_absent_without_one():
    p = _phase()
    assert hc.entry_of({'secondary': {}}) is None
    e = hc.entry_of(_with_entry(p))
    assert {k: e[k] for k in hc.BUILD_KEYS} == hc.BUILD_DEFAULTS
    assert hc.entry_of(_with_entry(p, band_cm=3.0))['band_cm'] == 3.0


@pytest.mark.parametrize('bad', [{'chains': []}, {'chains': ['a', 'a']}, {'band_cm': 0}, {'reach_cm': -1},
                                 {'dominance': 1.5}, {'enabled': 'yes'}, {'typo': 1},
                                 {'config': {'mass': 1.0}}, {'config': {'anim_drive_stiffness': 0.9}}])
def test_a_malformed_entry_is_refused(bad):
    with pytest.raises(ValueError):
        hc.entry_of(_with_entry(_phase(), **bad))


def test_hair_and_strap_cloth_both_enabled_are_refused():
    p = _with_entry(_phase(), enabled=True)
    p['secondary']['strap_cloth'] = {'enabled': True, 'mesh': '/Game/MT/Phase/SK_MT_Phase_StrapCloth'}
    with pytest.raises(ValueError, match='both enabled'):
        hc.entry_of(p)


def test_the_chains_come_from_the_profile_parts_and_an_unknown_one_is_refused():
    p = _with_entry(_phase())
    got = hc.chains_of(p, hc.entry_of(p))
    assert got['hair_strand1_01'] == ['hair_strand1_01', 'hair_strand1_02', 'hair_strand1_03', 'hair_strand1_04']
    p2 = _with_entry(_phase(), chains=['breast_l'])
    with pytest.raises(ValueError, match='not a simulated chain'):
        hc.chains_of(p2, hc.entry_of(p2))


# ---- the anim drive ------------------------------------------------------------------------------------------------

def test_the_drive_mapping_is_chaos_exponential_and_monotonic():
    dt = 1.0 / 60.0
    assert hc.drive_per_step(0.0, dt) == 0.0 and hc.drive_per_step(1.0, dt) == 1.0
    vals = [hc.drive_per_step(s / 20.0, dt) for s in range(21)]
    assert all(a < b for a, b in zip(vals, vals[1:]))
    # s 0.9 at 60 Hz: fit (1000^0.9 - 1) / 999 = 0.5007, per step 1 - 0.4993^2 = 0.7507
    assert abs(hc.drive_per_step(0.9, dt) - 0.7507) < 1e-3
    # the same decay per second whatever the step (the mapping's exponent is dt * 120)
    assert abs((1 - hc.drive_per_step(0.85, dt)) ** 2 - (1 - hc.drive_per_step(0.85, dt / 2)) ** 4) < 1e-9


def test_the_drive_stiffness_is_the_lowest_that_follows_the_chain_within_tolerance():
    s = hc.drive_stiffness()
    assert 0.8 <= s <= 1.0
    r = hc.drive_response(s)
    assert r['rms_cm'] + abs(r['sag_cm']) <= hc.DRIVE_TOL_CM
    if s > 0.8:
        lower = hc.drive_response(round(s - 0.01, 2))
        assert lower['rms_cm'] + abs(lower['sag_cm']) > hc.DRIVE_TOL_CM
    stiff = hc.drive_response(1.0)
    # at 1 the drive puts it on the target; what is left is the damping's finite-difference velocity, under 0.1 mm
    assert stiff['rms_cm'] < 0.01 and abs(stiff['sag_cm']) < 0.01


def test_the_run_time_config_takes_the_model_drive_unless_the_entry_sets_one():
    p = _phase()
    got = hc.config(hc.entry_of(_with_entry(p)))
    assert got == {'anim_drive_stiffness': hc.drive_stiffness(), 'anim_drive_damping': hc.DRIVE_DAMPING, 'ccd': False}
    mine = hc.config(hc.entry_of(_with_entry(p, config={'anim_drive_stiffness': 0.95, 'anim_drive_damping': 0.2,
                                                         'gravity_scale': 0.5, 'ccd': True})))
    assert mine == {'anim_drive_stiffness': 0.95, 'anim_drive_damping': 0.2, 'gravity_scale': 0.5, 'ccd': True}


def test_the_hair_asset_runs_without_continuous_collision_and_a_non_bool_ccd_is_refused():
    # CCD holds a free particle on its side of an arm its target passes through (hair_cloth.CCD): off for the hair
    # asset alone, through the per-asset config channel; the mesh-wide SetClothCollision is not touched
    assert hc.CCD is False and hc.config(hc.entry_of(_with_entry(_phase())))['ccd'] is False
    with pytest.raises(ValueError, match='true or false'):
        hc.entry_of(_with_entry(_phase(), config={'ccd': 0}))


# ---- the bodies ----------------------------------------------------------------------------------------------------

def _capsule_extent(els, axis):
    """The capsules' extent along a unit axis (bone space): their caps included."""
    import collider_autofit as af
    lo, hi = math.inf, -math.inf
    for e in els:
        ax = af.qrot(e['rotation_xyzw'], [0.0, 0.0, 1.0])
        for sgn in (-1, 1):
            end = af.add(e['center'], af.scale(ax, sgn * e['length_cm'] / 2.0))
            x = af.dot(end, axis)
            lo, hi = min(lo, x - e['radius_cm']), max(hi, x + e['radius_cm'])
    return hi - lo


def test_a_box_becomes_capsules_that_span_it_on_every_axis():
    loc = {'translation': [1.0, 2.0, 3.0], 'rotation_xyzw': [0.0, 0.0, 0.0, 1.0], 'extents_cm': [12.53, 10.82, 8.54]}
    els = hc.box_capsules(loc, 'hand_l')
    assert len(els) == 2 and all(abs(e['radius_cm'] - 4.27) < 1e-9 for e in els)
    for axis, want in (([1.0, 0, 0], 12.53), ([0, 1.0, 0], 10.82), ([0, 0, 1.0], 8.54)):
        assert abs(_capsule_extent(els, axis) - want) < 1e-3
    one = hc.box_capsules(dict(loc, extents_cm=[10.0, 4.0, 4.0]), 'x')
    assert len(one) == 1 and abs(one[0]['length_cm'] - 6.0) < 1e-9


def test_the_bodies_are_the_profiles_arm_capsules_and_hand_boxes():
    spec = hc.bodies_spec(_phase())
    bones = [b['bone'] for b in spec['bodies']]
    assert bones == ['upperarm_l', 'lowerarm_l', 'hand_l', 'upperarm_r', 'lowerarm_r', 'hand_r']
    by = {b['bone']: b for b in spec['bodies']}
    assert [e['radius_cm'] for e in by['upperarm_l']['elements']] == [6.0]
    assert all(e['from'].startswith('box:hand_l') for e in by['hand_l']['elements'])
    assert spec['kinematic'] == bones and spec['constraints'] == []


def test_a_missing_arm_collider_is_refused():
    p = _phase()
    p['colliders']['shapes'] = [s for s in p['colliders']['shapes'] if s.get('owner') != 'lowerarm_r']
    with pytest.raises(ValueError, match='lowerarm_r'):
        hc.bodies_spec(p)


# ---- the section ---------------------------------------------------------------------------------------------------

def _sec(i, picked, vertices, deg=0, cloth=''):
    return {'section': i, 'material_slot': 'm%d' % i, 'picked': picked, 'vertices': vertices,
            'degenerate_triangles': deg, 'cloth_asset': cloth}


def test_the_hair_section_is_split_only_when_it_holds_more_than_the_hair():
    whole = hc.hair_section({'sections': [_sec(0, 0, 10), _sec(9, 500, 500)]}, 0.5)
    assert whole['section'] == 9 and not whole['split']
    assert hc.hair_section({'sections': [_sec(9, 400, 500)]}, 0.5)['split']
    with pytest.raises(ValueError, match='degenerate'):
        # a split carries degenerate triangles along (SplitSection moves every all-hair polygon): refused
        hc.hair_section({'sections': [_sec(9, 400, 500, deg=2)]}, 0.5)
    with pytest.raises(ValueError, match='2 sections'):
        hc.hair_section({'sections': [_sec(8, 5, 9), _sec(9, 5, 9)]}, 0.5)
    with pytest.raises(ValueError, match='already carries'):
        hc.hair_section({'sections': [_sec(9, 5, 9, cloth='X')]}, 0.5)


# ---- the paint -----------------------------------------------------------------------------------------------------

def _sheet():
    """A flat sheet 18 cm wide hanging 60 cm along -Z from a chain line down its middle."""
    lines = {'c': [[0.0, 0.0, 0.0], [0.0, 0.0, -30.0], [0.0, 0.0, -60.0]]}
    pts = [[float(x), 0.0, -float(z)] for z in range(0, 61, 2) for x in range(-9, 10)]
    return lines, pts


def test_the_paint_holds_the_root_and_the_centre_and_frees_the_outer_edge():
    lines, pts = _sheet()
    e = dict(hc.BUILD_DEFAULTS, band_cm=4.0, hem_cm=0.0)
    md, where = hc.plan_paint(pts, lines, e)
    by = {(p[0], p[2]): m for p, m in zip(pts, md)}
    assert all(by[(x, -z)] == 0.0 for x in range(-9, 10) for z in range(0, 13, 2))       # the root
    assert all(by[(x, -z)] == 0.0 for x in range(-5, 6) for z in range(0, 61, 2))        # inside the band, the hem too
    assert by[(9.0, -40.0)] == e['reach_cm'] and by[(-9.0, -40.0)] == e['reach_cm']      # the edge
    assert 0.0 < by[(7.0, -40.0)] < by[(8.0, -40.0)] < by[(9.0, -40.0)]                  # rising to it
    assert 0.0 < by[(9.0, -14.0)] < by[(9.0, -20.0)]                                     # eased in from the root
    assert where['free'] + where['kinematic'] == len(pts) and where['max_cm'] == e['reach_cm']
    assert where['half_width_cm'] == {'c': 9.0}
    assert hc.paint_gaps(md, pts, lines, e) == []


def test_the_hem_is_free_across_the_whole_width_and_the_root_and_centre_above_it_stay_held():
    lines, pts = _sheet()
    e = dict(hc.BUILD_DEFAULTS, band_cm=4.0, hem_cm=6.0)
    md, _w = hc.plan_paint(pts, lines, e)
    by = {(p[0], p[2]): m for p, m in zip(pts, md)}
    assert all(by[(x, -60.0)] == e['reach_cm'] for x in range(-9, 10))                    # the tip end, fully free
    assert all(0.0 < by[(0.0, -z)] < by[(0.0, -z - 2)] for z in (56, 58))                # rising down to it
    assert all(by[(x, -z)] == 0.0 for x in range(-5, 6) for z in range(0, 55, 2))        # the centre above it held
    assert all(by[(x, -z)] == 0.0 for x in range(-9, 10) for z in range(0, 13, 2))       # the root
    assert hc.paint_gaps(md, pts, lines, e) == []
    # the defaults free the hem and a wider side band than the w30 paint (4 cm, no hem)
    assert hc.BUILD_DEFAULTS['hem_cm'] > 0 and hc.BUILD_DEFAULTS['band_cm'] > 4.0


def test_a_free_particle_under_the_floor_gets_the_floor_and_a_held_one_stays_zero():
    # (chain, s, d): a sheet 10 cm wide either side; band 4 -> the band starts 6 cm out
    where = [(0, 40.0, 10.0), (0, 40.0, 6.1), (0, 40.0, 6.0), (0, 40.0, 0.0), (0, 12.25, 10.0), (0, 12.0, 10.0)]
    e = dict(hc.BUILD_DEFAULTS, band_cm=4.0, hem_cm=0.0)
    md, _w = hc.paint_of(where, e)
    assert md[0] == e['reach_cm']
    assert md[1] == hc.MIN_FREE_CM            # 8 x 0.1 / 4 = 0.2 cm computed: in the free region, so the floor
    assert md[2] == 0.0 and md[3] == 0.0      # on the band's inner line and the centre: held
    assert md[4] == hc.MIN_FREE_CM            # just past the root pin: 8 x 0.25 / 8 = 0.25 cm, the floor
    assert md[5] == 0.0                       # at the root pin: held



def test_paint_gaps_name_a_free_root_an_overreach_and_a_sheet_all_free():
    lines, pts = _sheet()
    e = dict(hc.BUILD_DEFAULTS)
    md, _w = hc.plan_paint(pts, lines, e)
    root = md[:]
    root[pts.index([9.0, 0.0, -2.0])] = 3.0
    assert any('from its root' in g for g in hc.paint_gaps(root, pts, lines, e))
    far = md[:]
    far[pts.index([9.0, 0.0, -40.0])] = 20.0
    assert any('reaches' in g for g in hc.paint_gaps(far, pts, lines, e))
    assert any('band is either missing' in g for g in hc.paint_gaps([1.0] * len(pts), pts, lines, e))
    # a second sheet left wholly held is named, though the two together hold some and free some
    two = dict(lines, d=[[100.0, 0.0, 0.0], [100.0, 0.0, -60.0]])
    pts2 = pts + [[p[0] + 100.0, p[1], p[2]] for p in pts]
    assert any('the d sheet' in g for g in hc.paint_gaps(md + [0.0] * len(pts), pts2, two, e))
    assert hc.paint_gaps(md + md, pts2, two, e) == []


# ---- staleness and the record ------------------------------------------------------------------------------------

def test_the_build_key_holds_what_the_build_reads_and_not_the_run_time_settings():
    p = _with_entry(_phase(), enabled=True)
    h = _hero(p)
    base = hc.request_digest(h, hc.entry_of(p))
    for k, v in (('enabled', False), ('config', {'gravity_scale': 0.5}), ('why', 'x')):
        q = copy.deepcopy(p)
        q['secondary'][hc.ENTRY][k] = v
        assert hc.request_digest(_hero(q), hc.entry_of(q)) == base, k
    q = copy.deepcopy(p)
    q['secondary'][hc.ENTRY]['band_cm'] = 3.0
    assert hc.request_digest(_hero(q), hc.entry_of(q)) != base
    q = copy.deepcopy(p)
    next(s for s in q['colliders']['shapes'] if s.get('name') == 'upperarm_l')['local']['radius_cm'] = 7.0
    assert hc.request_digest(_hero(q), hc.entry_of(q)) != base


def test_stale_reads_the_record_and_the_assets_on_disk(monkeypatch):
    p = _with_entry(_phase(), enabled=True)
    h = _hero(p)
    rec = {'request_digest': hc.request_digest(h, hc.entry_of(p)), 'mesh': hc.duplicate_path('Phase'),
           'bodies_path': hc.bodies_path('Phase')}
    monkeypatch.setattr(hc, 'load_record', lambda rig: None)
    assert 'no build record' in hc.stale(h, exists=lambda path: True)
    monkeypatch.setattr(hc, 'load_record', lambda rig: dict(rec))
    assert hc.stale(h, exists=lambda path: True) is None
    assert 'missing' in hc.stale(h, exists=lambda path: path != rec['mesh'])
    monkeypatch.setattr(hc, 'load_record', lambda rig: dict(rec, request_digest='old'))
    assert 'changed' in hc.stale(h, exists=lambda path: True)
    assert hc.stale(_hero(_phase())) is None or hc.entry_of(_phase()) is not None


def test_the_review_session_builds_a_stale_hair_cloth_before_the_reference_renders():
    p = _with_entry(_phase(), enabled=True)
    steps = review_session.plan([('b', 1, 'c')], {'b': ['ParagonPhase']}, {'ParagonPhase': p}, 'tag',
                                hair=['ParagonPhase'])
    names = [s[0] for s in steps]
    assert names.index('hair') < names.index('reference') and names.index('bake') < names.index('hair')
    assert steps[names.index('hair')][2] == ['hair_cloth.py', '--hero', 'ParagonPhase', '--build']
    fresh = review_session.plan([('b', 1, 'c')], {'b': ['ParagonPhase']}, {'ParagonPhase': p}, 'tag')
    assert 'hair' not in [s[0] for s in fresh]


# ---- the review's cloth set-up -----------------------------------------------------------------------------------

def test_a_hero_without_clothing_gets_the_cloth_set_up_for_its_hair_duplicate_with_no_source():
    p = _with_entry(_phase(), enabled=True)
    h = _hero(p)
    assert not p['stock']['clothing_assets']
    assert mocap_review.cloth_spec(p, h, True, mesh=hc.duplicate_path('Phase')) is None
    got = mocap_review.cloth_spec(p, h, True, mesh=hc.duplicate_path('Phase'), hair=True)
    assert got is not None and got['collision_asset'] is None
    assert mocap_review.cloth_spec(p, h, False, hair=True) is None
    assert mocap_review.pen_spec(p) is None and mocap_review.pen_spec(p, True, hair=True)['particles'] is True


def test_the_collision_plan_leaves_the_hair_asset_alone():
    p = _with_entry(_phase(), enabled=True)
    back = {'assets': [{'name': hc.ASSET, 'physics_asset': hc.bodies_path('Phase') + '.X'}]}
    plan, changes, restore = mocap_review.collision_plan(p, {'collision_asset': None}, back, hc.duplicate_path('Phase'),
                                                         '/Game/MT/Phase/PA_MT_Phase_ClothCollision', None, 'asset',
                                                         exclude=[hc.ASSET])
    assert plan['path'] == 'none' and changes == {} and restore == {}


def test_collision_gaps_want_the_built_bodies_all_mapped():
    rec = {'asset': hc.ASSET, 'bodies_path': hc.bodies_path('Phase')}
    good = {'name': hc.ASSET, 'physics_asset': rec['bodies_path'] + '.PA', 'bodies': 6, 'mapped_bodies': 6,
            'shapes': 8, 'mapped_shapes': 8}
    assert hc.collision_gaps({'assets': [good]}, rec) == []
    assert hc.collision_gaps({'assets': []}, rec)
    assert hc.collision_gaps({'assets': [dict(good, mapped_shapes=7)]}, rec)
    assert hc.collision_gaps({'assets': [dict(good, physics_asset='/Game/Other')]}, rec)


# ---- the measure ---------------------------------------------------------------------------------------------------

def test_independence_reads_identical_tips_as_one_and_steady_separation_as_no_spread():
    head = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]
    t1 = [[math.sin(k / 3.0) * 10, 0.0, 0.0] for k in range(40)]
    t2 = [[x + 5.0, 0.0, 0.0] for x, _y, _z in t1]
    got = hc.independence(t1, t2, [head] * 40)
    assert got['corr'] == 1.0 and got['spread_cm'] == 0.0 and got['mean_cm'] == 5.0
    t3 = [[0.0, math.cos(k / 2.0) * 10, 0.0] for k in range(40)]
    assert abs(hc.independence(t1, t3, [head] * 40)['corr']) < 0.5


def test_the_measure_reads_edge_depth_cloth_against_chain_and_the_first_frames():
    rec = {'asset': hc.ASSET, 'head': 'head', 'tails': {'a': ['a', [0.0, 0.0, -1.0]], 'b': ['b', [0.0, 0.0, -1.0]]},
           'chains': {'a': ['a'], 'b': ['b']},
           'bodies': {'bodies': [{'bone': 'arm', 'role': 'upperarm_l', 'elements': [
               {'type': 'capsule', 'center': [0.0, 0.0, 0.0], 'rotation_xyzw': [0.0, 0.0, 0.0, 1.0],
                'radius_cm': 5.0, 'length_cm': 10.0}]}]},
           'where': {'roots': ['a', 'b'], 'chain': [0, 1], 's': [50.0, 50.0]}}
    ident = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]
    rows = []
    for k in range(20):
        # particle 0 skinned 3 cm inside the arm, the cloth holds it on the surface; particle 1 far away
        anim = [2.0, 0.0, 0.0, 100.0, 0.0, 0.0]
        sim = [5.0 + (4.0 if k == 0 else 0.0), 0.0, 0.0, 100.0, 0.0, 0.0]
        rows.append({'k': k, 'tm': {'arm': ident, 'head': ident, 'a': ident, 'b': [100.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]},
                     'cloth_state': {'assets': [{'name': hc.ASSET, 'xyz': anim, 'sim_xyz': sim,
                                                 'max_distance': [8.0, 8.0]}]}})
    got = hc.measure(rows, rec)
    assert got['chain']['arm']['max_cm'] == 3.0 and got['chain']['arm']['deep_frames'] == 20
    assert got['cloth']['arm']['max_cm'] == 0.0 and got['cloth']['arm']['deep_frames'] == 0
    assert got['first']['jump_cm'][0] == 7.0 and got['first']['rest_jump_max'] == 3.0
    assert got['clip'] == {'jump_max_cm': 7.0, 'jump_max_k': 0}
    assert got['over']['frames'] == 0                      # 7 cm off with 8 cm painted: within it
    assert set(got['tips']) == {'bone', 'chain', 'cloth'}
    lines = hc.measure_lines('Phase', 'x', got)
    first = next(x for x in lines if 'first frames' in x)
    assert 'max' not in first and '[7.0, 3.0, 3.0, 3.0]' in first     # the first frames' line holds those frames only
    assert any('whole clip jump from target max 7.0 cm (k=0)' in x for x in lines)
    assert any('past max distance' in x and ': 0 frames' in x for x in lines)
    # dragged: particle 0 held 30 cm off its target from frame 12 on, with 8 cm painted
    dragged = copy.deepcopy(rows)
    for r in dragged[12:]:
        r['cloth_state']['assets'][0]['sim_xyz'] = [32.0, 0.0, 0.0, 100.0, 0.0, 0.0]
    d = hc.measure(dragged, rec)['over']
    assert d == {'frames': 8, 'max_cm': 22.0, 'max_k': 12, 'particle': 0, 'max_distance_cm': 8.0, 'last_count': 1}
    assert any('8 frames, worst 22.00 cm past (k=12, particle 0, painted 8.0 cm), 1 particles at the last frame' in x
               for x in hc.measure_lines('Phase', 'x', hc.measure(dragged, rec)))
    assert hc.measure([{'k': 0, 'tm': {}}], rec) is None
    other = dict(rec, where=dict(rec['where'], s=[50.0, 50.0, 50.0], chain=[0, 1, 1]))
    with pytest.raises(ValueError, match='another build'):
        hc.measure(rows, other)
    assert 'render with --cloth-particles' in hc.measure_lines('Phase', 'x', None)[0]


# ---- the retarget stage's key ------------------------------------------------------------------------------------

def test_the_retarget_stage_key_does_not_reach_the_hair_cloth():
    import mocap_intake
    code, names = mocap_intake.retarget_code()
    assert not any(str(f).startswith('hair_cloth') for f in code)
    assert hc.ENTRY not in names
    # the profile with the entry reads the same as without it: adding, changing or removing secondary.hair_cloth
    # re-runs no retarget (an `overrides` entry would: the walk reaches the whole overrides dict, so there is none)
    p = _phase()
    assert p['secondary'].get(hc.ENTRY), 'the test wants the shipped entry'
    bare = copy.deepcopy(p)
    del bare['secondary'][hc.ENTRY]
    other = _with_entry(p, enabled=False, band_cm=3.0)
    assert mocap_intake.profile_reads(p, names) == mocap_intake.profile_reads(bare, names) \
        == mocap_intake.profile_reads(other, names)
    assert not any(k.startswith('secondary.' + hc.ENTRY) for k in p.get('overrides') or {})
