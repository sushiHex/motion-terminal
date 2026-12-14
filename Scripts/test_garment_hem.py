import math

import pytest

import garment_hem as gh

IDQ = [0.0, 0.0, 0.0, 1.0]
REF = {'root': [0.0, 0.0, 0.0] + IDQ, 'pelvis': [0.0, 0.0, 100.0] + IDQ,
       'thigh_l': [8.0, 0.0, 100.0] + IDQ, 'calf_l': [8.0, 0.0, 55.0] + IDQ, 'foot_l': [8.0, 0.0, 10.0] + IDQ,
       'ball_l': [8.0, 10.0, 5.0] + IDQ,
       'thigh_r': [-8.0, 0.0, 100.0] + IDQ, 'calf_r': [-8.0, 0.0, 55.0] + IDQ, 'foot_r': [-8.0, 0.0, 10.0] + IDQ,
       'ball_r': [-8.0, 10.0, 5.0] + IDQ}
PARENTS = {'root': None, 'pelvis': 'root', 'thigh_l': 'pelvis', 'calf_l': 'thigh_l', 'foot_l': 'calf_l',
           'ball_l': 'foot_l', 'thigh_r': 'pelvis', 'calf_r': 'thigh_r', 'foot_r': 'calf_r', 'ball_r': 'foot_r'}
ROLES = {k: k for k in ('pelvis', 'thigh_l', 'calf_l', 'foot_l', 'ball_l', 'thigh_r', 'calf_r', 'foot_r', 'ball_r')}
ENTRY = {'garment_slots': ['shorts'], 'min_deg': -20, 'max_deg': 20, 'step_deg': 10, 'clear_cm': 0.2,
         'falloff_cm': 2.0}


def profile(entry=ENTRY, roles=ROLES):
    return {'rig': 'Test', 'roles': dict(roles), 'secondary': {'garment_hem': dict(entry)} if entry else {}}


def tube(x, z0, z1, radius, weights, rings=9, segs=12):
    """A tube around the vertical line at x from z0 down to z1: (xyz, w, tris)."""
    xyz, w, tris = [], [], []
    for i in range(rings):
        z = z0 + (z1 - z0) * i / (rings - 1)
        for j in range(segs):
            a = 2 * math.pi * j / segs
            xyz.append([x + radius * math.cos(a), radius * math.sin(a), z])
            w.append(dict(weights))
    for i in range(rings - 1):
        for j in range(segs):
            a, b = i * segs + j, i * segs + (j + 1) % segs
            c, d = a + segs, b + segs
            tris += [[a, b, d], [a, d, c]]
    return xyz, w, tris


def record():
    """Skin around each thigh (all on the thigh) under shorts riding half the pelvis and half the thigh: the thigh's
    swing draws its skin through the shorts."""
    secs = []
    for side, x in (('l', 8.0), ('r', -8.0)):
        sx, sw, st = tube(x, 95.0, 75.0, 4.0, {'thigh_' + side: 1.0})
        secs.append({'section': 0, 'slot': 'body', 'xyz': sx, 'w': sw, 'tris': st})
        gx, gw, gt = tube(x, 99.0, 80.0, 4.5, {'pelvis': 0.5, 'thigh_' + side: 0.5})
        secs.append({'section': 1, 'slot': 'shorts', 'xyz': gx, 'w': gw, 'tris': gt})
    return {'rig': 'Test', 'mesh': '/Game/T/SK', 'ref_tms': REF, 'parents': PARENTS, 'sections': secs}


# ---- the profile entry and the grid --------------------------------------------------------------------------------

def test_the_entry_is_filled_with_defaults_and_refused_when_wrong():
    assert gh.entry_of(profile(None)) is None
    e = gh.entry_of(profile({'garment_slots': ['shorts']}))
    assert e['step_deg'] == gh.DEFAULTS['step_deg'] and e['garment_slots'] == ['shorts']
    for bad in ({'min_deg': -20}, {'garment_slots': []}, {'garment_slots': 'shorts'},
                dict(ENTRY, step_deg=0), dict(ENTRY, min_deg=5), dict(ENTRY, clear_cm=-1), dict(ENTRY, max_deg=True),
                dict(ENTRY, min_deg=-150, max_deg=150, step_deg=5)):
        with pytest.raises(ValueError):
            gh.entry_of(profile(bad))


def test_rungs_run_through_zero_and_weights_blend_the_two_neighbours():
    degs = gh.rung_degs({'min_deg': -25, 'max_deg': 30, 'step_deg': 10})
    assert degs == [-20.0, -10.0, 0.0, 10.0, 20.0, 30.0]
    assert gh.rung_weights(degs, 15.0) == pytest.approx({3: 0.5, 4: 0.5})
    assert gh.rung_weights(degs, -99) == {0: 1.0} and gh.rung_weights(degs, 99) == {5: 1.0}


def test_node_weights_are_multilinear_over_the_grid_and_sum_to_one():
    d = [[-10.0, 0.0, 10.0], [0.0, 20.0]]
    assert gh.grid(d) == [(0, 0), (0, 1), (1, 0), (1, 1), (2, 0), (2, 1)]
    w = gh.node_weights(d, [5.0, 15.0])
    assert w == pytest.approx({(1, 0): 0.125, (1, 1): 0.375, (2, 0): 0.125, (2, 1): 0.375})
    assert sum(w.values()) == pytest.approx(1.0)


def test_limbs_come_from_the_roles_and_a_missing_role_is_refused():
    ls = gh.limbs(profile())
    assert [(l['side'], l['limb'], l['child'], l['parent']) for l in ls] == [
        ('l', 'thigh_l', 'calf_l', 'pelvis'), ('r', 'thigh_r', 'calf_r', 'pelvis')]
    with pytest.raises(ValueError, match='ball_r'):
        gh.limbs(profile(roles={k: v for k, v in ROLES.items() if k != 'ball_r'}))


# ---- the pose ------------------------------------------------------------------------------------------------------

def test_a_node_pose_swings_the_limb_forward_and_its_angle_reads_back():
    ls = gh.limbs(profile())
    frames = [gh.limb_frame(l, REF) for l in ls]
    tms = gh.canonical_tms(REF, PARENTS, ls, frames, [30.0, -15.0])
    assert tms['calf_l'][1] > 20.0 and tms['calf_r'][1] < -10.0           # forward is +y (foot to ball)
    assert tms['thigh_l'][:3] == pytest.approx(REF['thigh_l'][:3])        # turned at its joint
    assert gh.limb_angle(frames[0], ls[0], tms) == pytest.approx(30.0, abs=1e-6)
    assert gh.limb_angle(frames[1], ls[1], tms) == pytest.approx(-15.0, abs=1e-6)
    assert gh.limb_angle(frames[0], ls[0], {'pelvis': REF['pelvis']}) is None


def test_bones_the_samples_lack_are_carried_from_their_posed_ancestor():
    ls = gh.limbs(profile())
    tms = gh.canonical_tms(REF, PARENTS, ls, [gh.limb_frame(l, REF) for l in ls], [40.0, 0.0])
    have = {b: tms[b] for b in ('root', 'pelvis', 'thigh_l', 'thigh_r')}
    got, carried = gh.fill_tms(have, REF, PARENTS, ['ball_l', 'calf_r'])
    assert carried == ['ball_l', 'calf_l', 'calf_r', 'foot_l']
    assert got['ball_l'] == pytest.approx(tms['ball_l'], abs=1e-9)
    with pytest.raises(ValueError):
        gh.fill_tms({}, REF, PARENTS, ['calf_l'])


def test_a_pre_skin_offset_pushed_through_the_inverse_skin_matrix_lands_where_asked():
    ls = gh.limbs(profile())
    tms = gh.canonical_tms(REF, PARENTS, ls, [gh.limb_frame(l, REF) for l in ls], [35.0, 0.0])
    v = {'id': (0, 0), 'p': [12.0, 0.0, 85.0], 'w': {'pelvis': 0.3, 'thigh_l': 0.7}}
    before = gh.Posed([v], REF, tms).p[(0, 0)]
    posed = gh.Posed([v], REF, tms)
    short = [((9, 9), 0.8, ((0, 0), (0, 0), (0, 0)), [0.0, 0.6, 0.8], 0.5)]
    offs = gh.push({}, short, posed)
    after = gh.Posed([v], REF, tms, offs).p[(0, 0)]
    assert [a - b for a, b in zip(after, before)] == pytest.approx([0.0, 0.48, 0.64], abs=1e-9)


def test_a_ray_from_the_axis_finds_the_garment_over_a_vertex():
    _x, _w, gt = tube(0.0, 100.0, 80.0, 5.0, {'pelvis': 1.0})
    pos = {(0, i): p for i, p in enumerate(_x)}
    cov = gh.Cover([tuple((0, i) for i in t) for t in gt], pos, [0.0, 0.0, 100.0], [0.0, 0.0, -1.0])
    gap, _k, ray = cov.cast([0.0, 4.0, 90.0])
    assert gap == pytest.approx(1.0, abs=1e-6) and ray == pytest.approx([0, 1, 0])
    assert cov.cast([0.0, 6.0, 90.0])[0] < 0                        # outside it: drawn through
    assert cov.cast([0.0, 4.0, 70.0]) is None                       # below the hem: nothing over it


# ---- the plan ------------------------------------------------------------------------------------------------------

def test_the_garment_is_named_by_slot_and_the_skin_it_covers_is_found():
    ls = gh.limbs(profile())
    got = gh.classify(record(), ls, REF, PARENTS, ['shorts'])
    assert got['garment'] == [1] and got['under'] == [0]
    with pytest.raises(ValueError, match='garment slots'):
        gh.classify(record(), ls, REF, PARENTS, ['skirt'])


@pytest.fixture(scope='module')
def spec():
    return gh.plan(record(), profile())


def test_the_plan_clears_every_node_and_every_cell_centre(spec):
    swung = [r for r in spec['table'] if r['before']['poking']]
    assert swung, 'the swing must draw the skin through the shorts before the corrective'
    assert all(r['after']['poking'] == 0 for r in spec['table'])
    assert all(c['after']['poking'] == 0 for c in spec['centres'])
    rest = [r for r in spec['table'] if r['degs'] == [0.0, 0.0]][0]
    assert rest['before']['short'] == 0 and rest['pushed'] == 0       # nothing drawn at the reference pose
    assert max(r['max_offset_cm'] for r in spec['table']) <= gh.PUSH_MAX_CM + 1e-9


def test_the_spec_draws_only_garment_vertices_one_set_per_node_with_an_offset(spec):
    rec = record()
    assert all(rec['sections'][g[0]]['slot'] == 'shorts' for g in spec['ids'])
    assert len(spec['positions']) == len(spec['ids']) == len({tuple(p) for p in spec['positions']})
    assert len({s['set'] for s in spec['sets']}) == len(spec['sets']) < len(spec['table'])
    assert all(len(s['offsets']) == len(spec['ids']) for s in spec['sets'])
    assert spec['bones'] == ['calf_l', 'calf_r', 'pelvis', 'thigh_l', 'thigh_r']


def test_the_driver_weighs_the_nodes_around_the_pose_and_the_measure_sees_it_cleared(spec):
    rec, prof = record(), profile()
    ls = gh.limbs(prof)
    tms = gh.canonical_tms(REF, PARENTS, ls, [gh.limb_frame(l, REF) for l in ls], [15.0, -5.0])
    fw = gh.frame_weights(spec, tms)
    assert fw['degs'] == pytest.approx({'l': 15.0, 'r': -5.0}, abs=1e-3)
    assert sum(fw['weights']) <= 1.0 + 1e-6 and fw['sets'] == [s['set'] for s in spec['sets']]
    assert gh.frame_weights(spec, {'pelvis': REF['pelvis']}) is None
    got = gh.measure_frames(rec, spec, prof, [(0, {b: tms[b] for b in ('root', 'pelvis', 'thigh_l', 'thigh_r')})])
    assert got[0]['l']['before']['poking'] > 0 and got[0]['l']['after']['poking'] == 0
    assert 'calf_l' in got[0]['carried']
    lines = gh.measure_lines('Test', 'take', got)
    assert lines[0].startswith('GARMENT_HEM Test take l: skin through the garment on 1 of 1 frames')


def test_a_position_shared_with_another_section_is_refused():
    rec = record()
    rec['sections'].append({'section': 2, 'slot': 'trim', 'xyz': [rec['sections'][1]['xyz'][-1]],
                            'w': [{'pelvis': 1.0}], 'tris': []})
    clash = gh.matched_elsewhere({'garment': [1], 'positions': [rec['sections'][1]['xyz'][-1]]},
                                 gh.vertices(rec)[0])
    assert clash and clash[0][1] == 2


# ---- the probe's read ----------------------------------------------------------------------------------------------

def test_the_probe_read_becomes_a_record_and_partial_weights_are_refused():
    got = {'sections': [{'section': 3, 'slot': 'shorts', 'material': '/Game/M', 'verts': [
        [10, [1.0, 2.0, 3.0], {'pelvis': 0.5, 'thigh_l': 0.5}, 'pelvis'],
        [12, [1.0, 2.0, 4.0], {'thigh_l': 1.0}, 'thigh_l'],
        [15, [2.0, 2.0, 4.0], {'thigh_l': 1.0}, 'thigh_l']], 'tris': ['10,12,15']}]}
    rec = gh.build_record(got, 'Test', '/Game/T/SK', REF, PARENTS)
    s = rec['sections'][0]
    assert s['vertex'] == [10, 12, 15] and s['tris'] == [[0, 1, 2]] and s['w'][0] == {'pelvis': 0.5, 'thigh_l': 0.5}
    got['sections'][0]['verts'][1][2] = {'thigh_l': 0.6}
    with pytest.raises(ValueError, match='not all on the probed bones'):
        gh.build_record(got, 'Test', '/Game/T/SK', REF, PARENTS)


def test_the_probe_reads_the_limbs_their_parent_and_every_bone_near_them():
    prof = profile()
    boxes = gh.probe_boxes(prof, REF)
    assert len(boxes) == 2 and boxes[0][2] <= 55.0 - gh.REACH_PAD_CM and boxes[0][5] >= 100.0 + gh.REACH_ABOVE_CM
    bones = gh.probe_bones(PARENTS)
    assert bones == sorted(PARENTS)


def test_a_review_asks_for_the_plan_of_this_record_and_entry(tmp_path, monkeypatch):
    monkeypatch.setattr(gh, 'record_path', lambda rig: str(tmp_path / ('hem_%s.json' % rig)))
    monkeypatch.setattr(gh, 'spec_path', lambda rig: str(tmp_path / ('hem_spec_%s.json' % rig)))
    hero = {'rig': 'Test', 'mesh': '/Game/T/SK', 'profile': profile()}
    assert gh.spec_for(dict(hero, profile=profile(None))) is None
    with pytest.raises(ValueError, match='--build'):
        gh.spec_for(hero)
    import json
    rec = record()
    (tmp_path / 'hem_Test.json').write_text(json.dumps(rec))
    (tmp_path / 'hem_spec_Test.json').write_text(json.dumps({'digest': gh.digest(rec, gh.entry_of(profile()))}))
    assert gh.spec_for(hero)['digest']
    with pytest.raises(ValueError, match='stale'):
        gh.spec_for(dict(hero, profile=profile(dict(ENTRY, clear_cm=0.5))))
