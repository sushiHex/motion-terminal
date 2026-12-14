"""collider_autofit on a synthetic biped (component space: +X left, +Y forward, +Z up), plus its quaternion helpers."""
import math

import pytest

import collider_autofit as af

ID = [0.0, 0.0, 0.0, 1.0]


def _close(a, b, tol=1e-6):
    return all(abs(x - y) < tol for x, y in zip(a, b))


def test_quaternion_helpers_round_trip():
    x, y, z = [0, 1, 0], [-1, 0, 0], [0, 0, 1]                  # 90 deg yaw
    q = af.q_from_axes(x, y, z)
    assert _close(af.qrot(q, [1, 0, 0]), x) and _close(af.qrot(q, [0, 1, 0]), y)
    d = af.unit([1, 2, 3])
    assert _close(af.qrot(af.q_z_to(d), [0, 0, 1]), d)
    owner = {'translation': [10, 0, 0], 'rotation_xyzw': q}
    pos, rot = af.to_local(owner, [10, 5, 0], q)
    assert _close(pos, [5, 0, 0]) and _close(af.qrot(rot, [1, 0, 0]), [1, 0, 0])


ROLES = {'pelvis': 'pelvis', 'spine': ['spine_01', 'spine_02'], 'neck': 'neck_01', 'head': 'head',
         'thigh_l': 'thigh_l', 'thigh_r': 'thigh_r', 'calf_l': 'calf_l', 'calf_r': 'calf_r', 'foot_l': 'foot_l',
         'foot_r': 'foot_r', 'ball_l': 'ball_l', 'ball_r': 'ball_r'}
REF = {'pelvis': [0, 0, 100], 'spine_01': [0, 0, 115], 'spine_02': [0, 0, 135], 'neck_01': [0, 0, 155],
       'head': [0, 0, 165], 'thigh_l': [10, 0, 95], 'thigh_r': [-10, 0, 95], 'calf_l': [10, 0, 50],
       'calf_r': [-10, 0, 50], 'foot_l': [10, 0, 8], 'foot_r': [-10, 0, 8], 'ball_l': [10, 15, 2],
       'ball_r': [-10, 15, 2],
       # a strip hanging down the front of the chest: 20.6 cm from the spine axis, so 4.6 cm outside a 16 cm capsule
       # (15 + margin), inside particle + rest margin (6 cm): it rests against the torso
       'strip_01': [5, 18, 150], 'strip_02': [5, 20, 138], 'strip_03': [5, 20, 126],
       # a cape far behind the body
       'cape_01': [0, -40, 150], 'cape_02': [0, -42, 130]}
CHAINS = [{'root': 'strip_01', 'bones': ['strip_01', 'strip_02', 'strip_03']},
          {'root': 'cape_01', 'bones': ['cape_01', 'cape_02']}]


def _hier():
    pairs = [('pelvis', None), ('spine_01', 'pelvis'), ('spine_02', 'spine_01'), ('neck_01', 'spine_02'),
             ('head', 'neck_01'), ('spine_02_twist', 'spine_02'), ('strip_01', 'spine_02'), ('strip_02', 'strip_01'),
             ('strip_03', 'strip_02'), ('cape_01', 'spine_02'), ('cape_02', 'cape_01')]
    for s in 'lr':
        pairs += [('thigh_' + s, 'pelvis'), ('calf_' + s, 'thigh_' + s), ('foot_' + s, 'calf_' + s),
                  ('ball_' + s, 'foot_' + s)]
    return {'bones': [b for b, _ in pairs], 'parents': dict(pairs)}


def test_body_segments_and_regions():
    segs, blobs = af.body_segments(ROLES, _hier(), CHAINS)
    names = [s['name'] for s in segs]
    assert names[:5] == ['hips', 'waist', 'torso_spine_01', 'torso_spine_02', 'neck']
    assert 'thigh_l' in names and 'calf_r' in names and [b['name'] for b in blobs] == ['head']
    region = next(s for s in segs if s['name'] == 'torso_spine_02')['region']
    assert region == ['spine_02', 'spine_02_twist']             # helper in; chains and the next role bone out


# ---------------------------------------------------------------- the hands
ARM_REF = {'upperarm_l': [18, 0, 145], 'lowerarm_l': [20, 0, 118], 'hand_l': [22, 0, 95], 'middle_01_l': [22, 0, 86],
           'upperarm_r': [-18, 0, 145], 'lowerarm_r': [-20, 0, 118], 'hand_r': [-22, 0, 95],
           'middle_metacarpal_r': [-22, 0, 94], 'middle_01_r': [-22, 0, 86]}
ARM_ROLES = dict(ROLES, **{k: k for k in ('upperarm_l', 'lowerarm_l', 'hand_l', 'upperarm_r', 'lowerarm_r',
                                          'hand_r')})


def _arm_hier(middle_r=True):
    """_hier with arms: the left hand's middle finger straight off the hand, the right's under a metacarpal (or none),
    each hand carrying a thumb and a weapon bone."""
    h = _hier()
    pairs = []
    for s in 'lr':
        pairs += [('upperarm_' + s, 'spine_02'), ('lowerarm_' + s, 'upperarm_' + s), ('hand_' + s, 'lowerarm_' + s),
                  ('thumb_01_' + s, 'hand_' + s), ('weapon_' + s, 'hand_' + s), ('blade_' + s, 'weapon_' + s)]
    pairs += [('middle_01_l', 'hand_l')]
    if middle_r:
        pairs += [('middle_metacarpal_r', 'hand_r'), ('middle_01_r', 'middle_metacarpal_r')]
    h['bones'] += [b for b, _ in pairs]
    h['parents'].update(dict(pairs))
    return h


def test_each_hand_gets_a_segment_to_its_middle_fingers_first_bone():
    segs, _ = af.body_segments(ARM_ROLES, _arm_hier(), CHAINS)
    hands = {s['name']: s for s in segs if s.get('hand')}
    assert sorted(hands) == ['hand_l', 'hand_r']
    assert hands['hand_l']['end'] == 'middle_01_l' and hands['hand_l']['forearm'] == 'lowerarm_l'
    assert hands['hand_r']['end'] == 'middle_01_r'                  # past the metacarpal at the wrist, to the knuckle
    names = [s['name'] for s in segs]
    assert names.index('hand_l') == names.index('lowerarm_l') + 1    # after its forearm (build's reach rule)
    # a hand with no middle finger: no segment (fail closed; build says so)
    segs, _ = af.body_segments(ARM_ROLES, _arm_hier(middle_r=False), CHAINS)
    assert [s['name'] for s in segs if s.get('hand')] == ['hand_l']
    assert af.hand_tip(_arm_hier()['parents'], 'hand_l') == 'middle_01_l' and af.hand_tip({}, 'hand_l') is None


def test_the_hand_fit_leaves_out_a_held_props_vertices_and_reads_its_far_end():
    doc = dict(_doc(), roles=ARM_ROLES, held_props=[{'bone': 'weapon_r'}])
    specs = af.fit_specs(doc, {'hierarchy': _arm_hier()})
    seg = {s['name']: s for s in specs['segments']}
    # the hand and its fingers; the held sword and its blade out
    assert sorted(seg['hand_r']['region']) == ['hand_r', 'middle_01_r', 'middle_metacarpal_r', 'thumb_01_r']
    assert sorted(seg['hand_l']['region']) == ['blade_l', 'hand_l', 'middle_01_l', 'thumb_01_l', 'weapon_l']  # no prop
    assert {'middle_01_l', 'middle_01_r'} <= set(specs['ref_bones'])
    assert seg['hand_l']['box'] is True and 'box' not in seg['lowerarm_r']           # the fit measures a hand box
    # every torso segment, and only those, measured split both ways (the hands did not move that)
    torso = sorted(s['name'] for s in af.body_segments(ARM_ROLES, _arm_hier(), af.sim_parts(doc))[0] if s['torso'])
    assert torso and sorted(n for n in seg if '@split' in n) == sorted(t + '@split' + a for t in torso for a in 'xy')
    assert all(seg[t + '@splitx']['bone'] == seg[t]['bone'] for t in torso)
    assert 'region' in seg['lowerarm_r'] and seg['lowerarm_r']['region'] == ['lowerarm_r']   # the limbs as before
    assert not any(r.startswith('no hand collider') for r in doc['reasons'])


def test_a_hand_with_no_middle_finger_is_named_with_what_the_hierarchy_has():
    h = _arm_hier(middle_r=False)
    h['parents']['middle_metacarpal_r'] = 'hand_r'                    # a metacarpal, no finger under it
    doc = dict(_doc(), roles=ARM_ROLES, reasons=[])
    af.fit_specs(doc, {'hierarchy': h})
    assert doc['reasons'] == ["no hand collider on hand_r: its middle metacarpal middle_metacarpal_r has no 'middle' "
                              "bone under it"]
    doc = dict(_doc(), roles=ARM_ROLES, reasons=[])
    af.fit_specs(doc, {'hierarchy': _arm_hier(middle_r=False)})
    assert doc['reasons'] == ["no hand collider on hand_r: no bone under hand_r whose name starts with 'middle'"]
    # build adds no second, vaguer reason for the same hand
    built = af.build(doc, _arm_fit(sides='l'))
    assert [r for r in built['reasons'] if r.startswith('no hand collider')] == doc['reasons'][:1]


def _palm(a=(22.0, 0.0, 95.0), length=12.0, width=8.0, thick=3.0, n=6):
    """A flat hand hanging down -Z from a, as a grid of vertices: its width along Y, its thickness along X."""
    pts = []
    for i in range(n * 2 + 1):
        for j in range(n + 1):
            for k in range(3):
                pts.append([a[0] + (k - 1) * thick / 2.0, a[1] + (j / float(n) - 0.5) * width,
                            a[2] - i / float(n * 2) * length])
    return pts


def test_the_hand_box_runs_along_the_hand_to_the_fingertips_across_the_palm_and_through_its_thickness():
    box = af.hand_box(_palm(), [22, 0, 95], [22, 0, 88])
    along, across, through = box['axes_cs']
    assert along == pytest.approx([0, 0, -1]) and abs(across[1]) == pytest.approx(1.0) \
        and abs(through[0]) == pytest.approx(1.0)                           # widest across the palm, thin through it
    assert af.dot(af.cross(along, across), through) == pytest.approx(1.0)    # right-handed (q_from_axes)
    L, W, T = box['extents_cm']
    # each end row of this grid holds more than 5 % of it: the percentile lands on the hand's own ends
    assert (L, W, T) == pytest.approx((12.0, 8.0, 3.0))
    assert box['centre_cs'] == pytest.approx([22, 0, 89], abs=0.3)
    assert af.hand_box(_palm()[:10], [22, 0, 95], [22, 0, 88]) is None       # too few vertices: no box


def _arm_fit(hands=True, boxes=True, sides='lr'):
    fit = _fit(torso_whole=15.0, torso_half=14.0)
    ref = dict(REF, **ARM_REF)
    fit['ref_cs'] = ref
    fit['ref_tm'] = {b: {'translation': p, 'rotation_xyzw': ID} for b, p in ref.items()}
    seg = lambda b, e, r: {'bone': b, 'end': e, 'radius_cm': r, 'radius_p50_cm': r and r * 0.8,  # noqa: E731
                           'samples': 100 if r else 0, 'length_cm': math.dist(ref[b], ref[e])}
    for s in 'lr':
        fit['segments']['upperarm_' + s] = seg('upperarm_' + s, 'lowerarm_' + s, 5.0)
        fit['segments']['lowerarm_' + s] = seg('lowerarm_' + s, 'hand_' + s, 4.0)
    if hands:
        for s in sides:
            h = ARM_REF['hand_' + s]
            fit['segments']['hand_' + s] = dict(seg('hand_' + s, 'middle_01_' + s, 5.5),
                                                box=af.hand_box(_palm(h), h, ARM_REF['middle_01_' + s]) if boxes else None)
    return fit


def test_a_chain_that_reaches_a_forearm_collides_with_its_hand_box():
    fit = _arm_fit()
    doc = af.build(dict(_doc(), roles=ARM_ROLES), fit)
    col = doc['colliders']
    hand = next(s for s in col['shapes'] if s['name'] == 'hand_l')
    box = fit['segments']['hand_l']['box']
    assert hand['owner'] == 'hand_l' and hand['role'] == af.HAND_ROLE and hand['type'] == 'box'
    assert hand['extents_cm'] == [round(e + 2 * af.MARGIN_CM, 2) for e in box['extents_cm']]    # + margin a face
    assert hand['centre_cs'] == box['centre_cs'] and hand['axes_cs'] == box['axes_cs']
    assert hand['local']['extents_cm'] == hand['extents_cm'] and 'translation' in hand['local']
    for root in ('cape_01', 'strip_01'):
        got = set(col['chains'][root]['collides_with'])
        # the hands are out of reach in the reference pose: each comes with its forearm, which the arm's swing reaches
        assert {'lowerarm_l', 'lowerarm_r', 'hand_l', 'hand_r'} <= got, root
    assert not any(r.startswith('no hand collider') for r in doc['reasons'])
    assert not any('asymmetric hand' in r for r in doc['reasons'])
    assert af.hand_owned(col['shapes']) == {'hand_l', 'hand_r'}


def test_a_chain_resting_against_a_hand_box_does_not_collide_with_it_and_says_so():
    doc = _doc()
    doc['roles'] = ARM_ROLES
    doc['secondary']['parts'].append({'root': 'tassel_01', 'bones': ['tassel_01', 'tassel_02']})
    fit = _arm_fit()
    fit['ref_cs'].update(tassel_01=[26, 0, 100], tassel_02=[26, 0, 90])     # hangs beside the left hand
    fit['ref_tm'].update({b: {'translation': fit['ref_cs'][b], 'rotation_xyzw': ID} for b in ('tassel_01', 'tassel_02')})
    fit['chains']['tassel_01'] = {'half_width_cm': 1.0}
    out = af.build(doc, fit)
    assert 'hand_l' not in out['colliders']['chains']['tassel_01']['collides_with']
    assert any(r.startswith('tassel_01 does not collide with hand_l') for r in out['reasons'])


def test_a_hand_without_a_measured_far_end_gets_no_collider_and_a_reason():
    doc = af.build(dict(_doc(), roles=ARM_ROLES), _arm_fit(hands=False))
    names = {s['name'] for s in doc['colliders']['shapes']}
    assert not names & {'hand_l', 'hand_r'}
    assert sorted(r.split(':')[0] for r in doc['reasons'] if r.startswith('no hand collider')) == [
        'no hand collider on hand_l', 'no hand collider on hand_r']
    for spec in doc['colliders']['chains'].values():
        assert not {'hand_l', 'hand_r'} & set(spec['collides_with'])


def test_a_hand_measured_without_a_box_takes_a_capsule_of_its_forearms_radius_declared():
    doc = af.build(dict(_doc(), roles=ARM_ROLES), _arm_fit(boxes=False))
    shapes = {s['name']: s for s in doc['colliders']['shapes']}
    hand = shapes['hand_l']
    assert hand['type'] == 'capsule' and hand['role'] == af.HAND_ROLE and hand['radius_cm'] == 4.0 + af.MARGIN_CM
    assert hand['a_cs'] == ARM_REF['hand_l'] and hand['b_cs'] == ARM_REF['middle_01_l']
    assert any(r.startswith("hand_l: a capsule with lowerarm_l's radius (4.00 cm)") for r in doc['reasons'])


def test_two_hand_boxes_that_differ_are_each_kept_and_named():
    fit = _arm_fit()
    fit['segments']['hand_r']['box'] = af.hand_box(_palm(ARM_REF['hand_r'], width=14.0), ARM_REF['hand_r'],
                                                   ARM_REF['middle_01_r'])
    doc = af.build(dict(_doc(), roles=ARM_ROLES), fit)
    shapes = {s['name']: s for s in doc['colliders']['shapes']}
    assert shapes['hand_r']['extents_cm'][1] > 1.5 * shapes['hand_l']['extents_cm'][1]       # not mirrored
    assert any(r.startswith('asymmetric hand fit') for r in doc['reasons'])


def test_the_hand_boxes_are_the_chains_shapes_never_the_body_the_free_arms_clear():
    # #120 x the hand boxes: a free arm's hand is its own piece (mocap_retarget.arm_parts) and swing_capsules leaves
    # hand-owned shapes out, so body_shapes and body_segments carry no hand, and no hand reads as a missing segment
    import mocap_retarget as mr
    for boxes in (True, False):                 # the box, or the forearm-radius capsule standing in for it
        col = af.build(dict(_doc(), roles=ARM_ROLES), _arm_fit(boxes=boxes))['colliders']
        assert af.hand_owned(col['shapes']) == {'hand_l', 'hand_r'}
        assert not {s['owner'] for s in col['body_shapes']} & {'hand_l', 'hand_r'}
        assert not {s['segment'] for s in col['body_shapes']} & {'hand_l', 'hand_r'}
        assert not set(col['body_segments']) & {'hand_l', 'hand_r'}
        assert not set(col['body_missing']) & {'hand_l', 'hand_r'}
        assert {'lowerarm_l', 'lowerarm_r'} <= {s['segment'] for s in col['body_shapes']}    # the forearms stay
        assert not set(mr._arm_body_incomplete(col)) & {'hand_l', 'hand_r'}
        assert not set(af.arm_obstacles({'colliders': col})) & {'hand_l', 'hand_r'}


def test_hand_colliders_leave_the_link_radii_and_the_soft_links_as_they_were():
    # two dense capes side by side (70 cm tails: helper chains against the forearms), linked softly
    def run(hands):
        fit = _arm_fit(hands=hands)
        doc = _doc()
        doc['roles'] = ARM_ROLES
        doc['secondary']['parts'].append({'root': 'capeb_01', 'bones': ['capeb_01', 'capeb_02']})
        fit['ref_cs'].update(capeb_01=[4, -40, 150], capeb_02=[4, -42, 130])
        fit['ref_tm'].update({b: {'translation': fit['ref_cs'][b], 'rotation_xyzw': ID} for b in ('capeb_01', 'capeb_02')})
        for name, x in (('cape', 0), ('capeb', 4)):
            fit['chains'][name + '_01'] = {
                'half_width_cm': 20.0,
                'links': [{'bone': name + '_01', 'radius_cm': 9.5, 'samples': 40},
                          {'bone': name + '_02', 'radius_cm': 11.25, 'samples': 30}],
                'tails': [{'bone': name + '_02', 'length_cm': 70.0, 'end_cs': [x, -42, 60], 'local': [0.0, 0.0, -70.0]}]}
        return af.build(doc, fit)['colliders']

    before, after = run(False), run(True)
    assert before['chain_links'] and after['chain_links'] == before['chain_links']     # the ties: the same
    for root in ('cape_01', 'capeb_01'):
        b, a = before['chains'][root], after['chains'][root]
        assert a['link_radius_cm'] == b['link_radius_cm'] == [9.5, 11.25]
        assert set(a['collides_with']) - set(b['collides_with']) == {'hand_l', 'hand_r'}
        assert dict(a, collides_with=None) == dict(b, collides_with=None)    # nothing else about the chain moved
    assert [s for s in after['shapes'] if s['role'] != af.HAND_ROLE] == before['shapes']


def _fit(torso_whole=24.0, torso_half=14.0, thigh=(12.0, 12.0), thigh_p50=(9.0, 9.0)):
    seg = lambda b, e, r, p50: {'bone': b, 'end': e, 'radius_cm': r, 'radius_p50_cm': p50, 'samples': 100,  # noqa
                                'length_cm': math.dist(REF[b], REF[e])}
    segs = {'hips': seg('thigh_l', 'thigh_r', 12, 10), 'neck': seg('neck_01', 'head', 6, 5),
            'thigh_l': seg('thigh_l', 'calf_l', thigh[0], thigh_p50[0]),
            'thigh_r': seg('thigh_r', 'calf_r', thigh[1], thigh_p50[1]),
            'calf_l': seg('calf_l', 'foot_l', 8, 7), 'calf_r': seg('calf_r', 'foot_r', 8, 7)}
    for a, b in (('spine_01', 'spine_02'), ('spine_02', 'neck_01')):
        segs['torso_' + a] = seg(a, b, torso_whole, torso_whole * 0.8)
        segs['torso_%s@splitx' % a] = dict(segs['torso_' + a], halves={
            '+1': {'offset_cm': 8.0, 'radius_cm': torso_half, 'samples': 50},
            '-1': {'offset_cm': -8.0, 'radius_cm': torso_half, 'samples': 50}})
    return {'segments': segs, 'blobs': {'head': {'bone': 'head', 'centre_cs': [0, 2, 172], 'radius_cm': 11.0}},
            'chains': {'strip_01': {'half_width_cm': 4.0}, 'cape_01': {'half_width_cm': 20.0}},
            'ref_cs': REF, 'ref_tm': {b: {'translation': p, 'rotation_xyzw': ID} for b, p in REF.items()}}


def _doc():
    return {'roles': ROLES, 'secondary': {'parts': [dict(c) for c in CHAINS]}, 'reasons': []}


def test_wide_torso_splits_into_left_and_right_capsules():
    split = af.build(_doc(), _fit(torso_whole=24, torso_half=14))      # 24 > 1.25 x 14: two capsules
    cape = set(split['colliders']['chains']['cape_01']['collides_with'])
    assert {'torso_spine_02_p', 'torso_spine_02_n'} <= cape and 'torso_spine_02' not in cape
    halves = {s['name']: s for s in split['colliders']['shapes'] if s['name'].startswith('torso_spine_02_')}
    assert halves['torso_spine_02_p']['a_cs'][0] == 8.0 and halves['torso_spine_02_n']['a_cs'][0] == -8.0
    whole = af.build(_doc(), _fit(torso_whole=16, torso_half=14))      # 16 < 17.5: stays one capsule
    assert 'torso_spine_02' in whole['colliders']['chains']['cape_01']['collides_with']
    assert af.build(dict(_doc(), secondary={'parts': []}), _fit())['colliders']['shapes'] == []   # no part, no shape
    stale = {'roles': ROLES, 'chains': [dict(c) for c in CHAINS], 'reasons': []}   # a pre-parts profile
    with pytest.raises(ValueError):
        af.build(stale, _fit())


def test_a_body_whose_chains_collide_with_nothing_still_gets_its_full_body_shapes():
    # #120: body_shapes is made before the `used` filter
    doc = af.build(dict(_doc(), secondary={'parts': []}), _fit())
    col = doc['colliders']
    assert col['shapes'] == []
    names = [s['name'] for s in col['body_shapes']]
    assert names == ['hips', 'torso_spine_01_p', 'torso_spine_01_n', 'torso_spine_02_p', 'torso_spine_02_n', 'neck',
                     'thigh_l', 'calf_l', 'thigh_r', 'calf_r', 'head']
    assert all(s['role'] == 'body' and s['fit'] == 'fitted' and 'local' in s for s in col['body_shapes'])
    assert {s['segment'] for s in col['body_shapes'] if s['name'].startswith('torso_spine_02')} == {'torso_spine_02'}
    # a fit from before #120 has no trunk surface: each trunk segment keeps its fitted shape and says why
    assert {k: v['fit'] for k, v in col['body_fit'].items()} == {'hips': 'fitted', 'torso_spine_01': 'fitted',
                                                                 'torso_spine_02': 'fitted'}
    assert sum('keeps its fitted shape: no trunk surface in the fit' in r for r in doc['reasons']) == 3
    # a segment the fit did not measure (this fixture has no waist) is named, never just absent
    assert col['body_missing'] == {'waist': 'not measured'} and 'waist' in col['body_segments']
    # with chains, the shapes they collide with are body_shapes' own, placed alike
    full = af.build(_doc(), _fit())['colliders']
    by = {s['name']: s for s in full['body_shapes']}
    for s in full['shapes']:
        if s['role'] == 'body':
            assert {k: v for k, v in by[s['name']].items() if k not in ('fit', 'segment')} == s


def _trunk_oval(a, b, rx, ry, rings=11, around=72, extra=()):
    """surface points around the vertical segment a -> b: an oval rx to each side (X), ry front and back (Y)"""
    out = []
    for i in range(rings):
        z = a[2] + (b[2] - a[2]) * i / (rings - 1)
        for j in range(around):
            t = 2 * math.pi * j / around
            out.append([a[0] + rx * math.cos(t), a[1] + ry * math.sin(t), z])
    return out + [list(p) for p in extra]


def _cs(c):
    return (c['a_cs'], c['b_cs'], c['radius_cm'])


def _gap(p, caps):
    return min(math.dist(p, af.seg_closest(p, a, b)[1]) - r for a, b, r in caps)


def _sector(points, a, b, side):
    out = []
    for p in points:
        off = af.sub(p, af.seg_closest(p, a, b)[1])
        n = af.norm(off)
        if n > 1e-9 and side * off[0] >= math.cos(math.radians(af.TRUNK_SECTOR_DEG)) * n:
            out.append(p)
    return out


def _check_postcondition(seg, fitted_shapes, body, points, a, b):
    """the replacement's postcondition, recomputed here from the points (not from the module's own record)"""
    new = [_cs(s) for s in body if s['segment'] == seg]
    old = [_cs(s) for s in fitted_shapes]
    for side in (1, -1):
        for p in _sector(points, a, b, side):
            assert _gap(p, new) + af.MARGIN_CM <= 1e-6, (seg, side, p)       # every lateral point, a margin deep
    for p in points:
        if _gap(p, old) <= 1e-6:
            assert _gap(p, new) <= 1e-6, (seg, p)                           # nothing the fitted shape held is lost
    mid = af.scale(af.add(a, b), 0.5)

    def reach(caps, d):
        return max(af.dot(af.sub(e, mid), d) + r for ea, eb, r in caps for e in (ea, eb))
    for d in ([1.0, 0.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, -1.0, 0.0]):
        assert reach(new, d) <= reach(old, d) + 1e-6, (seg, d)               # no further out, nor forward or back


def test_a_split_pair_is_replaced_only_by_what_contains_its_trunk_and_reaches_no_further_forward():
    # review of c4a3871: a split pair (centres +-8 cm, radius 15) reaches 23 cm out but only 12.7 cm forward on the
    # centreline; a centred radius-16 capsule passed "16 < 23" and put 3 cm in front where the pair had none
    fit = _fit(torso_whole=24, torso_half=14)
    a, b = REF['spine_02'], REF['neck_01']
    pts = _trunk_oval(a, b, 20.0, 12.0)
    fit['segments']['torso_spine_02']['trunk'] = {'region': ['spine_02'], 'points': pts}
    col = af.build(_doc(), fit)['colliders']
    pair = [s for s in af.build(_doc(), _fit(torso_whole=24, torso_half=14))['colliders']['body_shapes']
            if s['segment'] == 'torso_spine_02']
    lr = [1.0, 0.0, 0.0]
    fitted_reach = af.trunk_reach([_cs(s) for s in pair], a, b, lr)
    assert fitted_reach['+1'] == 23.0 and fitted_reach['forward'] == 15.0
    assert af.trunk_reach([(a, b, 16.0)], a, b, lr)['forward'] > fitted_reach['forward']     # the old one: refused
    f = col['body_fit']['torso_spine_02']
    assert f['fit'] == 'trunk' and f['reach_cm']['forward'] <= 15.0 and f['reach_cm']['+1'] < 23.0
    assert all(c['outside'] == 0 for c in f['containment'].values())
    assert f['fitted_containment']['+1']['samples'] == f['containment']['+1']['samples'] > af.TRUNK_MIN_SAMPLES
    _check_postcondition('torso_spine_02', pair, col['body_shapes'], pts, a, b)
    # the solver's list is the fit's as before: the trunk fit is body_shapes' only
    assert col['shapes'] == af.build(_doc(), _fit(torso_whole=24, torso_half=14))['colliders']['shapes']
    # a trunk as wide as the pair reaches: nothing narrower contains it; the fitted pair stays, and says why
    fit['segments']['torso_spine_02']['trunk']['points'] = _trunk_oval(a, b, 24.0, 12.0)
    doc = af.build(_doc(), fit)
    f = doc['colliders']['body_fit']['torso_spine_02']
    assert f['fit'] == 'fitted' and 'narrower than the fitted shape' in f['reason']
    assert any('torso_spine_02 keeps its fitted shape: no shape that contains' in r for r in doc['reasons'])
    assert f['fitted_containment']['+1']['outside'] > 0                 # the pair itself misses the 24 cm sides
    # no ball bones (no forward for frame()): the thighs still give the sides
    roles = {k: v for k, v in ROLES.items() if not k.startswith('ball')}
    fit['segments']['torso_spine_02']['trunk']['points'] = pts
    bare = af.build(dict(_doc(), roles=roles), fit)['colliders']
    assert bare['body_fit']['torso_spine_02']['fit'] == 'trunk'


def test_a_one_sided_flare_is_contained_or_the_fitted_shape_stays_with_its_misses_counted():
    # a percentile drops a flare under a tenth of the points; containment cannot
    fit = _fit(torso_whole=12, torso_half=14)              # one capsule, radius 13, on spine_01 -> spine_02
    a, b = REF['spine_01'], REF['spine_02']
    flare = [[15.0, y, 117.0 + 0.2 * k] for y in (-1.0, 0.0, 1.0) for k in range(3)]   # 9 points, +X, low
    ring = _trunk_oval(a, b, 10.0, 10.0)
    fit['segments']['torso_spine_01']['trunk'] = {'region': ['spine_01'], 'points': ring}
    plain = af.build(_doc(), fit)['colliders']
    assert plain['body_fit']['torso_spine_01']['fit'] == 'trunk'          # without the flare: thinner, contained
    fit['segments']['torso_spine_01']['trunk']['points'] = ring + flare
    assert len(flare) < 0.1 * len(_sector(ring + flare, a, b, 1))
    col = af.build(_doc(), fit)['colliders']
    f = col['body_fit']['torso_spine_01']
    # the flare reaches past the fitted 13 cm: nothing narrower contains it, so the fitted shape stays, its misses
    # counted on that side and at that height
    assert f['fit'] == 'fitted' and 'narrower than the fitted shape' in f['reason']
    assert f['fitted_containment']['+1']['outside'] == len(flare)
    assert f['fitted_containment']['+1']['outside_bins'][0] == len(flare)
    assert f['fitted_containment']['-1']['outside'] == 0
    assert f['fitted_containment']['+1']['worst_outside_cm'] == pytest.approx(math.hypot(15.0, 1.0) + af.MARGIN_CM - 13.0,
                                                                               abs=0.01)
    assert [s['radius_cm'] for s in col['body_shapes'] if s['segment'] == 'torso_spine_01'] == [13.0]


def test_a_hips_segment_running_left_right_is_shortened_not_measured_from_its_interior():
    # the hips capsule runs between the hip joints: no point between them is in its lateral sector, so the sides are
    # past its ends; the replacement pulls the ends in, the fitted radius kept
    fit = _fit()
    a, b = REF['thigh_l'], REF['thigh_r']
    pts = _trunk_oval([0, 0, 90], [0, 0, 100], 16.0, 12.0)
    fit['segments']['hips']['trunk'] = {'region': ['pelvis'], 'points': pts}
    col = af.build(_doc(), fit)['colliders']
    f = col['body_fit']['hips']
    fitted = [s for s in af.build(_doc(), _fit())['colliders']['body_shapes'] if s['segment'] == 'hips']
    assert f['fit'] == 'trunk' and f['shape'] == 'ends' and f['fitted_reach_cm']['+1'] == 23.0
    assert f['reach_cm']['+1'] < 20.0 and f['reach_cm']['forward'] == f['fitted_reach_cm']['forward']
    assert sum(c['samples'] for c in f['containment'].values()) > 2 * af.TRUNK_MIN_SAMPLES
    _check_postcondition('hips', fitted, col['body_shapes'], pts, a, b)


def test_a_trunk_with_points_on_one_side_only_keeps_its_fitted_shape():
    fit = _fit(torso_whole=12, torso_half=14)
    a, b = REF['spine_01'], REF['spine_02']
    left = [p for p in _trunk_oval(a, b, 10.0, 10.0) if p[0] < -1e-6]
    fit['segments']['torso_spine_01']['trunk'] = {'region': ['spine_01'], 'points': left}
    f = af.build(_doc(), fit)['colliders']['body_fit']['torso_spine_01']
    assert f['fit'] == 'fitted' and 'too few surface points in the lateral sector (+1: 0' in f['reason']
    assert f['fitted_containment']['+1']['samples'] == 0 and f['fitted_containment']['-1']['samples'] > 20


def test_the_trunk_surface_leaves_out_what_the_body_carries_and_keeps_its_tissue():
    # Phase: a plush bear on her back skinned to helpers under spine_03 (its head and body no part, its limbs parts)
    # made her chest surface reach 37.7 cm back; the dynamics measurement of the segment is not touched
    h = _hier()
    pairs = [('toy_root', 'spine_02'), ('toy_head', 'toy_root'), ('toy_arm', 'toy_root'), ('breast_l', 'spine_02'),
             ('spine_02_scapula', 'spine_02')]
    h['bones'] += [b for b, _ in pairs]
    h['parents'].update(dict(pairs))
    doc = _doc()
    doc['secondary']['parts'] += [{'root': 'toy_arm', 'bones': ['toy_arm'], 'kind': 'flap', 'preset': 'accessory'},
                                  {'root': 'breast_l', 'bones': ['breast_l'], 'kind': 'flap', 'preset': 'soft'}]
    assert af.carried_bones(doc) == {'strip_01', 'strip_02', 'strip_03', 'cape_01', 'cape_02', 'toy_arm'}
    seg = {s['name']: s for s in af.fit_specs(doc, {'hierarchy': h})['segments']}
    # the bear's whole branch, the strip and the cape out; the soft tissue and a helper holding no part in
    assert sorted(seg['torso_spine_02']['trunk']['region']) == ['breast_l', 'spine_02', 'spine_02_scapula',
                                                                'spine_02_twist']
    assert seg['torso_spine_02']['region'] == af.segment_region(ROLES, h, af.sim_parts(doc), 'spine_02')
    assert {'toy_root', 'toy_head'} <= set(seg['torso_spine_02']['region'])     # the dynamics fit's as before
    assert seg['torso_spine_01']['trunk']['region'] == ['spine_01']               # nothing carried there
    # no part at all: every helper stays (the region by the hierarchy alone, as before)
    assert sorted(af.trunk_region(ROLES, h, 'spine_02')) == sorted(af.segment_region(ROLES, h, [], 'spine_02'))


def test_a_chest_inflated_by_what_it_carries_gets_the_bodys_own_shape_and_says_what_each_candidate_failed():
    a, b = REF['spine_02'], REF['neck_01']
    body = _trunk_oval(a, b, 14.0, 10.0)                                       # the chest: 14 cm a side, 10 front/back
    pack = [[x, y, z] for x in (-6.0, 0.0, 6.0) for y in (-20.0, -23.0) for z in (138.0, 145.0, 152.0)]  # a toy behind
    fit = _fit(torso_whole=24, torso_half=24)                                  # one capsule, radius 25: the toy's
    # an old fit: the surface measured over the toy (and a strip, a carried part) -> the fitted shape stays, and why
    fit['segments']['torso_spine_02']['trunk'] = {'region': ['spine_02', 'strip_01', 'strip_02'], 'points': body + pack}
    old = af.build(_doc(), fit)
    f = old['colliders']['body_fit']['torso_spine_02']
    assert f['fit'] == 'fitted' and [s['radius_cm'] for s in old['colliders']['body_shapes']
                                     if s['segment'] == 'torso_spine_02'] == [25.0]
    assert f['carried_in_surface'] == ['strip_01', 'strip_02'] and 're-run hero_intake.py' in f['reason']
    assert f['rejected']['one'].startswith('radius 15.00 (farthest lateral point + margin) loses %d of the %d' % (
        len(pack), len(body + pack)))
    assert 'sides' in f['rejected']
    # the surface the new region measures: the body alone -> one capsule on it, 10 cm narrower, nothing lost
    fit['segments']['torso_spine_02']['trunk'] = {'region': ['spine_02'], 'points': body}
    new = af.build(_doc(), fit)
    f = new['colliders']['body_fit']['torso_spine_02']
    shape = [s for s in new['colliders']['body_shapes'] if s['segment'] == 'torso_spine_02']
    assert f['fit'] == 'trunk' and f['shape'] == 'one' and [s['radius_cm'] for s in shape] == [15.0]
    assert f['carried_in_surface'] == [] and f['rejected']['sides'].startswith('valid, not chosen')
    fitted = [s for s in old['colliders']['body_shapes'] if s['segment'] == 'torso_spine_02']
    _check_postcondition('torso_spine_02', fitted, new['colliders']['body_shapes'], body, a, b)
    # a segment whose fitted shape is already right stays as it was, each candidate's failure named
    keep = {s['name']: s for s in old['colliders']['body_shapes'] if s['segment'] != 'torso_spine_02'}
    assert {s['name']: s for s in new['colliders']['body_shapes'] if s['segment'] != 'torso_spine_02'} == keep
    fit['segments']['torso_spine_01']['trunk'] = {'region': ['spine_01'],
                                                  'points': _trunk_oval(REF['spine_01'], REF['spine_02'], 25.0, 10.0)}
    right = af.build(_doc(), fit)['colliders']
    g = right['body_fit']['torso_spine_01']
    assert g['fit'] == 'fitted' and [s['radius_cm'] for s in right['body_shapes']
                                     if s['segment'] == 'torso_spine_01'] == [25.0]
    assert 'reaches further than the fitted shape' in g['rejected']['one'] and 'not 0.25 cm narrower' in g['rejected'][
        'one']
    # the dynamics solver's shapes: byte for byte the same whatever the trunk surface
    bare = dict(fit, segments={k: {kk: vv for kk, vv in v.items() if kk != 'trunk'} for k, v in fit['segments'].items()})
    ref_shapes = af.build(_doc(), bare)['colliders']['shapes']
    assert old['colliders']['shapes'] == new['colliders']['shapes'] == right['shapes'] == ref_shapes


def test_an_intake_that_loses_a_segments_arm_obstacle_is_named():
    old = af.build(_doc(), _fit(torso_whole=24, torso_half=14))
    fit = _fit(torso_whole=24, torso_half=14)
    del fit['segments']['hips']                                     # not measured this time
    new = af.build(_doc(), fit)
    assert new['colliders']['body_missing']['hips'] == 'not measured'
    assert af.lost_arm_body(old, new) == ['hips']
    # a shape the fit makes but cannot place on its bone (no owner transform) is lost the same way
    fit = _fit(torso_whole=24, torso_half=14)
    fit['ref_tm'].pop('pelvis')
    new = af.build(_doc(), fit)
    assert 'hips' in new['colliders']['body_missing'] and af.lost_arm_body(old, new) == ['hips']
    # measured with no vertex on it: named as empty (no surface), not as missing, and still a loss of what the arm had
    fit = _fit(torso_whole=24, torso_half=14)
    fit['segments']['hips'].update(radius_cm=None, radius_p50_cm=None, samples=0)
    new = af.build(_doc(), fit)
    assert new['colliders']['body_empty'] == {'hips': 'no vertex on it (0 samples)'}
    assert 'hips' not in new['colliders']['body_missing'] and af.lost_arm_body(old, new) == ['hips']
    # a split pair becoming one capsule is the same segment, not a loss
    assert af.lost_arm_body(old, af.build(_doc(), _fit(torso_whole=16, torso_half=14))) == []
    # an old profile from before body_shapes: its solver body shapes are what the arm had
    legacy = {'colliders': {k: v for k, v in old['colliders'].items() if k != 'body_shapes'}}
    assert set(af.arm_obstacles(legacy)) == {s['name'][:-2] if s['name'][-2:] in ('_p', '_n') else s['name']
                                             for s in old['colliders']['shapes'] if s['role'] == 'body'}
    had = af.arm_obstacles(legacy)                      # here no chain collides with the hips: the arm never had it
    assert 'hips' not in had and af.lost_arm_body(legacy, new) == []
    assert af.lost_arm_body(legacy, {'colliders': {'body_shapes': []}}) == sorted(had)


def test_chest_strip_rests_on_the_torso_and_gets_a_shrunk_rest_capsule():
    doc = af.build(_doc(), _fit(torso_whole=15.0, torso_half=14.0))   # 15 > 1.25 x 14 is false: one capsule
    col = doc['colliders']
    strip = col['chains']['strip_01']['collides_with']
    assert 'torso_spine_02' not in strip                             # the capsule it rests on is excluded...
    rest = next(s for s in col['shapes'] if s['name'] == 'rest_strip_01_torso_spine_02')
    assert rest['name'] in strip and rest['for_chain'] == 'strip_01' and rest['type'] == 'capsule'
    # ...and replaced by the same capsule, shrunk until the strip's nearest rest point clears it
    assert rest['radius_cm'] == pytest.approx(math.hypot(5, 20) - af.PARTICLE_RADIUS_CM - af.REST_GAP_CM, abs=0.01)
    assert rest['a_cs'] == [0, 0, 135] and rest['shrunk_from_cm'] == 16.0
    cape = col['chains']['cape_01']['collides_with']
    assert rest['name'] not in cape                                  # another chain never collides with it
    assert 'local' in rest and 'translation' in rest['local']


def test_a_face_on_a_leaf_whose_tail_was_pruned_is_dropped():
    fit = _fit(torso_whole=15.0, torso_half=14.0)
    fit['chains']['strip_01']['tails'] = [{'bone': 'strip_03', 'length_cm': 8.0, 'end_cs': [5, 18.4, 118],
                                           'local': [0.0, -1.6, -8.0]}]
    fit['chains']['cape_01']['tails'] = [{'bone': 'cape_02', 'length_cm': 3.0, 'end_cs': [0, -42, 127],
                                          'local': [0.0, 0.0, -3.0]}]          # <= 5 cm: pruned by build
    face = {'normal_local': [0.0, 0.0, 1.0], 'flat': 0.1, 'samples': 50}
    fit['chains']['strip_01']['faces'] = {'strip_02': dict(face, next='strip_03'), 'strip_03': dict(face, next='tail')}
    fit['chains']['cape_01']['faces'] = {'cape_01': dict(face, next='cape_02'), 'cape_02': dict(face, next='tail')}
    col = af.build(_doc(), fit)['colliders']['chains']
    assert sorted(col['strip_01']['faces']) == ['strip_02', 'strip_03']     # its tail is kept: a particle child
    assert sorted(col['cape_01']['faces']) == ['cape_01']                   # cape_02's tail is gone: nothing to aim at


def test_reach_and_symmetry():
    doc = af.build(_doc(), _fit(thigh=(12.0, 24.0), thigh_p50=(9.0, 18.0)))
    names = {s['name'] for s in doc['colliders']['shapes']}
    assert 'calf_l' not in names and 'calf_r' not in names           # no chain reaches the shins
    assert any('asymmetric thigh' in r for r in doc['reasons'])


def test_chain_tail_becomes_a_point_of_the_chain():
    fit = _fit(torso_whole=15.0, torso_half=14.0)
    # the strip's mesh hangs 8 cm past strip_03, curling in to 19 cm from the spine axis; the cape's tail is 3 cm
    # end_cs and local agree: strip_03 sits at (5, 20, 126) with an identity reference transform
    fit['chains']['strip_01']['tails'] = [{'bone': 'strip_03', 'length_cm': 8.0, 'end_cs': [5, 18.4, 118],
                                           'local': [0.0, -1.6, -8.0]}]
    fit['chains']['cape_01']['tails'] = [{'bone': 'cape_02', 'length_cm': 3.0, 'end_cs': [0, -42, 127],
                                          'local': [0.0, 0.0, -3.0]}]
    col = af.build(_doc(), fit)['colliders']
    tails = col['chains']['strip_01']['tails']
    assert tails == [{'bone': 'strip_03', 'null': 'MT_tail_strip_03', 'local': [0.0, -1.6, -8.0], 'length_cm': 8.0}]
    assert af.add(REF['strip_03'], tails[0]['local']) == pytest.approx([5, 18.4, 118])   # placed where it was fitted
    assert col['chains']['cape_01']['tails'] == []                  # inside the leaf's own particle: no tail
    # the rest capsule now clears the tail's end, the strip's nearest point to the spine (spine_01 -> spine_02 here)
    rest = next(s for s in col['shapes'] if s['name'] == 'rest_strip_01_torso_spine_01')
    assert rest['radius_cm'] == pytest.approx(math.hypot(5, 18.4) - af.PARTICLE_RADIUS_CM - af.REST_GAP_CM, abs=0.01)


def test_flap_gets_a_feather_sized_particle_or_is_dropped_without_a_tip():
    REF['quill'] = [12, 0, 160]
    try:
        doc = _doc()
        doc['secondary']['parts'] += [{'id': 'quill', 'kind': 'flap', 'root': 'quill', 'bones': ['quill']},
                                      {'id': 'stub', 'kind': 'flap', 'root': 'stub', 'bones': ['stub']}]
        REF['stub'] = [-12, 0, 160]
        fit = _fit()
        fit['chains']['quill'] = {'half_width_cm': 2.0, 'tails': [{'bone': 'quill', 'length_cm': 12.0,
                                                                   'end_cs': [24, 0, 160], 'local': [12.0, 0.0, 0.0]}]}
        fit['chains']['stub'] = {'half_width_cm': 1.0, 'tails': []}
        fit['ref_tm'] = {b: {'translation': p, 'rotation_xyzw': ID} for b, p in REF.items()}
        out = af.build(doc, fit)
        quill = out['colliders']['chains']['quill']
        assert quill['particle_radius_cm'] == pytest.approx(3.0)                # a quarter of its 12 cm tip
        assert quill['tails'][0]['null'] == 'MT_tail_quill'
        assert 'stub' not in out['colliders']['chains']
        assert [p['root'] for p in out['secondary']['parts']].count('stub') == 0  # dropped from the parts, with a reason
        assert any('flap stub dropped' in r for r in out['reasons'])
    finally:
        REF.pop('quill', None)
        REF.pop('stub', None)


def test_a_flap_painted_onto_its_host_is_dropped_and_a_free_one_kept():
    REF['pend'], REF['side'] = [0, 20, 150], [8, 20, 160]
    try:
        doc = _doc()
        doc['secondary']['parts'] += [{'id': 'pend', 'kind': 'flap', 'root': 'pend', 'bones': ['pend']},
                                      {'id': 'side', 'kind': 'flap', 'root': 'side', 'bones': ['side']}]
        fit = _fit()
        tip = lambda b, p: [{'bone': b, 'length_cm': 10.0, 'end_cs': [p[0], p[1], p[2] - 10], 'local': [0, 0, -10.0]}]  # noqa
        # the pendant: 75% of its geometry its own (Khaimera's measured 652 / 872); the side piece: none (0 / 121)
        fit['chains']['pend'] = {'half_width_cm': 4.0, 'tails': tip('pend', REF['pend']),
                                 'skin': {'dominant': 872, 'free': 652}}
        fit['chains']['side'] = {'half_width_cm': 2.0, 'tails': tip('side', REF['side']),
                                 'skin': {'dominant': 121, 'free': 0}}
        fit['ref_tm'] = {b: {'translation': p, 'rotation_xyzw': ID} for b, p in REF.items()}
        out = af.build(doc, fit)
        assert 'pend' in out['colliders']['chains'] and 'side' not in out['colliders']['chains']
        assert [p['root'] for p in out['secondary']['parts']].count('side') == 0
        assert any('flap side dropped: painted onto its host (0 of 121' in r for r in out['reasons'])
        # ...unless its behaviour deforms the host by design (soft tissue): then the same skin keeps it
        doc = _doc()
        doc['secondary']['parts'] += [{'id': 'side', 'kind': 'flap', 'root': 'side', 'bones': ['side'],
                                       'preset': 'soft'}]
        out = af.build(doc, fit)
        assert out['colliders']['chains']['side']['behaviour'] == 'soft_tissue'
        assert out['colliders']['chains']['side']['collides_with'] == []          # collision off: no colliders
    finally:
        REF.pop('pend', None)
        REF.pop('side', None)


def test_flap_free_geometry_counts_its_own_helpers_and_needs_a_majority():
    # the necklace: a pendant 75% free, side pieces painted on (every vertex shared with the chest)
    pend = [{'pend': 1.0}] * 75 + [{'pend': 0.6, 'spine_03': 0.4}] * 25
    dom, free, use = af.flap_vertex_sets(pend, 'pend', {'pend'})
    assert (len(dom), len(free), use) == (100, 75, True)
    side = [{'side': 0.6, 'spine_03': 0.4}] * 50
    assert af.flap_vertex_sets(side, 'side', {'side'})[1] == []
    # counterexamples: a flap split 0.6/0.4 with its OWN twist helper is free, not painted...
    feather = [{'f': 0.6, 'f_twist': 0.4}] * 40
    assert len(af.flap_vertex_sets(feather, 'f', {'f', 'f_twist'})[1]) == 40
    # ...and a small free ornament on a flap whose hanging mass is blended does not steer the tip (no majority)
    mixed = [{'m': 1.0}] * 10 + [{'m': 0.6, 'm_twist': 0.4}] * 90
    assert af.flap_vertex_sets(mixed, 'm', {'m'})[2] is False


def test_part_vertex_sets_count_a_chains_bones_together():
    vw = [{'a': 0.5, 'b': 0.5}] * 6 + [{'b': 0.7, 'spine': 0.3}] * 3 + [{'spine': 0.9, 'a': 0.1}] * 2
    dom, free = af.part_vertex_sets(vw, ['a', 'b'])
    assert (len(dom), len(free)) == (9, 6)          # split between its own bones is its own; the body's share is not


def test_an_accessory_is_simulated_only_where_it_hangs_free():
    """#108: an accessory (preset 'accessory' -> trinket, hangs_free) swings only when the fit finds it a piece of its own
    (a majority of the vertices it dominates moved by it alone) that hangs below its pivot; else it keeps its animated
    pose, with the reason in the profile. A chain is judged by its farthest point, bone or tail."""
    REF.update({'charm': [0, 18, 140], 'shelf': [8, -18, 140], 'patch': [-8, 18, 140], 'cord_01': [12, 18, 150],
                'cord_02': [12, 20, 140], 'cord_03': [12, 21, 130]})
    try:
        doc = _doc()
        flap = lambda b: {'id': b, 'kind': 'flap', 'root': b, 'bones': [b], 'preset': 'accessory'}  # noqa: E731
        doc['secondary']['parts'] += [flap('charm'), flap('shelf'), flap('patch'),
                                      {'id': 'cord_01', 'root': 'cord_01', 'bones': ['cord_01', 'cord_02', 'cord_03'],
                                       'preset': 'accessory'}]
        fit = _fit()
        tip = lambda b, d: [{'bone': b, 'length_cm': 8.0, 'end_cs': af.add(REF[b], d), 'local': d}]  # noqa: E731
        fit['chains']['charm'] = {'half_width_cm': 2.0, 'tails': tip('charm', [0, 2, -8]),     # hangs, its own
                                  'skin': {'dominant': 200, 'free': 200}}
        fit['chains']['shelf'] = {'half_width_cm': 2.0, 'tails': tip('shelf', [0, -8, 2]),     # juts out sideways
                                  'skin': {'dominant': 200, 'free': 200}}
        fit['chains']['patch'] = {'half_width_cm': 2.0, 'tails': tip('patch', [0, 1, -8]),     # hangs, but painted on
                                  'skin': {'dominant': 200, 'free': 90}}
        fit['chains']['cord_01'] = {'half_width_cm': 1.0, 'tails': [], 'skin': {'dominant': 160, 'free': 150}}
        fit['ref_tm'] = {b: {'translation': p, 'rotation_xyzw': ID} for b, p in REF.items()}
        out = af.build(doc, fit)
        col = out['colliders']['chains']
        assert col['charm']['behaviour'] == col['cord_01']['behaviour'] == 'trinket'
        assert col['cord_01']['particle_radius_cm'] == 1.5 and col['cord_01']['kind'] == 'chain'
        assert 'shelf' not in col and 'patch' not in col
        assert {p['root'] for p in out['secondary']['parts']} == {'strip_01', 'cape_01', 'charm', 'cord_01'}
        assert 'flap shelf not simulated: does not hang below its pivot (tip 104 deg from straight down)' in out['reasons']
        assert any(r == 'flap patch not simulated: not a piece of its own (90 of 200 vertices its own)'
                   for r in out['reasons'])
        # an accessory the fit measured nothing for (an old fit) is never simulated on a guess
        del fit['chains']['charm']['skin']
        assert 'charm' not in af.build(_doc() | {'secondary': {'parts': [flap('charm')]}}, fit)['colliders']['chains']
        # a part without the flag is untouched by the rule: the same sideways tip on a cloth flap swings
        doc = _doc()
        doc['secondary']['parts'] += [dict(flap('shelf'), preset='cloth')]
        assert af.build(doc, fit)['colliders']['chains']['shelf']['behaviour'] == 'feather'
    finally:
        for b in ('charm', 'shelf', 'patch', 'cord_01', 'cord_02', 'cord_03'):
            REF.pop(b, None)


def test_an_accessory_lying_inside_a_body_shape_keeps_its_animated_pose():
    """#108: an accessory whose tip rests so deep in a body shape that no rest copy fits (a boot's laces: the tail end
    2.1 cm from the calf capsule's axis) lies on the body, not free of it: simulated, the collider held it 33.5 deg off
    the boot on every frame of the round-22 render. It keeps its animated pose, with the reason; one that rests just
    outside the same shape (a zipper pull on the boot's side) still swings."""
    REF.update({'lace': [10, 5, 30], 'pull': [10, 9.5, 30]})
    try:
        doc = _doc()
        flap = lambda b: {'id': b, 'kind': 'flap', 'root': b, 'bones': [b], 'preset': 'accessory'}  # noqa: E731
        doc['secondary']['parts'] += [flap('lace'), flap('pull')]
        fit = _fit()
        tip = lambda b, d: [{'bone': b, 'length_cm': af.norm(d), 'end_cs': af.add(REF[b], d), 'local': d}]  # noqa
        own = {'dominant': 100, 'free': 100}
        fit['chains']['lace'] = {'half_width_cm': 1.0, 'tails': tip('lace', [0, -3, -8]), 'skin': own}  # 2 cm off the axis
        fit['chains']['pull'] = {'half_width_cm': 1.0, 'tails': tip('pull', [0, 1, -3]), 'skin': own}   # 10.5 cm off it
        fit['ref_tm'] = {b: {'translation': p, 'rotation_xyzw': ID} for b, p in REF.items()}
        out = af.build(doc, fit)
        col = out['colliders']['chains']
        assert 'lace' not in col and 'lace' not in {p['root'] for p in out['secondary']['parts']}
        assert any(r.startswith('flap lace not simulated: lies inside calf_l') for r in out['reasons'])
        assert col['pull']['behaviour'] == 'trinket'
        assert af.rest_flap_name('trinket', 'calf_l') in col['pull']['collides_with']
        # judged with the thinnest flap particle: a 12 cm flap whose tip is 5 cm from the axis would get a 3 cm particle
        # of its own (5 - 3 - 2 cm gap leaves no rest copy), but its group gives it 1 cm, and a 2 cm copy fits
        REF['long'] = [10, 8, 34]
        doc['secondary']['parts'] = _doc()['secondary']['parts'] + [flap('long'), flap('pull')]
        fit['chains']['long'] = {'half_width_cm': 1.0, 'tails': tip('long', [0, -3, -11.6]), 'skin': own}
        fit['ref_tm'] = {b: {'translation': p, 'rotation_xyzw': ID} for b, p in REF.items()}
        col = af.build(doc, fit)['colliders']['chains']
        assert 'long' in col and col['long']['particle_radius_cm'] == 1.0
        # the rule is the accessory's (hangs_free): a cloth flap resting as deep is still pushed out, as before
        doc = _doc()
        doc['secondary']['parts'] += [dict(flap('lace'), preset='cloth')]
        assert 'lace' in af.build(doc, fit)['colliders']['chains']
    finally:
        for b in ('lace', 'pull', 'long'):
            REF.pop(b, None)


def test_an_accessory_tip_outside_a_thin_shape_is_not_taken_for_inside_it():
    """The buried rule needs the tip INSIDE the shape: a bead hanging 0.5 cm outside a thin (2.5 cm) calf capsule gets
    no rest copy either (3 cm from the axis less particle and gap leaves under the minimum), but it is not in the body:
    it swings."""
    REF['bead'] = [10, 4, 30]
    try:
        doc = _doc()
        doc['secondary']['parts'] += [{'id': 'bead', 'kind': 'flap', 'root': 'bead', 'bones': ['bead'],
                                       'preset': 'accessory'}]
        fit = _fit()
        for side in ('calf_l', 'calf_r'):
            fit['segments'][side].update(radius_cm=1.5, radius_p50_cm=1.5)
        d = [0, -1, -4]
        fit['chains']['bead'] = {'half_width_cm': 1.0, 'skin': {'dominant': 100, 'free': 100},
                                 'tails': [{'bone': 'bead', 'length_cm': af.norm(d), 'end_cs': af.add(REF['bead'], d),
                                            'local': d}]}
        fit['ref_tm'] = {b: {'translation': p, 'rotation_xyzw': ID} for b, p in REF.items()}
        out = af.build(doc, fit)
        assert 'bead' in out['colliders']['chains'], [r for r in out['reasons'] if 'bead' in r]
    finally:
        REF.pop('bead', None)


def test_a_folded_accessory_chain_is_judged_by_its_end_not_its_farthest_joint():
    """A chain whose middle joint lies deep in the calf and is farther from the root than its end, the end hanging
    outside the calf: its tip is its end (its last tail, else its last bone), so it is not taken for lying inside."""
    REF.update({'cord_01': [10, 12, 40], 'cord_02': [10, 4, 30], 'cord_03': [10, 12, 33]})
    try:
        doc = _doc()
        doc['secondary']['parts'] += [{'id': 'cord_01', 'root': 'cord_01', 'bones': ['cord_01', 'cord_02', 'cord_03'],
                                       'preset': 'accessory'}]
        fit = _fit()
        fit['chains']['cord_01'] = {'half_width_cm': 1.0, 'tails': [], 'skin': {'dominant': 100, 'free': 100}}
        fit['ref_tm'] = {b: {'translation': p, 'rotation_xyzw': ID} for b, p in REF.items()}
        out = af.build(doc, fit)
        assert 'cord_01' in out['colliders']['chains'], [r for r in out['reasons'] if 'cord' in r]
    finally:
        for b in ('cord_01', 'cord_02', 'cord_03'):
            REF.pop(b, None)


def test_a_body_shape_the_flap_groups_drop_is_not_emitted():
    """Phase's chest capsule (round 22): one trinket rested on it (its group got the rest copy), another reached it from
    further off; flap_groups dropped the full shape from the group in favour of the copy, and the shape stayed in
    colliders.shapes with no chain colliding with it. Every emitted shape is one some chain collides with."""
    REF.update({'pull': [10, 9.5, 30], 'far': [10, 17, 40]})
    try:
        doc = _doc()
        flap = lambda b: {'id': b, 'kind': 'flap', 'root': b, 'bones': [b], 'preset': 'accessory'}  # noqa: E731
        doc['secondary']['parts'] += [flap('pull'), flap('far')]
        fit = _fit()
        tip = lambda b, d: [{'bone': b, 'length_cm': af.norm(d), 'end_cs': af.add(REF[b], d), 'local': d}]  # noqa
        own = {'dominant': 100, 'free': 100}
        fit['chains']['pull'] = {'half_width_cm': 1.0, 'tails': tip('pull', [0, 1, -3]), 'skin': own}  # rests on calf_l
        fit['chains']['far'] = {'half_width_cm': 1.0, 'tails': tip('far', [0, 0, -8]), 'skin': own}    # 8 cm off it
        fit['ref_tm'] = {b: {'translation': p, 'rotation_xyzw': ID} for b, p in REF.items()}
        col = af.build(doc, fit)['colliders']
        group = col['chains']['far']['collides_with']
        assert af.rest_flap_name('trinket', 'calf_l') in group and 'calf_l' not in group
        names = [s['name'] for s in col['shapes']]
        assert 'calf_l' not in names
        assert set(names) == {n for c in col['chains'].values() for n in c['collides_with']}
    finally:
        for b in ('pull', 'far'):
            REF.pop(b, None)


def test_a_part_on_one_leg_never_collides_with_the_other_leg():
    """Phase's boot zipper pulls (Charleston, round 34): each pull is a 2.9 cm flap on its calf, and its trinket group's
    union gave it the OTHER leg's thigh. The two legs' shapes pass through each other freely (her calf_l and thigh_r
    capsules overlap on 76 of 111 frames), so on the frames the other thigh's capsule took in the pull's animated tip
    (zipper_l k68, 2.3 cm in; zipper_r k38 and k43, 1.6 and 0.4 cm) the solver threw the pull out of it: 63 / 51 / 31 deg
    off its pose for one frame, against a 9.8 deg cone. A part carried by a limb does not collide with the opposite
    limb's shapes (rest copies included); a part on the trunk keeps both."""
    REF.update({'zip_l': [17.5, 0, 25], 'zip_r': [-17.5, 0, 25], 'pend': [0, 20, 130]})
    try:
        doc = _doc()
        flap = lambda b, parent: {'id': b, 'kind': 'flap', 'root': b, 'bones': [b], 'preset': 'accessory',  # noqa
                                  'parent': parent}
        doc['secondary']['parts'] += [flap('zip_l', 'calf_l'), flap('zip_r', 'calf_r'), flap('pend', 'spine_02')]
        fit = _fit()
        tip = lambda b, d: [{'bone': b, 'length_cm': af.norm(d), 'end_cs': af.add(REF[b], d), 'local': d}]  # noqa
        own = {'dominant': 100, 'free': 100}
        for b, d in (('zip_l', [0, 0, -3]), ('zip_r', [0, 0, -3]), ('pend', [0, 0, -8])):
            fit['chains'][b] = {'half_width_cm': 1.0, 'tails': tip(b, d), 'skin': own}
        fit['ref_tm'] = {b: {'translation': p, 'rotation_xyzw': ID} for b, p in REF.items()}
        col = af.build(doc, fit)['colliders']
        owner = {s['name']: s['owner'] for s in col['shapes']}
        legs = {'l': {'thigh_l', 'calf_l', 'foot_l', 'ball_l'}, 'r': {'thigh_r', 'calf_r', 'foot_r', 'ball_r'}}
        mine = {s: {owner[n] for n in col['chains']['zip_' + s]['collides_with']} for s in 'lr'}
        assert not mine['l'] & legs['r'] and not mine['r'] & legs['l'], mine
        assert 'thigh_l' in mine['l'] and 'thigh_r' in mine['r']                    # its own leg it still meets
        pend = {owner[n] for n in col['chains']['pend']['collides_with']}
        assert {'thigh_l', 'thigh_r'} <= pend                                       # the trunk's part keeps both
        got = {name: roots for name, roots, _spec in af.spawners(col['chains']) if name.startswith('Flaps_')}
        assert sorted(sum(got.values(), [])) == ['pend', 'zip_l', 'zip_r']
        assert all(len(r) == 1 for n, r in got.items() if 'zip_l' in r or 'zip_r' in r), got
        for name, roots, spec in af.spawners(col['chains']):
            for r in roots:
                assert spec['collides_with'] == col['chains'][r]['collides_with']   # the rig binds what the profile says
    finally:
        for b in ('zip_l', 'zip_r', 'pend'):
            REF.pop(b, None)


def test_a_chains_particle_is_at_most_half_its_shortest_joint_link():
    """Phase's teddy bear tail (round 34): 3.5 cm links under the cloth's 5 cm particle, which sat on collider surfaces
    on nearly every frame. A chain's particle radius is capped at half its shortest joint-to-joint link; a tail (past
    the leaf) does not count; a chain with long links keeps its behaviour's radius; an overlap within MARGIN_CM is left
    alone (Khaimera's back loin cloth, 5 cm on a 9.84 cm link); a flap keeps its own rule."""
    REF.update({'tail_01': [0, -25, 100], 'tail_02': [0, -28.5, 100], 'tail_03': [0, -35, 100],
                'loin_01': [0, 25, 100], 'loin_02': [0, 25, 90.16], 'loin_03': [0, 25, 78]})
    try:
        doc = _doc()
        doc['secondary']['parts'] += [{'id': 'tail_01', 'root': 'tail_01', 'bones': ['tail_01', 'tail_02', 'tail_03'],
                                       'preset': 'cloth'},
                                      {'id': 'loin_01', 'root': 'loin_01', 'bones': ['loin_01', 'loin_02', 'loin_03'],
                                       'preset': 'cloth'}]
        fit = _fit()
        d = [0, -1, 0]                                     # a 1 cm tail: shorter than any link, and not counted
        fit['chains']['tail_01'] = {'half_width_cm': 1.0,
                                    'tails': [{'bone': 'tail_03', 'length_cm': 1.0, 'end_cs': af.add(REF['tail_03'], d),
                                               'local': d}]}
        fit['ref_tm'] = {b: {'translation': p, 'rotation_xyzw': ID} for b, p in REF.items()}
        col = af.build(doc, fit)['colliders']['chains']
        assert col['tail_01']['particle_radius_cm'] == 1.75                       # 3.5 cm link / 2
        assert col['loin_01']['particle_radius_cm'] == af.PARTICLE_RADIUS_CM      # 0.16 cm overlap: within the margin
        assert col['cape_01']['particle_radius_cm'] == af.PARTICLE_RADIUS_CM      # a 20 cm link: the 5 cm default
        assert col['strip_01']['particle_radius_cm'] == af.PARTICLE_RADIUS_CM     # 12 cm links
    finally:
        for b in ('tail_01', 'tail_02', 'tail_03', 'loin_01', 'loin_02', 'loin_03'):
            REF.pop(b, None)


def test_only_a_short_flap_is_spared_the_opposite_limb_a_chain_keeps_it():
    """The opposite-limb rule is for short flaps (single-bone pieces) only: a chain on a thigh is long enough to swing
    into the other leg and keeps colliding with it; a flap on a forearm drops the other arm's shapes, its own kept."""
    flap = {'kind': 'flap', 'parent': 'lowerarm_l'}
    assert af.opposite_limb_owners(flap, ARM_ROLES) == {'upperarm_r', 'lowerarm_r', 'hand_r'}
    assert af.opposite_limb_owners({'parent': 'thigh_l'}, ARM_ROLES) == set()          # a chain: none barred
    assert af.opposite_limb_owners({'kind': 'flap', 'parent': 'spine_02'}, ARM_ROLES) == set()
    doc = dict(_doc(), roles=ARM_ROLES)
    doc['secondary']['parts'] += [
        {'id': 'garter_01', 'root': 'garter_01', 'bones': ['garter_01', 'garter_02'], 'preset': 'cloth',
         'parent': 'thigh_l'},
        {'id': 'cuff', 'kind': 'flap', 'root': 'cuff', 'bones': ['cuff'], 'preset': 'accessory', 'parent': 'lowerarm_l'}]
    fit = _arm_fit()
    fit['ref_cs'].update(garter_01=[12, 14, 75], garter_02=[12, 15, 62], cuff=[21, 6, 112])
    fit['ref_tm'].update({b: {'translation': fit['ref_cs'][b], 'rotation_xyzw': ID}
                          for b in ('garter_01', 'garter_02', 'cuff')})
    d = [0, 0, -3]
    fit['chains']['garter_01'] = {'half_width_cm': 2.0}
    fit['chains']['cuff'] = {'half_width_cm': 1.0, 'skin': {'dominant': 100, 'free': 100},
                             'tails': [{'bone': 'cuff', 'length_cm': 3.0, 'end_cs': af.add(fit['ref_cs']['cuff'], d),
                                        'local': d}]}
    out = af.build(doc, fit)
    col = out['colliders']
    owner = {s['name']: s['owner'] for s in col['shapes']}
    garter = {owner[n] for n in col['chains']['garter_01']['collides_with']}
    assert 'thigh_r' in garter and 'thigh_l' in garter, garter                     # the chain keeps the other leg
    cuff = {owner[n] for n in col['chains']['cuff']['collides_with']}
    assert not cuff & {'upperarm_r', 'lowerarm_r', 'hand_r'}, cuff                 # the flap drops the other arm
    assert cuff, [r for r in out['reasons'] if 'cuff' in r]


def test_a_flap_is_not_dropped_for_lying_inside_an_opposite_limb_shape_it_never_meets():
    """The 'lies inside the body' drop (hangs_free) and the reach loop judge the same eligible shapes: a pull on the left
    calf whose tip sits on the axis of the right thigh's capsule in the reference pose was dropped for lying inside it,
    a shape it was never to collide with. It is simulated, and collides with no right-leg shape."""
    REF['zbad'] = [-10, 0, 74]
    try:
        doc = _doc()
        doc['secondary']['parts'] += [{'id': 'zbad', 'kind': 'flap', 'root': 'zbad', 'bones': ['zbad'],
                                       'preset': 'accessory', 'parent': 'calf_l'}]
        fit = _fit()
        d = [0, 0, -3]
        fit['chains']['zbad'] = {'half_width_cm': 1.0, 'skin': {'dominant': 100, 'free': 100},
                                 'tails': [{'bone': 'zbad', 'length_cm': 3.0, 'end_cs': af.add(REF['zbad'], d),
                                            'local': d}]}
        fit['ref_tm'] = {b: {'translation': p, 'rotation_xyzw': ID} for b, p in REF.items()}
        out = af.build(doc, fit)
        assert not [r for r in out['reasons'] if 'zbad' in r and 'lies inside' in r], out['reasons']
        col = out['colliders']
        assert 'zbad' in col['chains']
        owner = {s['name']: s['owner'] for s in col['shapes']}
        assert not {owner[n] for n in col['chains']['zbad']['collides_with']} & {'thigh_r', 'calf_r', 'foot_r'}
        # the same tip under a trunk part, which may meet the right thigh, is still dropped
        doc = _doc()
        doc['secondary']['parts'] += [{'id': 'zbad', 'kind': 'flap', 'root': 'zbad', 'bones': ['zbad'],
                                       'preset': 'accessory', 'parent': 'pelvis'}]
        out = af.build(doc, fit)
        assert any('zbad' in r and 'lies inside thigh_r' in r for r in out['reasons']), out['reasons']
    finally:
        REF.pop('zbad', None)


def test_spawners_give_a_short_flap_its_own_spawner_with_its_scaled_cone():
    """#108: flaps of one group share one spawner unless a member's cone differs (dyn_behaviours.part_angle_limit, a
    part shorter than its behaviour's reference_cm): those get a spawner per cone, carrying it as angle_limit."""
    base = {'kind': 'flap', 'group': 'trinket', 'collides_with': ['neck'], 'particle_radius_cm': 1.0,
            'behaviour': 'trinket'}
    chains = {'bear': dict(base, tails=[{'length_cm': 7.66}]), 'chain': dict(base, tails=[{'length_cm': 17.9}]),
              'zip_l': dict(base, tails=[{'length_cm': 3.0}]), 'zip_r': dict(base, tails=[{'length_cm': 3.0}]),
              'tiny': dict(base, tails=[{'length_cm': 1.5}])}
    got = {name: (roots, spec) for name, roots, spec in af.spawners(chains)}
    assert sorted(got) == ['Flaps_trinket', 'Flaps_trinket__limit10p0', 'Flaps_trinket__limit5p0']
    assert got['Flaps_trinket'][0] == ['bear', 'chain'] and 'angle_limit' not in got['Flaps_trinket'][1]
    assert got['Flaps_trinket__limit10p0'][0] == ['zip_l', 'zip_r']
    assert got['Flaps_trinket__limit10p0'][1]['angle_limit'] == 10.0
    assert got['Flaps_trinket__limit5p0'][1]['angle_limit'] == 5.0
    # an experiment's library (the rig build's) decides, not the file's
    lib = af.dyn_behaviours.load({'trinket': {'reference_cm': 2.0}})
    assert [n for n, _r, _s in af.spawners(chains, lib)] == ['Flaps_trinket', 'Flaps_trinket__limit18p8']


def test_spawners_split_flaps_by_behaviour_group():
    chains = {'f1': {'kind': 'flap', 'group': 'pendant', 'collides_with': ['neck'], 'particle_radius_cm': 2.0,
                     'behaviour': 'pendant'},
              'f2': {'kind': 'flap', 'group': 'default', 'collides_with': ['neck'], 'particle_radius_cm': 2.0,
                     'behaviour': 'default'}}
    got = {name: roots for name, roots, _spec in af.spawners(chains)}
    assert got == {'Flaps_default': ['f2'], 'Flaps_pendant': ['f1']}


def test_build_groups_flaps_by_behaviour_so_one_group_never_resizes_another():
    REF.update({'qa': [12, 0, 160], 'qb': [-12, 0, 160]})
    try:
        doc = _doc()
        doc['secondary']['parts'] += [{'id': 'qa', 'kind': 'flap', 'root': 'qa', 'bones': ['qa'], 'preset': 'cloth'},
                                      {'id': 'qb', 'kind': 'flap', 'root': 'qb', 'bones': ['qb'], 'preset': 'strap'}]
        doc['secondary']['behaviours'] = {'qb': 'pendant'}
        fit = _fit()
        for b, end in (('qa', [24, 0, 160]), ('qb', [-24, 0, 160])):
            fit['chains'][b] = {'half_width_cm': 2.0, 'tails': [{'bone': b, 'length_cm': 12.0, 'end_cs': end,
                                                                 'local': [12.0 if b == 'qa' else -12.0, 0.0, 0.0]}]}
        fit['ref_tm'] = {b: {'translation': p, 'rotation_xyzw': ID} for b, p in REF.items()}
        col = af.build(doc, fit)['colliders']['chains']
        assert col['qa']['behaviour'] == col['qa']['group'] == 'feather'
        assert col['qb']['behaviour'] == col['qb']['group'] == 'pendant'             # the profile's pick
        with pytest.raises(ValueError, match='did not find'):
            doc2 = _doc()
            doc2['secondary']['behaviours'] = {'ghost': 'pendant'}
            af.build(doc2, fit)
    finally:
        REF.pop('qa', None)
        REF.pop('qb', None)


def test_a_hub_attachment_pick_is_resolved_into_its_chain_and_checked():
    # a belt hub at the front of the hips: a strip and a pouch hang from it; the pouch picks its own behaviour
    REF.update({'hub': [0, 25, 100], 'hub_strip': [5, 26, 98], 'hub_strip_02': [5, 27, 80], 'hub_pouch': [-5, 26, 98]})
    try:
        doc = _doc()
        doc['secondary']['parts'] += [{'id': 'hub', 'root': 'hub', 'preset': 'strap',
                                       'bones': ['hub', 'hub_strip', 'hub_strip_02', 'hub_pouch']}]
        doc['secondary']['behaviours'] = {'hub/hub_pouch': 'heavy_pouch'}
        fit = _fit()
        fit['chains']['hub'] = {'half_width_cm': 6.0, 'tails': []}
        fit['ref_tm'] = {b: {'translation': p, 'rotation_xyzw': ID} for b, p in REF.items()}
        col = af.build(doc, fit)['colliders']['chains']
        assert col['hub']['behaviour'] == 'heavy_strap'                      # the chain keeps its own
        assert col['hub']['attachments'] == {'hub_pouch': 'heavy_pouch'}
        assert 'attachments' not in col['strip_01']
        for bad, err in (({'ghost/hub_pouch': 'heavy_pouch'}, 'did not find'),
                         ({'hub/hub': 'heavy_pouch'}, 'below its root'),
                         ({'hub/nope': 'heavy_pouch'}, 'below its root'),
                         ({'strip_01/strip_02': 'heavy_pouch'}, 'not a rigid hub'),
                         ({'hub/hub_pouch': 'nope'}, 'unknown behaviour'),
                         ({'hub/hub_pouch': 'heavy_strap/x'}, 'unknown behaviour')):
            doc2 = _doc()
            doc2['secondary']['parts'] = doc['secondary']['parts']
            doc2['secondary']['behaviours'] = bad
            with pytest.raises(ValueError, match=err):
                af.build(doc2, fit)
    finally:
        for b in ('hub', 'hub_strip', 'hub_strip_02', 'hub_pouch'):
            REF.pop(b, None)


def test_flap_groups_write_one_collision_model_that_spawners_read():
    rest = af.rest_flap_name('cloth', 'head')
    chains = {'cape_01': {'kind': 'chain', 'collides_with': ['torso'], 'particle_radius_cm': 5.0},
              'f1': {'kind': 'flap', 'collides_with': [rest, 'neck'], 'particle_radius_cm': 3.0, 'behaviour': 'cloth'},
              'f2': {'kind': 'flap', 'collides_with': ['head', 'neck'], 'particle_radius_cm': 2.0, 'behaviour': 'cloth'},
              'h1': {'kind': 'flap', 'collides_with': ['head'], 'particle_radius_cm': 1.5, 'behaviour': 'hair'}}
    af.flap_groups(chains, {'cape_01': 'cloth', 'f1': 'cloth', 'f2': 'cloth', 'h1': 'hair'})
    # every cloth flap now states the group's union (full head dropped for its rest copy) and smallest radius ...
    assert chains['f1']['collides_with'] == chains['f2']['collides_with'] == ['neck', rest]
    assert chains['f1']['particle_radius_cm'] == chains['f2']['particle_radius_cm'] == 2.0
    assert chains['cape_01']['collides_with'] == ['torso']               # chains keep their own model
    got = {name: (roots, spec) for name, roots, spec in af.spawners(chains)}
    assert got['Chain_cape_01'][0] == ['cape_01'] and got['Flaps_cloth'][0] == ['f1', 'f2']
    assert got['Flaps_hair'][1]['collides_with'] == ['head']
    chains['f2']['particle_radius_cm'] = 4.0                             # ... and spawners refuse a member that differs
    with pytest.raises(ValueError):
        af.spawners(chains)
    chains['f2']['particle_radius_cm'] = 2.0
    chains['f2']['behaviour'] = 'strap'                                  # same group, a different behaviour: stale
    with pytest.raises(ValueError):
        af.spawners(chains)


def test_posed_distance_matches_the_reference_pose():
    """A shape placed by its owner's reference transform is where the reference pose has it (validation relies on it)."""
    col = af.build(_doc(), _fit(torso_whole=15.0, torso_half=14.0))['colliders']
    s = next(s for s in col['shapes'] if s['name'] == 'torso_spine_02')
    p = [3.0, 25.0, 140.0]
    assert af.posed_distance(p, s, list(REF['spine_02']) + ID) == pytest.approx(af._shape_distance(p, s), abs=1e-6)


def test_capsule_local_transform_maps_axis():
    doc = af.build(_doc(), _fit(torso_whole=15.0, torso_half=14.0))
    caps = [s for s in doc['colliders']['shapes'] if s['type'] == 'capsule' and s['a_cs'] != s['b_cs']]
    for s in caps:
        axis = af.unit(af.sub(s['b_cs'], s['a_cs']))
        assert _close(af.qrot(s['local']['rotation_xyzw'], [0, 0, 1]), axis, 1e-4)   # identity owner transform, so local == cs
        assert s['local']['length_cm'] == pytest.approx(math.dist(s['a_cs'], s['b_cs']), abs=0.01)


def _strip(width, thick, length=20.0, n=8, tilt_deg=0.0, y0=0.0):
    """Vertices of a strip hanging down -Z from (0, y0, 0): width along X, thickness along Y (tilted about Z)."""
    t = math.radians(tilt_deg)
    pts = []
    for i in range(n):
        for j in range(n):
            for k in (-1, 1):
                x, y, z = (i / (n - 1) - 0.5) * width, k * thick / 2.0, -(j / (n - 1)) * length
                pts.append([x * math.cos(t) - y * math.sin(t), y0 + x * math.sin(t) + y * math.cos(t), z])
    return pts


def test_sym3_eigen_recovers_a_rotated_diagonal():
    lam, vec = af.sym3_eigen([[2.0, 1.0, 0.0], [1.0, 2.0, 0.0], [0.0, 0.0, 5.0]])
    assert lam == pytest.approx([1.0, 3.0, 5.0], abs=1e-9)
    assert abs(abs(af.dot(vec[0], af.unit([1, -1, 0]))) - 1.0) < 1e-9


def test_face_normal_of_a_flat_strip_points_away_from_the_host():
    pts = _strip(8.0, 0.4, tilt_deg=20.0, y0=10.0)                 # in front of the body (+Y)
    n, flat = af.face_normal(pts, [1.0] * len(pts), [0, 10, 0], [0, 10, -20], [0, 0, 0])
    assert flat < af.FACE_MAX_FLAT
    t = math.radians(20.0)
    assert _close(n, [-math.sin(t), math.cos(t), 0.0], 1e-6)       # the tilted thickness axis, signed outward (+Y)
    back = _strip(8.0, 0.4, y0=-10.0)                              # behind the body: outward is -Y
    n, _ = af.face_normal(back, [1.0] * len(back), [0, -10, 0], [0, -10, -20], [0, 0, 0])
    assert _close(n, [0, -1, 0], 1e-6)


def test_face_normal_refuses_tubes_lines_and_too_few_vertices():
    tube = _strip(4.0, 4.0)
    n, why = af.face_normal(tube, [1.0] * len(tube), [0, 0, 0], [0, 0, -20], [0, -10, 0])
    assert n is None and 'not flat' in why
    line = [[0.0, 0.0, -float(z)] for z in range(40)]
    n, why = af.face_normal(line, [1.0] * len(line), [0, 0, 0], [0, 0, -20], [0, -10, 0])
    assert n is None and 'line' in why
    few = _strip(8.0, 0.4, n=2)
    n, why = af.face_normal(few, [1.0] * len(few), [0, 0, 0], [0, 0, -20], [0, -10, 0])
    assert n is None and 'vertices' in why


def _cone(r_near, r_far, length=40.0, rings=20, around=36, offset=(0.0, 0.0)):
    """Skin points around an axis parallel to z (shifted by offset) from 0 to -length, tapering r_near -> r_far."""
    pts = []
    for i in range(rings + 1):
        z = -length * i / rings
        r = r_near + (r_far - r_near) * i / rings
        pts += [[offset[0] + r * math.cos(2 * math.pi * k / around), offset[1] + r * math.sin(2 * math.pi * k / around),
                 z] for k in range(around)]
    return pts


def _uncovered(pts, cap):
    """The most any point sticks out of a tapered capsule (cm; <= 0 when every point is inside)."""
    a, b = cap['near'], cap['far']
    rn, rf = cap['radius_cm']
    worst = -1e9
    for p in pts:
        t, q = af.seg_closest(p, a, b)
        worst = max(worst, math.dist(p, q) - (rn + (rf - rn) * t))
    return worst


def test_the_skin_capsule_covers_a_tapered_limb_end_to_end():
    skin = _cone(9.0, 5.0)
    cap = af.skin_capsule(skin, [0, 0, 0], [0, 0, -40])
    assert 8.8 < cap['radius_cm'][0] < 9.6 and 4.8 < cap['radius_cm'][1] < 5.6        # the taper, per end
    assert _uncovered(skin, cap) < 0.15                                                  # and it covers it


def test_a_limb_off_its_bone_is_centred_on_the_limb_not_the_bone():
    # the reproduction: a 10 cm limb 3 cm off its bone read 9.6 cm about the bone
    skin = _cone(10.0, 10.0, offset=(3.0, 0.0))
    cap = af.skin_capsule(skin, [0, 0, 0], [0, 0, -40])
    assert abs(cap['near'][0] - 3.0) < 0.3 and abs(cap['far'][0] - 3.0) < 0.3
    assert 9.8 < cap['radius_cm'][0] < 10.6 and _uncovered(skin, cap) < 0.15


def _oval(rx, ry, length=40.0, rings=10, around=48):
    """An elliptic cylinder along -Z from the origin: wide in x, narrow in y."""
    return [[rx * math.cos(2 * math.pi * k / around), ry * math.sin(2 * math.pi * k / around), -length * i / rings]
            for i in range(rings + 1) for k in range(around)]


def _intrusion(pts, cap, thickness):
    """The most any point sits inside a tapered capsule grown by thickness (cm; <= 0 when all clear)."""
    return max(-_dist_out for _dist_out in
               (math.dist(p, af.seg_closest(p, cap['near'], cap['far'])[1]) - thickness -
                (cap['radius_cm'][0] + (cap['radius_cm'][1] - cap['radius_cm'][0]) *
                 af.seg_closest(p, cap['near'], cap['far'])[0]) for p in pts))


def test_a_garment_resting_on_an_oval_limbs_narrow_side_is_never_pushed_off_it():
    # Aurora's dress stood off her hip in a shelf where its simulation began; the cover of an oval
    # limb overshoots its narrow side, where the dress hangs
    skin = _oval(12.0, 8.0)
    dress = [[x, 8.5, -40.0 * i / 10] for i in range(11) for x in (-3.0, 0.0, 3.0)]   # on the narrow side, 0.5 off
    plain = af.skin_capsule(skin, [0, 0, 0], [0, 0, -40])
    assert _intrusion(dress, plain, 1.0) > 4.0                    # the cover alone would shove it 4.4 cm out
    cap = af.skin_capsule(skin, [0, 0, 0], [0, 0, -40], garment=[(p, 1.0) for p in dress])
    # now no rest point is more than its thickness inside it: held off by its thickness, plus one of error
    assert _intrusion(dress, cap, 1.0) <= 2.0 + 0.01
    assert cap['garment']['points'] > 0 and cap['garment']['unmet_cm'] == 0.0 and cap['garment']['inside_cm'] <= 1.0
    # shrinking on the bone alone (to 7.5) would bare 4.5 cm of the wide sides; moved off the garment and given the
    # thickness it bares under 2, and stands no further off the skin anywhere than the cover did: never 16 cm behind
    assert cap['garment']['moved_cm'][0] > 0.5 and cap['garment']['exposed_cm'] < 2.0
    assert cap['near'][1] - cap['radius_cm'][0] > -12.1


def test_a_garment_the_skin_can_balance_is_pushed_no_more_than_the_skin_is_exposed():
    # a round limb with the dress 0.5 cm in front of it: neither error need reach the thickness, and they meet
    skin = _cone(9.0, 9.0)
    dress = [[x, 9.5, -40.0 * i / 10] for i in range(1, 10) for x in (-2.0, 0.0, 2.0)]
    cap = af.skin_capsule(skin, [0, 0, 0], [0, 0, -40], garment=[(p, 1.0) for p in dress])
    g = cap['garment']
    assert g['inside_cm'] < 1.0 and g['exposed_cm'] <= g['inside_cm'] + 0.05


def test_a_garment_far_from_the_limb_leaves_the_cover_alone():
    skin = _cone(9.0, 5.0)
    far = [[30.0, 0.0, -20.0], [0.0, -30.0, -5.0]]
    assert af.skin_capsule(skin, [0, 0, 0], [0, 0, -40], garment=[(p, 1.0) for p in far])['radius_cm'] == \
        af.skin_capsule(skin, [0, 0, 0], [0, 0, -40])['radius_cm']


def test_a_garment_inside_the_skin_never_shrinks_the_collider_below_the_skins_core():
    # the art's own overlap (cloth modelled into the skin) is the penetration measure's allowance, not the collider's
    skin = _cone(9.0, 9.0)
    sunk = [[0.0, 2.0, -20.0], [3.0, 0.0, -5.0]]
    cap = af.skin_capsule(skin, [0, 0, 0], [0, 0, -40], garment=[(p, 1.0) for p in sunk])
    assert cap['radius_cm'][0] > 8.5 and cap['radius_cm'][1] > 8.5


def test_no_limb_is_read_from_too_few_directions():
    assert af.skin_capsule([], [0, 0, 0], [0, 0, -40]) is None
    assert af.skin_capsule([[30.0, 0.0, -8.0]], [0, 0, 0], [0, 0, -40]) is None


def test_a_links_radius_is_how_far_most_of_the_mesh_it_moves_lies_from_it():
    # ten vertices around a link down -Z at 1..10 cm from it, and one past its end (measured to the end point)
    pts = [[float(r), 0.0, -10.0] for r in range(1, 11)] + [[0.0, 0.0, -30.0]]
    got = af.link_radius([0, 0, 0], [0, 0, -20], pts)
    # the 80th percentile (nearest rank, as the intake's other widths) of 1, 2, ..., 10, 10
    assert af.LINK_PCT == 80 and got['samples'] == 11 and got['radius_cm'] == pytest.approx(9.0, abs=0.01)
    assert af.link_radius([0, 0, 0], [0, 0, -20], [])['radius_cm'] is None


def _linked_fit(links, tail_cm=70.0):
    # a 70 cm tail: longer than a thigh (13 cm with the margin) and a 5 cm particle can straddle (35 cm), so the cape
    # gets a helper chain (dyn_dense.select); a 12 cm one does not
    fit = _fit(torso_whole=15.0, torso_half=14.0)
    fit['chains']['cape_01']['tails'] = [{'bone': 'cape_02', 'length_cm': tail_cm, 'end_cs': [0, -42, 130 - tail_cm],
                                          'local': [0.0, 0.0, -tail_cm]}]
    fit['chains']['cape_01']['links'] = links
    return fit


def test_link_radii_are_written_only_for_a_chain_that_gets_a_helper_chain():
    links = [{'bone': 'cape_01', 'radius_cm': 9.5, 'samples': 40},
             {'bone': 'cape_02', 'radius_cm': 11.25, 'samples': 30}]
    doc = af.build(_doc(), _linked_fit(links, tail_cm=12.0))
    assert 'link_radius_cm' not in doc['colliders']['chains']['cape_01']
    assert 'cape_01 link radii not used: every link short enough' in doc['reasons']


def test_a_regeneration_that_would_drop_measured_link_radii_is_named():
    links = [{'bone': 'cape_01', 'radius_cm': 9.5, 'samples': 40},
             {'bone': 'cape_02', 'radius_cm': 11.25, 'samples': 30}]
    old = af.build(_doc(), _linked_fit(links))
    assert af.lost_link_radii(old, af.build(_doc(), _linked_fit(links))) == []
    assert af.lost_link_radii(old, af.build(_doc(), _linked_fit(None))) == ['cape_01']    # a fit without them
    assert af.lost_link_radii(None, old) == []


def test_a_chain_measured_link_by_link_carries_its_link_radii_into_the_profile_with_a_reason():
    links = [{'bone': 'cape_01', 'radius_cm': 9.5, 'samples': 40},
             {'bone': 'cape_02', 'radius_cm': 11.25, 'samples': 30}]
    doc = af.build(_doc(), _linked_fit(links))
    assert doc['colliders']['chains']['cape_01']['link_radius_cm'] == [9.5, 11.25]
    assert any(r.startswith('cape_01 link radii') for r in doc['reasons'])
    assert 'link_radius_cm' not in doc['colliders']['chains']['strip_01']      # not measured: nothing, no reason
    assert not any(r.startswith('strip_01 link radii') for r in doc['reasons'])


def test_a_lone_dense_chain_gets_no_soft_links_and_the_profile_no_chain_links_entry():
    links = [{'bone': 'cape_01', 'radius_cm': 9.5, 'samples': 40},
             {'bone': 'cape_02', 'radius_cm': 11.25, 'samples': 30}]
    doc = af.build(_doc(), _linked_fit(links))
    assert 'link_radius_cm' in doc['colliders']['chains']['cape_01']
    assert 'chain_links' not in doc['colliders'] and not any('linked softly' in r for r in doc['reasons'])


def _linked_profile(chains=('a', 'b'), dense=('a', 'b'), links=(('a', 'b'),)):
    return {'colliders': {'chains': {r: dict({'particle_radius_cm': 1.5}, **({'link_radius_cm': [8.0, 8.0]}
                                                                              if r in dense else {}))
                                     for r in chains},
                          'chain_links': [{'chains': list(p), 'pairs': [[1, 1]], 'strength_hz': 3.0,
                                           'damping_ratio': 1.0, 'clearance_cm': -2.0} for p in links]}}


def test_a_regeneration_that_would_drop_a_soft_link_between_chains_still_dense_is_named():
    old = _linked_profile()
    assert af.lost_chain_links(old, _linked_profile()) == []
    assert af.lost_chain_links(old, _linked_profile(links=())) == ['a+b']     # new geometry, both still dense: refused
    assert af.lost_chain_links(None, old) == [] and af.lost_chain_links(_linked_profile(links=()), old) == []


def _with_contact(doc):
    for e in doc['colliders']['chain_links']:
        e['contact'] = {'radius_cm': 3.5, 'helpers': {r: [2, 2] for r in e['chains']}}
    return doc


def test_a_regeneration_that_keeps_the_springs_but_drops_the_contact_is_named():
    # the weak springs alone let the strands pass through each other: losing the contact is losing the link's point
    old = _with_contact(_linked_profile())
    assert af.lost_chain_links(old, _with_contact(_linked_profile())) == []
    assert af.lost_chain_links(old, _linked_profile()) == ['a+b contact']
    assert af.lost_chain_links(old, _linked_profile(links=())) == ['a+b']        # the whole link: named once
    assert af.lost_chain_links(_linked_profile(), _with_contact(_linked_profile())) == []   # gaining it is fine


def test_a_linked_pairs_reason_names_its_springs_and_its_contact():
    entry = _with_contact(_linked_profile())['colliders']['chain_links'][0]
    text = af.link_reason(entry)
    assert 'linked softly (3.0 Hz, damping ratio 1.0)' in text and 'contact helpers of 3.5 cm radius' in text
    assert 'contact' not in af.link_reason(_linked_profile()['colliders']['chain_links'][0])


def test_a_soft_link_removed_with_one_of_its_chains_is_left_to_the_gate_that_names_that_removal():
    # the part removed on purpose (hero_intake --accept-parts names the parts change), or a chain off the dense solver
    # (lost_link_radii names and refuses that): its links go with it, and are not named a second time here
    old = _linked_profile()
    assert af.lost_chain_links(old, _linked_profile(chains=('a',), dense=('a',), links=())) == []
    assert af.lost_chain_links(old, _linked_profile(dense=('a',), links=())) == []
    assert af.lost_link_radii(old, _linked_profile(dense=('a',), links=())) == ['b']


def _thigh_strip(ref_tm_drop=()):
    """A measured strip resting against the front of the right thigh (Phase's teddy bear tail on a live intake): it
    gets a rest copy of the thigh, a limb by its owner, and its link radii are judged against that copy."""
    doc = _doc()
    doc['secondary']['parts'].append({'root': 'skirt_01', 'bones': ['skirt_01', 'skirt_02']})
    fit = _fit(torso_whole=15.0, torso_half=14.0)
    ref = dict(REF, skirt_01=[-10, 14, 92], skirt_02=[-10, 15, 78])
    fit['ref_cs'] = ref
    fit['ref_tm'] = {b: {'translation': p, 'rotation_xyzw': ID} for b, p in ref.items() if b not in ref_tm_drop}
    fit['chains']['skirt_01'] = {'half_width_cm': 4.0, 'links': [{'bone': 'skirt_01', 'radius_cm': 6.0, 'samples': 40}],
                                 'tails': [{'bone': 'skirt_02', 'length_cm': 40.0, 'end_cs': [-10, 16, 38],
                                            'local': [0.0, 0.0, -40.0]}]}
    fit['chains']['skirt_01']['links'].append({'bone': 'skirt_02', 'radius_cm': 6.0, 'samples': 30})
    return doc, fit


def test_a_measured_chain_resting_on_a_limb_is_judged_against_its_localized_rest_copy():
    """Live intake, 2026-12-05: the rest copy of a limb was localized only after every chain was done, so the dense
    rule, reading the copy's owner-relative size, raised KeyError 'local'. The copy is localized when it is made."""
    doc, fit = _thigh_strip()
    out = af.build(doc, fit)
    chain = out['colliders']['chains']['skirt_01']
    assert 'rest_skirt_01_thigh_r' in chain['collides_with']
    rest = next(s for s in out['colliders']['shapes'] if s['name'] == 'rest_skirt_01_thigh_r')
    assert rest['local']['radius_cm'] == rest['radius_cm'] < next(
        s for s in out['colliders']['shapes'] if s['name'] == 'thigh_r')['radius_cm']
    assert any(r.startswith('skirt_01 link radii') for r in out['reasons'])


def test_a_limb_collider_that_cannot_be_localized_is_a_reason_not_a_crash():
    doc, fit = _thigh_strip(ref_tm_drop=('thigh_r',))
    out = af.build(doc, fit)
    assert 'link_radius_cm' not in out['colliders']['chains']['skirt_01']
    why = next(r for r in out['reasons'] if r.startswith('skirt_01 link radii not used'))
    assert 'not localized' in why and 'thigh_r' in why


def test_link_radii_that_miss_a_segment_are_not_used():
    doc = af.build(_doc(), _linked_fit([{'bone': 'cape_01', 'radius_cm': 9.5, 'samples': 40},
                                        {'bone': 'cape_02', 'radius_cm': None, 'samples': 0}]))
    assert 'link_radius_cm' not in doc['colliders']['chains']['cape_01']
    assert any(r.startswith('cape_01 link radii not used') for r in doc['reasons'])
