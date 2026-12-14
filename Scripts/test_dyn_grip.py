"""A held prop gets a grip with no hand-set data: intake finds the prop, dyn_hero derives the hands, the ABP build picks
the hero's own non-additive jog pose."""
import hero_intake_core as core
import dynamics_graph as abp
import dyn_hero


def test_held_props_are_prop_bones_under_a_hand():
    skel = {'bones': ['root', 'hand_r', 'weapon', 'hand_l', 'index_01_l', 'sword_tip', 'belt_sword'],
            'parents': {'hand_r': 'root', 'weapon': 'hand_r', 'hand_l': 'root', 'index_01_l': 'hand_l',
                        'sword_tip': 'index_01_l', 'belt_sword': 'root'}}
    roles = {'hand_l': 'hand_l', 'hand_r': 'hand_r'}
    got = core.held_props(skel, roles, {'weapon': 725, 'sword_tip': 30, 'belt_sword': 400, 'index_01_l': 200})
    assert got == [{'bone': 'weapon', 'hand': 'hand_r', 'verts': 725},
                   {'bone': 'sword_tip', 'hand': 'hand_l', 'verts': 30}]          # a sheathed sword is not held
    assert core.held_props(skel, roles, {'weapon': 5}) == []                     # moves no geometry


def _fit_module():
    """hero_intake_fit (an editor script) loaded on the host with a stand-in `unreal`, for its pure prop_capsule."""
    import importlib.util
    import os
    import sys
    import types
    here = os.path.dirname(os.path.abspath(__file__))
    fake = types.ModuleType('unreal')
    fake.Paths = types.SimpleNamespace(project_dir=lambda: os.path.dirname(here),
                                       convert_relative_path_to_full=lambda p: p)
    old = sys.modules.get('unreal')
    sys.modules['unreal'] = fake
    try:
        spec = importlib.util.spec_from_file_location('hero_intake_fit_host', os.path.join(here, 'hero_intake_fit.py'))
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
    finally:
        if old is None:
            sys.modules.pop('unreal', None)
        else:
            sys.modules['unreal'] = old
    return mod


def test_a_held_props_extent_is_a_capsule_along_its_own_vertices():
    """#65: a pole 100 cm along a tilted axis, 3 cm thick, with a flared head: the capsule runs along the pole, its
    round ends reach the tips, the radius is the 90th percentile and the flare is radius_max."""
    import math
    fit = _fit_module()
    ax = [0.6, 0.0, 0.8]
    pts = []
    for i in range(201):
        t = -50.0 + i * 0.5
        for k in range(8):
            a = k * math.pi / 4
            r = 12.0 if (t > 45.0 and k == 0) else 3.0                  # one flared blade edge at the head
            off = [r * math.cos(a) * 0.8, r * math.sin(a), -r * math.cos(a) * 0.6]     # perpendicular to ax
            pts.append([10.0 + t * ax[0] + off[0], 5.0 + off[1], 100.0 + t * ax[2] + off[2]])
    cap = fit.prop_capsule(pts)
    a, b = cap['a_cs'], cap['b_cs']
    d = [b[i] - a[i] for i in range(3)]
    n = math.sqrt(sum(c * c for c in d))
    assert abs(abs(sum(d[i] / n * ax[i] for i in range(3))) - 1.0) < 1e-4          # along the pole
    assert abs(cap['radius_cm'] - 3.0) < 0.2 and cap['radius_max_cm'] > 11.0     # the flare moves the axis a little
    assert abs(n + 2 * cap['radius_cm'] - cap['length_cm']) < 0.02                  # the round ends reach the tips
    assert abs(cap['length_cm'] - 100.0) < 1.0
    assert fit.prop_capsule(pts[:3]) == {'samples': 3}


def test_a_held_props_radius_follows_its_shape_along_the_axis():
    """#65: a 3 cm haft with a 12 cm head over its last 15 cm: the stations (no slice longer than 15 cm) give the
    haft its own radius and the head its own, where one radius for the whole prop gives one or the other."""
    import math
    fit = _fit_module()
    pts = []
    for i in range(401):
        t = -50.0 + i * 0.25                                            # along +Z, the head from t = 35
        r = 12.0 if t > 35.0 else 3.0
        for k in range(12):
            a = k * math.pi / 6
            pts.append([r * math.cos(a), r * math.sin(a), 100.0 + t])
    cap = fit.prop_capsule(pts)
    radii = cap['radii_cm']
    span = math.dist(cap['a_cs'], cap['b_cs'])
    assert len(radii) == math.ceil(span / fit.STATION_CM) + 1 and span / (len(radii) - 1) <= fit.STATION_CM
    head_end, haft_end = (0, -1) if cap['a_cs'][2] > cap['b_cs'][2] else (-1, 0)
    assert abs(radii[head_end] - 12.0) < 0.1 and abs(radii[haft_end] - 3.0) < 0.1
    assert sum(1 for r in radii if r < 3.1) >= len(radii) - 2                # the haft keeps its 3 cm


def _axe():
    """A 3 cm haft along +Z (t -50..50) with a flat double-bit head over its last 15 cm: 15 cm each side along X,
    2 cm thick along Y."""
    import math
    pts = []
    for i in range(401):
        t = -50.0 + i * 0.25
        for k in range(12):
            a = k * math.pi / 6
            pts.append([3.0 * math.cos(a), 3.0 * math.sin(a), 100.0 + t])
        if t > 35.0:
            for x in range(-15, 16, 3):
                for y in (-1.0, 0.0, 1.0):
                    pts.append([float(x), y, 100.0 + t])
    return pts


def test_a_flat_blade_station_gets_its_width_and_thickness_where_its_radius_makes_it_round():
    """#75: the head's station: width along the blade (X), thickness across it (Y), the width axis X; the haft's
    stations two equal radii (round). The radius (one number) is the blade's width."""
    import math
    fit = _fit_module()
    cap = fit.prop_capsule(_axe())
    secs, radii = cap['sections_cs'], cap['radii_cm']
    assert len(secs) == len(radii)
    head = 0 if cap['a_cs'][2] > cap['b_cs'][2] else -1
    hs, haft = secs[head], secs[len(secs) // 2]
    assert abs(abs(hs['width_axis_cs'][0]) - 1.0) < 1e-6                       # the blade's own plane
    # 15 cm each side, 1 cm half thick (the haft's ring inside the head's slice thickens it to under 3 cm; holding
    # 90% of the slice inside the ellipse puts the width a little past the bit's edge)
    assert 14.0 < hs['width_cm'] < 17.0 and hs['thickness_cm'] < 3.0
    assert abs(radii[head] - 15.0) < 0.01 and hs['thickness_cm'] < radii[head] / 5  # the round radius: the width
    assert abs(haft['width_cm'] - 3.0) < 0.15 and abs(haft['thickness_cm'] - 3.0) < 0.15   # round
    assert abs(haft['width_axis_cs'][2]) < 1e-9                                # in the plane of the section
    # a round section's ellipse holds the share of its circle; the head's holds RADIUS_PCT of its slice
    assert fit.prop_section([[0.0, 0.0, 1.0]] * 2, [1.0, 0.0, 0.0]) is None
    ring = [[0.0, 5.0 * math.cos(k * math.pi / 18), 5.0 * math.sin(k * math.pi / 18)] for k in range(36)]
    s = fit.prop_section(ring, [1.0, 0.0, 0.0])
    assert abs(s['width_cm'] - 5.0) < 0.05 and abs(s['thickness_cm'] - 5.0) < 0.05


def test_the_fitted_sections_land_next_to_the_radii_and_a_fit_without_them_keeps_round_stations():
    doc = {'held_props': [{'bone': 'weapon_r', 'hand': 'hand_r', 'verts': 1092},
                          {'bone': 'weapon_l', 'hand': 'hand_l', 'verts': 1092}], 'reasons': []}
    base = {'samples': 1092, 'radius_cm': 4.1, 'radius_max_cm': 20.3, 'length_cm': 150.2, 'a_local': [1.0, 2.0, 3.0],
            'b_local': [4.0, 5.0, 6.0], 'radii_cm': [4.0, 20.3]}
    secs = [{'width_cm': 4.0, 'thickness_cm': 4.0, 'width_axis_local': [1.0, 0.0, 0.0]},
            {'width_cm': 21.0, 'thickness_cm': 1.5, 'width_axis_local': [0.0, 0.0, 1.0]}]
    core.attach_prop_capsules(doc, {'props': {'weapon_r': dict(base, sections=secs), 'weapon_l': dict(base)}})
    assert doc['held_props'][0]['capsule']['sections'] == secs
    assert 'sections' not in doc['held_props'][1]['capsule'] and doc['reasons'] == []


def test_the_fitted_prop_capsule_lands_on_held_props_and_a_prop_without_one_says_why():
    doc = {'held_props': [{'bone': 'weapon_r', 'hand': 'hand_r', 'verts': 1092},
                          {'bone': 'weapon_l', 'hand': 'hand_l', 'verts': 900}], 'reasons': []}
    fit = {'props': {'weapon_r': {'samples': 1092, 'radius_cm': 4.1, 'radius_max_cm': 20.3, 'length_cm': 150.2,
                                  'a_cs': [0, 0, 0], 'b_cs': [1, 1, 1], 'a_local': [1.0, 2.0, 3.0],
                                  'b_local': [4.0, 5.0, 6.0], 'radii_cm': [4.0, 4.1, 20.3]},
                     'weapon_l': {'samples': 2}}}
    core.attach_prop_capsules(doc, fit)
    assert doc['held_props'][0]['capsule'] == {'a_local': [1.0, 2.0, 3.0], 'b_local': [4.0, 5.0, 6.0],
                                               'radius_cm': 4.1, 'radius_max_cm': 20.3, 'length_cm': 150.2,
                                               'radii_cm': [4.0, 4.1, 20.3], 'samples': 1092}
    assert 'capsule' not in doc['held_props'][1] and 'weapon_l' in doc['reasons'][0]
    import collider_autofit
    assert collider_autofit.fit_specs(dict(doc, roles={}, chains=[]), {'hierarchy': {'parents': {}, 'bones': []}})[
        'props'] == ['weapon_l', 'weapon_r']


def test_a_held_prop_derives_a_grip_and_hand_set_data_wins():
    g = dyn_hero._derived_grip({'held_props': [{'bone': 'weapon', 'hand': 'hand_r', 'verts': 725}]})
    assert g['hands'] == ['hand_r'] and g['pose'] is None and g['derived'] and 'weapon in hand_r' in g['why']
    assert dyn_hero._derived_grip({}) is None
    k = dyn_hero.resolve('ParagonKhaimera')
    assert k['grip']['pose'].endswith('/Jog_Fwd') and 'derived' not in k['grip']       # his extras


def test_grip_pose_is_the_heros_own_non_additive_jog():
    seqs = [('/Game/H/Anims/Idle', 'AAT_LocalSpaceBase'), ('/Game/H/Anims/Jog_Fwd_Combat', 'AAT_None'),
            ('/Game/H/Anims/Jog_Fwd', 'AAT_None'), ('/Game/H/Anims/Jog_Fwd_Additive', 'AAT_LocalSpaceBase')]
    assert abp.pick_grip_pose(seqs) == '/Game/H/Anims/Jog_Fwd'
    assert abp.pick_grip_pose([('/Game/H/Idle_Relaxed', 'AAT_None')]) == '/Game/H/Idle_Relaxed'
    assert abp.pick_grip_pose([('/Game/H/Idle', 'AAT_LocalSpaceBase')]) is None
    # a generated retarget never supplies the grip it is supposed to be repaired by
    assert abp.pick_grip_pose([('/Game/MT/H/Retargeted/H_MF_Jog_Fwd', 'AAT_NONE'),
                               ('/Game/H/Anims/Walk_Combat_Idle', 'AAT_NONE')]) == '/Game/H/Anims/Walk_Combat_Idle'
