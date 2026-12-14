"""dyn_behaviours: the library loads and is consistent, every part resolves by the documented rule, and the switch from
the old per-preset table changed nothing for the parts it already covered."""
import json
import math

import pytest

import dyn_behaviours as bh

# The cloth.flap row of the table dynamics_rig.py used before behaviours, merged '<preset>' then
# '<preset>.<kind>' exactly as its native_for did. Frozen here: the behaviour that replaced it must give the part the
# same values.
FEATHER = {'GravityMultiplier': 0.0, 'Strength': 2.5, 'DampingRatio': 0.15, 'AngleLimit': 45.0, 'AngleLimitStrength': 3.0}


def test_switch_keeps_the_settings_of_every_part_the_old_table_covered():
    lib = bh.load()
    assert lib['behaviours'][bh.resolve({'preset': 'cloth', 'kind': 'flap'}, lib)]['native'] == FEATHER


# Retuned on purpose (heavier cloth, after a visual check): the old cloth row changed, so it is pinned to its new
# values here instead of to the old table.
HEAVY = {'AngleLimit': 30.0, 'AngleLimitStrength': 3.0, 'Mass': 8.0, 'bScaleDampingByInverseMass': True,
         'DampingRatio': 0.2}


def test_cloth_chains_are_heavy_and_strips_add_only_the_twist():
    lib = bh.load()
    assert lib['behaviours'][bh.resolve({'preset': 'cloth', 'kind': 'chain'}, lib)]['native'] == HEAVY
    assert lib['behaviours']['cloth_strip']['native'] == HEAVY
    assert lib['behaviours']['cloth_strip']['twist'] == {'TwistGain': 1.0, 'TwistMax': 45.0}


def test_hanging_cords_were_loosened():
    # Retuned on purpose (a visual check found the axe cords too elastic and too damped): 7.0 -> 4.5 /s of drag
    # (Damping is now the whole drag; it used to be 2.0 on top of the solver's 2.5).
    lib = bh.load()
    assert lib['behaviours'][bh.resolve({'preset': 'tail', 'kind': 'chain'}, lib)]['native'] == {
        'Strength': 0.25, 'AngleLimitStrength': 0.0, 'Damping': 4.5}


def test_twist_entry_is_validated():
    with pytest.raises(ValueError, match='twist'):
        bh.load({'new_strip': {'twist': {'TwistGain': 1.0}}})      # overrides merge, so a new behaviour shows the gap
    with pytest.raises(ValueError, match='twist'):
        bh.load({'cloth_strip': {'twist': {'TwistMax': 'big'}}})
    for bad in ({'TwistMax': -45.0}, {'TwistMax': float('inf')}, {'TwistGain': float('nan')}):
        with pytest.raises(ValueError, match='twist'):
            bh.load({'cloth_strip': {'twist': bad}})
    lib = bh.load({'cloth_strip': {'twist': {'TwistGain': -2.5}}})          # negative and over-cranked are allowed
    assert lib['behaviours']['cloth_strip']['twist'] == {'TwistGain': -2.5, 'TwistMax': 45.0}


def test_each_part_keeps_its_drag_and_soft_tissue_has_none():
    # Damping is the particle's whole drag (the rig default AIR_DAMPING_HZ 2.5 when unset): every part keeps the total
    # it had when the solver added 2.5 to its own, soft tissue none
    native = {name: b['native'].get('Damping') for name, b in bh.load()['behaviours'].items()}
    assert native == {'default': None, 'cloth_panel': None, 'cloth_strip': None, 'feather': None, 'hanging_cord': 4.5,
                      'hair': None, 'soft_tissue': 0.0, 'pendant': 2.5, 'heavy_strap': None, 'heavy_pouch': None,
                      'heavy_pouch_80': None, 'heavy_pouch_120': None, 'hair_swing': None, 'hair_bouncy': None,
                      'trinket': None}
    with pytest.raises(ValueError, match='unknown entries'):
        bh.load({'hair': {'air_drag': False}})


def test_feather_keeps_its_shipped_flutter():
    lib = bh.load()
    assert lib['behaviours'][bh.resolve({'preset': 'cloth', 'kind': 'flap'}, lib)]['flutter'] == {
        'FlutterRate': 6.0, 'FlutterAmbient': 0.0, 'FlutterSpeedGain': 5.0}


def test_resolution_order_kind_then_preset_then_star():
    lib = bh.load()
    assert bh.resolve({'preset': 'cloth', 'kind': 'flap'}, lib) == 'feather'
    assert bh.resolve({'preset': 'cloth', 'kind': 'chain'}, lib) == 'cloth_panel'
    assert bh.resolve({'preset': 'strap', 'kind': 'flap'}, lib) == 'pendant'
    assert bh.resolve({'preset': 'hair', 'kind': 'chain'}, lib) == 'hair'
    assert bh.resolve({'preset': 'soft', 'kind': 'flap'}, lib) == 'soft_tissue'
    assert bh.resolve({'preset': 'tail', 'kind': 'flap'}, lib) == 'hanging_cord'
    assert bh.resolve({'preset': 'accessory', 'kind': 'flap'}, lib) == 'trinket'
    assert bh.resolve({'preset': 'accessory', 'kind': 'chain'}, lib) == 'trinket'
    assert bh.resolve({'preset': 'gizmo', 'kind': 'chain'}, lib) == 'default'     # a preset no rule names
    assert bh.resolve({'preset': None, 'kind': 'flap'}, lib) == 'default'


def test_chain_curves_are_validated():
    ok = bh.load({'hair': {'chain_curves': {'AngleLimitMultiplier': [[0.0, 0.1], [1.0, 1.0]]}}})
    assert ok['behaviours']['hair']['chain_curves']['AngleLimitMultiplier'][0] == [0.0, 0.1]
    for bad in ({'NotACurve': [[0, 1], [1, 1]]}, {'StrengthMultiplier': [[0.0, 1.0]]},
                {'StrengthMultiplier': [[0.5, 1.0], [0.2, 1.0]]}, {'StrengthMultiplier': [[0.0, -1.0], [1.0, 1.0]]},
                {'StrengthMultiplier': [[0.0, 1.0], [1.5, 1.0]]}):
        with pytest.raises(ValueError, match='chain_curves'):
            bh.load({'hair': {'chain_curves': bad}})


def test_deforms_host_must_be_a_bool():
    with pytest.raises(ValueError, match='deforms_host'):
        bh.load({'soft_tissue': {'deforms_host': 1}})


def test_a_rigid_hub_hangs_its_parts_from_their_attachments_and_nothing_else_changes():
    """A belt bone at the pelvis carrying strips and packs: with rigid_hub the chain spawns from the belt's children (each
    attachment a kinematic particle that rides the belt); a hub with one child, a chain without the flag, and hair that
    branches at its root keep spawning from the root."""
    belt = ['belt', 'strap_l_01', 'strap_l_02', 'strap_r_01', 'strap_r_02', 'pack_l']
    parents = {'strap_l_01': 'belt', 'strap_l_02': 'strap_l_01', 'strap_r_01': 'belt', 'strap_r_02': 'strap_r_01',
               'pack_l': 'belt'}
    lib = bh.load()
    assert lib['behaviours']['heavy_strap']['rigid_hub'] is True
    assert bh.spawn_roots(lib['behaviours']['heavy_strap'], 'belt', belt, parents) == ['strap_l_01', 'strap_r_01',
                                                                                         'pack_l']
    assert bh.spawn_roots({'rigid_hub': True}, 'belt', ['belt', 'strap_l_01', 'strap_l_02'], parents) == ['belt']
    assert bh.spawn_roots(lib['behaviours']['hair'], 'belt', belt, parents) == ['belt']
    assert not any(b.get('rigid_hub') for n, b in lib['behaviours'].items() if n != 'heavy_strap')
    with pytest.raises(ValueError, match='rigid_hub'):
        bh.load({'heavy_strap': {'rigid_hub': 'yes'}})


def test_a_hub_attachment_can_spawn_with_its_own_particle_properties():
    """A belt hub's pouches pick their own behaviour ('<part>/<bone>'): they get a spawner of their own, the strips
    keep the chain's, and the built rig's spawners fold back into one entry per chain in the chain's bone order (what
    the review compares with hub_attachments)."""
    lib = bh.load()
    parts = [{'id': 'belt', 'root': 'belt', 'bones': ['belt', 'strap_l_01', 'strap_l_02', 'pack_l', 'pack_r']},
             {'id': 'hair', 'root': 'hair', 'bones': ['hair', 'hair_02']}]
    behaviour_of = {'belt': 'heavy_strap', 'hair': 'hair'}
    chosen = {'belt/pack_l': 'heavy_pouch', 'belt/pack_r': 'heavy_pouch', 'hair': 'hair'}
    picks = bh.attachment_picks(chosen, lib, parts, behaviour_of)
    assert picks == {'belt': {'pack_l': 'heavy_pouch', 'pack_r': 'heavy_pouch'}}
    assert bh.attachment_key('hair') is None and bh.attachment_key('belt/pack_l') == ('belt', 'pack_l')
    roots = ['strap_l_01', 'pack_l', 'pack_r']
    groups = bh.attachment_groups('heavy_strap', roots, picks['belt'])
    assert groups == [('heavy_strap', ['strap_l_01']), ('heavy_pouch', ['pack_l', 'pack_r'])]
    assert bh.attachment_groups('heavy_strap', roots) == [('heavy_strap', roots)]            # no pick: one spawner
    assert bh.attachment_groups('heavy_strap', ['pack_l'], {'pack_l': 'heavy_pouch'}) == [('heavy_pouch', ['pack_l'])]
    with pytest.raises(ValueError, match='not attachments'):
        bh.attachment_groups('heavy_strap', roots, {'strap_l_02': 'heavy_pouch'})           # below an attachment
    folded = bh.fold_spawn_roots({'belt': ['strap_l_01'], 'belt__heavy_pouch': ['pack_r', 'pack_l'], 'hair': ['hair']},
                                 {'belt': {}, 'hair': {}}, {p['root']: p['bones'] for p in parts}, '__')
    assert folded == {'belt': ['strap_l_01', 'pack_l', 'pack_r'], 'hair': ['hair']}
    assert folded['belt'] == bh.spawn_roots(lib['behaviours']['heavy_strap'], 'belt', parts[0]['bones'],
                                            {'strap_l_01': 'belt', 'strap_l_02': 'strap_l_01', 'pack_l': 'belt',
                                             'pack_r': 'belt'})


@pytest.mark.parametrize('chosen,err', [
    ({'ghost/pack_l': 'heavy_pouch'}, 'did not find'), ({'belt/belt': 'heavy_pouch'}, 'below its root'),
    ({'hair/hair_02': 'heavy_pouch'}, 'not a rigid hub'), ({'belt/pack_l': 'nope'}, 'unknown behaviour'),
    ({'belt/pack_l': 'heavy_strap'}, 'native particle properties only'),        # rigid_hub and confine are the chain's
    ({'belt/pack_l': 'feather'}, 'native particle properties only'),            # flutter is the chain's
    ({'belt/pack_l': 'soft_tissue'}, 'native particle properties only'),        # so is deforms_host
    ({'belt/': 'heavy_pouch'}, 'attachment pick'), ({'belt/a/b': 'heavy_pouch'}, 'attachment pick')])
def test_an_attachment_pick_is_refused_unless_it_only_changes_particle_properties(chosen, err):
    lib = bh.load()
    parts = [{'id': 'belt', 'root': 'belt', 'bones': ['belt', 'strap_l_01', 'pack_l']},
             {'id': 'hair', 'root': 'hair', 'bones': ['hair', 'hair_02']}]
    with pytest.raises(ValueError, match=err):
        bh.attachment_picks(chosen, lib, parts, {'belt': 'heavy_strap', 'hair': 'hair'})
    with pytest.raises(ValueError, match='collides with'):
        bh.check_attachment_behaviour('p', bh.load({'p': {'native': {'bCollideWithColliders': False}}}))


def test_a_heavy_pouch_is_a_heavy_strap_damped_toward_its_target():
    # The pouch keeps every particle property of the strap it hangs beside (the same hang under gravity and the flip
    # guard) and adds a damping of its velocity toward its target's. One coordinate: a pouch on a 10.5-14 cm tail is a
    # pendulum of sqrt(g / L) = 8.4-9.7 rad/s; with the extra damping it is past critical (zeta > 1), so a step of the
    # belt is followed, not swung about (round 15 measured it swinging 13-22 deg rms about its hang on the walk).
    import math
    lib = bh.load()
    pouch, strap = lib['behaviours']['heavy_pouch']['native'], lib['behaviours']['heavy_strap']['native']
    assert {k: v for k, v in pouch.items() if k != 'ExtraDamping'} == strap and pouch['ExtraDamping'] > 0
    bh.check_attachment_behaviour('heavy_pouch', lib)
    for length_cm in (10.5, 14.0):
        omega = math.sqrt(981.0 / length_cm + (2.0 * math.pi * pouch['Strength']) ** 2)
        c = 2.0 * pouch['DampingRatio'] * 2.0 * math.pi * pouch['Strength'] + pouch['ExtraDamping']
        assert c / (2.0 * omega) > 1.0


def test_the_pouch_sweep_rungs_differ_from_heavy_pouch_in_their_damping_only():
    # round 15: the big packs kept 0.38-0.42 of their walk swing at 50 Hz; the rungs raise that damping alone, so a
    # render of each reads the damping and nothing else
    lib = bh.load()
    pouch = lib['behaviours']['heavy_pouch']['native']
    for name, extra in (('heavy_pouch_80', 80.0), ('heavy_pouch_120', 120.0)):
        native = lib['behaviours'][name]['native']
        assert native == dict(pouch, ExtraDamping=extra) and extra > pouch['ExtraDamping']
        bh.check_attachment_behaviour(name, lib)


def test_profile_override_wins_and_must_name_a_behaviour():
    lib = bh.load()
    part = {'id': 'f1', 'preset': 'cloth', 'kind': 'flap'}
    assert bh.resolve(part, lib, {'f1': 'pendant'}) == 'pendant'
    assert bh.resolve(part, lib, {'other': 'pendant'}) == 'feather'                  # a pick for another part only
    with pytest.raises(ValueError):
        bh.resolve(part, lib, {'f1': 'nope'})


@pytest.mark.parametrize('native,err', [({'Radius': 2.0}, 'not a settable'), ({'Strenght': 1.0}, 'not a settable'),
                                        ({'Strength': 'stiff'}, 'not a float'), ({'bAccelerationMode': 1}, 'not a bool')])
def test_native_fields_are_checked_by_name_and_type(native, err):
    with pytest.raises(ValueError, match=err):
        bh.load({'pendant': {'native': native}})


def test_flutter_needs_all_three_inputs():
    with pytest.raises(ValueError, match='flutter'):
        bh.load({'pendant': {'flutter': {'FlutterRate': 4.0}}})


def test_override_merges_field_by_field_and_may_add_a_behaviour():
    lib = bh.load({'pendant': {'native': {'Strength': 0.5}}, 'hair_strand': {'native': {'Strength': 0.4}}})
    assert lib['behaviours']['pendant']['native']['Strength'] == 0.5
    assert lib['behaviours']['pendant']['native']['AngleLimit'] == 35.0          # the rest of the entry kept
    assert lib['behaviours']['hair_strand']['native'] == {'Strength': 0.4}
    assert bh.load()['behaviours']['pendant']['native']['Strength'] == 0.25      # the file is never changed


@pytest.mark.parametrize('doc,err', [
    ({'behaviours': {'a': {'native': {}}}, 'assign': {'*': 'missing'}}, 'unknown behaviours'),
    ({'behaviours': {'a': {'native': {}}}, 'assign': {'x': 'a'}}, "'*'"),
    ({'behaviours': {'a': {'nativ': {}}}, 'assign': {'*': 'a'}}, 'unknown entries'),
])
def test_a_broken_library_fails_loudly(tmp_path, doc, err):
    p = tmp_path / 'lib.json'
    p.write_text(json.dumps(doc))
    with pytest.raises(ValueError, match=err):
        bh.load(path=str(p))


def test_library_names_no_character():
    text = open(bh.PATH).read()
    blob = json.loads(text)
    keys = json.dumps({'behaviours': list(blob['behaviours']), 'assign': blob['assign']})
    for hero in ('Khaimera', 'Aurora', 'Paragon'):
        assert hero not in keys                    # only the free-text 'tuned' notes may say where a setting came from


def test_garment_settings_layer_library_profile_then_override(tmp_path):
    lib = tmp_path / 'lib.json'
    lib.write_text(json.dumps({'garment': {'iterations': 4, 'damping': 0.1, 'local_damping': 0.2, 'tuned': 'x'}}))
    prof = {'secondary': {'garment': {'iterations': 6}}}
    assert bh.garment(prof, {'damping': 0.3, 'local_damping': 0.0}, path=str(lib)) == {
        'iterations': 6, 'damping': 0.3, 'local_damping': 0.0, 'tuned': 'x'}
    assert bh.garment(path=str(lib))['iterations'] == 4


def test_a_garment_tuning_stays_on_the_hero_it_was_measured_on():
    # The library sets no garment value: Aurora's dress tuning, once a library entry, reached Grux's loincloth
    # untuned (#70). Every hero without its own secondary.garment keeps its clothing assets' values.
    import os
    shipped = bh.garment()
    assert set(shipped) <= {'tuned'}
    here = os.path.dirname(os.path.abspath(__file__))
    with open(os.path.join(here, '..', 'HeroProfiles', 'ParagonAurora.json')) as f:
        aurora = json.load(f)
    with open(os.path.join(here, '..', 'HeroProfiles', 'ParagonGrux.json')) as f:
        grux = json.load(f)
    got = bh.garment(aurora)
    assert got['damping'] == 0.0498 and got['local_damping'] == 0.05      # round 7: the least that settles (#81)
    # the profile's applied value is its counted override's, so a re-intake writes the same thing back
    assert aurora['secondary']['garment'] == aurora['overrides']['secondary.garment']['value']
    # Grux's: his asset's 0.5 collision friction dragged the flap back with the stance leg (round 9, #90); round 12: the
    # damping that held his loincloth up like air, and the max iterations that clamped round 9's 8 to 3
    g = bh.garment(grux)
    assert g['friction'] == 0.05 and g['iterations'] == 8 and g['max_iterations'] == 8
    assert g['damping'] == 0.02 and g['local_damping'] == 0.0
    # round 15: gravity scale 3 lets the loincloth fall back between the thighs' kicks; its stiffness stays the asset's
    assert g['gravity_scale'] == 3.0
    # round 18's velocity and max distance scales were accepted on the strap cloth duplicate's renders alone: they live
    # in its record (strap_cloth.on_mesh), not here, so his own mesh and the PIE drive keep the asset's
    assert set(g) == {'friction', 'iterations', 'max_iterations', 'damping', 'local_damping', 'gravity_scale', 'tuned'}
    assert 'velocity scale is kept' in g['tuned'] and 'component_garment' in g['tuned']
    assert grux['secondary']['garment'] == grux['overrides']['secondary.garment']['value']
    assert bh.cloth_substeps(grux) == 4 and bh.cloth_substeps(aurora) == 2      # Aurora keeps dyn_contact.SUBSTEPS
    assert grux['secondary']['cloth_collision'] == grux['overrides']['secondary.cloth_collision']['value']


def test_both_garment_heroes_run_their_cloth_on_their_collision_bodies():
    import os
    here = os.path.dirname(os.path.abspath(__file__))
    with open(os.path.join(here, '..', 'HeroProfiles', 'ParagonGrux.json')) as f:
        grux = json.load(f)
    with open(os.path.join(here, '..', 'HeroProfiles', 'ParagonAurora.json')) as f:
        aurora = json.load(f)
    # without them Grux's flap collided with nothing (round 7: 7.85 / 13.02 cm into the legs); Aurora's dress needs
    # them (stock: 7.8 cm into her thigh). A hero may still leave them out by a counted override.
    assert bh.cloth_source(grux) is True and bh.cloth_source(aurora) is True
    assert 'source' not in grux['secondary']['cloth_collision']
    assert grux['override_count'] == len(grux['overrides'])
    assert bh.cloth_source({'secondary': {'cloth_collision': {'source': False}}}) is False
    assert bh.cloth_source({}) is True
    with pytest.raises(ValueError):
        bh.cloth_source({'secondary': {'cloth_collision': {'source': 'no'}}})


def test_a_garment_material_is_set_whole(tmp_path):
    lib = tmp_path / 'lib.json'
    lib.write_text(json.dumps({}))
    got = bh.garment(None, {'edge_stiffness': 1.0, 'bending_stiffness': 0.01, 'area_stiffness': 1.0}, path=str(lib))
    assert got['bending_stiffness'] == 0.01
    with pytest.raises(ValueError):                 # one left out would take the engine's default, not the asset's
        bh.garment(None, {'bending_stiffness': 0.01}, path=str(lib))


def test_the_config_scale_material_and_gravity_are_checked(tmp_path):
    lib = tmp_path / 'lib.json'
    lib.write_text(json.dumps({}))
    mat = {'stiffness_edge': 1.0, 'stiffness_bending': 0.25, 'stiffness_area': 1.0}
    assert bh.garment(None, dict(mat, gravity_scale=2.0), path=str(lib))['stiffness_bending'] == 0.25
    with pytest.raises(ValueError):                 # set whole
        bh.garment(None, {'stiffness_bending': 0.25}, path=str(lib))
    with pytest.raises(ValueError):                 # the config's 0..1
        bh.garment(None, dict(mat, stiffness_bending=1.5), path=str(lib))
    with pytest.raises(ValueError):                 # never both ways at once
        bh.garment(None, dict(mat, edge_stiffness=1.0, bending_stiffness=0.1, area_stiffness=1.0), path=str(lib))
    with pytest.raises(ValueError):
        bh.garment(None, {'gravity_scale': 20.0}, path=str(lib))


def test_the_belt_flare_is_read_checked_or_none():
    assert bh.belt_flare({}) is None
    got = bh.belt_flare({'secondary': {'belt_flare': {'positions': [[0, 1, 2]], 'offsets': [[0, 0.5, 0]],
                                                      'angles': {'A/1': 4.0}, 'set': 9, 'match_cm': 0.02}}})
    assert got == {'set': 9, 'match_cm': 0.02, 'positions': [[0, 1, 2]], 'offsets': [[0, 0.5, 0]],
                   'angles': {'A/1': 4.0}}
    with pytest.raises(ValueError):
        bh.belt_flare({'secondary': {'belt_flare': {'positions': [[0, 1, 2]], 'offsets': []}}})
    with pytest.raises(ValueError):
        bh.belt_flare({'secondary': {'belt_flare': {'positions': [[0, 1]], 'offsets': [[0, 1]]}}})


def test_a_garment_can_set_its_collision_friction_and_its_tethers_whole(tmp_path):
    # Grux's loincloth asset authors friction 0.5 (Aurora's dress 0.01): a contact drags the cloth along with the
    # leg by up to friction x the push each solver step (PerParticlePBDCCDCollisionConstraint.h:113-123)
    lib = tmp_path / 'lib.json'
    lib.write_text(json.dumps({}))
    got = bh.garment(None, {'friction': 0.05, 'tether_stiffness': 0.5, 'tether_scale': 1.1}, path=str(lib))
    assert got == {'friction': 0.05, 'tether_stiffness': 0.5, 'tether_scale': 1.1}
    with pytest.raises(ValueError):                 # SetLongRangeAttachmentLinear sets both: one alone is a default
        bh.garment(None, {'tether_stiffness': 0.5}, path=str(lib))
    with pytest.raises(ValueError):
        bh.garment(None, {'friction': -0.1}, path=str(lib))


@pytest.mark.parametrize('bad', [{'friction': float('nan')}, {'damping': float('inf'), 'local_damping': 0.0},
                                 {'friction': 10.5}, {'tether_stiffness': 1.5, 'tether_scale': 1.0},
                                 {'tether_stiffness': 1.0, 'tether_scale': 0.0}, {'tether_stiffness': 1.0,
                                                                                 'tether_scale': 11.0}])
def test_a_garment_value_that_is_not_finite_or_outside_the_engine_range_is_refused(tmp_path, bad):
    # the engine clamps (ChaosClothConfig.h: friction 0..10, tether stiffness 0..1, scale 0.01..10) silently, and the
    # record would then say a value the solver never ran
    lib = tmp_path / 'lib.json'
    lib.write_text(json.dumps({}))
    with pytest.raises(ValueError):
        bh.garment(None, bad, path=str(lib))


def test_continuous_collision_is_on_unless_the_profile_measured_it_off():
    assert bh.cloth_ccd({}) is True
    assert bh.cloth_ccd({'secondary': {'cloth_collision': {'source': True, 'ccd': False}}}) is False
    with pytest.raises(ValueError):
        bh.cloth_ccd({'secondary': {'cloth_collision': {'ccd': 0}}})


@pytest.mark.parametrize('substeps', [0, 2.5, True, '4'])
def test_cloth_substeps_must_be_a_whole_number_of_at_least_one(substeps):
    with pytest.raises(ValueError):
        bh.cloth_substeps({'secondary': {'cloth_collision': {'substeps': substeps}}})


@pytest.mark.parametrize('entry', [{'ccdd': False}, False, None, ['source']])
def test_a_cloth_collision_entry_that_is_not_an_object_of_known_flags_is_refused(entry):
    # a typo would leave CCD on unnoticed; `false` for the whole entry is no choice of either flag
    prof = {'secondary': {'cloth_collision': entry}}
    with pytest.raises(ValueError):
        bh.cloth_ccd(prof)
    with pytest.raises(ValueError):
        bh.cloth_source(prof)


def test_the_cloth_record_says_what_was_sent_not_the_asset_value_read_before():
    report = {'Grux_APEX': {'thickness': 1.0, 'friction': 0.5, 'self_thickness': 0.0, 'ccd': True}}
    got = bh.applied_cloth(report, {'friction': 0.05, 'tuned': 'x'}, False, 2, '/Game/PA')
    a = got['assets']['Grux_APEX']
    assert a['friction'] == 0.05 and a['asset_friction'] == 0.5 and a['ccd'] is False
    assert a['set_by'] == {'ccd': 'drive', 'friction': 'garment'} and a['thickness'] == 1.0
    assert got['garment'] == {'friction': 0.05} and got['source'] == '/Game/PA' and got['substeps'] == 2
    plain = bh.applied_cloth(report, {}, True, 2, None)['assets']['Grux_APEX']
    assert plain['friction'] == 0.5 and 'friction' not in plain['set_by']


def test_a_heavy_strap_hangs_by_its_weight_not_by_its_pose_spring():
    # A leather strap swings under gravity: a uniform strap of length L pivoting at its attachment has
    # f_g = sqrt(3 g / (2 L)) / (2 pi), 0.596 Hz for Grux's measured 105 cm strips (attachment to tail end at the
    # reference pose: 42.3 + 42.3 + 21.1 front, 40.5 + 40.5 + 24.2 back). The pose spring (Strength, Hz) adds
    # (2 pi S)^2 to the restoring stiffness. At 0.8 Hz it was 64 % of the total, the strips held to the pose; at 0.3
    # Hz it is 25 % of gravity's and 20 % of the total. The spring stays: some pull to the pose keeps the strips'
    # authored hang and stops a drift (at 0.25 Hz with drag 0.5 Khaimera's loincloth flipped over, dynamics_rig).
    import math
    f_gravity = math.sqrt(3.0 * 981.0 / (2.0 * 105.0)) / (2.0 * math.pi)
    native = bh.load()['behaviours']['heavy_strap']['native']
    spring = native['Strength'] ** 2
    share = spring / (spring + f_gravity ** 2)
    assert 0.10 <= share <= 0.25

def test_a_heavy_strap_is_kept_off_the_legs_by_a_side_confiner_not_by_a_tight_angle_limit():
    # The 40 deg angle limit, measured against the bake's segment direction and a stiff undamped spring once it is
    # reached, held a front strip's last segment at or past it on 20-31 frames of each review take and turned its
    # swing back (round 10). It stays only as a flip guard, wide; the guard on the legs is a confiner that pushes sideways only,
    # placed at each side's innermost resting particle so a knee cannot slide a strip into the slot between the legs.
    # The limit is a cone about the ANIMATED segment direction, soft and undamped, so it is no hard guarantee: the
    # review counts frames a strip folds above its attachment (chain_stiffness). Wider than 90 deg it would admit a
    # segment pointing above the bake's horizontal; narrower than 60 it caught the swing again (round 9, 40 deg).
    spec = bh.load()['behaviours']['heavy_strap']
    assert 60.0 <= spec['native']['AngleLimit'] <= 90.0 and spec['native']['AngleLimitStrength'] > 0.0
    assert spec['confine']['at'] == 'rest'


def test_a_heavy_strap_confiner_gives_way_to_the_legs():
    # Within a constraint pass the solver resolves the leg first and the plane after it (RigParticleSimulation.cpp:
    # 1220-1237): where a leg pushes a particle past the plane (the legs crossing the middle on a Charleston), the
    # last pass leaves it a share of that inside the leg. Round 10 at 4 Hz: calf_r pushed bk_r's tail up to 7.28 cm
    # past its plane and it ended 1.52 cm inside the calf (3 frames under -1 cm). The strength keeps that under half
    # a centimetre while still taking back half of a penetration a step over Grux's 16 constraint passes.
    import dyn_confine
    hz = bh.load()['behaviours']['heavy_strap']['confine']['strength_hz']
    assert dyn_confine.leg_overlap_cm(hz, 1.0 / 60.0, 7.28) <= 0.5
    assert dyn_confine.step_share(hz, 1.0 / 60.0, 16) >= 0.4


def test_a_heavy_strap_still_settles_in_a_few_swings():
    # DampingRatio is relative to the spring's own frequency, so softening the spring 0.8 -> 0.3 Hz took its damping
    # rate 2 x 0.5 x 2 pi x 0.8 = 5.0/s down to 1.9/s (intended: the strap swings on its weight). One coordinate
    # model: omega = 2 pi sqrt(f_g^2 + S^2), c = 2 zeta 2 pi S + air (AIR_DAMPING_HZ over the mass, mass-scaled drag);
    # the swing must lose 90 % of its amplitude within three swings.
    import math
    f_gravity = math.sqrt(3.0 * 981.0 / (2.0 * 105.0)) / (2.0 * math.pi)
    native = bh.load()['behaviours']['heavy_strap']['native']
    omega = 2.0 * math.pi * math.sqrt(f_gravity ** 2 + native['Strength'] ** 2)
    c = 2.0 * native['DampingRatio'] * 2.0 * math.pi * native['Strength'] + 2.5 / native['Mass']
    zeta = c / (2.0 * omega)
    per_swing = math.exp(-2.0 * math.pi * zeta / math.sqrt(1.0 - zeta ** 2))
    assert 0.1 < zeta < 0.5 and per_swing ** 3 <= 0.1


def test_a_behaviour_confine_entry_is_one_positive_strength_and_where_its_planes_lie():
    assert bh.load({'heavy_strap': {'confine': {'strength_hz': 6.0}}})['behaviours']['heavy_strap']['confine'] == {
        'strength_hz': 6.0, 'at': 'rest'}
    assert bh.load({'pendant': {'confine': {'strength_hz': 6.0}}})['behaviours']['pendant']['confine'] == {
        'strength_hz': 6.0}
    for bad in ({'strength_hz': 0.0}, {'strength_hz': True}, {'strength_hz': 6.0, 'angle': 1.0}, {'at': 'legs'}):
        with pytest.raises(ValueError):
            bh.load({'heavy_strap': {'confine': bad}})
    with pytest.raises(ValueError):
        bh.load({'pendant': {'confine': {}}})


@pytest.mark.parametrize('bad', [{'iterations': 2.5}, {'iterations': -1}, {'damping': 0.1}, {'stiffness': 1.0},
                                 {'iterations': True}])
def test_garment_settings_refuse_what_the_drive_cannot_set(tmp_path, bad):
    lib = tmp_path / 'lib.json'
    lib.write_text(json.dumps({}))
    with pytest.raises(ValueError):
        bh.garment(None, bad, path=str(lib))


def test_the_cloth_ride_is_off_unless_the_profile_or_the_run_names_the_assets():
    assert bh.cloth_ride({}) == [] and bh.cloth_ride({'secondary': {}}) == []
    prof = {'secondary': {'cloth_ride': {'assets': {'B': True, 'A': True, 'C': False}}}}
    assert bh.cloth_ride(prof) == ['A', 'B']
    assert bh.cloth_ride(prof, 'none') == [] and bh.cloth_ride(prof, 'all') == [bh.RIDE_ALL]
    assert bh.cloth_ride({}, 'X, W') == ['W', 'X']
    # every asset of the mesh rendered, as --cloth-ride all: the star alone and true
    assert bh.cloth_ride({'secondary': {'cloth_ride': {'assets': {'*': True}}}}) == [bh.RIDE_ALL]
    for bad in ({'assets': ['A']}, {'assets': {'A': 1}}, {'asset': {'A': True}}, True, {'assets': {'*': False}},
                {'assets': {'*': True, 'A': True}}):
        with pytest.raises(ValueError):
            bh.cloth_ride({'secondary': {'cloth_ride': bad}})
    for bad in ('A,,B', '*', 'A,*'):
        with pytest.raises(ValueError):
            bh.cloth_ride({}, bad)


def test_the_rides_held_limit_is_off_unless_asked_and_is_checked():
    lim = {'speed_cm_s': 90, 'accel_cm_s2': 1350, 'floor_cm': 0.5, 'anticipate': True}
    assert bh.ride_limit({}) is None
    prof = {'secondary': {'cloth_ride': {'assets': {'A': True}, 'held_limit': lim}}}
    assert bh.cloth_ride(prof) == ['A']                   # the limit key is allowed beside the assets
    assert bh.ride_limit(prof) == {'speed_cm_s': 90.0, 'accel_cm_s2': 1350.0, 'floor_cm': 0.5, 'anticipate': True}
    assert bh.ride_limit(prof, 'none') is None
    assert bh.ride_limit({}, '{"speed_cm_s": 60, "accel_cm_s2": 900, "floor_cm": 0, "anticipate": false}')['floor_cm'] == 0.0
    for bad in (dict(lim, speed_cm_s=0), dict(lim, accel_cm_s2=-1), dict(lim, floor_cm=-0.1),
                dict(lim, anticipate='yes'), dict(lim, extra=1), {'speed_cm_s': 90}, dict(lim, floor_cm=float('inf')),
                dict(lim, speed_cm_s=True)):
        with pytest.raises(ValueError):
            bh.ride_limit({'secondary': {'cloth_ride': {'assets': {'A': True}, 'held_limit': bad}}})
    with pytest.raises(ValueError):
        bh.ride_limit({}, 'fast')


def test_the_ride_pushes_free_targets_by_default_and_can_ride_the_held_rows_only():
    assert bh.ride_free({}) is True
    prof = {'secondary': {'cloth_ride': {'assets': {'A': True}, 'push_free': False}}}
    assert bh.cloth_ride(prof) == ['A'] and bh.ride_free(prof) is False
    assert bh.ride_free(prof, 'on') is True and bh.ride_free({}, 'off') is False
    for bad in ('no', 0, None):
        with pytest.raises(ValueError):
            bh.ride_free({'secondary': {'cloth_ride': {'assets': {'A': True}, 'push_free': bad}}})
    with pytest.raises(ValueError):
        bh.ride_free({}, 'false')


def test_a_ride_reaches_the_mesh_assets_or_is_refused():
    assert bh.ride_targets([bh.RIDE_ALL], ['S', 'G']) == ['G', 'S']
    assert bh.ride_targets(['G'], ['S', 'G']) == ['G']
    assert bh.ride_targets([], ['S']) == []
    with pytest.raises(ValueError):
        bh.ride_targets(['Z'], ['S', 'G'])


# --- the bodies as a clothing asset's own physics asset (secondary.cloth_collision.assets) ---
DUP = '/Game/MT/Grux/SK_MT_Grux_StrapCloth'
LICENSED = '/Game/ParagonGrux/Characters/Heroes/Grux/Meshes/Grux'
PA = '/Game/MT/Grux/PA_MT_Grux_ClothCollision'
ALL = ['Grux_APEX', 'MT_Strap_a', 'MT_Strap_b']


def _own(assets, **col):
    return {'secondary': {'cloth_collision': dict(col, assets=assets)}}


def test_the_own_bodies_setting_is_off_when_absent_and_checked_when_given():
    assert bh.cloth_own_bodies({}) == [] and bh.cloth_own_bodies({'secondary': {'cloth_collision': {}}}) == []
    assert bh.cloth_own_bodies(_own({'MT_Strap_b': True, 'Grux_APEX': True, 'MT_Strap_a': False})) == \
        ['Grux_APEX', 'MT_Strap_b']
    for bad in (['MT_Strap_a'], {'MT_Strap_a': 1}, {'': True}, {'*': True}, True):
        with pytest.raises(ValueError):
            bh.cloth_own_bodies(_own(bad))
    # the own bodies are the hero's cloth collision bodies: "source": false (no bodies) contradicts them
    with pytest.raises(ValueError):
        bh.cloth_own_bodies(_own({'MT_Strap_a': True}, source=False))
    assert bh.cloth_own_bodies(_own({'MT_Strap_a': False}, source=False)) == []
    # the other flags still parse with the new key beside them
    assert bh.cloth_ccd(_own({'MT_Strap_a': True}, ccd=False)) is False


def test_every_asset_on_its_own_bodies_skips_the_source_and_none_keeps_it():
    plan = bh.cloth_collision_plan(ALL, ALL, DUP)
    assert plan['path'] == 'asset' and not plan['add_source'] and plan['own'] == ALL and plan['others'] == []
    assert plan['warning'] is None
    plan = bh.cloth_collision_plan([], ALL, DUP)
    assert plan['path'] == 'source' and plan['add_source'] and plan['own'] == []


def test_a_mixed_plan_keeps_the_source_for_every_cloth_and_says_so():
    plan = bh.cloth_collision_plan(['MT_Strap_a'], ALL, DUP)
    assert plan['path'] == 'mixed' and plan['add_source'] is True
    assert plan['own'] == ['MT_Strap_a'] and plan['others'] == ['Grux_APEX', 'MT_Strap_b']
    assert 'AND the collision source' in plan['warning'] and 'Grux_APEX, MT_Strap_b' in plan['warning']
    lines = bh.cloth_collision_lines('Grux', plan)
    assert lines[0] == 'CLOTH_COLLISION Grux: path mixed, source added, own bodies MT_Strap_a'
    assert lines[-1].startswith('CLOTH_COLLISION Grux WARNING mixed: MT_Strap_a collide')


def test_a_licensed_mesh_and_the_run_override_decide_the_path():
    # the licensed mesh: the source, whatever the profile or the run asks (its assets stay as shipped)
    for override in (None, 'asset'):
        plan = bh.cloth_collision_plan(ALL, ['Grux_APEX'], LICENSED, override=override)
        assert plan['path'] == 'source' and plan['add_source'] and not plan['project_owned']
    assert bh.cloth_collision_plan([], ALL, DUP, override='asset')['path'] == 'asset'
    assert bh.cloth_collision_plan(ALL, ALL, DUP, override='source')['path'] == 'source'
    with pytest.raises(ValueError):
        bh.cloth_collision_plan([], ALL, DUP, override='both')
    # a named asset the mesh lacks is refused, never quietly dropped
    with pytest.raises(ValueError):
        bh.cloth_collision_plan(['MT_Strap_z'], ALL, DUP)
    # an experiment without the bodies: no source and no asset keeps them
    off = bh.cloth_collision_plan(ALL, ALL, DUP, source=False)
    assert off['path'] == 'off' and not off['add_source'] and off['own'] == []
    assert bh.cloth_collision_plan([], [], DUP)['path'] == 'none'


def test_the_physics_assets_to_set_follow_the_plan_and_put_back_what_the_build_replaced():
    built = {'Grux_APEX': PA + '.PA_MT_Grux_ClothCollision', 'MT_Strap_a': PA, 'MT_Strap_b': PA}
    before = {'Grux_APEX': '/Game/ParagonGrux/Grux_Extents', 'MT_Strap_a': None, 'MT_Strap_b': None}
    assert bh.physics_asset_changes(bh.cloth_collision_plan(ALL, ALL, DUP), built, PA, before) == {}
    # the source path on the built mesh: each asset back to what it had before the build (exactly as before)
    assert bh.physics_asset_changes(bh.cloth_collision_plan([], ALL, DUP), built, PA, before) == {
        'Grux_APEX': '/Game/ParagonGrux/Grux_Extents', 'MT_Strap_a': None, 'MT_Strap_b': None}
    # an unbuilt mesh asked for the asset path: the bodies set on every asset
    bare = {a: None for a in ALL}
    assert bh.physics_asset_changes(bh.cloth_collision_plan([], ALL, DUP, override='asset'), bare, PA) == \
        {a: PA for a in ALL}
    mixed = bh.physics_asset_changes(bh.cloth_collision_plan(['MT_Strap_a'], ALL, DUP), built, PA, before)
    assert mixed == {'Grux_APEX': '/Game/ParagonGrux/Grux_Extents', 'MT_Strap_b': None}
    # a licensed mesh is never changed: a plan that would is refused
    plan = bh.cloth_collision_plan([], ['Grux_APEX'], LICENSED)
    assert bh.physics_asset_changes(plan, {'Grux_APEX': '/Game/ParagonGrux/Grux_Extents'}, PA) == {}
    with pytest.raises(ValueError):
        bh.physics_asset_changes(plan, {'Grux_APEX': PA}, PA)


def _back(pa=PA, mapped=None, names=ALL):
    return {'ok': True, 'assets': [{'name': n, 'physics_asset': pa and pa + '.X', 'bodies': 5,
                                    'mapped_bodies': 5 if mapped is None else mapped, 'shapes': 5,
                                    'mapped_shapes': 5 if mapped is None else mapped, 'unmapped': []} for n in names]}


def test_the_readback_must_show_every_own_asset_on_the_bodies_with_every_body_mapped():
    plan = bh.cloth_collision_plan(ALL, ALL, DUP)
    assert bh.own_bodies_mismatch(plan, _back(), PA) == []
    assert any('3 of 5 bodies' in g for g in bh.own_bodies_mismatch(plan, _back(mapped=3), PA))
    assert any('uses None' in g for g in bh.own_bodies_mismatch(plan, _back(pa=None), PA))
    assert any('no readback' in g for g in bh.own_bodies_mismatch(plan, _back(names=['Grux_APEX']), PA))
    # the source path: an asset still on the bodies would meet them twice
    src = bh.cloth_collision_plan([], ALL, DUP)
    assert len(bh.own_bodies_mismatch(src, _back(), PA)) == 3
    assert bh.own_bodies_mismatch(src, _back(pa=None), PA) == []
    assert bh.own_bodies_mismatch(bh.cloth_collision_plan([], ALL, DUP, source=False), _back(), None) == []


def test_the_log_line_names_the_path_the_source_and_each_assets_mapped_bodies():
    plan = bh.cloth_collision_plan(ALL, ALL, DUP)
    lines = bh.cloth_collision_lines('Grux', plan, _back())
    assert lines[0] == 'CLOTH_COLLISION Grux: path asset, source not added, own bodies Grux_APEX, MT_Strap_a, MT_Strap_b'
    assert lines[1] == 'CLOTH_COLLISION Grux Grux_APEX: %s.X, 5/5 bodies and 5/5 shapes mapped (own)' % PA
    assert len(lines) == 4
    # what the driver did wins over the plan
    assert 'source added' in bh.cloth_collision_lines('Grux', plan, None, True)[0]
    assert bh.package_path(PA + '.PA_MT_Grux_ClothCollision') == PA and bh.package_path('') is None


# --- hair variants (#105): per-body picks beside the shared `hair`, which stays as it was -----------------------------

def _along(keys, pos):
    """The chain curve's value at `pos` (linear between keys, flat outside them)."""
    if pos <= keys[0][0]:
        return keys[0][1]
    for (t0, v0), (t1, v1) in zip(keys, keys[1:]):
        if pos <= t1:
            return v0 + (v1 - v0) * (pos - t0) / (t1 - t0)
    return keys[-1][1]


def _hair_table(name, bones=4):
    """[(spring Hz, angle limit deg, limit strength Hz)] per particle of a `bones`-bone chain (positions 0 to 1)."""
    spec = bh.load()['behaviours'][name]
    native, curves = spec['native'], spec['chain_curves']
    out = []
    for i in range(bones):
        pos = i / (bones - 1.0)
        out.append((native['Strength'] * _along(curves['StrengthMultiplier'], pos),
                    native['AngleLimit'] * _along(curves['AngleLimitMultiplier'], pos),
                    native['AngleLimitStrength'] * _along(curves['AngleLimitStrengthMultiplier'], pos)))
    return out


def test_the_shared_hair_behaviour_is_what_grux_and_the_others_rely_on():
    hair = bh.load()['behaviours']['hair']
    assert hair['native'] == {'Strength': 2.0, 'DampingRatio': 0.15, 'AngleLimit': 45.0, 'AngleLimitStrength': 3.0,
                              'GravityMultiplier': 0.5}
    assert hair['chain_curves'] == {'AngleLimitMultiplier': [[0.0, 0.1], [0.8, 0.4], [1.0, 1.0]],
                                    'StrengthMultiplier': [[0.0, 6.0], [0.6, 2.0], [1.0, 1.0]],
                                    'AngleLimitStrengthMultiplier': [[0.0, 3.0], [1.0, 1.0]]}
    assert bh.load()['assign']['hair'] == 'hair'
    got = [tuple(round(v, 1) for v in row) for row in _hair_table('hair')]
    assert [r[1] for r in got] == [4.5, 10.1, 15.7, 45.0]            # the strand's limit: 4.5 / 10 / 16, then 45


def _strand_particles(rig, part):
    """A chain's particles as the rig spawns them: its bones, then each leaf's mesh-tail Null (a child of the leaf, so
    the chain's last particle: RigDynamicsExecutionHelpers.cpp:169-182 takes every child, ComputeBoneChainPositions
    spaces them 0..1)."""
    import os
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'HeroProfiles', rig + '.json')) as f:
        doc = json.load(f)
    bones = next(p['bones'] for p in doc['secondary']['parts'] if p['id'] == part)
    return len(bones) + len(doc['colliders']['chains'][part]['tails'])


def test_phase_hair_swings_whole_graded_to_a_firm_stop_at_the_tip():
    """#105, 'still too stiff during the charleston': each of her strands is 4 bones + its tail = 5 particles, the root
    kinematic, so the 4 moving segments sit at chain positions 0.25 / 0.5 / 0.75 / 1."""
    assert {_strand_particles('ParagonPhase', s) for s in ('hair_strand1_01', 'hair_strand2_01')} == {5}
    swing = _hair_table('hair_swing', 5)[1:]                                   # the moving segments, root to tip
    assert [round(r[0], 2) for r in swing] == [4.0, 3.0, 2.2, 1.6]             # spring Hz (was 8.67 / 5.33 / 2.4 / 1.4)
    assert [round(r[1], 2) for r in swing] == [18.0, 24.75, 33.75, 40.5]       # limit deg (was 9 / 13.5 / 29.25 / 45)
    assert [round(r[2], 2) for r in swing] == [9.0, 9.0, 12.0, 15.0]           # limit Hz (was 7.5 / 6 / 3.75 / 1.5)
    springs, limits = [r[0] for r in swing], [r[1] for r in swing]
    assert springs == sorted(springs, reverse=True) and limits == sorted(limits)    # graded root to tip
    assert springs[0] <= 0.5 * _hair_table('hair', 5)[1][0]                    # the root segment's spring halved at least
    assert max(limits) <= 45.0 and swing[-1][2] >= 5 * 1.5                     # a stop that holds, short of 60 deg
    spec, hair = bh.load()['behaviours']['hair_swing'], bh.load()['behaviours']['hair']
    assert spec['native'] == hair['native'] and spec['particle_radius_cm'] == 1.5


def test_a_small_accessory_swings_a_little_and_settles_only_when_it_hangs_free():
    """#108: the accessories no name classifies get a light, well damped swing in a narrow cone, and only where the
    fit finds them hanging free (hangs_free); the flag is checked like the other switches."""
    spec = bh.load()['behaviours']['trinket']
    assert spec['hangs_free'] is True and spec['particle_radius_cm'] == 1.5
    # the cone is a hard stop (#108 round 22: at 8 Hz it held 41% of the excess per 60 Hz step and the boots' parts ran
    # to 2-3x it); the spring, damping and gravity are as tuned
    assert {k: v for k, v in spec['native'].items() if k != 'AngleLimitStrength'} == {
        'Strength': 2.0, 'DampingRatio': 0.6, 'AngleLimit': 25.0, 'GravityMultiplier': 0.25}
    assert spec['native']['AngleLimitStrength'] >= 60.0
    pend = bh.load()['behaviours']['pendant']['native']
    assert spec['native']['AngleLimit'] < pend['AngleLimit'] and spec['native']['Strength'] > pend['Strength']
    with pytest.raises(ValueError, match='hangs_free'):
        bh.load({'trinket': {'hangs_free': 'yes'}})


def test_a_hard_cone_corrects_nearly_all_of_the_excess_each_solver_step():
    """The angle limit moves a particle by 1 / (1 + 1 / (2 pi f dt)^2) of its excess per step
    (RigParticleSimulation.cpp:326-330, one pass per step at 60 Hz, dynamics_rig MaxTimeStep): the trinket's stop takes
    at least 95% where the 8 Hz one took 41%."""
    def share(hz, dt=1.0 / 60.0):
        return 1.0 / (1.0 + 1.0 / (2.0 * math.pi * hz * dt) ** 2)
    assert share(8.0) == pytest.approx(0.41, abs=0.01)
    assert share(bh.load()['behaviours']['trinket']['native']['AngleLimitStrength']) >= 0.95


def test_a_part_shorter_than_its_behaviours_reference_gets_the_cone_in_proportion():
    """#108: a host's acceleration a swings a part of length L through about a / (L w^2): a 2.9 cm boot zipper is thrown
    2.6x as far as a 7.6 cm part on the same host, and at the solver's 60 Hz step no spring holds it (a 13 Hz spring
    still moves it only 42% of its error per step). A flap shorter than the behaviour's reference_cm gets its cone scaled by
    L / reference_cm, so its widest swing, edge to edge, is no more than a reference-length part's; a longer one, and a
    chain, keep the behaviour's cone."""
    lib = bh.load()
    spec = lib['behaviours']['trinket']
    ref, cone = spec['reference_cm'], spec['native']['AngleLimit']
    flap = lambda cm: {'kind': 'flap', 'tails': [{'length_cm': cm}]}  # noqa: E731
    assert bh.part_angle_limit(spec, flap(ref)) == cone
    assert bh.part_angle_limit(spec, flap(17.88)) == cone                      # a longer part: the behaviour's own
    assert bh.part_angle_limit(spec, flap(ref / 2.0)) == pytest.approx(cone / 2.0, abs=0.05)
    assert bh.part_angle_limit(spec, flap(2.93)) == round(cone * 2.93 / ref, 1)
    assert bh.part_angle_limit(spec, {'kind': 'chain', 'tails': [{'length_cm': 2.0}]}) == cone
    assert bh.part_angle_limit(spec, {'kind': 'flap', 'tails': []}) == cone   # no lever measured: unchanged
    # a behaviour without the entry, or without a cone, is untouched
    assert bh.part_angle_limit(lib['behaviours']['hair'], flap(2.0)) == 45.0
    assert bh.part_angle_limit(lib['behaviours']['hanging_cord'], flap(2.0)) is None
    for bad in (0.0, -1.0, 'long', True, float('inf')):
        with pytest.raises(ValueError, match='reference_cm'):
            bh.load({'trinket': {'reference_cm': bad}})
    with pytest.raises(ValueError, match='reference_cm'):
        bh.load({'hanging_cord': {'reference_cm': 8.0}})                       # nothing to scale


def test_aurora_hair_is_a_little_bouncier_by_a_lower_spring_and_damping_ratio_alone():
    hair, bouncy = bh.load()['behaviours']['hair'], bh.load()['behaviours']['hair_bouncy']
    assert bouncy['chain_curves'] == hair['chain_curves'] and bouncy['particle_radius_cm'] == 1.5
    assert {k: v for k, v in bouncy['native'].items() if k not in ('Strength', 'DampingRatio')} == {
        k: v for k, v in hair['native'].items() if k not in ('Strength', 'DampingRatio')}
    assert bouncy['native']['Strength'] == 1.7 and bouncy['native']['DampingRatio'] == 0.12
    assert [round(r[0], 1) for r in _hair_table('hair_bouncy')] == [10.2, 6.4, 3.1, 1.7]


def test_each_body_picks_its_hair_variant_in_the_profile_and_the_picks_are_counted_overrides():
    import os
    here = os.path.dirname(os.path.abspath(__file__))
    want = {'ParagonPhase': 'hair_swing', 'ParagonAurora': 'hair_bouncy'}
    for rig in ('ParagonPhase', 'ParagonAurora', 'ParagonGrux', 'ParagonKhaimera'):
        with open(os.path.join(here, '..', 'HeroProfiles', rig + '.json')) as f:
            doc = json.load(f)
        hair = [p['id'] for p in doc['secondary']['parts'] if p.get('preset') == 'hair']
        chains = doc['colliders']['chains']
        assert doc['override_count'] == len(doc['overrides'])
        if rig not in want:                                      # the others keep the shared behaviour
            assert all(chains[i]['behaviour'] == 'hair' for i in hair)
            assert not any(k.startswith('secondary.behaviours.hair') for k in doc['overrides'])
            continue
        assert hair and all(chains[i]['behaviour'] == want[rig] for i in hair)
        assert all(doc['secondary']['behaviours'][i] == want[rig] for i in hair)
        for i in hair:                      # a re-intake reapplies the same pick, so the profile and the override agree
            ov = doc['overrides']['secondary.behaviours.%s' % i]
            assert ov['value'] == want[rig] and ov['why'].strip()
        lib = bh.load()
        assert all(bh.resolve({'id': i, 'preset': 'hair', 'kind': 'chain'}, lib, doc['secondary']['behaviours']) ==
                   want[rig] for i in hair)
