"""mt_drive.apply_garment sets each garment key through the clothing interactor that owns it, and a collision friction
keeps the rest of the asset's collision settings (thickness, continuous collision, self thickness) as set. The fakes
expose only the interactors' real methods (UE 5.9: ChaosClothingSimulationInteractor.h, ClothingSimulationInteractor.h,
SkeletalMeshComponent.h), so a call to a setter the engine does not have fails here too."""
import importlib
import json
import sys
import types

import pytest

# UChaosClothingInteractor's BlueprintCallable setters (ChaosClothingSimulationInteractor.h:40-93), as Python names
CLOTH_METHODS = ('set_material_linear', 'set_material', 'set_material_buckling', 'set_long_range_attachment_linear',
                 'set_long_range_attachment', 'set_collision', 'set_backstop', 'set_damping', 'set_aerodynamics',
                 'set_wind', 'set_pressure', 'set_gravity', 'set_anim_drive_linear', 'set_anim_drive',
                 'set_velocity_scale', 'set_velocity_clamps', 'reset_and_teleport')
# UClothingSimulationInteractor's (ClothingSimulationInteractor.h:91-163)
SIM_METHODS = ('physics_asset_updated', 'cloth_config_updated', 'set_anim_drive_spring_stiffness',
               'enable_gravity_override', 'disable_gravity_override', 'set_num_iterations', 'set_max_num_iterations',
               'set_num_substeps')


def _module(monkeypatch):
    stub = types.ModuleType('unreal')
    stub.Vector = lambda x, y, z: ('Vector', x, y, z)
    stub.Vector2D = lambda x, y: ('Vector2D', x, y)
    stub.log = lambda *a, **k: None
    stub.Paths = types.SimpleNamespace(project_dir=lambda: '/x', convert_relative_path_to_full=lambda p: p)
    monkeypatch.setitem(sys.modules, 'unreal', stub)
    monkeypatch.delitem(sys.modules, 'mt_drive', raising=False)
    return importlib.import_module('mt_drive')


class _Recorder:
    METHODS = ()

    def __init__(self):
        self.calls = []

    def __getattr__(self, name):
        if name not in type(self).METHODS:
            raise AttributeError('%s has no method %s' % (type(self).__name__, name))
        return lambda *a: self.calls.append((name,) + a)


class _Cloth(_Recorder):
    METHODS = CLOTH_METHODS


class _Sim(_Recorder):
    METHODS = SIM_METHODS

    def __init__(self, names):
        super().__init__()
        self.cloth = {n: _Cloth() for n in names}

    def get_clothing_interactor(self, name):
        return self.cloth.get(name)


class _Mesh:
    def __init__(self, names):
        self.sim = _Sim(names)

    def get_clothing_simulation_interactor(self):
        return self.sim

    def set_cloth_max_distance_scale(self, s):          # USkeletalMeshComponent::SetClothMaxDistanceScale
        self.sim.calls.append(('max_distance_scale', s))


# what UHeroDynamicsTools.SetClothCollision reports per asset (HeroDynamicsTools.cpp:500-511)
REPORT = {'Grux_APEX': {'thickness': 1.0, 'friction': 0.5, 'self_thickness': 0.0, 'ccd': True}}


def test_the_fake_refuses_a_setter_the_engine_does_not_have():
    with pytest.raises(AttributeError):
        _Cloth().set_friction(0.1)


def test_friction_keeps_the_asset_thickness_and_the_continuous_collision_already_set(monkeypatch):
    mt = _module(monkeypatch)
    mesh = _Mesh(['Grux_APEX'])
    mt.apply_garment(mesh, REPORT, {'friction': 0.05}, 'Grux')
    assert mesh.sim.cloth['Grux_APEX'].calls == [('set_collision', 1.0, 0.05, True, 0.0)]


def test_thickness_and_friction_go_in_one_collision_call_keeping_the_rest(monkeypatch):
    mt = _module(monkeypatch)
    mesh = _Mesh(['Grux_APEX'])
    mt.apply_garment(mesh, REPORT, {'thickness': 2.5}, 'Grux')
    assert mesh.sim.cloth['Grux_APEX'].calls == [('set_collision', 2.5, 0.5, True, 0.0)]
    mesh = _Mesh(['Grux_APEX'])
    mt.apply_garment(mesh, REPORT, {'thickness': 2.5, 'friction': 0.05}, 'Grux')
    assert mesh.sim.cloth['Grux_APEX'].calls == [('set_collision', 2.5, 0.05, True, 0.0)]


def test_one_assets_ccd_goes_in_its_own_collision_call_keeping_the_rest(monkeypatch):
    # the hair asset's config turns continuous collision off for itself alone: the other asset is not called
    mt = _module(monkeypatch)
    mesh = _Mesh(['Grux_APEX', 'MT_Hair'])
    report = dict(REPORT, MT_Hair={'thickness': 1.0, 'friction': 0.8, 'self_thickness': 2.0, 'ccd': True})
    mt.apply_garment(mesh, {'MT_Hair': report['MT_Hair']}, {'ccd': False}, 'Phase')
    assert mesh.sim.cloth['MT_Hair'].calls == [('set_collision', 1.0, 0.8, False, 2.0)]
    assert mesh.sim.cloth['Grux_APEX'].calls == []
    with pytest.raises(RuntimeError):
        mt.apply_garment(_Mesh(['MT_Hair']), ['MT_Hair'], {'ccd': False}, 'Phase')


def test_tethers_go_through_the_weighted_setter_not_the_log_mapped_linear_one(monkeypatch):
    # SetLongRangeAttachmentLinear maps its stiffness through Loge (ChaosClothingSimulationInteractor.cpp): 0.5 there is
    # not 0.5. SetLongRangeAttachment takes the weighted value as given, the same at both ends of the map.
    mt = _module(monkeypatch)
    mesh = _Mesh(['Grux_APEX'])
    mt.apply_garment(mesh, list(REPORT), {'tether_stiffness': 0.5, 'tether_scale': 1.1}, 'Grux')
    assert mesh.sim.cloth['Grux_APEX'].calls == [
        ('set_long_range_attachment', ('Vector2D', 0.5, 0.5), ('Vector2D', 1.1, 1.1))]


def test_iterations_and_damping_use_the_real_setters(monkeypatch):
    mt = _module(monkeypatch)
    mesh = _Mesh(['Grux_APEX'])
    mt.apply_garment(mesh, REPORT, {'iterations': 4, 'damping': 0.05, 'local_damping': 0.0}, 'Grux')
    assert mesh.sim.calls == [('set_num_iterations', 4)]
    assert mesh.sim.cloth['Grux_APEX'].calls == [('set_damping', 0.05, 0.0)]


def test_friction_without_the_collision_report_is_refused(monkeypatch):
    # a list of names says nothing about the thickness and CCD the call would otherwise reset to the engine defaults
    mt = _module(monkeypatch)
    with pytest.raises(RuntimeError):
        mt.apply_garment(_Mesh(['Grux_APEX']), ['Grux_APEX'], {'friction': 0.05}, 'Grux')


def test_the_config_scale_material_and_the_gravity_scale_use_their_own_setters(monkeypatch):
    # SetMaterial takes the config's own 0..1 at both ends of a weight map; SetMaterialLinear would map it through Loge
    mt = _module(monkeypatch)
    mesh = _Mesh(['Grux_APEX'])
    mt.apply_garment(mesh, list(REPORT), {'stiffness_edge': 1.0, 'stiffness_bending': 0.25, 'stiffness_area': 1.0,
                                          'gravity_scale': 2.0}, 'Grux')
    assert mesh.sim.cloth['Grux_APEX'].calls == [
        ('set_material', ('Vector2D', 1.0, 1.0), ('Vector2D', 0.25, 0.25), ('Vector2D', 1.0, 1.0)),
        ('set_gravity', 2.0, False, ('Vector', 0.0, 0.0, 0.0))]


def test_the_belt_flare_goes_through_the_vertex_offsets_tool_and_refuses_a_miss(monkeypatch):
    mt = _module(monkeypatch)
    sent = []

    def set_vertex_offsets(mesh, set_id, positions, offsets, match):
        sent.append((set_id, positions, offsets, match))
        return json.dumps({'ok': True, 'matched': len(positions), 'unmatched': [], 'vertices': 3})
    mt.unreal.HeroDynamicsTools = types.SimpleNamespace(set_vertex_offsets=set_vertex_offsets)
    flare = {'set': 7, 'match_cm': 0.01, 'positions': [[1.0, 2.0, 3.0]], 'offsets': [[0.0, 0.5, 0.1]],
             'angles': {'A/1': 8.0}}
    got = mt.apply_offsets(object(), flare, 'Grux')
    assert sent == [(7, [('Vector', 1.0, 2.0, 3.0)], [('Vector', 0.0, 0.5, 0.1)], 0.01)]
    assert got['angles'] == {'A/1': 8.0} and got['vertices'] == 3
    assert mt.apply_offsets(object(), None) is None
    mt.unreal.HeroDynamicsTools = types.SimpleNamespace(set_vertex_offsets=lambda *a: json.dumps(
        {'ok': True, 'unmatched': [0]}))
    with pytest.raises(RuntimeError):
        mt.apply_offsets(object(), flare, 'Grux')


def test_the_plate_turn_goes_through_the_particle_offsets_tool_and_refuses_what_it_refuses(monkeypatch):
    mt = _module(monkeypatch)
    sent = []

    def set_cloth_particle_offsets(mesh, asset, particles, offsets, rotations):
        sent.append((asset, particles, offsets, rotations))
        return json.dumps({'ok': True, 'particles': len(particles), 'max_offset_cm': 4.8, 'render_pinned': 0,
                           'render_static_share': 0, 'render_carried': 9})
    mt.unreal.HeroDynamicsTools = types.SimpleNamespace(set_cloth_particle_offsets=set_cloth_particle_offsets,
                                                        cloth_particle_offsets_status=lambda m: json.dumps(
                                                            {'ok': True, 'registered': True, 'steps': 3}))
    turn = {'theta_deg': 10.0, 'tip_cm': 6.9, 'pieces': {'Grux_APEX/1': {'span_cm': 24.2}},
            'assets': {'Grux_APEX': {'particles': [118, 119], 'offsets': [[0.0, 2.6, -0.7], [0.0, 2.6, -0.7]],
                                     'rotations': [[0.17, 0.0, 0.0], [0.17, 0.0, 0.0]]}}}
    got = mt.apply_turn(object(), turn, 'Grux')
    assert sent == [('Grux_APEX', [118, 119], [('Vector', 0.0, 2.6, -0.7)] * 2, [('Vector', 0.17, 0.0, 0.0)] * 2)]
    assert got['theta_deg'] == 10.0 and got['span_cm'] == {'Grux_APEX/1': 24.2} and got['max_offset_cm'] == 4.8
    assert mt.apply_turn(object(), None) is None and mt.turn_status(object())['steps'] == 3
    with pytest.raises(RuntimeError):
        mt.apply_turn(object(), dict(turn, assets=dict(turn['assets'], Other=turn['assets']['Grux_APEX'])), 'Grux')
    mt.unreal.HeroDynamicsTools = types.SimpleNamespace(set_cloth_particle_offsets=lambda *a: json.dumps(
        {'ok': False, 'error': '3 of the 9 render vertices keep part of their own skin'}))
    with pytest.raises(RuntimeError):
        mt.apply_turn(object(), turn, 'Grux')


def test_the_plate_yield_adds_its_rungs_at_weight_0_and_draws_each_frames_angle(monkeypatch):
    mt = _module(monkeypatch)
    import cloth_belt
    sets, weights = [], []

    def set_vertex_offsets(mesh, set_id, positions, offsets, match):
        sets.append((set_id, len(positions), offsets[0], match))
        return json.dumps({'ok': True, 'matched': len(positions), 'unmatched': []})

    def set_vertex_offset_weights(mesh, ids, ws):
        weights.append((list(ids), list(ws)))
        return json.dumps({'ok': True, 'sets': len(ids), 'weights': list(ws)})
    mt.unreal.HeroDynamicsTools = types.SimpleNamespace(set_vertex_offsets=set_vertex_offsets,
                                                        set_vertex_offset_weights=set_vertex_offset_weights)
    spec = {'positions': [[1.0, 2.0, 3.0]], 'match_cm': 0.01, 'clear_cm': 2.0, 'bones': ['belt', 'thigh_l'],
            'rungs': [{'deg': 25.0, 'set': 9, 'offsets': [[0.0, 1.0, 0.0]]},
                      {'deg': 30.0, 'set': 10, 'offsets': [[0.0, 2.0, 0.0]]},
                      {'deg': 35.0, 'set': 11, 'offsets': [[0.0, 3.0, 0.0]]}]}
    got = mt.apply_yield(object(), spec, 'Grux')
    # rung 0 is the plate turn's flare, set by apply_offsets: only the further rungs are added, then all weighted
    assert sets == [(10, 1, ('Vector', 0.0, 2.0, 0.0), 0.01), (11, 1, ('Vector', 0.0, 3.0, 0.0), 0.01)]
    assert weights == [([9, 10, 11], [1.0, 0.0, 0.0])] and got['sets'] == [9, 10, 11]
    pose = {'deg': 27.5, 'weights': [0.5, 0.5, 0.0], 'clear_cm': 2.0, 'capped': False}
    seen = []
    monkeypatch.setattr(cloth_belt, 'yield_pose', lambda s, tms: seen.append(tms) or pose)
    tms = {'belt': [0.0] * 7, 'thigh_l': [1.0] * 7}
    assert mt.yield_tick(object(), spec, tms, 'Grux') == pose
    assert seen == [tms] and weights[-1] == ([9, 10, 11], [0.5, 0.5, 0.0])
    # a smoothed track's angle for the frame reaches the rule as its floor
    floors = []
    monkeypatch.setattr(cloth_belt, 'yield_pose', lambda s, t, floor=None: floors.append(floor) or pose)
    assert mt.yield_tick(object(), spec, tms, 'Grux', 31.0) == pose and floors == [31.0]
    assert mt.yield_tick(object(), None) is None and mt.apply_yield(object(), None) is None
    # a binary without the weight setter is refused, not drawn at one angle quietly
    mt.unreal.HeroDynamicsTools = types.SimpleNamespace(set_vertex_offsets=set_vertex_offsets)
    with pytest.raises(RuntimeError, match='rebuild'):
        mt.apply_yield(object(), spec, 'Grux')


def test_the_garment_hem_adds_its_nodes_at_weight_0_and_draws_each_frames_angles(monkeypatch):
    mt = _module(monkeypatch)
    import garment_hem
    sets, weights = [], []

    def set_vertex_offsets(mesh, set_id, positions, offsets, match):
        sets.append((set_id, len(positions), offsets[0], match))
        return json.dumps({'ok': True, 'matched': len(positions), 'unmatched': [], 'vertices': 2,
                           'materials_not_for_morphs': []})

    def set_vertex_offset_weights(mesh, ids, ws):
        weights.append((list(ids), list(ws)))
        return json.dumps({'ok': True})
    mt.unreal.HeroDynamicsTools = types.SimpleNamespace(set_vertex_offsets=set_vertex_offsets,
                                                        set_vertex_offset_weights=set_vertex_offset_weights)
    spec = {'positions': [[1.0, 2.0, 3.0]], 'match_cm': 0.01, 'bones': ['pelvis', 'thigh_l'],
            'sets': [{'node': [0, 1], 'degs': [0.0, 15.0], 'set': 0x4801, 'offsets': [[0.0, 1.0, 0.0]]},
                     {'node': [1, 1], 'degs': [15.0, 15.0], 'set': 0x4803, 'offsets': [[0.0, 2.0, 0.0]]}]}
    got = mt.apply_hem(object(), spec, 'Phase')
    assert sets == [(0x4801, 1, ('Vector', 0.0, 1.0, 0.0), 0.01), (0x4803, 1, ('Vector', 0.0, 2.0, 0.0), 0.01)]
    assert weights == [([0x4801, 0x4803], [0.0, 0.0])] and got['sets'] == [0x4801, 0x4803]
    drawn = {'degs': {'l': 7.5, 'r': 15.0}, 'sets': [0x4801, 0x4803], 'weights': [0.5, 0.5]}
    seen = []
    monkeypatch.setattr(garment_hem, 'frame_weights', lambda s, tms: seen.append(tms) or drawn)
    tms = {'pelvis': [0.0] * 7, 'thigh_l': [1.0] * 7}
    assert mt.hem_tick(object(), spec, tms, 'Phase') == drawn
    assert seen == [tms] and weights[-1] == ([0x4801, 0x4803], [0.5, 0.5])
    assert mt.hem_tick(object(), None) is None and mt.apply_hem(object(), None) is None
    monkeypatch.setattr(garment_hem, 'frame_weights', lambda s, tms: None)
    with pytest.raises(RuntimeError, match='not read'):
        mt.hem_tick(object(), spec, tms, 'Phase')
    # a position that finds no vertex (not the mesh probed), and a binary without the weight setter, are refused
    mt.unreal.HeroDynamicsTools = types.SimpleNamespace(
        set_vertex_offsets=lambda *a: json.dumps({'ok': True, 'unmatched': [0]}),
        set_vertex_offset_weights=set_vertex_offset_weights)
    with pytest.raises(RuntimeError, match='found no vertex'):
        mt.apply_hem(object(), spec, 'Phase')
    mt.unreal.HeroDynamicsTools = types.SimpleNamespace(set_vertex_offsets=set_vertex_offsets)
    with pytest.raises(RuntimeError, match='rebuild'):
        mt.apply_hem(object(), spec, 'Phase')


def test_the_anim_drive_goes_through_the_weighted_setter_on_the_named_asset_only(monkeypatch):
    # SetAnimDriveLinear maps through Loge and zeroes the low end (ChaosClothingSimulationInteractor.cpp 180-191);
    # SetAnimDrive takes the weighted values as given. One asset named: the other cloth is not touched.
    mt = _module(monkeypatch)
    mesh = _Mesh(['Grux_APEX', 'MT_Strap_a'])
    mt.apply_garment(mesh, ['MT_Strap_a'], {'anim_drive_stiffness': 0.05, 'anim_drive_damping': 1.0}, 'Grux')
    assert mesh.sim.cloth['MT_Strap_a'].calls == [('set_anim_drive', ('Vector2D', 0.05, 0.05), ('Vector2D', 1.0, 1.0))]
    assert mesh.sim.cloth['Grux_APEX'].calls == [] and mesh.sim.calls == []


def test_an_anim_drive_range_spans_the_weight_map_as_given(monkeypatch):
    # cloth_falloff asks [0, high]: the low end must stay 0 so an unpainted particle (weight 0) is not driven
    mt = _module(monkeypatch)
    mesh = _Mesh(['Grux_APEX'])
    mt.apply_garment(mesh, ['Grux_APEX'], {'anim_drive_stiffness': [0.0, 0.4], 'anim_drive_damping': [0.0, 0.6]}, 'Grux')
    assert mesh.sim.cloth['Grux_APEX'].calls == [('set_anim_drive', ('Vector2D', 0.0, 0.4), ('Vector2D', 0.0, 0.6))]
    with pytest.raises(ValueError, match='low, high'):
        mt.apply_garment(mesh, ['Grux_APEX'], {'anim_drive_stiffness': [0.1], 'anim_drive_damping': 0.0}, 'Grux')


def test_the_ride_sets_its_held_limit_on_each_asset_after_the_ride_and_refuses_an_old_binary(monkeypatch):
    mt = _module(monkeypatch)
    calls = []
    lim = {'speed_cm_s': 90.0, 'accel_cm_s2': 1350.0, 'floor_cm': 0.5, 'anticipate': True}

    def ride(mesh, name, bodies, on):
        calls.append(('ride', name))
        return json.dumps({'ok': True, 'asset': name})

    def limit(mesh, name, v, a, f, ant, on):
        calls.append(('limit', name, v, a, f, ant, on))
        return json.dumps({'ok': True, 'asset': name, 'limit': True})

    def status(mesh, reset):
        calls.append(('status', reset))
        return json.dumps({'ok': True, 'assets': {}})
    mt.unreal.load_asset = lambda p: object()
    mt.unreal.HeroDynamicsTools = types.SimpleNamespace(set_cloth_surface_ride=ride, set_cloth_surface_ride_limit=limit,
                                                        cloth_surface_ride_status=status)
    got = mt.apply_ride(object(), {'assets': ['A', 'B'], 'bodies': '/Game/PA', 'held_limit': lim}, ['A', 'B', 'C'], 'G')
    assert calls == [('ride', 'A'), ('limit', 'A', 90.0, 1350.0, 0.5, True, True),
                     ('ride', 'B'), ('limit', 'B', 90.0, 1350.0, 0.5, True, True)]
    assert got['A']['held_limit']['limit'] is True
    calls.clear()
    mt.apply_ride(object(), {'assets': ['A'], 'bodies': '/Game/PA'}, ['A'], 'G')
    assert calls == [('ride', 'A')]                       # no limit asked: none set
    mt.ride_status(object(), reset_peaks=True)
    assert calls[-1] == ('status', True)
    mt.unreal.HeroDynamicsTools = types.SimpleNamespace(set_cloth_surface_ride=ride)
    with pytest.raises(RuntimeError, match='rebuild the plugin'):
        mt.apply_ride(object(), {'assets': ['A'], 'bodies': '/Game/PA', 'held_limit': lim}, ['A'], 'G')
    with pytest.raises(RuntimeError, match='rebuild the plugin'):
        mt.apply_ride(object(), {'assets': ['A'], 'bodies': '/Game/PA', 'push_free': False}, ['A'], 'G')

    def free(mesh, name, on):
        calls.append(('free', name, on))
        return json.dumps({'ok': True, 'asset': name, 'push_free': on})
    calls.clear()
    mt.unreal.HeroDynamicsTools = types.SimpleNamespace(set_cloth_surface_ride=ride, set_cloth_surface_ride_free=free)
    got = mt.apply_ride(object(), {'assets': ['A'], 'bodies': '/Game/PA', 'push_free': False}, ['A'], 'G')
    assert calls == [('ride', 'A'), ('free', 'A', False)] and got['A']['push_free'] is False


def test_a_partial_collision_override_keeps_the_garments_other_value_not_the_assets(monkeypatch):
    # the asset authors friction 0.5, the garment sets 0.05: a strap's {"thickness": 2} must keep 0.05, and a
    # friction-only override the thickness the garment set
    mt = _module(monkeypatch)
    report = {'MT_Strap_a': {'thickness': 0.4, 'friction': 0.5, 'self_thickness': 0.0, 'ccd': True}}
    now = mt.collision_after(report, {'friction': 0.05, 'damping': 0.02})
    assert now == {'MT_Strap_a': {'thickness': 0.4, 'friction': 0.05, 'self_thickness': 0.0, 'ccd': True}}
    assert report['MT_Strap_a']['friction'] == 0.5                       # the report itself is left as read
    mesh = _Mesh(['MT_Strap_a'])
    mt.apply_garment(mesh, now, {'thickness': 2.0}, 'Grux')
    assert mesh.sim.cloth['MT_Strap_a'].calls == [('set_collision', 2.0, 0.05, True, 0.0)]
    now = mt.collision_after(report, {'thickness': 1.5})
    mesh = _Mesh(['MT_Strap_a'])
    mt.apply_garment(mesh, now, {'friction': 0.3}, 'Grux')
    assert mesh.sim.cloth['MT_Strap_a'].calls == [('set_collision', 1.5, 0.3, True, 0.0)]
    assert mt.collision_after(report, {}) == report and mt.collision_after(None, {'friction': 0.1}) == {}


def test_the_shared_cloth_set_up_runs_collision_garment_then_ride_in_the_reviews_order(monkeypatch):
    # mt_drive.apply_cloth_spec is the one set-up the mocap review and the site contract take use: the collision source,
    # CCD and substeps, then the garment on what that call reported, then the flare, then the ride
    mt = _module(monkeypatch)
    calls = []
    mesh = _Mesh(['dress_one'])
    mesh.add_cloth_collision_source = lambda comp, pa: calls.append(('source', pa))

    def set_cloth_collision(comp, ccd, substeps):
        calls.append(('collision', ccd, substeps))
        return json.dumps({'ok': True, 'substeps': substeps, 'assets': {
            'dress_one': {'thickness': 1.0, 'friction': 0.01, 'self_thickness': 0.0, 'ccd': ccd}}})

    def ride(m, name, bodies, on):
        calls.append(('ride', name))
        return json.dumps({'ok': True, 'asset': name})
    mt.unreal.load_asset = lambda p: 'PA:' + p
    mt.unreal.HeroDynamicsTools = types.SimpleNamespace(set_cloth_collision=set_cloth_collision,
                                                        set_cloth_surface_ride=ride)
    cloth = {'collision_asset': '/Game/MT/Aurora/PA_MT_Aurora_ClothCollision', 'ccd': True, 'substeps': 2,
             'garment': {'damping': 0.0498, 'local_damping': 0.05, 'linear_velocity_scale': 0.225,
                         'angular_velocity_scale': 1.0, 'fictitious_angular_scale': 1.0},
             'offsets': None, 'ride': {'assets': ['dress_one'], 'bodies': '/Game/MT/Aurora/PA_MT_Aurora_ClothCollision'}}
    got = mt.apply_cloth_spec(mesh, cloth, 'Aurora')
    assert calls == [('source', 'PA:/Game/MT/Aurora/PA_MT_Aurora_ClothCollision'), ('collision', True, 2),
                     ('ride', 'dress_one')]
    assert mesh.sim.cloth['dress_one'].calls == [
        ('set_damping', 0.0498, 0.05), ('set_velocity_scale', ('Vector', 0.225, 0.225, 0.225), 1.0, 1.0)]
    assert set(got) == {'cloth', 'offsets', 'ride'} and got['offsets'] is None and got['ride']['dress_one']['ok']
    assert got['cloth']['substeps'] == 2
    # a tool's refusal stops the set-up: nothing is recorded as set
    mt.unreal.HeroDynamicsTools = types.SimpleNamespace(
        set_cloth_collision=lambda *a: json.dumps({'ok': False, 'error': 'no cloth'}))
    with pytest.raises(RuntimeError, match='no cloth'):
        mt.apply_cloth_spec(_Mesh(['dress_one']), dict(cloth, collision_asset=None), 'Aurora')


def test_the_review_driver_uses_the_shared_set_up_not_a_copy():
    import os
    here = os.path.dirname(os.path.abspath(__file__))
    for name in ('mocap_review_dynamics.py', 'pie_site_contract_drive.py'):
        src = open(os.path.join(here, name), encoding='utf-8').read()
        assert '_mt.apply_cloth_spec(' in src, name
        assert 'set_cloth_collision(' not in src and 'apply_garment(' not in src, name


def test_no_garment_keys_touch_no_interactor(monkeypatch):
    mt = _module(monkeypatch)
    mesh = _Mesh(['Grux_APEX'])
    assert mt.apply_garment(mesh, REPORT, {'tuned': 'x'}, 'Grux') == {'tuned': 'x'}
    assert mesh.sim.cloth['Grux_APEX'].calls == [] and mesh.sim.calls == []
