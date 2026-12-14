# The contract take's driver: one Template pawn on Lvl_MT_Army, driven through Idle, Locomotion, Action and Airborne
# under an MRQ render, with the Template's ten contract variables read off its anim instance on every rendered frame.
# The schedule, the variable list and every rule about what a frame may show are in site_contract.py; what the
# secondary motion is measured as is in site_motion.py; this file only touches the engine.
# Host: Scripts/site_contract_capture.py.
#
# Three actions, one config. The host runs `place` and `clear` with SC_ACTION / SC_CONFIG as globals
# (editor_ops.run_file); `drive` is what mrq_render.render_shot execs into a bare namespace, so it reads its config
# from unreal._MT_SITE_CONTRACT_CFG, which the host sets before the render.
#   place: EDITOR world, PIE stopped. Python cannot spawn into the play world, so the pawns are placed here and MRQ's
#          PIE duplicates them (the pie_dynamics_drive / army_spawn pattern), with a visual floor extension. It refuses
#          a pawn whose mesh does not load (the Template pawn without /Game/Characters/Mannequins). A hero with dynamics
#          also gets a REFERENCE pawn on its own lane, hidden in game: the same drive with no dynamics and its cloth
#          blended out, what the shown pawn's cloth and chains are measured against (site_motion).
#   drive: registers the tick. Writes its per-frame record through mt_drive's capture-evidence door (armed by
#          render_shot for this render's directory) every second of output and on the last frame. Each row carries
#          the camera as read back, the mesh's world position and the points that must stay in frame, so the host
#          can check the framing.
#   clear: removes what `place` put there and saves the level only if it was clean before (as pie_dynamics_drive),
#          so no unsaved change outlives the take; editor_session.py stop does the same for a take left behind.
#
# WHAT THE DRIVER WRITES, and nothing else:
#   * the movement component (the source the Template derives Speed / IsFalling / GroundedFlag from): real movement
#     throughout. While grounded the velocity is written every frame (forward x site_contract.speed_at), with walking
#     braking and braking friction at 0 so nothing else changes it, and the pawn travels through the world from
#     site_contract.START_X_CM, the camera following it (site_contract.follow). Held in place, the hero's cloth and
#     chains saw no travel (the dress hung straight down through the run): the rig's air is the component's own
#     world motion, and the mesh cloth inherits the reference bone's.
#   * the jump: LaunchCharacter with run_physics_with_no_controller (the pawn has no controller), so IsFalling comes
#     from a real MOVE_Falling and the landing from a real floor hit;
#   * UpperBodyState = 1 at each attack time (the literal '1': the variable is an int the EventGraph consumes and
#     resets to 0 when it plays AM_MT_Attack, pie_montage_layer_drive's trigger).
# The reference pawn gets every one of these writes too. Every other contract variable is left at its default and
# recorded as read. A hero's mesh cloth is set up by mt_drive.apply_cloth_spec, the mocap review's own set-up.
#
# Velocity writes pass notify_mode NEVER: the default notify path re-registers the component and reruns the pawn's
# construction script, which rebuilds the Template pawn's stand-in weapon mesh (army_conductor.py header).
#
# GOTCHA-A': no World/Actor/Component at module scope; the pawns are found by tag every tick.
import importlib
import json
import math
import os
import sys

import unreal

_SCRIPTS = os.path.join(unreal.Paths.convert_relative_path_to_full(unreal.Paths.project_dir()), 'Scripts')
if _SCRIPTS not in sys.path:
    sys.path.insert(0, _SCRIPTS)
_mt = importlib.reload(importlib.import_module('mt_drive'))
_sc = importlib.reload(importlib.import_module('site_contract'))

NO_NOTIFY = unreal.PropertyAccessChangeNotifyMode.NEVER
RECORD = 'contract_frames.json'
CFG_SLOT = '_MT_SITE_CONTRACT_CFG'
TAG = _sc.LABEL
REF = _sc.REF_LABEL
WITNESS_CURVES = ('MT_DynRigTick', 'MT_DynTeleport', 'MT_DynPosReset', 'MT_DynKinReset', 'MT_DynFrameSpeed')


def _config():
    cfg = globals().pop('SC_CONFIG', None)
    return dict(cfg if cfg is not None else (getattr(unreal, CFG_SLOT, None) or {}))


_cfg = _config()


def _editor_actors():
    return unreal.get_editor_subsystem(unreal.EditorActorSubsystem).get_all_level_actors()


WAS_CLEAN = '_MT_SITE_CONTRACT_LEVEL_WAS_CLEAN'
FLOOR_EXTEND_M = 5000.0      # pie_dynamics_drive's visual floor: the stage floor's far edge read as a black band


def _spawn(sub, cls, x, y, label, tags):
    pawn = sub.spawn_actor_from_class(cls, unreal.Vector(x, y, 200.0), unreal.Rotator(0.0, 0.0, 0.0))
    pawn.tags = [unreal.Name(t) for t in tags]
    mesh = pawn.get_editor_property('mesh')
    if mesh.get_skeletal_mesh_asset() is None:
        # The Template pawn's mesh is the engine template's SKM_Manny_Simple under /Game/Characters/Mannequins: a
        # project without that content renders an empty stage with every read failing ("no AnimInstance").
        sub.destroy_actor(pawn)
        raise RuntimeError('%s has no skeletal mesh here (its mesh asset does not load: is /Game/Characters/Mannequins '
                           'in this project?); nothing placed' % _cfg['pawn_class'])
    half = pawn.get_component_by_class(unreal.CapsuleComponent).get_scaled_capsule_half_height()
    pawn.set_actor_location(unreal.Vector(x, y, half + 1.0), False, False)
    pawn.set_actor_label(label)
    pawn.set_editor_property('auto_possess_ai', unreal.AutoPossessAI.DISABLED)
    pawn.set_editor_property('auto_possess_player', unreal.AutoReceiveInput.DISABLED)
    # a mesh the renderer has not drawn recently skips its animation update; the hidden reference is never drawn
    mesh.set_editor_property(
        'visibility_based_anim_tick_option', unreal.VisibilityBasedAnimTickOption.ALWAYS_TICK_POSE_AND_REFRESH_BONES)
    # The stand-in weapon cube never collides: a hero pawn without the Template's hand socket carries it at the root,
    # where it can overlap the floor (a suspect for the first take starting 70 cm up, in the air).
    for comp in pawn.get_components_by_class(unreal.StaticMeshComponent):
        comp.set_collision_enabled(unreal.CollisionEnabled.NO_COLLISION)
    return pawn, half


def place():
    """Place the pawn on the stage's floor (top at z 0) at START_X_CM, facing +X, unpossessed, always ticking its pose,
    and for a hero with dynamics the reference pawn on its own lane, hidden in game, its cloth blended out (set here,
    on the editor actor: set on the live PIE component it re-initialises the animation, pie_dynamics_drive._cloth).
    Never saved: `clear` removes them, and the level is recorded clean or not first, so `clear` (or editor_session.py
    stop) can leave it as it was."""
    setattr(unreal, WAS_CLEAN, not unreal.EditorLoadingAndSavingUtils.get_dirty_map_packages())
    clear()
    cls = unreal.load_class(None, _cfg['pawn_class'])
    if cls is None:
        raise RuntimeError('pawn class not found: %s' % _cfg['pawn_class'])
    sub = unreal.get_editor_subsystem(unreal.EditorActorSubsystem)
    x, y = _cfg['start']
    pawn, half = _spawn(sub, cls, x, y, TAG, [TAG])
    ref = None
    if _cfg.get('ref_lane_y') is not None:
        ref, _ = _spawn(sub, cls, x, y + float(_cfg['ref_lane_y']), REF, [TAG, REF])
        ref.get_editor_property('mesh').set_editor_property('cloth_blend_weight', 0.0)
        ref.set_actor_hidden_in_game(True)
    if _cfg.get('heat'):
        importlib.reload(importlib.import_module('dyn_heat')).ensure_material(unreal)    # built before PIE
    floor = sub.spawn_actor_from_class(unreal.StaticMeshActor, unreal.Vector(0.0, 0.0, -50.5), unreal.Rotator(0, 0, 0))
    smc = floor.static_mesh_component
    smc.set_static_mesh(unreal.load_asset('/Engine/BasicShapes/Cube.Cube'))
    smc.set_material(0, unreal.load_asset('/Engine/BasicShapes/BasicShapeMaterial.BasicShapeMaterial'))
    smc.set_collision_enabled(unreal.CollisionEnabled.NO_COLLISION)
    floor.set_actor_scale3d(unreal.Vector(FLOOR_EXTEND_M * 2.0, FLOOR_EXTEND_M * 2.0, 1.0))
    floor.set_actor_label(TAG + '_FloorExtension')
    floor.tags = [unreal.Name(TAG)]
    z = pawn.get_actor_location().z
    unreal.log('SITE_CONTRACT placed %s half_height=%.1f z=%.1f ref=%s' % (_cfg['pawn_class'], half, z, ref is not None))
    return {'placed': _cfg['pawn_class'], 'half_height': half, 'z': z,
            'mesh': pawn.get_editor_property('mesh').get_skeletal_mesh_asset().get_path_name(),
            'level_was_clean': getattr(unreal, WAS_CLEAN), 'reference': ref is not None,
            'tagged': [[a.get_class().get_name(), a.get_actor_label()] for a in _editor_actors()
                       if unreal.Name(TAG) in a.tags]}


def clear():
    """Remove what `place` put in the level. When the level was clean before `place`, it is saved after the removal
    (its content is then what it was), so no unsaved change is left behind; a level that was already dirty is left
    dirty and unsaved. The host also reloads the stage discarding changes (site_contract_capture.restore_stage)."""
    sub = unreal.get_editor_subsystem(unreal.EditorActorSubsystem)
    n = 0
    for actor in _editor_actors():
        if unreal.Name(TAG) in actor.tags:
            sub.destroy_actor(actor)
            n += 1
    saved = False
    if n and getattr(unreal, WAS_CLEAN, False):
        saved = bool(unreal.get_editor_subsystem(unreal.LevelEditorSubsystem).save_current_level())
    return {'cleared': n, 'saved': saved,
            'dirty': [p.get_name() for p in unreal.EditorLoadingAndSavingUtils.get_dirty_map_packages()]}


# ---- drive ----------------------------------------------------------------------------------------------------------

_S = {'handle': None, 'gen': None, 'rows': [], 'events': {}, 'fired': set(), 'launched': False, 'set_up': False,
      'last_now': None, 'mrq': None, 'total': None, 'dumped_at': -1, 'done': False, 'error': None, 'cam': None}


def _mrq_frame():
    """(output index, total output frames) of the running movie pipeline, or None before it exists (the driver is
    registered before the render starts). The pie_dynamics_drive read, without its raise on zero pipelines."""
    lib = unreal.MoviePipelineLibrary
    if _S['mrq'] is None:
        live = [p for p in unreal.ObjectIterator(unreal.MoviePipeline)
                if lib.get_overall_output_frames(p)[1] > 0
                and lib.get_overall_output_frames(p)[0] < lib.get_overall_output_frames(p)[1]]
        if len(live) != 1:
            return None
        _S['mrq'] = live[0]
        _S['total'] = lib.get_overall_output_frames(live[0])[1]
    return tuple(lib.get_overall_output_frames(_S['mrq']))


def _pawns(world):
    """(shown pawn, reference pawn or None) of the play world."""
    found = unreal.GameplayStatics.get_all_actors_with_tag(world, unreal.Name(TAG))
    # The floor extension carries the tag too (cleanup by tag), so the pawn is the one tagged Pawn; the reference
    # carries the reference tag as well.
    desc = [{'class': a.get_class().get_name(), 'label': a.get_actor_label(), 'pawn': isinstance(a, unreal.Pawn),
             'ref': unreal.Name(REF) in a.tags} for a in found]
    try:
        pawn = found[_sc.pick_tagged_pawn(desc)]
        ref = found[_sc.pick_tagged_pawn(desc, ref=True)] if _cfg.get('ref_lane_y') is not None else None
    except ValueError as exc:
        raise RuntimeError(str(exc))
    return pawn, ref


def _movement(pawn):
    """The movement settings for travel by written velocity: walking, braking and braking friction 0 (with no
    acceleration the written velocity is then the one the component moves by and the one the Template reads)."""
    cmc = pawn.get_editor_property('character_movement')
    cmc.set_editor_property('run_physics_with_no_controller', True, NO_NOTIFY)
    cmc.set_editor_property('orient_rotation_to_movement', False, NO_NOTIFY)
    cmc.set_editor_property('braking_deceleration_walking', 0.0, NO_NOTIFY)
    cmc.set_editor_property('braking_friction_factor', 0.0, NO_NOTIFY)
    cmc.set_editor_property('max_walk_speed', float(_cfg.get('run_cm_s', _sc.RUN_CM_S)), NO_NOTIFY)
    cmc.set_movement_mode(unreal.MovementMode.MOVE_WALKING)
    pawn.set_editor_property('use_controller_rotation_yaw', False)


def _set_up(pawn, ref):
    """First tick in the render's world: dynamics override (alpha 1 shown, 0 reference), LOD, movement settings, the
    shown mesh's cloth set-up and, for the heat take, the heatmap. Recorded in events."""
    mesh = pawn.get_editor_property('mesh')
    ev = _S['events']
    ev['anim_class'] = mesh.get_anim_instance().get_class().get_path_name() if mesh.get_anim_instance() else None
    ev['engine'] = unreal.SystemLibrary.get_engine_version()      # what a caption may say the take was rendered on
    ev['mesh'] = mesh.get_skeletal_mesh_asset().get_path_name() if mesh.get_skeletal_mesh_asset() else None
    for p, alpha in ((pawn, 1.0), (ref, 0.0)):
        if p is None:
            continue
        m = p.get_editor_property('mesh')
        if _cfg.get('pp_class'):
            pp = unreal.load_class(None, _cfg['pp_class'])
            if pp is None:
                raise RuntimeError('post-process class %s does not load' % _cfg['pp_class'])
            m.set_override_post_process_anim_bp(pp, True)
            inst = m.get_post_process_instance()
            if inst is None:
                raise RuntimeError('no post-process instance after the override')
            inst.set_editor_property('DynamicsAlpha', alpha)
            ev['pp' if p is pawn else 'pp_ref'] = {'class': inst.get_class().get_path_name(),
                                                   'alpha': inst.get_editor_property('DynamicsAlpha')}
        if _cfg.get('forced_lod'):
            m.set_forced_lod(int(_cfg['forced_lod']))
        _movement(p)
        if m.get_anim_instance() is None:
            raise RuntimeError('a pawn has no anim instance in the play world (mesh %s)' % ev['mesh'])
    # the Template's attack: the EventGraph plays this montage on UpperBodyState 1; without its source content it loads
    # with no skeleton and every play is refused ("Playing a Montage ... for the wrong Skeleton ... instead of (None)")
    am = unreal.load_asset(_sc.ATTACK_MONTAGE)
    sk = am.get_editor_property('skeleton') if am is not None else None
    ev['attack_montage'] = {'path': _sc.ATTACK_MONTAGE, 'loaded': am is not None,
                            'skeleton': sk.get_path_name() if sk is not None else None}
    ev['half_height'] = pawn.get_component_by_class(unreal.CapsuleComponent).get_scaled_capsule_half_height()
    first = pawn.get_actor_location()
    ev['first_location'] = [round(first.x, 2), round(first.y, 2), round(first.z, 2)]   # where PIE put the placed pawn
    if ref is not None:
        ev['ref_cloth_blend_weight'] = ref.get_editor_property('mesh').get_editor_property('cloth_blend_weight')
    if _cfg.get('cloth'):
        # the mocap review's own set-up of the hero's mesh cloth: collision, CCD and substeps, garment, ride
        ev['cloth'] = _mt.apply_cloth_spec(mesh, _cfg['cloth'], _cfg.get('subject', ''))
    if _cfg.get('heat'):
        dh = importlib.reload(importlib.import_module('dyn_heat'))
        material = unreal.load_asset(dh.MATERIAL)
        if material is None or ref is None:
            raise RuntimeError('heat: %s' % ('no reference pawn' if ref is None else '%s not found (place builds it)'
                                             % dh.MATERIAL))
        got = json.loads(unreal.HeroDynamicsTools.begin_displacement_heat(mesh, ref.get_editor_property('mesh'),
                                                                           material))
        if not got.get('ok'):
            raise RuntimeError('heat: %s' % got.get('error'))
        ev['heat'] = {'scale_cm': dh.SCALE_CM, 'material': dh.MATERIAL, 'begin': got}
    _S['set_up'] = True


def _quiet_other_pawns(world):
    """Turn off the collision of every pawn in the play world that is not the take's, once each, recorded in
    events['other_pawns']. The render's game mode (MoviePipelineGameMode, an AGameModeBase: DefaultPawnClass
    ADefaultPawn, a 35 cm collision sphere, GameModeBase.cpp:71, DefaultPawn.cpp:37) spawns its player pawn at the
    stage's PlayerStart (0, 0, 110) and only hides it (MoviePipelineGameMode.h SetCinematicMode). Its sphere stopped
    the run dead at x -69.76 (the capsule's 34.76 cm radius plus its 35) and, in the first take, pushed the pawn
    placed at the origin 69 cm aside when its launch first moved it."""
    seen = _S['events'].setdefault('other_pawns', {})
    for a in unreal.GameplayStatics.get_all_actors_of_class(world, unreal.Pawn):
        if unreal.Name(TAG) in a.tags or a.get_name() in seen:
            continue
        a.set_actor_enable_collision(False)
        loc = a.get_actor_location()
        seen[a.get_name()] = {'class': a.get_class().get_name(), 'collision_after': a.get_actor_enable_collision(),
                              'loc': [round(loc.x, 1), round(loc.y, 1), round(loc.z, 1)], 't': _S['last_now']}


def _hide_static_meshes(pawn):
    """The Template pawn's stand-in weapon (a scaled cube, SM_MT_Rifle) is a StaticMeshComponent its construction
    script attaches; the hero's own weapon is part of its skeletal mesh. Re-asserted every tick: a construction
    rerun would bring the cube back."""
    hidden = []
    for comp in pawn.get_components_by_class(unreal.StaticMeshComponent):
        if not comp.get_editor_property('hidden_in_game'):
            comp.set_hidden_in_game(True)
        hidden.append(comp.get_name())
    _S['events']['hidden_static_meshes'] = sorted(hidden)


def _camera(world, pawn):
    cams = unreal.GameplayStatics.get_all_actors_of_class(world, unreal.CineCameraActor)
    if not cams:            # the sequence's spawnable can arrive a tick after the play world
        return
    if len(cams) != 1:
        raise RuntimeError('expected the sequence\'s one spawnable CineCameraActor, found %d' % len(cams))
    c = _cfg['camera']
    at = pawn.get_actor_location()
    loc, look = (unreal.Vector(*v) for v in _sc.follow(c, (at.x, at.y)))      # the camera travels with the pawn
    cams[0].set_actor_location_and_rotation(loc, unreal.MathLibrary.find_look_at_rotation(loc, look), False, True)
    cine = cams[0].get_cine_camera_component()
    # The framing is computed for the default 23.76 x 13.365 mm filmback (site_contract.camera): set it, so a
    # sequence camera templated with another sensor cannot shoot wider than planned.
    fb = cine.get_editor_property('filmback')
    fb.set_editor_property('sensor_width', _sc.FILMBACK_MM[0])
    fb.set_editor_property('sensor_height', _sc.FILMBACK_MM[1])
    cine.set_editor_property('filmback', fb)
    look_at = cams[0].get_editor_property('lookat_tracking_settings')
    if look_at.get_editor_property('enable_look_at_tracking'):
        look_at.set_editor_property('enable_look_at_tracking', False)
        cams[0].set_editor_property('lookat_tracking_settings', look_at)
        _S['events']['lookat_tracking_was_on'] = True
    cine.set_editor_property('current_focal_length', float(c['focal_mm']))
    fs = cine.get_editor_property('focus_settings')
    fs.set_editor_property('focus_method', unreal.CameraFocusMethod.MANUAL)
    fs.set_editor_property('manual_focus_distance', float(c['distance_cm']))
    cine.set_editor_property('focus_settings', fs)
    if _cfg.get('exposure') is not None:
        # One locked exposure for every state, so the four tabs match (pie_dynamics_drive's value for this stage).
        pp = cine.get_editor_property('post_process_settings')
        for name in ('auto_exposure_min_brightness', 'auto_exposure_max_brightness'):
            pp.set_editor_property('override_' + name, True)
            pp.set_editor_property(name, float(_cfg['exposure']))
        cine.set_editor_property('post_process_settings', pp)
    # What the camera IS after the writes, read back for every row (site_contract.framing projects the pawn with it)
    at, rot = cams[0].get_actor_location(), cams[0].get_actor_rotation()
    _S['cam'] = {'loc': [round(at.x, 2), round(at.y, 2), round(at.z, 2)], 'pitch': round(rot.pitch, 3),
                 'yaw': round(rot.yaw, 3), 'roll': round(rot.roll, 3), 'hfov': round(cine.get_horizontal_field_of_view(), 3),
                 'focal_mm': round(cine.get_editor_property('current_focal_length'), 3),
                 'name': cams[0].get_name()}


def _move(pawns, t):
    """Every pawn's movement for output time t (None: warm-up, standing): grounded, the velocity forward x speed_at(t)
    written (the run, its ramp and its stop); falling, left to the jump. The launch at its time."""
    spd = _sc.speed_at(t, run=_cfg.get('run_cm_s', _sc.RUN_CM_S))
    launch = _sc.launch_due(t, _S['launched'])
    for pawn in pawns:
        cmc = pawn.get_editor_property('character_movement')
        if cmc.movement_mode != unreal.MovementMode.MOVE_FALLING:
            fwd = pawn.get_actor_forward_vector()
            cmc.set_editor_property('velocity', unreal.Vector(fwd.x * spd, fwd.y * spd, 0.0), NO_NOTIFY)
        if launch:
            pawn.launch_character(unreal.Vector(0.0, 0.0, float(_cfg.get('launch_cm_s', _sc.LAUNCH_CM_S))), True, True)
    if launch:
        _S['launched'] = True
        _S['events']['launch'] = {'t': t, 'z': pawns[0].get_actor_location().z}


def _attacks(t, labels):
    for i in _sc.attacks_due(t, _S['fired']):
        _S['fired'].add(i)
        for label in labels:
            reply = str(_mt.anim_debug_tools().call_method('SetAnimVariable', args=(label, 'UpperBodyState', '1')))
            _S['events'].setdefault('attacks', []).append({'i': i, 't': t, 'pawn': label, 'reply': reply})
            if not reply.startswith('ok:'):
                unreal.log_error('SITE_CONTRACT attack %d on %s did not write: %s' % (i, label, reply))


def _v(vec):
    return [round(vec.x, 3), round(vec.y, 3), round(vec.z, 3)]


def _extent(mesh):
    """The world points that must stay in frame: each held prop's capsule ends (its bone's transform applied to the
    profile's a / b) and the extremities' bones."""
    out = {}
    for p in _cfg.get('props') or []:
        tm = _mt.bone_transform(mesh, p['bone'])
        out[p['bone'] + '_a'] = _v(tm.transform_location(unreal.Vector(*p['a'])))
        out[p['bone'] + '_b'] = _v(tm.transform_location(unreal.Vector(*p['b'])))
    for b in _cfg.get('extent_bones') or []:
        out[b] = _v(_mt.bone_transform(mesh, b).translation)
    return out


def _motion(pawn, ref):
    """This frame's secondary motion (site_motion's 'dyn'): the parts' tips on both pawns and the body-bone distance
    between them, component space; each garment's hem, simulated and skinned; the rig's witness curves."""
    cs = unreal.RelativeTransformSpace.RTS_COMPONENT
    mesh = pawn.get_editor_property('mesh')
    d = {}
    tips = _cfg.get('tips') or {}
    d['tips'] = {k: _v(_mt.bone_transform(mesh, b, cs).translation) for k, b in tips.items()}
    if ref is not None:
        rmesh = ref.get_editor_property('mesh')
        d['tips_ref'] = {k: _v(_mt.bone_transform(rmesh, b, cs).translation) for k, b in tips.items()}
        # the body bones of the two pawns, position and turn: the reference stands for "the animation alone" only
        # while these agree (a head turned differently would move the hair's roots)
        pairs = [(_mt.bone_transform(mesh, b, cs), _mt.bone_transform(rmesh, b, cs)) for b in _cfg.get('ctrl') or []]
        d['ctrl_cm'] = round(max([math.dist(_v(a.translation), _v(b.translation)) for a, b in pairs] or [0.0]), 3)
        d['ctrl_deg'] = round(max([_mt.quat_angle_deg(a.rotation, b.rotation) for a, b in pairs] or [0.0]), 3)
    inst = mesh.get_post_process_instance() if _cfg.get('pp_class') else None
    if inst is not None:
        d['curves'] = {c: inst.get_curve_value_with_default(c, -1.0) for c in WITNESS_CURVES}
        d['pp_instance'] = inst.get_name()       # a second name during the clip is a restarted simulation
    if _cfg.get('cloth'):
        got = json.loads(unreal.HeroDynamicsTools.cloth_section_motion(mesh, float(_cfg.get('hem_share', 0.2))))
        if got.get('ok'):
            d['hem'] = [{'asset': s['asset'], 'final': s['hem_final'], 'skinned': s['hem_skinned'],
                         'sides': [{'final': h['final'], 'skinned': h['skinned']} for h in s.get('hem_sides') or []]}
                        for s in got.get('sections') or [] if s.get('hem_final') and s.get('hem_skinned')]
        else:
            d['hem_error'] = got.get('error')
    return d


def _read(pawn, ref, now, out, t):
    tools = _mt.anim_debug_tools()
    raw, vals = {}, {}
    for name in _sc.CONTRACT_NAMES + _sc.WITNESS_VARS:
        try:
            raw[name] = str(tools.call_method('GetAnimVariable', args=(TAG, name)))
        except Exception as exc:          # recorded as a failed read, never as a value
            raw[name] = 'ERROR: %s' % exc
        vals[name] = _sc.parse_reply(name, raw[name])
    state, weight = _sc.dominant_state(tools.call_method('GetAnimDebugState', args=(TAG,)))
    mesh = pawn.get_editor_property('mesh')
    inst = mesh.get_anim_instance()
    try:
        slot = float(inst.call_method('Blueprint_GetSlotMontageLocalWeight', args=(_sc.SLOT,)))
    except Exception:
        slot = None
    cmc = pawn.get_editor_property('character_movement')
    loc = pawn.get_actor_location()
    mw = mesh.get_world_location()
    row = {'out': out, 't': t, 'game_t': round(now, 5), 'vars': vals, 'state': state, 'state_w': round(weight, 4),
           'slot': slot, 'z': round(loc.z, 3), 'xy': [round(loc.x, 3), round(loc.y, 3)],
           'mesh_w': [round(mw.x, 2), round(mw.y, 2), round(mw.z, 2)], 'cam': _S['cam'],
           'cmc': {'mode': str(cmc.movement_mode), 'v': [round(c, 3) for c in (cmc.velocity.x, cmc.velocity.y,
                                                                              cmc.velocity.z)]},
           'extent': _extent(mesh)}
    if _cfg.get('pp_class'):
        row['dyn'] = _motion(pawn, ref)
    if _cfg.get('heat'):
        dh = importlib.import_module('dyn_heat')
        row['heat'] = json.loads(unreal.HeroDynamicsTools.apply_displacement_heat(
            mesh, ref.get_editor_property('mesh'), dh.SCALE_CM))
    if _cfg.get('cloth') and 'cloth_state' not in _S['events']:
        # the cloth as it runs on the first rendered frame: iterations, substeps, kinematic and dynamic particles
        _S['events']['cloth_state'] = json.loads(unreal.HeroDynamicsTools.cloth_runtime_state(mesh, False))
    bad = {n: raw[n] for n in raw if vals[n] is None}
    if bad:
        row['failed_reads'] = bad
    return row


def _dump(final=False):
    doc = {'config': _cfg, 'contract': [list(c) for c in _sc.CONTRACT], 'schedule': _sc.SCHEDULE, 'fps': _sc.FPS,
           'events': _S['events'], 'total': _S['total'], 'final': final, 'error': _S['error'], 'rows': _S['rows']}
    _mt.write_capture_evidence(RECORD, json.dumps(doc, default=str))


def _tick(dt):
    try:
        if int(getattr(unreal, '_MT_DRIVE_GEN', 0)) != _S['gen'] or _S['done']:
            if _S['handle'] is not None:
                unreal.unregister_slate_pre_tick_callback(_S['handle'])
                _S['handle'] = None
            return
        world = unreal.EditorLevelLibrary.get_game_world()
        if not world:
            return
        now = unreal.SystemLibrary.get_game_time_in_seconds(world)
        if now == _S['last_now']:          # the pre-tick can fire more than once per world step
            return
        _S['last_now'] = now
        fr = _mrq_frame()
        out = fr[0] if fr else None
        t = _sc.clock(out)
        pawn, ref = _pawns(world)
        pawns = [p for p in (pawn, ref) if p is not None]
        _quiet_other_pawns(world)
        if not _S['set_up']:
            _set_up(pawn, ref)
        for p in pawns:
            _hide_static_meshes(p)
        _camera(world, pawn)
        _move(pawns, t)
        _attacks(t, [TAG] + ([REF] if ref is not None else []))
        if _cfg.get('pp_class'):
            for p, alpha in ((pawn, 1.0), (ref, 0.0)):
                pp = p.get_editor_property('mesh').get_post_process_instance() if p is not None else None
                if pp is not None:
                    pp.set_editor_property('DynamicsAlpha', alpha)
        plate = (_cfg.get('cloth') or {}).get('yield')
        if plate:      # the plate yielding to the thighs: its angle from this pose, every tick (as the review draws it)
            _mt.yield_tick(pawn.get_editor_property('mesh'), plate, None, _cfg.get('subject', ''))
        if out is not None and out >= 0:
            _S['rows'].append(_read(pawn, ref, now, out, t))
            if out - _S['dumped_at'] >= _sc.FPS or out >= (_S['total'] or 0) - 1:
                _S['dumped_at'] = out
                last = out >= (_S['total'] or 0) - 1
                _dump(final=last)
                if last:
                    _S['done'] = True
                    unreal.log('SITE_CONTRACT done rows=%d' % len(_S['rows']))
    except Exception as exc:              # record and stop: a half-run must never read as a run
        _S['error'] = repr(exc)
        _S['done'] = True
        unreal.log_error('SITE_CONTRACT error %r' % exc)
        try:
            _dump(final=False)
        except Exception as exc2:
            unreal.log_error('SITE_CONTRACT dump failed %r' % exc2)


_action = globals().pop('SC_ACTION', 'drive')
if _action == 'place':
    MT_RESULT = place()
elif _action == 'clear':
    MT_RESULT = clear()
elif _action == 'drive':
    if not _cfg.get('camera'):
        raise RuntimeError('SITE_CONTRACT drive: no config at unreal.%s (the host sets it before the render)' % CFG_SLOT)
    _S['gen'] = _mt.retire_and_claim('_MT_SITE_CONTRACT')
    _S['handle'] = unreal.register_slate_pre_tick_callback(_tick)
    unreal._MT_SITE_CONTRACT = _S
    unreal.log('SITE_CONTRACT driver registered gen=%d frames=%d' % (_S['gen'], _sc.total_frames()))
else:
    raise ValueError('SC_ACTION must be place | drive | clear, not %r' % _action)
