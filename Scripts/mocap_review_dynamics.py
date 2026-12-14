"""MRQ driver for the mocap review render (#70). Exec'd by mrq_render.render_shot before the render, with
unreal._MT_REVIEW_DYN_CFG = {mesh package path: spec} set by the host (mocap_review.run). A spec is
{'pp_class': post-process AnimBP class path or None, 'alpha': 0..1, 'grip_alpha': 0..1 or None (the ABP's
default), 'bones': [bones to record], 'cloth': None or
{'collision_asset', 'substeps', 'garment', 'collision' (the plan: source or the assets' own bodies), 'strap_config'
({strap asset: settings}, set after the garment and read back on the first output frame), 'falloff' ({asset: anim drive
ranges}, cloth_falloff.runtime, set after the strap config)}, 'pen': None or {'limbs': [[bone, aim]], 'exclude': [bone], 'tol'}}.
A slate pre-tick callback does three things in the PIE world, which is a copy: the level asset is never touched or
dirtied.

1. Each body's own dynamics (the hero's post-process AnimBP, its straps, belt and hair) run on top of the baked clip,
   as in the game. The override is transient (SkeletalMeshComponent.h: UPROPERTY(transient)
   OverridePostProcessAnimBP), so it cannot ride in the sequence's spawnable template: it is applied to each
   sequence-spawned actor once, before its first rendered frame, and recorded in unreal._MT_REVIEW_DYN_APPLIED for
   the host to verify. A body with a 'cloth' spec also gets what the dynamics drive gives its mesh cloth: the hero's
   cloth collision bodies as a collision source, continuous collision with the solver substeps, the garment settings.
2. A clean backdrop: every static mesh actor of the level that stands above the floor (mocap_review.is_backdrop_prop,
   by its bounds, no names or coordinates) is hidden in game, so the test level's ramp and stairs do not show behind
   the row. Their labels are recorded under '_hidden'. Static mesh actors that appear later are caught on a later tick.
3. A measurement, per rendered frame and per body (the host has the editor write unreal._MT_REVIEW_DYN_REC to a file in
   the capture directory and reads that, mocap_review.read_record: it can outgrow one MCP reply): the component-space
   transform of every bone in the spec's 'bones' (read with mt_drive.bone_transform, never a socket) and, for a body
   with a 'pen' spec, the cloth's penetration into its limbs (HeroDynamicsTools.MeasureClothPenetration) and its hem
   against its skinned pose (ClothSectionMotion, for cloth_motion); every sample also carries the world's last step
   ('dt'), its clock ('t') and the component's world location ('loc'), and with a plate yield ('cloth': {'yield'}) the
   plate angle drawn this frame ('plate_yield', mt_drive.yield_tick, set every tick from the pose, at or above the
   take's smoothed track on an output frame when the spec carries one: 'yield': {'track': {k: deg}}); with a garment
   hem corrective ('hem': garment_hem's plan, drawn in every render, the bake-only one too) the limbs' angles and the
   node weights drawn this frame ('hem', mt_drive.hem_tick). A sample is
   the pose the previous tick left, tagged with the render's output frame index before the tick; the host keeps the
   last sample per index.

The callback is unregistered by the host after the render.
"""
import importlib
import json

import unreal
import mocap_review                                # host-side module: stdlib only (render_shot put Scripts on sys.path)

_mt = importlib.reload(importlib.import_module('mt_drive'))      # bone reads: _mt.bone_transform, never a socket
_cfg = getattr(unreal, '_MT_REVIEW_DYN_CFG', None) or {}
unreal._MT_REVIEW_DYN_APPLIED = {'_hidden': []}
unreal._MT_REVIEW_DYN_REC = {}
_done = {}
_inst = {}           # actor -> the post-process instance the spec was applied to
_hidden = set()
_pipe = []
WITNESS_CURVES = ('MT_DynRigTick', 'MT_DynTeleport', 'MT_DynPosReset', 'MT_DynKinReset', 'MT_DynFrameSpeed')
HEM_SHARE = 0.2      # the free end of a garment: the fifth of its moving vertices with the largest reach


def _frame():
    """The running movie pipeline's output frame index (-1 before the first), None when it cannot be told."""
    lib = unreal.MoviePipelineLibrary
    if not _pipe:
        live = [p for p in unreal.ObjectIterator(unreal.MoviePipeline)
                if lib.get_overall_output_frames(p)[1] > 0
                and lib.get_overall_output_frames(p)[0] < lib.get_overall_output_frames(p)[1]]
        if len(live) != 1:
            return None
        _pipe.append(live[0])
    return lib.get_overall_output_frames(_pipe[0])[0]


def _tm(t):
    q = t.rotation
    return [round(t.translation.x, 3), round(t.translation.y, 3), round(t.translation.z, 3),
            round(q.x, 5), round(q.y, 5), round(q.z, 5), round(q.w, 5)]


def _sample(comp, spec, k, world):
    cs = unreal.RelativeTransformSpace.RTS_COMPONENT
    loc = comp.get_world_location()
    row = {'k': k, 'tm': {b: _tm(_mt.bone_transform(comp, b, cs)) for b in spec['bones']},
           # the world's last step and clock, and where the component stands: what the cloth and the rig integrated
           # over (a step that differs from the output frame's, or a component that moves, changes drag and inertia)
           'dt': round(unreal.GameplayStatics.get_world_delta_seconds(world), 6),
           't': round(unreal.GameplayStatics.get_time_seconds(world), 6),
           'loc': [round(loc.x, 3), round(loc.y, 3), round(loc.z, 3)]}
    inst = comp.get_post_process_instance() if spec.get('pp_class') else None
    if inst is not None:
        # the solver's own witnesses (teleport / reset flags): why a frame's pose is the bake's, not simulated
        row['curves'] = {c: inst.get_curve_value_with_default(c, -1.0) for c in WITNESS_CURVES}
    pen = spec.get('pen')
    if pen:
        bones, aims = ([unreal.Name(pair[i]) for pair in pen['limbs']] for i in (0, 1))
        row['pen'] = json.loads(unreal.HeroDynamicsTools.measure_cloth_penetration(
            comp, bones, aims, [unreal.Name(b) for b in pen['exclude']], pen['tol']))
        # the cloth's hem against its skinned pose (cloth_motion: drag lean, between the legs, jiggle); a binary from
        # before ClothSectionMotion records none
        motion = getattr(unreal.HeroDynamicsTools, 'cloth_section_motion', None)
        if motion is not None:
            row['cloth_motion'] = json.loads(motion(comp, float(pen.get('hem_share', HEM_SHARE))))
        # the cloth as it runs: the solver's iterations, substeps and particle counts in effect, and with 'particles'
        # each particle's animated position and max distance (mocap_review.feasibility); a binary without it: none
        state = getattr(unreal.HeroDynamicsTools, 'cloth_runtime_state', None)
        if state is not None:
            row['cloth_state'] = json.loads(state(comp, bool(pen.get('particles'))))
    return row


def _arm(inst, spec, applied):
    """Set the spec's alpha (and grip) on a post-process instance and record what it reads back in `applied`."""
    inst.set_editor_property('DynamicsAlpha', float(spec['alpha']))
    applied['instance'] = inst.get_class().get_path_name()
    applied['alpha'] = inst.get_editor_property('DynamicsAlpha')
    if spec.get('grip_alpha') is not None:
        # a bake that holds the hero's own carry: the ABP's grip layer must not replace it (mocap_review.grip_alpha).
        # An ABP built before the variable existed cannot: rebuild it.
        try:
            inst.set_editor_property('GripAlpha', float(spec['grip_alpha']))
        except Exception as exc:
            raise RuntimeError('%s has no GripAlpha (%r): rebuild its dynamics ABP with dynamics_graph.py'
                               % (applied['instance'], exc))
        applied['grip_alpha'] = inst.get_editor_property('GripAlpha')


def _tick(dt):
    try:
        world = unreal.EditorLevelLibrary.get_game_world()
        if world is None:
            return
        for actor in unreal.GameplayStatics.get_all_actors_of_class(world, unreal.StaticMeshActor):
            key = actor.get_path_name()
            if key in _hidden:
                continue
            origin, extent = actor.get_actor_bounds(False)
            if mocap_review.is_backdrop_prop(origin.z, extent.z):
                _hidden.add(key)
                actor.set_actor_hidden_in_game(True)
                unreal._MT_REVIEW_DYN_APPLIED['_hidden'].append(actor.get_actor_label())
        k = _frame()
        for actor in unreal.GameplayStatics.get_all_actors_of_class(world, unreal.SkeletalMeshActor):
            key = actor.get_path_name()
            comp = actor.skeletal_mesh_component
            mesh = comp.get_skeletal_mesh_asset()
            name = mesh.get_path_name().split('.')[0] if mesh else None
            spec = _cfg.get(name)
            if spec is None:
                continue
            output = k is not None and k >= 0
            if key in _done:
                inst = comp.get_post_process_instance() if spec.get('pp_class') else None
                if spec.get('pp_class') and inst != _inst.get(key):
                    # a new post-process instance, or none (the component re-initialised its animation): it starts at
                    # the ABP's defaults. Before frame 0 it is armed again; on an output frame the dynamics would
                    # quietly stop, so it is recorded for the host (mocap_review.dynamics_verdict), never re-armed
                    _inst[key] = inst
                    if output:
                        unreal._MT_REVIEW_DYN_APPLIED[name].setdefault('reinit', []).append(
                            [k, round(unreal.GameplayStatics.get_time_seconds(world), 4),
                             inst.get_editor_property('DynamicsAlpha') if inst is not None else None])
                    elif inst is not None:
                        _arm(inst, spec, unreal._MT_REVIEW_DYN_APPLIED[name])
                row = None
                strap_cfg = (spec.get('cloth') or {}).get('strap_config')
                # also with a falloff asked, and on any strap cloth duplicate: a painted anim drive map no range was
                # asked for is checked too (cloth_falloff.check_lines)
                if output and (strap_cfg or (spec.get('cloth') or {}).get('falloff')
                               or (spec.get('cloth') or {}).get('strap_assets')):
                    # the straps' settings as the running cloth's config holds them, once its interactor has synced
                    # (the set-up ran before the pre-roll): the host's STRAP_CONFIG lines, never the request echoed.
                    # Read on the first output frame and again on every later one (kept: the last): a cloth config
                    # refresh rebuilds each cloth's config from its asset (ChaosClothingSimulation.cpp 899-905)
                    state = getattr(unreal.HeroDynamicsTools, 'cloth_runtime_state', None)
                    got = ({'k': k, 'solver': json.loads(state(comp, False)).get('solver')}
                           if state is not None else {'k': k})
                    unreal._MT_REVIEW_DYN_APPLIED[name].setdefault('strap_config_state', got)
                    unreal._MT_REVIEW_DYN_APPLIED[name]['strap_config_state_last'] = got
                if output:
                    row = _sample(comp, spec, k, world)
                    unreal._MT_REVIEW_DYN_REC.setdefault(name, []).append(row)
                    if (spec.get('cloth') or {}).get('turn'):
                        # what the plate turn's callback has done so far: the host fails a render where it stopped
                        st = _mt.turn_status(comp)
                        unreal._MT_REVIEW_DYN_APPLIED[name].setdefault('turn_status_first', st)
                        unreal._MT_REVIEW_DYN_APPLIED[name]['turn_status'] = st
                    if (spec.get('cloth') or {}).get('ride'):
                        # the first output frame's read also resets the held-row limit's peaks: the last read's peaks
                        # are the output frames' alone, not the pre-roll's
                        first = 'ride_status_first' not in unreal._MT_REVIEW_DYN_APPLIED[name]
                        st = _mt.ride_status(comp, reset_peaks=first)
                        unreal._MT_REVIEW_DYN_APPLIED[name].setdefault('ride_status_first', st)
                        unreal._MT_REVIEW_DYN_APPLIED[name]['ride_status'] = st
                plate = (spec.get('cloth') or {}).get('yield')
                if plate:
                    # the plate yielding to the thighs: its angle from the pose this tick left, drawn before the frame
                    # renders (every tick, the pre-roll too), recorded on the output frame's sample for the measure.
                    # With a smoothed track (cloth_belt.yield_targets, from the take's bake-only samples) an output
                    # frame is drawn at its track angle, or the least angle above it that clears this pose; the
                    # pre-roll holds the first frame's, so frame 0 does not jump from the per-frame rule onto the track
                    track = plate.get('track') or {}
                    floor = track.get(k) if output else (track[min(track)] if track else None)
                    got = _mt.yield_tick(comp, plate, row['tm'] if row else None, name, floor)
                    if row is not None:
                        row['plate_yield'] = got
                if spec.get('hem'):
                    # the garment hem corrective (garment_hem): its grid nodes weighed from the limbs' angles this tick
                    got = _mt.hem_tick(comp, spec['hem'], row['tm'] if row else None, name)
                    if row is not None:
                        row['hem'] = got
                continue
            _done[key] = name
            earlier = unreal._MT_REVIEW_DYN_APPLIED.get(name) or {}
            # a mesh not recently rendered skips its animation update (ue-offcamera-mesh-skips-anim)
            comp.set_editor_property('visibility_based_anim_tick_option',
                                     unreal.VisibilityBasedAnimTickOption.ALWAYS_TICK_POSE_AND_REFRESH_BONES)
            if spec.get('forced_lod'):                 # a mesh whose cloth exists on one LOD (strap_cloth): that LOD
                comp.set_forced_lod(int(spec['forced_lod']))
            applied = {'actor': actor.get_name(), 'instance': None, 'alpha': None, 'grip_alpha': None, 'cloth': None,
                       'k': k, 't': round(unreal.GameplayStatics.get_time_seconds(world), 4)}
            # an earlier actor of the same mesh: its evidence is kept, and a new one on an output frame is a restart
            reinit = list(earlier.get('reinit') or []) + ([['new actor', k, applied['t']]] if earlier and output else [])
            if reinit:
                applied['reinit'] = reinit
            if spec.get('pp_class'):
                comp.set_override_post_process_anim_bp(unreal.load_class(None, spec['pp_class']), True)
                inst = comp.get_post_process_instance()
                _inst[key] = inst
                if inst is not None:
                    _arm(inst, spec, applied)
            cloth = spec.get('cloth')
            if cloth:
                # the shared set-up (mt_drive.apply_cloth_spec): collision, garment, strap config, falloff, flare,
                # yield, turn and ride, in that order; the plate yield is then drawn per tick below
                applied.update(_mt.apply_cloth_spec(comp, cloth, name))
            if spec.get('hem'):
                # the garment hem corrective's morph sets (render only, with or without the dynamics), then this
                # tick's angle so the first frame drawn is the pose's
                applied['hem'] = _mt.apply_hem(comp, spec['hem'], name)
                applied['hem']['first'] = _mt.hem_tick(comp, spec['hem'], None, name)
            unreal._MT_REVIEW_DYN_APPLIED[name] = applied
    except Exception as exc:                       # surfaced to the host, never swallowed
        unreal._MT_REVIEW_DYN_APPLIED['error'] = repr(exc)


prev = getattr(unreal, '_MT_REVIEW_DYN_HANDLE', None)
if prev is not None:
    unreal.unregister_slate_pre_tick_callback(prev)
unreal._MT_REVIEW_DYN_HANDLE = unreal.register_slate_pre_tick_callback(_tick)
