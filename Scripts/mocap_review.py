"""A review render of a baked mocap clip on its bodies, side by side (design section 8, "Animator review"). Needs the
editor; renders through mrq_render.render_shot (MRQ over PIE) into captures/, then encodes an MP4.

    python Scripts/mocap_review.py <batch> <revision> <clip> [--bodies <HeroProfiles name> ...] [--fps 30]

The sequence /Game/MT/Mocap/<batch>/r<revision>/Seq_Review_<clip> holds one spawnable skeletal mesh per body, each
with an animation section playing its baked clip from frame 0 (the clip is the product under review, so a baked
track is right here, unlike the live-AnimBP shots) and, before it, a pre-roll section playing a lead-in: the clip's
first pose with its root bone travelling at the clip's starting velocity, the actor still (PREROLL_S, evaluated by
MRQ's warm-up, not output). The bodies face and walk +Y and stand in a row ALONG Y; the camera looks
from the side (-X, looking +X), so the row is screen-horizontal and a body that travels further than its neighbour
slides along the screen, never into depth (#70). The camera is fitted to every bone of every body over every frame.
"""
import argparse
import json
import math
import os
import re
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
LEVEL = '/Game/MT/Lvl_MT_Test'
# A review frame must show the pose sharp: no motion blur, no depth of field (the spawnable CineCamera focuses at
# 100000 cm and f/2.8, so a body 10 m away is out of focus; r.DepthOfFieldQuality 0 removes the pass whatever the
# lens says) and the anti-aliasing from 8 spatial samples of one instant (the default temporal AA at this tier
# softens the image, and temporal samples would smear a walker).
# r.Shadow.Virtual.ScreenRayLength: the screen-space trace that bridges a shadow from a caster lying close over its
# receiver. At the engine's 0.015 a garment hem 0.5-1 cm off the skin drew its shadow as blotches and a dotted line
# on the thigh (a brown-red stain on subsurface skin); at 0 the same hem draws a ragged band; at 0.05 the thigh is
# clean and the rest of the frame is unchanged (seventeen one-setting renders of one walk frame).
QUALITY = {'cvars': {'r.MotionBlurQuality': 0, 'r.DepthOfFieldQuality': 0, 'r.Shadow.Virtual.ScreenRayLength': 0.05},
           'aa': (8, 1)}


# --- editor side -------------------------------------------------------------------------------------------------

def _keys(binding, unreal, frames, values, start=0):
    """A transform track on `binding` over start..frames: {channel name: constant value, or [value per frame]}."""
    track = binding.add_track(unreal.MovieScene3DTransformTrack)
    sec = track.add_section()
    sec.set_range(start, frames)
    for ch in sec.get_all_channels():
        name = str(ch.get_editor_property('channel_name'))
        if name in values:
            v = values[name]
            for k, x in (enumerate(v) if isinstance(v, list) else [(0, v)]):
                ch.add_key(unreal.FrameNumber(k), float(x))


HOLD_PLAY_RATE = 1e-4      # a standing start's hold section: 1.5 s of it moves the clip 0.15 ms (a rate of 0 is no section)
# Defined here, with the editor-side code that reads it: the editor runs this file only as far as its own entry point.
LEAD_IN_READBACK_CM = 0.01   # a lead-in key read back further than this from its plan is a failed write, not rounding


def editor_lead_in(unreal, animation, path, root, offsets):
    """The pre-roll's lead-in at `path`: `animation`'s frame-0 pose on every key, its root bone's translation moved by
    offsets[j] ([dx, dy] per key, lead_in_offsets) so the root travels into its frame-0 place at the starting velocity.
    The actor stays still, so the dynamics read the same channel (root-bone motion inside a still component) before
    frame 0 as after it. A duplicate of the clip keeps its skeleton and root motion settings; an existing lead-in is
    rewritten in place, not deleted (a delete in the same call as a load can silently keep the file). Float curves
    hold their frame-0 value, notifies and sync markers are removed. Saves, reads back."""
    lib, anl, ape = unreal.EditorAssetLibrary, unreal.AnimationLibrary, unreal.AnimPoseExtensions
    anim = unreal.load_asset(animation)
    if anim is None:
        return {'error': 'animation %s does not load' % animation}
    if [str(b) for b in anl.find_bone_path_to_root(anim, root)] != [root]:
        return {'error': '%s is not the root bone of %s' % (root, animation)}
    if not lib.does_asset_exist(path) and not lib.duplicate_asset(animation, path):
        return {'error': 'duplicate_asset failed: %s -> %s' % (animation, path)}
    lead = unreal.load_asset(path)
    options, local = unreal.AnimPoseEvaluationOptions(), unreal.AnimPoseSpaces.LOCAL
    pose = ape.get_anim_pose_at_frame(anim, 0, options)
    tracks = [str(t) for t in anl.get_animation_track_names(anim)]
    if root not in tracks:
        return {'error': '%s has no %s track to carry the travel' % (animation, root)}
    first = {b: ape.get_bone_pose(pose, b, local) for b in tracks}
    dt = anl.get_time_at_frame(anim, 1)
    ctrl = lead.controller
    ctrl.open_bracket(unreal.Text('MT review lead-in'), False)
    try:
        # a lead-in kept from an earlier bake takes the clip's current rate: the keys are planned on it
        ctrl.set_frame_rate(unreal.FrameRate(int(round(1.0 / dt)), 1), False)
        ctrl.set_number_of_frames(unreal.FrameNumber(len(offsets) - 1), False)
        ctrl.remove_all_bone_tracks(False)
        for b in tracks:
            x = first[b]
            t = ([unreal.Vector(x.translation.x + dx, x.translation.y + dy, x.translation.z) for dx, dy in offsets]
                 if b == root else [x.translation] * len(offsets))
            if not ctrl.add_bone_curve(unreal.Name(b), False) or not ctrl.set_bone_track_keys(
                    unreal.Name(b), t, [x.rotation] * len(offsets), [x.scale3d] * len(offsets), False):
                return {'error': 'the lead-in track %s was refused' % b}
    finally:
        ctrl.close_bracket(False)
    float_curves = unreal.RawCurveTrackTypes.RCT_FLOAT
    held = {str(c): anl.get_float_value_at_time(anim, c, 0.0) for c in anl.get_animation_curve_names(anim, float_curves)}
    anl.remove_all_curve_data(lead)
    for c, v in held.items():
        anl.add_curve(lead, c, float_curves, False)
        anl.add_float_curve_key(lead, c, 0.0, v)
    anl.remove_all_animation_notify_tracks(lead)
    anl.remove_all_animation_sync_markers(lead)
    anl.set_rate_scale(lead, 1.0)       # Sequencer multiplies the section's rate by it; the keys assume 1
    if not lib.save_asset(path, only_if_is_dirty=False):
        return {'error': 'save failed for %s' % path}
    # read back: the rate and length, the root on the first and last keys where planned, every other track the
    # clip's frame 0 (AnimPose reads raw keys and ignores a root lock: the take, played the same way, travels)
    n = anl.get_num_frames(lead)
    if n != len(offsets) - 1 or abs(anl.get_time_at_frame(lead, 1) - dt) > 1e-6:
        return {'path': path, 'frames': n, 'readback_cm': None, 'error': 'the lead-in has %s frames of %s s, planned '
                '%d of %s s' % (n, anl.get_time_at_frame(lead, 1), len(offsets) - 1, dt)}
    worst = 0.0
    for j in (0, n):
        got = ape.get_anim_pose_at_frame(lead, j, options)
        for b in tracks:
            p, want = ape.get_bone_pose(got, b, local).translation, first[b].translation
            dx, dy = offsets[j] if b == root else (0.0, 0.0)
            worst = max(worst, math.dist((p.x, p.y, p.z), (want.x + dx, want.y + dy, want.z)))
    return {'path': path, 'frames': n, 'readback_cm': worst}


def _keep_state(section, unreal):
    """The section leaves the body as it is when it ends. Restore State (the default) unbinds Sequencer's anim instance
    at a section's end (MovieSceneSkeletalAnimationSystem.cpp RestorePreAnimatedValue), which re-initialises the
    component's animation and with it the post-process ABP: a new instance at the ABP's defaults (DynamicsAlpha 0, the
    rig inert) and a restarted simulation. That was the review's restart on its last sample, and it would end the
    pre-roll's simulation at frame 0."""
    opts = section.get_editor_property('eval_options')
    opts.set_editor_property('completion_mode', unreal.MovieSceneCompletionMode.KEEP_STATE)
    section.set_editor_property('eval_options', opts)


def _spawn_range(binding, unreal, start, end):
    """A spawnable exists from the pre-roll on: its spawn track's sections cover start..end."""
    for t in binding.get_tracks():
        if isinstance(t, unreal.MovieSceneSpawnTrack):
            for s in t.get_sections():
                s.set_range(start, end)


def editor_author(unreal, path, clips, frames, fps, camera, preroll=0):
    """clips: [{mesh, animation, x, y, lead_in (optional: {path, root, offsets}, see lead_in_offsets)}] (one location
    each) left to right; camera {x, y: [per frame], z, distance}. preroll: frames before 0 the render evaluates but
    does not output (MRQ's camera-cut warm-up, mrq_render quality 'warmup_from_cut'): a body with a lead_in plays it
    (its first pose, the root bone travelling at the starting velocity) with its actor at (x, y) throughout, so every
    simulation reaches frame 0 already moving with the body, through the same root-bone channel the take moves it by;
    a body without one (a standing start) holds its first pose. Creates (or replaces) the sequence and reads it back."""
    lib = unreal.EditorAssetLibrary
    if lib.does_asset_exist(path):
        lib.delete_asset(path)
    pkg, name = path.rsplit('/', 1)
    seq = unreal.AssetToolsHelpers.get_asset_tools().create_asset(name, pkg, unreal.LevelSequence,
                                                                 unreal.LevelSequenceFactoryNew())
    if seq is None:
        return {'error': 'create_asset failed for %s' % path}
    seq.set_display_rate(unreal.FrameRate(int(fps), 1))
    seq.set_playback_start(0)
    # one frame past the last rendered one (the render's custom range, 0..frames, ends exclusive): the player must not
    # reach the sequence's end inside the render, where the dynamics rig was seen restarting on the last sample
    seq.set_playback_end(int(frames) + 1)
    start = -int(preroll)
    leads = []
    for c in clips:
        lead = c.get('lead_in') if preroll else None
        if lead:
            got = editor_lead_in(unreal, c['animation'], lead['path'], lead['root'], lead['offsets'])
            if got.get('error'):
                return got
            if got['frames'] != len(lead['offsets']) - 1 or got['readback_cm'] > LEAD_IN_READBACK_CM:
                return {'error': 'lead-in %s did not verify: %s' % (lead['path'], got)}
            leads.append(got)
        anim = unreal.load_asset(c['animation'])
        b = seq.add_spawnable_from_class(unreal.SkeletalMeshActor)
        b.get_object_template().skeletal_mesh_component.set_skeletal_mesh_asset(unreal.load_asset(c['mesh']))
        _spawn_range(b, unreal, start, int(frames) + 1)
        track = b.add_track(unreal.MovieSceneSkeletalAnimationTrack)
        sec = track.add_section()
        sec.set_range(0, int(frames))
        params = sec.get_editor_property('params')
        params.set_editor_property('animation', anim)
        sec.set_editor_property('params', params)
        _keep_state(sec, unreal)
        if preroll:
            # the lead-in at its own rate, its start on the pre-roll's first frame, so it ends where frame 0 begins;
            # a standing start holds the clip's first pose (play rate ~0)
            hold = track.add_section()
            hold.set_range(start, 0)
            hp = hold.get_editor_property('params')
            hp.set_editor_property('animation', unreal.load_asset(lead['path']) if lead else anim)
            if not lead:
                rate = hp.get_editor_property('play_rate')          # a MovieSceneTimeWarpVariant since 5.5
                rate.set_fixed_play_rate(HOLD_PLAY_RATE)
                hp.set_editor_property('play_rate', rate)
            hold.set_editor_property('params', hp)
            _keep_state(hold, unreal)
        # the actor stands still from the pre-roll's first frame on: the travel is the root bone's, before 0 and after
        _keys(b, unreal, int(frames), {'Location.X': c['x'], 'Location.Y': c['y']}, start)
    cam = seq.add_spawnable_from_class(unreal.CineCameraActor)
    _spawn_range(cam, unreal, start, int(frames) + 1)
    _keys(cam, unreal, int(frames), {'Location.X': camera['x'], 'Location.Y': camera['y'], 'Location.Z': camera['z'],
                                    'Rotation.Z': 0.0}, start)
    cut = seq.add_track(unreal.MovieSceneCameraCutTrack)
    csec = cut.add_section()
    csec.set_range(start, int(frames))        # a cut that starts before 0 is MRQ's real warm-up range
    bid = unreal.MovieSceneObjectBindingID()
    bid.set_editor_property('guid', cam.get_id())
    csec.set_editor_property('camera_binding_id', bid)
    if not lib.save_asset(path, only_if_is_dirty=False):
        return {'error': 'save failed for %s' % path}
    seq = unreal.load_asset(path)
    got = []
    lead_paths = {g['path'] for g in leads}
    for b in seq.get_bindings():
        for t in b.get_tracks():
            if isinstance(t, unreal.MovieSceneSkeletalAnimationTrack):
                # the clip each track plays, whichever order the track keeps its sections in (it may sort them by
                # time, which puts the lead-in first); a standing start's hold plays the clip itself
                played = {s.get_editor_property('params').get_editor_property('animation').get_path_name()
                          for s in t.get_sections()}
                got.extend(sorted(p for p in played if p.split('.')[0] not in lead_paths))
    return {'sequence': path, 'animations': got, 'frames': seq.get_playback_end(), 'lead_ins': leads}


if 'MOCAP_REVIEW_ACTION' in globals():
    import unreal                                # noqa: E402  (editor only)
    _g = globals()
    MT_RESULT = editor_author(unreal, _g['SEQ'], _g['CLIPS'], _g['FRAMES'], _g['FPS'], _g['CAMERA'],
                              _g.get('PREROLL', 0))


# --- host side ---------------------------------------------------------------------------------------------------

GAP_CM = 15.0              # between neighbours' measured widths: a lineup, little spacing (review 2026-11-18)
HFOV_DEG = 37.5            # the default CineCamera's horizontal field of view (35 mm lens, 23.76 mm filmback)
TOP_FRAC = 0.05            # the highest point sits this fraction of the frame height below the top edge (plus PAD_CM)
BOTTOM_FRAC = 0.09         # the floor under the feet sits this fraction of the frame height above the bottom edge
SIDE_FRAC = 0.04           # the row keeps this fraction of the frame width clear at each side
PAD_CM = 10.0              # a bone is a point: a weapon or a hand reaches this far past it
NEAR_CM = 150.0            # the nearest point stays at least this far in front of the lens
STATIC_RATIO = 1.15        # the camera stands still unless that costs more than this factor in distance (see review_camera)
FLOOR_TOP_CM = 10.0       # a static mesh whose top is above this is a prop, not the floor the bodies stand on
BONE_NAMES = ("[str(n) for n in unreal.AnimPoseExtensions.get_bone_names(unreal.AnimPoseExtensions."
              "get_reference_pose(unreal.load_asset(%r).get_editor_property('skeleton')))]")


def reach_spans(frames_points, root_y):
    """A body's reach along Y over the take, for slots(): {'lo': [...], 'hi': [...]}, per frame the lowest and highest
    Y of `frames_points[k]` (every bone and each held prop's extreme points at frame k) minus `root_y` (the root's Y
    at the middle frame, the origin the body is placed by). A body's weapon reaches far past its bones, and its
    mesh bounds know nothing of what it holds or how the take swings it."""
    return {'lo': [min(p[1] for p in f) - root_y for f in frames_points],
            'hi': [max(p[1] for p in f) - root_y for f in frames_points]}


def slots(lengths, rel_paths, gap=GAP_CM, spans=None):
    """Centre of each body along Y (the travel axis), left to right, the row centred on 0. `lengths` are the bodies'
    extents along Y; `rel_paths[i][k]` is body i's root Y at frame k minus its root Y at the middle frame (what the
    body travels from where it is placed). Neighbours are spaced so the edge to edge gap is at least `gap` at EVERY
    frame: bodies that travel different distances drift along the screen, so the spacing absorbs the worst frame.
    `spans[i]` (reach_spans) is what body i actually covers along Y at each frame, its held props included; given,
    no body comes within `gap` of ANY body on its left at any frame, measured from those points. That can only widen
    a gap: a body whose reach stays inside its mesh bounds keeps the bounds' spacing."""
    pos = [0.0]
    for j in range(1, len(lengths)):
        worst = max(a - b for a, b in zip(rel_paths[j - 1], rel_paths[j]))    # the left body gaining on the right
        at = pos[-1] + (lengths[j - 1] + lengths[j]) / 2 + gap + worst
        for i in range(j if spans else 0):
            at = max(at, pos[i] + gap + max(h - l for h, l in zip(spans[i]['hi'], spans[j]['lo'])))
        pos.append(at)
    left, right = pos[0] - lengths[0] / 2, pos[-1] + lengths[-1] / 2
    return [p - (left + right) / 2 for p in pos], right - left


def fit_camera(frames_points, cam_y, hfov_deg=HFOV_DEG, aspect=16 / 9, top=TOP_FRAC, bottom=BOTTOM_FRAC,
               side=SIDE_FRAC, pad=PAD_CM, near=NEAR_CM):
    """The tightest side camera (at -X looking +X, level) tracking along Y at `cam_y[k]` that keeps every point of
    `frames_points[k]` (every bone of every body at frame k, as (x, y, z) in the world, padded by `pad`) inside the
    frame at every frame: at least `top` of the frame height below the top edge, the floor (z = 0) at least `bottom`
    above the bottom edge, `side` of the width clear at each side. Nothing is cropped, and the bodies fill the
    frame. A point's frame at its own depth is tan(fov/2) times (its X minus the camera's X), so the vertical limits
    are linear in the distance d and the camera height zc and solve in closed form.
    Returns {'x': camera X, 'z': camera height, 'distance': from the X=0 plane}."""
    import math
    tan_h = math.tan(math.radians(hfov_deg) / 2)
    tan_v = tan_h / aspect
    a, b, c = tan_v * (1 - 2 * top), tan_v * (1 - 2 * bottom), tan_h * (1 - 2 * side)
    pts = [(x, y, z, cy) for frame, cy in zip(frames_points, cam_y) for x, y, z in frame]
    up = max(z + pad - a * x for x, _, z, _ in pts)                      # zc + a*(x + d) >= z + pad
    down = max(-min(z, 0.0) - b * x for x, _, z, _ in pts)               # zc - b*(x + d) <= the floor (or lower)
    d = max(max(-x for x, _, _, _ in pts) + near, (up + down) / (a + b))
    for x, y, _, cy in pts:
        d = max(d, (abs(y - cy) + pad) / c - x)
    zc = ((up - a * d) + (b * d - down)) / 2                             # midway between the two limits
    return {'x': -d, 'z': zc, 'distance': d}


def is_backdrop_prop(origin_z, extent_z, floor_top=FLOOR_TOP_CM):
    """A static mesh actor (bounds centre z, half height) that is level furniture standing above the floor: it would
    show behind the row. The floor and anything flush with it stay."""
    return origin_z + extent_z > floor_top


def aligned(slot_y, root_xy):
    """The actor's ONE location for the whole take: the body walks with its own travel, feet planted on the floor,
    placed so its root is on its slot (along Y) and on the shared depth line (X = 0) at the take's middle frame
    (bodies of different scale travel different distances; aligning the middle halves the spread). A per-frame
    offset that cancelled the root's travel made the feet zigzag and slide: the root follows the pelvis's
    side-to-side sway, so cancelling it moved the planted feet across the floor (round 2, 2026-11-18). Never key
    an actor per frame here."""
    mx, my = root_xy[len(root_xy) // 2]
    return -mx, slot_y - my


def review_frames(length_s, fps):
    """How many sequence frames the review has: every frame k/fps that lies INSIDE the clip (k/fps < length). The
    walk is 2.625 s: 79 frames end at 2.600 s, but round(2.625 * 30) + 1 = 80 put the last frame at 2.633 s, past the
    clip's end, where the animation section restarts the clip: both bodies snapped back to their first pose and
    start position on the last frame while the camera stayed where the walk ended (round 3, #70)."""
    import math
    return max(1, int(math.ceil(length_s * fps - 1e-6)))


def sample_index(k, anim_fps, fps, n_anim):
    """The bake's frame for review frame k: the nearest one, never past the last frame (indices 0 .. n_anim - 1)."""
    return max(0, min(n_anim - 1, int(round(k * anim_fps / fps))))


def tracking(ys_by_body):
    """The camera's Y per frame when it travels: the least-squares LINE through the group's mean root Y over the
    take. A line has constant velocity and no acceleration, and it carries none of the bodies' own sway (a per-frame
    mean made the camera sway with the dancers: round 3 'erratic tracking')."""
    mean = [sum(ys) / len(ys) for ys in zip(*ys_by_body)]
    n = len(mean)
    mk, my = (n - 1) / 2.0, sum(mean) / n
    var = sum((k - mk) ** 2 for k in range(n))
    slope = sum((k - mk) * (y - my) for k, y in enumerate(mean)) / var if var else 0.0
    return [my + slope * (k - mk) for k in range(n)]


def review_camera(frames_points, ys_by_body, ratio=STATIC_RATIO, **fit):
    """The review camera: the smoothest path that frames everything, and ONE rule for every clip. The camera is
    fitted twice, travelling along tracking()'s line and standing still at the mean; it stands still unless that
    would force it back more than `ratio` times as far as travelling does (so the bodies on screen would be more
    than 1/ratio smaller). A clip whose bodies stay in place (a dance: only sway) fits static at the same distance,
    so it stays still; a walker's travel does not fit in a static frame without shrinking the bodies, so it travels
    at constant velocity. Returns fit_camera's dict plus 'y' (the camera's Y per frame), 'travel_cm' (what the
    camera moves from first frame to last) and 'mode'."""
    line = tracking(ys_by_body)
    flat = [sum(line) / len(line)] * len(line)
    moving, still = fit_camera(frames_points, line, **fit), fit_camera(frames_points, flat, **fit)
    static = still['distance'] <= ratio * moving['distance']
    cam = dict(still if static else moving)
    cam['y'] = flat if static else line
    cam['travel_cm'] = cam['y'][-1] - cam['y'][0]
    cam['mode'] = 'static' if static else 'travel'
    return cam


def separation(world_xy_by_body):
    """What the take leaves between the bodies, in cm. 'depth_cm': the most any two roots differ in X (depth, for
    the side camera) at one frame. 'along_cm': how far the spacing between any two roots changes over the take
    (the real drift: root motion scales with each body's pelvis height; it is screen-horizontal and absorbed by the
    slot spacing)."""
    depth, along = 0.0, 0.0
    for i, a in enumerate(world_xy_by_body):
        for b in world_xy_by_body[i + 1:]:
            depth = max(depth, max(abs(p[0] - q[0]) for p, q in zip(a, b)))
            gaps = [p[1] - q[1] for p, q in zip(a, b)]
            along = max(along, max(gaps) - min(gaps))
    return {'depth_cm': depth, 'along_cm': along}


def frame_points(sample, bones, props=()):
    """One sampled frame's points to frame: every bone, and each held weapon's capsule tips (#65; a bone is only its
    grip, and an axe head reaches far past it). sample: the 'sample' action's {bone: {'t', 'q'}}; props:
    mocap_retarget.swing_props."""
    import mocap_retarget as mr
    return [sample[b]['t'] for b in bones] + mr.prop_end_points(sample, props)


# The pre-roll (#70, round 8). A take starts mid-motion: the walk's pelvis moves at 185 cm/s on its first frame. MRQ's
# warm-up held that first frame still, so every simulation started at rest and met the full walking speed in one
# frame: Aurora's hair flung 17-31 deg further back than the bake over frames 2-7 and Grux's strips and the dress took
# the same jolt. The world steps themselves are right (1/30 s per output frame, the clock advancing 1/30 s, the rig
# ticking once per frame, no teleport flags; component still, the travel carried by the root bone). So the render
# evaluates PREROLL_S before frame 0 without output, and the simulations arrive at frame 0 in the motion the take
# starts with. 1.5 s settles the slowest part (Grux's strips: a 0.8 Hz spring).
#
# The pre-roll moves the body through the SAME channel as the take (#88). It first moved the actor while the pose was
# held, and the take moves the root bone inside a still actor. The world motion matched, but the dynamics rig reads
# its air from the component (dynamics_rig AirPos: the component origin in the world) and simulates in component
# space, so at frame 0 the component's 185 cm/s stopped in one frame: a one-frame frame change the rig integrates as an
# acceleration pseudo-force over its substeps, short of the exact one by about a centimetre at Aurora's hair tips; the
# speed-scaled gusts went from walking speed to none at the same instant. Now the actor never moves: the pre-roll plays
# a lead-in (editor_lead_in), the clip's first pose with its root bone travelling at the starting velocity into its
# frame-0 place, so before and after frame 0 the travel is root-bone motion in a still component.
PREROLL_S = 1.5
PREROLL_FIT_S = 0.25         # the starting velocity: a straight-line fit to the pelvis over the clip's first 0.25 s
STANDING_CM_S = 20.0         # slower than this at the start is a standing start: the pre-roll holds still


def preroll_velocity(times, xy, standing=STANDING_CM_S):
    """[vx, vy] cm/s: the least-squares slope of the pelvis's (x, y) against time over the clip's first frames, on
    the animation's own time base (times: seconds, xy: positions), so it does not depend on the review's frame rate
    and one noisy step does not become the pre-roll's speed (a single 0.5 cm step was 22.5 cm of travel over 1.5 s).
    [0, 0] for a start slower than `standing`, or with fewer than two samples."""
    n = len(times)
    if n < 2:
        return [0.0, 0.0]
    mt = sum(times) / n
    var = sum((t - mt) ** 2 for t in times)
    if var <= 0.0:
        return [0.0, 0.0]
    v = [sum((t - mt) * p[i] for t, p in zip(times, xy)) / var for i in (0, 1)]
    return v if math.hypot(*v) >= standing else [0.0, 0.0]


def lead_in_offsets(velocity, preroll_frames, fps, anim_fps):
    """[[dx, dy] per key] of the lead-in's root translation from the clip's frame-0 root, on the clip's own frame rate
    (anim_fps): key j at j / anim_fps is velocity x (j / anim_fps - lead), lead = preroll_frames / fps, the time from
    the pre-roll's first frame to frame 0. The lead-in section starts on the pre-roll's first frame at play rate 1, so
    review frame f < 0 plays it at (f + preroll_frames) / fps and the root reaches its frame-0 place exactly when the
    take starts. Its length is rounded UP to whole clip frames (a last key past `lead` is never played). [] for no
    pre-roll or a standing start (velocity [0, 0]): that body holds its first pose instead."""
    if preroll_frames <= 0 or not any(velocity):
        return []
    lead = preroll_frames / float(fps)
    n = max(1, int(math.ceil(lead * anim_fps - 1e-6)))
    return [[velocity[0] * (j / float(anim_fps) - lead), velocity[1] * (j / float(anim_fps) - lead)]
            for j in range(n + 1)]


RIG_RESET_CM = 225.2     # dynamics_rig SOLVER_SETTINGS 'Settings.PositionThresholdForReset' for a hero with no override


def lead_in_reach_cm(root0, offsets):
    """How far from the component origin the root is when the lead-in starts (its farthest point: the travel is a
    straight line into the frame-0 place). The rig resets its whole simulation when a particle is farther than its
    position threshold, and before frame 0 nothing records that, so the host compares this with the threshold."""
    return math.hypot(root0[0] + offsets[0][0], root0[1] + offsets[0][1]) if offsets else math.hypot(*root0[:2])


def lead_in_reset_warnings(rows, clips):
    """A line per body whose lead-in starts its root past the rig's reset distance (rows: 'short', 'reset_cm' (the
    hero's override, or None for the rig default); clips: lineup's, with 'reach_cm'). Such a body's simulation is
    the bake, not running, for the start of the pre-roll, so it arrives at frame 0 less settled."""
    out = []
    for r, c in zip(rows, clips):
        limit = r.get('reset_cm') or RIG_RESET_CM
        if c.get('lead_in') and c['reach_cm'] > limit:
            out.append('%s: the lead-in starts the root %.0f cm from the component origin, past the rig\'s %.0f cm '
                       'position reset: the pre-roll simulation resets until it is closer (give the hero a '
                       'PositionThresholdForReset override: solver_settings in HeroProfiles/dynamics/<hero>.json)' % (r['short'], c['reach_cm'], limit))
    return out


def lead_in_path(animation):
    """The lead-in asset beside its clip: /Game/.../X_Anim -> /Game/.../X_Anim_LeadIn."""
    return animation.split('.')[0] + '_LeadIn'


def review_sequence(rev, clip):
    """The review's level sequence in the revision folder `rev`."""
    return '%s/Seq_Review_%s' % (rev, clip)


def _lerp_keys(keys, anim_fps, t):
    """`keys` ([[x, y] per clip frame]) at time t, linear between frames (how a raw track is sampled between keys)."""
    if len(keys) == 1:
        return list(keys[0])
    x = max(0.0, min(len(keys) - 1.0, t * anim_fps))
    j = min(len(keys) - 2, int(x))
    a = x - j
    return [keys[j][i] + (keys[j + 1][i] - keys[j][i]) * a for i in (0, 1)]


def review_root_path(actor_xy, take_root, offsets, preroll_frames, fps, anim_fps, frames):
    """Where a body is per review frame f in -preroll_frames .. frames - 1, as the sequence plays it: {'f': [frames],
    'component': [[x, y]], 'root': [[x, y]] (the root bone in the world)}. The actor (and with it the component) is
    at actor_xy throughout. take_root: [[x, y] per clip frame], the clip's root in component space; before frame 0
    the root is the lead-in's (take_root[0] + offsets at (f + preroll_frames) / fps), or take_root[0] held for a
    standing start; from 0 on, the take's at f / fps."""
    out = {'f': [], 'component': [], 'root': []}
    for f in range(-preroll_frames, frames):
        if f < 0:
            d = _lerp_keys(offsets, anim_fps, (f + preroll_frames) / float(fps)) if offsets else [0.0, 0.0]
            local = [take_root[0][0] + d[0], take_root[0][1] + d[1]]
        else:
            local = _lerp_keys(take_root, anim_fps, f / float(fps))
        out['f'].append(f)
        out['component'].append(list(actor_xy))
        out['root'].append([actor_xy[0] + local[0], actor_xy[1] + local[1]])
    return out


def frame_velocities(xy, fps):
    """[[vx, vy] cm/s] between consecutive review frames of a path: entry i is from frame i to i + 1."""
    return [[(b[0] - a[0]) * fps, (b[1] - a[1]) * fps] for a, b in zip(xy, xy[1:])]


def lineup(rows, frames, fps, ops, retarget, preroll=0):
    samples = []
    for r in rows:
        anim_fps = 1.0 / float(ops.py("unreal.AnimationLibrary.get_time_at_frame(unreal.load_asset(%r), 1)"
                                      % r['animation']))
        n_anim = int(ops.py("unreal.AnimationLibrary.get_num_frames(unreal.load_asset(%r))" % r['animation']))
        idx = [sample_index(k, anim_fps, fps, n_anim) for k in range(frames)]
        bones = sorted(set(ops.py(BONE_NAMES % r['mesh'])) | {r['root']})     # every bone: weapons, hands, head
        fit = list(range(min(n_anim, int(round(PREROLL_FIT_S * anim_fps)) + 1)))    # the clip's own first frames
        got = ops.run_file(retarget, MOCAP_RETARGET_ACTION='sample', SEQUENCE=r['animation'], BONES=bones,
                           FRAMES=sorted(set(idx) | set(fit)))
        if got.get('error'):
            raise SystemExit('lineup: %s' % got['error'])
        pts = [frame_points(got['samples'][str(i)], bones, r.get('props', ())) for i in idx]
        body = (r['profile'].get('roles') or {}).get('pelvis') or r['root']     # what the hanging parts ride
        samples.append({'xy': [got['samples'][str(i)][r['root']]['t'][:2] for i in idx], 'pts': pts,
                        'v0': preroll_velocity([i / anim_fps for i in fit],
                                               [got['samples'][str(i)][body]['t'][:2] for i in fit]),
                        'anim_fps': anim_fps,
                        'length': 2.0 * float(ops.py("unreal.load_asset(%r).get_bounds().box_extent.y" % r['mesh']))})
    mid = frames // 2
    rel = [[y - s['xy'][mid][1] for _, y in s['xy']] for s in samples]
    spans = [reach_spans(s['pts'], s['xy'][mid][1]) for s in samples]    # the same points the camera frames
    ys, row = slots([s['length'] for s in samples], rel, spans=spans)
    clips, world_xy, world_pts = [], [], [[] for _ in range(frames)]
    for r, s, y in zip(rows, samples, ys):
        ox, oy = aligned(y, s['xy'])
        offsets = lead_in_offsets(s['v0'], preroll, fps, s['anim_fps'])
        clips.append({'mesh': r['mesh'], 'animation': r['animation'], 'x': ox, 'y': oy, 'v0': s['v0'],
                      'reach_cm': lead_in_reach_cm(s['xy'][0], offsets),
                      'lead_in': {'path': lead_in_path(r['animation']), 'root': r['root'], 'offsets': offsets}
                      if offsets else None})
        world_xy.append([(x + ox, yy + oy) for x, yy in s['xy']])
        for k, frame in enumerate(s['pts']):
            world_pts[k].extend((p[0] + ox, p[1] + oy, p[2]) for p in frame)
    cam = review_camera(world_pts, [[p[1] for p in xy] for xy in world_xy])
    return {'clips': clips, 'camera': cam, 'row_cm': row, 'separation': separation(world_xy)}


CLEARANCE_TOL_CM = 1.0     # a frame counts as penetrating when a chain bone sits this far inside a collider


def last_per_frame(samples):
    """The driver's samples ({'k': output frame, 'tm': {bone: [x, y, z, qx, qy, qz, qw]}, 'pen': ...}) with one per
    output frame, the last taken, in frame order (the driver samples every tick, and a frame can span several)."""
    by = {}
    for s in samples:
        by[s['k']] = s
    return [by[k] for k in sorted(by)]


RESET_MAX_FRACTION = 0.05      # more rig-restart frames than this share of a take and the review is not valid


def rig_restart_frames(samples):
    """The output frames whose kept sample comes from a re-initialised dynamics rig, not a running simulation: its
    MT_DynRigTick witness is not greater than the previous kept sample's (the counter restarts at 2 or 3 where it
    climbed 78, 79), or MT_DynTeleport reads 1.0 or more. Only a drop counts, not "anything but previous + 1": the
    real takes climb by exactly 1 per kept frame, but a frame may span several ticks, so a skip is not a restart.
    The first sample has no earlier one to have restarted (its tick starts at 2, the warm-up), so it is never
    flagged; a sample with no witness (no dynamics armed, or the curve not found: -1) is never flagged."""
    out, prev = [], None
    for s in last_per_frame(samples):
        c = s.get('curves') or {}
        tick = c.get('MT_DynRigTick')
        tick = tick if tick is not None and tick >= 0 else None
        if prev is not None and ((tick is not None and tick <= prev) or (c.get('MT_DynTeleport') or 0.0) >= 1.0):
            out.append(s['k'])
        prev = tick if tick is not None else prev
    return out


def simulated(samples):
    """(the kept samples that are a running simulation, {'count', 'frames'} of the restart frames left out)."""
    skipped = rig_restart_frames(samples)
    return ([s for s in last_per_frame(samples) if s['k'] not in skipped],
            {'count': len(skipped), 'frames': skipped})


def reset_verdict(skipped, frames):
    """(ok, detail): a review with more than RESET_MAX_FRACTION of its frames left out as rig restarts is invalid,
    not a quiet pass over what is left (the verdict shape of dyn_contact.verdict)."""
    n = skipped['count']
    detail = '%d of %d frames left out as dynamics-rig restarts (%s)' % (n, frames, skipped['frames'])
    return n <= RESET_MAX_FRACTION * frames, detail


def _parent_on_path(bone, path):
    """The parent of `bone` on AnimationLibrary.find_bone_path_to_root's path (either end may be the bone), or None."""
    if len(path) >= 2 and path[0] == bone:
        return path[1]
    if len(path) >= 2 and path[-1] == bone:
        return path[-2]
    return None


def built_hub(profile, parents, build, hero, abp):
    """What a body's built dynamics rig holds still and swings its rigid-hub parts from (dyn_behaviours.hub_attachments),
    after checking the rig in the editor is the one the sources and profile describe: raises SystemExit when its build
    manifest (dynamics_graph.write_manifest) is stale, an experiment, or spawned its chains from other bones than the
    shared rule says (the review would score a rig with exclusions it does not have)."""
    import dyn_behaviours
    import dyn_gate
    problems = dyn_gate.build_problems(build, hero, abp, profile)
    hub = dyn_behaviours.hub_attachments(profile, parents)
    if not problems and build['spawn_roots'] != hub['spawn_roots']:
        problems.append('spawned from %s, the rule gives %s' % (build['spawn_roots'], hub['spawn_roots']))
    if problems:
        raise SystemExit('%s: the dynamics rig in the editor is not the one to review (%s): rebuild it with '
                         'python Scripts/dynamics_graph.py --hero %s' % (hero, '; '.join(problems), hero))
    return hub


def clearance_report(samples, profile, fps, tol=CLEARANCE_TOL_CM, kinematic=()):
    """Each of the body's dynamics chains against the colliders it should respect over the rendered frames: the
    dynamics gate's own measure (dyn_analyze.collider_clearance, as mocap_retarget.strap_clearance does for the rigid
    bake), fed with the component-space transforms the render driver recorded. Per chain root: min_clearance_cm
    (< 0 is inside), frames_under_tol, worst_bone / worst_collider / worst_frame, closest_body_cm, and the checks run
    and skipped (a bone or collider the record lacks is skipped, never counted as clear), and frames_skipped_reset
    (the rig-restart frames left out, rig_restart_frames). kinematic: a rigid hub's attachments (hub_attachments),
    which ride the animation and are not scored as the simulation's."""
    import dyn_analyze
    kept, skipped = simulated(samples)
    chain = {b for c in profile.get('chains', []) for b in c['bones']}
    p = [{'tm': s['tm'], 'chain': {b: s['tm'][b][:3] for b in chain if b in s['tm']}} for s in kept]
    out = dyn_analyze.collider_clearance(p, [{'t': s['k'] / float(fps)} for s in kept], profile, tol, kinematic)
    for r in out.values():
        r['frames_skipped_reset'] = skipped
        for x in (r, r.get('hands') or {}):
            if x.get('worst_t') is not None:
                x['worst_frame'] = int(round(x['worst_t'] * fps))
    return out


def opposite_limb_report(samples, off, profile):
    """Each short flap carried by a limb against the OPPOSITE limb's body shapes, which it does not collide with
    (collider_autofit.opposite_limb_owners): observed only, never simulated, so a flap that clips the other leg is seen
    rather than thrown out of it. Per flap root: the shapes, and over the rendered frames (rig restarts left out) its
    tip (each tail's end, else the bone) against them: min_clearance_cm (surface distance less the particle radius; < 0
    is inside), max_depth_cm, frames_inside, longest_inside_frames (consecutive rendered frames), worst_frame /
    worst_shape; and its flip, the angle between bone -> tip with the dynamics on and in the bake-only run at the same
    frame: max_flip_deg / max_flip_frame over all frames and max_flip_inside_deg over the frames inside (None without
    a bake-only run). A part with no opposite limb is not listed; a check whose bone or shape owner the record lacks
    is counted in checks_skipped, never as clear."""
    import math
    import collider_autofit as af
    col = profile.get('colliders') or {}
    shapes = [s for s in col.get('body_shapes') or [] if 'local' in s]
    parts = {p['root']: p for p in (profile.get('secondary') or {}).get('parts', [])}
    roles = profile.get('roles') or {}
    kept, _skipped = simulated(samples)
    off_by = {s['k']: s for s in off or []}
    out = {}
    for root, spec in sorted((col.get('chains') or {}).items()):
        part = parts.get(root)
        if not part:
            continue
        owners = af.opposite_limb_owners(part, roles)
        mine = [s for s in shapes if s['owner'] in owners]
        if not mine:
            continue
        radius = spec['particle_radius_cm']
        tails = spec.get('tails') or []

        def tips(x):
            tm = x.get('tm') or {}
            if tails:
                return [af.add(tm[t['bone']][:3], af.qrot(tm[t['bone']][3:], t['local'])) if t['bone'] in tm else None
                        for t in tails]
            return [tm[part['bones'][-1]][:3] if part['bones'][-1] in tm else None]

        worst, inside, run, longest, skipped = (None, None, None), [], 0, 0, 0      # run: the current inside stretch
        flip, flip_in = (None, None), None
        for x in kept:
            tm = x.get('tm') or {}
            k = x['k']
            here = None
            for pt in tips(x):
                for s in mine:
                    if pt is None or s['owner'] not in tm:
                        skipped += 1
                        continue
                    c = af.posed_distance(pt, s, tm[s['owner']]) - radius
                    here = c if here is None or c < here else here
                    if worst[0] is None or c < worst[0]:
                        worst = (c, k, s['name'])
            is_in = here is not None and here < 0.0
            if is_in:
                run = run + 1 if inside and inside[-1] == k - 1 else 1
                inside.append(k)
                longest = max(longest, run)
            o = off_by.get(k)
            if o is not None and root in tm and root in (o.get('tm') or {}):
                for a_pt, b_pt in zip(tips(x), tips(o)):
                    if a_pt is None or b_pt is None:
                        continue
                    a, b = af.sub(a_pt, tm[root][:3]), af.sub(b_pt, o['tm'][root][:3])
                    if af.norm(a) < 1e-6 or af.norm(b) < 1e-6:
                        continue
                    ang = math.degrees(math.acos(max(-1.0, min(1.0, af.dot(a, b) / (af.norm(a) * af.norm(b))))))
                    if flip[0] is None or ang > flip[0]:
                        flip = (ang, k)
                    if is_in and (flip_in is None or ang > flip_in):
                        flip_in = ang
        out[root] = {'shapes': [s['name'] for s in mine], 'observed_only': True,
                     'min_clearance_cm': round(worst[0], 2) if worst[0] is not None else None,
                     'max_depth_cm': round(-worst[0], 2) if worst[0] is not None and worst[0] < 0 else 0.0,
                     'worst_frame': worst[1], 'worst_shape': worst[2],
                     'frames_inside': len(inside), 'inside_frames': inside, 'longest_inside_frames': longest,
                     'max_flip_deg': round(flip[0], 2) if flip[0] is not None else None, 'max_flip_frame': flip[1],
                     'max_flip_inside_deg': round(flip_in, 2) if flip_in is not None else None,
                     'checks_skipped': skipped}
    return out


def swing_report(on, off, profile, pivot=None):
    """How far each chain moves from where the bake alone holds it, ON samples against OFF samples at the same output
    frames. Per chain root: the angle (deg) between root -> leaf in the two (leaf: each tail's bone, else the last
    bone; the root is the leaf's `pivot` when it hangs from a rigid hub's attachment, hub_attachments) and the leaf's
    distance (cm) from its OFF position: mean and max over leaves and frames. A chain that does not move reads near 0.
    None for a chain with no matching frames. The ON frames from a restarted rig are left out (frames_skipped_reset,
    as in clearance_report)."""
    import math
    import collider_autofit as af
    on, skipped = simulated(on)
    off_by = {s['k']: s for s in off}
    col = (profile.get('colliders') or {}).get('chains') or {}
    out = {}
    pivot = pivot or {}
    # only what the rig simulates: a chain the collider build dropped (an accessory that does not hang free) is no part
    parts = {p['root'] for p in (profile.get('secondary') or {}).get('parts', [])} if 'secondary' in profile else None
    for c in profile.get('chains', []):
        root = c['root']
        if parts is not None and root not in parts:
            continue
        leaves = [t['bone'] for t in col.get(root, {}).get('tails', [])] or [c['bones'][-1]]
        tail_of = {t['bone']: t['local'] for t in col.get(root, {}).get('tails', []) if pivot.get(t['bone'])}
        angs, dists = [], []
        for s in on:
            o = off_by.get(s['k'])
            if o is None or root not in s['tm'] or root not in o['tm']:
                continue
            for leaf in leaves:
                if leaf not in s['tm'] or leaf not in o['tm']:
                    continue
                top = pivot.get(leaf, root)
                if top not in s['tm'] or top not in o['tm']:
                    top = root
                # a leaf that is itself an attachment (a pack on the belt) holds still: its tail's end is what swings
                pa, pb = s['tm'][leaf][:3], o['tm'][leaf][:3]
                if leaf == top and leaf in tail_of:
                    pa = af.add(pa, af.qrot(s['tm'][leaf][3:], tail_of[leaf]))
                    pb = af.add(pb, af.qrot(o['tm'][leaf][3:], tail_of[leaf]))
                dists.append(math.dist(pa, pb))
                if leaf != top or leaf in tail_of:
                    a, b = af.sub(pa, s['tm'][top][:3]), af.sub(pb, o['tm'][top][:3])
                    if af.norm(a) > 1e-6 and af.norm(b) > 1e-6:
                        cos = max(-1.0, min(1.0, af.dot(a, b) / (af.norm(a) * af.norm(b))))
                        angs.append(math.degrees(math.acos(cos)))
        out[root] = ({'mean_deg': round(sum(angs) / len(angs), 2) if angs else None,
                      'max_deg': round(max(angs), 2) if angs else None,
                      'mean_cm': round(sum(dists) / len(dists), 2), 'max_cm': round(max(dists), 2),
                      'frames': len({s['k'] for s in on if s['k'] in off_by}),
                      'frames_skipped_reset': skipped} if dists else None)
    return out


def cloth_report(samples):
    """The mesh cloth's penetration into the body over the rendered frames (dyn_contact.summary on the driver's
    per-frame MeasureClothPenetration readings): {'frames', 'warming', 'failed', 'all_pinned', 'max_cm',
    'over_tol_frames', 'worst', 'warmup' (the first measured frame on its own), 'sections' ({render section: {'asset',
    'tested', 'pinned', 'max_cm', 'over_tol_frames', 'worst'}}), 'frames_skipped_reset'}, or None when the body has no
    cloth measured. Rig-restart frames are left out."""
    import dyn_contact
    kept, skipped = simulated(samples)
    rows = [{'f': s['k'], 'penetration': {'0': s['pen']}} for s in kept if s.get('pen')]
    got = dyn_contact.summary(rows).get('0')
    return got and dict({k: v for k, v in got.items() if k != 'started'}, frames_skipped_reset=skipped,
                        legs=leg_depths([s['pen'] for s in kept if s.get('pen')]))


def leg_depths(pens):
    """{'l', 'r'}: {'max_cm', 'frames'} of the raw depth per leg, each frame's deepest vertex counted on the side of
    the bone it is inside (a body bone ending _l / _r); a frame's other leg is unseen when one leg holds the deepest,
    so 'frames' is the frames that leg held the deepest vertex past the tolerance. {} from a binary without worst_raw."""
    import dyn_contact
    out = {}
    for m in pens:
        w = m.get('worst_raw') or {}
        bone, depth = w.get('body_bone') or '', m.get('max_raw_cm')
        side = bone[-1] if bone[-2:] in ('_l', '_r') else None
        if side is None or depth is None:
            continue
        r = out.setdefault(side, {'max_cm': 0.0, 'frames': 0})
        r['max_cm'] = round(max(r['max_cm'], depth), 2)
        r['frames'] += 1 if depth > dyn_contact.TOL_CM else 0
    return out


FEASIBLE_BANDS_CM = (20.0, 40.0, 60.0, 80.0)     # rows of the garment by animated depth below the pelvis


def feasibility(samples, bodies, thickness_cm=1.0, pelvis='pelvis'):
    """Whether collision and max distance can both hold, per frame: a movable particle (scaled max distance at or
    above the kinematic threshold) whose max-distance sphere (centred on its animated position, radius its max
    distance) lies inside a collision body widened by the cloth thickness has no allowed place outside the body, so
    collision and max distance fight and one must lose. samples: the driver's, each with 'tm' and 'cloth_state'
    (ClothRuntimeState with particles); bodies: the cloth collision bodies (spec bodies, explicit tapered elements).
    {'frames', 'movable', 'infeasible': {'mean', 'max'} (fractions of the movable particles), 'worst_frame',
    'by_body': {bone: particle-frames}, 'bands': [{'below_cm': [lo, hi], 'particles', 'infeasible_frac'}]} per asset,
    or {} when no sample carries particles."""
    import math
    import cloth_rest
    import hit_reaction_core as core
    out = {}
    for s in samples:
        state = s.get('cloth_state') or {}
        shapes = [(b['bone'], sh) for b in bodies for sh in core.body_tapered(b, s['tm'])]
        top = (s['tm'].get(pelvis) or [0.0, 0.0, 0.0])[2]
        for a in state.get('assets') or []:
            xyz, md = a.get('xyz'), a.get('max_distance')
            if not xyz or not md:
                continue
            r = out.setdefault(a['name'], {'frames': 0, 'movable': 0, 'fracs': [], 'by_body': {},
                                            'band_n': [0] * (len(FEASIBLE_BANDS_CM) + 1),
                                            'band_bad': [0] * (len(FEASIBLE_BANDS_CM) + 1)})
            n = bad = 0
            for i, m in enumerate(md):
                if m < 0.1:
                    continue
                p = xyz[3 * i:3 * i + 3]
                n += 1
                band = sum(1 for lim in FEASIBLE_BANDS_CM if top - p[2] >= lim)
                r['band_n'][band] += 1
                best = max(((cloth_rest.depth(p, sh), bone) for bone, sh in shapes), default=(-math.inf, None))
                if best[0] + thickness_cm >= m:
                    bad += 1
                    r['band_bad'][band] += 1
                    r['by_body'][best[1]] = r['by_body'].get(best[1], 0) + 1
            r['frames'] += 1
            r['movable'] = n
            r['fracs'].append((bad / float(n) if n else 0.0, s['k']))
    rep = {}
    for name, r in out.items():
        fr = [f for f, _k in r['fracs']]
        lims = (0.0,) + FEASIBLE_BANDS_CM + (None,)
        rep[name] = {'frames': r['frames'], 'movable': r['movable'],
                     'infeasible': {'mean': round(sum(fr) / len(fr), 4) if fr else None,
                                    'max': round(max(fr), 4) if fr else None},
                     'worst_frame': max(r['fracs'])[1] if r['fracs'] else None, 'by_body': r['by_body'],
                     'bands': [{'below_cm': [lims[i], lims[i + 1]], 'particles': r['band_n'][i],
                                'infeasible_frac': round(r['band_bad'][i] / float(r['band_n'][i]), 4)
                                if r['band_n'][i] else None} for i in range(len(r['band_n']))]}
    return rep


def format_feasibility(name, rep):
    """One line per asset of feasibility, then one per band of rows."""
    lines = []
    for asset, r in sorted(rep.items()):
        lines.append('%s cloth %s: max-distance sphere wholly inside a leg body (collision and max distance cannot '
                     'both hold) for mean %.1f%% / max %.1f%% of %d movable particles (frame %s) over %d frames; by '
                     'body %s' % (name, asset, 100 * r['infeasible']['mean'], 100 * r['infeasible']['max'],
                                  r['movable'], r['worst_frame'], r['frames'], r['by_body']))
        for b in r['bands']:
            if b['particles']:
                lines.append('%s cloth %s rows %s-%s cm below the pelvis: %.1f%% of %d particle-frames infeasible' % (
                    name, asset, b['below_cm'][0], b['below_cm'][1] if b['below_cm'][1] is not None else 'end',
                    100 * b['infeasible_frac'], b['particles']))
    return lines


def _raw_text(raw, what):
    """The raw depth (dyn_contact._raw) as words: max, where, frames over tolerance; or that this binary gives none."""
    if not raw:
        return 'raw depth UNMEASURED (a binary that publishes no max_raw_cm)'
    w = raw.get('worst') or {}
    return 'max %.2f cm %s (frame %s, %s), %d frames over tolerance' % (
        raw['max_cm'], what, w.get('f'), w.get('body_bone') or 'vertex not recorded by this binary',
        raw['over_tol_frames'])


def _added_text(m):
    """The depth added over the skinned pose (the dynamics gate's measure) as words."""
    w = m.get('worst') or {}
    return 'added over the skinned pose (gate) max %.2f cm (frame %s, %s), %d frames over tolerance' % (
        m['max_cm'], w.get('f'), w.get('body_bone'), m['over_tol_frames'])


def format_report(name, clearance, cloth, swing=None):
    """The measurement as text lines for one body."""
    lines = []
    for root, r in sorted(clearance.items()):
        if 'not_applicable' in r:
            lines.append('%s %s: n/a (%s)' % (name, root, r['not_applicable']))
            continue
        lines.append('%s %s: min %s cm (%s at %s, frame %s), %d frames under -%.1f cm, closest body %s cm, '
                     'checks %d run / %d skipped' % (
                         name, root, r['min_clearance_cm'], r.get('worst_bone'), r.get('worst_collider'),
                         r.get('worst_frame'), r['frames_under_tol'], CLEARANCE_TOL_CM, r['closest_body_cm'],
                         r['checks_run'], r['checks_skipped']))
        h = r.get('hands')
        if h:
            lines.append('%s %s: hands (not gated) min %s cm (%s at %s, frame %s)' % (
                name, root, h['min_clearance_cm'], h.get('worst_bone'), h.get('worst_collider'), h.get('worst_frame')))
        if r.get('kinematic'):
            lines.append('%s %s: %d attachments ride the animation (a rigid hub), not scored: %s'
                         % (name, root, len(r['kinematic']), ', '.join(r['kinematic'])))
        s = (swing or {}).get(root)
        if s:
            lines.append('%s %s: swing vs the bake: mean %s deg / %s cm, max %s deg / %s cm' % (
                name, root, s['mean_deg'], s['mean_cm'], s['max_deg'], s['max_cm']))
    if cloth:
        # the headline is the RAW depth, the cloth inside the body as the viewer sees it; the depth added over the
        # skinned pose (what the dynamics gate measures) follows, labelled
        lines.append('%s mesh cloth: %s, %d failed, %d warming of %d; %s' % (
            name, _raw_text(cloth.get('raw'), 'into the body as seen'), cloth['failed'], cloth['warming'],
            cloth['frames'], _added_text(cloth)))
        legs = cloth.get('legs') or {}
        if legs:
            lines.append('%s mesh cloth per leg (as seen, the frame\'s deepest vertex): %s' % (name, ', '.join(
                '%s max %.2f cm, deepest past tolerance on %d frames' % (
                    {'l': 'left', 'r': 'right'}[s], legs[s]['max_cm'], legs[s]['frames']) for s in sorted(legs))))
        if cloth.get('all_pinned'):
            lines.append('%s mesh cloth: %d frames tested nothing (every cloth vertex pinned)' % (name, cloth['all_pinned']))
        for i, sec in sorted((cloth.get('sections') or {}).items(), key=lambda kv: int(kv[0])):
            lines.append('%s mesh cloth section %s (%s): %s; %s, %s tested / %s pinned' % (
                name, i, sec.get('asset') or '?', _raw_text(sec.get('raw'), 'as seen'), _added_text(sec),
                sec.get('tested'), sec.get('pinned')))
        if cloth.get('warmup'):
            lines.append('%s mesh cloth: first measured frame %s (start-up transient) %.2f cm' % (
                name, cloth['warmup']['f'], cloth['warmup']['max_cm']))
    return lines


def motion_report(samples, off, profile):
    """How the body's garments move (cloth_motion), over the simulated frames: the world steps they were integrated
    with, each mesh-cloth section's hem against its skinned pose, and each Dynamics chain tip against the bake alone
    (`off`, the _nodyn samples; no chain rows without them)."""
    import cloth_motion
    out = {'steps': cloth_motion.steps(samples), 'cloth': cloth_motion.sections(samples),
           'chains': cloth_motion.chains(samples, off, cloth_motion.chain_tips(profile)) if off else {}}
    # a body whose cloth was measured for penetration but not for motion: unmeasured, never read as still
    if any(s.get('pen') for s in samples) and not out['cloth']:
        out['cloth_unmeasured'] = 'no cloth_motion record (a plugin built before ClothSectionMotion, or none simulated)'
    return out


def format_motion(name, motion):
    """One line per measured garment of motion_report: trail (cm behind its reference along the travel), inward (cm
    nearer the legs' mid-plane than its reference) and frames across it, and the jiggle."""
    if not motion:
        return []
    out = []
    st = motion.get('steps')
    if st:
        out.append('%s world step %.4f..%.4f s (mean %.4f) over %d frames, component moved %.1f cm'
                   % (name, st['dt_min'], st['dt_max'], st['dt_mean'], st['frames'], st['moved_cm']))
    if motion.get('cloth_unmeasured'):
        out.append('%s mesh cloth motion: UNMEASURED (%s)' % (name, motion['cloth_unmeasured']))
    rows = [('cloth section %s (%s)' % (k, v.get('asset')), v) for k, v in sorted((motion.get('cloth') or {}).items())]
    rows += [('chain tip %s' % k, v) for k, v in sorted((motion.get('chains') or {}).items())]
    for label, v in rows:
        trail, inward, jig = v.get('trail_cm'), v.get('inward_cm') or {}, (v.get('jiggle') or {}).get('lateral') or {}
        trail_text = '%.1f mean / %.1f max' % (trail['mean'], trail['max']) if trail else 'n/a'
        if v.get('centred'):
            # a panel hung across the mid-plane crosses it by design: whether its hem stays in front of the legs
            ahead = v.get('ahead_cm') or {}
            out.append('%s %s (centred panel): trail %s cm, hem in front of the knees mean %s min %s cm, behind the '
                       'legs on %s of %d frames, jiggle %s cm at %s Hz' % (
                           name, label, trail_text, ahead.get('mean'), ahead.get('min'), v.get('behind_legs_frames'),
                           v['frames'], jig.get('rms_cm'), jig.get('hz')))
            continue
        out.append('%s %s: trail %s cm, inward mean %s max %s cm, across the mid-plane %d of %d frames, jiggle %s cm '
                   'at %s Hz' % (name, label, trail_text, inward.get('mean'), inward.get('max'), v['crossed_frames'],
                                 v['frames'], jig.get('rms_cm'), jig.get('hz')))
    return out


CLOTH_EXPERIMENT = {'source': bool, 'ccd': bool, 'substeps': int, 'flare': bool, 'plate_turn': float,
                    'cloth_turn': float, 'bend': str, 'plate_yield': bool}


def _experiment_bad(k, v):
    if k not in CLOTH_EXPERIMENT:
        return True
    if CLOTH_EXPERIMENT[k] is float:      # a number, int or float, never a bool
        return isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
    return type(v) is not CLOTH_EXPERIMENT[k] or (k == 'substeps' and v < 1)


def cloth_spec(profile, hero, dynamics=True, garment=None, collision=None, ride=None, ride_limit=None, ride_free=None,
               mesh=None, hair=False):
    """What the driver sets on a body's mesh cloth, or None for a body with none: the hero's cloth collision bodies as
    a source, continuous collision with the solver substeps, the garment settings (the dynamics drive's own
    configuration) and the belt's flare ('offsets': dyn_behaviours.belt_flare, None without one). `collision`
    ({'source', 'ccd', 'substeps', 'flare', 'plate_turn'}, any subset) overrides the collision part and the flare for
    an experiment only. A plate turn (cloth_belt: the profile's secondary.plate_turn, or 'plate_turn': degrees, from the
    probe's record, the flare's tip cap lifted) sets its own flare in place of secondary.belt_flare and adds 'turn'
    (cloth_belt.turn_spec: the garment particles the driver offsets); 'plate_turn': 0 is the belt and the garment as
    authored, no flare. With the profile's plate turn and a secondary.plate_yield, 'yield' (cloth_belt.yield_spec) is
    what the driver draws the plate's angle from every frame. `ride` (a review's --cloth-ride,
    dyn_behaviours.cloth_ride's override) replaces the profile's secondary.cloth_ride for the run; a ride adds
    'ride': {'assets', 'bodies'} (the reference bodies are the hero's cloth collision physics asset, whether or not
    it is added as a source), and 'held_limit' when the profile's secondary.cloth_ride.held_limit, or `ride_limit` (a
    review's --ride-limit: JSON or 'none', dyn_behaviours.ride_limit's override), asks for one; a limit with no ride is
    refused (it would reach nothing). Likewise 'push_free': False when the profile's secondary.cloth_ride.push_free or
    `ride_free` (--ride-free off) rides the held rows only (dyn_behaviours.ride_free; True, the default, adds nothing).
    `mesh`: the mesh rendered; when it is the hero's enabled strap cloth duplicate, the settings accepted on that
    duplicate's renders alone (strap_cloth.on_mesh: its component_garment and cloth_ride) apply, and on any other mesh
    (None included) they do not. `hair`: the mesh is the hero's hair cloth duplicate (hair_cloth.rendered): a hero
    with no clothing of its own then gets the set-up too, with no collision source (it has no cloth collision bodies;
    the hair asset collides through its own physics asset)."""
    stock = bool(profile.get('stock', {}).get('clothing_assets'))
    if not (dynamics and (stock or hair)):
        return None
    import dyn_behaviours
    import strap_cloth
    profile = strap_cloth.on_mesh(profile, mesh)
    col = collision or {}
    bad = sorted(k for k, v in col.items() if _experiment_bad(k, v))
    if bad:
        raise ValueError('cloth experiment keys %s are not %s' % (bad, CLOTH_EXPERIMENT))
    import cloth_belt
    if ('cloth_turn' in col or 'bend' in col) and 'plate_turn' not in col:
        raise ValueError('cloth experiment: cloth_turn and bend go with a plate_turn')
    if 'bend' in col and col['bend'] not in cloth_belt.BENDS:
        raise ValueError('cloth experiment: bend is one of %s, got %r' % (cloth_belt.BENDS, col['bend']))
    if 'plate_turn' in col:
        if 'flare' in col:
            raise ValueError('cloth experiment: plate_turn sets the flare itself, give plate_turn or flare')
        turn, source = None, None
        if col['plate_turn'] or col.get('cloth_turn'):
            rec = cloth_belt.load(hero['rig'])
            if rec is None:
                raise ValueError('%s: a plate turn needs the belt record (python Scripts/cloth_belt.py --hero %s)'
                                 % (hero['rig'], hero['rig']))
            flare = dyn_behaviours.belt_flare(profile)
            keys = sorted(flare['angles']) if flare and flare.get('angles') else None
            turn = cloth_belt.turn_entry(rec, col['plate_turn'], keys, cloth_belt.TURN_OVERRIDE_MAX_DEG,
                                         col.get('cloth_turn'), col.get('bend', 'vertical'))
            source = 'override'
    else:
        turn, source = cloth_belt.plate_turn(profile), 'profile'
    out = {'collision_asset': hero['cloth_collision_asset']
           if stock and col.get('source', dyn_behaviours.cloth_source(profile)) else None,
           'ccd': col.get('ccd', dyn_behaviours.cloth_ccd(profile)),
           'substeps': col.get('substeps', dyn_behaviours.cloth_substeps(profile)),
           'garment': dyn_behaviours.garment(profile, garment),
           'offsets': cloth_belt.turn_flare(turn) if turn else
           None if 'plate_turn' in col or not col.get('flare', True) else dyn_behaviours.belt_flare(profile)}
    if cloth_belt.turn_spec(turn, source):
        out['turn'] = cloth_belt.turn_spec(turn, source)
    # the plate yielding to the thigh (secondary.plate_yield): only with the profile's own plate turn, whose flare is
    # its rung 0; 'plate_yield': false leaves it out for an experiment
    if source == 'profile' and out['offsets'] and col.get('plate_yield', True) and cloth_belt.plate_yield(profile):
        rec = cloth_belt.load(hero['rig'])
        if rec is None:
            raise ValueError('%s: the plate yield needs the belt record (python Scripts/cloth_belt.py --hero %s)'
                             % (hero['rig'], hero['rig']))
        out['yield'] = cloth_belt.yield_spec(rec, profile)
    rides = dyn_behaviours.cloth_ride(profile, ride)
    limit = dyn_behaviours.ride_limit(profile, ride_limit)
    free = dyn_behaviours.ride_free(profile, ride_free)
    if rides:
        out['ride'] = {'assets': rides, 'bodies': hero['cloth_collision_asset']}
        if limit:
            out['ride']['held_limit'] = limit
        if not free:
            out['ride']['push_free'] = False
    elif (limit and ride_limit is not None) or (not free and ride_free is not None):
        raise ValueError('--ride-limit / --ride-free ask for the ride, but no clothing asset rides the bodies '
                         '(--cloth-ride / secondary.cloth_ride)')
    return out


def review_lod(duplicate, cloth):
    """The LOD a body renders at (SetForcedLOD's value: 1 is LOD 0, None leaves the engine's choice): LOD 0 for the
    strap cloth duplicate (its straps are cloth on LOD 0 only) and for a plate yield (its morph sets exist on LOD 0
    only, UHeroDynamicsTools.SetVertexOffsets)."""
    return 1 if duplicate or (cloth or {}).get('yield') else None


def with_yield_bones(bones, cloth):
    """The bones a body's samples record, plus any its plate yield reads (cloth['yield']['bones']) not among them."""
    extra = ((cloth or {}).get('yield') or {}).get('bones') or []
    return list(bones) + [b for b in extra if b not in bones]


def hem_ok(applied, hem, rows, frames):
    """A body with a garment hem corrective: its morph sets were set (every grid node the spec draws) and every output
    frame 0 .. frames - 1 has its nodes weighed. True for a body without one."""
    if not hem:
        return True
    want = sorted(s['set'] for s in hem['sets'])
    if sorted((applied.get('hem') or {}).get('sets') or []) != want:
        return False
    # each output frame's drawing sent every set with its weights (hem_tick's record), not only an angle
    have = {s['k'] for s in rows or [] if sorted((s.get('hem') or {}).get('sets') or []) == want
            and len((s.get('hem') or {}).get('weights') or []) == len(want)}
    return set(range(frames)) <= have


def hem_lines(short, hem, rows, applied=None):
    """GARMENT_HEM lines of a render: per limb, the output frames the corrective was drawn on and the limb's angles;
    and any material of the garment the set-up found not compiled for morph targets (the offsets would not draw)."""
    if not hem:
        return []
    out = []
    bad = sorted({m for r in ((applied or {}).get('hem') or {}).get('reports') or []
                  for m in r.get('materials_not_for_morphs') or []})
    if bad:
        out.append('GARMENT_HEM %s: materials not used with morph targets, the corrective does not draw on them: %s'
                   % (short, bad))
    drawn = [s['hem'] for s in last_per_frame(rows or []) if s.get('hem')]
    for lm in hem['limbs']:
        degs = [d['degs'][lm['side']] for d in drawn if lm['side'] in d.get('degs', {})]
        out.append('GARMENT_HEM %s %s: drawn on %d frames, %s deg' % (
            short, lm['limb'], len(degs), '%+.1f .. %+.1f' % (min(degs), max(degs)) if degs else 'no angle'))
    return out


def with_hem_bones(bones, hem):
    """The bones a body's samples record, plus any its garment hem corrective reads (hem['bones']) not among them."""
    extra = (hem or {}).get('bones') or []
    return list(bones) + [b for b in extra if b not in bones]


def with_hair_bones(bones, hair):
    """The bones a body's samples record, plus any its hair cloth measure reads (hair_cloth.sampled_bones: the arm
    bodies' bones, the chains' and the head) not among them."""
    import hair_cloth
    extra = hair_cloth.sampled_bones(hair)
    return list(bones) + [b for b in extra if b not in bones]


def yield_short(record_rows):
    """The output frames whose plate yield fell short: capped at the top shape, or drawn with less than the clearance
    it asks for (clear_cm under want_cm, negative: the plate inside a thigh body), or with no record of either.
    [(k, deg, clear_cm, want_cm, capped)]."""
    out = []
    for s in record_rows or []:
        y = s.get('plate_yield')
        if not isinstance(y, dict):
            continue
        c, w = y.get('clear_cm'), y.get('want_cm')
        if y.get('capped') is not False or c is None or w is None or c < w - 1e-6:
            out.append((s.get('k'), y.get('deg'), c, w, y.get('capped')))
    return sorted(out, key=lambda f: (f[0] is None, f[0]))


def bake_only_samples(root, args):
    """The take's bake-only reference (its _nodyn render's samples.json, as measure_dynamics reads it), or {}."""
    path = os.path.join(root, 'captures', 'mocap', '%s_r%d_%s_review_nodyn' % (args.batch, args.revision, args.clip),
                        'samples.json')
    if not os.path.isfile(path):
        return {}
    with open(path) as f:
        return json.load(f)


def yield_tracks(rows, off, args, frames):
    """Each body's smoothed plate yield (secondary.plate_yield.smooth_s, cloth_belt.yield_targets) read ahead of the
    render from the take's bake-only samples `off`: the belt and the thighs are the bake's in both renders (the belt is
    the rigid hub's kinematic root), so the rule's angle on every output frame is known before it is drawn. Sets
    cloth['yield']['track'] = {k: deg} for frames 0..frames-1 and returns PLATE_YIELD lines. Refuses (SystemExit) a
    smoothed yield without a comparable bake-only render covering every frame: drawn per frame instead, the plate
    would tick again with nothing to say so."""
    import cloth_belt
    out = []
    for r in rows:
        spec = (r.get('cloth') or {}).get('yield')
        if not spec or cloth_belt.smooth_frames(spec, args.fps) <= 0:
            continue
        why = (reference_mismatch(off, run_settings(rows, args), [r['short']]) if off
               else 'no bake-only (_nodyn) samples for this take')
        if why:
            raise SystemExit('%s: the plate yield is smoothed over the take (secondary.plate_yield.smooth_s %s s) and '
                             'reads the take from its bake-only render: %s. Render the reference first, with the '
                             'cloth falloff unpainted (python Scripts/mocap_review.py %s %d %s --no-dynamics), or run '
                             'the whole sequence: python Scripts/mt.py review <tag> %s %d %s'
                             % (r['short'], spec.get('smooth_s'), why, args.batch, args.revision, args.clip,
                                args.batch, args.revision, args.clip))
        rows_off = [s for s in last_per_frame(off[r['short']]) if isinstance(s.get('k'), int) and 0 <= s['k'] < frames]
        try:
            track = cloth_belt.yield_targets(spec, [(s['k'], s.get('tm') or {}) for s in rows_off], args.fps)
        except ValueError as exc:
            raise SystemExit('%s: the plate yield track cannot be read from the bake-only render: %s' % (r['short'], exc))
        if sorted(track) != list(range(frames)):
            raise SystemExit('%s: the bake-only render covers frames %s, the take has %d' % (
                r['short'], [min(track), max(track)] if track else None, frames))
        spec['track'] = track
        # the bones the track was read on, per frame: the render must show the same take (track_misses)
        spec['track_pose'] = {s['k']: {b: list(s['tm'][b]) for b in spec['bones']} for s in rows_off}
        vals = [track[k] for k in range(frames)]
        out.append('PLATE_YIELD %s: smoothed over +-%d frames (%s s) from the bake-only take: track %.1f to %.1f deg, '
                   'fastest %.2f deg per frame' % (r['short'], cloth_belt.smooth_frames(spec, args.fps),
                                                   spec.get('smooth_s'), min(vals), max(vals),
                                                   max([abs(b - a) for a, b in zip(vals, vals[1:])] or [0.0])))
    return out


def yield_lines(short, cloth, record_rows):
    """PLATE_YIELD lines for a body with a plate yield: the angles drawn over the output frames and every frame that
    fell short of its clearance (yield_short), by frame."""
    if not (cloth or {}).get('yield'):
        return []
    ys = [s['plate_yield'] for s in record_rows or [] if isinstance(s.get('plate_yield'), dict)]
    degs = [y['deg'] for y in ys if y.get('deg') is not None]
    bad = yield_short(record_rows)
    out = ['PLATE_YIELD %s: %d frames drawn, plate %s to %s deg, clearance asked %s cm; short on %d' % (
        short, len(ys), min(degs) if degs else None, max(degs) if degs else None,
        cloth['yield'].get('want_cm'), len(bad))]
    out += ['PLATE_YIELD %s SHORT frame %s: %s deg, %s cm of %s cm%s' % (short, k, d, c, w, ' (capped)' if cap else '')
            for k, d, c, w, cap in bad]
    out += ['PLATE_YIELD %s TRACK frame %s: %s' % (short, k, why) for k, why in track_misses(cloth, record_rows)]
    return out


TRACK_POSE_CM = 0.5      # a frame's belt and thighs this near the bake-only render's: the track was read on this take
TRACK_POSE_DEG = 0.5


def quat_angle_deg(a, b):
    """The rotation between two [x, y, z, w] quaternions as sampled (rounded to 5 decimals, so not unit): each
    normalised, the angle 2 atan2(|v|, |w|) of conj(b) a. acos of their dot product is not usable here: near 1 it turns
    the 1e-5 rounding into 0.5 deg (round 15: r30a read 0.50-0.56 deg on poses identical to the reference)."""
    na, nb = math.sqrt(sum(x * x for x in a)), math.sqrt(sum(x * x for x in b))
    ax, ay, az, aw = (x / na for x in a)
    bx, by, bz, bw = (-b[0] / nb, -b[1] / nb, -b[2] / nb, b[3] / nb)
    x = bw * ax + bx * aw + by * az - bz * ay
    y = bw * ay - bx * az + by * aw + bz * ax
    z = bw * az + bx * ay - by * ax + bz * aw
    w = bw * aw - bx * ax - by * ay - bz * az
    return math.degrees(2.0 * math.atan2(math.sqrt(x * x + y * y + z * z), abs(w)))


def track_misses(cloth, record_rows):
    """The output frames a smoothed plate yield did not draw as its track says (yield_tracks): no floor recorded or
    not the track's, an angle under it, or a pose (the bones the yield reads) more than TRACK_POSE_CM / TRACK_POSE_DEG
    from the bake-only render's the track was read from (a stale reference). [(k, why)]; [] without a track."""
    spec = (cloth or {}).get('yield') or {}
    track, pose = spec.get('track') or {}, spec.get('track_pose') or {}
    if not track:
        return []
    out = []
    for s in record_rows or []:
        y, k = s.get('plate_yield'), s.get('k')
        if not isinstance(y, dict) or k not in track:
            continue
        if y.get('floor_deg') is None or abs(y['floor_deg'] - track[k]) > 1e-3:
            out.append((k, 'drawn with floor %s, the track is %s deg' % (y.get('floor_deg'), track[k])))
        elif y.get('deg') is None or y['deg'] < track[k] - 1e-3:
            out.append((k, 'drawn at %s deg, under the track %s' % (y.get('deg'), track[k])))
        for b, ref in sorted((pose.get(k) or {}).items()):
            tm = (s.get('tm') or {}).get(b)
            if tm is None:
                out.append((k, '%s not sampled' % b))
                continue
            d = math.dist(tm[:3], ref[:3])
            a = quat_angle_deg(tm[3:7], ref[3:7])
            if d > TRACK_POSE_CM or a > TRACK_POSE_DEG:
                out.append((k, '%s %.2f cm / %.2f deg off the bake-only render (re-render it)' % (b, d, a)))
    return sorted(out, key=lambda f: f[0])


def yield_ok(applied, cloth, record_rows, frames):
    """Whether a body's plate yield held: its sets set, an angle drawn on every output frame (the driver's
    'plate_yield' on each sample), none of them short of its clearance (yield_short: a capped or too-near frame
    fails the render, listed by yield_lines) and, when smoothed, every frame drawn on its track from this take's own
    bake-only render (track_misses). True for a body without one."""
    if not (cloth or {}).get('yield'):
        return True
    if not ((applied or {}).get('yield') or {}).get('sets'):
        return False
    have = {s['k'] for s in record_rows or [] if isinstance(s.get('plate_yield'), dict)}
    return set(range(frames)) <= have and not yield_short(record_rows) and not track_misses(cloth, record_rows)


def ride_lines(short, cloth, applied=None):
    """CLOTH_RIDE lines: which assets ride the bodies' surface and, after the render, what each callback did."""
    r = (cloth or {}).get('ride')
    if not r:
        return []
    out = ['CLOTH_RIDE %s: %s over %s' % (short, ', '.join(r['assets']), r['bodies'])]
    if applied is not None:
        got = applied.get('ride') or {}
        st = (applied.get('ride_status') or {}).get('assets') or {}
        for name in sorted(set(got) | set(st)):
            g, s = got.get(name) or {}, st.get(name) or {}
            out.append('CLOTH_RIDE %s %s: %s particles, %s inside a body at the reference pose (allowance up to %s cm), '
                       'thickness %s cm; steps %s applied %s, skipped LOD %s / mismatch %s, %s bodies, pushed '
                       'last %s (held %s), max push %s cm (held %s, free %s), %s us mean / %s max, same solver %s' % (
                           short, name, g.get('particles'), g.get('allowance_inside'), _r2(g.get('allowance_max_cm')),
                           _r2(g.get('thickness_cm')), s.get('steps'), s.get('applied'), s.get('skipped_lod'),
                           s.get('skipped_mismatch'), s.get('bodies'), s.get('pushed_last'), s.get('pushed_held_last'),
                           _r2(s.get('max_push_cm')), _r2(s.get('max_held_push_cm')), _r2(s.get('max_free_push_cm')),
                           _r2(s.get('mean_us')), _r2(s.get('max_us')), s.get('solver_same')))
            if 'push_free' in r or 'push_free' in s:
                out.append('CLOTH_RIDE %s %s free targets pushed: asked %s, in force %s; output frames: an offset '
                           'turned up to %s deg and changed up to %s cm in a step, %s turns past 90 deg%s' % (
                               short, name, r.get('push_free', True), s.get('push_free'), _r2(s.get('peak_turn_deg')),
                               _r2(s.get('peak_push_change_cm')), s.get('flips'),
                               '' if ride_free_ok(r.get('push_free', True), s) else ' FAIL'))
            lim = s.get('limit') or {}
            if r.get('held_limit') or lim.get('on'):
                out.append('CLOTH_RIDE %s %s held limit: asked %s, in force %s (speed %s cm/s, accel %s cm/s^2, floor '
                           '%s cm, anticipate %s); output frames: held targets at most %s cm past the allowance, '
                           'floor push %s cm, lag behind the exact push %s cm, held acceleration %s cm/s^2, step %s '
                           'cm; limited steps %s, restarts %s, resets %s, zero-time steps %s%s' % (
                               short, name, json.dumps(r.get('held_limit'), sort_keys=True), lim.get('on'),
                               lim.get('speed_cm_s'), lim.get('accel_cm_s2'), lim.get('floor_cm'),
                               lim.get('anticipate'), _r2(lim.get('peak_held_in_cm')),
                               _r2(lim.get('peak_floor_push_cm')), _r2(lim.get('peak_lag_cm')),
                               _r2(lim.get('peak_held_accel_cm_s2')), _r2(lim.get('peak_held_step_cm')),
                               lim.get('limited_steps'), lim.get('restarts'), s.get('resets'), s.get('zero_steps'),
                               '' if ride_limit_ok(r.get('held_limit'), s, ((applied.get('ride_status_first') or {})
                                                                          .get('assets') or {}).get(name))
                               else ' FAIL'))
    return out


def collision_plan(profile, cloth, readback, mesh, bodies, before=None, override=None, exclude=()):
    """A body's cloth collision plan for the run (dyn_behaviours.cloth_collision_plan over the profile's
    secondary.cloth_collision.assets, or a review's --cloth-collision) from the mesh's ClothCollisionBodies readback,
    and the clothing assets' physics assets to set for it (physics_asset_changes; `before`: what each had before the
    build set the bodies, the strap cloth record's collision.before) with the values to restore after the render:
    (plan, changes {asset: path or None}, restore {asset: path or None}). `exclude`: assets with bodies of their own
    that no plan touches (the hair cloth's arms, hair_cloth.ASSET)."""
    import dyn_behaviours
    assets = [a for a in (readback or {}).get('assets') or [] if a.get('name') not in set(exclude)]
    plan = dyn_behaviours.cloth_collision_plan(dyn_behaviours.cloth_own_bodies(profile), [a['name'] for a in assets],
                                               mesh, (cloth or {}).get('collision_asset') is not None, override)
    current = {a['name']: dyn_behaviours.package_path(a.get('physics_asset')) for a in assets}
    changes = dyn_behaviours.physics_asset_changes(plan, current, bodies, before)
    return plan, changes, {a: current[a] for a in changes}


def set_physics_assets(ops, mesh, changes):
    """Set clothing assets' physics assets on a loaded project-owned mesh for one run, nothing saved
    (UHeroDynamicsTools.SetClothingPhysicsAsset, one call per target): {asset: path or None}. Raises when refused."""
    by = {}
    for name, pa in sorted((changes or {}).items()):
        by.setdefault(pa, []).append(name)
    for pa, names in sorted(by.items(), key=lambda kv: kv[0] or ''):
        got = ops.py("__import__('json').loads(unreal.HeroDynamicsTools.set_clothing_physics_asset(unreal.load_asset(%r), "
                     "%r, %s, False))" % (mesh, names, 'unreal.load_asset(%r)' % pa if pa else 'None'), timeout=300)
        if not (got or {}).get('ok'):
            raise SystemExit('cloth collision: %s on %s not set to %s: %s' % (names, mesh, pa, (got or {}).get('error')))


CLOTH_COLLISION_PATHS = ('asset', 'source')   # --cloth-collision (dyn_behaviours.OWN_PATHS)
RESTORE_WAIT_S, RESTORE_TRIES = 5.0, 24    # the play session ends a few ticks after the render; the tool waits for it


def restore_physics_assets(ops, rows, wait_s=RESTORE_WAIT_S, tries=RESTORE_TRIES):
    """Put back what set_physics_assets changed for the run (each row's 'collision_restore'), retrying while the play
    session is still ending (the tool refuses during one). Raises when it cannot: the loaded mesh would keep the run's
    state (nothing was saved, so a restart of the editor also restores it). Every mesh is tried before it raises."""
    failed = []
    for r in rows:
        if not r.get('collision_restore'):
            continue
        for k in range(tries):
            try:
                set_physics_assets(ops, r['mesh'], r['collision_restore'])
                print('CLOTH_COLLISION %s: restored %s' % (r['short'], json.dumps(r['collision_restore'],
                                                                                  sort_keys=True)))
                break
            except (Exception, SystemExit) as exc:     # noqa: BLE001 - collected, raised after every mesh was tried
                if 'play session' not in str(exc) or k == tries - 1:
                    failed.append('%s: %s' % (r['mesh'], exc))
                    break
                time.sleep(wait_s)
    if failed:
        raise SystemExit('cloth collision: not restored (restart the editor to drop the unsaved change): %s'
                         % '; '.join(failed))


def collision_ok(applied, cloth):
    """Whether the driver set a body's cloth collision as planned: its record names the plan's path and added the
    source exactly when the plan does. True for a body without a plan."""
    plan = (cloth or {}).get('collision')
    if not plan:
        return True
    got = (applied or {}).get('cloth_collision') or {}
    return got.get('path') == plan['path'] and got.get('source_added') == bool(plan['add_source']
                                                                               and cloth.get('collision_asset'))


def _r2(x):
    return None if x is None else round(x, 2)


def ride_ok(applied, cloth, frames=None):
    """Whether a body's cloth ride ran: every asset set, its callback applied on every step with the solver it was set
    on, never skipped, and running through the render (frames - 1 steps between the first output frame's status and
    the last). True for a body without one."""
    if not (cloth or {}).get('ride'):
        return True
    a = applied or {}
    got = a.get('ride') or {}
    st = (a.get('ride_status') or {}).get('assets') or {}
    first = (a.get('ride_status_first') or {}).get('assets') or {}
    if not got:
        return False
    import dyn_behaviours
    asked = cloth['ride'].get('assets') or []
    if asked != [dyn_behaviours.RIDE_ALL] and set(asked) - set(got):
        return False                                          # an asked asset was never set
    for name, g in got.items():
        s, f = st.get(name) or {}, first.get(name) or {}
        ran = (s.get('steps') or 0) - (f.get('steps') or 0)
        if not (g.get('ok') and s.get('solver_same') is True and (s.get('applied') or 0) > 0
                and s.get('applied') == s.get('steps') and not s.get('skipped_lod') and not s.get('skipped_mismatch')
                and (frames is None or ran >= frames - 1)):
            return False
        if not ride_limit_ok(cloth['ride'].get('held_limit'), s, f):
            return False
        if not ride_free_ok(cloth['ride'].get('push_free', True), s):
            return False
    return True


def ride_free_ok(want, status):
    """Whether one asset's ride pushed its free targets as asked (want: True, the default, or False: the held rows
    only), as the readback's push_free says. A readback without the field passes only when the default was asked (a
    binary from before SetClothSurfaceRideFree)."""
    got = (status or {}).get('push_free')
    return got in (None, True) if want else got is False


RIDE_LIMIT_TOL_CM = 0.05      # the floor as read back: a held target this much past it fails (float rounding)


def ride_limit_ok(want, status, first=None):
    """Whether one asset's held-row limit ran as asked (want: dyn_behaviours.ride_limit's value, or None): in force with
    the asked values, limited on every positive-time step between the first output frame's read and the last but its
    restarts, and no held target past its allowance by more than the floor (+ RIDE_LIMIT_TOL_CM) over the output
    frames (the peaks the first read reset). Without a limit asked, one found on fails too. A missing or malformed
    readback (a binary without the limit) fails."""
    lim = (status or {}).get('limit')
    if not want:
        return not (lim or {}).get('on')
    if not isinstance(lim, dict) or lim.get('on') is not True:
        return False
    for k in ('speed_cm_s', 'accel_cm_s2', 'floor_cm'):
        v = lim.get(k)
        if not isinstance(v, (int, float)) or not math.isfinite(v) or abs(v - want[k]) > 1e-3 * max(1.0, abs(want[k])):
            return False
    if bool(lim.get('anticipate')) != bool(want['anticipate']):
        return False
    peak = lim.get('peak_held_in_cm')
    if not isinstance(peak, (int, float)) or not math.isfinite(peak) or peak > want['floor_cm'] + RIDE_LIMIT_TOL_CM:
        return False
    f = (first or {}).get('limit') or {}
    stepped = ((status.get('steps') or 0) - (status.get('zero_steps') or 0)) - (
        ((first or {}).get('steps') or 0) - ((first or {}).get('zero_steps') or 0))
    limited = (lim.get('limited_steps') or 0) - (f.get('limited_steps') or 0)
    restarts = (lim.get('restarts') or 0) - (f.get('restarts') or 0)
    return limited + restarts >= stepped and limited > 0


def turn_lines(short, cloth, applied=None):
    """PLATE_TURN lines: what a body's plate turn asks (theta, the plate tip's move, per piece the bend span and the
    largest particle move) and, after the render, what the driver set and its callback did."""
    t = (cloth or {}).get('turn')
    fl = (cloth or {}).get('offsets') or {}
    if not t:
        # a plate turned alone: the flare's own record says how far its tip goes
        return ['PLATE_TURN %s: plate %s, the plate tip moves %.2f cm; the garment as authored' % (
            short, fl.get('angles'), fl['tip_cm'])] if fl.get('tip_cm') is not None else []
    out = ['PLATE_TURN %s: plate %.1f deg, garment %.1f deg (%s bend, %s), the plate tip moves %.2f cm; %s' % (
        short, t['theta_deg'], t.get('cloth_deg', t['theta_deg']), t.get('bend', 'vertical'), t['source'],
        t['tip_cm'] or 0.0, '; '.join(
            '%s: bend span %.1f cm, %d particles moved up to %.2f cm' % (k, p['span_cm'], p['moved'],
                                                                         p['max_offset_cm'])
            for k, p in sorted(t['pieces'].items())))]
    if applied is not None:
        got, st = applied.get('turn') or {}, applied.get('turn_status') or {}
        out.append('PLATE_TURN %s applied: %s particles, max offset %s cm, render vertices carried %s (static share %s, '
                   'pinned in the section %s); callback steps %s applied %s, skipped LOD %s / mismatch %s, fresh %s, '
                   'resets %s, max applied %s cm, same solver %s' % (
                       short, got.get('particles'), got.get('max_offset_cm'), got.get('render_carried'),
                       got.get('render_static_share'), got.get('render_pinned'), st.get('steps'), st.get('applied'),
                       st.get('skipped_lod'), st.get('skipped_mismatch'), st.get('fresh'), st.get('resets'),
                       st.get('max_applied_cm'), st.get('solver_same')))
    return out


def turn_ok(applied, cloth, frames=None):
    """Whether a body's plate turn ran: set, its callback applied on every step it ran with the solver it was set on,
    never skipped (a LOD or particle mismatch leaves those steps unturned), the drawn cloth all simulation (blend
    weight 1), and still running through the render: at least frames - 1 steps between the status read on the first
    output frame and the last (a recreated simulation drops the callback; its counts would stop). True for a body
    without one."""
    if not (cloth or {}).get('turn'):
        return True
    a = applied or {}
    got, st, first = a.get('turn') or {}, a.get('turn_status') or {}, a.get('turn_status_first') or {}
    ran = (st.get('steps') or 0) - (first.get('steps') or 0)
    return bool(got.get('ok')) and st.get('solver_same') is True and (st.get('applied') or 0) > 0 \
        and st.get('applied') == st.get('steps') and not st.get('skipped_lod') and not st.get('skipped_mismatch') \
        and (st.get('cloth_blend_weight') or 0.0) >= 1.0 - 1e-6 and (frames is None or ran >= frames - 1)


def pen_spec(profile, particles=False, hair=False):
    """What the driver measures of a body's mesh cloth each frame, or None for a body with none. particles: also each
    cloth particle's animated position and max distance (ClothRuntimeState), for feasibility. hair: the body renders
    its hair cloth duplicate (cloth even on a hero with no clothing of its own; hair_cloth.measure reads it)."""
    if not (profile.get('stock', {}).get('clothing_assets') or hair):
        return None
    import dyn_contact
    return {'limbs': [list(p) for p in dyn_contact.limbs(profile)],
            'exclude': dyn_contact.excluded(profile.get('secondary', {}).get('parts', [])),
            'tol': dyn_contact.TOL_CM, 'particles': bool(particles)}


def cloth_bodies(hero):
    """The hero's onboarded cloth collision bodies (hero_onboard's physics stage record): what feasibility poses."""
    import hit_reaction_core as core
    with open(hero['onboard_record']) as f:
        got = core.onboard_physics(json.load(f))[1]
    bodies = (got.get('spec') or {}).get('bodies')
    if not bodies:
        raise RuntimeError('%s: no cloth collision bodies in %s: run hero_onboard --stage physics'
                           % (hero['rig'], hero['onboard_record']))
    return bodies


def sampled_bones(profile, props=()):
    """The bones the driver records every rendered frame: the clearance's, plus both hands and each held prop
    (mocap_retarget.swing_props), so samples.json shows the hand and the weapon as PIE plays them against the bake,
    and each leg's thigh, calf, foot and ball (the knee and the pre-plant measures, knee_hitch.py)."""
    import mocap_retarget as mr
    roles = profile.get('roles') or {}
    extra = {roles.get('hand_l'), roles.get('hand_r')} | {p['bone'] for p in props}
    extra |= {roles.get('%s_%s' % (r, s)) for r in ('thigh', 'calf', 'foot', 'ball') for s in 'lr'}
    # each keyed twist helper (twist_helpers.keyed_entries), the bones down to it from its upper arm, and that arm's
    # clavicle and forearm, so the render's samples can measure the shoulder cap the helper turns
    import twist_helpers
    for e in twist_helpers.keyed_entries(profile, roles):
        extra |= {e['bone'], e['parent']} | set(e.get('path') or [])
        for s in 'lr':
            if roles.get('upperarm_' + s) == e['parent']:
                extra |= {roles.get('clavicle_' + s), roles.get('lowerarm_' + s)}
    return sorted(set(mr.clearance_bones(profile)) | (extra - {None}))


def retarget_landmarks(batch, revision, rig, root=None):
    """Each foot's heel and ball, bone-local, as the retarget stage recorded them in the body's row
    (mocap_retarget_run: row['landmarks'] = {side: {'foot_bone', 'ball_bone', 'heel', 'ball', ...}}), or None when the
    row is missing or older than the record."""
    root = root or os.path.join(REPO, 'Saved', 'MotionTerminalTests', 'mocap')
    path = os.path.join(root, batch, 'r%d' % revision, 'retarget', '%s_r%d_%s.json' % (batch, revision, rig))
    if not os.path.isfile(path):
        return None
    with open(path, encoding='utf-8') as fh:
        return json.load(fh).get('landmarks')


def retarget_foot_stages(batch, revision, rig, root=None):
    """The body's row['foot_stages'] as the retarget stage recorded it (mocap_retarget_run.foot_stages), or None when the
    row is missing or older than the record."""
    root = root or os.path.join(REPO, 'Saved', 'MotionTerminalTests', 'mocap')
    path = os.path.join(root, batch, 'r%d' % revision, 'retarget', '%s_r%d_%s.json' % (batch, revision, rig))
    if not os.path.isfile(path):
        return None
    with open(path, encoding='utf-8') as fh:
        return json.load(fh).get('foot_stages')


FOOT_STAGES = ('source', 'goal', 'bake', 'ankle', 'ankle_local')


def feet_at(k, stages, fps):
    """{'<stage>_<side>': value} for rendered frame k (fps: the review's): the bake frame round(k x the take's fps /
    fps), as knee_hitch.resample maps them; empty outside the take or with no record. Stages (FOOT_STAGES): source,
    goal, bake ([x, y, z, w]), the solved ankle's position (ankle, [x, y, z] cm) and its rotation in its calf's frame
    (ankle_local, [x, y, z, w]). The final foot is the frame's own tm. A stage the record lacks is left out."""
    if not stages or k is None or k < 0 or not stages.get('fps') or not fps:
        return {}
    i = int(round(k * float(stages['fps']) / float(fps)))
    out = {}
    for s in ('l', 'r'):
        for stage in FOOT_STAGES:
            track = (stages.get(s) or {}).get(stage)
            if track and 0 <= i < len(track) and track[i] is not None:
                out['%s_%s' % (stage, s)] = list(track[i])
    return out


def soles(tm, landmarks):
    """{'heel_<side>', 'ball_<side>': [x, y, z]} of one sampled frame (tm: {bone: [x, y, z, qx, qy, qz, qw]}), in
    tm's own space (the driver's component space, as the bones are): each landmark placed from its bone (the heel
    rides the foot; the ball its ball bone where the body has one, else the foot), so a review's pre-plant measure
    reads the heel itself (knee_hitch.review_pre_plant). The landmarks are bone-local vectors (no quaternion order of
    their own); tm's rotation is x, y, z, w, as knee_hitch.qrot takes it."""
    import knee_hitch
    out = {}
    for s, lm in sorted((landmarks or {}).items()):
        for name, bone in (('heel', lm.get('foot_bone')), ('ball', lm.get('ball_bone') or lm.get('foot_bone'))):
            t = tm.get(bone)
            if t is None or lm.get(name) is None:
                continue
            out['%s_%s' % (name, s)] = [round(t[i] + d, 4) for i, d in enumerate(knee_hitch.qrot(t[3:7], lm[name]))]
    return out


CARRY_JSON = os.path.join(REPO, 'Plugins', 'MotionTerminal', 'Tests', 'Mocap', 'carry.json')   # mocap_retarget_run's


def grip_alpha(hero, carry=None):
    """The GripAlpha a body's dynamics ABP plays its bake at (dynamics_graph.GRIP_ALPHA_VAR), or None to leave the
    ABP's default (1). A hero listed in carry.json has a bake that already holds its own carry: its fingers and held
    props are the carry clip's (mocap_retarget.editor_carry), and the arm stage measured its clearance against them.
    The grip pose's hand children would replace them in the render (round 7: Aurora's sword rendered at her Jog_Fwd
    hold, 63.7 deg and ~59 cm at the tip off her Idle hold in the bake), so the grip is off: 0. A hero with no grip
    layer has no such variable: None. hero: dyn_hero.resolve's; carry: carry.json's content (read when None)."""
    import mocap_retarget as mr
    if not hero.get('grip'):
        return None
    if carry is None:
        with open(CARRY_JSON, encoding='utf-8') as fh:
            carry = json.load(fh)
    clip, _swing = mr.carry_entry(None if hero['rig'] == 'about' else carry.get(hero['rig']))   # as the bake reads it
    return 0.0 if clip else None


def rig_settings(profile, manifest_path, lib=None):
    """What the body's dynamics rig was built with, for the record beside the samples: {'build': {'manifest': digest
    of the build manifest (dynamics_graph.write_manifest), 'behaviours': its digest of dynamics_behaviours.json},
    'chains': {chain root: {'behaviour', 'native' (with the chain's own angle limit, as authored), 'confine'
    [, 'attachments': {bone: {'behaviour', 'native'}}][, 'dense': the build's helper-chain record]}}}.
    The review has already refused a rig that is not
    the product of today's sources and library (built_hub, dyn_gate.build_problems), so the library read here is the
    one that built it. None without a manifest."""
    import dyn_behaviours
    import dyn_gate
    if not manifest_path or not os.path.isfile(manifest_path):
        return None
    with open(manifest_path) as f:
        build = json.load(f)
    lib = lib or dyn_behaviours.load(build.get('behaviours'))
    chains = {}
    for root, spec in sorted(((profile.get('colliders') or {}).get('chains') or {}).items()):
        b = lib['behaviours'].get(spec.get('behaviour')) or {}
        native = dict(b.get('native') or {})
        if spec.get('angle_limit') is not None:
            native['AngleLimit'] = spec['angle_limit']   # the chain's own cone, as its spawner authors it (dynamics_rig)
        chains[root] = {'behaviour': spec.get('behaviour'), 'native': native, 'confine': b.get('confine')}
        if (build.get('dense') or {}).get(root):
            chains[root]['dense'] = build['dense'][root]   # the helper chain it was built with
        if spec.get('attachments'):
            # the attachments the profile spawns with their own particle properties (dyn_behaviours attachment picks)
            chains[root]['attachments'] = {
                bone: {'behaviour': name, 'native': dict((lib['behaviours'].get(name) or {}).get('native') or {})}
                for bone, name in sorted(spec['attachments'].items())}
    return {'build': {'manifest': dyn_gate.digest(build),
                      'behaviours': (build.get('scripts') or {}).get('dynamics_behaviours.json')},
            'chains': chains}


def bake_id(root, animation):
    """The identity of a baked animation as saved: sha256 over its package file(s) under <root>/Content (the .uasset,
    and its .uexp when the package is split), or None when the package is not on disk. A re-bake (a new retarget, the
    pivot's or the pelvis reach's keys) changes it; rendering reads it and saves nothing."""
    import hashlib
    if not animation.startswith('/Game/'):
        return None
    base = os.path.join(root, 'Content', *animation[len('/Game/'):].split('/'))
    h, found = hashlib.sha256(), False
    for ext in ('.uasset', '.uexp'):
        if os.path.isfile(base + ext):
            found = True
            with open(base + ext, 'rb') as f:
                for chunk in iter(lambda: f.read(1 << 20), b''):
                    h.update(chunk)
    return h.hexdigest() if found else None


def bake_identity(root, animation, dirty):
    """(bake_id, None) for a bake the render reads as saved, else (None, why). `dirty`: the editor's dirty content
    package names (EditorLoadingAndSavingUtils.get_dirty_content_packages): a dirty bake renders from memory, which
    the hash of its file on disk does not identify."""
    if not animation.startswith('/Game/'):
        return None, 'its animation %s is not under /Game (no package file to identify it by)' % animation
    if animation in set(dirty or ()):
        return None, 'its animation %s has unsaved changes in the editor (the render would not be the saved bake)' % (
            animation)
    got = bake_id(root, animation)
    if got is None:
        return None, 'its animation %s has no package file under %s/Content' % (animation, root)
    return got, None


def run_settings(rows, args):
    """What a run was rendered with, stored under '_run' in samples.json: the frame rate, the pre-roll (frames), the
    mocap revision, each body's bake (bake_id, as set on its row: None when it could not be identified, with the
    reason under 'bake_unread'), and for the record the stock-cloth switch and each body's applied cloth spec (None
    for the bake alone). Only the first four decide whether a reference is comparable (reference_mismatch)."""
    return {'fps': args.fps, 'preroll': int(round(args.preroll * args.fps)), 'revision': args.revision,
            'bakes': {r['short']: r.get('bake_id') for r in rows},
            'bake_unread': {r['short']: r['bake_unread'] for r in rows if r.get('bake_unread')},
            'stock_cloth': bool(args.stock_cloth), 'cloth': {r['short']: r.get('cloth') for r in rows}}


def reference_mismatch(ref, run, shorts):
    """None if the bake-only reference (its samples.json, as loaded) is comparable to this run, else the reason in
    words. The reference never has garment or cloth applied (cloth_spec is None without dynamics), so the cloth
    arguments cannot change what it sampled and are not compared. A field the reference does not record counts as a
    mismatch: an older samples file cannot show it was rendered the same way. Each body's bake too, where this run
    knows its own: a reference rendered from an earlier bake of the take (the round-18 pelvis reach moved Grux's belt
    and thighs up to 1.69 cm from it) is another take, and a plate yield track read from it fails the render only
    after the whole render (track_misses). It fails closed: a run that cannot identify a body's bake (not saved, not
    on disk, not a /Game asset) cannot show the reference is of the same bake, so the reference is not comparable."""
    ref_run = ref.get('_run')
    if not isinstance(ref_run, dict):
        return 'the reference records no run settings (an older samples file)'
    for key in ('fps', 'preroll', 'revision'):
        if key not in ref_run:
            return 'the reference does not record %s' % key
        if ref_run[key] != run[key]:
            return '%s differs: reference %s, this run %s' % (key, ref_run[key], run[key])
    missing = [s for s in shorts if s not in ref]
    if missing:
        return 'the reference has no samples for %s' % ', '.join(missing)
    for s in shorts:
        want = (run.get('bakes') or {}).get(s)
        if want is None:
            return 'this run cannot identify the bake of %s: %s' % (
                s, (run.get('bake_unread') or {}).get(s) or 'it was not read')
        got = (ref_run.get('bakes') or {}).get(s)
        if got is None:
            return 'the reference does not record the bake of %s (rendered before bakes were recorded)' % s
        if got != want:
            return 'the bake of %s changed since the reference was rendered (%s, this run %s)' % (s, got[:12], want[:12])
    return None


def measure_dynamics(rows, record, out_dir, args):
    """Report each body's chain clearance (and mesh cloth penetration) from the driver's record, print it and store
    it next to the render: clearance.json (the report) and samples.json (the raw record, which a later run with the
    dynamics on reads for its swing against this bake-only one; its '_rig' key holds each simulated body's
    rig_settings)."""
    off_path = os.path.join(os.path.dirname(out_dir), '%s_r%d_%s_review_nodyn' % (args.batch, args.revision, args.clip),
                            'samples.json')
    off = json.load(open(off_path)) if not args.no_dynamics and os.path.isfile(off_path) else {}
    run = run_settings(rows, args)
    reference = None
    if not args.no_dynamics:
        # compare only against a bake-only run rendered the same way; else say so and skip the comparison
        why = reference_mismatch(off, run, [r['short'] for r in rows]) if off else 'no bake-only (_nodyn) samples for this take'
        reference = {'comparable': why is None, 'reason': why}
        if why:
            print('no with/without-dynamics comparison: %s' % why)
            off = {}
    report, raw, invalid = {}, {'_run': run}, []
    for r in rows:
        name = r['mesh'].split('.')[0]
        samples = last_per_frame(record.get(name, []))
        lms = retarget_landmarks(args.batch, args.revision, r['rig'])
        if lms:
            for s in samples:
                s['soles'] = soles(s.get('tm') or {}, lms)
        stages = retarget_foot_stages(args.batch, args.revision, r['rig'])
        if stages:
            for s in samples:
                s['feet'] = feet_at(s.get('k'), stages, args.fps)
        raw[r['short']] = samples
        hub = r.get('hub') or {}
        # straps drawn as cloth (strap_cloth): their chains still simulate in the rig but draw nothing, so the
        # bone-strap reports read a profile without them, and the garment-panel analyses a record without their assets
        import strap_cloth
        import strap_cloth_review as scr
        strap = r.get('strap_cloth')
        strap_assets = strap_cloth.record_assets(strap) if strap else []
        bones = scr.bone_view(r['profile'], (strap or {}).get('chains'))
        clearance = clearance_report(samples, bones, args.fps, kinematic=hub.get('kinematic', ()))
        swing = (swing_report(samples, off[r['short']], bones, hub.get('pivot'))
                 if r['short'] in off else None)
        opposite = opposite_limb_report(samples, off.get(r['short']), bones)
        for root, o in opposite.items():
            print('%s %s against the opposite limb (observed only): %d frames inside %s, deepest %.2f cm at frame %s, '
                  'longest %d frames; flip max %s deg (frame %s), %s deg while inside'
                  % (r['short'], root, o['frames_inside'], o['inside_frames'], o['max_depth_cm'], o['worst_frame'],
                     o['longest_inside_frames'], o['max_flip_deg'], o['max_flip_frame'], o['max_flip_inside_deg']))
        cloth = cloth_report(samples)
        sim, skipped = simulated(samples)
        valid, detail = reset_verdict(skipped, len(samples))
        motion = motion_report(sim, off.get(r['short']), bones)
        # whether each rigid-hub strip moves like a hanging strap or a rod (chain_stiffness): ON against OFF, with the
        # settings the rig was built with, recorded beside the samples so a later reading does not take today's library
        import chain_stiffness
        rig = rig_settings(r['profile'], r.get('manifest')) if hub else None
        if rig:
            raw.setdefault('_rig', {})[r['short']] = rig
        stiff = chain_stiffness.report(sim, off.get(r['short']), bones, hub.get('paths'),
                                       (rig or {}).get('chains'))
        garment_sim = scr.without_assets(sim, strap_assets)
        feas = feasibility(garment_sim, r['cloth_bodies']) if r.get('cloth_bodies') else {}
        # the garment's attach line against the colliders and the simulation, and how each panel hangs (cloth_attach)
        import cloth_attach
        attach = cloth_attach.report(garment_sim, r['cloth_bodies'], r['profile']) if r.get('cloth_bodies') else {}
        strap_rep = None
        if strap:
            garment = strap.get('configs_from') or 'Grux_APEX'
            has_particles = any((s.get('cloth_state') or {}).get('assets') for s in sim)
            motion_by = ({a: scr.free_end(sim, a, args.fps, whole=a in strap_assets) for a in strap_assets + [garment]}
                         if has_particles else {})
            through = scr.pass_through(sim, strap_assets, garment) if has_particles else {}
            strap_rep = {'chains': strap.get('chains'), 'assets': strap_assets,
                         'bone_reports': 'the strap chains are left out of clearance, swing, stiffness and chain motion: '
                                         'their bones simulate but the straps drawn are cloth',
                         'free_end': motion_by, 'through_garment': through}
            for line in scr.format_lines(r['short'], motion_by, through):
                print(line)
        # the garment's top against the belt it hangs from (cloth_belt: the probe's record of the belt's lower edge)
        import cloth_belt
        belt_rec = cloth_belt.load(r['rig']) if r.get('cloth_bodies') else None
        belt = cloth_belt.report(sim, belt_rec, angles=((r.get('cloth') or {}).get('offsets') or {}).get('angles')) \
            if belt_rec else {}
        # the hair cloth (hair_cloth.measure): its edges in the arms against the chain alone, the first frames, the
        # tips' independence for the bones, the skinned sheet and the cloth
        hair_rep = None
        if r.get('hair_cloth'):
            import hair_cloth
            hair_rep = hair_cloth.measure(samples, r['hair_cloth'], args.fps)
            for line in hair_cloth.measure_lines(r['short'], 'render', hair_rep):
                print(line)
        report[r['short']] = {'frames': len(samples), 'frames_skipped_reset': skipped, 'valid': valid,
                              'clearance': clearance, 'opposite_limb': opposite, 'swing': swing, 'cloth': cloth,
                              'motion': motion,
                              'stiffness': stiff, 'feasibility': feas, 'attach': attach, 'belt': belt,
                              'strap_cloth': strap_rep, 'hair_cloth': hair_rep}
        for line in format_feasibility(r['short'], feas) + cloth_attach.format_report(r['short'], attach):
            print(line)
        if r.get('cloth_bodies'):
            for line in (cloth_belt.format_report(r['short'], belt) if belt_rec else
                         ['%s belt vs cloth: no belt record (python Scripts/cloth_belt.py --hero %s)'
                          % (r['short'], r['rig'])]):
                print(line)
        if skipped['count']:
            print('%s: %s%s' % (r['short'], detail, '' if valid else ' - TOO MANY: THIS REVIEW IS INVALID'))
        invalid += [] if valid else [r['short']]
        for line in (format_report(r['short'], clearance, cloth, swing) + format_motion(r['short'], motion)
                     + chain_stiffness.format_report(r['short'], stiff)
                     or ['%s: nothing to measure' % r['short']]):
            print(line)
    with open(os.path.join(out_dir, 'clearance.json'), 'w') as f:
        json.dump({'batch': args.batch, 'revision': args.revision, 'clip': args.clip, 'fps': args.fps,
                   'dynamics': not args.no_dynamics, 'stock_cloth': args.stock_cloth, 'reference': reference, 'bodies': report}, f, indent=1)
    with open(os.path.join(out_dir, 'samples.json'), 'w') as f:
        json.dump(raw, f)
    return invalid


def record_script(path):
    """The editor-side script that writes the driver's record (unreal._MT_REVIEW_DYN_REC) to `path` as JSON and ends in
    its shape ({mesh: samples}): the record goes through a file, never one MCP reply (a cloth's particles over a long
    take pass unreal_mcp.REPLY_LIMIT: hair cloth, 11052 particles x 442 frames)."""
    return ("import json\n_mt_rec = dict(getattr(unreal, '_MT_REVIEW_DYN_REC', {}) or {})\n"
            "with open(%r, 'w', encoding='utf-8') as _mt_f:\n    json.dump(_mt_rec, _mt_f, default=str)\n"
            "{n: len(v) for n, v in _mt_rec.items()}" % path)


def load_record(path, shape):
    """The record the editor wrote (record_script) to `path`, checked against the shape its reply gave ({mesh: number
    of samples}); the file is removed once read (samples.json keeps what a later run reads). RuntimeError when the
    file is not the record the reply describes."""
    if not isinstance(shape, dict):
        raise RuntimeError('the editor did not write the review record to %s: %r' % (path, shape))
    with open(path, encoding='utf-8') as f:
        record = json.load(f)
    got = {n: len(v) for n, v in record.items()}
    if got != shape:
        raise RuntimeError('the review record %s holds %s, the editor wrote %s' % (path, got, shape))
    os.remove(path)
    return record


def read_record(ops, out_dir):
    """The driver's per-frame record ({mesh: samples}), from the editor through a file in the capture directory (the
    name stays in the body: a module constant or default would be read by the retarget stage's key, which reaches
    this module's top level)."""
    path = os.path.join(out_dir, '_dyn_record.json').replace('\\', '/')
    return load_record(path, ops.py(record_script(path), timeout=900))


def dynamics_verdict(applied, record, spec, dyn, frames):
    """Whether every body meant to simulate did, on every output frame: its own post-process instance at full alpha
    and its grip as asked, no instance replaced on an output frame (a re-initialised one starts at the ABP's defaults:
    the rig inert; the driver records replacements and new actors only from frame 0, the pre-roll may set up freely),
    and a dynamics sample (the rig's witness curves) for every output frame 0 .. frames - 1. An empty record fails."""
    if 'error' in applied:
        return False
    for m, s in spec.items():
        if not hem_ok(applied.get(m) or {}, s.get('hem'), record.get(m.split('.')[0]), frames):
            return False
    for m in dyn:
        a = applied.get(m) or {}
        if not a.get('instance') or abs((a.get('alpha') or 0) - 1.0) > 1e-6 or a.get('reinit'):
            return False
        if spec[m]['grip_alpha'] is not None and a.get('grip_alpha') != spec[m]['grip_alpha']:
            return False
        if not turn_ok(a, spec[m].get('cloth'), frames) or not ride_ok(a, spec[m].get('cloth'), frames):
            return False
        if not collision_ok(a, spec[m].get('cloth')):
            return False
        name = m.split('.')[0]
        if not yield_ok(a, spec[m].get('cloth'), record.get(name), frames):
            return False
        have = {s['k'] for s in record.get(name, []) if s.get('curves')}
        if not set(range(frames)) <= have:
            return False
    return True


def strap_config_reach(given, has_duplicate):
    """A --strap-config applies to the bodies rendered with their strap cloth duplicate and the drive's cloth set-up
    (has_duplicate: {body: bool}) and is refused only when no body of the take has one (a rung that reaches no strap
    must not be recorded as run)."""
    if given and not any(has_duplicate.values()):
        raise SystemExit('--strap-config needs a body rendered with its strap cloth duplicate and the drive\'s cloth '
                         'set-up (strap_cloth.py --enable; not --no-dynamics / --stock-cloth); none of %s is'
                         % sorted(has_duplicate))
    return sorted(b for b, on in has_duplicate.items() if on) if given else []


def strap_config_run(given, rec):
    """{asset: settings} the straps of a strap cloth record take for this run: --strap-config's JSON when given (it
    replaces the profile's secondary.strap_cloth.config whole), else the profile's; None for neither."""
    import strap_cloth
    cfg = json.loads(given) if given else strap_cloth.config_of(rec)
    try:
        return strap_cloth.strap_config(cfg, strap_cloth.record_assets(rec))
    except ValueError as e:
        raise SystemExit('%s: %s' % ('--strap-config' if given else 'secondary.strap_cloth.config', e))


def strap_config_verdict(rows, applied):
    """(ok, lines): per body with a strap config, its STRAP_CONFIG lines from the driver's readback in the play world,
    on the first output frame (applied[mesh]['strap_config_state']) and the last (strap_config_state_last: a config
    refresh mid-render puts the asset's values back). Each must hold what was asked; a missing one fails."""
    import strap_cloth
    ok, lines = True, []
    for r in rows:
        want = (r.get('cloth') or {}).get('strap_config')
        if not want:
            continue
        a = applied.get(r['mesh'].split('.')[0]) or {}
        first, last = a.get('strap_config_state'), a.get('strap_config_state_last')
        if first is None or last is None:
            ok = False
            lines.append('STRAP_CONFIG %s FAIL: no readback from the play world (no output frame reached?)'
                         % r['short'])
            continue
        good, more = strap_cloth.config_lines(r['short'], want, first)
        ok, lines = ok and good, lines + ['%s [first frame k=%s]' % (x, first.get('k')) for x in more]
        if last is not first and last != first:
            good, more = strap_cloth.config_lines(r['short'], want, last)
            ok, lines = ok and good, lines + ['%s [last frame k=%s]' % (x, last.get('k')) for x in more]
    return ok, lines


def falloff_run(profile, mesh, strap_cfg, rig='<Hero>'):
    """{asset: anim drive ranges} the profile's secondary.cloth_falloff asks of this run (cloth_falloff.runtime), or
    None. Refused: a falloff painted on another mesh than the one rendered, and a strap config that sets the same
    asset's anim drive (one setter, two values)."""
    import cloth_falloff
    spec = cloth_falloff.spec_of(profile)
    try:
        want = cloth_falloff.runtime(spec)
    except ValueError as e:
        raise SystemExit('secondary.cloth_falloff: %s. Paint it after every reference render of the session: python '
                         'Scripts/cloth_falloff.py --hero %s --paint (a strap rebuild, python Scripts/strap_cloth.py '
                         '--hero %s --build, drops the paint and keeps the asked falloff), or run the whole sequence: '
                         'python Scripts/mt.py review <tag> <batch> <revision> <clip>' % (e, rig, rig))
    if not want:
        return None
    painted = (spec.get('painted') or {}).get('mesh')
    if painted != mesh:
        raise SystemExit('secondary.cloth_falloff is painted on %s, the review renders %s' % (painted, mesh))
    both = sorted(a for a in want if 'anim_drive_stiffness' in ((strap_cfg or {}).get(a) or {}))
    if both:
        raise SystemExit('secondary.cloth_falloff and the strap config both set the anim drive of %s' % both)
    return want


def falloff_verdict(rows, applied):
    """(ok, lines): per body rendered with its strap cloth duplicate, its CLOTH_FALLOFF lines from the driver's
    readback on the first and the last output frame (cloth_falloff.check_lines): an asked range in force over a
    painted map, and no painted map left driving with nothing asked."""
    import cloth_falloff
    ok, lines = True, []
    for r in rows:
        cloth = r.get('cloth') or {}
        want = cloth.get('falloff')
        if not want and not cloth.get('strap_assets'):
            continue
        a = applied.get(r['mesh'].split('.')[0]) or {}
        first, last = a.get('strap_config_state'), a.get('strap_config_state_last')
        if first is None or last is None:
            if want:
                ok = False
                lines.append('CLOTH_FALLOFF %s FAIL: no readback from the play world' % r['short'])
            continue
        for tag, st in (('first', first), ('last', last)):
            good, more = cloth_falloff.check_lines(r['short'], want, st)
            ok = ok and good
            lines += ['%s [%s frame k=%s]' % (x, tag, st.get('k')) for x in more]
            if last == first:
                break
    return ok, lines


def run(args):
    sys.path.insert(0, HERE)
    import dyn_hero
    import editor_ops
    import mocap_retarget as mr
    import quiet_subprocess
    ops = editor_ops.shared()
    rev = '/Game/MT/Mocap/%s/r%d' % (args.batch, args.revision)
    retarget = os.path.join(HERE, 'mocap_retarget.py').replace('\\', '/')
    import strap_cloth
    import garment_hem
    import hair_cloth
    rows = []
    for body in args.bodies:
        h = dyn_hero.resolve(body)
        anim = '%s/%s/%s_%s_Anim' % (rev, h['short'], h['short'], args.clip)
        width = 2.0 * float(ops.py("unreal.load_asset(%r).get_bounds().box_extent.x" % h['mesh']))
        # the hero's own mesh, or its strap cloth duplicate when the profile enables it (off for every hero by
        # default), or its hair cloth duplicate (hair_cloth: refused when enabled and stale; never with the strap's)
        # The hair duplicate only renders with the drive's cloth set-up: without it (the bake-only reference,
        # --stock-cloth) the hair asset would still simulate and collide, hiding the sleeve contact the reference
        # must show; the hero's own mesh draws the sheets as the chain skins them
        mesh = strap_cloth.review_mesh(h)
        try:
            hair = None if (args.no_dynamics or args.stock_cloth) else hair_cloth.rendered(h)
        except ValueError as e:
            raise SystemExit(str(e))
        mesh = hair['mesh'] if hair else mesh
        which, tool = (('hair', 'hair_cloth') if hair else ('strap', 'strap_cloth'))
        if mesh != h['mesh']:
            if not ops.py("unreal.EditorAssetLibrary.does_asset_exist(%r)" % mesh):
                raise SystemExit('%s: secondary.%s renders %s, which does not exist: build it with python '
                                 'Scripts/%s.py --hero %s --build (after the bake, before the reference '
                                 'render), or run the whole sequence: python Scripts/mt.py review <tag> %s %d %s'
                                 % (body, tool, mesh, tool, h['rig'], args.batch, args.revision, args.clip))
            print('%s: rendering the %s cloth duplicate %s at LOD 0 (its cloth is on LOD 0 only)'
                  % (h['short'], which, mesh))
        rows.append({'mesh': mesh, 'animation': anim, 'width': width,
                     'root': h['profile'].get('root_bone', 'root'), 'pp_class': h.get('abp_class'),
                     'grip_alpha': grip_alpha(h),
                     'reset_cm': (h.get('solver_settings') or {}).get('Settings.PositionThresholdForReset'),
                     'props': mr.swing_props(h['profile'], h['profile']['roles']),     # weapon tips in frame
                     'short': h['short'], 'profile': h['profile'], 'rig': h['rig'], 'manifest': h['manifest'],
                     'cloth': cloth_spec(h['profile'], h, not (args.no_dynamics or args.stock_cloth),
                                         json.loads(args.garment) if args.garment else None,
                                         json.loads(args.cloth) if args.cloth else None, args.cloth_ride,
                                         args.ride_limit, args.ride_free, mesh=mesh, hair=bool(hair))})
        # the garment hem corrective (secondary.garment_hem, garment_hem.py --build): drawn in every render of the
        # hero's own mesh, the bake-only reference too (it corrects the skinning, not the dynamics); LOD 0 only
        try:
            hem = garment_hem.spec_for(h)
        except ValueError as e:
            raise SystemExit(str(e))
        # the hair duplicate moves only the hair's polygons (and they are cloth: the offsets never move them), so a
        # hem planned on the hero's own mesh finds its garment there unchanged; the driver refuses an unmatched one
        if hem and mesh != h['mesh'] and not hair:
            raise SystemExit('%s: secondary.garment_hem was planned on %s, the review renders %s'
                             % (body, h['mesh'], mesh))
        rows[-1]['hem'] = hem
        rows[-1]['forced_lod'] = review_lod(mesh != h['mesh'], rows[-1]['cloth']) or (1 if hem else None)
        if mesh != h['mesh'] and not hair:
            # the straps the duplicate draws as cloth: the driver sets their own simulation settings after the
            # garment's (secondary.strap_cloth.config, or --strap-config for this run), and the bone-strap reports
            # leave their chains out (strap_cloth_review.bone_view)
            rec = strap_cloth.enabled_setting(h['profile'])
            rows[-1]['strap_cloth'] = rec
            sc = strap_config_run(args.strap_config, rec)
            if rows[-1]['cloth'] is not None:
                rows[-1]['cloth']['strap_assets'] = strap_cloth.record_assets(rec)
                if sc:
                    rows[-1]['cloth']['strap_config'] = sc
                    for a, c in sorted(sc.items()):
                        print('STRAP_CONFIG %s %s asked %s' % (h['short'], a, json.dumps(c, sort_keys=True)))
                fo = falloff_run(h['profile'], mesh, sc, h['rig'])
                if fo:
                    rows[-1]['cloth']['falloff'] = fo
                    for a, c in sorted(fo.items()):
                        print('CLOTH_FALLOFF %s %s asked %s' % (h['short'], a, json.dumps(c, sort_keys=True)))
            else:
                import cloth_falloff
                if cloth_falloff.falloff_painted(h['profile']) == mesh:
                    # the painted maps under the assets' authored anim drive [0, 1] would drive at full, unchecked
                    raise SystemExit('%s: secondary.cloth_falloff is painted on %s; a run without the drive\'s cloth '
                                     'set-up (--no-dynamics / --stock-cloth) cannot render it: a reference render '
                                     'comes before the paint. Rebuild the strap cloth, which drops the paint and keeps '
                                     'the asked falloff (python Scripts/strap_cloth.py --hero %s --build), render this '
                                     'again, then paint (python Scripts/cloth_falloff.py --hero %s --paint); or run the '
                                     'whole sequence: python Scripts/mt.py review <tag> %s %d %s'
                                     % (body, mesh, h['rig'], h['rig'], args.batch, args.revision, args.clip))
        if hair:
            # the hair cloth (hair_cloth): its own settings after the garment's, through the strap config's channel
            # (set per asset, read back on the first and last output frame, strap_config_verdict), the anim drive
            # among them; its chains stay in every bone report (they still simulate: the cloth follows them)
            rows[-1]['hair_cloth'] = hair
            if rows[-1]['cloth'] is not None:
                sc = dict(rows[-1]['cloth'].get('strap_config') or {})
                sc[hair['asset']] = hair['config']
                rows[-1]['cloth']['strap_config'] = sc
                print('HAIR_CLOTH %s %s asked %s' % (h['short'], hair['asset'], json.dumps(hair['config'],
                                                                                          sort_keys=True)))
        if args.cloth_particles and rows[-1]['cloth'] and h['profile'].get('stock', {}).get('clothing_assets'):
            rows[-1]['cloth_bodies'] = cloth_bodies(h)
        stock = rows[-1]['cloth'] is None
        if not stock or mesh.startswith('/Game/MT/'):
            # the bodies as a collision source, or as the clothing assets' own bone-mapped physics asset
            # (secondary.cloth_collision.assets, --cloth-collision): planned from the mesh's readback, set on the
            # loaded mesh for this run only and restored after it. A run without the drive's cloth set-up (the bake
            # alone, --stock-cloth) on a project-owned mesh gets each asset's pre-build physics asset back: the
            # engine's cloth as before the build, never the experiment's bodies
            back = ops.py("__import__('json').loads(unreal.HeroDynamicsTools.cloth_collision_bodies("
                          "unreal.load_asset(%r)))" % mesh, timeout=300)
            if not (back or {}).get('ok'):
                raise SystemExit('%s: no cloth collision readback for %s (rebuild the plugin with '
                                 'ClothCollisionBodies): %s' % (body, mesh, back))
            if hair:
                bad = hair_cloth.collision_gaps(back, hair)
                if bad:
                    raise SystemExit('%s: the hair cloth does not collide as built: %s (rebuild: python '
                                     'Scripts/hair_cloth.py --hero %s --build)' % (body, '; '.join(bad), h['rig']))
            before = ((rows[-1].get('strap_cloth') or {}).get('collision') or {}).get('before')
            plan, changes, restore = collision_plan(
                h['profile'], {'collision_asset': h['cloth_collision_asset']} if stock else rows[-1]['cloth'], back,
                mesh, h['cloth_collision_asset'], before, 'source' if stock else args.cloth_collision,
                exclude=[hair['asset']] if hair else ())
            if not stock:
                rows[-1]['cloth']['collision'] = plan
            rows[-1]['collision_changes'], rows[-1]['collision_restore'] = changes, restore
            import dyn_behaviours
            for line in ([] if stock else dyn_behaviours.cloth_collision_lines(h['short'], plan, back)):
                print(line)
            if changes:
                print('CLOTH_COLLISION %s: for this run %s' % (h['short'], json.dumps(changes, sort_keys=True)))
        for line in turn_lines(h['short'], rows[-1]['cloth']) + ride_lines(h['short'], rows[-1]['cloth']):
            print(line)
    strap_config_reach(args.strap_config, {r['short']: 'strap_cloth' in r and r['cloth'] is not None for r in rows})
    for r in rows:
        if args.no_dynamics or not r['pp_class']:
            continue
        # the rig in the editor must be the one the sources describe, and its rigid-hub attachments (what the
        # clearance leaves out) the ones the shared rule gives over the skeleton's parents (built_hub)
        bones = sorted({b for c in r['profile'].get('chains', []) for b in c['bones']})
        paths = ops.py("{b: [str(n) for n in unreal.AnimationLibrary.find_bone_path_to_root(unreal.load_asset(%r), b)]"
                       " for b in %r}" % (r['animation'], bones)) if bones else {}
        build = json.load(open(r['manifest'])) if os.path.isfile(r['manifest']) else None
        r['hub'] = built_hub(r['profile'], {b: _parent_on_path(b, p) for b, p in (paths or {}).items()}, build,
                             r['rig'], r['pp_class'])
    # each body's own dynamics on top of the clip (#70): the straps clear the legs only when they simulate
    dyn = {} if args.no_dynamics else {r['mesh'].split('.')[0]: {'pp_class': r['pp_class'], 'alpha': 1.0}
                                       for r in rows if r['pp_class']}
    # what the driver sets and records per body: the dynamics (none for the bake alone), the mesh cloth's setup, and
    # the bones the clearance needs plus the cloth's penetration, every rendered frame
    spec = {r['mesh'].split('.')[0]: {'pp_class': None if args.no_dynamics else r['pp_class'], 'alpha': 1.0,
                                      'grip_alpha': r['grip_alpha'], 'forced_lod': r.get('forced_lod'),
                                      # and those the plate yield reads, so the measure can read its angle back
                                      'bones': with_hair_bones(with_hem_bones(with_yield_bones(
                                          sampled_bones(r['profile'], r['props']), r['cloth']), r.get('hem')),
                                          r.get('hair_cloth')),
                                      'cloth': r['cloth'], 'hem': r.get('hem'),
                                      'pen': pen_spec(r['profile'], args.cloth_particles,
                                                      bool(r.get('hair_cloth')))} for r in rows}
    seconds = ops.py("unreal.AnimationLibrary.get_sequence_length(unreal.load_asset(%r))" % rows[0]['animation'])
    frames = review_frames(float(seconds), args.fps)
    preroll = int(round(args.preroll * args.fps))
    # under the project the editor runs (mrq_render renders nowhere else), which is this checkout unless the script
    # runs from another worktree of it
    root = os.path.normpath(ops.py("unreal.Paths.convert_relative_path_to_full(unreal.Paths.project_dir())"))
    # each body's bake as saved: a bake-only reference must be of this one (reference_mismatch); a bake with unsaved
    # changes renders from memory, so it has no identity here and no reference is comparable to it
    dirty = ops.py("[str(p.get_name()) for p in unreal.EditorLoadingAndSavingUtils.get_dirty_content_packages()]")
    if not isinstance(dirty, list):
        raise SystemExit('the editor did not list its unsaved packages: %r' % (dirty,))
    for r in rows:
        r['bake_id'], r['bake_unread'] = bake_identity(root, r['animation'], dirty)
        if r['bake_unread']:
            print('WARNING %s: the bake cannot be identified: %s' % (r['short'], r['bake_unread']))
    if not (args.no_dynamics or args.stock_cloth):
        # a smoothed plate yield reads the whole take ahead of the render, from its bake-only samples (yield_tracks);
        # the spec above holds the same cloth dicts, so the driver gets the track
        for line in yield_tracks(rows, bake_only_samples(root, args), args, frames):
            print(line)
    # what the review makes in the revision folder (each body's lead-in, the sequence) on the revision's package
    # record before it is written, so the next intake clears and remakes it (asset_pipeline.claim_folder)
    import asset_pipeline
    import mocap_intake
    import mocap_receive
    seq = review_sequence(rev, args.clip)
    asset_pipeline.add_owned(mocap_intake.assets_path(mocap_receive.OUT_ROOT, args.batch, args.revision), rev,
                             [lead_in_path(r['animation']) for r in rows] + [seq])
    plan = lineup(rows, frames, args.fps, ops, retarget, preroll)
    for line in ([] if args.no_dynamics else lead_in_reset_warnings(rows, plan['clips'])):
        print('WARNING ' + line)
    authored = ops.run_file(os.path.join(HERE, 'mocap_review.py').replace('\\', '/'), MOCAP_REVIEW_ACTION='author',
                            SEQ=seq, CLIPS=plan['clips'], FRAMES=frames, FPS=args.fps, CAMERA=plan['camera'],
                            PREROLL=preroll)
    want = sorted(r['animation'] + '.' + r['animation'].rsplit('/', 1)[1] for r in rows)
    if authored.get('error') or sorted(authored['animations']) != want:
        raise SystemExit('review sequence did not verify: %s' % authored)
    print(json.dumps({'separation': plan['separation'], 'camera_distance': plan['camera']['distance'],
                      'lead_in': {r['short']: {'v0_cm_s': [round(v, 2) for v in c['v0']],
                                               'readback': next((g for g in authored.get('lead_ins', [])
                                                                 if c['lead_in'] and g['path'] == c['lead_in']['path']),
                                                                None)}
                                  for r, c in zip(rows, plan['clips'])}}, default=str))
    out_dir = os.path.join(root, 'captures', 'mocap', '%s_r%d_%s_review%s%s'
                           % (args.batch, args.revision, args.clip,
                              '_nodyn' if args.no_dynamics else '_stockcloth' if args.stock_cloth else '',
                              '_' + args.tag if args.tag else ''))
    os.makedirs(out_dir, exist_ok=True)
    # always armed: besides the dynamics it hides the level's props for the render (backdrop), in the PIE world only
    driver = os.path.join(HERE, 'mocap_review_dynamics.py').replace('\\', '/')
    ops.py("unreal._MT_REVIEW_DYN_CFG = %r\nunreal._MT_REVIEW_DYN_APPLIED = {}\nunreal._MT_REVIEW_DYN_REC = {}" % spec)
    started, ok = time.time(), False
    try:
        for r in rows:            # the run's cloth collision path on the loaded mesh (collision_plan), before PIE
            set_physics_assets(ops, r['mesh'], r.get('collision_changes'))
        ops.py("import importlib, sys\nsys.path.insert(0, r'%s/Scripts')\n"
               "importlib.reload(importlib.import_module('mrq_render')).render_shot(%r, %r, r'%s', 0, %d, "
               "driver_path=%r, job_name='MT_MocapReview', resolution=(1920, 1080), quality=%r)"
               % (REPO, LEVEL, seq, out_dir, frames, driver, dict(QUALITY, warmup_from_cut=preroll > 0)))
        while time.time() - started < 1800:
            time.sleep(5.0)
            done, success = ops.py("[getattr(unreal, '_MT_RENDER_DONE', None), "
                                   "getattr(unreal, '_MT_RENDER_SUCCESS', None)]", timeout=60)
            if done is True:
                ok = success is True
                break
    finally:
        try:
            ops.py("q = unreal.get_editor_subsystem(unreal.MoviePipelineQueueSubsystem)\nex = q.get_active_executor()\n"
                   "ex and ex == getattr(unreal, '_MT_EXECUTOR', None) and q.is_rendering() and ex.cancel_all_jobs()",
                   timeout=60)
            applied = ops.py("h = getattr(unreal, '_MT_REVIEW_DYN_HANDLE', None)\n"
                             "h is not None and unreal.unregister_slate_pre_tick_callback(h)\n"
                             "unreal._MT_REVIEW_DYN_HANDLE = None\n"
                             "dict(getattr(unreal, '_MT_REVIEW_DYN_APPLIED', {}) or {})", timeout=60) or {}
            # a render that ended any way leaves the engine's time as a play world needs it (#78)
            restored = ops.py("import importlib, sys\nsys.path.insert(0, r'%s/Scripts')\n"
                              "importlib.import_module('mrq_render').reset_engine_time('review render')" % REPO,
                              timeout=60)
            if restored and restored.get('changed'):
                print(json.dumps({'engine_time_restored': restored}))
        finally:
            restore_physics_assets(ops, rows)     # whatever failed above: the loaded meshes go back
    # every body meant to simulate did, at full alpha, with its own post-process instance, and its grip as asked, and
    # that instance ran the whole render (a re-initialised one starts at the ABP's defaults: the rig inert)
    record = read_record(ops, out_dir)
    dyn_ok = dynamics_verdict(applied, record, spec, dyn, frames)
    strap_ok, strap_lines = strap_config_verdict(rows, applied)      # the straps' settings as the running cloth reads
    for line in strap_lines:
        print(line)
    fall_ok, fall_lines = falloff_verdict(rows, applied)             # the anim drive falloff as the running cloth reads
    for line in fall_lines:
        print(line)
    dyn_ok = dyn_ok and strap_ok and fall_ok
    for r in rows:
        got = applied.get(r['mesh'].split('.')[0]) or {}
        for line in turn_lines(r['short'], r['cloth'], got) + ride_lines(r['short'], r['cloth'], got):
            print(line)
        # what the driver did in the play world, from the mesh's readback there
        for line in (got.get('cloth_collision') or {}).get('lines') or []:
            print(line + ' (render)')
        for line in yield_lines(r['short'], r['cloth'], record.get(r['mesh'].split('.')[0])):
            print(line)
        for line in hem_lines(r['short'], r.get('hem'), record.get(r['mesh'].split('.')[0]), got):
            print(line)
    invalid = measure_dynamics(rows, record, out_dir, args)     # bodies with too many rig-restart frames to score
    pngs = sorted(f for f in os.listdir(out_dir) if f.startswith('frame_') and f.endswith('.png'))
    ok = ok and len(pngs) == frames and dyn_ok and not invalid
    print(json.dumps({'render_ok': ok, 'frames': len(pngs), 'requested': frames, 'out_dir': out_dir,
                      'dynamics': applied, 'dynamics_ok': dyn_ok, 'invalid_rig_restarts': invalid}, default=str))
    if not ok:
        return 1
    mp4 = os.path.join(out_dir, 'review_%s_%s.mp4' % (args.batch, args.clip))
    first = int(pngs[0][len('frame_'):-len('.png')])
    quiet_subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-framerate', str(args.fps), '-start_number',
                          str(first), '-i', os.path.join(out_dir, 'frame_%04d.png'), '-c:v', 'libx264',
                          '-pix_fmt', 'yuv420p', '-crf', '16', mp4], check=True)
    print('MP4 ' + mp4)
    return 0


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('batch')
    p.add_argument('revision', type=int)
    p.add_argument('clip')
    p.add_argument('--bodies', nargs='+', default=None,
                   help='the bodies in the lineup, left to right (default: the batch config\'s "bodies", mocap_cast)')
    p.add_argument('--fps', type=int, default=30)
    p.add_argument('--no-dynamics', action='store_true', help='the bake alone: the proven-OFF of the straps (#70)')
    p.add_argument('--cloth-particles', action='store_true',
                   help='also record every cloth particle\'s animated position and max distance each frame and report '
                        'where collision and max distance cannot both hold (feasibility); large samples.json')
    p.add_argument('--stock-cloth', action='store_true',
                   help='dynamics on, but the mesh cloth left as the engine runs it (no collision source or garment)')
    p.add_argument('--garment', help='JSON of garment settings overriding the hero\'s, for an experiment '
                                     '(e.g. {"max_distance_scale": 0.5}); never part of the shipped setup')
    p.add_argument('--cloth', help='JSON overriding the mesh cloth\'s collision set-up, for an experiment: "source" '
                                   '(the hero\'s cloth collision bodies), "ccd", "substeps", "flare" (false: the belt '
                                   'as authored, without the profile\'s secondary.belt_flare), "plate_turn" (degrees: '
                                   'the plate turned forward about its hinge, and with it the garment edge under it, '
                                   'cloth_belt; 0: neither turned nor flared), "cloth_turn" (degrees: the garment\'s '
                                   'own angle, 0 for the garment as authored), "bend" ("vertical" or "plane"); never '
                                   'part of the shipped setup')
    p.add_argument('--strap-config', help='JSON of the strap cloth assets\' own simulation settings for this run, '
                                          'replacing the profile\'s secondary.strap_cloth.config (a ladder rung; '
                                          'strap_cloth.STRAP_CONFIG_KEYS, and "per_asset": {asset: keys} for one '
                                          'strap): set on each strap\'s cloth after the garment, read back from the '
                                          'running cloth (STRAP_CONFIG lines); refused when no body renders its '
                                          'strap cloth duplicate')
    p.add_argument('--cloth-ride', help='which clothing assets ride the collision bodies\' surface for this run, '
                                        'replacing the profile\'s secondary.cloth_ride: "all", "none" or asset names '
                                        'separated by commas (UHeroDynamicsTools.SetClothSurfaceRide)')
    p.add_argument('--ride-limit', help='the cloth ride\'s held-row limit for this run, replacing the profile\'s '
                                        'secondary.cloth_ride.held_limit: JSON {"speed_cm_s", "accel_cm_s2", '
                                        '"floor_cm", "anticipate"} or "none" (UHeroDynamicsTools.'
                                        'SetClothSurfaceRideLimit); read back, the render fails when not in force')
    p.add_argument('--ride-free', choices=['on', 'off'],
                   help='whether the cloth ride pushes the free particles\' targets too for this run ("off": the held '
                        'rows only), replacing the profile\'s secondary.cloth_ride.push_free '
                        '(UHeroDynamicsTools.SetClothSurfaceRideFree); read back')
    p.add_argument('--cloth-collision', choices=list(CLOTH_COLLISION_PATHS),
                   help='how the mesh cloth meets the hero\'s cloth collision bodies for this run, replacing the '
                        'profile\'s secondary.cloth_collision.assets: "asset" (every clothing asset of a project-owned '
                        'mesh through the bodies as its own bone-mapped physics asset, no collision source) or "source" '
                        '(the collision source alone); a licensed mesh always takes the source')
    p.add_argument('--preroll', type=float, default=PREROLL_S,
                   help='seconds evaluated before frame 0, not output, so the simulations start in motion (0: none)')
    p.add_argument('--tag', type=_tag, help='an experiment\'s own render directory: <...>_review[_nodyn|_stockcloth]_<tag>, '
                                            'so it never replaces the review it is compared with')
    args = p.parse_args(argv)
    sys.path.insert(0, HERE)
    import mocap_cast
    args.bodies = mocap_cast.resolve(args.bodies, args.batch)
    return run(args)


def _tag(text):
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,40}', text):
        raise argparse.ArgumentTypeError('a tag is letters, digits, _ or -, at most 41: %r' % text)
    return text


if __name__ == '__main__' and 'MOCAP_REVIEW_ACTION' not in globals():
    sys.exit(main())
