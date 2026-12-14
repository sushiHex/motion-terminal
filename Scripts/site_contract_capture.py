"""Capture the Template's four states on one pawn, with its contract variables read on every rendered frame.

    python Scripts/site_contract_capture.py --hero ParagonAurora            # editor up (Scripts/editor_session.py start)
    python Scripts/site_contract_capture.py --hero Manny                    # the Template's own pawn (BP_MT_TestPawn)
    python Scripts/site_contract_capture.py --cut-only --hero ParagonAurora  # re-cut an existing render, no editor
    python Scripts/site_contract_capture.py --restore-stage                  # leave an open stage as it is on disk

One MRQ-over-PIE render on the plain army stage (Lvl_MT_Army + its live-driver sequence Seq_Army, 60 fps), driven by
pie_site_contract_drive.py on site_contract.SCHEDULE: idle, a run, upper-body attacks over the run, a stop, a jump.
Raw frames and the per-frame record land in captures/site-contract/_raw/<subject>/; then each state that the graph
itself confirms (site_contract.qualifies) is cut into captures/site-contract/<subject>/<state>/:

    still.png       the frame the tab's numbers come from (stable on both neighbours)
    loop.mp4        a seamless loop (idle, locomotion, action) or the clip played once (airborne), 60 fps master,
                    cropped 4:3 around the pawn
    contract.json   every rendered row of the cut, as read (values, state, slot weight, movement source)
    site.json       the strings a page may show (site_contract.site_record): the still's, and the loop's at 30 fps,
                    i.e. every other row from the loop's first; a web encode must keep exactly those frames
                    (select every other frame from the first, then 30 fps), never resample by time

and captures/site-contract/<subject>/report.json says, per state, whether it was captured and if not, why. The exit
status is 0 only when every requested state was captured. Nothing here writes outside captures/ (git-ignored).
"""
import argparse
import json
import os
import shutil
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import dyn_heat  # noqa: E402
import quiet_subprocess  # noqa: E402
import site_contract as sc  # noqa: E402
import site_motion as sm  # noqa: E402

STAGE = '/Game/MT/Army/Lvl_MT_Army'
SEQUENCE = '/Game/MT/Army/Seq_Army'          # 60 fps, 0..1600, one spawnable camera with no track (shot_seq_author)
DRIVER = os.path.join(HERE, 'pie_site_contract_drive.py').replace('\\', '/')
RECORD = 'contract_frames.json'
TEMPLATE_PAWN = '/Game/MT/BP_MT_TestPawn.BP_MT_TestPawn_C'
TEMPLATE_HEIGHT_CM = 180.0                   # SK_Mannequin, standing
# Sharp frames for a still: no motion blur, no depth of field, 8 spatial samples of one instant (mocap_review.QUALITY).
QUALITY = {'cvars': {'r.MotionBlurQuality': 0, 'r.DepthOfFieldQuality': 0}, 'aa': (8, 1)}
EXPOSURE = 1.25                              # pie_dynamics_drive's locked exposure for this stage
TIMEOUT_S = 2400
STALL_S, FIRST_FRAME_S = 300, 900
CROP = 'crop=ih*4/3:ih'                      # 4:3 around the centred pawn


HEM_SHARE = 0.2          # the free end of a garment: the fifth of its moving vertices with the largest reach (as review)


def subject(name, dynamics=True):
    """The pawn to drive: 'Manny' is the Template's own pawn; any other name is an onboarded hero (dyn_hero), with
    what the driver needs to show and measure its secondary motion: the mesh cloth's set-up (mocap_review.cloth_spec:
    the same spec the mocap review renders with, applied by the same mt_drive.apply_cloth_spec), each dynamics part's
    tip, the body bones the reference pawn must match, and the points that must stay in frame."""
    if name.lower() in ('manny', 'template'):
        return {'name': 'Manny', 'pawn_class': TEMPLATE_PAWN, 'pp_class': None, 'height_cm': TEMPLATE_HEIGHT_CM,
                'forced_lod': None, 'cloth': None, 'tips': {}, 'ctrl': [], 'props': [], 'extent_bones': [],
                'mesh': None, 'own_bodies': []}
    import dyn_behaviours
    import dyn_hero
    import mocap_retarget
    import mocap_review
    h = dyn_hero.resolve(name)
    prof = h['profile']
    roles = prof.get('roles') or {}
    spine = roles.get('spine') or []
    return {'name': h['short'], 'rig': h['rig'], 'pawn_class': h['pawn_class'],
            'pp_class': h['abp_class'] if dynamics else None,
            'height_cm': float((prof.get('scale') or {}).get('height_cm') or TEMPLATE_HEIGHT_CM),
            # LOD0 (forced LOD 1): the heroes' mesh cloth is skinned at LOD 0-2 only (pie_dynamics_drive)
            'forced_lod': 1,
            'mesh': h['mesh'],
            # the hero's own mesh: settings accepted on the strap cloth duplicate alone do not reach it
            'cloth': mocap_review.cloth_spec(prof, h, dynamics, mesh=h['mesh']),
            'own_bodies': dyn_behaviours.cloth_own_bodies(prof),
            'hem_share': HEM_SHARE,
            'tips': {p['id']: p['tip'] for p in ((prof.get('secondary') or {}).get('parts') or [])},
            # the body bones outside every chain (pie_dynamics_drive CONTROL_BONES): the two pawns must agree on these
            'ctrl': [b for b in (roles.get('pelvis'), spine[-1] if spine else None, roles.get('head'),
                                 roles.get('thigh_l'), roles.get('thigh_r'), roles.get('calf_l'), roles.get('calf_r'),
                                 roles.get('foot_l'), roles.get('foot_r'), roles.get('hand_r')) if b],
            # what must stay in frame besides the body's centre: the held weapon's capsule ends and the extremities
            'props': [{'bone': p['bone'], 'a': p['a'], 'b': p['b']}
                      for p in mocap_retarget.swing_props(prof, roles)],
            'extent_bones': [b for b in (roles.get('head'), roles.get('hand_l'), roles.get('hand_r'),
                                         roles.get('foot_l'), roles.get('foot_r')) if b]}


def config(subj, run_cm_s=sc.RUN_CM_S, launch_cm_s=sc.LAUNCH_CM_S, prior=None, heat=False):
    """The driver's config. `prior`: an earlier record of this subject; its measured extents size the camera's reach
    above the head (site_contract.reach), else the held prop's length does. heat: the heatmap take (the simulated
    pawn tinted by its distance from the reference, dyn_heat)."""
    apex = sc.apex_cm(launch_cm_s)
    rows = [r for r in (prior or {}).get('rows') or [] if r.get('extent')]
    reach = sc.reach(subj.get('props'), rows, subj['height_cm'], apex)
    cam = sc.camera(subj['height_cm'], apex=apex, reach_cm=reach, at=(sc.START_X_CM, 0.0))
    return {'subject': subj['name'], 'pawn_class': subj['pawn_class'], 'pp_class': subj['pp_class'],
            'forced_lod': subj['forced_lod'], 'camera': cam, 'exposure': EXPOSURE, 'height_cm': subj['height_cm'],
            'run_cm_s': float(run_cm_s), 'launch_cm_s': float(launch_cm_s),
            'reach_from': 'measured' if rows else ('prop' if subj.get('props') else 'none'),
            'start': [sc.START_X_CM, 0.0], 'ref_lane_y': sc.REF_LANE_Y_CM if subj['pp_class'] else None,
            'cloth': subj.get('cloth'), 'hem_share': subj.get('hem_share', HEM_SHARE), 'tips': subj.get('tips') or {},
            'ctrl': subj.get('ctrl') or [], 'props': subj.get('props') or [],
            'extent_bones': subj.get('extent_bones') or [], 'heat': bool(heat)}


def collision_plan(ops, subj):
    """The mesh cloth's collision plan for this run (dyn_behaviours.cloth_collision_plan over the mesh's own readback,
    as mocap_review plans it), added to the cloth spec. A plan that needs the mesh changed for the run (its clothing
    assets colliding through their own bodies, a project-owned mesh) is refused: the contract take never edits an
    asset. A subject without cloth: nothing."""
    cloth = subj.get('cloth')
    if not cloth or not subj.get('mesh'):
        return None
    import dyn_behaviours
    back = ops.py("__import__('json').loads(unreal.HeroDynamicsTools.cloth_collision_bodies("
                  "unreal.load_asset(%r)))" % subj['mesh'], timeout=300)
    if not (back or {}).get('ok'):
        raise SystemExit('%s: no cloth collision readback for %s: %s' % (subj['name'], subj['mesh'], back))
    plan = dyn_behaviours.cloth_collision_plan(subj.get('own_bodies') or [], [a['name'] for a in back['assets']],
                                               subj['mesh'], cloth.get('collision_asset') is not None)
    if plan['own']:
        raise SystemExit('%s: the cloth collision plan has %s collide through their own bodies, which changes the mesh '
                         'for the run; the contract take does not edit assets' % (subj['name'], plan['own']))
    for line in dyn_behaviours.cloth_collision_lines(subj['name'], plan, back):
        print(line)
    cloth['collision'] = plan
    return plan


# --- editor side (render) --------------------------------------------------------------------------------------------

def render(cfg, raw_dir, resolution, subj=None):
    import editor_ops
    from editor_session import gpu_free_mb
    ops = editor_ops.shared()
    if cfg['pp_class'] and not ops.py('unreal.load_class(None, %r) is not None' % cfg['pp_class']):
        raise SystemExit('%s does not load: build the dynamics ABP (dynamics_graph.py --hero ...) or pass --no-dynamics'
                         % cfg['pp_class'])
    if subj is not None and subj.get('cloth'):
        collision_plan(ops, subj)
        cfg['cloth'] = subj['cloth']
    frames = sc.total_frames()
    os.makedirs(raw_dir, exist_ok=True)
    stale = os.path.join(raw_dir, RECORD)
    if os.path.exists(stale):
        os.remove(stale)                     # render_shot clears frames and transcripts, not a JSON record
    ops.reset_level(STAGE)
    ok, why = False, None
    try:
        placed = ops.run_file(DRIVER, timeout=600, SC_ACTION='place', SC_CONFIG=cfg)     # refuses a pawn with no mesh
        print(json.dumps({'placed': placed, 'camera': cfg['camera']}))
        ops.py('unreal._MT_SITE_CONTRACT_CFG = %r' % cfg)
        ops.py("import importlib, sys\nsys.path.insert(0, r'%s/Scripts')\n"
               "importlib.reload(importlib.import_module('mrq_render')).render_shot(%r, %r, r'%s', 0, %d, "
               "driver_path=%r, job_name='MT_SiteContract', resolution=%r, quality=%r)"
               % (REPO.replace('\\', '/'), STAGE, SEQUENCE, raw_dir, frames, DRIVER, tuple(resolution), QUALITY))
        started = progressed = time.time()
        landed = 0
        while time.time() - started < TIMEOUT_S:
            time.sleep(5.0)
            now = sum(1 for e in os.scandir(raw_dir) if e.name.startswith('frame_') and e.stat().st_mtime >= started)
            if now > landed:
                landed, progressed = now, time.time()
            free = gpu_free_mb()
            if free is not None and free < 1500:
                why = 'GPU free %d MB < 1500 MB' % free
                break
            if time.time() - progressed > (STALL_S if landed else FIRST_FRAME_S):
                why = 'no new frame in %d s (%d landed)' % (time.time() - progressed, landed)
                break
            done, success = ops.py("[getattr(unreal, '_MT_RENDER_DONE', None), "
                                   "getattr(unreal, '_MT_RENDER_SUCCESS', None)]", timeout=60)
            if done is True:
                ok = success is True
                why = None if ok else 'MRQ reported failure'
                break
        else:
            why = 'timed out after %d s' % TIMEOUT_S
    finally:
        try:
            ops.py("q = unreal.get_editor_subsystem(unreal.MoviePipelineQueueSubsystem)\nex = q.get_active_executor()\n"
                   "ex and ex == getattr(unreal, '_MT_EXECUTOR', None) and q.is_rendering() and ex.cancel_all_jobs()",
                   timeout=60)
            ops.py("import importlib, sys\nsys.path.insert(0, r'%s/Scripts')\n"
                   "importlib.import_module('mrq_render').reset_engine_time('site contract render')"
                   % REPO.replace('\\', '/'), timeout=60)
        finally:
            cleared = ops.run_file(DRIVER, timeout=600, SC_ACTION='clear', SC_CONFIG=cfg)
            print(json.dumps({'cleared': cleared, 'restored': restore_stage(ops)}))
    if ok:        # a finished render is not a take: the driver can have stopped on an error while MRQ ran on
        problem = sc.record_problem(read_record(raw_dir))
        if problem:
            ok, why = False, problem
    print(json.dumps({'render_ok': ok, 'why': why, 'requested': frames}))
    return ok


def restore_stage(ops=None):
    """Leave the stage as it is on disk: the take's actors removed and no unsaved change. The stage was reloaded clean
    (discarding) before `place`, so whatever is unsaved in it now is the take's own; it is reloaded discarding again,
    never saved with the take's actors in it. Returns the dirty map and content packages left (empty when clean).
    Safe on its own against an open editor (`--restore-stage`)."""
    if ops is None:
        import editor_ops
        ops = editor_ops.shared()
    left = ops.py("[a.get_actor_label() for a in unreal.get_editor_subsystem(unreal.EditorActorSubsystem)"
                  ".get_all_level_actors() if unreal.Name(%r) in a.tags]" % sc.LABEL)
    if ops.current_level() == STAGE and (left or ops.py(
            "bool(unreal.EditorLoadingAndSavingUtils.get_dirty_map_packages())")):
        ops.reset_level(STAGE)
    return {'take_actors_found': left or [], 'dirty': ops.py(
        "[p.get_name() for p in unreal.EditorLoadingAndSavingUtils.get_dirty_map_packages()] + "
        "[p.get_name() for p in unreal.EditorLoadingAndSavingUtils.get_dirty_content_packages()]")}


# --- host side (cut) -------------------------------------------------------------------------------------------------

def frame_names(raw_dir):
    return sorted(f for f in os.listdir(raw_dir) if f.startswith('frame_') and f.endswith('.png'))


def read_record(raw_dir):
    """The driver's record as written, or None when there is none (or it is unreadable)."""
    try:
        with open(os.path.join(raw_dir, RECORD), encoding='utf-8') as fh:
            return json.load(fh)
    except (OSError, ValueError):
        return None


def load_record(raw_dir, names):
    """The driver's record, refused unless it is final, error-free and names every rendered frame."""
    with open(os.path.join(raw_dir, RECORD), encoding='utf-8') as fh:
        rec = json.load(fh)
    problem = sc.record_problem(rec)
    if problem:
        raise SystemExit(problem)
    # Row n is drawn over names[n], so the files must be exactly frame_0000..frame_<total-1>: a missing or extra file
    # would shift every later number onto another image.
    want = ['frame_%04d.png' % n for n in range(int(rec.get('total') or 0))]
    if not want or names != want:
        extra, gone = sorted(set(names) - set(want)), sorted(set(want) - set(names))
        raise SystemExit('the rendered files are not frame_0000..frame_%04d (the record\'s %s frames): missing %s, '
                         'unexpected %s' % (len(want) - 1, rec.get('total'), gone[:5], extra[:5]))
    by = sc.rendered(rec['rows'])
    missing = [n for n in range(len(names)) if n not in by]
    if missing:
        raise SystemExit('%d rendered frames have no row (first %s): the numbers could not be traced' %
                         (len(missing), missing[:5]))
    return rec


def gray(raw_dir, names, lo, hi, w=320, h=240):
    """Frames lo..hi as small grayscale arrays, cropped like the delivery (loop_cut's reader)."""
    import numpy as np
    raw = quiet_subprocess.run(['ffmpeg', '-loglevel', 'error', '-framerate', str(sc.FPS), '-start_number',
                                names[lo][len('frame_'):-len('.png')], '-i', os.path.join(raw_dir, 'frame_%04d.png'),
                                '-frames:v', str(hi - lo + 1), '-vf', '%s,scale=%d:%d,format=gray' % (CROP, w, h),
                                '-f', 'rawvideo', '-'], capture_output=True, check=True).stdout
    return np.frombuffer(raw, np.uint8).reshape(-1, h, w).astype(np.float32)


def encode(raw_dir, names, lo, hi, mp4):
    quiet_subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-framerate', str(sc.FPS), '-start_number',
                          names[lo][len('frame_'):-len('.png')], '-i', os.path.join(raw_dir, 'frame_%04d.png'),
                          '-frames:v', str(hi - lo + 1), '-vf', CROP, '-c:v', 'libx264', '-pix_fmt', 'yuv420p',
                          '-crf', '16', mp4], check=True)


def choose(g, rows, lim, k=sc.CROSSFADE_FRAMES):
    """The loop for a window: (record, plan) or None when the window is too short. g: the window's grey frames; rows:
    its rows (None where missing), same order. The loop is chosen on what the hero does (site_motion.pose_vector: body,
    weapon, hem and chain tips) when every row carries it, else on the pixels; then measured on the pixels as played:
    'seam' (the choice's recurrence, last frame against the one before the first) and 'wrap' (last frame straight into
    the first), each against the loop's median frame step. A loop whose wrap reads over SEAM_MAX steps is a loop that
    does not exist in the window: its last k frames are cross-blended (site_contract.crossfade_plan) and the wrap is
    measured again on the blend. Indices in the record and plan are window-relative."""
    import numpy as np
    vecs = [sm.pose_vector(r) if r else None for r in rows]
    by_pose = all(v is not None for v in vecs) and len({len(v) for v in vecs}) == 1
    pick = [np.asarray(v, np.float32) for v in vecs] if by_pose else g
    best = sc.choose_loop(pick, max(1, k), len(g) - 1, lim[0], lim[1])
    if best is None:
        return None
    _, i, j = best
    steps = sorted(float(abs(g[n] - g[n - 1]).mean()) for n in range(i + 1, j + 1))
    step = max(steps[len(steps) // 2] if steps else 0.0, 1e-6)
    seam = float(abs(g[j] - g[i - 1]).mean())
    wrap = float(abs(g[i] - g[j]).mean())
    rec = {'first_out': i, 'last_out': j, 'frames': j - i + 1, 'chosen_on': 'pose' if by_pose else 'pixels',
           'seam': round(seam, 3), 'median_step': round(step, 3), 'seam_vs_step': round(seam / step, 2),
           'wrap_step': round(wrap, 3), 'wrap_vs_step': round(wrap / step, 2)}
    plan = sc.crossfade_plan(i, j, 0)
    if wrap / step > sc.SEAM_MAX and i - k >= 0:
        plan = sc.crossfade_plan(i, j, k)
        out = sc.blended(g, plan)
        wrap = float(abs(out[0] - out[-1]).mean())
        rec.update(crossfade_frames=k, wrap_unblended_vs_step=rec['wrap_vs_step'], wrap_step=round(wrap, 3),
                   wrap_vs_step=round(wrap / step, 2),
                   # the blend's own steps must read as ordinary too
                   blend_step_max_vs_step=round(max(float(abs(out[n] - out[n - 1]).mean())
                                                    for n in range(len(out) - k, len(out))) / step, 2))
    return rec, plan


def encode_plan(raw_dir, names, plan, mp4):
    """A loop with blended frames (site_contract.crossfade_plan): each frame written (blends made from the rendered
    PNGs), then cropped and encoded as encode() does."""
    import tempfile
    import numpy as np
    from PIL import Image
    with tempfile.TemporaryDirectory() as tmp:
        for k, (n, o, w) in enumerate(plan):
            a = np.asarray(Image.open(os.path.join(raw_dir, names[n])).convert('RGB'), np.float32)
            if o is not None:
                b = np.asarray(Image.open(os.path.join(raw_dir, names[o])).convert('RGB'), np.float32)
                a = a * (1.0 - w) + b * w
            Image.fromarray(np.clip(np.rint(a), 0, 255).astype(np.uint8)).save(os.path.join(tmp, 'f_%04d.png' % k))
        quiet_subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-framerate', str(sc.FPS), '-i',
                              os.path.join(tmp, 'f_%04d.png'), '-vf', CROP, '-c:v', 'libx264', '-pix_fmt', 'yuv420p',
                              '-crf', '16', mp4], check=True)


def cut(raw_dir, out_root, states):
    names = frame_names(raw_dir)
    rec = load_record(raw_dir, names)
    rows = rec['rows']
    by = sc.rendered(rows)
    report = {'subject': rec['config'].get('subject'), 'frames': len(names), 'events': rec['events'], 'states': {}}
    for state in states:
        rep = sc.state_report(rows, state)
        report['states'][state] = rep
        d = os.path.join(out_root, state)
        if os.path.isdir(d):
            shutil.rmtree(d)              # a state not captured this time keeps no files from an earlier run
        if not rep['captured']:
            missing = sc.action_missing(rec.get('events')) if state == 'action' else None
            if missing:
                rep['why'] = '%s; %s' % (rep['why'], missing)
            print('NOT CAPTURED %s: %s' % (state, rep['why']))
            continue
        still = by[rep['still']]
        rep['framing'] = sc.framing(still, float(rec['config'].get('height_cm') or 180.0))
        if not rep['framing']['ok']:
            rep.update(captured=False, why='framing: ' + rep['framing']['why'])
            print('NOT CAPTURED %s: %s' % (state, rep['why']))
            continue
        span = sc.qualifying_span(rows, state)      # loops and clips stay inside frames that read as the state
        lo, hi = span
        if state == 'airborne':                     # the clip shows the take-off and the landing around the jump
            win = sc.window_rows(rows, state)
            lo, hi = win[0]['out'], win[-1]['out']
        lim = sc.loop_frames(state)
        plan = None
        if lim:
            g = gray(raw_dir, names, lo, hi)
            got = choose(g, [by.get(n) for n in range(lo, hi + 1)], lim)
            if got is None:
                rep.update(captured=False, why='the window (%d frames) is shorter than a %d-frame loop'
                           % (hi - lo + 1, lim[0]))
                print('NOT CAPTURED %s: %s' % (state, rep['why']))
                continue
            rep['loop'], plan = got
            rep['loop'].update(first_out=lo + rep['loop']['first_out'], last_out=lo + rep['loop']['last_out'])
            plan = [(lo + n, None if o is None else lo + o, w) for n, o, w in plan]
            i, j = rep['loop']['first_out'], rep['loop']['last_out']
        else:
            i, j = lo, hi
            rep['clip'] = {'first_out': i, 'last_out': j, 'frames': j - i + 1}
        clip = [by[n] for n in range(i, j + 1) if n in by]
        rep['motion'] = sm.summary(clip, sc.FPS, sorted(rec['config'].get('tips') or {}),
                                   bool(rec['config'].get('cloth')))
        problem = clip_problem(state, rep, clip, [by[n] for n in range(i - 1, j + 1) if n in by],
                               bool(rec['config'].get('pp_class')))
        if problem:
            rep.update(captured=False, why=problem)
            print('NOT CAPTURED %s: %s' % (state, problem))
            continue
        os.makedirs(d)
        quiet_subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i',
                              os.path.join(raw_dir, names[still['out']]), '-vf', CROP,
                              os.path.join(d, 'still.png')], check=True)
        if plan and any(o is not None for _, o, _w in plan):
            encode_plan(raw_dir, names, plan, os.path.join(d, 'loop.mp4'))
        else:
            encode(raw_dir, names, i, j, os.path.join(d, 'loop.mp4'))
        with open(os.path.join(d, 'contract.json'), 'w', encoding='utf-8') as fh:
            json.dump({'subject': report['subject'], 'state': state, 'still_out': still['out'],
                       'still_file': names[still['out']], 'rows': [by[n] for n in range(i, j + 1) if n in by],
                       'still_row': still, 'contract': rec['contract'], 'config': rec['config']}, fh, indent=1)
        site = sc.site_record(state, rows, still, (i, j))
        if (rep.get('loop') or {}).get('crossfade_frames'):
            site['loop']['crossfade_frames'] = rep['loop']['crossfade_frames']
            site['loop']['crossfade_note'] = ('the loop\'s last %d frames are blends toward the frames leading into its '
                                              'first (no true loop exists in the window)' % rep['loop']['crossfade_frames'])
        if rec['config'].get('pp_class'):
            site['motion'] = sm.site_motion(rep['motion'], dyn_heat.SCALE_CM)
        with open(os.path.join(d, 'site.json'), 'w', encoding='utf-8') as fh:
            json.dump(site, fh, indent=1)
        print('CAPTURED %s still=%s %s' % (state, names[still['out']], json.dumps(rep.get('loop') or rep.get('clip'))))
    with open(os.path.join(out_root, 'report.json'), 'w', encoding='utf-8') as fh:
        json.dump(report, fh, indent=1, default=str)
    return all(report['states'][s]['captured'] for s in states)


def clip_problem(state, rep, clip, steps, dynamics, launch_cm_s=sc.LAUNCH_CM_S):
    """Why a cut clip may not go on the page (None when it may): a loop whose seam is a visible jump, a frame with the
    weapon or an extremity outside the crop, the pawn jumping in one frame, or (a hero with dynamics) its secondary
    motion absent or below the state's floor (site_motion.motion_problem). `steps`: the clip's rows with the one
    before it, for the step check."""
    loop = rep.get('loop')
    if loop:
        # a cross-blended loop plays its blend, not its unblended recurrence: the wrap and the blend's own steps count
        worst = (max(loop['wrap_vs_step'], loop.get('blend_step_max_vs_step', 0.0)) if loop.get('crossfade_frames')
                 else max(loop['seam_vs_step'], loop.get('wrap_vs_step', 0.0)))
        if worst > sc.SEAM_MAX:
            return ('the loop\'s seam reads %.1f times its median frame step (at most %.1f): a visible jump'
                    % (worst, sc.SEAM_MAX))
    gone = sc.clip_outside(clip)
    if gone:
        name, u, v = gone['points'][0]
        return 'framing: %s leaves the crop at output %s (u=%s, v=%s)' % (name, gone['out'], u, v)
    jump = sm.step_problem(steps, sc.FPS, sc.speed_at, launch_cm_s)
    if jump:
        return jump
    return sm.motion_problem(state, rep.get('motion'), dynamics)


def _windows(out_root, states):
    """{state: (first_out, last_out)} of the plain take's cut (report.json), so the heat take is cut on the same
    frames and its overlay, strip and numbers line up with the plain clip frame for frame."""
    with open(os.path.join(out_root, 'report.json'), encoding='utf-8') as fh:
        rep = json.load(fh)
    out = {}
    for s in states:
        st = rep['states'].get(s) or {}
        span = st.get('loop') or st.get('clip')
        if st.get('captured') and span:
            out[s] = (span['first_out'], span['last_out'])
            if span.get('crossfade_frames'):          # the same blend as the plain loop, frame for frame
                out[s] += (span['crossfade_frames'],)
    return out


def cut_heat(raw_dir, out_root, states, web_fps=30):
    """The heatmap deliverables per captured state, into the plain cut's state directories: heat.mp4 (the overlay
    clip, the same frames as loop.mp4), heat_strip.png and heat_strip.json (one entry per frame the web encode keeps,
    site_contract.site_record's every fps/web_fps-th from the first), heat_legend.png, and site.json's 'motion' updated
    with the heat take's numbers and the file names. A state whose heat rows are not all measured is refused."""
    names = frame_names(raw_dir)
    rec = load_record(raw_dir, names)
    if not rec['config'].get('heat'):
        raise SystemExit('%s is not a heat take (its config has no heat)' % raw_dir)
    by = sc.rendered(rec['rows'])
    legend = dyn_heat.legend(os.path.join(out_root, 'heat_legend.png'))
    done = {}
    for state, win in sorted(_windows(out_root, states).items()):
        i, j = win[:2]
        fade = win[2] if len(win) > 2 else 0
        clip = [by[n] for n in range(i, j + 1) if n in by]
        bad = [r['out'] for r in clip if not (r.get('heat') or {}).get('ok')]
        if bad or len(clip) != j - i + 1:
            print('NO HEAT %s: %d frames unmeasured (first %s), %d rows of %d' % (state, len(bad), bad[:3], len(clip),
                                                                                  j - i + 1))
            done[state] = False
            continue
        d = os.path.join(out_root, state)
        # the heat take is a second render: its frames show the plain clip's motion only if they measure the same
        with open(os.path.join(d, 'contract.json'), encoding='utf-8') as fh:
            plain = json.load(fh).get('rows') or []
        agree = sm.agreement(plain, clip)
        if agree['frames'] != len(clip) or agree['worst_cm'] is None or agree['worst_cm'] > sm.HEAT_AGREE_CM:
            print('NO HEAT %s: the heat take does not match the plain take (%s)' % (state, json.dumps(agree)))
            done[state] = False
            continue
        if fade:
            encode_plan(raw_dir, names, sc.crossfade_plan(i, j, fade), os.path.join(d, 'heat.mp4'))
        else:
            encode(raw_dir, names, i, j, os.path.join(d, 'heat.mp4'))
        step = max(1, int(round(sc.FPS / float(web_fps))))
        data = sm.strip_data(clip, list(range(i, j + 1, step)), dyn_heat.SCALE_CM)
        _, w, h = sm.strip_image(data, os.path.join(d, 'heat_strip.png'), lambda t: dyn_heat.over(t))
        with open(os.path.join(d, 'heat_strip.json'), 'w', encoding='utf-8') as fh:
            json.dump({'state': state, 'first_out': i, 'last_out': j, 'web_fps': web_fps, 'scale_cm': dyn_heat.SCALE_CM,
                       'rows': [label for _, label in sm.STRIP_ROWS], 'frames': data}, fh, indent=1)
        summ = sm.summary(clip, sc.FPS)
        with open(os.path.join(d, 'site.json'), encoding='utf-8') as fh:
            site = json.load(fh)
        # the numbers stay the plain take's (the clip the page plays); the heat take adds its own peak and files
        site['motion'] = sm.site_motion(sm.summary(plain, sc.FPS), dyn_heat.SCALE_CM, {
            'heat_clip': 'heat.mp4', 'heat_strip': 'heat_strip.png', 'heat_strip_data': 'heat_strip.json',
            'heat_legend': os.path.basename(legend), 'heat_peak_cm': '%.1f cm' % (summ['heat_peak_cm'] or 0.0),
            'heat_strip_size': '%dx%d' % (w, h), 'heat_vs_plain': '%.2f cm' % agree['worst_cm']})
        with open(os.path.join(d, 'site.json'), 'w', encoding='utf-8') as fh:
            json.dump(site, fh, indent=1)
        done[state] = True
        print('HEAT %s frames %d-%d peak %s cm' % (state, i, j, summ['heat_peak_cm']))
    return bool(done) and all(done.values())


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('--hero', help='an onboarded hero (HeroProfiles/<Rig>.json) or Manny')
    p.add_argument('--restore-stage', action='store_true',
                   help='only remove a take\'s actors from the open stage and leave it unmodified (no render)')
    p.add_argument('--states', nargs='+', default=list(sc.STATES), choices=sc.STATES)
    p.add_argument('--no-dynamics', action='store_true', help='without the hero\'s dynamics post-process rig')
    p.add_argument('--res', default='1920x1080')
    p.add_argument('--cut-only', action='store_true', help='re-cut the last render; no editor needed')
    p.add_argument('--heat', action='store_true',
                   help='the heatmap take: render (unless --cut-only) the same schedule with the simulated pawn tinted '
                        'by its distance from the reference (dyn_heat) into _raw/<subject>_heat, and cut it on the '
                        'plain cut\'s frames (run the plain take first)')
    args = p.parse_args(argv)
    if args.restore_stage:
        got = restore_stage()
        print(json.dumps(got))
        return 0 if not got['dirty'] else 1
    if not args.hero:
        p.error('--hero is required')
    subj = subject(args.hero, not args.no_dynamics)
    if args.heat and not subj['pp_class']:
        p.error('--heat needs a hero with dynamics')
    base = os.path.join(REPO, 'captures', 'site-contract')
    raw_dir = os.path.join(base, '_raw', subj['name'] + ('_heat' if args.heat else '')).replace('\\', '/')
    out_root = os.path.join(base, subj['name'])
    if not args.cut_only:
        # the camera's reach above the head from the last plain take's measured extents, when there is one
        prior = read_record(os.path.join(base, '_raw', subj['name']))
        cfg = config(subj, prior=prior, heat=args.heat)
        if args.heat:
            # the heat take must frame exactly as the plain take it is cut against
            if not prior or not prior.get('config', {}).get('camera'):
                raise SystemExit('--heat: render the plain take first (no record in _raw/%s)' % subj['name'])
            cfg['camera'] = prior['config']['camera']
        if not render(cfg, raw_dir, tuple(int(v) for v in args.res.split('x')), subj):
            return 1
    os.makedirs(out_root, exist_ok=True)
    if args.heat:
        return 0 if cut_heat(raw_dir, out_root, args.states) else 2
    return 0 if cut(raw_dir, out_root, args.states) else 2


if __name__ == '__main__':
    sys.exit(main())
