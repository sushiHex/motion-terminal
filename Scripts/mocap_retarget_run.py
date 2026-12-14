"""Retarget a verified mocap take onto the roster bodies (issue #43; design section 7). Needs the editor
(`mt.py editor start`). One run, every step read back before the next:

  1. import the take's FBX again, turned +90 deg (ImportOffsetRotation) to the bodies' +Y facing, into
     /Game/MT/Mocap/<batch>/r<revision>, and compare it with the take turned the same way (mocap_import.compare);
     then the source arms' reversals at speed and step-and-holds (marker noise) fixed on the imported take, and its
     broadband noise low-passed over each whole arm, written and read back
     (mocap_retarget.source_despike, #65; mocap_retarget.source_arm_smooth); and each toe's flutter inside its
     foot's labelled contacts despiked and low-passed, eased in and out at each contact's ends
     (mocap_retarget.toe_plant, #104; --no-toe-plant is its proven-OFF);
  2. the CMU source IK rig (mocap_retarget.source_chains), through asset_pipeline.realize;
  3. per body: the retargeter (hero_onboard_core.retargeter_spec, onto the body's own IK rig), then a source
     retarget pose lifting the hips to standing height and a target pose swinging each segment onto the source's
     direction (mocap_retarget.pose_offsets), each read back and compared before the retargeter is saved; an
     armed body's arms at its carry, a body with no carry's free arms at a rest pose of its own (#104,
     mocap_retarget.free_arm_offsets: from the body alone and the same on every take, the arm hung along the torso,
     the wrist straight, the arm out just enough to clear the torso's capsules; --no-arm-rest is its proven-OFF), each paired with the take's neutral arm on the source side;
  4. the guarded bake (hero_onboard_editor.bake: every clip must swing its limbs), then an armed body's carry;
  5. the contact pivot (#60, mocap_pivot): per labelled heel/ball phase the leg is re-solved so the planted point
     holds an anchor on the floor while the foot rolls, the changed keys written and read back; before it, the feet
     are set apart where the body's lower legs would pass through each other (mocap_stance), held per contact; and
     where a planned ankle would put a knee straighter than min(10 deg, the source's), the pelvis comes down, eased,
     by the least that keeps it off its straight limit (mocap_reach; --no-reach is its proven-OFF);
  6. the motion check on every frame (mocap_retarget.motion_check), and on an armed body the weapon jerk row
     (mocap_retarget.weapon_jerk) and the held prop jitter row (mocap_retarget.prop_jitter).

    python Scripts/mocap_retarget_run.py --fbx <take.fbx> --canon <take.canon.json> --record <convert_record.json>
        [--labels <clip labels.json>] [--bodies <HeroProfiles name> ...] [--batch cmu07] [--revision 1]
        [--zero-offsets] [--no-pivot] [--no-stance] [--no-reach] [--record-legs <dir>] [--out <dir>]

--zero-offsets builds the target pose with no offsets: the proven-OFF of the pose and of the motion check.
--no-pivot leaves the bake as the retargeter made it: the proven-OFF of the pivot. No --labels (or labels with no
phases) also means no pivot; the row says why.
The damp_whip stage of the arm swing (round 4, "weightless" weapons) is on by default (round 5: "damped version is
better"); --no-damp-whip switches it off (its proven-OFF): an armed arm whose held prop whips back and forth past
mocap_retarget.PROP_WHIP_LIMIT fast reversals in a row is damped above the prop's pendulum frequency inside those
runs, before the push-out. The motion.prop_whip row reports the run on every armed bake, switch or not, and fails
nothing.
The held props' finish (round 25, mocap_retarget.finish_held_props) is on by default: --no-swing-retime leaves a
half swing's speed dip as the arm plays it, --no-floor-clear ignores carry.json's floor_clear_cm (each its proven-OFF).
The row's arm_swing.finish records what each did.
The held props' heft (round 26, mocap_retarget.heft_plan) runs first in the finish for every hero whose carry.json
entry has heft_hz: the prop's turn low-passed, critically damped and zero-phase, the hand carrying it. --heft-hz and
--heft-frame set it over carry.json for every armed body (a sweep rung); --no-heft is its proven-OFF.
The follow (round 39, mocap_retarget.heft_follow) runs on the heft's output for every held prop carry.json's
heft_follow_hz names: a causal, slightly underdamped spring on the weapon's turn (lag and follow-through).
--heft-follow-hz sets it for every hefted prop (a sweep rung); --no-heft-follow is its proven-OFF.
Writes <out>/<batch>_r<revision>_<body>.json per body. Run from PowerShell (Git Bash rewrites /Game paths).
"""
import argparse
import contextlib
import hashlib
import json
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import acclaim  # noqa: E402
import asset_pipeline as ap  # noqa: E402
import dyn_hero  # noqa: E402
import hero_kinds  # noqa: E402
import hero_onboard_core as core  # noqa: E402
import mocap_fbx  # noqa: E402
import mocap_evaluate as ev  # noqa: E402
import knee_hitch  # noqa: E402
import mocap_import as mi  # noqa: E402
import mocap_pivot as mp  # noqa: E402
import mocap_reach as mreach  # noqa: E402
import mocap_retarget as mr  # noqa: E402
import mocap_stance as ms  # noqa: E402
import twist_helpers  # noqa: E402

IMPORT = os.path.join(HERE, 'mocap_import.py').replace('\\', '/')
RETARGET = os.path.join(HERE, 'mocap_retarget.py').replace('\\', '/')
EVALUATE = os.path.join(HERE, 'mocap_evaluate_run.py').replace('\\', '/')
YAW_DEG = 90.0
POSE = 'MT_Mocap'
ROOT_Z_TOL_CM = 0.5     # the baked root bone must stay on the ground plane
GRIP_TOL_CM = 1.0       # a held weapon moves with its hand: its position in the hand's frame drifts no more than this
BAND_DEG = 5.0         # provisional motion band, reported with every row; the final band belongs in thresholds.json
# The contact pivot (#60, mocap_pivot), each a gate on the written bake:
# the rotation keys set_rotations reads back against the ones written. Key compression is off, so a written key
# comes back as stored (float32: ~1e-5 deg); 1e-3 deg still sees a wrong bone, frame or quaternion order (degrees).
PIVOT_READBACK_TOL_DEG = 1e-3
# the planted landmark on the re-sampled bake against its anchor, held frames only. A 1e-3 deg key error over the
# ~90 cm leg moves the ankle ~0.002 cm; 0.05 cm leaves room for that and float32 positions, and is still far below
# the 2.6 cm slide band, so a frame-mapping or landmark-frame mistake (centimetres) fails here.
PIVOT_HOLD_TOL_CM = 0.05
# the foot's component rotation after against its plan (the bake's, turned by the floor fix where one applied):
# three chained keys' readback error
PIVOT_FOOT_TOL_DEG = 3 * PIVOT_READBACK_TOL_DEG
# the lowest heel or ball over the phases' reachable frames on the re-sampled bake, against the floor: the floor fix
# puts the lower end exactly on it, so the band is the hold band's (readback and float32 error, not a slack)
PIVOT_FLOOR_TOL_CM = PIVOT_HOLD_TOL_CM
# A wanted ankle beyond the leg's reach is clamped onto it (the straight, or fully folded, leg toward the wanted
# ankle) and recorded per frame: the planted point misses its anchor by that frame's shortfall. The pivot cannot make
# a leg longer (it writes leg rotations only; the pelvis is the bake's but where the pelvis reach lowers it,
# mocap_reach, which leaves no planned ankle past a reach it can meet within its cap), so a shortfall is a property of the body on
# this take, not a pivot fault, and it is judged where it shows: the evaluation's slide and ground bands
# (thresholds.json slide_cm 2.0, ground_min_cm up to 3.0) measure the same heel and ball landmarks on the shipped
# bake. Measured on the first round-3 run (Grux, 07_01): the bake's own leg was already within 0.8 cm of straight
# where the anchor asked for more, through the start and end of each stance (heel strike, toe-off) where the hip is
# farthest from the planted point, including an anchor that sat on the floor at entry (-0.16 cm): the reach, not the
# anchor. The retarget row reports the shortfall (worst, frames, per frame) and fails only past this sanity bound: a
# miss beyond every band the evaluation could pass (5 cm > ground_min's 3.0 cm, 2.5x the slide band) means a broken
# plan (a phase on the wrong frames or foot puts the anchor a stride away, tens of cm), not a short leg.
PIVOT_REACH_SANITY_CM = 5.0


def _pkg(object_path):
    return object_path.split('.')[0]


def _ok(reply, what):
    if not isinstance(reply, dict) or reply.get('error'):
        raise RuntimeError('%s: %s' % (what, (reply or {}).get('error', reply)))
    return reply


def _local_pose(ref):
    """{bone: (local t, local R)}, {bone: parent}, [order] from editor_ref_pose."""
    local = {b['name']: (b['local_t'], acclaim.matrix_from_quat(b['local_q'])) for b in ref['bones']}
    parents = {b['name']: b['parent'] for b in ref['bones']}
    return local, parents, [b['name'] for b in ref['bones']]


def _frames(sampled):
    # a non-finite (or zero) quaternion becomes a rotation of NaNs, not an exception: the checks that read the sample
    # report it (ARM_NON_FINITE; the run's sample gate, _non_finite)
    return {f: {b: (v['t'], _rot_or_nan(v['q'])) for b, v in bones.items()}
            for f, bones in sampled['samples'].items()}


def asset_record(args):
    """The revision's package record (mocap_intake.assets_path): the intake's (args.asset_record), else beside the
    default stage record."""
    import mocap_intake
    import mocap_receive
    return getattr(args, 'asset_record', None) or mocap_intake.assets_path(mocap_receive.OUT_ROOT, args.batch,
                                                                           args.revision)


def body_outputs(dest, batch, short, src_seq):
    """{'target_rig', 'source_rig', 'retargeter', 'bake'}: the package paths the run writes for one body in the
    revision folder `dest` (the names run builds them at; mocap_intake.revision_outputs adopts by them)."""
    folder = '%s/%s' % (dest, short)
    return {'target_rig': '%s/IK_%s_Mocap' % (folder, short), 'source_rig': '%s/IK_%s' % (folder, batch),
            'retargeter': '%s/RTG_%s_to_%s' % (folder, batch, short),
            'bake': '%s/%s_%s' % (folder, short, src_seq.rsplit('/', 1)[1])}


def destination_guard(ops, dest, replace=False, record=None, adopt=None):
    """The revision folder's ownership rule (asset_pipeline.claim_folder, the intake's import stage and the review
    keep the same one), before anything is cleared: every package in the folder must be on the pipeline's package
    record (a revision made before the record has its pipeline-named packages, `adopt`, adopted once), or
    asset_pipeline.FolderHeld unless replace. Returns the claim; clearing then deletes only what it lists."""
    return ap.claim_folder(ops, dest, record, replace=replace, adopt=adopt)


def free_arm_bones(profile, roles, parents):
    """The bones free_arm_write samples (and faced_elbow_refusal, which samples the bake as it does): what arm_swing
    reads (mr.swing_bones), the pelvis (the shoulder's abduction axis reads the torso's) and every bone the arms' body
    sits on (mr.arm_body_bones: colliders.body_shapes, #120)."""
    return sorted(set(mr.swing_bones(profile, roles, parents, [])) | {roles['pelvis']}
                  | set(mr.arm_body_bones(profile)))


def faced_elbow_refusal(ops,baked, n, roles, parents, profile, rest_local, src_grid, unfaced, source_flex, swung=()):
    """[problem]: a faced arm (unfaced {side: locals}, the rest turned for the performer's elbow) or a swung one
    (swung: the sides the rest pair swung, for the push the stage gives with the elbow) whose elbow the free
    arm stage would decline, known as soon as the bake exists and decided as that stage decides it: the bake sampled
    as free_arm_write samples it (the same bones and frames), its time grid the source's (the elbow pairs by index),
    then mocap_retarget.free_elbow_decline on the arm's source flexion (its frame ids exactly the bake's) and the hinge
    plane of the rest it plays from (rest_local, free_arm_write's). Read before any stage writes to the bake, so the
    run can drop it whole instead of writing arms it will then fail (FACED_WITHOUT_ELBOW; a swung arm
    SWUNG_WITHOUT_PUSH too). [] where no arm is faced or swung or every one can play. Not run before an arm stage on
    an armed body (a faced or swung rest is a free arm's only)."""
    faced = sorted(set(s for s, u in (unfaced or {}).items() if u) | set(swung or ()))
    if not faced:
        return []
    bones = free_arm_bones(profile, roles, parents)
    got = _ok(ops.run_file(RETARGET, timeout=1800, MOCAP_RETARGET_ACTION='sample', SEQUENCE=baked, BONES=bones,
                           FRAMES=list(range(n))), 'the faced arms\' precheck %s' % baked)
    frames = {str(k): v for k, v in _frames(got).items()}
    if not frames:
        return ['%s: arm(s) %s faced, but the bake sampled no frame' % (mr.FACED_WITHOUT_ELBOW, ', '.join(faced))]
    grid = mr.sample_grid(got)
    if not mr.same_grid(src_grid, grid):
        return ['%s: arm(s) %s faced, but the bake\'s time grid (%s) is not the source\'s (%s): no elbow to play'
                % (mr.FACED_WITHOUT_ELBOW, ', '.join(faced), _grid_text(grid), _grid_text(src_grid))]
    model = mr.ArmSwing(frames, parents, roles, rest_local)
    probs = []
    for s in faced:
        why = mr.free_elbow_decline((source_flex or {}).get(s), model.keys, model.hinge_plane(s, roles)[0])
        if why is not None:
            what = ' and '.join(x for x, on in (('faced', (unfaced or {}).get(s)), ('swung', s in (swung or ()))) if on)
            codes = ', '.join(c for c, on in ((mr.FACED_WITHOUT_ELBOW, (unfaced or {}).get(s)),
                                              (mr.SWUNG_WITHOUT_PUSH, s in (swung or ()))) if on)
            probs.append('%s: arm %s %s, but its elbow would not play: %s' % (codes, s, what, why))
    return probs


def bake_precheck(ops, baked, n, roles, parents, profile, rest_local, src_grid, unfaced, source_flex, swung=()):
    """faced_elbow_refusal, where an exception is a refusal too (the check could not be made, so nothing proves the
    faced or swung arms can play): the caller drops the bake on any problem, raised or found."""
    try:
        return faced_elbow_refusal(ops, baked, n, roles, parents, profile, rest_local, src_grid, unfaced, source_flex,
                                   swung)
    except Exception as exc:      # noqa: BLE001 - routed to the same drop-and-fail as a found problem
        return ['%s: the faced arms could not be checked on the bake (%s: %s)' % (
            mr.FACED_WITHOUT_ELBOW, type(exc).__name__, str(exc)[:300])]


def import_source(ops, args, canon, record, dest, owned, claim):
    """Clear the claimed folder (asset_pipeline.clear_owned: the recorded packages, one by one) and import the take
    into it; what the import made goes on the record (`owned`) at once."""
    ap.clear_owned(ops, dest, owned, claim)
    try:
        measured = _ok(ops.run_file(IMPORT, timeout=1800, MOCAP_IMPORT_ACTION='import', FBX=args.fbx, DEST=dest,
                                    YAW_DEG=YAW_DEG), 'import')
    finally:        # the clear emptied it: whatever is there now is the import's
        ap.add_owned(owned, dest, ap.folder_inventory(ops, dest)['assets'])
    canon_sha = mocap_fbx.sha256_bytes(mocap_fbx.canonical_bytes(canon))    # of the take compared, not the record's
    if canon_sha != record['sha256']['canonical']:
        raise RuntimeError('the take %s is not the record\'s canonical %s' % (canon_sha, record['sha256']['canonical']))
    result = mi.compare(mr.yaw_canon(canon, YAW_DEG), measured, canon_sha)
    if result['passed'] is not True or measured['fbx_sha256'] != record['sha256']['fbx']:
        raise RuntimeError('the turned import does not equal the turned take: %s'
                           % json.dumps({k: result.get(k) for k in ('scale', 'rest', 'pose', 'timing', 'bounds',
                                                                    'coverage', 'non_finite')}, default=str)[:3000])
    # every asset the import made (mesh, skeleton, sequence and the physics asset Interchange adds)
    paths = sorted({_pkg(p) for p in ops.py('list(unreal.EditorAssetLibrary.list_assets(%r, recursive=True))' % dest)})
    hero_kinds.editor(ops, args.bodies[0], 'save', {'paths': paths})
    return measured, result


def _carry_config():
    path = os.path.join(os.path.dirname(HERE), 'Plugins', 'MotionTerminal', 'Tests', 'Mocap', 'carry.json')
    with open(path, encoding='utf-8') as fh:
        return {k: v for k, v in json.load(fh).items() if k != 'about'}


# The arm swing amount (#65, mocap_retarget.arm_swing), per arm, gated on the written bake like the pivot: the keys
# read back within the pivot's band, and on the re-sampled bake every (weapon sample, capsule or floor, frame)
# clearance and each armed hand's travel are the planned ones within SWING_AFTER_TOL_CM (a 1e-3 deg key error over the
# ~150 cm shoulder-to-weapon-tip reach moves a point ~0.003 cm; a wrong bone, frame or alpha moves it centimetres),
# and, unless carry.json overrides the amount, each still meets the rule's own threshold.
SWING_AFTER_TOL_CM = 0.05
# the lift (an elevation seen from the shoulder) on the bake against the plan: SWING_AFTER_TOL_CM over the shortest
# lever it is measured on (a hand ~55 cm from its shoulder: 0.052 deg)
SWING_LIFT_AFTER_TOL_DEG = 0.05


def one_to_one_arms(roles, chains, parents, modes):
    """The sides whose upper arm lies on a target chain the retargeter runs ONE_TO_ONE (modes, chain_rotation_modes;
    chains: (name, start, end))."""
    out = set()
    for s in 'lr':
        ua = roles.get('upperarm_' + s)
        for name, start, end in chains:
            if ua and modes.get(name) == 'ONE_TO_ONE' and ua in mr.chain_bones(start, end, parents):
                out.add(s)
    return out


def push_arms(args, sides, one, src_hinge, n, tgt_local, tgt_parents, tgt_order, roles, covered):
    """({side}, {side: why not}, [problem]): the free arms the stage's shoulder push will run on, so the only ones the
    rest pair swings (mocap_retarget THE REST PAIR'S AIM: the swing is played only with the push): the push on
    (--no-arm-shoulder: none), the upper arm retargeted ONE_TO_ONE (one: one_to_one_arms'), the source keys covering
    their grid (covered: mocap_retarget.grid_covers), and the performer's elbow played (mocap_retarget.
    free_elbow_decline, decided as the stage decides it: the source flexion src_hinge on the bake's n frames and the
    rest's hinge plane, whose lower arm and hand are the body's reference locals: the rest turns only the upper arm
    and the hand). problem: FREE_ARM_NOT_ONE_TO_ONE for a free arm not retargeted ONE_TO_ONE with the push on (no
    shipped hero has one; refused before anything is written)."""
    if not sides:
        return set(), {}, []
    if not getattr(args, 'arm_shoulder', True):
        return set(), {s: '--no-arm-shoulder: no push, so no swing' for s in sides}, []
    bad = [s for s in sides if s not in one]
    if bad:
        return set(), {s: '%s: not retargeted ONE_TO_ONE' % mr.FREE_ARM_NOT_ONE_TO_ONE for s in bad}, [
            'arm(s) %s: %s: the upper arm\'s chain is not retargeted ONE_TO_ONE, and the rest pair\'s swing, the '
            'shoulder push and its reference are derived for that pairing only (no shipped hero has such an arm); '
            'run it with --no-arm-shoulder' % (', '.join(bad), mr.FREE_ARM_NOT_ONE_TO_ONE)]
    ref = mr.pose_globals(tgt_local, tgt_parents, tgt_order)
    model = mr.ArmSwing({'0': ref}, tgt_parents, roles, {b: mr._local_rot(ref, b, tgt_parents)
                                                         for b in mr.arm_bones(roles, tgt_parents)})
    keys = [str(k) for k in range(n)]
    out, why = set(), {}
    for s in sides:
        if not covered:
            why[s] = '%s: the source keys do not cover their grid, so no elbow pairs by index: no push, no swing' % (
                mr.FACING_COVERAGE)
            continue
        no = mr.free_elbow_decline((src_hinge or {}).get(s), keys, model.hinge_plane(s, roles)[0])
        if no is not None:
            why[s] = 'the elbow would not play (%s): no push, so no swing' % no
            continue
        out.add(s)
    return out, why, []


def heft_args(entry, args, props):
    """{'heft': {prop bone: Hz} or None, 'heft_frame', 'heft_aim'} for arm_swing_write: carry.json's heft_hz /
    heft_frame / heft_aim for the hero (mocap_retarget.carry_heft, carry_heft_aim); --heft-hz sets every held prop of
    every armed body to one frequency, --heft-frame the frame and --heft-aim what it low-passes (each over carry.json,
    for a sweep); --no-heft none at all (the heft's proven-OFF). 'heft_follow' ({prop bone: Hz} or None): carry.json's
    heft_follow_hz, or --heft-follow-hz for every held prop; --no-heft-follow none (the follow's proven-OFF)."""
    hz, frame = mr.carry_heft(entry)
    aim = mr.carry_heft_aim(entry)
    follow = mr.carry_heft_follow(entry)
    if getattr(args, 'heft_hz', None) is not None:
        hz = {p['bone']: float(args.heft_hz) for p in props}
    if getattr(args, 'heft_frame', None):
        frame = args.heft_frame
    if getattr(args, 'heft_aim', None):
        aim = args.heft_aim
    if getattr(args, 'heft_follow_hz', None) is not None:
        follow = {p['bone']: float(args.heft_follow_hz) for p in props}
    if not getattr(args, 'heft_follow', True):
        follow = None
    if not getattr(args, 'heft', True) or not hz:
        return {'heft': None, 'heft_frame': 'chest', 'heft_aim': 'turn', 'heft_follow': None}
    return {'heft': hz, 'heft_frame': frame or 'chest', 'heft_aim': aim or 'turn', 'heft_follow': follow}


ARMS_RECORD_SCHEMA = 1


def arm_swing_inputs(inputs):
    """(record, model): mr.arm_swing on one recorded set of inputs (arm_swing_write's, as --record-arms writes them):
    the editor's sample of the bake, the carry plan and every argument, converted as the run converts them, so the
    run and a host replay (arm_swing_replay.py) decide on the same numbers."""
    frames = _frames(inputs['sampled'])
    plan = inputs['arm_plan']
    carry = {b: acclaim.matrix_from_quat(q) for b, q in plan['carry_local_q'].items()}
    chests = {k: {b: acclaim.matrix_from_quat(q) for b, q in (plan.get(k) or {}).items()} or None
              for k in ('carry_chest_q', 'retarget_chest_q')}
    return mr.arm_swing(frames, inputs['parents'], inputs['roles'], carry, inputs['profile'], inputs['props'],
                        inputs['source_hand_travel'], inputs['ratio'], inputs['override'], dt=inputs['dt'],
                        source_accel=inputs['source_accel'], source_hand_lift=inputs['source_hand_lift'],
                        carry_chest=chests['carry_chest_q'], retarget_chest=chests['retarget_chest_q'],
                        whip=inputs['whip'], source_elbow_flex=inputs['source_elbow_flex'],
                        carry_aim_deg=inputs['carry_aim_deg'], source_axis=inputs['source_axis'],
                        retime=inputs['retime'], floor_clear=inputs['floor_clear'], heft=inputs['heft'],
                        heft_frame=inputs['heft_frame'], heft_aim=inputs['heft_aim'],
                        heft_follow=inputs.get('heft_follow'))


def arm_swing_write(ops, baked, n, profile, roles, parents, arm_plan, props, source_hand_travel, ratio, override,
                    full_swing=False, dt=1.0 / 120.0, source_accel=None, source_hand_lift=None, whip=True,
                    source_elbow_flex=None, carry_aim_deg=None, source_axis=None, source_frames=None, retime=True,
                    floor_clear=None, heft=None, heft_frame='chest', heft_aim='turn', heft_follow=None, record=None):
    """The arm swing of each arm on a bake with a carry pose (#65): sample the arms, chests, weapons, hand tips and
    capsule bones, choose each arm's alpha (the travel and lift bounds; carry.json's arm_swing wins for an armed arm) and its
    push-out (mocap_retarget.arm_swing: its weapons and its own forearm and hand turned out of the body), and write
    the rotation keys of every arm with an alpha below 1 or a correction. No carry pose (no arm_plan: the arms are
    the mocap's, with no pose of the hero's own to come back to) or --full-swing: nothing is read or written.
    whip (on unless --no-damp-whip): the damp_whip stage before the push-out; a damped arm is written too.
    source_elbow_flex (the source elbows' flexion per frame: the twist share) and carry_aim_deg (carry.json's aim_deg):
    the joint rules' inputs (mocap_retarget.arm_swing); source_axis (mocap_retarget.pairing_axes, from the
    retarget's poses): each upper arm's delta read about its own axis, with the bake's own reading against
    source_frames (the source take, component space) recorded beside it (mocap_retarget.axis_check).
    Returns (record, model or None)."""
    full = {'l': 1.0, 'r': 1.0}
    if arm_plan is None:
        return {'applied': False, 'alpha': full, 'reason': 'no carry pose: the arms are the bake'}, None
    if full_swing:
        return {'applied': False, 'alpha': full, 'reason': '--full-swing'}, None
    bones = mr.swing_bones(profile, roles, parents, props)
    sampled = _ok(ops.run_file(RETARGET, timeout=1800, MOCAP_RETARGET_ACTION='sample', SEQUENCE=baked,
                               BONES=bones, FRAMES=list(range(n))), 'sample arms %s' % baked)
    inputs = {'sampled': sampled, 'parents': parents, 'roles': roles, 'arm_plan': arm_plan, 'profile': profile,
              'props': props, 'source_hand_travel': source_hand_travel, 'ratio': ratio, 'override': override,
              'dt': dt, 'source_accel': source_accel, 'source_hand_lift': source_hand_lift, 'whip': whip,
              'source_elbow_flex': source_elbow_flex, 'carry_aim_deg': carry_aim_deg, 'retime': retime,
              'floor_clear': floor_clear, 'heft': heft, 'heft_frame': heft_frame, 'heft_aim': heft_aim,
              'heft_follow': heft_follow}
    inputs['source_axis'] = (mr.axis_check(source_axis, _frames(sampled), source_frames, roles)
                             if source_axis else None)
    rec, model = arm_swing_inputs(inputs)
    if record:
        # everything mr.arm_swing reads, and what it decided, for arm_swing_replay.py to run again on the host
        os.makedirs(os.path.dirname(os.path.abspath(record)), exist_ok=True)
        with open(record, 'w', encoding='utf-8') as fh:
            json.dump({'schema': ARMS_RECORD_SCHEMA, 'baked': baked, 'inputs': inputs,
                       'finish': rec.get('finish'), 'alpha': rec.get('alpha')}, fh, default=list)
        rec['recorded'] = record
    rec['applied'] = (any(mr._below_one(a) for a in rec['alpha'].values())
                      or any(model.corr.get(s) for s in 'lr') or bool(model.attitude)
                      or any((model.whip or {}).get(s) for s in 'lr') or bool(model._need) or bool(model.finish))
    if not rec['applied']:
        rec['reason'] = 'every arm at alpha 1 and clear: the bake is the full swing, nothing written'
        return rec, model
    rotations = mr.engine_keys(model.rotations(rec['alpha'], model.corr))
    wrote = _ok(ops.run_file(RETARGET, timeout=1800, MOCAP_RETARGET_ACTION='set_rotations', SEQUENCE=baked,
                             ROTATIONS=rotations), 'arm swing keys %s' % baked)
    rec['keys_written'] = {b: len(by) for b, by in rotations.items()}
    rec['readback_worst_deg'] = wrote.get('readback_worst_deg')
    return rec, model


def arm_swing_check(rec, model, profile, roles, parents, props, after):
    """rec with 'after' (the re-sampled bake measured), 'problems' and 'passed'. Nothing computed (no carry pose,
    --full-swing): passes. On the written bake: the keys read back, clearance and travel are the plan's, every
    point is within its allowance except on the frames the push-out recorded as not clearable (listed in
    'not_clearable', reported, not failed) and each hand travels within its budget (unless carry.json overrides
    alpha)."""
    rec = dict(rec)
    problems = []
    rec['not_clearable'] = {s: (arm.get('push') or {}).get('not_clearable_frames') or []
                            for s, arm in sorted((rec.get('arms') or {}).items())}
    if rec.get('applied'):
        rb = rec.get('readback_worst_deg')
        if rb is None or rb > PIVOT_READBACK_TOL_DEG:
            problems.append('arm keys read back %s deg off (band %g)' % (rb, PIVOT_READBACK_TOL_DEG))
        caps = mr.swing_capsules(profile)
        hands = sorted(model.hands.values())
        planned_frames = model.frames_at(rec['alpha'], corr=getattr(model, 'corr', None))
        pieces = list(props) + mr.arm_parts(profile, roles, parents, planned_frames)
        plan = mr.swing_clearance(planned_frames, parents, roles, caps, pieces)
        got = mr.swing_clearance({str(k): v for k, v in after.items()}, parents, roles, caps, pieces)
        plan_t = mr.swing_travel(planned_frames, parents, roles, hands)
        got_t = mr.swing_travel(after, parents, roles, hands)
        off = max(((abs(got[k] - plan[k]), k) for k in plan), default=(0.0, None))
        if off[0] > SWING_AFTER_TOL_CM:
            problems.append('clearance %s is %.4f cm off the plan on the bake' % (off[1], off[0]))
        # the held props' floor clearance (finish_held_props), read on the bake itself, not only as planned
        for s, fl in sorted(((rec.get('finish') or {}).get('floor') or {}).items()):
            mine = {p['bone'] for p in props if p['side'] == s}
            low = min((c for k, c in got.items() if k[2] == 'floor' and k[0] in mine), default=None)
            fl['bake_min_cm'] = None if low is None else round(low, 4)
            if fl.get('applied') and low is not None and low < fl['clear_cm'] - SWING_AFTER_TOL_CM:
                problems.append('arm %s: the held props come %.4f cm off the floor on the bake, floor_clear_cm %g'
                                % (s, low, fl['clear_cm']))
        for w in hands:
            if abs(got_t[w] - plan_t[w]) > SWING_AFTER_TOL_CM:
                problems.append('%s travels %.4f cm on the bake, planned %.4f' % (w, got_t[w], plan_t[w]))
        lift = getattr(model, 'lift', None) or {}
        plan_l = mr.lift_check(planned_frames, lift)
        got_l = mr.lift_check(after, lift, SWING_LIFT_AFTER_TOL_DEG)
        for s in sorted(lift):
            if abs(got_l[s]['lift_deg'] - plan_l[s]['lift_deg']) > SWING_LIFT_AFTER_TOL_DEG:
                problems.append('arm %s lifts %.4f deg on the bake, planned %.4f' % (s, got_l[s]['lift_deg'],
                                                                                   plan_l[s]['lift_deg']))
        # the lift bound: an arm over it fails, except one the search left at the floor (alpha goes no lower so the
        # arm is not frozen; recorded as unmet in the arm's lift block, reported, not failed, like a not-clearable
        # frame) and one whose alpha carry.json overrides (exempt, as from the travel budget)
        rec['lift_unmet'] = sorted(s for s in lift if not ((rec.get('arms') or {}).get(s, {}).get('lift') or {})
                                   .get('met', True))
        for s in sorted(lift):
            arm = (rec.get('arms') or {}).get(s) or {}
            if not got_l[s]['passed'] and not arm.get('from_override') and s not in rec['lift_unmet']:
                problems.append('arm %s (%s) lifts %.4f deg above its carry on the bake, bound %.4f%s' % (
                    s, got_l[s]['point'], got_l[s]['lift_deg'], got_l[s]['bound_deg'],
                    '' if (arm.get('lift') or {}).get('met', True) else
                    ' (unmet: alpha %g, the lift floor %g)' % (arm.get('alpha'), mr.SWING_LIFT_FLOOR)))
        if rec.get('override') is None:
            # the push-out's allowance on every frame but the ones it recorded as not clearable (reported, not failed)
            piece_side = {p['bone']: p['side'] for p in pieces}
            stuck = {(s, str(f)) for s, arm in (rec.get('arms') or {}).items()
                     for f in ((arm.get('push') or {}).get('not_clearable_frames') or [])}
            under = sorted(k for k, c in got.items() if k in model.need and (piece_side.get(k[0]), str(k[3])) not in stuck
                           and c < model.need[k] - mr.PUSH_TOL_CM - SWING_AFTER_TOL_CM)
            # the exempted frames are never silent: per arm the worst depth past its allowance on them, its obstacle
            rec['not_clearable_worst'] = exempted_worst(got, model.need, piece_side, stuck)
            if under:
                problems.append('%d clearance(s) past the allowance on the bake, first %s' % (len(under), under[0]))
            for s, w in sorted(model.hands.items()):
                if got_t[w] > model.budget[s] + SWING_AFTER_TOL_CM:
                    problems.append('%s travels %.4f cm on the bake, budget %.4f' % (w, got_t[w], model.budget[s]))
        rec['after'] = {'min': mr._worst(got), 'travel_cm': {w: round(v, 4) for w, v in got_t.items()},
                        'lift': got_l,
                        'worst_plan_difference_cm': round(off[0], 6)}
        whip_landed(rec, model, parents, after, problems)
    rec['problems'] = problems
    rec['passed'] = not problems
    return rec


def exempted_worst(got, need, piece_side, stuck):
    """{side: {'frames', 'depth_cm' (past the allowance, > 0: inside), 'obstacle', 'piece', 'frame'}} over the
    frames the push-out recorded as not clearable (exempt from the gate, reported here so a hit on the head is never
    silent); every obstacle the arm is gated against counts."""
    out = {}
    for k, c in got.items():
        s = piece_side.get(k[0])
        if k not in need or (s, str(k[3])) not in stuck:
            continue
        depth = need[k] - c
        row = out.setdefault(s, {'frames': len({f for t, f in stuck if t == s}), 'depth_cm': None})
        if row['depth_cm'] is None or depth > row['depth_cm']:
            row.update(depth_cm=round(depth, 4), obstacle=k[2], piece=k[0], frame=int(k[3]))
    return out


def alpha_text(a):
    """An arm's alpha for the log: the number, or an envelope (the swing's dip, #80) as its range."""
    if isinstance(a, dict) and 'min' in a:
        return 'dip %.2f..%.2f (mean %.3f, %d frames, max step %.4f/frame)' % (
            a['min'], a['max'], a['mean'], a['frames_dipped'], a['max_step_per_frame'])
    if isinstance(a, dict):
        return 'dip %.2f..%.2f' % (min(a.values()), max(a.values()))
    return a


def whip_frames(swing):
    """{side: frames} the damp_whip stage damped on each arm: its damping turns the arm off the source's rotation by
    design, so the motion check reports those rows; arm_swing_check checks the landed keys instead."""
    return {s: arm['damped_frames'] for s, arm in sorted(((swing.get('whip') or {}).get('arms') or {}).items())
            if arm.get('damped')}


def whip_landed(rec, model, parents, after, problems):
    """A damped arm's every local rotation on the re-sampled bake is its planned key (clearance and travel cannot see
    a roll about the forearm); the worst recorded in rec['after']['whip_landed_worst_deg']."""
    damped = [b for b in model.arm if model.side[b] in whip_frames(rec)]
    if not damped:
        return
    keys = mr.engine_keys(model.rotations(rec['alpha'], getattr(model, 'corr', None)))
    deg, bone, frame = _landed_worst(after, after, {b: keys[b] for b in damped}, parents, damped)
    rec['after']['whip_landed_worst_deg'] = round(deg, 6)
    if deg > SOURCE_FIX_LANDED_TOL_DEG:
        problems.append('damped arm %s at frame %s is %.4f deg off its planned key' % (bone, frame, deg))


def _landed_worst(before, after, plan, parents, bones):
    """(deg, bone, frame): the farthest any of `bones`' local rotations on the re-sampled take (`after`) is from the
    planned key, or from the take's own (`before`) where the plan has none."""
    worst = (0.0, None, None)
    for b in bones:
        by = plan.get(b) or {}
        for k in sorted(after, key=int):
            want = by.get(int(k)) or acclaim.quat_from_matrix(mr._local_rot(before[k], b, parents))
            got = acclaim.quat_from_matrix(mr._local_rot(after[k], b, parents))
            d = mr._norm(mr._rotvec_deg(mr._qmul(got, mr._qconj(want))))
            if d > worst[0]:
                worst = (d, b, int(k))
    return worst


# the source arm fix's keys on the re-sampled take against the plan: each local rotation is two sampled component
# rotations apart (bone and parent), each within the read-back band
SOURCE_FIX_LANDED_TOL_DEG = 2 * PIVOT_READBACK_TOL_DEG


def source_arm_fix(ops, src_seq, samples, parents, bones, n, dt):
    """The source arms' fix (#65 reversals, #77 step-and-holds: mocap_retarget.source_despike; round 4's noise:
    mocap_retarget.source_arm_smooth over the despiked tracks) on the imported take, before any retarget: plan it
    from the sampled source, write the moved rotation keys, re-sample, and check the fix landed (every arm bone's
    local rotation is the planned one, SOURCE_FIX_LANDED_TOL_DEG) and the keys read back within the pivot's band.
    Not "the fix would move nothing more": the low-pass is not idempotent, and a fast real turnaround it leaves
    smooth can still read as a reversal at speed (93_03 rwrist 387: 1.1 then 2.0 deg a frame); what the despike
    would still find on the fixed take is recorded ('after'). Returns (record, samples): the samples are the
    re-sampled source (the input when nothing moved). The record fails the run's rows when it does not pass."""
    plan, rec = mr.source_despike(samples, parents, bones, dt)
    plan, smooth = mr.source_arm_smooth(samples, parents, bones, dt, plan,
                                        distal=mr.distal_bones(mr.CMU_ROLES, parents))
    out = {'tol_dps': mr.REVERSAL_DPS, 'hold_isolation': mr.HOLD_ISOLATION, 'hold_return': mr.HOLD_RETURN,
           'hold_max_s': mr.HOLD_MAX_S, 'bones': rec, 'smooth': smooth, 'applied': bool(plan), 'problems': []}
    if not plan:
        out['passed'] = True
        return out, samples
    plan = mr.engine_keys(plan)         # a key the engine would store as identity is planned as identity
    wrote = _ok(ops.run_file(RETARGET, timeout=1800, MOCAP_RETARGET_ACTION='set_rotations', SEQUENCE=src_seq,
                             ROTATIONS=plan), 'source arm fix keys %s' % src_seq)
    out['keys_written'] = {b: len(by) for b, by in plan.items()}
    out['readback_worst_deg'] = rb = wrote.get('readback_worst_deg')
    if rb is None or rb > PIVOT_READBACK_TOL_DEG:
        out['problems'].append('source arm keys read back %s deg off (band %g)' % (rb, PIVOT_READBACK_TOL_DEG))
    after = _frames(_ok(ops.run_file(RETARGET, timeout=1800, MOCAP_RETARGET_ACTION='sample', SEQUENCE=src_seq,
                                     BONES=sorted(samples[next(iter(samples))]), FRAMES=list(range(n))),
                        'sample fixed source'))
    _, left = mr.source_despike(after, parents, bones, dt)
    out['after'] = {b: {'left': r['left'], 'holds_left': r['holds'], 'would_move': r['frames']}
                    for b, r in left.items() if r['frames']}
    off, bone, frame = _landed_worst(samples, after, plan, parents, bones)
    out['landed_worst'] = {'deg': off, 'bone': bone, 'frame': frame, 'tol_deg': SOURCE_FIX_LANDED_TOL_DEG}
    if off > SOURCE_FIX_LANDED_TOL_DEG:
        out['problems'].append('the source arm fix did not land: %s frame %s is %.4f deg off its plan (band %g)'
                               % (bone, frame, off, SOURCE_FIX_LANDED_TOL_DEG))
    out['passed'] = not out['problems']
    return out, after


def plant_windows(labels, source_frames):
    """{side: [(a, b)]}: each foot's labelled contact phases with the ball down (mocap_retarget.TOE_PLANT_LANDMARKS:
    'ball' and 'both'; a 'heel' phase has the toe in the air) in the take's frames (mocap_pivot.phase_plan)."""
    per_foot, _ = mp.phase_plan(labels, source_frames)
    return {s: [tuple(p['frames']) for p in per_foot[s]['phases'] if p['landmark'] in mr.TOE_PLANT_LANDMARKS]
            for s in mp.SIDES}


def source_toe_fix(ops, src_seq, samples, parents, n, dt, windows):
    """The planted toes' fix (#104, mocap_retarget.toe_plant) on the imported take, before any retarget, as
    source_arm_fix writes the arms': plan it from the sampled source, write the moved toe keys, re-sample, and check
    they landed (SOURCE_FIX_LANDED_TOL_DEG) and read back within the pivot's band. windows: plant_windows, or None
    (no labels, or --no-toe-plant: nothing planned, the record says why). Returns (record, samples)."""
    toes = {s: mr.CMU_ROLES['ball_' + s] for s in 'lr'}
    out = {'cutoff_hz': mr.TOE_PLANT_HZ, 'ease_s': mr.TOE_EASE_S, 'applied': False, 'problems': []}
    if windows is None:
        out.update(passed=True, reason='no contact labels (or --no-toe-plant): the toes are the take\'s')
        return out, samples
    plan, rec = mr.toe_plant(samples, parents, toes, windows, dt)
    out['bones'] = rec
    if not plan:
        out['passed'] = True
        return out, samples
    out['applied'] = True
    plan = mr.engine_keys(plan)
    wrote = _ok(ops.run_file(RETARGET, timeout=1800, MOCAP_RETARGET_ACTION='set_rotations', SEQUENCE=src_seq,
                             ROTATIONS=plan), 'source toe keys %s' % src_seq)
    out['keys_written'] = {b: len(by) for b, by in plan.items()}
    out['readback_worst_deg'] = rb = wrote.get('readback_worst_deg')
    if rb is None or rb > PIVOT_READBACK_TOL_DEG:
        out['problems'].append('source toe keys read back %s deg off (band %g)' % (rb, PIVOT_READBACK_TOL_DEG))
    after = _frames(_ok(ops.run_file(RETARGET, timeout=1800, MOCAP_RETARGET_ACTION='sample', SEQUENCE=src_seq,
                                     BONES=sorted(samples[next(iter(samples))]), FRAMES=list(range(n))),
                        'sample planted source'))
    off, bone, frame = _landed_worst(samples, after, plan, parents, sorted(plan))
    out['landed_worst'] = {'deg': off, 'bone': bone, 'frame': frame, 'tol_deg': SOURCE_FIX_LANDED_TOL_DEG}
    if off > SOURCE_FIX_LANDED_TOL_DEG:
        out['problems'].append('the toe fix did not land: %s frame %s is %.4f deg off its plan (band %g)'
                               % (bone, frame, off, SOURCE_FIX_LANDED_TOL_DEG))
    out['passed'] = not out['problems']
    return out, after


def rest_arm_sides(carry_clip, args, roles, profile):
    """The arms that get a rest pose (#104): a body with no carry clip, its arms with nothing in the hand
    (mocap_retarget.free_arm_sides; a hand is occupied by the profile's held-prop declaration, fitted capsule or not:
    mocap_retarget.held_prop_sides). An armed body (a carry clip) keeps every arm as the carry sets it, its free hand
    included (it rests in the hero's own idle), and so does every proven-OFF: --mocap-arms, --zero-offsets,
    --no-arm-rest."""
    if carry_clip or getattr(args, 'mocap_arms', False) or getattr(args, 'zero_offsets', False) \
            or not getattr(args, 'arm_rest', True):
        return []
    return mr.free_arm_sides(roles, mr.held_prop_sides(profile, roles))


def arm_facing(hinge, source_pose, parents, roles, sides, enabled=True, covered=True, eligible=None):
    """({side: the performer's hinge normal on the source retarget pose, or None}, {side: record}): each free arm's
    facing input (mocap_retarget.source_facing); enabled False (--no-arm-facing): none, said so. covered False (the
    source's keys short of its grid: mocap_retarget.grid_covers): none, FACING_COVERAGE, so the rest is not turned for
    an elbow and shoulder that would then be declined. eligible (a set of sides, one_to_one_arms; None: every side):
    an arm whose upper arm is not retargeted ONE_TO_ONE is not faced (FACING_NOT_ONE_TO_ONE)."""
    normals, recs = {}, {}
    for s in sides:
        if not enabled:
            normals[s], recs[s] = None, {'reason': '--no-arm-facing'}
        elif not covered:
            normals[s], recs[s] = None, {'reason': '%s: the source keys do not cover its sample grid (frames + 1)'
                                                   % mr.FACING_COVERAGE}
        elif eligible is not None and s not in eligible:
            normals[s], recs[s] = None, {'reason': '%s: the upper arm\'s chain is not retargeted ONE_TO_ONE'
                                                   % mr.FACING_NOT_ONE_TO_ONE}
        else:
            normals[s], recs[s] = mr.source_facing((hinge or {}).get(s), source_pose, parents, roles, s)
    return normals, recs


def rest_refusal(arm_rest):
    """[problem]: the free arms whose rest clears the body neither faced nor unfaced on the retarget pose it ships on
    (mocap_retarget.ARM_REST_NOT_CLEAR), and every rest whose clearance on that pose was not measured, faced or not
    ('clear_unknown', or no clear_cm: no forearm or torso capsule, no station measured, today's rest not measurable
    where it ships; ARM_UNMEASURED): the run stops before the bake on any. Such a rest is never faced (arm_rest_pose
    declines the facing first: nothing measures the faced arm), so this refuses today's rest; with the facing on or
    off alike, since the landed gate would fail that arm after the writes anyway (no reference read: verdict
    unknown). RETIRED for a swung arm (arm_rest['pair']['swung'], w36 review): its rest's turn-out no longer sets
    where it plays (the swing puts the performer's chest-relative humerus on every frame, whatever the rest's aim),
    so the rest clearing the body on the retarget pose says nothing about the take; the stage's push and the absolute
    margin read on every frame (FREE_ARM_UNDER_MARGIN, stage and landed) are that arm's clearance check. Its
    ARM_UNMEASURED still refuses (no clearance can be read for it anywhere)."""
    out = []
    swung = set(((arm_rest or {}).get('pair') or {}).get('swung') or [])
    for s, r in sorted(((arm_rest or {}).get('arms') or {}).items()):
        if mr.ARM_REST_NOT_CLEAR in (r.get('problems') or []) and s not in swung:
            out.append('arm %s rest: %s (%s)' % (s, mr.ARM_REST_NOT_CLEAR, r.get('reason')))
        elif r.get('clear_unknown') or r.get('clear_cm') is None:
            out.append('arm %s rest: %s, its clearance on the pose it ships on unknown (%s)' % (
                s, mr.ARM_UNMEASURED, r.get('reason')))
    return out


def guard_step_line(body, s, st):
    """One stage line: the free arm's largest applied step per stage frame on each guard channel
    (mocap_retarget.free_arm_steps), where and what was giving back there, the frames each leg eased, and any step
    above the rate with its cause (PROBLEMS when none explains it: FREE_ARM_GUARD_STEP)."""
    def one(name, w):
        if not w:
            return '%s -' % name
        return '%s %+.3f at %s->%s (%s%s)' % (name, w['deg'], w['frame'], w['to'], w['cause'],
                                              (', ' + '+'.join(w['legs'])) if w.get('legs') else '')
    e = st.get('eased') or {}
    over = st.get('over_rate') or []
    return '%s arm %s guard steps per stage frame (rate %s): %s; %s; %s%s; eased side %s, flex %s, past straight %s, ' \
           'own axis %s frame(s); over the rate %d (%s)%s' % (
               body, s, st.get('rate_deg_per_frame'), one('elbow in-plane', st.get('elbow_in_plane')),
               one('out of plane', st.get('elbow_out_of_plane')), one('own axis', st.get('own_axis')),
               ('; ' + one('shoulder', st.get('shoulder'))) if 'shoulder' in e else '',
               e.get('side', '-'), e.get('flex', '-'), e.get('past_straight', '-'), e.get('own_axis', '-'), len(over),
               ', '.join('%s %s->%s %+.3f %s' % (o['channel'], o['frame'], o['to'], o['deg'], o['cause'])
                         for o in over[:6]) or 'none',
               ('; PROBLEMS %s' % st['problem']) if st.get('problem') else '')


def clearance_problem_text(p, clr):
    """One free arm clearance problem of the stage's record (free_arm_align's 'clearance'), with the frames it names:
    FREE_ARM_UNDER_MARGIN with each frame's depth under the margin, SHOULDER_PUSH_SHORT with each frame's gap."""
    if p == mr.FREE_ARM_UNDER_MARGIN:
        below = clr.get('below_floor') or {}
        return '%s on %d frame(s) (%s)' % (p, len(below), ', '.join(
            '%s %.4f cm under' % (k, v['depth_cm']) for k, v in list(below.items())[:12]))
    if p == mr.SHOULDER_PUSH_SHORT:
        short = clr.get('short') or []
        return '%s on %d frame(s) (%s)' % (p, len(short), ', '.join(short[:12]))
    if p == mr.FREE_ARM_WORSE_THAN_BAKE:
        fr = clr.get('worse_than_bake') or []
    elif p == mr.ARM_UNMEASURED:
        fr = sorted(set(clr.get('unmeasured') or []) | set(clr.get('unmeasured_frames') or []), key=int)
    else:
        return p
    return '%s on %d frame(s) (%s)' % (p, len(fr), ', '.join(fr[:12]))


def arm_rest_lines(body, arm_rest, arm_pose):
    """The stage output's lines for the free arms' rest (#104) and the arm pose measure: one per rested arm (its turn,
    wrist and clearance), and one per arm the measure has a named problem for (mocap_retarget.ARM_*: report-only,
    printed so a fallback is never silent)."""
    out = []
    for s, r in sorted(((arm_rest or {}).get('arms') or {}).items()):
        out.append('%s arm %s rest: out %s deg, wrist straightened by %s deg, clear %s cm%s' % (
            body, s, r.get('out_deg'), r.get('wrist_deg'), r.get('clear_cm'),
            ('; PROBLEMS %s' % ', '.join(r['problems'])) if r.get('problems') else ''))
        src = ((arm_rest or {}).get('facing') or {}).get(s)
        fc = r.get('facing') or {}
        if src is not None or fc:
            sup = (src or {}).get('support') or {}
            out.append('%s arm %s facing: %s' % (body, s, (
                'turned %+.2f deg about the upper arm (%s at no turn-out, %s per deg out; hinge %s deg out of the '
                'arm\'s plane); out %s deg faced vs %s unfaced, clear %s cm faced vs %s (on the retarget pose); source '
                'hinge %s frame(s) bent, held-out %s deg, neutral bent %s deg'
                % (fc['deg'], fc.get('at_zero_deg'), fc.get('per_out_deg'), fc.get('out_of_plane_deg'),
                   r.get('out_deg'), fc.get('unfaced_out_deg'), r.get('clear_cm'), fc.get('unfaced_clear_cm'),
                   sup.get('frames'), sup.get('holdout_deg'), (src or {}).get('neutral_flex_deg')))
                if fc.get('deg') is not None else
                'DECLINED (%s): the rest keeps its plane' % ((src or {}).get('reason') or fc.get('reason'))))
    pair = (arm_rest or {}).get('pair') or {}
    for s, p in sorted((pair.get('arms') or {}).items()):
        out.append('%s arm %s pair: %s' % (body, s, (
            'swung %s deg onto the rest\'s chest-relative aim (%d round(s), the source humerus moved %s deg)' % (
                p['swing_deg'], pair.get('rounds', 0), (pair.get('moved_by_arm') or {}).get(s))
            if p.get('swing_deg') is not None else 'NOT swung (%s): the neutral and the rest as before the swing'
            % p.get('reason'))))
    own = (arm_rest or {}).get('own_axis') or {}
    for s, r in sorted((own.get('arms') or {}).items()):
        att = r.get('attenuation') or {}
        out.append('%s arm %s own axis: performer %s deg off, %s%s' % (
            body, s, r.get('cone_deg'), 'twist read about it' if r.get('applied') else r.get('reason'),
            ('; eased on %d frame(s), least %s, to keep the hand out of the body' % (att['frames'], att['least']))
            if att.get('frames') else ''))
        el = r.get('elbow')
        if el:
            g = el.get('guard') or {}
            out.append('%s arm %s elbow: %s%s' % (
                body, s, ('the performer\'s flexion in its own hinge plane (rest %s deg; flexion side by %s, '
                          'dominance %s)' % (el.get('rest_deg'), el.get('method'), el.get('dominance')))
                if el.get('applied') else el.get('reason'),
                ('; eased on %d frame(s), least %s, to keep the hand out of the body' % (g['frames'], g['least']))
                if g.get('frames') else ''))
            sh = g.get('shoulder')
            if sh is not None:
                w = sh.get('wrist') or {}
                short = sh.get('short') or []
                out.append('%s arm %s shoulder push: %d frame(s) need it (median %s, most %s deg), %d pushed at the '
                           'bounded rate (%s-%s deg/s), at most %s deg/s and %s cm/s at the wrist; short of the '
                           'margin at the reach %d (%s), under it as pushed %d (left to the elbow); wrist moved at '
                           'most %s cm' % (
                               body, s, sh.get('need_frames', 0), sh.get('need_median_deg'), sh.get('need_most_deg'),
                               sh.get('frames', 0), (sh.get('rate_deg_s') or {}).get('least'),
                               (sh.get('rate_deg_s') or {}).get('most'), sh.get('speed_deg_s'), sh.get('wrist_cm_s'),
                               len(short), ', '.join(short[:8]) or '-', len(sh.get('left') or []),
                               w.get('most_disp_cm')))
        st = r.get('steps')
        if st:
            out.append(guard_step_line(body, s, st))
        clr = r.get('clearance') or {}
        if clr:
            out.append('%s arm %s clearance read: %s of %s frame(s) measured on the bake, %s not sampled; %s under the '
                       'margin (absolute)' % (
                           body, s, clr.get('frames', 0) - clr.get('frames_unmeasured_bake', 0), clr.get('frames'),
                           clr.get('frames_unsampled'),
                           len(clr['under_margin']) if 'under_margin' in clr else '-'))
        for p in clr.get('problems') or []:
            out.append('%s arm %s keys: PROBLEMS %s' % (body, s, clearance_problem_text(p, clr)))
    for s, lc in sorted((own.get('landed_clearance') or {}).items()):
        st1 = lc.get('stage1')
        out.append('%s arm %s landed: %s of %s frame(s) measured, least %s cm, %d under the margin, %d worse than the '
                   'bake (%s), %d unmeasured, %d closer above the margin (most %s cm)%s' % (
                       body, s, lc.get('measured'), lc.get('frames'), lc.get('least_cm'),
                       len(lc.get('under_margin') or []), len(lc.get('worse_than_bake') or []),
                       lc.get('reference', 'incoming'),
                       len(lc.get('unmeasured') or []), len(lc.get('lost_above_margin') or {}),
                       max((lc.get('lost_above_margin') or {}).values(), default=0.0),
                       ('; the bake before the facing: least %s cm, the faced rest brought the arm into the body on '
                        '%d frame(s) before the stage' % (st1.get('least_unfaced_cm'),
                                                          len(st1.get('introduced_penetration') or {})))
                       if st1 else ''))
    if own.get('problems'):
        out.append('%s free arm keys: PROBLEMS %s' % (body, '; '.join(own['problems'])))
    for s, a in sorted(((arm_pose or {}).get('arms') or {}).items()):
        if a.get('problems'):
            out.append('%s arm %s pose measure: PROBLEMS %s' % (body, s, ', '.join(a['problems'])))
    return out


def free_arm_write(ops, baked, n, profile, roles, parents, rest_local, source_axis, sides, source_flex=None,
                   source_grid=None, dt=mr.STAGE_DT, shoulder=False, unfaced=None, drop=None, shipped=None):
    """(record, model or None): each free arm's own axis on the bake (mocap_retarget.free_arm_align, round 24):
    sample the arms (and what arm_pose_measure places), turn each upper arm's delta off its rest onto its own axis,
    play each elbow at the performer's flexion in its own hinge plane (source_flex: mocap_retarget.source_elbow_hinge
    per source frame; FREE_ELBOW, round 25), each eased where it would take the hand into the body
    (mocap_retarget.free_elbow_guard, free_arm_ease), and write those arms' keys. The source's frames pair with the
    bake's by index only on one time grid: source_grid (mocap_retarget.sample_grid of the source's sample) must be
    the bake's, else every elbow keeps the bake's, said why.
    sides: rest_arm_sides' (an arm with nothing in its hand on a body with no carry clip). rest_local: every arm
    bone's local rotation on the target retarget pose; source_axis:
    mocap_retarget.pairing_axes. No free arm: nothing read or written. record: {'applied', 'arms' (free_arm_align's
    record), 'keys_written', 'readback_worst_deg', 'dt_s', 'dt_from', 'reason'}. unfaced {side: {bone: [w, x, y, z]}}
    (the faced rest's facing.unfaced_local_q): the guards keep to the bake before the facing (free_arm_align's
    unfaced), not the faced bake they are given; shipped (the rest pair's 'shipped_shift'): a swung arm's guards keep
    to the bake the pair before the swing would have made (free_arm_align's shipped); shoulder: the sides to push
    (the swung ones). dt: the frame spacing (s) the guards'
    rate is per frame of when the bake's own grid is not known; the bake's grid (its length over its frame
    intervals) sets it when it is, since the guards step over the bake's frames. drop (callable): run when anything
    before the write raises (the run deletes the bake: it does not stand with arms it could not plan), then the
    exception goes on. model.sent_keys: the keys as written (engine_keys), which free_arm_check compares landing
    against."""
    if not sides:
        return {'applied': False, 'arms': {}, 'reason': 'no free arm'}, None
    try:        # everything before the write: an exception here drops the bake (drop) before it propagates
        # the pelvis named, not only where it hosts a capsule: the shoulder's abduction axis reads the torso's; and
        # every bone the arms' body sits on (mr.arm_body_bones: colliders.body_shapes, #120)
        bones = free_arm_bones(profile, roles, parents)
        sampled = _ok(ops.run_file(RETARGET, timeout=1800, MOCAP_RETARGET_ACTION='sample', SEQUENCE=baked,
                                   BONES=bones, FRAMES=list(range(n))), 'sample free arms %s' % baked)
        if not _frames(sampled):
            return {'applied': False, 'arms': {}, 'unread': True,
                    'reason': '%s: the bake sampled no frame: nothing read, nothing written' % mr.ARM_UNMEASURED}, None
        nf = _non_finite(_frames(sampled))
        if nf:      # nothing planned from it, nothing written: the check fails the row ('unread')
            return {'applied': False, 'arms': {}, 'unread': True,
                    'reason': '%s: the bake sampled non-finite on %d bone frame(s) (%s): nothing written' % (
                        mr.ARM_NON_FINITE, len(nf), ', '.join('%s %s' % fb for fb in nf[:8]))}, None
        grid = mr.sample_grid(sampled)
        if source_flex is not None and not mr.same_grid(source_grid, grid):
            why = ('the bake\'s time grid (%s) is not the source\'s (%s): its frames cannot be paired by index'
                   % (_grid_text(grid), _grid_text(source_grid)))
            source_flex = {s: {'flex': None, 'method': (source_flex.get(s) or {}).get('method'), 'reason': why}
                           for s in sides}
        dt_from = 'the caller (the bake\'s grid not known)'
        if grid and grid['frames'] > 0 and grid['length_s'] > 0.0:
            dt, dt_from = grid['length_s'] / grid['frames'], 'the bake\'s grid'
        model, arms = mr.free_arm_align(_frames(sampled), parents, roles, rest_local, source_axis, sides,
                                        profile=profile, source_flex=source_flex, dt=dt, shoulder=shoulder,
                                        unfaced=unfaced, shipped=shipped)
        rotations = model.rotations({'l': 1.0, 'r': 1.0}, model.corr)
        # the keys as sent (near-identity keys snapped, mr.engine_keys): what landing is compared against
        model.sent_keys = mr.engine_keys(rotations)
    except Exception:
        if drop is not None:
            drop()
        raise
    rec = {'applied': bool(rotations), 'arms': arms, 'dt_s': dt, 'dt_from': dt_from}
    if not rotations:
        rec['reason'] = ('no free arm has a performer axis off its own or an elbow to play: the bake is the arm, '
                         'nothing written')
        return rec, model
    wrote = _ok(ops.run_file(RETARGET, timeout=1800, MOCAP_RETARGET_ACTION='set_rotations', SEQUENCE=baked,
                             ROTATIONS=model.sent_keys), 'free arm keys %s' % baked)
    rec['keys_written'] = {b: len(by) for b, by in rotations.items()}
    rec['readback_worst_deg'] = wrote.get('readback_worst_deg')
    return rec, model


def free_shoulder_frames(rec, model):
    """{side: [frame]}: the frames each free arm's shoulder correction (mocap_retarget THE SHOULDER PUSH) turns, as
    written (for the record; the motion check does not exempt them: the correction is in the model's turns, taken out,
    and the rest banded). None written: {}."""
    if not (rec or {}).get('applied') or model is None:
        return {}
    return {s: sorted(by, key=int) for s, by in (getattr(model, 'corr', None) or {}).items() if by}


def _grid_text(g):
    return 'not known' if not g else '%d frames over %.4f s' % (g['frames'], g['length_s'])


FREE_ARM_LANDED_TOL_CM = 1e-3
# A free arm's joints (clavicle, shoulder, elbow, wrist) on the re-sampled bake against the plan's positions: the
# landed rotation band (SOURCE_FIX_LANDED_TOL_DEG, 2e-3 deg) on each of the four joints over the ~80 cm from the
# clavicle to the wrist moves the wrist at most ~0.011 cm, float32 positions ~1e-5 cm; a joint carried off its parent
# (a translated subtree, rotations intact) moves centimetres. SWING_AFTER_TOL_CM's band.
FREE_ARM_LANDED_POS_TOL_CM = 0.05
FREE_ARM_JOINT_ROLES = ('clavicle_', 'upperarm_', 'lowerarm_', 'hand_')


def _finite(v):
    if isinstance(v, (list, tuple)):
        return all(_finite(x) for x in v)
    try:
        return math.isfinite(float(v))
    except (TypeError, ValueError):
        return False


def _non_finite(frames):
    """[(frame, bone)]: every entry of frames {frame: {bone: (pos, rot)}} with a value that is not a finite number."""
    return [(str(k), b) for k, fr in (frames or {}).items() for b, v in (fr or {}).items() if not _finite(list(v))]


_NAN3 = ((float('nan'),) * 3,) * 3


def _rot_or_nan(q):
    """A key's rotation matrix, or one of NaNs where the key is not a finite non-zero quaternion (reported by the
    checks as ARM_NON_FINITE rather than raised here)."""
    if q is None or not _finite(list(q)):
        return _NAN3
    try:
        return acclaim.matrix_from_quat(q)
    except acclaim.AcclaimError:
        return _NAN3


def _keyed_pose(frames, parents, keys):
    """{frame: {bone: (pos, rot)}}: `frames` (component space) with the local rotation of each bone `keys` names on a
    frame ({bone: {frame: [w, x, y, z]}}) replaced by that key, every bone below carried down the hierarchy (local
    translations kept): the pose the engine plays from those keys."""
    out = {}
    for k, fr in frames.items():
        depth = {}

        def d(b):
            if b not in depth:
                p = parents.get(b)
                depth[b] = 0 if p is None or p not in fr else d(p) + 1
            return depth[b]
        pose = {}
        for b in sorted(fr, key=d):
            p = parents.get(b)
            by = keys.get(b) or {}
            q = by.get(str(k), by.get(k) if not isinstance(k, str) else by.get(int(k) if k.isdigit() else k))
            if p is None or p not in fr:
                pose[b] = fr[b] if q is None else (fr[b][0], _rot_or_nan(q))
                continue
            pr_t = acclaim.transpose(mr._m(fr[p][1]))
            loc_t = acclaim.mat_vec(pr_t, [fr[b][0][i] - fr[p][0][i] for i in range(3)])
            loc_r = acclaim.mat_mul(pr_t, mr._m(fr[b][1])) if q is None else _rot_or_nan(q)
            pp, prr = pose[p]
            pose[b] = ([pp[i] + v for i, v in enumerate(acclaim.mat_vec(prr, loc_t))], acclaim.mat_mul(prr, loc_r))
        out[str(k)] = pose
    return out


def _landing_plan(model):
    """{frame: {bone: (pos, rot)}}: what the free arm stage expects to land. The keys it sent (model.sent_keys, near-
    identity keys snapped: mr.engine_keys) played on the bake it read; none sent: that bake. A model the run did not
    write through (no sent_keys): its own plan (frames_at with its shoulder correction)."""
    sent = getattr(model, 'sent_keys', None)
    if sent is not None:
        return _keyed_pose({str(k): v for k, v in model.frames.items()}, model.parents, sent)
    planned = (model.frames_at({'l': 1.0, 'r': 1.0}, corr=getattr(model, 'corr', None))
               if hasattr(model, 'frames_at') else model.frames)
    return {str(k): v for k, v in planned.items()}


def _landed_geometry(rec, model, after, roles, planned):
    """[problem] (and rec['landed_positions']): every geometry the check reads finite (ARM_NON_FINITE: the bake as
    sampled before the stage, the plan, what landed; a NaN compares false and would pass every gap), and each free
    arm's joints (FREE_ARM_JOINT_ROLES), written or not, on what landed within FREE_ARM_LANDED_POS_TOL_CM of the
    plan's positions and SOURCE_FIX_LANDED_TOL_DEG of its rotations on every frame of the stage (a joint not read there
    fails): the rotations of the written bones alone pass a hand subtree carried off its forearm, or a hand rolled on
    an arm nothing was written to. planned: _landing_plan's."""
    probs = []
    got = {str(k): v for k, v in (after or {}).items()}
    for name, frames in (('the bake the stage read', model.frames), ('the plan', planned), ('what landed', got)):
        bad = _non_finite(frames)
        if bad:
            probs.append('free arms: %s in %s on %d bone frame(s) (%s)' % (
                mr.ARM_NON_FINITE, name, len(bad), ', '.join('%s %s' % fb for fb in bad[:8])))
    roles = roles or getattr(model, 'roles', None) or {}
    worst, worst_r, missing = (0.0, None, None), (0.0, None, None), []
    for s in sorted(rec.get('arms') or {}):
        for r in FREE_ARM_JOINT_ROLES:
            b = roles.get(r + s)
            if not b:
                continue
            for k in (str(x) for x in model.keys):
                want = (planned.get(k) or {}).get(b)
                have = (got.get(k) or {}).get(b)
                if want is None or have is None:
                    missing.append('%s %s' % (k, b))
                    continue
                if not (_finite(list(want)) and _finite(list(have))):
                    continue        # said above
                d = math.sqrt(sum((have[0][i] - want[0][i]) ** 2 for i in range(3)))
                if d > worst[0]:
                    worst = (d, b, k)
                a = mr._rot_angle(acclaim.mat_mul(mr._m(have[1]), acclaim.transpose(mr._m(want[1]))))
                if a > worst_r[0]:
                    worst_r = (a, b, k)
    rec['landed_positions'] = {'tol_cm': FREE_ARM_LANDED_POS_TOL_CM, 'tol_deg': SOURCE_FIX_LANDED_TOL_DEG,
                               'missing': missing,
                               'worst': {'cm': round(worst[0], 6), 'bone': worst[1], 'frame': worst[2]},
                               'worst_rotation': {'deg': round(worst_r[0], 6), 'bone': worst_r[1], 'frame': worst_r[2]}}
    if missing:
        probs.append('free arms: %s, joint(s) not read on the plan or on what landed (%s)' % (
            mr.ARM_UNMEASURED, ', '.join(missing[:8])))
    if worst[0] > FREE_ARM_LANDED_POS_TOL_CM:
        probs.append('the free arm joints did not land where planned: %s position %.4f cm off the plan at frame %s '
                     '(band %g cm)' % (worst[1], worst[0], worst[2], FREE_ARM_LANDED_POS_TOL_CM))
    if worst_r[0] > SOURCE_FIX_LANDED_TOL_DEG:
        probs.append('the free arm joints did not land as planned: %s rotation %.4f deg off the plan at frame %s '
                     '(band %g deg)' % (worst_r[1], worst_r[0], worst_r[2], SOURCE_FIX_LANDED_TOL_DEG))
    return probs


def free_arm_check(rec, model, after, profile=None, roles=None, unfaced=None, shipped=None, swung=()):
    """rec with 'problems' and 'passed': the free arms' keys read back within PIVOT_READBACK_TOL_DEG and, on the
    re-sampled bake (after: {frame: {bone: (pos, rot)}}), every written arm bone within SOURCE_FIX_LANDED_TOL_DEG of
    the plan ('landed_worst'); every problem the plan recorded (written or not). With profile and roles, the
    clearance as it LANDED (review of 19027d1: the plan's verdict was forwarded, so a hand put anywhere passed):
    'landed_clearance' {side: ...}, each frame's forearm and hand against the body's capsules on `after` against the
    reference bake: FREE_ARM_WORSE_THAN_BAKE on a frame under min(margin, the reference gap) (by more than
    FREE_ARM_LANDED_TOL_CM), ARM_UNMEASURED on a frame measured coming in and not on what landed (each frame named:
    'unmeasured'); 'lost_above_margin' {frame: cm} where it kept the margin but came closer than it came in
    (reported). The reference ('reference'): with unfaced {side: {bone: [w, x, y, z]}} (the rest's
    facing.unfaced_local_q), the bake as the unfaced rest would have made it (mocap_retarget.unfaced_estimate on the
    incoming bake: exact for a ONE_TO_ONE arm, everything below the upper arm riding), so the facing cannot spend the
    clearance today's rest had; else the bake the stage was given (model.frames, sampled before the write). With it,
    'stage1' (reported): 'introduced_penetration' {frame: cm} where the unfaced bake was out of the body and the faced
    one came in in it, 'worse_than_unfaced' (the frames of the verdict, as cm), 'least_unfaced_cm'.
    Second review of 3b89fec: the verdict compares each part (forearm, hand) against each capsule as well as the least
    gap ('worse_parts' {frame: ['capsule/piece']}); a faced arm whose elbow the stage declined is FACED_WITHOUT_ELBOW;
    a bake that sampled nothing (free_arm_write's 'unread') fails; frame keys are read as strings on both sides.
    shipped {side: {bone: [w, x, y, z]}} (the rest pair's 'shipped_shift'): that side's reference is the bake the pair
    before the swing would have made (mocap_retarget.pair_estimate on the incoming bake; 'reference' 'shipped_estimate'),
    in place of the unfaced estimate. An arm THE SHOULDER PUSH ran on is read on the absolute margin as well
    (mocap_retarget.under_margin_record on what landed: FREE_ARM_UNDER_MARGIN, no tolerance, each frame with its depth;
    'below_floor', 'under_margin_cm'). swung (sides whose source upper arm the rest pair swung): one the stage did not
    push is SWUNG_WITHOUT_PUSH (the swing is only ever played with the push that gives the body its room)."""
    rec = dict(rec)
    problems = []
    planned = _landing_plan(model) if model is not None else None
    got_at = {str(k): v for k, v in (after or {}).items()}
    if rec.get('applied'):
        rb = rec.get('readback_worst_deg')
        if rb is None or not _finite(rb) or rb > PIVOT_READBACK_TOL_DEG:
            problems.append('free arm keys read back %s deg off (band %g)' % (rb, PIVOT_READBACK_TOL_DEG))
        worst = (0.0, None, None)
        for k, fr in planned.items():
            for b in rec.get('keys_written') or {}:
                got = (got_at.get(k) or {}).get(b)
                d = 180.0 if got is None or not _finite(list(got)) or not _finite(list(fr[b])) else mr._rot_angle(
                    acclaim.mat_mul(mr._m(got[1]), acclaim.transpose(mr._m(fr[b][1]))))
                if d > worst[0]:
                    worst = (d, b, k)
        rec['landed_worst'] = {'deg': round(worst[0], 6), 'bone': worst[1], 'frame': worst[2]}
        if worst[0] > SOURCE_FIX_LANDED_TOL_DEG:
            problems.append('the free arm keys did not land: %s %.4f deg off the plan at frame %s' % (
                worst[1], worst[0], worst[2]))
    if model is not None and rec.get('arms'):
        problems.extend(_landed_geometry(rec, model, after, roles, planned))
    for s, a in sorted((rec.get('arms') or {}).items()):        # what the plan recorded, written or not
        clr = a.get('clearance') or {}
        for p in clr.get('problems') or []:     # the plan's hand deeper in the body than the bake's, or not read
            if p == mr.ARM_BODY_INCOMPLETE:     # the body it was read against misses a segment (#120)
                problems.append('free arm %s: %s (%s)' % (s, p, (a.get('body') or {}).get('reason')))
                continue
            problems.append('free arm %s: %s' % (s, clearance_problem_text(p, clr)))
        att = a.get('attenuation') or {}
        if att.get('unresolved'):           # the own axis' ease could not reach every floor (the stricter of two)
            problems.append('free arm %s: %s on %d frame(s) (%s)' % (s, mr.FREE_ARM_EASE_UNRESOLVED, len(
                att['unresolved']), ', '.join(str(k) for k in att['unresolved'][:12])))
        st = a.get('steps') or {}
        if st.get('problem'):               # a guard step above the rate no recorded bound explains
            bad = [o for o in st.get('over_rate') or [] if o['cause'] == 'unexplained']
            problems.append('free arm %s: %s on %d edge(s) (%s)' % (s, st['problem'], len(bad), ', '.join(
                '%s %s->%s %+.3f' % (o['channel'], o['frame'], o['to'], o['deg']) for o in bad[:6])))
    if rec.get('unread'):
        problems.append('free arms: %s' % rec.get('reason'))
    for s, u in sorted((unfaced or {}).items()):
        # a faced rest was turned for the performer's elbow: an arm whose elbow the stage then declined (or never
        # read) ships a turned rest with nothing it was turned for (second review of 3b89fec)
        a = (rec.get('arms') or {}).get(s) or {}
        if u and not (a.get('elbow') or {}).get('applied'):
            problems.append('free arm %s: %s (%s)' % (s, mr.FACED_WITHOUT_ELBOW, (a.get('elbow') or {}).get('reason')
                                                      or 'no elbow read'))
    for s in sorted(swung or ()):
        a = (rec.get('arms') or {}).get(s) or {}
        if (((a.get('elbow') or {}).get('guard') or {}).get('shoulder')) is None:
            problems.append('free arm %s: %s (%s)' % (s, mr.SWUNG_WITHOUT_PUSH, (a.get('elbow') or {}).get('reason')
                                                      or (a.get('elbow') or {}).get('guard', {}).get('reason')
                                                      or 'the stage did not push it'))
        if not (shipped or {}).get(s):
            # a swung arm's reference is the bake the pair before the swing would have made: with none, the
            # incoming (swung) bake would stand in for it and excuse what the swing itself put under the margin
            problems.append('free arm %s: %s, swung with no reference for the bake before the swing' % (
                s, mr.ARM_UNMEASURED))
    if model is not None and profile is not None and roles is not None and rec.get('arms'):
        rec['landed_clearance'] = landed = {}
        prof = mr._body_only(profile)
        margin = float((prof.get('colliders') or {}).get('margin_cm', 0.0))
        got = {str(k): v for k, v in (after or {}).items()}
        came = {str(k): v for k, v in model.frames.items()}
        for s in sorted(rec['arms']):
            inc_uns, fin_uns, inc_d, fin_d, pre_d, inc_x, pre_x = {}, {}, {}, {}, {}, {}, {}
            inc = mr.arm_body_clearance(came, model.parents, roles, prof, s, unsampled=inc_uns, detail=inc_d,
                                        detail_excused=inc_x)
            fin = mr.arm_body_clearance(got, model.parents, roles, prof, s, unsampled=fin_uns, detail=fin_d)
            u = (unfaced or {}).get(s)
            sp = (shipped or {}).get(s)
            pre = {}
            if sp:      # the bake the pair before the swing would have made: the verdict's reference
                est = mr.pair_estimate(came, model.parents, roles, s, sp)
                pre = mr.arm_body_clearance(est, model.parents, roles, prof, s, unsampled={}, detail=pre_d,
                                            detail_excused=pre_x)
            elif u:     # the bake before the facing, where the rest was faced: the verdict's reference
                faced_local = {b: model.carry[b] for b in u}
                est = mr.unfaced_estimate(came, model.parents, roles, s, faced_local, u)
                pre = mr.arm_body_clearance(est, model.parents, roles, prof, s, unsampled={}, detail=pre_d,
                                            detail_excused=pre_x)
            # the intended reference on every frame: a faced arm's is the unfaced estimate alone (a frame it cannot
            # read is unknown below, never the faced bake standing in for it); an unfaced arm's the incoming bake
            if sp or u:
                ref, ref_d, ref_x = pre, pre_d, pre_x
            else:
                ref, ref_d, ref_x = inc, inc_d, inc_x
            ref_d = {k: ref_d.get(k) or {} for k in ref}
            ref_x = {k: ref_x.get(k) or {} for k in ref}
            # each part (forearm, hand) against each capsule, as well as the least of all: no part may end under
            # its part_floor (min(margin, its own reference gap to that capsule); the margin where the reference had
            # no gap for it), the guards' rule and tolerance (mocap_retarget.parts_worse)
            parts = {}
            for k in ref:
                if k not in fin:
                    continue
                bad = mr.parts_worse(fin_d.get(k), ref_d[k], ref_x[k], margin)
                if bad or fin[k][0] < min(margin, ref[k][0]) - mr.PART_TOL_CM:
                    parts[k] = bad
            worse = sorted(parts, key=int)
            lost = sorted((k for k in inc if k not in fin), key=int)
            # coverage: every frame of the stage measured on the reference and on what landed, or the verdict is
            # unknown (an arm with no reference read at all included: nothing proves it clear)
            keys = [str(k) for k in model.keys]
            unknown = sorted((k for k in keys if k not in ref or k not in fin), key=int)
            one = {'frames': len(model.keys), 'measured': len(fin), 'worse_than_bake': worse, 'unmeasured': lost,
                   'worse_parts': {k: sorted(parts[k]) for k in worse},
                   'worse_detail': {k: parts[k] for k in worse if parts[k]},
                   'verdict': 'unknown' if unknown else ('worse' if worse else 'clear'),
                   'unknown_frames': unknown,
                   'reference': 'shipped_estimate' if sp else 'unfaced_estimate' if u else 'incoming',
                   'least_cm': round(min(c for c, _ in fin.values()), 4) if fin else None,
                   'under_margin': sorted((k for k in fin if fin[k][0] < margin - 1e-6), key=int),
                   'lost_above_margin': {k: round(inc[k][0] - fin[k][0], 4) for k in sorted(inc, key=int)
                                         if k in fin and fin[k][0] >= margin - 1e-6
                                         and fin[k][0] < inc[k][0] - FREE_ARM_LANDED_TOL_CM}}
            if worse:
                problems.append('free arm %s: %s on what landed, %d frame(s) (%s)' % (
                    s, mr.FREE_ARM_WORSE_THAN_BAKE, len(worse), ', '.join(worse[:12])))
            if unknown:
                problems.append('free arm %s: %s, the verdict unknown on %d frame(s) not measured on the reference '
                                'or on what landed (%s)' % (s, mr.ARM_UNMEASURED, len(unknown), ', '.join(unknown[:12])))
            if (((rec['arms'][s].get('elbow') or {}).get('guard') or {}).get('shoulder')) is not None:
                # a pushed arm on the absolute margin, as landed: no tolerance, each frame with its depth
                um = mr.under_margin_record(fin, ref, margin, keys)
                one.update(below_floor=um['below_floor'], under_margin_cm=um['under_margin_cm'],
                           under_margin=um['under_margin'])
                if um['below_floor']:
                    if one['verdict'] == 'clear':
                        one['verdict'] = 'under_margin'
                    problems.append('free arm %s: %s on what landed, %d frame(s) (%s)' % (
                        s, mr.FREE_ARM_UNDER_MARGIN, len(um['below_floor']), ', '.join(
                            '%s %.4f cm under' % (k, v['depth_cm']) for k, v in list(um['below_floor'].items())[:12])))
                # the push's steps on what landed (the keys as the engine stores them), against the absolute bound
                # read on the arm as landed: the plan's own check ran before the keys were set for the engine
                dt = ((rec['arms'][s].get('steps') or {}).get('rate_deg_per_frame') or (
                    mr.GUARD_RATE_DEG_PER_S * mr.STAGE_DT)) / mr.GUARD_RATE_DEG_PER_S
                # (a frame missing either joint is ARM_UNMEASURED above: nothing to read a step on)
                lk = [k for k in keys if all(b in (got.get(k) or {}) for b in (roles['upperarm_' + s],
                                                                                roles['hand_' + s]))]
                val, off = mr.played_shoulder(model, roles, s, played=got, keys=lk)
                bound = mr.shoulder_rate(lk, mr.wrist_lever(got, roles, s, lk), dt)
                worst, over = mr._channel_steps(lk, val, bound, {})
                one['shoulder_step'] = worst
                if over or off[0] > mr.GUARD_STEP_TOL_DEG:
                    problems.append('free arm %s: %s on what landed, the shoulder push %s' % (
                        s, mr.FREE_ARM_GUARD_STEP, ', '.join(
                            ['%s->%s %+.4f deg' % (o['frame'], o['to'], o['deg']) for o in over[:6]]
                            + (['%.4f deg off its axis at frame %s' % off] if off[0] > mr.GUARD_STEP_TOL_DEG
                               else []))))
            if u and not sp:
                one['stage1'] = {
                    'estimated': True,
                    'introduced_penetration': {k: round(inc[k][0], 4) for k in sorted(inc, key=int)
                                               if k in pre and pre[k][0] >= 0.0 > inc[k][0]},
                    'worse_than_unfaced': {k: round(fin[k][0], 4) for k in sorted(fin, key=int)
                                           if k in pre and fin[k][0] < min(margin, pre[k][0]) - FREE_ARM_LANDED_TOL_CM},
                    'least_unfaced_cm': round(min(c for c, _ in pre.values()), 4) if pre else None}
            landed[s] = one
    rec['problems'] = problems
    rec['passed'] = not problems
    return rec


def intake_mesh_path(body):
    """The intake's mesh dump for a body (the report-only cap row reads it; mocap_intake keys the stage on it)."""
    return os.path.join(os.path.dirname(HERE), 'Saved', 'MotionTerminalTests', 'intake', body + '_mesh.json')


def twist_helper_stage(ops, baked, n, body, profile, roles, parents, ref_local, dt):
    """The twist helpers (twist_helpers.py), last on the arms, before the final re-sampling. Each fitted upper-arm
    helper of the profile (keyed_entries) is keyed on the bake as the arm stages left it, every arm alike: its
    parent's roll since the reference pose and every bone between parent and helper read off the bake (sample_bones),
    the helper keeping `retain` of the roll (helper_plan). Then, before anything else reads the bake: the keys read
    back within PIVOT_READBACK_TOL_DEG and, re-sampled, each helper's rotation in its twist parent's frame lands within
    SOURCE_FIX_LANDED_TOL_DEG of its target (landed_worst). The write saves the asset (editor_set_rotations), so a
    failed check puts the helpers' pre-write locals back with a second write (restore_keys; a track the write added
    stays, holding the pose the bake played before) and records 'restored'; the run fails either way.
    No fitted entry: no editor call at all, no mesh read, the bake byte for byte as before; record {'applied': False,
    'passed': True}. A helper helper_plan refuses (winding, conditioning) is not keyed and rides; its reason is
    recorded. REPORT-ONLY, never failing the run: per keyed side the shoulder cap's peak turn about the upper arm
    (cap_rate) on the real samples before and after the write, where the intake left a mesh dump."""
    entries = twist_helpers.keyed_entries(profile, roles)
    rec = {'applied': False, 'helpers': {}, 'problems': [], 'passed': True}
    if not entries:
        rec['reason'] = 'no fitted upper-arm twist helper in the profile'
        return rec
    bones = sorted(set(twist_helpers.sample_bones(entries, parents)) |
                   set(twist_helpers.cap_bones(entries, roles, parents)) |
                   {parents[e['bone']] for e in entries} | {e['bone'] for e in entries})

    def sample(what):
        return _frames(_ok(ops.run_file(RETARGET, timeout=1800, MOCAP_RETARGET_ACTION='sample', SEQUENCE=baked,
                                        BONES=bones, FRAMES=list(range(n))), '%s %s' % (what, baked)))
    before = sample('sample before the twist helper keys')
    need = set(twist_helpers.sample_bones(entries, parents)) - {parents.get(e['parent']) for e in entries}
    locals_ = {b: {k: mr._local_rot(f, b, parents) for k, f in before.items()} for b in need}
    plan, targets, helpers = twist_helpers.helper_plan(entries, parents, ref_local, locals_)
    rec['helpers'] = helpers
    if not plan:
        rec['reason'] = 'every fitted helper refused on this take: %s' % '; '.join(
            '%s: %s' % (b, h['refused']) for b, h in sorted(helpers.items()))
        return rec
    keyed = [e for e in entries if e['bone'] in plan]
    wrote = _ok(ops.run_file(RETARGET, timeout=1800, MOCAP_RETARGET_ACTION='set_rotations', SEQUENCE=baked,
                             ROTATIONS=mr.engine_keys(plan), ADD_TRACKS=sorted(plan)), 'twist helper keys %s' % baked)
    rec.update(applied=True, keys_written={b: len(by) for b, by in plan.items()},
               readback_worst_deg=wrote.get('readback_worst_deg'))
    after = sample('sample after the twist helper keys')
    rb = rec['readback_worst_deg']
    if rb is None or rb > PIVOT_READBACK_TOL_DEG:
        rec['problems'].append('twist helper keys read back %s deg off (band %g)' % (rb, PIVOT_READBACK_TOL_DEG))
    d, b, k = twist_helpers.landed_worst(targets, after, keyed)
    rec['landed_worst'] = {'deg': round(d, 6), 'bone': b, 'frame': k}
    if d > SOURCE_FIX_LANDED_TOL_DEG:
        rec['problems'].append('the twist helper keys did not land: %s %.4f deg off its target in %s\'s frame at frame '
                               '%s' % (b, d, (next(e for e in keyed if e['bone'] == b) or {}).get('parent'), k))
    rec['passed'] = not rec['problems']
    if not rec['passed']:
        back = twist_helpers.restore_keys(before, keyed, parents, sorted(before, key=int))
        got = ops.run_file(RETARGET, timeout=1800, MOCAP_RETARGET_ACTION='set_rotations', SEQUENCE=baked,
                           ROTATIONS=mr.engine_keys(back))
        rec['restored'] = {'readback_worst_deg': (got or {}).get('readback_worst_deg'), 'error': (got or {}).get('error')}
    rec['cap'] = cap_rows(body, before, after if rec['passed'] else None, parents, roles, keyed, dt)
    return rec


def twist_report_lines(body, rec):
    """The run's printed lines for the twist helper stage (none when the profile has no fitted entry)."""
    out = []
    for b, h in sorted((rec.get('helpers') or {}).items()):
        if h.get('refused'):
            out.append('%s twist helper %s: not keyed on this take (%s)' % (body, b, h['refused']))
        else:
            out.append('%s twist helper %s: retain %s of %s\'s roll (range %s deg), largest turn %s deg, step %s deg'
                       % (body, b, h['retain'], h['parent'], h['roll_range_deg'], h['max_turn_deg'],
                          h['max_step_deg']) +
                       (', largest identity snap %s deg (report-only)' % h['max_snap_deg']
                        if h.get('max_snap_deg') else ''))
    cap = rec.get('cap') or {}
    for s in 'lr':
        if s in cap:
            out.append('%s arm %s shoulder cap (report-only): %s' % (body, s, '; '.join(
                '%s %s deg/s at %s' % (k, v.get('peak_deg_per_s'), v.get('frame')) if 'peak_deg_per_s' in v
                else '%s %s' % (k, v.get('reason')) for k, v in sorted(cap[s].items()))))
    if cap.get('error'):
        out.append('%s shoulder cap (report-only): not measured (%s)' % (body, cap['error']))
    for p in rec.get('problems') or []:
        out.append('%s twist helper keys: PROBLEMS %s%s' % (body, p, ' (taken back)' if rec.get('restored') else ''))
    return out


def cap_rows(body, before, after, parents, roles, entries, dt):
    """REPORT-ONLY, cannot fail the run: per keyed side, the shoulder cap's peak turn about its upper arm
    (twist_helpers.cap_rate) on the real samples taken before the helper keys ('before') and after them ('after'; None
    when the keys were taken back). Read from the intake's mesh dump (intake_mesh_path), whose hash is recorded; the
    row is not resumable on its own (mocap_intake keys the retarget stage on the dump). Any failure is recorded in the
    row, never raised."""
    path = intake_mesh_path(body)
    if not os.path.exists(path):
        return {'reason': 'no intake mesh dump at %s' % path.replace('\\', '/')}
    out = {'resumable': False}
    try:
        with open(path, 'rb') as f:
            raw = f.read()
        out['mesh_sha256'] = hashlib.sha256(raw).hexdigest()
        mesh = json.loads(raw.decode('utf-8-sig'))
        for s in 'lr':
            if not any(roles.get('upperarm_' + s) == e['parent'] for e in entries):
                continue
            out[s] = {'before': twist_helpers.cap_rate(mesh, before, parents, roles, s, dt=dt)}
            if after is not None:
                out[s]['after'] = twist_helpers.cap_rate(mesh, after, parents, roles, s, dt=dt)
    except Exception as e:      # report-only: recorded in the row, the run's verdict untouched
        out['error'] = '%s: %s' % (type(e).__name__, e)
    return out


def free_arm_rest(src_arm_offsets, src_parents, rest):
    """The source side of a free arm's rest pairing (#104): the take's neutral arm (src_arm_offsets) on the arms
    mocap_retarget.free_arm_offsets gave a rest pose (rest: its record, {side: ...}), as an armed arm's carry is
    paired with it."""
    return {b: q for b, q in src_arm_offsets.items() if mr._arm_side(b, src_parents, mr.CMU_ROLES) in rest}


def _arm_dir(pose, roles, s):
    ua, la = roles.get('upperarm_' + s), roles.get('lowerarm_' + s)
    if ua not in pose or la not in pose:
        return None
    a, b = pose[ua][0], pose[la][0]
    d = [b[i] - a[i] for i in range(3)]
    n = mr._norm(d)
    return [c / n for c in d] if n > 0.0 else None


def arm_rest_pair(src_local, src_parents, src_order, src_offsets, lift, hips, src_roles, tgt_local, tgt_parents,
                  tgt_order, roles, offsets, profile, sides, face, eligible=None, unswung=None):
    """(src_offsets, source pose, offsets, arms, facing record, pair record): the free arms' retarget pose pair.
    src_offsets: the source retarget pose's offsets with the take's neutral on the free arms (free_arm_rest);
    offsets: the target's before the rest; face(source pose) -> (mocap_retarget.free_arm_offsets' facing, its record):
    (None, None) with the facing off. The rest is solved (free_arm_offsets) with the facing read on the source pose
    as it stands, then each swung side's source upper arm is swung onto the rest's chest-relative aim (mocap_retarget
    THE REST PAIR'S AIM, rest_pair_aim, always from the neutral) and the facing and the rest solved again on the new
    pair, until no swung arm's rest asks its source humerus to move more than mr.PAIR_AIM_TOL_DEG (at most
    mr.PAIR_AIM_ROUNDS rounds; with no facing the rest does not read the source, one round). An arm still moving after
    the last round (the facing it reads on its swung humerus flips the rest it asks for) is not swung: the rounds are
    run again without it, and it ships the pair before the swing, PAIR_UNSETTLED with its moves. The facing record
    returned is read on the source pose that ships. What the body needs out of the way the free arm stage's shoulder
    push gives, frame by frame (mocap_retarget THE SHOULDER PUSH). eligible (a set of sides, push_arms'; None: every
    side) and unswung ({side: why}, push_arms'): only eligible sides are swung, the ones the stage will push; another
    keeps its neutral and the rest turned out as before the swing, its reason in the record. No free side (an armed
    body, or a proven-OFF): the offsets given, unchanged objects, and the source pose they build. arms:
    free_arm_offsets' record. pair record: {'applied', 'rounds', 'converged' (every swung arm settled), 'moved_deg'
    [per round: how far that round's rest moved the source humerus, the most of any arm; the first is the swing off
    the neutral], 'moved_by_arm' {side: [...]}, 'arms' {side: rest_pair_aim's record, or {'swing_deg': None,
    'reason'}}, 'swung' [sides], 'shipped_shift' {side: {bone: [w, x, y, z]}} (mocap_retarget.pair_shift from the
    pair that ships to the pair before the swing, unfaced: the stage's and the landed check's reference)}; None with
    no free side."""
    neutral = mr.pose_globals(src_local, src_parents, src_order, src_offsets, lift, hips)
    if not sides:
        return src_offsets, neutral, offsets, {}, None, None
    why = dict(unswung or {})
    for s in sides:
        if eligible is not None and s not in eligible:
            why.setdefault(s, '%s: the upper arm\'s chain is not retargeted ONE_TO_ONE' % mr.FACING_NOT_ONE_TO_ONE)
    swing = [s for s in sides if s not in why]
    first = None
    while True:
        out_src, pose, tgt, arms, rec, first_round = _pair_rounds(
            src_local, src_parents, src_order, src_offsets, lift, hips, src_roles, tgt_local, tgt_parents, tgt_order,
            roles, offsets, profile, sides, face, neutral, swing)
        first = first or first_round
        unsettled = [] if rec['converged'] else [s for s in swing
                                                 if rec['last_moved'][s] > mr.PAIR_AIM_TOL_DEG]
        if not unsettled:
            break
        for s in unsettled:
            why[s] = ('%s: the rest and the swing did not settle within %d rounds (the source humerus moved %s deg '
                      'round to round): the pair before the swing' % (
                          mr.PAIR_UNSETTLED, mr.PAIR_AIM_ROUNDS, rec['moved_by_arm'][s]))
        swing = [s for s in swing if s not in unsettled]
    for s in sides:
        if s in why:
            rec['arms'][s] = {'swing_deg': None, 'reason': why[s]}
    rec.pop('last_moved', None)
    rec['converged'] = True
    rec['swung'] = sorted(s for s in swing if (rec['arms'].get(s) or {}).get('swing_deg') is not None)
    # the facing read on the pose that ships (the rest was solved on the one before it, within PAIR_AIM_TOL_DEG)
    _, frec = face(pose)
    # the stage's reference: the pair before the swing (the neutral, round one's rest before its facing)
    tgt_a = mr.pose_globals(tgt_local, tgt_parents, tgt_order, tgt)
    rec['shipped_shift'] = {}
    for s in rec['swung']:
        f_tgt, f_arms = first
        u = ((f_arms.get(s) or {}).get('facing') or {}).get('unfaced_local_q')
        before = dict(f_tgt, **(mr.arm_pose_offsets(tgt_local, {b: acclaim.matrix_from_quat(q) for b, q in u.items()})
                                if u else {}))
        rec['shipped_shift'][s] = mr.pair_shift(pose, neutral, tgt_a, mr.pose_globals(
            tgt_local, tgt_parents, tgt_order, before), src_roles, roles, tgt_parents, s)
    return out_src, pose, tgt, arms, frec, rec


def _pair_rounds(src_local, src_parents, src_order, src_offsets, lift, hips, src_roles, tgt_local, tgt_parents,
                 tgt_order, roles, offsets, profile, sides, face, neutral, swing):
    """arm_rest_pair's rounds with the arms `swing` swung: (src_offsets, source pose, offsets, arms, pair record, (round
    one's offsets, arms))."""
    pose, out_src, moved = neutral, src_offsets, []
    rec = {'applied': True, 'rounds': 0, 'converged': None, 'moved_deg': moved, 'moved_by_arm': {s: [] for s in sides},
           'arms': {}}
    first = None
    for _ in range(mr.PAIR_AIM_ROUNDS):
        rec['rounds'] += 1
        facing, _ = face(pose)
        tgt, arms = mr.free_arm_offsets(tgt_local, tgt_parents, tgt_order, roles, offsets, profile, sides, facing)
        first = first or (dict(tgt), arms)
        swung, rec['arms'] = mr.rest_pair_aim(neutral, mr.pose_globals(tgt_local, tgt_parents, tgt_order, tgt),
                                              src_parents, src_roles, roles, swing)
        out_src = dict(src_offsets, **mr.arm_pose_offsets(src_local, swung))
        nxt = mr.pose_globals(src_local, src_parents, src_order, out_src, lift, hips)
        raw = {}
        for s in sides:     # decided on the angle itself; the record keeps it rounded
            a, b = _arm_dir(pose, src_roles, s), _arm_dir(nxt, src_roles, s)
            raw[s] = mr._vec_angle(a, b) if a and b else 0.0
            rec['moved_by_arm'][s].append(round(raw[s], 4))
        rec['last_moved'] = raw
        step = max(list(raw.values()) or [0.0])
        moved.append(round(step, 4))
        pose = nxt
        # the rest reads the source only through the facing: none read, nothing changes on another round
        if step <= mr.PAIR_AIM_TOL_DEG or not any(v is not None for v in (facing or {}).values()):
            rec['converged'] = True
            break
    else:
        rec['converged'] = False
    return out_src, pose, tgt, arms, rec, first


def retargeter_with_poses(ops, body, poses, modes, ik):
    """hero_kinds.retargeter with the FK chain rotation modes (`modes`, mocap_retarget.chain_rotation_modes, also in
    the spec's fk_chain_settings so the describe compares them) and the retarget poses built inside the same build,
    so its describe (and
    ValidateRetargeter, which refuses a source pelvis at the ground until the source pose lifts it) sees them; the
    mismatch is the retargeter's and every pose's, and the op stack must be the default ops (no Retarget Pose or
    Scale Source op choosing another pose)."""
    base = hero_kinds.retargeter(body)

    def build(ops_, path, spec):
        base.build(ops_, path, spec)
        if modes:
            hero_kinds.editor(ops_, body, 'fk_chain_modes', {'path': path, 'modes': modes})
        for p in poses:
            _ok(ops_.run_file(RETARGET, MOCAP_RETARGET_ACTION='pose_build', SPEC=p), 'build %s pose' % p['side'])
        _ok(ops_.run_file(RETARGET, MOCAP_RETARGET_ACTION='root_motion', RETARGETER=path, SETTINGS=mr.ROOT_MOTION),
            'root motion settings')
        _ok(ops_.run_file(RETARGET, MOCAP_RETARGET_ACTION='ik', RETARGETER=path, LEGS=ik['legs'], BLEND=ik['blend'],
                          IK_ENABLED=ik['ik_enabled'], SCALE=ik['scale'], OFFSETS=ik['offsets']), 'foot planting')
        if ik.get('pelvis_motion'):
            got = ops_.run_file(RETARGET, MOCAP_RETARGET_ACTION='pelvis_motion', RETARGETER=path,
                                SETTINGS=ik['pelvis_motion'])
            print('PELVIS_MOTION %s set %s, read back %s' % (body, json.dumps(ik['pelvis_motion']), json.dumps(got)))
            bad = mr.pelvis_motion_mismatch(ik['pelvis_motion'], got)
            if bad:
                raise RuntimeError('PELVIS_MOTION %s: %s' % (body, '; '.join(bad)))

    def describe(ops_, path, spec):
        d = base.describe(ops_, path, spec)
        d['poses'] = {p['side']: _ok(ops_.run_file(RETARGET, MOCAP_RETARGET_ACTION='pose_describe', RETARGETER=path,
                                                   SIDE=p['side'], POSE=p['name']), 'describe %s pose' % p['side'])
                      for p in poses}
        d['root_motion_settings'] = _ok(ops_.run_file(RETARGET, MOCAP_RETARGET_ACTION='root_motion', RETARGETER=path),
                                        'read root motion settings')
        d['ik'] = _ok(ops_.run_file(RETARGET, MOCAP_RETARGET_ACTION='ik', RETARGETER=path), 'read foot planting')
        if ik.get('pelvis_motion'):
            d['pelvis_motion'] = ops_.run_file(RETARGET, MOCAP_RETARGET_ACTION='pelvis_motion', RETARGETER=path,
                                               SETTINGS=None)
            print('PELVIS_MOTION %s described %s' % (body, json.dumps(d['pelvis_motion'])))
        return d

    def mismatch(spec, d):
        gaps = core.retargeter_mismatch(spec, d)
        if d.get('root_motion_settings') != mr.ROOT_MOTION:
            gaps.append('root motion settings %s, wanted %s' % (d.get('root_motion_settings'), mr.ROOT_MOTION))
        for p in poses:
            got = d['poses'][p['side']]
            gaps += ['%s pose: %s' % (p['side'], g) for g in mr.retarget_pose_mismatch(p, got)]
            if sorted(got.get('op_types') or []) != sorted(spec['op_types']):
                gaps.append('op stack %s is not %s' % (got.get('op_types'), spec['op_types']))
        gaps += mr.ik_mismatch(ik, d.get('ik'))
        if ik.get('pelvis_motion'):        # an existing retargeter with other pelvis settings is rebuilt (realize)
            gaps += mr.pelvis_motion_mismatch(ik['pelvis_motion'], d.get('pelvis_motion'))
        return gaps
    return ap.Kind('retargeter', build=build, describe=describe, mismatch=mismatch, save=base.save)


def load_labels(path):
    """The clip's labels (checked, phases included), or None when the run has no labels file: then no pivot, which
    the row records; it is not an error. A labels file that is there but malformed is one."""
    if not path or not os.path.exists(path):
        return None
    with open(path, encoding='utf-8') as fh:
        labels = json.load(fh)
    ev.check_labels(labels)
    return labels


LEGS_RECORD_SCHEMA = 1


def knee_series(frames, roles, parents, keys):
    """{side: [deg per key]}: each knee's bend (knee_hitch.series_from_positions of its thigh, calf and foot)."""
    out = {}
    for s in mp.SIDES:
        b = mp.leg_bones(roles, parents, s)
        if all(b[k] in frames[keys[0]] for k in ('thigh', 'calf', 'foot')):
            out[s] = knee_hitch.series_from_positions(frames, keys, b['thigh'], b['calf'], b['foot'])
    return out


def leg_plan(inputs):
    """The legs' whole host side on one sampled bake, as pivot_write runs it and leg_replay.py runs it again from a
    recording (--record-legs). inputs: 'sampled' (the editor's sample of the bake's leg bones, every frame), 'labels',
    'source_frames', 'landmarks', 'roles', 'parents', 'profile' (None: no stance), 'source_flex' ({side: [deg per
    frame]}, the source knees' bend), 'dt', 'reach' (False: no pelvis reach, its proven-OFF).

    The stance (mocap_stance) sets the feet apart, the pivot (mocap_pivot) plans each labelled contact, the pelvis
    reach (mocap_reach) lowers the pelvis where a planned ankle would put a knee straighter than min(10 deg, the
    source's), and the pivot then solves its plan from the lowered hips; every other lowered leg frame keeps its
    ankle. Returns {'stance', 'plan', 'reach', 'lowered', 'keys' (rotation keys, later layers winning: stance,
    lowered, pivot), 'translations' (the pelvis's component-space moves), 'knee' {'bake', 'final'}: {side: [deg]}}.
    Raises ValueError where the labels or the bake admit no pivot."""
    raw = _frames(inputs['sampled'])
    roles, parents, labels = inputs['roles'], inputs['parents'], inputs['labels']
    src_frames, landmarks = inputs['source_frames'], inputs['landmarks']
    keys = sorted(int(f) for f in raw)
    raw = {int(f): fr for f, fr in raw.items()}
    before = raw
    if inputs.get('profile') is None:
        stance = {'applied': False, 'reason': 'no profile (--no-stance)', 'rotations': {}}
    else:
        before, stance = ms.stance_widen(raw, labels, src_frames, landmarks, roles, parents, inputs['profile'])
    ramp = inputs.get('ramp_frames', mp.RAMP_FRAMES)       # a recording before round 19 replays with today's
    approach = approach_of(inputs.get('approach'))
    lead = inputs.get('approach_frames', mp.APPROACH_FRAMES)
    flex = inputs.get('source_flex')
    plan = mp.pivot_plan(labels, src_frames, before, landmarks, roles, parents, ramp_frames=ramp, approach=approach,
                         approach_frames=lead, source_flex=flex)
    reach ={'applied': False, 'reason': 'no pivot' if not plan['applied'] else '--no-reach', 'drop': {}}
    lowered = {'frames_changed': {}, 'unreachable': {}, 'rotations': {}}
    final = before
    if plan['applied'] and inputs.get('reach', True):
        reach = mreach.plan_drop(before, plan, roles, parents, inputs.get('source_flex'), inputs.get('dt', 1.0 / 120.0),
                                 **(inputs.get('reach_args') or {}))
        if reach['applied']:
            hinge = mreach.hinges(before, roles, parents)
            plan = mp.pivot_plan(labels, src_frames, before, landmarks, roles, parents, hip_drop=reach['drop'],
                                 hinge=hinge, ramp_frames=ramp, approach=approach, approach_frames=lead,
                                 source_flex=flex)
            final, lowered = mreach.lower_legs(before, reach['drop'], roles, parents, hinge,
                                               skip={s: leg.get('frames_changed') or []
                                                     for s, leg in plan['legs'].items()})
    final = {f: dict(fr) for f, fr in final.items()}
    for by in plan.get('solved', {}).values():
        for f, bones in by.items():
            final[f].update(bones)
    pelvis = roles.get('pelvis')
    return {'stance': stance, 'plan': plan, 'reach': reach, 'lowered': lowered, 'before': before, 'final': final,
            'keys': mreach.merge_keys(stance.get('rotations'), lowered['rotations'], plan['rotations']),
            'translations': mreach.pelvis_offsets(reach.get('drop'), pelvis) if pelvis else {},
            'knee': {'bake': knee_series(raw, roles, parents, keys), 'final': knee_series(final, roles, parents, keys)}}


def pre_plant_report(legs, inputs, fps=None):
    """{stage ('bake', 'final'): {side: {point ('heel', 'ball', 'ankle'): knee_hitch.pre_plant}}}: each foot's
    pre-plant jutter over the 0.15 s before each contact the pivot plants, on the bake as sampled and on the legs as
    planned. The forward axis is the hips' travel over the take."""
    fps = fps or 1.0 / float(inputs.get('dt') or 1.0 / 120.0)
    raw = {int(f): fr for f, fr in _frames(inputs['sampled']).items()}
    roles, parents = inputs['roles'], inputs['parents']
    keys = sorted(raw)
    th = roles.get('thigh_l')
    a, b = raw[keys[0]][th][0], raw[keys[-1]][th][0]
    n = ((b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2) ** 0.5
    fwd = [(b[0] - a[0]) / n, (b[1] - a[1]) / n, 0.0] if n > 1e-9 else [0.0, 1.0, 0.0]
    out = {}
    for stage, frames in (('bake', raw), ('final', legs['final'])):
        for s, rep in sorted(legs['plan']['legs'].items()):
            if 'skipped' in rep:
                continue
            contacts = [x['frames'][0] for x in rep.get('anchors') or [] if not x['chained']]
            lm = mp.foot_local_landmarks(legs['before'], inputs['landmarks'][s])
            foot = roles['foot_' + s]
            pts = {'heel': [], 'ball': [], 'ankle': []}
            for f in keys:
                p, r = frames[f][foot]
                pts['ankle'].append(list(p))
                for name in ('heel', 'ball'):
                    pts[name].append(mp._add(p, acclaim.mat_vec(r, mp._point(lm[name], f))))
            out.setdefault(stage, {})[s] = {k: knee_hitch.pre_plant(v, contacts, fps, fwd) for k, v in pts.items()}
    return out


def approach_of(given):
    """leg_plan's approach as mocap_pivot reads it: {side: {'heel' | 'ball' | 'both': {frame: xyz}, 'scale'}} with int
    frames (a recording's are strings), or None."""
    if not given:
        return None
    out = {}
    for s, a in given.items():
        if not a:
            continue
        out[s] = {name: {int(f): list(v) for f, v in pts.items()} for name, pts in a.items()
                  if name in ('heel', 'ball', 'both')}
        out[s]['scale'] = float(a['scale'])
    return out


def knee_report(knee, source_flex=None):
    """{stage: {side: knee_hitch.measure}} of leg_plan's knee series, beside the source's knees where given."""
    return {stage: {s: knee_hitch.measure(flex, source=(source_flex or {}).get(s)) for s, flex in sorted(by.items())}
            for stage, by in knee.items()}


def pivot_write(ops, labels, canon, baked, roles, parents, landmarks, n, profile=None, source_flex=None, dt=None,
                reach=True, record=None, approach=None):
    """The contact pivot on the bake (#60): sample each leg, plan it on the host (leg_plan: the stance, the labelled
    phases in target frames, the leg re-solved so the planted heel or ball holds its anchor on the floor, z = 0 in
    component space, where root motion keeps the root bone, and the pelvis reach), and write the changed rotation
    keys and the pelvis's lowered translation keys. With the body's profile, the legs are first set apart where its
    lower legs would pass through each other (mocap_stance: the pivot then plants each foot where it now stands) and
    those keys go out with the pivot's. record: a path to write leg_plan's inputs to (leg_replay.py). Returns
    (record, plan, before): pivot_check finishes the record from the bake re-sampled after the write."""
    if labels is None:
        return {'applied': False, 'reason': 'no labels file'}, None, None
    bones = mp.sample_bones(roles, parents)
    sampled = _ok(ops.run_file(RETARGET, timeout=1800, MOCAP_RETARGET_ACTION='sample', SEQUENCE=baked,
                               BONES=bones, FRAMES=list(range(n))), 'sample legs %s' % baked)
    inputs = {'sampled': sampled, 'labels': labels, 'source_frames': canon['frames']['source_frame'],
              'landmarks': landmarks, 'roles': roles, 'parents': parents,
              'profile': None if profile is None else {'colliders': profile.get('colliders')},
              'source_flex': source_flex, 'dt': dt if dt is not None else 1.0 / float(canon.get('fps', 120)), 'reach': reach,
              'approach': approach}
    if record:
        # everything leg_plan reads, for leg_replay.py to run the legs again on the host
        os.makedirs(os.path.dirname(os.path.abspath(record)), exist_ok=True)
        with open(record, 'w', encoding='utf-8') as fh:
            json.dump({'schema': LEGS_RECORD_SCHEMA, 'baked': baked, 'inputs': inputs}, fh, default=list)
    try:
        legs = leg_plan(inputs)
    except ValueError as exc:      # the labels or the bake do not admit a pivot: the body fails, nothing is written
        return {'applied': False, 'passed': False, 'problems': ['pivot refused: %s' % exc]}, None, None
    plan, stance, reach_rec = legs['plan'], legs['stance'], legs['reach']
    rec ={'applied': plan['applied'], 'legs': plan['legs'], 'contacts_without_phases': plan['contacts_without_phases'],
           'blend_frames': mp.BLEND_FRAMES, 'floor_z_cm': 0.0,
           'stance': {k: v for k, v in stance.items() if k not in ('rotations', 'planned_ankles')},
           'pelvis_reach': dict({k: v for k, v in reach_rec.items() if k != 'drop'},
                                drop_cm={int(f): round(z, 4) for f, z in (reach_rec.get('drop') or {}).items()},
                                lowered_frames=legs['lowered']['frames_changed'],
                                lowered_unreachable=legs['lowered']['unreachable']),
           'knee': knee_report(legs['knee'], source_flex),
           'pre_plant': pre_plant_report(legs, inputs),
           'bake_feet': bake_feet(sampled, roles),      # these two taken out into the row's foot_stages by the run
           'bake_ankles': solved_ankles(sampled, roles)}
    if record:
        rec['recorded'] = record
    if not plan['applied']:
        rec['reason'] = 'no labelled phase lies in the take'
        return rec, None, None
    plan['stance'] = stance if stance.get('applied') else None
    keys = mr.engine_keys(legs['keys'])
    move = _translate_arg(legs['translations'], parents)
    wrote = _ok(ops.run_file(RETARGET, timeout=1800, MOCAP_RETARGET_ACTION='set_rotations', SEQUENCE=baked,
                             ROTATIONS=keys, **({'TRANSLATE': move} if move else {})), 'pivot keys %s' % baked)
    rec['keys_written'] = {b: len(by) for b, by in keys.items()}
    rec['readback_worst_deg'] = wrote.get('readback_worst_deg')
    if legs['translations']:
        rec['pelvis_reach']['readback_worst_cm'] = wrote.get('translate_readback_worst_cm')
    # as before the pelvis reach: the stance's frames (int keys) when it ran, else the sample (the sampler's keys)
    return rec, plan, (legs['before'] if profile is not None else {str(f): fr for f, fr in legs['before'].items()})


def source_soles(src_samples, src_ref, n, roles=None):
    """{side: {'heel', 'ball', 'both': {frame (str): xyz}}}: the source's sole landmarks per target frame
    (mocap_evaluate_run.source_landmarks': the points below the ankle and below the toes joint at the reference pose's
    ground, each riding its bone; 'both' their midpoint), in the source sample's component space, which the bodies
    share (the import turns the take to their facing). src_ref: the source reference pose's globals; roles: the
    source's (mocap_retarget.CMU_ROLES)."""
    roles = roles or mr.CMU_ROLES
    ground = min(p[2] for p, _ in src_ref.values())
    out = {}
    for s in mp.SIDES:
        bones = {'heel': roles.get('foot_' + s), 'ball': roles.get('ball_' + s)}
        if not all(b and b in src_ref for b in bones.values()):
            continue
        local = {}
        for name, b in bones.items():
            p, r = src_ref[b]
            local[name] = acclaim.mat_vec(acclaim.transpose([list(x) for x in r]), [0.0, 0.0, ground - p[2]])
        pts = {'heel': {}, 'ball': {}, 'both': {}}
        for k in range(n):
            fr = src_samples.get(str(k))
            if fr is None or not all(b in fr for b in bones.values()):
                continue
            for name, b in bones.items():
                bp, br = fr[b]
                pts[name][str(k)] = mp._add(bp, acclaim.mat_vec(br, local[name]))
            pts['both'][str(k)] = [(pts['heel'][str(k)][i] + pts['ball'][str(k)][i]) / 2.0 for i in range(3)]
        out[s] = pts
    return out


def _xyzw(m):
    """A rotation matrix as [x, y, z, w], the review samples' quaternion order (acclaim's is w first)."""
    w, x, y, z = acclaim.quat_from_matrix(m)
    return [round(x, 6), round(y, 6), round(z, 6), round(w, 6)]


def bake_feet(sampled, roles):
    """{side: [[x, y, z, w] per frame]}: each foot's component rotation in the retargeter's bake as sampled, before
    any leg stage (stance, pivot, floor fix) writes a key: the second of foot_stages' three stages."""
    raw = {int(f): fr for f, fr in _frames(sampled).items()}
    out = {}
    for s in mp.SIDES:
        foot = roles.get('foot_' + s)
        if foot and raw and all(foot in fr for fr in raw.values()):
            out[s] = [_xyzw(raw[f][foot][1]) for f in sorted(raw)]
    return out


def solved_ankles(sampled, roles):
    """{side: {'ankle': [[x, y, z] per frame], 'ankle_local': [[x, y, z, w] per frame]}}: the leg solve's ankle in the
    retargeter's bake as sampled, before any leg stage: the foot bone's component position, and its rotation in its
    calf's frame (the ankle joint, R_calf^-1 R_foot). A side whose foot or calf the sample lacks is left out."""
    raw = {int(f): fr for f, fr in _frames(sampled).items()}
    out = {}
    for s in mp.SIDES:
        foot, calf = roles.get('foot_' + s), roles.get('calf_' + s)
        if foot and calf and raw and all(foot in fr and calf in fr for fr in raw.values()):
            fs = sorted(raw)
            out[s] = {'ankle': [[round(v, 4) for v in raw[f][foot][0]] for f in fs],
                      'ankle_local': [_xyzw(acclaim.mat_mul(acclaim.transpose(raw[f][calf][1]), raw[f][foot][1]))
                                      for f in fs]}
    return out


def foot_stages(source, source_pose, target_pose, src_roles, roles, bake, n, fps, ankles=None):
    """Each foot's component rotation per bake frame at the stages before the render, for the review (mocap_review
    attaches them to every rendered frame; foot_stages.py reads their headings beside the rendered foot's):
        source  the performer's foot turned into the target's frame as the motion check compares them, its rotation
                since its retarget pose applied to the target foot's retarget pose: R_s R_s0^-1 R_t0;
        goal    the foot's IK goal rotation as the retargeter computes it (mocap_retarget.ik_goal_rotation; the same
                product as source today, recorded through the retargeter's own function so a change to either shows);
        bake    the retargeter's output before any leg stage (bake_feet; None when no pivot sampled it);
        ankle, ankle_local  the solved ankle in that bake (solved_ankles): position, and rotation in its calf's frame.
    The final rotation is the review's own tm. {'fps', 'frames', 'quat': 'xyzw', side: {'source', 'goal', 'bake',
    'ankle', 'ankle_local'}}; a side either body lacks a foot for is left out."""
    out = {'fps': fps, 'frames': n, 'quat': 'xyzw'}
    for s in mp.SIDES:
        e = 'foot_' + s
        if not (mr._has(src_roles, e) and mr._has(roles, e)):
            continue
        sb, tb = mr._role(src_roles, e), mr._role(roles, e)
        if sb not in source_pose or tb not in target_pose:
            continue
        lift = acclaim.mat_mul(acclaim.transpose(source_pose[sb][1]), target_pose[tb][1])     # R_s0^-1 R_t0
        src, goal = [], []
        for k in range(n):
            fr = source.get(str(k)) or source.get(k) or {}
            src.append(_xyzw(acclaim.mat_mul(fr[sb][1], lift)) if sb in fr else None)
            goal.append(_xyzw(mr.ik_goal_rotation(fr[sb][1], source_pose[sb][1], target_pose[tb][1]))
                        if sb in fr else None)
        solved = (ankles or {}).get(s) or {}
        out[s] = {'source': src, 'goal': goal, 'bake': (bake or {}).get(s),
                  'ankle': solved.get('ankle'), 'ankle_local': solved.get('ankle_local')}
    return out


def source_knee_flexion(src_samples, src_roles, n):
    """{side: [deg per target frame]}: the source knees' bend (target frame k is source sample k), or None when the
    source lacks a leg role."""
    keys = [str(k) for k in range(n)]
    out = {}
    for s in mp.SIDES:
        bones = [src_roles.get(r + '_' + s) for r in ('thigh', 'calf', 'foot')]
        if not all(bones) or not all(b in src_samples[keys[0]] for b in bones):
            return None
        out[s] = mr.elbow_flexion(src_samples, keys, *bones)
    return out


def _translate_arg(translations, parents):
    """set_rotations' TRANSLATE: {bone: {'parent': its parent, 'frames': {frame: component-space move}}}, or None."""
    return {b: {'parent': parents.get(b), 'frames': {str(f): v for f, v in by.items()}}
            for b, by in (translations or {}).items() if by} or None


def pivot_check(rec, plan, landmarks, before, after):
    """rec with 'hold' (mocap_pivot.pivot_hold on the re-sampled bake), 'problems' and 'passed'. Not applied: passes
    (nothing was written). Applied: the keys read back, every held frame holds its anchor, the foot's component
    rotation is as planned, no heel or ball of a planted foot is below the floor (rec['floor'], with the floor fix
    applied per contact), and no wanted ankle lies further beyond reach than PIVOT_REACH_SANITY_CM; a smaller
    shortfall is recorded in rec['reach'] and left to the evaluation."""
    rec = dict(rec)
    problems = list(rec.get('problems', []))
    if plan is not None:
        rec['hold'] = mp.pivot_hold(after, plan, landmarks, before)
        rb = rec.get('readback_worst_deg')
        if rb is None or rb > PIVOT_READBACK_TOL_DEG:
            problems.append('keys read back %s deg off (band %g)' % (rb, PIVOT_READBACK_TOL_DEG))
        pr = rec.get('pelvis_reach') or {}
        if pr.get('applied'):
            tb = pr.get('readback_worst_cm')
            if tb is None or tb > PIVOT_HOLD_TOL_CM:
                problems.append('pelvis reach: the lowered pelvis reads back %s cm off its plan (band %g)'
                                % (tb, PIVOT_HOLD_TOL_CM))
        for s, h in sorted(rec['hold'].items()):
            if h['held_worst_cm'] > PIVOT_HOLD_TOL_CM:
                problems.append('%s: planted point %.4f cm off its anchor (band %g)'
                                % (s, h['held_worst_cm'], PIVOT_HOLD_TOL_CM))
            if h['foot_rotation_worst_deg'] > PIVOT_FOOT_TOL_DEG:
                problems.append('%s: foot rotation moved %.5f deg (band %g)'
                                % (s, h['foot_rotation_worst_deg'], PIVOT_FOOT_TOL_DEG))
            if h.get('floor_low_cm') is not None and not h['floor_low_cm'] >= -PIVOT_FLOOR_TOL_CM:
                problems.append('%s: planted foot %.4f cm below the floor at frame %s (band %g)'
                                % (s, -h['floor_low_cm'], h['floor_low_frame'], PIVOT_FLOOR_TOL_CM))
        rec['floor'] = {s: {'low_cm': h.get('floor_low_cm'), 'tol_cm': PIVOT_FLOOR_TOL_CM,
                            'contacts': rec['legs'][s].get('floor_contacts')} for s, h in sorted(rec['hold'].items())}
        rec['reach'] = {}
        for s, leg in sorted(rec['legs'].items()):
            if 'skipped' in leg:
                continue
            worst = leg.get('reach_shortfall_cm', 0.0)
            rec['reach'][s] = {'shortfall_max_cm': worst, 'frames': len(leg.get('unreachable') or []),
                               'sanity_cm': PIVOT_REACH_SANITY_CM,
                               'judged_by': 'the evaluation (slide and ground bands)'}
            if not worst <= PIVOT_REACH_SANITY_CM:
                problems.append('%s: wanted ankle %.3f cm beyond reach on %d frame(s): past the %g cm sanity bound, '
                                'a broken plan, not a short leg'
                                % (s, worst, len(leg['unreachable']), PIVOT_REACH_SANITY_CM))
        if plan.get('stance'):         # the stance's own frames (those the pivot did not re-solve) on the bake
            hold = ms.stance_hold(after, plan['stance'], {s: leg.get('frames_changed') or []
                                                          for s, leg in rec['legs'].items()})
            # the shipped clearance, after the pivot re-planted the feet: reported (the evaluation's render review
            # judges what is left), not gated
            rec['stance'] = dict(rec.get('stance') or {}, hold=hold,
                                 bake=ms.bake_clearance(after, plan['stance'], landmarks))
            if hold['worst_cm'] > PIVOT_HOLD_TOL_CM:
                problems.append('stance: ankle %.4f cm off its plan at frame %s (band %g)'
                                % (hold['worst_cm'], hold['frame'], PIVOT_HOLD_TOL_CM))
    rec['problems'] = problems
    rec['passed'] = not problems
    return rec


PROFILE_ENV = 'MT_RETARGET_PROFILE'     # a path: the run is wrapped in cProfile and its stats dumped there
TIMES = []      # one row per hero per step of the last run: what the stage's record carries under 'timing'


@contextlib.contextmanager
def timed(hero, step):
    """Wall-clock one step of one hero (time.perf_counter) and print its RETARGET_TIME line:
    RETARGET_TIME <hero> <step> <seconds> io=<seconds in the editor> calls=<editor calls> <name>=<count>...
    The editor share is editor_ops.IO's change over the step (every call the host sent the editor, retries
    included); the host solve is the rest. The counts are mocap_retarget.TALLY's change over the step. Reads clocks
    and counters only: nothing the step computes depends on it."""
    import editor_ops
    before, io0, calls0 = dict(mr.TALLY), editor_ops.IO['seconds'], editor_ops.IO['calls']
    t0 = time.perf_counter()
    try:
        yield
    finally:
        spent = time.perf_counter() - t0
        io, calls = editor_ops.IO['seconds'] - io0, editor_ops.IO['calls'] - calls0
        counts = {k: v - before.get(k, 0) for k, v in sorted(mr.TALLY.items()) if v - before.get(k, 0)}
        row = {'hero': hero, 'step': step, 'seconds': round(spent, 3), 'io_seconds': round(io, 3),
               'io_calls': calls, 'counts': counts}
        TIMES.append(row)
        print('RETARGET_TIME %s %s %.3f io=%.3f calls=%d%s' % (
            hero, step, spent, io, calls, ''.join(' %s=%d' % kv for kv in counts.items())), flush=True)


def _profile_start():
    """A running cProfile when MT_RETARGET_PROFILE is set, else None."""
    if not os.environ.get(PROFILE_ENV):
        return None
    import cProfile
    prof = cProfile.Profile()
    prof.enable()
    return prof


def _profile_stop(prof):
    if prof is None:
        return
    prof.disable()
    path = os.environ[PROFILE_ENV]
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    prof.dump_stats(path)
    print('RETARGET_PROFILE %s' % path, flush=True)


def run(args):
    del TIMES[:]
    import editor_ops
    ops = editor_ops.shared()
    with open(args.canon, encoding='utf-8') as fh:
        canon = json.load(fh)
    with open(args.record, encoding='utf-8') as fh:
        record = json.load(fh)
    labels = None if args.no_pivot else load_labels(args.labels)     # before the import: a bad labels file fails fast
    plant = load_labels(args.labels) if getattr(args, 'toe_plant', True) else None     # the toes' contacts (#104)
    dest = '/Game/MT/Mocap/%s/r%d' % (args.batch, args.revision)
    owned = asset_record(args)
    import mocap_intake         # the take's FBX is <clip>.fbx: its import is named by that stem
    clip = os.path.splitext(os.path.basename(args.fbx))[0]
    claim = destination_guard(ops, dest, getattr(args, 'replace', False), owned,      # before anything is cleared
                              mocap_intake.revision_outputs(dest, args.batch, clip, args.bodies))
    prof = _profile_start()          # MT_RETARGET_PROFILE: the stage's work under cProfile, dumped when it ends
    try:
        return _run(args, ops, canon, record, labels, plant, dest, owned, claim)
    finally:
        _profile_stop(prof)
        try:        # everything the run made goes on the record, whatever stopped it
            ap.record_made(ops, dest, owned, claim)
        except Exception as exc:      # noqa: BLE001 - said: an unrecorded package refuses the next run (fail closed)
            print('MOCAP could not record what the run made in %s: %s: %s' % (dest, type(exc).__name__, exc),
                  flush=True)


def _run(args, ops, canon, record, labels, plant, dest, owned, claim):
    """run past the folder's ownership rule: the import, then every body."""
    measured, imported = import_source(ops, args, canon, record, dest, owned, claim)
    src_mesh, src_seq = _pkg(measured['mesh']), _pkg(measured['sequence'])
    n = len(canon['frames']['t_s'])

    src_ref = _ok(ops.run_file(RETARGET, MOCAP_RETARGET_ACTION='ref_pose', MESH=src_mesh), 'source ref pose')
    src_local, src_parents, src_order = _local_pose(src_ref)
    hips = mr.CMU_ROLES['pelvis']
    ref_globals = mr.pose_globals(src_local, src_parents, src_order)
    lift = ref_globals[hips][0][2] - min(p[2] for p, _ in ref_globals.values())
    src_pose = mr.pose_globals(src_local, src_parents, src_order, root_offset_z=lift, pelvis=hips)
    want = mr.segment_directions(src_pose, mr.CMU_ROLES)
    src_arm = mr.arm_bones(mr.CMU_ROLES, src_parents)
    src_bones = sorted({b for v in mr.CMU_ROLES.values() for b in (v if isinstance(v, list) else [v])}
                       | set(src_arm) | {src_parents[b] for b in src_arm})
    src_reply = _ok(ops.run_file(RETARGET, timeout=1800, MOCAP_RETARGET_ACTION='sample', SEQUENCE=src_seq,
                                 BONES=src_bones, FRAMES=list(range(n))), 'sample source')
    src_samples, src_grid = _frames(src_reply), mr.sample_grid(src_reply)     # the grid a free elbow pairs on
    src_bad = _non_finite(src_samples)
    if src_bad:     # every body reads the take: nothing is retargeted from a take that is not whole numbers
        raise RuntimeError('the imported take: %s on %d bone frame(s) (%s)' % (
            mr.ARM_NON_FINITE, len(src_bad), ', '.join('%s %s' % fb for fb in src_bad[:8])))
    # the source arms' reversals at speed (marker noise: the round-2 weapon twitch, #65) fixed on the take itself,
    # before anything reads it: every body retargets, and every check compares against, the fixed take
    dt = 1.0 / float(canon['fps'])
    src_fix, src_samples = source_arm_fix(ops, src_seq, src_samples, src_parents, src_arm, n, dt)
    # and the toes' flutter inside the labelled contacts (#104), on the take too, so every body with a toe bone and the
    # contact pivot after the bake (it holds the ball landmark, which rides the toe) see the planted toe
    toe_fix, src_samples = source_toe_fix(ops, src_seq, src_samples, src_parents, n, dt,
                                          plant_windows(plant, canon['frames']['source_frame']) if plant else None)
    # the take's own neutral arms (#65): an armed body's carry pose is paired with THIS, so the source's arm motion
    # plays around the carry instead of being replaced by it (round 2: the idle overwrite made the arms stiff)
    neutral = mr.neutral_frame(src_samples, src_arm, src_parents)
    src_arm_offsets = mr.arm_pose_offsets(src_local, {b: mr._local_rot(src_samples[neutral], b, src_parents)
                                                      for b in src_arm})
    # each source hand's travel relative to the source chest: an armed body's swing budget, x its pelvis ratio (#65)
    src_hand_travel = {s: mr.swing_travel(src_samples, src_parents, mr.CMU_ROLES, [mr.CMU_ROLES['hand_' + s]])[
        mr.CMU_ROLES['hand_' + s]] for s in 'lr'}
    # and each source hand's lift: the most its elevation seen from its shoulder rises above the neutral frame's, the
    # lift bound (deg: an angle needs no body ratio; round 5)
    src_hand_lift = mr.source_hand_lift(src_samples, src_parents, mr.CMU_ROLES, neutral)

    os.makedirs(args.out, exist_ok=True)
    passed = []
    for body in args.bodies:
        h = dyn_hero.resolve(body)
        roles = h['profile']['roles']
        hero_rig = hero_kinds.editor(ops, body, 'ik_rig_describe', {'path': h['ik_rig']})
        tgt_root = hero_rig['root_motion']
        folder = '%s/%s' % (dest, h['short'])
        # this body's packages on the revision's record before they are written (a run stopped part-way leaves
        # nothing unrecorded): the two rigs, the retargeter and the bake, by the names they are built at below
        outputs = body_outputs(dest, args.batch, h['short'], src_seq)
        ap.add_owned(owned, dest, list(outputs.values()))
        tgt_ref =_ok(ops.run_file(RETARGET, MOCAP_RETARGET_ACTION='ref_pose', MESH=h['mesh']), 'target ref pose')
        if 'skeleton_delta' in tgt_ref:
            print('REST_SOURCE %s mesh vs skeleton: %s' % (body, json.dumps(tgt_ref['skeleton_delta'])), flush=True)
        tgt_local, tgt_parents, tgt_order = _local_pose(tgt_ref)
        # mocap-only rigs on both sides (the hero rig, which the template retarget uses, is untouched): legs end at
        # the foot, the ball is its own toe chain where the body has one, and the target solves a foot goal per leg
        tgt_chains = mr.mocap_chains(roles, tgt_parents)
        goals, chain_goals, solvers = mr.ik_rig_goals(roles)
        tgt_rig_path = outputs['target_rig']
        ap.realize(ops, hero_kinds.ik_rig(body), tgt_rig_path,
                   core.ik_rig_spec(tgt_rig_path, h['mesh'], roles['pelvis'], tgt_chains, root_motion=tgt_root,
                                    goals=goals, chain_goals=chain_goals, solvers=solvers))
        src_roles = mr.source_roles(roles)          # the source shaped like this body (no ball: no toe chain)
        src_chains = mr.mocap_chains(src_roles, {b['name']: b['parent'] for b in canon['bones']})
        src_rig_path = outputs['source_rig']
        src_rig = ap.realize(ops, hero_kinds.ik_rig(body), src_rig_path,
                             core.ik_rig_spec(src_rig_path, src_mesh, hips, src_chains, root_motion=hips))['described']
        rtg = outputs['retargeter']
        spec = core.retargeter_spec(rtg, src_rig_path, tgt_rig_path, roles['pelvis'], [c[0] for c in tgt_chains],
                                    [c[0] for c in src_chains], root=tgt_root, source_mesh=src_mesh,
                                    source_root=core.source_root_motion(src_rig)[0],
                                    single_bone=core.single_bone_chains(src_chains, tgt_chains))
        ops_list = list(core.DEFAULT_OPS)      # the engine stacks a child op just before its parent (measured)
        ops_list.insert(ops_list.index(mr.RUN_IK_OP), mr.BLEND_OP)
        ops_list.insert(ops_list.index(mr.RUN_IK_OP), mr.SCALE_OP)
        ops_list.insert(ops_list.index(mr.RUN_IK_OP), mr.OFFSET_OP)
        spec['op_types'] = ops_list
        legs = [chain for chain, _, _, _ in mr.FOOT_GOALS]
        ik = {'legs': legs, 'blend': mr.BLEND,
              'ik_enabled': not args.no_ik}
        modes = ({} if args.interpolated else
                 mr.chain_rotation_modes(src_chains, src_parents, tgt_chains, tgt_parents))
        for chain, mode in modes.items():
            spec['fk_chain_settings'][chain]['rotation_mode'] = mode
        # the knees bend mr.KNEE_BEND_DEG past the source's, the way the take's do: a straight source knee would
        # otherwise reach the Limb solver exactly straight, and it collapses such a knee onto the hip-goal line (#74)
        offsets = ({} if args.zero_offsets else mr.pose_offsets(tgt_local, tgt_parents, tgt_order, roles,
                                                                mr.bend_knees(want, src_pose, src_samples, src_roles)))
        # an armed hero (carry.json): its arms' retarget pose is its own carry (the idle's first frame), paired with
        # the take's neutral arms on the source side; fingers and weapon then come from the idle (editor_carry)
        entry = None if args.mocap_arms else _carry_config().get(body)
        carry_clip, swing_override = mr.carry_entry(entry)
        carry_aim = mr.carry_aim(entry)
        src_offsets, arm_plan = {}, None
        if carry_clip and not args.zero_offsets:
            tgt_arm = mr.arm_bones(roles, tgt_parents)
            # with the arms, each chest and its ancestors on the same frame of the same clip: the carry's attitude
            # to world up (mr.carry_attitude) is the carry clip's chest's
            chests = {tgt_parents[roles['clavicle_' + s]] for s in 'lr' if roles.get('clavicle_' + s)}
            above = set()
            for c in chests:
                while c is not None:
                    above.add(c)
                    c = tgt_parents.get(c)
            read = _ok(ops.run_file(RETARGET, MOCAP_RETARGET_ACTION='pose_local', ANIM=carry_clip, TIME=0.0,
                                    BONES=sorted(set(tgt_arm) | above)), 'carry pose %s' % body)['local_q']
            held_pose = {b: read[b] for b in tgt_arm}
            carry_chest_q = {c: acclaim.quat_from_matrix(mr.component_rot(read, tgt_parents, c)) for c in chests}
            offsets = dict(offsets, **mr.arm_pose_offsets(
                tgt_local, {b: acclaim.matrix_from_quat(q) for b, q in held_pose.items()}))
            src_offsets = src_arm_offsets
            # the chest of the target retarget pose the carry is paired with: not an asset's, but the pose these
            # offsets build (the target's reference pose with each segment swung onto the source's rest directions,
            # mr.pose_offsets, and the arms at the carry), the one written to the retargeter below
            # (retarget_pose_spec) and the motion check's tgt_pose; rotations only, so before the ground offset
            ret_pose = mr.pose_globals(tgt_local, tgt_parents, tgt_order, offsets)
            retarget_chest_q = {c: acclaim.quat_from_matrix(ret_pose[c][1]) for c in chests}
            arm_plan = {'source_neutral_frame': neutral, 'carry_pose': carry_clip, 'source_bones': src_arm,
                        'target_bones': tgt_arm, 'carry_local_q': held_pose, 'carry_chest_q': carry_chest_q,
                        'retarget_chest_q': retarget_chest_q}
        # a body with no carry (#104): each arm with nothing in its hand gets a rest pose of the body's own (its
        # reference stance and torso capsules alone, the same on every take), paired with the take's neutral arm as
        # a carry is (mocap_retarget.free_arm_offsets). An armed body's free hand already rests in its carry clip,
        # the hero's own idle, and is left as it was.
        rest_sides = rest_arm_sides(carry_clip, args, roles, h['profile'])
        arm_rest = {'sides': rest_sides, 'source_neutral_frame': neutral, 'arms': {}}
        src_hinge = None
        if rest_sides:
            src_offsets = dict(src_offsets, **free_arm_rest(src_arm_offsets, src_parents, rest_sides))
            # the performer's hinge, read once on the whole take: the free elbow's flexion (below) and, carried
            # through the source rest pair, the rest's facing (round 27, mocap_retarget A FREE ARM'S FACING)
            src_hinge = mr.source_elbow_hinge(src_samples, src_roles, src_parents, [str(k) for k in range(n)],
                                              rest_sides)
        # faced only where the source's keys cover its grid (the elbow and shoulder that pair by index would be
        # declined after the rest was turned for them) and the upper arm is retargeted ONE_TO_ONE (the pairing
        # the turn is derived for: the same eligibility the pairing axis reads below)
        on = getattr(args, 'arm_facing', True)

        def face(pose):         # the facing off records none of it (cd8f324's record)
            if not on:
                return None, None
            return arm_facing(src_hinge, pose, src_parents, src_roles, rest_sides, on,
                              covered=mr.grid_covers(src_grid, n),
                              eligible=one_to_one_arms(roles, tgt_chains, tgt_parents, modes))
        # the free arms' pair (an armed body's offsets pass through untouched): the rest, and the source's reference
        # upper arm swung onto its aim (w36, mocap_retarget THE REST PAIR'S AIM) only on the arms the stage's
        # shoulder push will run on, which gives what the body needs out of the way (THE SHOULDER PUSH)
        pushable, unswung, not_one = push_arms(args, rest_sides, one_to_one_arms(roles, tgt_chains, tgt_parents, modes),
                                               src_hinge, n, tgt_local, tgt_parents, tgt_order, roles,
                                               mr.grid_covers(src_grid, n))
        src_offsets, body_src_pose, offsets, arms, facing_rec, pair_rec = arm_rest_pair(
            src_local, src_parents, src_order, src_offsets, lift, hips, src_roles, tgt_local, tgt_parents, tgt_order,
            roles, offsets, h['profile'], rest_sides, face, eligible=pushable, unswung=unswung)
        swung = set((pair_rec or {}).get('swung') or [])
        shipped = (pair_rec or {}).get('shipped_shift') or {}
        if rest_sides:
            arm_rest['arms'], arm_rest['pair'] = arms, pair_rec
            if on:
                arm_rest['facing'] = facing_rec
        feet = {s: {'foot_bone': roles['foot_' + s], 'ball_bone': roles.get('ball_' + s)} for s in 'lr'}
        landmarks = _ok(ops.run_file(EVALUATE, timeout=900, MOCAP_EVAL_ACTION='landmarks', MESH=h['mesh'],
                                     FEET=feet), 'landmarks')['feet']
        grounded = 0.0 if args.ungrounded else mr.ground_offset(
            mr.pose_globals(tgt_local, tgt_parents, tgt_order, offsets), landmarks)
        # the two scales (round 19, mocap_retarget.leg_scale): k, the legs' (the goals' x, y, the pelvis's travel and
        # height above the ankles, the stance's goal spacing, the slide band), and r, the pelvis heights' (the
        # Pelvis Motion op's own ratio, and the body's size: the arm swing's travel budget)
        tgt_pose_g = mr.pose_globals(tgt_local, tgt_parents, tgt_order, offsets, grounded, roles['pelvis'])
        scales = mr.leg_scale(src_pose, src_roles, tgt_pose_g, roles)
        ik['scale'] = scales['k']
        ik['pelvis_motion'] = mr.pelvis_motion_settings(scales)
        print('LEG_SCALE %s: k %.4f (legs %.2f / %.2f cm), r %.4f, ankles %.2f / %.2f cm; pelvis motion %s' % (
            body, scales['k'], scales['leg_target_cm'], scales['leg_source_cm'], scales['r'],
            scales['ankle_target_cm'], scales['ankle_source_cm'], json.dumps(ik['pelvis_motion'])))
        ik['offsets'], stance_plan = mr.stance_offsets(src_samples, src_roles, src_pose, tgt_pose_g, roles, scales['k'])
        poses = [mr.retarget_pose_spec(rtg, POSE, 'source', src_offsets, (0.0, 0.0, lift)),
                 mr.retarget_pose_spec(rtg, POSE, 'target', offsets, (0.0, 0.0, grounded))]
        # a free arm's rest that clears the body neither faced nor as today where it ships: decided BEFORE any asset
        # is written (second review of 3b89fec: the retargeter was saved with the rejected pose, then the bake skipped)
        refused = not_one + rest_refusal(arm_rest)
        described = None
        if not refused:
            described = ap.realize(ops, retargeter_with_poses(ops, body, poses, modes, ik), rtg,
                                   spec)['described']['poses']

        baked = outputs['bake']
        # every free arm bone's local rotation on the target retarget pose: the rest the free arm stage turns off,
        # read by the bake precheck too (a faced arm's hinge plane)
        ret_arm = mr.pose_globals(tgt_local, tgt_parents, tgt_order, offsets)
        free_rest = {b: mr._local_rot(ret_arm, b, tgt_parents) for b in mr.arm_bones(roles, tgt_parents)}
        unfaced = {s: (r.get('facing') or {}).get('unfaced_local_q')
                   for s, r in ((arm_rest or {}).get('arms') or {}).items()}
        ap.delete_asset(ops, baked)     # no stale bake stands for this run, refused or not
        if refused:     # nothing written: the retargeter keeps what it had, nothing baked
            bake = {'problems': refused}
        else:
            with timed(h['short'], 'bake'):
                bake = hero_kinds.editor(ops, body, 'bake', {
                    'clips': [src_seq], 'destinations': {src_seq: baked}, 'source_mesh': src_mesh,
                    'vary_pairs': core.vary_pairs(src_chains, tgt_chains), 'retargeter': rtg,
                    'clip_prefix': h['short'] + '_', 'retarget_dir': folder}, timeout=1800)
            if not bake.get('problems'):
                # a faced arm that cannot get its elbow, known now (decided as the free arm stage decides it; a check
                # that raises refuses too): the provisional bake dropped before any stage writes to it (the row
                # fails; nothing faced-without-elbow is left standing)
                with timed(h['short'], 'bake_precheck'):
                    late = bake_precheck(ops, baked, n, roles, tgt_parents, h['profile'], free_rest, src_grid, unfaced,
                                         src_hinge, swung)
                if late:
                    ap.delete_asset(ops, baked)
                    bake = {'problems': late}

        # an armed hero holds its weapon in its own carry (#65): fingers and weapon bones from its idle
        carried, carry = [], None
        if carry_clip and not bake.get('problems'):
            carried = mr.carry_bones(tgt_parents, roles)
            carry = _ok(ops.run_file(RETARGET, timeout=1800, MOCAP_RETARGET_ACTION='carry', SEQUENCE=baked,
                                     CARRY=carry_clip, BONES=carried), 'carry %s' % body)
        held = sorted({b for b in carried if b.lower().startswith('weapon')}
                      | ({roles.get('hand_l'), roles.get('hand_r')} - {None} if carried else set()))
        tgt_bones = sorted({b for k, v in roles.items() if k in mr.CMU_ROLES and v
                            for b in (v if isinstance(v, list) else [v])} | {tgt_root} | set(held))
        swing_at = mr.swing_props(h['profile'], roles) if carry else []     # held props with geometry (#65)
        if carry:              # the arm swing's after-check measures the chests and capsule bones too (#65)
            tgt_bones = sorted(set(tgt_bones) | set(mr.swing_bones(h['profile'], roles, tgt_parents, swing_at)))
        else:                  # the arm pose measure (#104) places the capsules and hand tips too
            tgt_bones = sorted(set(tgt_bones) | set(mr.swing_bones(h['profile'], roles, tgt_parents, [])))
        row = {'body': body, 'retargeter': rtg, 'source_ik_rig': src_rig_path, 'source_chains': src_chains,
               'fk_rotation_modes': modes, 'target_ground_offset_cm': grounded, 'target_ik_rig': tgt_rig_path,
               'ik_enabled': not args.no_ik, 'pivot_enabled': not args.no_pivot, 'labels': args.labels,
               'baked': baked, 'zero_offsets': args.zero_offsets,
               'source_pelvis_lift_cm': lift, 'pelvis_height_ratio': scales['r'], 'leg_ratio': scales['k'],
               'leg_scale': scales, 'pelvis_motion': ik['pelvis_motion'], 'target_offsets': offsets,
               'pose_readback': described,
               'bake': {k: bake.get(k) for k in ('problems', 'saved', 'clips')}, 'source_import': {
                   k: imported.get(k) for k in ('passed', 'fbx_sha256', 'canon_sha256', 'import_offset_rotation')}}
        if bake.get('problems'):
            row['motion'] = {'passed': False, 'problems': ['the bake refused: %s' % bake['problems']]}
            row['pivot'] = {'applied': False, 'reason': 'the bake refused'}
            row['arm_rest'] = arm_rest      # the candidates measured: why the rest was refused, if it was
        else:
            # the contact pivot (#60) after the carry (it writes only thigh, calf and foot keys) and before the motion
            # check, which then measures the bake as it ships
            if args.no_pivot:
                pivot_rec, pivot_plan, pivot_before = {'applied': False, 'reason': '--no-pivot'}, None, None
            else:
                with timed(h['short'], 'pivot_write'):
                    pivot_rec, pivot_plan, pivot_before = pivot_write(
                        ops, labels, canon, baked, roles, tgt_parents, landmarks, n,
                        profile=None if getattr(args, 'no_stance', False) else h['profile'],
                        source_flex=source_knee_flexion(src_samples, src_roles, n), dt=dt,
                        reach=not getattr(args, 'no_reach', False),
                        approach={s: dict(pts, scale=scales['k']) for s, pts in source_soles(
                            src_samples, ref_globals, n).items()},
                        record=(os.path.join(args.record_legs, '%s_r%d_%s_legs.json' % (args.batch, args.revision, body))
                                if getattr(args, 'record_legs', None) else None))
            # each performer humerus in its target upper arm's frame on the retarget's two poses (the own axis, read by
            # the armed arm stage and by the free arms below)
            source_axis = mr.pairing_axes(body_src_pose, mr.pose_globals(tgt_local, tgt_parents, tgt_order, offsets),
                                          roles, one_to_one_arms(roles, tgt_chains, tgt_parents, modes))
            # the arm swing amount (#65): after the carry and the pivot (it writes only clavicle-to-hand keys; the
            # pivot's calves place two of its capsules), before the re-sample the motion check measures
            with timed(h['short'], 'arm_swing_write'):
                swing, swing_model = arm_swing_write(ops, baked, n, h['profile'], roles, tgt_parents, arm_plan if carry else None,
                                        swing_at, src_hand_travel, scales['r'], swing_override, args.full_swing, dt,
                                        mr.source_hand_accel(src_samples, src_roles, src_parents, dt,
                                                             [str(k) for k in range(n)]), src_hand_lift,
                                        whip=getattr(args, 'damp_whip', True),
                                        retime=getattr(args, 'swing_retime', True),
                                        floor_clear=(mr.carry_floor_clear(entry)
                                                     if getattr(args, 'floor_clear', True) else None),
                                        **heft_args(entry, args, swing_at),
                                        record=(os.path.join(args.record_arms, '%s_r%d_%s_arms.json' % (
                                            args.batch, args.revision, body))
                                                if getattr(args, 'record_arms', None) else None),
                                        source_elbow_flex=mr.source_elbow_flexion(src_samples, src_roles,
                                                                                  [str(k) for k in range(n)]),
                                        carry_aim_deg=carry_aim, source_frames=src_samples,
                                        source_axis=source_axis)
            # a free arm's own axis (round 24, mocap_retarget.free_arm_align): its rest is the retarget pose's arm;
            # its elbow the performer's flexion in the rest's hinge plane (round 25, mocap_retarget FREE_ELBOW)
            with timed(h['short'], 'free_arm_write'):
                free, free_model = free_arm_write(
                    ops, baked, n, h['profile'], roles, tgt_parents, free_rest, source_axis, rest_sides,
                    source_flex=src_hinge, source_grid=src_grid, dt=dt, shoulder=swung, unfaced=unfaced,
                    shipped=shipped, drop=lambda: ap.delete_asset(ops, baked))
            # the twist helpers (twist_helpers, round 26), last on the arms: each fitted helper keeps its share of
            # its upper arm's roll as the arm stages left it, written and checked (or taken back) here
            with timed(h['short'], 'twist_helper_stage'):
                twist = twist_helper_stage(ops, baked, n, body, h['profile'], roles, tgt_parents, tgt_local, dt)
            tgt_samples =_frames(_ok(ops.run_file(RETARGET, timeout=1800, MOCAP_RETARGET_ACTION='sample',
                                                   SEQUENCE=baked, BONES=tgt_bones, FRAMES=list(range(n))),
                                      'sample %s' % body))
            feet_bake = pivot_rec.pop('bake_feet', None)
            ankles_bake = pivot_rec.pop('bake_ankles', None)
            row['pivot'] = pivot_check(pivot_rec, pivot_plan, landmarks, pivot_before, tgt_samples)
            tgt_pose = mr.pose_globals(tgt_local, tgt_parents, tgt_order, offsets, grounded, roles['pelvis'])
            # the feet at the source and the bake, per frame, for the review to set beside the rendered foot
            row['foot_stages'] = foot_stages(src_samples, body_src_pose, tgt_pose, src_roles, roles, feet_bake, n,
                                             1.0 / dt if dt else None, ankles_bake)
            # leg IK, and the pivot, turn thigh and calf off the source's directions by design: those rows are
            # reported, not banded. A foot is banded unless the pivot's floor fix turned it: the pivot otherwise
            # restores each foot's component rotation, so its end-effector row is the bake's own. A floor fix turns
            # the foot off the source's by design (the source's sole went through the floor), so that foot's row is
            # reported, and pivot_check gates it instead: the written rotation is the bake's turned by the planned fix.
            legs_moved = not args.no_ik or row['pivot'].get('applied')
            ik_moved = (tuple('%s->%s' % s for s in mr.SEGMENTS if s[0].startswith(('thigh', 'calf')))
                        if legs_moved else ())
            ik_moved += tuple('foot_' + s for s, leg in sorted((row['pivot'].get('legs') or {}).items())
                              if leg.get('floor_fix_by_frame'))
            # an armed body's arm SEGMENTS start from its carry, not the source's direction, and a free arm's from its
            # rest (#104): reported. Their rotation since the retarget pose (the swing itself) must match the
            # source's: banded, every arm bone
            arms = tuple('%s->%s' % s for s in mr.SEGMENTS
                         if s[0].startswith(('clavicle', 'upperarm', 'lowerarm'))
                         and (arm_plan or s[0][-1] in rest_sides))
            row['motion'] = mr.motion_check(src_samples, tgt_samples, body_src_pose, tgt_pose, src_roles, roles,
                                            BAND_DEG, reported=ik_moved + arms,
                                            delta_roles=[r for r in mr.ARM_DELTA if not r.startswith('hand')],
                                            arm_alpha=swing['alpha'] if swing.get('applied') else 1.0,
                                            # the push-out's frames are reported; a free arm's shoulder is not
                                            # exempted: its correction is in free_model.turns, taken out, the rest
                                            # banded on every frame
                                            corrected={s: (arm.get('push') or {}).get('corrected_frames') or []
                                                       for s, arm in (swing.get('arms') or {}).items()},
                                            attitude=swing.get('attitude') if swing.get('applied') else None,
                                            reshaped=whip_frames(swing),
                                            distal=swing.get('distal') if swing.get('applied') else None,
                                            turns=(getattr(swing_model, 'turns', None) if swing.get('applied') else
                                                   free_model.turns if free.get('applied') else None),
                                            parents=tgt_parents)
            row['motion']['pivot_passed'] = row['pivot']['passed']
            row['motion']['passed'] = row['motion']['passed'] and row['pivot']['passed']
            row['arms'] = arm_plan
            row['arm_swing'] = arm_swing_check(swing, swing_model, h['profile'], roles, tgt_parents, swing_at, tgt_samples)
            row['motion']['arm_swing_passed'] = row['arm_swing']['passed']
            row['motion']['passed'] = row['motion']['passed'] and row['arm_swing']['passed']
            # the hands' finger knuckles (mr.hand_axis) and the bones the arms' body sits on (mr.arm_body_bones,
            # #120) in their own sample, so every other check reads the same sample as before; the free arms' landed
            # clearance and the arm pose measure read it, as the stage planned on those bones
            axis_bones = sorted(({b for s in 'lr' if roles.get('hand_' + s)
                                  for b in mr.hand_axis_bones(tgt_parents, roles['hand_' + s])}
                                 | set(mr.arm_body_bones(h['profile']))) - set(tgt_bones))
            pose_samples = tgt_samples
            if axis_bones:
                extra = _frames(_ok(ops.run_file(RETARGET, timeout=1800, MOCAP_RETARGET_ACTION='sample',
                                                 SEQUENCE=baked, BONES=axis_bones, FRAMES=list(range(n))),
                                    'sample hands %s' % body))
                pose_samples = {k: dict(f, **extra.get(k, {})) for k, f in tgt_samples.items()}
            # the free arms gated on what landed: keys, recorded problems and the clearance re-read on the re-sample
            arm_rest['own_axis'] = free_arm_check(free, free_model, pose_samples, h['profile'], roles, unfaced=unfaced,
                                                  shipped=shipped, swung=swung)
            row['motion']['free_arm_passed'] = arm_rest['own_axis']['passed']
            row['motion']['passed'] = row['motion']['passed'] and arm_rest['own_axis']['passed']
            # the re-sample read whole numbers on every bone, every body (a NaN compares false in every gate above)
            nonfinite = _non_finite(tgt_samples)
            if nonfinite:
                row['motion']['passed'] = False
                row['motion'].setdefault('problems', []).append('%s on %d bone frame(s) of the bake (%s)' % (
                    mr.ARM_NON_FINITE, len(nonfinite), ', '.join('%s %s' % fb for fb in nonfinite[:8])))
            if twist.get('applied') or twist.get('helpers'):      # a profile with no fitted entry: no row at all
                row['twist_helpers'] = twist
                row['motion']['twist_helpers_passed'] = twist['passed']
                row['motion']['passed'] = row['motion']['passed'] and twist['passed']
            for line in twist_report_lines(body, twist):
                print(line)
            if swing_at:       # the held props' run of fast reversals on the written arm (round 4): REPORT-ONLY
                row['motion']['prop_whip'] = mr.prop_whip(tgt_samples, swing_at, roles, tgt_parents, dt)
            # #70, measured (not yet gated): the straps against the legs on the bake
            straps = mr.clearance_bones(h['profile'])
            if straps:
                row['strap_clearance'] = mr.strap_clearance(_frames(_ok(ops.run_file(
                    RETARGET, timeout=1800, MOCAP_RETARGET_ACTION='sample', SEQUENCE=baked, BONES=straps,
                    FRAMES=list(range(0, n, 2))), 'sample straps %s' % body)), h['profile'], canon['frames']['t_s'])
            row['source_arm_fix'] = src_fix
            row['motion']['source_arm_fix_passed'] = src_fix['passed']
            row['motion']['passed'] = row['motion']['passed'] and src_fix['passed']
            # the planted toes (#104): the keys landed on the take (a body without a toe bone carries none of it)
            row['source_toe_fix'] = toe_fix
            row['motion']['source_toe_fix_passed'] = toe_fix['passed']
            row['motion']['passed'] = row['motion']['passed'] and toe_fix['passed']
            # REPORT-ONLY (#104): each arm's angle out from the torso, its wrist off the forearm and its clearance to
            # the body's own capsules, on the bake as it ships
            row['arm_rest'] = arm_rest
            row['motion']['arm_pose'] = mr.arm_pose_measure(pose_samples, tgt_parents, roles, h['profile'])
            if carry:
                row['motion']['grip'] = mr.grip_check(tgt_samples, tgt_parents, roles, carried, GRIP_TOL_CM)
                row['motion']['passed'] = row['motion']['passed'] and row['motion']['grip']['passed']
            if carry:          # the held weapons, and an empty arm's hand, turn no harder than the source hands (#65)
                jerk_at = swing_at + [{'bone': roles['hand_' + s], 'side': s} for s in 'lr'
                                      if roles.get('hand_' + s) and s not in {p['side'] for p in swing_at}]
                # a hand hefted in the component frame: its weapons against the steadied chest (mr.JERK_STEADY_HZ)
                st = mr.heft_steady_sides(swing.get('finish'))
                row['motion']['weapon_jerk'] = mr.weapon_jerk(tgt_samples, src_samples, jerk_at, roles, tgt_parents,
                                                              src_roles, src_parents, dt,
                                                              steady={p['bone'] for p in swing_at if p['side'] in st},
                                                              bare=mr.heft_bare(swing.get('finish')))
                row['motion']['passed'] = row['motion']['passed'] and row['motion']['weapon_jerk']['passed']
            if swing_at:       # the held props' tips above their source arm's cutoff, as the eye sees them (round 4)
                # the ARM's cutoff (the hand may have its own, lower one: mr.spectral_knee); the row is unchanged
                cut = {s: (lambda r: r.get('chain_cutoff_hz', r.get('cutoff_hz')))(
                    src_fix['smooth']['bones'].get(src_roles['hand_' + s]) or {}) for s in {p['side'] for p in swing_at}}
                row['motion']['prop_jitter'] = mr.prop_jitter(tgt_samples, swing_at, roles, tgt_parents, dt, cut)
                row['motion']['passed'] = row['motion']['passed'] and row['motion']['prop_jitter']['passed']
            if held:
                # nothing the hero holds goes below the floor (the weapon cut the ground with the mocap arms)
                low = min((f[b][0][2], b) for f in tgt_samples.values() for b in held)
                row['motion']['held_above_floor_cm'] = {'min_z': low[0], 'bone': low[1], 'passed': low[0] >= 0.0}
                row['motion']['passed'] = row['motion']['passed'] and low[0] >= 0.0
            row['carry'] = carry
            row['motion']['stance'] = dict(mr.stance(src_samples, src_roles, src_pose, tgt_samples, roles, tgt_pose),
                                           plan=stance_plan, goal_offsets=ik['offsets'])
            # the root bone stays on the ground (ROOT_MOTION: generated from the pelvis, snapped to Z = 0)
            root_z = max(abs(f[tgt_root][0][2]) for f in tgt_samples.values())
            row['motion']['root_height_cm'] = {'max_abs': root_z, 'passed': root_z <= ROOT_Z_TOL_CM}
            row['motion']['passed'] = row['motion']['passed'] and root_z <= ROOT_Z_TOL_CM
        # each foot's heel and ball, bone-local (the review places them on every rendered frame: mocap_review.soles)
        row['landmarks'] = landmarks
        path = os.path.join(args.out, '%s_r%d_%s%s.json' % (args.batch, args.revision, body,
                                                             '_zero' if args.zero_offsets else ''))
        with open(path, 'w', encoding='utf-8') as fh:
            json.dump(row, fh, indent=1, sort_keys=True, default=str)
        m = row['motion']
        passed.append(m.get('passed') is True)
        for line in arm_rest_lines(body, row.get('arm_rest'), m.get('arm_pose')):
            print(line)
        for s, a in sorted(((row.get('arm_swing') or {}).get('summary') or {}).items()):
            t, lf = a.get('travel') or {}, a.get('lift') or {}
            print('%s arm %s: alpha %s (set by %s); carry attitude %s deg; travel alpha %s, %s / budget %s cm; '
                  'lift alpha %s, %s / bound %s deg (%s)%s' % (
                      body, s, alpha_text(a['alpha']), a['bound_by'], a.get('attitude_deg'), t.get('alpha'), t.get('measured_cm'),
                      t.get('budget_cm'), lf.get('alpha'), lf.get('measured_deg'), lf.get('bound_deg'), lf.get('point'),
                      '' if not lf or lf.get('passed') else (' OVER' + ('' if lf.get('met') else ' (unmet at the floor)'))))
        for s, a in sorted(((row.get('arm_swing') or {}).get('arms') or {}).items()):
            lf = a.get('lift') or {}
            if lf.get('push_deg'):      # the push-out's own lift, allowed on top of the bound: its own line
                print('%s arm %s: the push-out adds %.2f deg of lift (%s) on top of the arm at its alpha' % (
                    body, s, lf['push_deg'], lf.get('point')))
        for s, a in sorted(((row.get('arm_swing') or {}).get('arms') or {}).items()):
            ru = a.get('rules') or {}
            el, tw, aim = ru.get('elbow') or {}, ru.get('twist') or {}, ru.get('aim') or {}
            if ru:
                print('%s arm %s rules: elbow min %s -> %s deg (%s frame(s) turned, out of plane %s deg); twist share '
                      'w min %s mean %s, hand-off lever min %s mean %s (max turn %s deg); aim %s' % (
                          body, s, el.get('min_before_deg'), el.get('min_after_deg'), el.get('frames_turned'),
                          el.get('out_of_plane_max_after_deg'), tw.get('w_min'), tw.get('w_mean'),
                          tw.get('lever_min'), tw.get('lever_mean'), tw.get('max_turn_deg'),
                          'azimuth %s -> %s deg' % (aim['azimuth_before_deg'], aim['azimuth_after_deg']) if aim
                          else 'none'))
        for s, a in sorted(((row.get('arm_swing') or {}).get('arms') or {}).items()):
            d = a.get('dip') or {}
            if d.get('frames'):
                print('%s arm %s: dip on %d frame(s), alpha min %s mean %s, %d frame(s) below the floor %g (longest %.2f s)%s, '
                      'hand travel kept %s, largest step %s/frame' % (
                          body, s, len(d['frames']), d.get('min_alpha'), d.get('mean_alpha'),
                          d.get('below_floor_frames', 0), mr.SWING_LIFT_FLOOR, d.get('below_floor_longest_s', 0.0),
                          ' LONGER THAN A SWING: judge the stiffness' if d.get('below_floor_long') else '',
                          d.get('hand_travel_kept'), d.get('max_step_per_frame')))
        fin = (row.get('arm_swing') or {}).get('finish') or {}
        for s, hf in sorted((fin.get('heft') or {}).items()):
            pl = hf.get('plan') or {}
            held = hf.get('held') or {}
            print('%s arm %s: heft %s Hz (%s) on %s: %s; hand off its own up to %s deg (p95 %s, wanted %s, %s frame(s) '
                  'held to %s deg); held back on %s key(s) (%s frame(s) eased), jerk band against the %s chest' % (
                      body, s, hf.get('hz'), '%s, aim %s' % (fin.get('heft_frame'), hf.get('aim', 'turn')),
                      hf.get('prop'),
                      'applied at scale %s' % hf.get('scale') if hf.get('applied') else 'LEFT (%s)' % hf.get('why'),
                      hf.get('max_deg', pl.get('max_deg')), pl.get('p95_deg'), pl.get('wanted_max_deg'),
                      pl.get('frames_capped'), pl.get('cap_deg'), held.get('keys', 0), held.get('frames_reduced', 0),
                      hf.get('jerk_chest')))
            fo = hf.get('follow')
            if fo:
                fpl = fo.get('plan') or {}
                fh = fo.get('held') or {}
                print('%s arm %s: follow %s Hz (damping %s, %s, in the %s frame of %s) on the heft: %s; follow up to %s '
                      'deg, hand off its own up to %s deg; held back toward the heft on %s key(s) (%s of it kept there '
                      'on average, by guard %s); the %s tier, the arm turned up to %s deg' % (
                          body, s, fo.get('hz'), fo.get('zeta'),
                          'run as a %s loop' % fpl['loop'] if fpl.get('loop') else 'not a loop',
                          fo.get('frame'), {f: v.get('delivered_mean_deg') for f, v in (fo.get('frames') or {}).items()},
                          'applied at scale %s' % fo.get('scale') if fo.get('applied') else 'LEFT (%s)' % fo.get('why'),
                          fpl.get('max_deg'), fo.get('hand_max_deg'), fh.get('keys', 0), fh.get('kept_mean'),
                          fh.get('by_guard'), fo.get('tier'), fo.get('arm_max_deg')))
        for s, r in sorted((fin.get('retime') or {}).items()):
            for h in r.get('halves') or []:
                if h.get('qualifies'):
                    print('%s arm %s: half swing %s-%s (%.2f s) dip %.3f, whole tip %.3f -> %s: %s' % (
                        body, s, h['from'], h['to'], h['seconds'], h['dip'], h['whole_tip_dip'],
                        h.get('whole_tip_dip_after'), 're-timed (scale %s, shift %s s, hand %s deg)' % (
                            h.get('scale'), h.get('shift_s'), h.get('max_deg')) if h.get('applied')
                        else 'left (%s)' % h.get('why')))
        for s, fl in sorted((fin.get('floor') or {}).items()):
            print('%s arm %s: floor clearance %s cm: min %s -> %s cm (bake %s), %s%s' % (
                body, s, fl['clear_cm'], fl.get('min_before_cm'), fl.get('min_after_cm'), fl.get('bake_min_cm'),
                'lifted %s frame(s), hand up to %s deg' % (fl.get('frames_lifted'), fl.get('max_deg'))
                if fl.get('applied') else 'nothing lifted', '' if fl.get('met', True) else
                ' UNMET (%s)' % fl.get('why')))
        for s, w in sorted(((row.get('arm_swing') or {}).get('not_clearable_worst') or {}).items()):
            print('%s arm %s: %d frame(s) not clearable, worst %.2f cm past the allowance against %s (%s, frame %s)' % (
                body, s, w['frames'], w['depth_cm'], w.get('obstacle'), w.get('piece'), w.get('frame')))
        pv = row.get('pivot') or {}
        print('%s: motion %s; worst segment %s; worst end effector %s; travel %s; root %s; pivot %s -> %s'
              % (body, 'PASS' if m.get('passed') else 'FAIL',
                 max(((v['max_deg'], k) for k, v in m.get('segments', {}).items()), default=None),
                 max(((v['max_deg'], k) for k, v in m.get('end_effectors', {}).items()), default=None),
                 m.get('travel'), m.get('root_height_cm'),
                 ('%s %s' % ('PASS' if pv.get('passed') else 'FAIL', pv.get('hold') or pv.get('problems'))
                  if pv.get('applied') else 'off (%s)' % (pv.get('reason') or pv.get('problems'))), path))
    return all(passed)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('--fbx', required=True)
    p.add_argument('--canon', required=True)
    p.add_argument('--record', required=True)
    p.add_argument('--bodies', nargs='+', default=None,
                   help='the bodies to retarget (default: the batch config\'s "bodies", mocap_cast)')
    p.add_argument('--batch', default='cmu07')
    p.add_argument('--revision', type=int, default=1)
    p.add_argument('--replace', action='store_true',
                   help='clear and rewrite a revision folder that already holds a result (without it the run refuses '
                        'to start there, so a refused or failed run never destroys a previous result)')
    p.add_argument('--zero-offsets', action='store_true')
    p.add_argument('--no-ik', action='store_true', help='leg IK disabled (the proven-OFF of the foot planting)')
    p.add_argument('--mocap-arms', action='store_true', help='keep the mocap arms on armed heroes (the proven-OFF of the carry)')
    p.add_argument('--full-swing', action='store_true',
                   help='armed heroes keep the full source arm swing (the proven-OFF of the arm swing amount, #65)')
    p.add_argument('--no-damp-whip', dest='damp_whip', action='store_false',
                   help='leave a held prop\'s runs of fast reversals undamped (the proven-OFF of '
                        'mocap_retarget.damp_whip, which is on by default)')
    p.add_argument('--no-swing-retime', dest='swing_retime', action='store_false',
                   help='leave a held prop\'s half swings with a speed dip as the arm plays them (the proven-OFF of '
                        'mocap_retarget.finish_held_props\' re-time, on by default)')
    p.add_argument('--no-floor-clear', dest='floor_clear', action='store_false',
                   help='ignore carry.json floor_clear_cm (the proven-OFF of the held props\' floor clearance)')
    p.add_argument('--no-heft', dest='heft', action='store_false',
                   help='ignore carry.json heft_hz (the proven-OFF of the held props\' heft)')
    p.add_argument('--heft-hz', type=float, default=None,
                   help='every armed body\'s held props hefted at this frequency, over carry.json (a sweep rung)')
    p.add_argument('--heft-frame', choices=mr.HEFT_FRAMES, default=None,
                   help='the frame the heft filters the prop\'s turn in, over carry.json (default chest)')
    p.add_argument('--record-arms', default=None, metavar='DIR',
                   help='write each armed body\'s arm stage inputs and decisions to DIR/<batch>_r<rev>_<body>_arms.json '
                        '(the bake sampled, the carry plan, the source hand bands, every switch), for '
                        'Scripts/arm_swing_replay.py to run the arm stage and the held props\' finish on the host')
    p.add_argument('--record-legs', default=None, metavar='DIR',
                   help='write each body\'s leg stage inputs to DIR/<batch>_r<rev>_<body>_legs.json (the bake\'s legs '
                        'sampled, the labels, landmarks, stance profile and source knees), for Scripts/leg_replay.py to '
                        'run the stance, the pivot and the pelvis reach on the host')
    p.add_argument('--no-reach', action='store_true',
                   help='no pelvis reach (mocap_reach): the pelvis stays the bake\'s and a leg the plan asks past its '
                        'reach is clamped straight (the proven-OFF of the pelvis reach)')
    p.add_argument('--heft-aim', choices=mr.HEFT_AIMS, default=None,
                   help='what the heft low-passes, over carry.json: the prop\'s turn, or its far end\'s path (tip)')
    p.add_argument('--no-heft-follow', dest='heft_follow', action='store_false',
                   help='ignore carry.json heft_follow_hz (the proven-OFF of the held props\' follow)')
    p.add_argument('--heft-follow-hz', type=float, default=None,
                   help='every hefted held prop followed at this natural frequency, over carry.json (a sweep rung)')
    p.add_argument('--labels', help='the clip\'s labels (per-contact heel/ball phases drive the contact pivot); '
                                    'none: no pivot, recorded')
    p.add_argument('--no-pivot', action='store_true',
                   help='no contact pivot after the bake (the proven-OFF of the heel/ball hold)')
    p.add_argument('--no-arm-shoulder', dest='arm_shoulder', action='store_false',
                   help="no free arm is pushed out at its shoulder (w36, mocap_retarget THE SHOULDER PUSH) and so none "
                        "is swung onto its rest's aim (THE REST PAIR'S AIM): the pair before the swing, the proven-OFF")
    p.add_argument('--no-arm-facing', dest='arm_facing', action='store_false',
                   help="a free arm's rest is not turned about its upper arm onto the performer's hinge plane (round "
                        "27; the proven-OFF of the facing)")
    p.add_argument('--no-arm-rest', dest='arm_rest', action='store_false',
                   help='a body with no carry keeps the source\'s arms as they are, wrist and all (the proven-OFF of '
                        'the free arm\'s rest pose, #104)')
    p.add_argument('--no-toe-plant', dest='toe_plant', action='store_false',
                   help='leave the source toes as the take has them inside the contacts (the proven-OFF of '
                        'mocap_retarget.toe_plant, #104)')
    p.add_argument('--no-stance', action='store_true',
                   help='the feet as the retargeter set them, lower legs overlapping or not (the proven-OFF of '
                        'mocap_stance)')
    p.add_argument('--ungrounded', action='store_true', help='no ground offset on the target pose (the measured float)')
    p.add_argument('--interpolated', action='store_true', help='every FK chain INTERPOLATED (the measured 5-7 deg knee case)')
    p.add_argument('--out', default=os.path.join(os.path.dirname(HERE), 'Saved', 'MotionTerminalTests', 'mocap',
                                                 'retarget'))
    args = p.parse_args(argv)
    import mocap_cast
    args.bodies = mocap_cast.resolve(args.bodies, args.batch)
    return 0 if run(args) else 1      # a failed motion check fails the process


if __name__ == '__main__':
    sys.exit(main())
