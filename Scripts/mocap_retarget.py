"""Mocap retarget, the decisions: pure Python (no editor). Design: docs/specs/2026-11-16-mocap-intake-design.md
section 7, issue #43.

    CMU_ROLES                         the CMU skeleton's body roles, by canonical bone name
    source_chains(canon)              the source IK rig's chains, through hero_onboard_core.retarget_chains
    retarget_pose_spec(...)           a named retarget pose: per-bone rotation offsets and a root offset, one side
    retarget_pose_mismatch(spec, d)   [difference] between the spec and its read-back

A retarget pose is stored as offsets from the mesh's reference pose (5.9 IKRetargetProcessor.cpp:65-78): each bone's
local rotation becomes ref_local * delta (delta right-multiplied, in the bone's own frame), the root offset is added
to the pelvis's component translation, and SetRootOffsetInRetargetPose keeps only its Z (IKRetargeter.cpp:1105-1122).
The pose is declared here, built in the editor, read back by a separate call through
GetRetargetPoseBoneRotationOffsets / GetRetargetPoseRootOffset, and accepted only when the read-back matches.
"""
import contextlib
import math

try:
    import acclaim
    import hero_onboard_core as core
except ImportError:                              # in the editor, which runs only the editor side
    acclaim = core = None

# Call counts for the retarget stage's time (mocap_retarget_run's RETARGET_TIME lines): name -> calls. Counting adds
# one to an int and reads nothing the solves compute.
TALLY = {}


def tally(name):
    TALLY[name] = TALLY.get(name, 0) + 1

# Canonical (Acclaim) bone names. The CMU spine runs lowerback -> upperback -> thorax; the neck lowerneck ->
# upperneck -> head; each arm humerus -> radius -> wrist -> hand; each leg (from hipjoint) femur -> tibia -> foot ->
# toes. `root` is the hips and carries the take's translation, so it is the pelvis.
CMU_ROLES = {
    'pelvis': 'root', 'spine': ['lowerback', 'upperback', 'thorax'], 'neck': 'lowerneck', 'head': 'head',
    'clavicle_l': 'lclavicle', 'clavicle_r': 'rclavicle', 'upperarm_l': 'lhumerus', 'upperarm_r': 'rhumerus',
    'lowerarm_l': 'lradius', 'lowerarm_r': 'rradius', 'hand_l': 'lhand', 'hand_r': 'rhand',
    'thigh_l': 'lfemur', 'thigh_r': 'rfemur', 'calf_l': 'ltibia', 'calf_r': 'rtibia',
    'foot_l': 'lfoot', 'foot_r': 'rfoot', 'ball_l': 'ltoes', 'ball_r': 'rtoes',
}

TOL_DEG = 1e-4
TOL_CM = 1e-3
SIDES = ('source', 'target')


def source_roles(target_roles):
    """CMU_ROLES shaped like the target: a body without a ball bone (Grux) gets a source leg ending at the foot, so
    both leg chains span the same joints. The FK chains op samples rotations at each bone's normalised distance
    along its chain (FKChainsOp.cpp), so a source chain running on to the toes would hand the target's foot a blend
    of the source's foot and toe rotations (measured on Grux: the feet 26-32 deg off)."""
    return {k: v for k, v in CMU_ROLES.items() if not (k.startswith('ball_') and not target_roles.get(k))}


TOE_CHAINS = (('LeftToe', 'ball_l'), ('RightToe', 'ball_r'))
FOOT_GOALS = (('LeftLeg', 'LeftFootGoal', 'thigh_l', 'foot_l'), ('RightLeg', 'RightFootGoal', 'thigh_r', 'foot_r'))
BLEND_OP = '/Script/IKRig.IKRetargetBlendToSourceOp'
SCALE_OP = '/Script/IKRig.IKRetargetScaleGoalsOp'
OFFSET_OP = '/Script/IKRig.IKRetargetOffsetGoalsOp'
# ...and Offset Goals moves each foot goal outward or inward so the feet are as far apart, for this body's hips, as
# the source's are for its own (stance_offsets): scaling about the origin had given every body the source's spacing
# times its height, so wide-hipped Grux walked with his feet too close (review 2026-11-18, #66).
# ...then Scale Goals multiplies the goal's x and y by the body's pelvis-height ratio, about the component origin
# (ScaleGoalsOp.cpp), the same factor and origin the Pelvis Motion op scales the travel by: a planted source foot
# stays planted at the body's scale. Blend to Source alone left the feet at the SOURCE's scale while the pelvis
# travelled ~1.3x further: legs stretched 58-63 deg off the source and slide grew to 10-13 cm (measured on 07_01).
RUN_IK_OP = '/Script/IKRig.IKRetargetRunIKRigOp'
# Blend to Source on each leg: the IK goal takes the source ankle's horizontal position (x, y) outright, keeping the
# computed height and the goal's rotation; the pelvis is not re-applied. Run IK Rig alone scales the source leg by
# span ratios while the Pelvis Motion op scales travel by the pelvis-height ratio, so a planted source foot still
# slid 2-6 cm on the bodies (#60; BlendToSourceOp.cpp, RunIKRigOp.cpp, PelvisMotionOp.cpp:323).
BLEND = {'blend_to_source': 1.0, 'translation_alpha': 1.0, 'translation_per_axis_alpha': [1.0, 1.0, 0.0],
         'rotation_alpha': 0.0, 'apply_pelvis_offset': 0.0}


def mocap_chains(roles, parents):
    """The mocap rigs' chains: the hero chain names with each leg ending at the FOOT (the IK goal's bone, the same
    joints on every body and on the source), and the ball as its own one-bone toe chain where the skeleton has one
    (Grux has none), so FK still carries the toes."""
    legs = {k: v for k, v in roles.items() if not k.startswith('ball_')}
    out = []
    for name, start, end in core.retarget_chains(legs, parents):
        side = {'LeftArm': 'l', 'RightArm': 'r'}.get(name)
        if side and roles.get('lowerarm_' + side):
            # the arm ends at the forearm, so upper arm and forearm map one to one: the CMU arm runs humerus ->
            # radius -> wrist -> hand, a Paragon arm upperarm -> lowerarm -> hand, and one 4-to-3 interpolated
            # chain spread the wrist into the forearm (Grux's elbows 10-23 deg off the source, #65).
            # The hand chain then starts at the FIRST bone below the forearm and ends at the hand: the CMU wrist ->
            # hand, the Paragon hand alone. Every bone between the two chains must be in one of them: the FK op
            # re-roots each source chain on the TARGET chain parent's current pose, offset by the retarget pose
            # (FKChainsOp.cpp:167-171), and keeps only the chain's own locals (:43; chain parent = the start bone's
            # parent, IKRetargetProcessor.cpp:630-634). A hand chain of lhand alone (parent lwrist) froze the wrist's
            # local rotation at its retarget pose: the hands lost exactly the CMU wrist's motion (30.75/36.73 deg
            # on 07_01, 71.80/63.13 on 93_03, both bodies). The one-bone target chain has param 1.0
            # (IKRetargetProcessor.cpp:904-907), so INTERPOLATED samples the source chain's last bone, the hand
            # (:689-692), with the wrist's local rotation inside it; ONE_TO_ONE would take the wrist (FKChainsOp.cpp
            # :298-301), and chain_rotation_modes never sets it on chains of unequal length.
            fore = roles['lowerarm_' + side]
            below = chain_bones(fore, end, parents)[1:]
            if not below:
                raise ValueError('%s: hand %s is the forearm %s' % (name, end, fore))
            out += [(name, start, fore), (name.replace('Arm', 'Hand'), below[0], end)]
        else:
            out.append((name, start, end))
    out += [(name, roles[role], roles[role]) for name, role in TOE_CHAINS if roles.get(role)]
    return out


def ik_rig_goals(roles):
    """goals, chain_goals and solvers (hero_onboard_core.ik_rig_spec) for the mocap target rig: a foot goal per
    leg, each solved by its own Limb solver from the thigh."""
    goals = [(goal, roles[foot]) for _, goal, _, foot in FOOT_GOALS]
    chain_goals = {chain: goal for chain, goal, _, _ in FOOT_GOALS}
    solvers = [{'type': core.LIMB_SOLVER, 'start_bone': roles[thigh], 'goals': [goal]}
               for _, goal, thigh, _ in FOOT_GOALS]
    return goals, chain_goals, solvers


def ik_mismatch(ik, described):
    """[difference] between the foot planting asked for ({'legs', 'blend', 'ik_enabled'}) and editor_ik's read-back:
    each leg's Run IK Rig enable_ik, and a Blend to Source op that is a child of Run IK Rig, enabled, holding exactly
    the legs with the declared settings."""
    if not isinstance(described, dict) or described.get('error'):
        return ['foot planting not read back: %s' % ((described or {}).get('error'),)]
    out = []
    for leg in ik['legs']:
        got = (described.get('run_ik') or {}).get(leg)
        if got is not ik['ik_enabled']:
            out.append('Run IK Rig %s enable_ik %r, wanted %r' % (leg, got, ik['ik_enabled']))
    b = described.get('blend')
    if not isinstance(b, dict):
        return out + ['no Blend to Source op']
    if b.get('parent') != b.get('run_ik_name') or not b.get('enabled'):
        out.append('Blend to Source parent %r / enabled %r: it must be an enabled child of %r'
                   % (b.get('parent'), b.get('enabled'), b.get('run_ik_name')))
    chains = b.get('chains') or {}
    blended = ik['legs']
    if sorted(chains) != sorted(blended):
        out.append('Blend to Source chains %s, wanted %s' % (sorted(chains), sorted(blended)))
    for leg, row in chains.items():
        for k, want in ik['blend'].items():
            have = row.get(k)
            close = (isinstance(want, list) and isinstance(have, list) and len(have) == len(want)
                     and all(abs(a - w) <= 1e-6 for a, w in zip(have, want))) or \
                    (not isinstance(want, list) and isinstance(have, (int, float)) and abs(have - want) <= 1e-6)
            if not close:
                out.append('Blend to Source %s %s %r, wanted %r' % (leg, k, have, want))
    s = described.get('scale')
    if not isinstance(s, dict):
        return out + ['no Scale Goals op']
    if s.get('parent') != b.get('run_ik_name') or not s.get('enabled') or not s.get('index', -1) > b.get('index', 0):
        out.append('Scale Goals parent %r / enabled %r / index %r: an enabled child of %r after Blend to Source (%r)'
                   % (s.get('parent'), s.get('enabled'), s.get('index'), b.get('run_ik_name'), b.get('index')))
    o = described.get('offset')
    if not isinstance(o, dict):
        out.append('no Offset Goals op')
    else:
        if o.get('parent') != b.get('run_ik_name') or not o.get('enabled') or not o.get('index', -1) > s.get('index', 0):
            out.append('Offset Goals parent %r / enabled %r / index %r: an enabled child of %r after Scale Goals'
                       % (o.get('parent'), o.get('enabled'), o.get('index'), b.get('run_ik_name')))
        oc = o.get('chains') or {}
        if sorted(oc) != sorted(ik['legs']) or any(
                max(abs(a - w) for a, w in zip(oc[leg], ik['offsets'][leg])) > 1e-4 for leg in ik['legs']):
            out.append('Offset Goals chains %s, wanted %s' % (oc, ik['offsets']))
    want = {leg: {'scale_horizontal': ik['scale'], 'scale_vertical': 1.0, 'scale_along_chain': 1.0} for leg in ik['legs']}
    got = s.get('chains') or {}
    if sorted(got) != sorted(want) or any(abs(got[l][k] - v) > 1e-4 for l in want for k, v in want[l].items()):
        out.append('Scale Goals chains %s, wanted %s' % (got, want))
    return out


def source_chains(canon, roles=None):
    """[(chain, start, end)] for the CMU source IK rig: the hero rigs' nine chain names, so the exact chain map pairs
    them by name. roles: source_roles(target) (default CMU_ROLES). Raises when a role's bone is not in the take."""
    roles = roles or CMU_ROLES
    parents = {b['name']: b['parent'] for b in canon['bones']}
    missing = sorted({b for v in roles.values() for b in (v if isinstance(v, list) else [v])} - set(parents))
    if missing:
        raise ValueError('CMU roles name bones the take does not have: %s' % ', '.join(missing))
    return core.retarget_chains(roles, parents)


def _yaw_quat(deg):
    h = math.radians(deg) / 2
    return [math.cos(h), 0.0, 0.0, math.sin(h)]


def yaw_canon(canon, deg):
    """The take turned `deg` about +Z (UE yaw: +90 takes +X to +Y) at the origin, as Interchange's
    ImportOffsetRotation turns an import: the root's rest offset, rest rotation, translation and rotation; every
    other bone is relative to it and unchanged."""
    q = _yaw_quat(deg)
    m = acclaim.matrix_from_quat(q)
    out = dict(canon)
    root = canon['bones'][0]
    if root['parent'] is not None:
        raise ValueError('bone 0 is not the root')
    turn = lambda r: acclaim._normalise(acclaim.quat_from_matrix(acclaim.mat_mul(m, acclaim.matrix_from_quat(r))))
    out['bones'] = [dict(root, rest_offset=acclaim.mat_vec(m, root['rest_offset']),
                         rest_rotation=turn(root['rest_rotation']))] + list(canon['bones'][1:])
    frames = dict(canon['frames'])
    frames['pelvis_t'] = [acclaim.mat_vec(m, p) for p in canon['frames']['pelvis_t']]
    local_q = dict(canon['frames']['local_q'])
    local_q[root['name']] = [turn(r) for r in canon['frames']['local_q'][root['name']]]
    frames['local_q'] = local_q
    out['frames'] = frames
    return out


# Target segments the retarget pose aligns, by role: (bone that turns, role whose joint it should point at). Order is
# top-down; the spine and neck turn as one chord from their first bone. The feet are NOT aligned: CMU's ankle-to-toes
# vector is where the markers put those joints, not the sole, and matching it tilted Aurora's foot toes-up 8 cm in
# her retarget pose (measured). A foot keeps its reference orientation, flat on the ground, and its motion is
# carried by the FK chain (and checked by motion_check's end-effector rows). The spine and neck are not aligned
# either: matching CMU's upright chords straightened hunched Grux and tipped his head back (review 2026-11-18, #64).
# They keep the body's own posture and take the source's motion as a delta (POSTURE rows in motion_check).
SEGMENTS = [('clavicle_l', 'upperarm_l'), ('upperarm_l', 'lowerarm_l'), ('lowerarm_l', 'hand_l'),
            ('clavicle_r', 'upperarm_r'), ('upperarm_r', 'lowerarm_r'), ('lowerarm_r', 'hand_r'),
            ('thigh_l', 'calf_l'), ('calf_l', 'foot_l'),
            ('thigh_r', 'calf_r'), ('calf_r', 'foot_r')]


def ground_offset(pose, landmarks):
    """The vertical root offset that puts a retarget pose on the ground: minus the lowest heel or ball, with each
    landmark placed from its bone in `pose` ({bone: (pos, rot 3x3)}; landmarks as mocap_evaluate_run.editor_landmarks
    gives them, bone-local). The Pelvis Motion op scales the source pelvis by target over source pelvis height in
    the retarget poses (PelvisMotionOp.cpp:323-327), so feet stay planted only when both poses stand on the ground;
    the reference pose with the segments swung did not (Aurora's soles 8-17 cm up, Grux's 5 cm: measured)."""
    zs = []
    for f in (landmarks[s] for s in ('l', 'r')):
        for name in ('heel', 'ball'):
            bone = (f.get('ball_bone') or f['foot_bone']) if name == 'ball' else f['foot_bone']
            p, r = pose[bone]
            zs.append(p[2] + acclaim.mat_vec(r, f[name])[2])
    return -min(zs)


def _has(roles, name):
    return bool(roles.get('spine' if name.startswith('spine_') else name))


def _role(roles, name):
    if name == 'spine_first':
        return roles['spine'][0]
    if name == 'spine_last':
        return roles['spine'][-1]
    return roles[name]


def segment_directions(ref, roles):
    """{(bone role, joint role): unit direction} in component space from a reference pose {bone: (pos, rot)}."""
    out = {}
    for a, b in SEGMENTS:
        if not (_has(roles, a) and _has(roles, b)):
            continue
        pa, pb = ref[_role(roles, a)][0], ref[_role(roles, b)][0]
        d = [pb[k] - pa[k] for k in range(3)]
        n = math.sqrt(sum(c * c for c in d))
        if n < 1e-6:
            raise ValueError('segment %s -> %s has no length' % (a, b))
        out[(a, b)] = [c / n for c in d]
    return out


def _swing(d_from, d_to):
    """The smallest rotation (3x3) taking unit d_from to unit d_to."""
    c = sum(x * y for x, y in zip(d_from, d_to))
    axis = [d_from[1] * d_to[2] - d_from[2] * d_to[1], d_from[2] * d_to[0] - d_from[0] * d_to[2],
            d_from[0] * d_to[1] - d_from[1] * d_to[0]]
    s = math.sqrt(sum(a * a for a in axis))
    if s < 1e-12:
        if c > 0:
            return [[1.0, 0, 0], [0, 1.0, 0], [0, 0, 1.0]]
        raise ValueError('a segment points exactly opposite its target direction: the swing is undefined')
    q = acclaim._normalise([1.0 + c] + axis)   # half-angle quaternion of the swing
    return acclaim.matrix_from_quat(q)


def pose_offsets(ref_local, parents, order, roles, want):
    """Bone-local offsets {bone: [w, x, y, z]} that swing each target segment onto `want` {(a, b): unit direction},
    top-down, keeping each bone's authored roll (a minimal swing). ref_local: {bone: (local translation, local
    rotation 3x3)} of the target's reference pose; order: the bones parents-first."""
    T = acclaim.transpose
    turning = {}
    for a, b in SEGMENTS:                       # a segment the target lacks stays at its reference pose
        if (a, b) in want and _has(roles, a) and _has(roles, b):
            bone = _role(roles, a)
            if bone in turning:
                raise ValueError('segments %s and %s both turn %s' % (turning[bone], (a, b), bone))
            turning[bone] = (a, b)
    local = {b: [list(r) for r in ref_local[b][1]] for b in order}

    def globals_():
        g = {}
        for b in order:
            t, _ = ref_local[b]
            p = parents[b]
            if p is None:
                g[b] = (list(t), local[b])
            else:
                pp, pr = g[p]
                g[b] = ([pp[k] + v for k, v in enumerate(acclaim.mat_vec(pr, t))], acclaim.mat_mul(pr, local[b]))
        return g

    for bone in order:
        if bone not in turning:
            continue
        a, b = turning[bone]
        g = globals_()
        target_joint = _role(roles, b)
        d = [g[target_joint][0][k] - g[bone][0][k] for k in range(3)]
        n = math.sqrt(sum(c * c for c in d))
        swing = _swing([c / n for c in d], want[(a, b)])
        new_global = acclaim.mat_mul(swing, g[bone][1])
        parent_rot = g[parents[bone]][1] if parents[bone] is not None else [[1.0, 0, 0], [0, 1.0, 0], [0, 0, 1.0]]
        local[bone] = acclaim.mat_mul(T(parent_rot), new_global)
    out = {}
    for b in order:
        delta = acclaim.mat_mul(T([list(r) for r in ref_local[b][1]]), local[b])
        out[b] = acclaim._normalise(acclaim.quat_from_matrix(delta))
    return out


# The Limb solver bends the knee toward the FK knee's offset from the hip-goal line, normalised by
# GetSafeNormal(UE_KINDA_SMALL_NUMBER), which returns zero for an offset whose squared length is under 1e-4: a knee
# within 0.01 cm of the line gets no bend direction, lands ON the line, and the thigh comes out a*cosC long and the
# calf b - a*cosC (5.9 LimbSolver.cpp:248-289, Vector.h:2067; #74). Until a bend has been cached (the knee bent more
# than ~8 deg: :268) nothing else supplies one. A target retarget pose copied from a straight source rest leg puts
# its knee exactly on that line, so every frame whose source knee is straight (a mocap solve clamping the knee at its
# joint limit) handed the solver a straight leg: measured 1.17/1.19 cm short thigh/calf on a take's first frames.
# The retarget pose's knee therefore bends this much further than the source's, in the plane the take's own knee
# bends in, so a straight source knee reaches the solver bent by it (about 0.2 cm off the line on a 90 cm leg, 20x
# the threshold) and every other frame's bend grows by it in the same plane: no flip of the knee's side. With the
# leg solved by IK the FK bend only chooses the knee's plane; the knee angle is the goal's.
KNEE_BEND_DEG = 0.5
_LEG_SIDES = ('l', 'r')


def _knee_side_local(frames, thigh, calf, foot):
    """The side the knee bends to over the take, in the thigh's frame: each frame's knee offset from the hip-ankle
    line, rotated into the thigh, summed (a straight frame adds nothing), as a unit vector; None if it never bends."""
    acc = [0.0, 0.0, 0.0]
    for fr in frames.values():
        hip, rot = fr[thigh]
        knee, ankle = fr[calf][0], fr[foot][0]
        u = [ankle[k] - hip[k] for k in range(3)]
        n = math.sqrt(sum(c * c for c in u))
        u = [c / n for c in u]
        v = [knee[k] - hip[k] for k in range(3)]
        d = sum(a * b for a, b in zip(v, u))
        local = acclaim.mat_vec(acclaim.transpose(rot), [v[k] - d * u[k] for k in range(3)])
        acc = [a + b for a, b in zip(acc, local)]
    n = math.sqrt(sum(c * c for c in acc))
    return None if n < 1e-6 else [c / n for c in acc]


def bend_knees(want, pose, frames, roles, deg=KNEE_BEND_DEG):
    """`want` (segment_directions of the source retarget pose `pose`) with each leg's calf direction turned `deg`
    further toward the side the take's knee bends to (KNEE_BEND_DEG). frames: the take, {frame: {bone: (pos, rot)}}
    component space, holding each leg's thigh, calf and foot. The thigh's direction and every other segment are
    unchanged; a new dict is returned. A leg whose knee never bends in the take has no side to bend to: refused."""
    out = dict(want)
    for s in _LEG_SIDES:
        seg_t, seg_c = ('thigh_' + s, 'calf_' + s), ('calf_' + s, 'foot_' + s)
        if seg_t not in want or seg_c not in want:
            continue
        thigh, calf, foot = (_role(roles, r) for r in (seg_t[0], seg_t[1], seg_c[1]))
        side = _knee_side_local(frames, thigh, calf, foot)
        if side is None:
            raise ValueError('the knee of %s never bends in the take: no side to bend its retarget pose to' % thigh)
        t = want[seg_t]
        k = acclaim.mat_vec(pose[thigh][1], side)
        dk = sum(a * b for a, b in zip(k, t))
        k = [k[i] - dk * t[i] for i in range(3)]
        # the turn axis k x t takes t toward -k: the knee then sits on the +k side of the hip-ankle line
        axis = [k[1] * t[2] - k[2] * t[1], k[2] * t[0] - k[0] * t[2], k[0] * t[1] - k[1] * t[0]]
        n = math.sqrt(sum(c * c for c in axis))
        if n < 1e-6:
            raise ValueError('the knee side of %s lies along its thigh: no plane to bend it in' % thigh)
        h = math.radians(deg) / 2.0
        out[seg_c] = list(acclaim.quat_rotate([math.cos(h)] + [math.sin(h) * c / n for c in axis], want[seg_c]))
    return out


def standing_pelvis_height(canon):
    """The pelvis's height above the lowest rest joint (a toe joint) in the canonical rest pose: the source retarget
    pose's root offset when the skeleton's rest puts the hips at the origin."""
    import mocap_import
    rest = acclaim.forward_kinematics(mocap_import.rest_canon(canon), 0)
    pelvis = canon['bones'][0]['name']
    return rest[pelvis][0][2] - min(p[2] for p, _ in rest.values())


def chain_bones(start, end, parents):
    """The bones of a chain, start to end."""
    out, b = [], end
    while b is not None and b != start:
        out.append(b)
        b = parents.get(b)
    if b != start:
        raise ValueError('%s does not descend from %s' % (end, start))
    return [start] + out[::-1]


def chain_rotation_modes(src_chains, src_parents, tgt_chains, tgt_parents):
    """{target chain: 'ONE_TO_ONE'} for every chain of more than one bone with as many bones on both sides; the
    rest keep INTERPOLATED. Interpolated samples the source at each target bone's normalised chain distance, so where
    proportions differ (Grux's knee sits at 2/3 of its leg, CMU's at 1/2) a bone takes a blend of two source bones'
    rotations: measured 5-7 deg at Grux's knees. With equal bone counts, bone k takes source bone k exactly."""
    src = {c[0]: c for c in src_chains}
    out = {}
    for name, start, end in tgt_chains:
        if name not in src:
            continue
        n_t = len(chain_bones(start, end, tgt_parents))
        n_s = len(chain_bones(src[name][1], src[name][2], src_parents))
        if n_t == n_s > 1:
            out[name] = 'ONE_TO_ONE'
    return out


def _unit(q):
    n = math.sqrt(sum(c * c for c in q))
    if not n or not math.isfinite(n):
        raise ValueError('a rotation offset with no direction: %r' % (q,))
    return [c / n for c in q]


def retarget_pose_spec(retargeter, name, side, offsets, root_offset=(0.0, 0.0, 0.0)):
    """A retarget pose: `offsets` {bone: quaternion [w, x, y, z]} (identity offsets are left out: the engine stores
    none for an untouched bone), `root_offset` [x, y, z] cm, of which the engine keeps only z."""
    if side not in SIDES:
        raise ValueError('side %r is not one of %s' % (side, SIDES))
    kept = {}
    for bone, q in sorted(offsets.items()):
        q = _unit(q)
        if q[0] < 0:
            q = [-c for c in q]
        if 2 * math.degrees(math.acos(min(1.0, q[0]))) > TOL_DEG:
            kept[bone] = q
    return {'retargeter': retargeter, 'name': name, 'side': side, 'offsets': kept,
            'root_offset': [0.0, 0.0, float(root_offset[2])]}


def _angle_deg(a, b):
    """The angle between two rotations given as quaternions (sign-free)."""
    _unit(a), _unit(b)          # a rotation with no direction raises
    return acclaim.quat_between_deg(a, b)


def retarget_pose_mismatch(spec, described):
    """[difference] between a retarget pose spec and its read-back:
        {'retargeter', 'side', 'poses': [names], 'current': name, 'offsets': {bone: [w, x, y, z]}, 'root_offset': [x, y, z]}
    A bone offset read back but not declared counts (anything not declared must be identity), and so does one
    declared but missing."""
    out = []
    if core.package(described.get('retargeter')) != spec['retargeter']:
        out.append('retargeter %s, wanted %s' % (described.get('retargeter'), spec['retargeter']))
    if described.get('side') != spec['side']:
        out.append('side %s, wanted %s' % (described.get('side'), spec['side']))
    if spec['name'] not in (described.get('poses') or []):
        out.append('no retarget pose %s on the %s side (have %s)' % (spec['name'], spec['side'], described.get('poses')))
    if described.get('current') != spec['name']:
        out.append('current %s retarget pose is %s, wanted %s' % (spec['side'], described.get('current'), spec['name']))
    got = described.get('offsets')
    if not isinstance(got, dict):
        out.append('no rotation offsets read back')
        got = {}
    for bone in sorted(set(spec['offsets']) | set(got)):
        want = spec['offsets'].get(bone, [1.0, 0.0, 0.0, 0.0])
        have = got.get(bone, [1.0, 0.0, 0.0, 0.0])
        try:
            d = _angle_deg(want, have)
        except (ValueError, TypeError):
            out.append('%s: offset %r is not a rotation' % (bone, have))
            continue
        if not d <= TOL_DEG:
            out.append('%s: offset differs by %.6f deg (wanted %s, read %s)' % (bone, d, want, have))
    root = described.get('root_offset')
    if not (isinstance(root, (list, tuple)) and len(root) == 3
            and all(isinstance(c, (int, float)) and math.isfinite(c) for c in root)):
        out.append('root offset %r is not a vector' % (root,))
    elif max(abs(a - b) for a, b in zip(root, spec['root_offset'])) > TOL_CM:
        out.append('root offset %s, wanted %s' % (list(root), spec['root_offset']))
    return out


# --- the motion check (host) ---------------------------------------------------------------------------------------

END_EFFECTORS = ('hand_l', 'hand_r', 'foot_l', 'foot_r')
POSTURE = ('spine_first', 'spine_last', 'neck', 'head')   # rotation since the retarget pose, like the end effectors
TRAVEL_MIN_CM = 10.0    # below this the source has not travelled far enough for a direction to mean anything


def _dir(frame, roles, a, b):
    pa, pb = frame[_role(roles, a)][0], frame[_role(roles, b)][0]
    d = [pb[k] - pa[k] for k in range(3)]
    n = math.sqrt(sum(c * c for c in d))
    return [c / n for c in d] if n > 1e-9 else None


def _vec_angle(u, v):
    return math.degrees(math.acos(max(-1.0, min(1.0, sum([a * b for a, b in zip(u, v)])))))


def _rot_angle(r):
    return acclaim.rot_angle_deg(r)


def _scaled_arm_deltas(s, source_pose, roles, alpha, hemi, distal=None):
    # alpha: one amount, or {'l': a, 'r': a} (each arm scaled by its own); distal {side: e}: that arm's forearm and
    # hand steps at alpha x e, as arm_swing's distal share writes them (round 5)
    """{arm role: the source's rotation since its retarget pose with its arm swing scaled by alpha} (#65), down each
    arm's role chain from the chest (spine_last): delta(alpha) = delta_parent(alpha) * slerp(identity,
    delta_parent(1)^-1 * delta(1), alpha). A target arm written as carry * slerp(identity, inverse(carry) * baked,
    alpha) on a bake whose arm deltas equal the source's has exactly these deltas when its chain is the role chain
    (clavicle -> upperarm -> lowerarm -> hand, each the next's parent; Grux and Aurora). A source bone between two
    roles (the CMU wrist) folds into the role step, as the target's one lowerarm -> hand step does, so the source side
    is exact; a TARGET bone between two roles would be scaled on its own by the write, and match only to second
    order in its rotation. hemi {role: quaternion}: each role step's sign on the previous frame's, updated here (the
    frames in order), so a step through a half turn scales as the write's sign-continuous delta does."""
    def full(role):
        b = _role(roles, role)
        return acclaim.mat_mul(_m(s[b][1]), acclaim.transpose(_m(source_pose[b][1])))
    chest = full('spine_last')
    out = {}
    for side in 'lr':
        prev1 = preva = chest
        for k in ARM_CHAIN:
            role = '%s_%s' % (k, side)
            if not _has(roles, role):
                continue
            d1 = full(role)
            step = hemi[role] = _near(acclaim.quat_from_matrix(acclaim.mat_mul(acclaim.transpose(prev1), d1)),
                                      hemi.get(role))
            a = arm_alphas(alpha)[side] * ((distal or {}).get(side, 1.0) if k in ('lowerarm', 'hand') else 1.0)
            da = acclaim.mat_mul(preva, acclaim.matrix_from_quat(_pow_q(step, a, short=False)))
            out[role] = da
            prev1, preva = d1, da
    return out


def _arm_role_side(role):
    """'l' / 'r' for the push-out's arm roles (upper arm, forearm, hand), else None."""
    for k in ('upperarm_', 'lowerarm_', 'hand_'):
        if role.startswith(k) and role[len(k):] in ('l', 'r'):
            return role[len(k):]
    return None


def _arm_chain_side(role):
    """'l' / 'r' for an arm chain role (clavicle, upper arm, forearm, hand), else None."""
    for k in ARM_CHAIN:
        if role in (k + '_l', k + '_r'):
            return role[-1]
    return None


def _rules_out(t, f, role, roles, turns, rt, parents=None):
    """rt (role's component rotation on target frame t, frame key f) with the arm stage's joint rule turns taken back
    out (ArmSwing.joint_turns: {bone: {frame: C}}, local' = C local in the bone's parent's frame): every turned joint
    at or above the role on its arm, the most distal first, each as R_parent C^-1 R_parent^-1 on the left. parents
    (the target's {bone: parent}): R_parent is the bone's own parent, the frame the writer put C in (second review of
    3b89fec: a helper between clavicle and upper arm put the shoulder's correction 7.45 deg off); None: the arm
    chain's role before it (the same bone on a plain arm)."""
    side = _arm_chain_side(role)
    if not turns or side is None:
        return rt
    chain = [r + '_' + side for r in ARM_CHAIN]
    out = rt
    for j in reversed(chain[1:chain.index(role) + 1]):
        b = _role(roles, j) if _has(roles, j) else None
        c = (turns.get(b) or {}).get(str(f)) if b else None
        if c is None:
            continue
        pb = parents.get(b) if parents else _role(roles, ARM_CHAIN[ARM_CHAIN.index(j[:-2]) - 1] + '_' + side)
        p = _m(t[pb][1])
        back = acclaim.mat_mul(acclaim.mat_mul(p, acclaim.transpose(acclaim.matrix_from_quat(c))), acclaim.transpose(p))
        out = acclaim.mat_mul(back, _m(out))
    return out


def _travel_point(frame, roles):
    """The point whose horizontal travel the motion check follows: the hips (the thighs' midpoint) where the roles
    name both thighs, else the pelvis bone. The retargeter places the hips at k x the source's (pelvis_motion_settings:
    the pelvis bone carries k x the source's pelvis-to-hips offset less its own, turning with the pelvis), so the two
    bodies' pelvis bones, which sit differently over their hips, part by that turning offset wherever the body turns:
    round 19 plant3, 93_03, the pelvis bones' travel 8.69 deg (Aurora, frame 353) and 7.08 (Grux, 219) off the
    source's while the hips' was 0.001 deg off on both."""
    if roles.get('thigh_l') and roles.get('thigh_r'):
        a, b = frame[roles['thigh_l']][0], frame[roles['thigh_r']][0]
        return [(a[k] + b[k]) / 2.0 for k in range(2)]
    return [frame[roles['pelvis']][0][k] for k in range(2)]


def motion_check(source, target, source_pose, target_pose, src_roles, tgt_roles, band_deg, reported=(), delta_roles=(),
                 arm_alpha=1.0, corrected=None, attitude=None, reshaped=None, distal=None, turns=None, parents=None):
    """Did the bake carry the source's motion? Per frame, in the common facing (the source is the yawed import):
        segments      each segment's direction on the target against the source's, in degrees (both start from the
                      same direction in their retarget poses, so a static bake, a disabled chain or a wrong pose
                      shows here);
        end_effectors each hand's and foot's rotation since its retarget pose, target against source, in degrees
                      (roll, which segment directions cannot see);
        travel        the hips' (_travel_point) horizontal displacement since the first frame, target direction against source,
                      wherever the source has moved TRAVEL_MIN_CM (segments and rotations cancel any whole-body
                      translation, so a body travelling sideways or not at all would pass them).
    arm_alpha below 1 (#65, an armed body's reduced swing; one amount or {'l': a, 'r': a}, per arm, each a number or
    an envelope {frame: a}): each arm's end-effector rows compare against the source's arm rotation scaled by that
    arm's amount on that frame (_scaled_arm_deltas), so a swing reduced on purpose passes and a swing of any other
    amount fails. corrected {side: frames} (#65 round 4, the push-out): on those frames that arm's rows (upper arm,
    forearm, hand) are off the source by the recorded correction, by design: they are reported (each row's
    corrected_max_deg), not banded, as the pivot reports a floor-fixed foot; every other frame is banded.
    attitude {side: {'chest': bone, 'q': P}} (arm_swing's carry attitude turns): that arm's whole chain was turned by
    P in its chest's frame on purpose, a constant the source has no part in: its rows are measured with P taken
    back out (component R -> chest P^-1 chest^-1 R), so the source's motion is still banded under it. reshaped
    {side: frames} (damp_whip): on those frames that arm's rows from the clavicle to the hand (measured with the
    attitude taken out, as everywhere) are off the source by the damping, by design: reported like the push-out's.
    distal {side: e} (arm_swing's distal share, round 5): that arm's forearm and hand are judged against the source's
    steps at alpha x e, the target the write intends, and the row says so ('distal_share').
    turns {bone: {frame: C}} (ArmSwing.joint_turns, round 8: the elbow hinge, the twist share, the carry aim): the
    arm's rows are measured with each turn taken back out (_rules_out), as the attitude is, so the source's motion is
    still banded under them. parents: the target's {bone: parent}, so each turn comes out in the parent the writer
    put it in (_rules_out).
    Not seen here, and left to the evaluation (#44): how far the body travels, its height, foot slide and ground
    contact; twist about a segment's own axis; how spine and neck curvature is spread between their ends.
    source / target: {frame: {bone: (pos, rot 3x3)}} component space; source_pose / target_pose: the same for each
    side's retarget pose. A frame missing on either side, or a bone missing in a frame, fails; it is never skipped."""
    seg_rows, eff_rows, travel_rows, bad, hemi, fix_rows = {}, {}, {}, [], {}, {}
    fixed = {s: {str(f) for f in v} for s, v in (corrected or {}).items()}
    shaped = {s: {str(f) for f in v} for s, v in (reshaped or {}).items()}
    al = arm_alphas(arm_alpha)
    reduced = any(_below_one(v) for v in al.values())
    frames = sorted(set(source) | set(target), key=int)
    first = frames[0] if frames else None
    for f in frames:
        s, t = source.get(f), target.get(f)
        if s is None or t is None:
            bad.append('frame %s read on one side only' % f)
            continue
        try:
            ds = [a - b for a, b in zip(_travel_point(s, src_roles), _travel_point(source[first], src_roles))]
            dt = [a - b for a, b in zip(_travel_point(t, tgt_roles), _travel_point(target[first], tgt_roles))]
        except (KeyError, TypeError) as exc:
            bad.append('frame %s: pelvis not read (%s)' % (f, exc))
            continue
        ns, nt = math.hypot(*ds), math.hypot(*dt)
        if ns >= TRAVEL_MIN_CM:
            v = 180.0 if nt < 1e-6 else _vec_angle([c / ns for c in ds] + [0.0], [c / nt for c in dt] + [0.0])
            if 'pelvis' not in travel_rows or v > travel_rows['pelvis'][0]:
                travel_rows['pelvis'] = (v, f)
        for a, b in SEGMENTS:
            if not (_has(src_roles, a) and _has(src_roles, b) and _has(tgt_roles, a) and _has(tgt_roles, b)):
                continue
            try:
                ds, dt = _dir(s, src_roles, a, b), _dir(t, tgt_roles, a, b)
            except KeyError as exc:
                bad.append('frame %s: bone %s not read' % (f, exc))
                continue
            if ds is None or dt is None:
                bad.append('frame %s: segment %s -> %s has no length' % (f, a, b))
                continue
            key = '%s->%s' % (a, b)
            v = _vec_angle(ds, dt)
            if key not in seg_rows or v > seg_rows[key][0]:
                seg_rows[key] = (v, f)
        scaled = {}
        if reduced:                 # every frame, so each role step's hemisphere follows the take frame by frame
            try:
                scaled = _scaled_arm_deltas(s, source_pose, src_roles, {x: alpha_at(al[x], f) for x in 'lr'}, hemi,
                                            distal)
            except KeyError as exc:
                bad.append('frame %s: bone %s not read' % (f, exc))
                continue
        for e in END_EFFECTORS + POSTURE + tuple(delta_roles):
            if not (_has(src_roles, e) and _has(tgt_roles, e)):
                continue
            sb, tb = _role(src_roles, e), _role(tgt_roles, e)
            try:
                rs, rs0 = s[sb][1], source_pose[sb][1]
                rt, rt0 = t[tb][1], target_pose[tb][1]
            except KeyError as exc:
                bad.append('frame %s: bone %s not read' % (f, exc))
                continue
            delta_s = scaled[e] if e in scaled else acclaim.mat_mul(rs, acclaim.transpose(rs0))
            try:
                rt = _rules_out(t, f, e, tgt_roles, turns, rt, parents)
            except KeyError as exc:
                bad.append('frame %s: bone %s not read' % (f, exc))
                continue
            att = (attitude or {}).get(_arm_chain_side(e))
            if att and att.get('q'):
                try:
                    cr = _m(t[att['chest']][1])
                except KeyError as exc:
                    bad.append('frame %s: bone %s not read' % (f, exc))
                    continue
                back = acclaim.mat_mul(acclaim.mat_mul(cr, acclaim.transpose(acclaim.matrix_from_quat(att['q']))),
                                       acclaim.transpose(cr))
                rt = acclaim.mat_mul(back, _m(rt))
            delta_t = acclaim.mat_mul(rt, acclaim.transpose(rt0))
            v = _rot_angle(acclaim.mat_mul(delta_t, acclaim.transpose(delta_s)))
            side = _arm_role_side(e)
            chain_side = _arm_chain_side(e)
            if (side and str(f) in fixed.get(side, ())) or (chain_side and str(f) in shaped.get(chain_side, ())):
                if e not in fix_rows or v > fix_rows[e][0]:
                    fix_rows[e] = (v, f)
                continue
            if e not in eff_rows or v > eff_rows[e][0]:
                eff_rows[e] = (v, f)
    # `reported` segments are shown, not banded: the ones leg IK moves off the source's direction by design
    part = lambda rows: {k: dict({'max_deg': round(v, 4), 'frame': f, 'passed': v <= band_deg or k in reported},
                                 **({'reported': True} if k in reported else {}))
                         for k, (v, f) in sorted(rows.items())}
    out = {'band_deg': band_deg, 'frames': len(frames), 'arm_alpha': arm_alpha, 'distal_share': distal or {}, 'segments': part(seg_rows),
           'end_effectors': part(eff_rows), 'travel': part(travel_rows), 'problems': bad}
    for e, (v, f) in sorted(fix_rows.items()):       # the push-out's frames: reported, not banded
        # a row every frame of which was corrected has no banded frame: 0 there, the correction reported
        out['end_effectors'].setdefault(e, {'max_deg': 0.0, 'frame': None, 'passed': True}).update(
            corrected_max_deg=round(v, 4), corrected_frame=f)
    out['passed'] = (not bad and bool(seg_rows) and bool(eff_rows)
                     and all(r['passed'] for g in ('segments', 'end_effectors', 'travel') for r in out[g].values()))
    return out


def _lateral_median(frames, roles):
    fl, fr, tl, tr = roles['foot_l'], roles['foot_r'], roles['thigh_l'], roles['thigh_r']
    d = []
    for f in frames.values():
        ax = [f[tl][0][k] - f[tr][0][k] for k in range(2)]
        n = math.hypot(*ax)
        d.append(abs(sum((f[fl][0][k] - f[fr][0][k]) * ax[k] / n for k in range(2))))
    d.sort()
    return d[len(d) // 2]


PLANTED_SHARE = 0.25     # the share of a take's frames, lowest source ankle first, that stand for its planted foot


def ik_goal_rotation(source_rot, source_rest, target_rest):
    """The rotation Run IK Rig gives a foot goal on one frame: the source foot's turn from its retarget pose applied to
    the target foot's retarget pose, all component-space 3x3 (RunIKRigOp.cpp ~139-153, Goal = delta x
    InitialTargetEnd): R_s R_s0^-1 R_t0."""
    m = lambda r: [list(x) for x in r]  # noqa: E731
    return acclaim.mat_mul(acclaim.mat_mul(m(source_rot), acclaim.transpose(m(source_rest))), m(target_rest))


def _planted_goal_rotations(source, src_roles, source_pose, target_pose, tgt_roles, foot):
    """[(goal rotation, source hips' left-right axis)] over the source foot's planted frames (the PLANTED_SHARE of
    frames with the lowest source ankle): the goal rotation Run IK Rig gives that frame, the source foot's turn from
    its retarget pose applied to the target foot's retarget pose (RunIKRigOp.cpp ~139-153, Goal = delta x
    InitialTargetEnd). [] when the frames or poses carry no rotations."""
    sf, tf = src_roles[foot], tgt_roles[foot]
    r0s, r0t = source_pose[sf][1], target_pose[tf][1]
    if r0s is None or r0t is None:
        return []
    keys = sorted((k for k, fr in source.items() if sf in fr and fr[sf][1] is not None), key=lambda k: source[k][sf][0][2])
    keys = keys[:max(1, int(round(len(keys) * PLANTED_SHARE)))] if keys else []
    out = []
    for k in keys:
        fr = source[k]
        g = ik_goal_rotation(fr[sf][1], r0s, r0t)
        ax = [fr[src_roles['thigh_l']][0][i] - fr[src_roles['thigh_r']][0][i] for i in range(2)]
        n = math.hypot(*ax)
        out.append((g, [ax[0] / n, ax[1] / n, 0.0] if n > 1e-9 else None))
    return out


def stance_offsets(source, src_roles, source_pose, target_pose, tgt_roles, scale):
    """Per leg chain, the Offset Goals local translation that sets the feet as far apart for this body's hips as the
    source's are for its own: wanted lateral spacing = body hips x (source feet / source hips); the goals already
    sit at scale x the source spacing, so each foot moves half the difference outward along the hips' left-right
    axis. The op turns the offset by the goal's rotation that frame (OffsetGoalsOp.cpp ~70), so it is expressed in
    the goal's frame on the foot's planted frames (_planted_goal_rotations: the mean over them of the outward
    offset, along that frame's source hips' axis, brought into the goal's frame), not in the retarget pose's foot
    frame: the source's planted foot is turned from its retarget pose, and an offset laid sideways in the retarget
    pose's frame tipped into the floor or out of it on every planted frame (round 19, 07_01 raw bake: Grux's 3.0 cm
    sideways offset put his ankles 0.65 / 1.17 cm low, Aurora's 2.1 cm put hers 0.84 / 0.94 cm high; on 93_03
    Grux's 5.6 cm, 2.0-2.2 cm low). Without the source's rotations it falls back to the retarget pose's frame."""
    hips = lambda pose, r: [pose[r['thigh_l']][0][k] - pose[r['thigh_r']][0][k] for k in range(3)]
    hs = math.hypot(*hips(source_pose, src_roles)[:2])
    ht_v = hips(target_pose, tgt_roles)
    ht = math.hypot(*ht_v[:2])
    feet_s = _lateral_median(source, src_roles)
    want = ht * feet_s / hs
    half = (want - scale * feet_s) / 2.0
    lat = [ht_v[0] / ht, ht_v[1] / ht, 0.0]                 # right hip to left hip: the left foot's outward side
    out, planted = {}, {}
    for chain, sign, foot in (('LeftLeg', 1.0, 'foot_l'), ('RightLeg', -1.0, 'foot_r')):
        rots = _planted_goal_rotations(source, src_roles, source_pose, target_pose, tgt_roles, foot)
        if not rots:
            r = target_pose[tgt_roles[foot]][1]
            out[chain] = acclaim.mat_vec(acclaim.transpose([list(x) for x in r]), [sign * half * c for c in lat])
            planted[chain] = None
            continue
        acc = [0.0, 0.0, 0.0]
        for g, ax in rots:
            w = [sign * half * c for c in (ax or lat)]
            u = acclaim.mat_vec(acclaim.transpose(g), w)
            acc = [acc[i] + u[i] for i in range(3)]
        n = math.sqrt(sum(c * c for c in acc))
        u = [c * abs(half) / n for c in acc] if n > 1e-12 else [0.0, 0.0, 0.0]
        out[chain] = u
        up = [acclaim.mat_vec(g, u)[2] for g, _ in rots]
        planted[chain] = {'frames': len(rots), 'vertical_cm_max': max(abs(z) for z in up)}
    return out, {'source_ratio': feet_s / hs, 'want_feet_cm': want, 'scaled_feet_cm': scale * feet_s,
                 'planted': planted}


def stance(source, src_roles, source_pose, target, tgt_roles, target_pose):
    """Feet spacing against hip width, body against source (#66): the median over the take of the ankles' lateral
    distance (along the hips' own left-right axis that frame, so stride length does not count), divided by the
    distance between the hips (thighs) in the retarget pose. A body whose ratio is well below the source's walks
    with its feet too close for its hips."""
    def ratio(frames, roles, pose):
        hips = math.hypot(*[pose[roles['thigh_l']][0][k] - pose[roles['thigh_r']][0][k] for k in range(2)])
        d = _lateral_median(frames, roles)
        return d / hips, d, hips
    rs, ds, hs = ratio(source, src_roles, source_pose)
    rt, dt, ht = ratio(target, tgt_roles, target_pose)
    return {'source_ratio': round(rs, 4), 'body_ratio': round(rt, 4), 'body_over_source': round(rt / rs, 4),
            'source_feet_cm': round(ds, 2), 'source_hips_cm': round(hs, 2), 'body_feet_cm': round(dt, 2),
            'body_hips_cm': round(ht, 2)}


# --- the leg scale (round 19) -------------------------------------------------------------------------------------
# The retargeter scaled the pelvis's travel and the leg goals' x, y by r, target over source pelvis height in the two
# retarget poses. A pelvis height is the leg plus the ankle's height off the floor, and the bodies' ankles stand far
# higher than the source's (07_01: Grux 25-27 cm, Aurora 17-19, the CMU source 5-6 at the median), so r (Grux 1.30,
# Aurora 1.23) overstates their legs (hip to ankle 1.13x the source's): at the source's own extension a goal scaled by
# r asked Grux's leg for 1.14 of its length and Aurora's for 1.08. Both swing knees ran straight into most plants
# ("legs still have a jutter just before the heel plant", round 19), the foot's path then the straight leg's arc.
# The stride and the travel belong to the leg: the goals' x, y and the pelvis's travel scale by k, target over
# source leg length (thigh -> calf -> foot) in the retarget poses, and the hips ride at the target's ankle height
# plus k x the source hips' height above its own ankle. r stays what it measures, the bodies' size.
PELVIS_MOTION_TOL = 1e-4


def _leg_length(pose, roles, side):
    th, ca, ft = (pose[roles[r + '_' + side]][0] for r in ('thigh', 'calf', 'foot'))
    return math.dist(th, ca) + math.dist(ca, ft)


def leg_scale(source_pose, src_roles, target_pose, tgt_roles):
    """The two scales of a body against the source, from the two retarget poses ({bone: (pos, rot)}, each standing on
    its ground: the source's lifted by its root offset, the target's grounded): 'k' (leg length, thigh -> calf ->
    foot, both legs' mean), 'r' (pelvis height), the legs and each pose's ankle height ('ankle_target_cm',
    'ankle_source_cm', both feet's mean) and pelvis xy ('pelvis_target_xy')."""
    lt = sum(_leg_length(target_pose, tgt_roles, s) for s in 'lr') / 2.0
    ls = sum(_leg_length(source_pose, src_roles, s) for s in 'lr') / 2.0
    at = sum(target_pose[tgt_roles['foot_' + s]][0][2] for s in 'lr') / 2.0
    as_ = sum(source_pose[src_roles['foot_' + s]][0][2] for s in 'lr') / 2.0
    pt, ps = target_pose[tgt_roles['pelvis']][0], source_pose[src_roles['pelvis']][0]
    # the pelvis bone's height over the hip joints (the thighs' mean): the legs hang from the hips, not the pelvis
    ht = pt[2] - sum(target_pose[tgt_roles['thigh_' + s]][0][2] for s in 'lr') / 2.0
    hs = ps[2] - sum(source_pose[src_roles['thigh_' + s]][0][2] for s in 'lr') / 2.0
    k = lt / ls
    # where the hips sit off the pelvis bone, each pose's (the thighs' midpoint less the pelvis): the target's hips
    # must sit at k x the source's, so the pelvis carries k x the source's offset less its own (hips_offset_cm),
    # turning with the pelvis (in the target pelvis's retarget-pose frame: hips_offset_local_cm)
    mid = lambda pose, r: [sum(pose[r['thigh_' + s]][0][i] for s in 'lr') / 2.0 for i in range(3)]
    ot = [a - b for a, b in zip(mid(target_pose, tgt_roles), pt)]
    os_ = [a - b for a, b in zip(mid(source_pose, src_roles), ps)]
    v = [k * os_[i] - ot[i] for i in range(3)]
    rt = target_pose[tgt_roles['pelvis']][1]
    local = acclaim.mat_vec(acclaim.transpose([list(x) for x in rt]), v) if rt is not None else None
    return {'k': k, 'r': pt[2] / ps[2], 'leg_target_cm': lt, 'leg_source_cm': ls, 'ankle_target_cm': at,
            'ankle_source_cm': as_, 'pelvis_target_xy': [pt[0], pt[1]], 'pelvis_over_hips_target_cm': ht,
            'pelvis_over_hips_source_cm': hs, 'hips_offset_cm': v, 'hips_offset_local_cm': local}


def pelvis_motion_settings(scale):
    """The Pelvis Motion op's settings that scale the pelvis by the leg (leg_scale's dict). UE 5.9 (PelvisMotionOp.cpp
    ~323-385, settings at their defaults otherwise) puts the target pelvis at x, y = T0 + scale_horizontal (r S - T0) +
    g, z = scale_vertical r S.z + g.z (S the source pelvis, T0 the target retarget pose's, g translation_offset_global):
    scale_horizontal = scale_vertical = k / r gives x, y = k S + (1 - k / r) T0 + g, so g.xy = (k / r - 1) T0 puts it at
    k S; and z = k S.z + g.z. The legs hang from the hips: the target's hips (its pelvis less its pelvis-over-hips
    offset Pt) go at the target ankle's height plus k x the source hips' height above the source ankle (pelvis less
    Ps). affect_ik_vertical 1: the leg goals' height follows that pelvis (Run IK places the goal at the moved thigh
    plus the chains' span ratio x the source's thigh -> ankle drop, RunIKRigOp.cpp ~67-136; at 0 it would subtract
    the pelvis's own move and leave the goal at the old height).
    The hips, not the pelvis bone, at k x the source's (round 19): the pelvis bones sit differently over each body's
    hips, so k S for the pelvis bone left the target's hips off k x the source's by the difference of the two
    pelvis-to-hips offsets, turning with the pelvis (07_01 raw bake: Aurora's hips 6.0 cm and Grux's 4.5 cm behind
    along the travel while the foot goals sat at k x the source's: the late-swing leg asked for more than its length
    and locked straight). translation_offset_local, which the op turns by the pelvis's rotation that frame
    (PelvisMotionOp.cpp ~379), carries k x the source's offset less the target's in the target pelvis's
    retarget-pose frame (leg_scale's hips_offset_local_cm), so the hips land at k x the source hips in x, y and z
    whatever the pelvis's turn; its height at the retarget pose is the Pt - k Ps above, so g.z = At - k As."""
    q = scale['k'] / scale['r']
    t0 = scale['pelvis_target_xy']
    gz = scale['ankle_target_cm'] - scale['k'] * scale['ankle_source_cm']
    local = scale.get('hips_offset_local_cm')
    out = {'scale_horizontal': q, 'scale_vertical': q, 'affect_ik_vertical': 1.0}
    if local is None:       # no pelvis rotation known: the hips' height alone, as a fixed offset
        out['translation_offset_global'] = [(q - 1.0) * t0[0], (q - 1.0) * t0[1], gz
                                            + scale['pelvis_over_hips_target_cm']
                                            - scale['k'] * scale['pelvis_over_hips_source_cm']]
        return out
    out['translation_offset_global'] = [(q - 1.0) * t0[0], (q - 1.0) * t0[1], gz]
    out['translation_offset_local'] = list(local)
    return out


def pelvis_motion_mismatch(want, got):
    """Problems between the settings asked (pelvis_motion_settings) and the op's readback (editor_pelvis_motion):
    a property missing, or off by more than PELVIS_MOTION_TOL."""
    if not isinstance(got, dict) or got.get('error'):
        return ['pelvis motion settings not read back: %s' % (got or {}).get('error', got)]
    out = []
    for k, v in want.items():
        if k not in (got.get('settings') or {}):
            out.append('pelvis motion %s not read back' % k)
            continue
        g = got['settings'][k]
        a, b = (v if isinstance(v, list) else [v]), (g if isinstance(g, list) else [g])
        if len(a) != len(b) or not all(math.isfinite(float(y)) and abs(float(x) - float(y)) <= PELVIS_MOTION_TOL
                                       for x, y in zip(a, b)):
            out.append('pelvis motion %s reads %s, asked %s' % (k, g, v))
    return out


def pose_globals(ref_local, parents, order, offsets=None, root_offset_z=0.0, pelvis=None):
    """{bone: (pos, rot 3x3)} of a retarget pose, as IKRetargetProcessor.cpp:40-82 resolves it: the reference pose,
    the root offset added to the pelvis's component Z, each bone's local rotation ref_local * delta."""
    g = {}
    for b in order:
        t, r = ref_local[b]
        r = [list(x) for x in r]
        if offsets and b in offsets:
            r = acclaim.mat_mul(r, acclaim.matrix_from_quat(offsets[b]))
        p = parents[b]
        if p is None:
            pos = list(t)
        else:
            pos = [g[p][0][k] + v for k, v in enumerate(acclaim.mat_vec(g[p][1], t))]
            r = acclaim.mat_mul(g[p][1], r)
        if b == pelvis:
            pos[2] += root_offset_z
        g[b] = (pos, r)
    return g


# --- editor side -------------------------------------------------------------------------------------------------

def _side(unreal, side):
    return getattr(unreal.RetargetSourceOrTarget, side.upper())


def _qlist(q):
    return [q.w, q.x, q.y, q.z]


def _ctl(unreal, path):
    rtg = unreal.load_asset(path)
    if rtg is None:
        raise RuntimeError('retargeter %s does not load' % path)
    return unreal.IKRetargeterController.get_controller(rtg)


def editor_ref_pose(unreal, mesh_path):
    """A skeletal mesh's own reference pose, the one the IK retargeter starts from (IKRetargetProcessor.cpp:43:
    SkeletalMesh->GetRefSkeleton().GetRefBonePose(), not the shared USkeleton's, which may keep another mesh's
    transforms): per bone in the mesh's order its parent, local translation, rotation and scale, and component
    position and rotation composed down the mesh's own hierarchy. 'skeleton_delta' is how far the USkeleton's
    reference pose sits from it (largest local translation cm, rotation deg), for the session log."""
    mesh = unreal.load_asset(mesh_path)
    if mesh is None:
        return {'error': 'mesh %s does not load' % mesh_path}
    comp = unreal.new_object(unreal.SkeletalMeshComponent)
    comp.set_skinned_asset_and_update(mesh, True)
    n = comp.get_num_bones()
    if n <= 0:
        return {'error': 'mesh %s has no bones on a component' % mesh_path}
    bones, world = [], {}
    for i in range(n):
        name = str(comp.get_bone_name(i))
        parent = str(comp.get_parent_bone(name))
        parent = None if parent in ('None', '') else parent
        lo = comp.get_ref_pose_transform(i)
        wo = lo if parent is None else unreal.MathLibrary.compose_transforms(lo, world[parent])
        world[name] = wo
        bones.append({'name': name, 'parent': parent,
                      'local_t': [lo.translation.x, lo.translation.y, lo.translation.z], 'local_q': _qlist(lo.rotation),
                      'local_s': [lo.scale3d.x, lo.scale3d.y, lo.scale3d.z],
                      't': [wo.translation.x, wo.translation.y, wo.translation.z], 'q': _qlist(wo.rotation)})
    ape, space = unreal.AnimPoseExtensions, unreal.AnimPoseSpaces
    ref = ape.get_reference_pose(mesh.get_editor_property('skeleton'))
    have = {str(b) for b in ape.get_bone_names(ref)}
    dt = dr = 0.0
    for b in bones:
        if b['name'] not in have:
            continue
        sk = ape.get_ref_bone_pose(ref, b['name'], space.LOCAL)
        dt = max(dt, math.dist(b['local_t'], [sk.translation.x, sk.translation.y, sk.translation.z]))
        q = b['local_q']
        dot = abs(q[0] * sk.rotation.w + q[1] * sk.rotation.x + q[2] * sk.rotation.y + q[3] * sk.rotation.z)
        dr = max(dr, math.degrees(2.0 * math.acos(min(1.0, dot))))
    return {'mesh': mesh.get_path_name(), 'bones': bones,
            'skeleton_delta': {'t_cm': round(dt, 4), 'r_deg': round(dr, 4),
                               'missing': sorted({b['name'] for b in bones} - have)}}


def editor_pose_build(unreal, spec):
    """Create the spec's pose on its side, make it current (the offset setters write the CURRENT pose), set every
    offset and the root offset. Saves nothing: the host saves only once a separate describe matches."""
    ctl = _ctl(unreal, spec['retargeter'])
    side = _side(unreal, spec['side'])
    have = {str(k) for k in ctl.get_retarget_poses(side).keys()}
    if spec['name'] in have:
        return {'error': 'retarget pose %s already exists on the %s side' % (spec['name'], spec['side'])}
    made = str(ctl.create_retarget_pose(spec['name'], side))
    if made != spec['name']:
        return {'error': 'create_retarget_pose made %s, not %s' % (made, spec['name'])}
    if not ctl.set_current_retarget_pose(spec['name'], side):
        return {'error': 'set_current_retarget_pose(%s) refused' % spec['name']}
    for bone, (w, x, y, z) in spec['offsets'].items():
        ctl.set_rotation_offset_for_retarget_pose_bone(bone, unreal.Quat(x=x, y=y, z=z, w=w), side)
    r = spec['root_offset']
    ctl.set_root_offset_in_retarget_pose(unreal.Vector(r[0], r[1], r[2]), side)
    return {'built': spec['name'], 'side': spec['side']}


def editor_pose_describe(unreal, retargeter, side_name, pose):
    """The pose read back through the named getters, plus what decides which pose a bake uses: the current pose
    name, every pose name, the op stack's types and the preview meshes."""
    ctl = _ctl(unreal, retargeter)
    side = _side(unreal, side_name)
    names = sorted(str(k) for k in ctl.get_retarget_poses(side).keys())
    offsets = {}
    if pose in names:
        offsets = {str(b): _qlist(q) for b, q in ctl.get_retarget_pose_bone_rotation_offsets(pose, side).items()}
    root = ctl.get_retarget_pose_root_offset(pose, side) if pose in names else None
    ops = [str(ctl.get_op_type_by_name(ctl.get_op_name(i))) for i in range(ctl.get_num_retarget_ops())]
    mesh = ctl.get_preview_mesh(side)
    return {'retargeter': unreal.load_asset(retargeter).get_path_name(), 'side': side_name, 'poses': names,
            'current': str(ctl.get_current_retarget_pose_name(side)), 'offsets': offsets,
            'root_offset': [root.x, root.y, root.z] if root is not None else None, 'op_types': ops,
            'preview_mesh': mesh.get_path_name() if mesh else None}


def editor_set_preview(unreal, retargeter, side_name, mesh_path):
    ctl = _ctl(unreal, retargeter)
    ctl.set_preview_mesh(_side(unreal, side_name), unreal.load_asset(mesh_path))
    mesh = ctl.get_preview_mesh(_side(unreal, side_name))
    return {'preview_mesh': mesh.get_path_name() if mesh else None}


ROOT_MOTION = {'root_motion_source': 'GENERATE_FROM_TARGET_PELVIS', 'root_height_source': 'SNAP_TO_GROUND'}


def editor_root_motion(unreal, retargeter, settings=None):
    """The Root Motion op's motion and height source, set when `settings` is given, then read back. The CMU root is
    the hips, so the default (copy the source root, copy its height) puts the target's root bone at hip height
    (measured on 07_01: 88.9 cm); generating it from the target pelvis, snapped to the ground, keeps it under the
    pelvis on the floor (RootMotionGeneratorOp.h:40-60)."""
    ctl = _ctl(unreal, retargeter)
    ops = [i for i in range(ctl.get_num_retarget_ops())
           if str(ctl.get_op_type_by_name(ctl.get_op_name(i))) == '/Script/IKRig.IKRetargetRootMotionOp']
    if len(ops) != 1:
        return {'error': 'the retargeter has %d Root Motion ops' % len(ops)}
    oc = ctl.get_op_controller(ops[0])
    if settings:
        s = oc.get_settings()
        s.set_editor_property('root_motion_source', getattr(unreal.RootMotionSource, settings['root_motion_source']))
        s.set_editor_property('root_height_source',
                              getattr(unreal.RootMotionHeightSource, settings['root_height_source']))
        oc.set_settings(s)
    s = oc.get_settings()
    return {k: str(getattr(s.get_editor_property(k), 'name', s.get_editor_property(k)))
            for k in ('root_motion_source', 'root_height_source')}


PELVIS_OP = '/Script/IKRig.IKRetargetPelvisMotionOp'


def editor_pelvis_motion(unreal, retargeter, settings=None):
    """The Pelvis Motion op's leg scale settings (pelvis_motion_settings), set when given, then read back from a fresh
    get_settings() through the op controller: {'settings': {name: value}} for every name asked (all of
    pelvis_motion_settings' when none is). A name the op does not have, or one set_editor_property refuses, is an
    'error' naming it: the run fails loudly on the first bake instead of baking with the defaults."""
    names = sorted(settings or ('scale_horizontal', 'scale_vertical', 'translation_offset_global',
                                'translation_offset_local', 'affect_ik_vertical'))
    ctl = _ctl(unreal, retargeter)
    i = _op_index(ctl, PELVIS_OP)
    if i is None:
        return {'error': 'the retargeter has no single Pelvis Motion op'}
    oc = ctl.get_op_controller(i)
    if settings:
        s = oc.get_settings()
        for k, v in settings.items():
            try:
                s.set_editor_property(k, unreal.Vector(*v) if isinstance(v, list) else float(v))
            except Exception as exc:                          # noqa: BLE001 - said: the bake must not go on
                return {'error': 'Pelvis Motion settings refuse %s = %s: %s' % (k, v, exc)}
        oc.set_settings(s)
    s = oc.get_settings()
    out = {}
    for k in names:
        try:
            v = s.get_editor_property(k)
        except Exception as exc:                              # noqa: BLE001
            return {'error': 'Pelvis Motion settings have no %s: %s' % (k, exc)}
        out[k] = [v.x, v.y, v.z] if hasattr(v, 'x') else float(v)
    return {'settings': out}


def _op_index(ctl, op_type):
    found = [i for i in range(ctl.get_num_retarget_ops())
             if str(ctl.get_op_type_by_name(ctl.get_op_name(i))) == op_type]
    return found[0] if len(found) == 1 else None


def editor_ik(unreal, retargeter, legs=None, blend=None, ik_enabled=None, scale=None, offsets=None):
    """The foot planting on the retargeter: when `legs` is given, each leg chain's Run IK Rig settings get
    enable_ik = ik_enabled and a Blend to Source op (a child of Run IK Rig) blends those legs with `blend`; then all
    of it is read back: the IK op's chain settings, the blend op's parent and chain settings."""
    ctl = _ctl(unreal, retargeter)
    run = _op_index(ctl, RUN_IK_OP)
    if run is None:
        return {'error': 'the retargeter has no single Run IK Rig op'}
    if legs:
        oc = ctl.get_op_controller(run)
        s = oc.get_settings()
        chains = list(s.get_editor_property('chains'))
        for c in chains:
            if str(c.get_editor_property('target_chain_name')) in legs:
                c.set_editor_property('enable_ik', bool(ik_enabled))
        s.set_editor_property('chains', chains)
        oc.set_settings(s)
        if _op_index(ctl, BLEND_OP) is None:
            ctl.add_retarget_op(BLEND_OP)
        b = _op_index(ctl, BLEND_OP)
        bc = ctl.get_op_controller(b)
        bs = bc.get_settings()
        rows = []
        for leg in legs:
            row = unreal.IKRetargetBlendToSourceChainSettings()
            row.set_editor_property('target_chain_name', leg)
            for k, v in blend.items():
                row.set_editor_property(k, unreal.Vector(*v) if isinstance(v, list) else v)
            rows.append(row)
        bs.set_editor_property('chains', rows)
        bc.set_settings(bs)
        if _op_index(ctl, SCALE_OP) is None:
            ctl.add_retarget_op(SCALE_OP)
        sc = ctl.get_op_controller(_op_index(ctl, SCALE_OP))
        ss = sc.get_settings()
        srows = []
        for leg in legs:
            row = unreal.IKRetargetScaleGoalsChainSettings()
            row.set_editor_property('target_chain_name', leg)
            row.set_editor_property('scale_horizontal', float(scale))
            srows.append(row)
        ss.set_editor_property('chains', srows)
        sc.set_settings(ss)
        if _op_index(ctl, OFFSET_OP) is None:
            ctl.add_retarget_op(OFFSET_OP)
        oc2 = ctl.get_op_controller(_op_index(ctl, OFFSET_OP))
        os_ = oc2.get_settings()
        orows = []
        for leg in legs:
            row = unreal.IKRetargetOffsetGoalsChainSettings()
            row.set_editor_property('target_chain_name', leg)
            row.set_editor_property('local_translation_offset', unreal.Vector(*offsets[leg]))
            orows.append(row)
        os_.set_editor_property('chains', orows)
        oc2.set_settings(os_)
    run = _op_index(ctl, RUN_IK_OP)
    out = {'run_ik': {}, 'blend': None}
    for c in ctl.get_op_controller(run).get_settings().get_editor_property('chains'):
        out['run_ik'][str(c.get_editor_property('target_chain_name'))] = bool(c.get_editor_property('enable_ik'))
    b = _op_index(ctl, BLEND_OP)
    if b is not None:
        rows = {}
        for c in ctl.get_op_controller(b).get_settings().get_editor_property('chains'):
            r = {}
            for k in BLEND:
                v = c.get_editor_property(k)
                r[k] = [v.x, v.y, v.z] if hasattr(v, 'x') else float(v)
            rows[str(c.get_editor_property('target_chain_name'))] = r
        out['blend'] = {'parent': str(ctl.get_parent_op_by_name(ctl.get_op_name(b))),
                        'run_ik_name': str(ctl.get_op_name(run)), 'chains': rows,
                        'enabled': bool(ctl.get_retarget_op_enabled(b)), 'index': b}
    s = _op_index(ctl, SCALE_OP)
    out['scale'] = None if s is None else {
        'parent': str(ctl.get_parent_op_by_name(ctl.get_op_name(s))), 'enabled': bool(ctl.get_retarget_op_enabled(s)),
        'index': s, 'chains': {str(c.get_editor_property('target_chain_name')): {
            k: float(c.get_editor_property(k)) for k in ('scale_horizontal', 'scale_vertical', 'scale_along_chain')}
            for c in ctl.get_op_controller(s).get_settings().get_editor_property('chains')}}
    o = _op_index(ctl, OFFSET_OP)
    out['offset'] = None if o is None else {
        'parent': str(ctl.get_parent_op_by_name(ctl.get_op_name(o))), 'enabled': bool(ctl.get_retarget_op_enabled(o)),
        'index': o, 'chains': {str(c.get_editor_property('target_chain_name')): [
            c.get_editor_property('local_translation_offset').x, c.get_editor_property('local_translation_offset').y,
            c.get_editor_property('local_translation_offset').z]
            for c in ctl.get_op_controller(o).get_settings().get_editor_property('chains')}}
    return out


ARM_ROLES = (('clavicle_l', 'hand_l'), ('clavicle_r', 'hand_r'))
ARM_DELTA = ('clavicle_l', 'upperarm_l', 'lowerarm_l', 'hand_l', 'clavicle_r', 'upperarm_r', 'lowerarm_r', 'hand_r')


def arm_bones(roles, parents):
    """Clavicle to hand, both sides, on this skeleton (the CMU wrist included: it sits between radius and hand)."""
    return [b for a, h in ARM_ROLES if roles.get(a) and roles.get(h) for b in chain_bones(roles[a], roles[h], parents)]


def distal_bones(roles, parents):
    """Each arm's bones below its forearm (role lowerarm_<side>), clavicle-to-hand order: the CMU wrist and hand."""
    out = []
    for a, h in ARM_ROLES:
        s = a[-1]
        if not (roles.get(a) and roles.get(h) and roles.get('lowerarm_' + s)) or roles[h] not in parents:
            continue                     # no such arm on this skeleton
        chain = chain_bones(roles[a], roles[h], parents)
        if roles['lowerarm_' + s] in chain:
            out += chain[chain.index(roles['lowerarm_' + s]) + 1:]
    return out


def _local_rot(frame, bone, parents):
    p = parents[bone]
    r = [list(x) for x in frame[bone][1]]
    return r if p is None else acclaim.mat_mul(acclaim.transpose([list(x) for x in frame[p][1]]), r)


def neutral_frame(frames, bones, parents, stride=4):
    """The take's own neutral arm pose (#65): the medoid frame, the one actual frame whose chest-relative arm
    rotations are closest to all the others (summed angle), so a reach or a swing extreme is never chosen and no
    pose the performer never held is assembled (a per-bone average can). frames: {frame: {bone: (pos, rot)}}."""
    keys = sorted(frames, key=int)
    loc = {k: [_local_rot(frames[k], b, parents) for b in bones] for k in keys}
    pool = keys[::stride]
    best = None
    for k in keys:
        cost = sum(_rot_angle(acclaim.mat_mul(a, acclaim.transpose(b))) for g in pool for a, b in zip(loc[k], loc[g]))
        if best is None or cost < best[0]:
            best = (cost, k)
    return best[1]


def arm_pose_offsets(ref_local, local_rots):
    """Bone-local retarget-pose offsets that put each bone at `local_rots` {bone: R}: inverse(ref_local) * wanted,
    as IKRetargetProcessor.cpp:77 applies them (ref_local * delta)."""
    return {b: acclaim._normalise(acclaim.quat_from_matrix(acclaim.mat_mul(
        acclaim.transpose([list(x) for x in ref_local[b][1]]), r))) for b, r in local_rots.items()}


def _hand_frame_pos(frame, hand, bone):
    hp, hr = frame[hand]
    return acclaim.mat_vec(acclaim.transpose([list(x) for x in hr]), [frame[bone][0][k] - hp[k] for k in range(3)])


def grip_check(frames, parents, roles, carried, tol_cm):
    """Does each held weapon move with a hand (#65)? Per weapon* bone among `carried`, its position in each hand's
    frame over the take, drift = farthest from the first frame's; the weapon's grip hand is the one it drifts least
    from (a weapon parented to the root, not the hand, drifts with the arm's whole swing and fails).
    frames: {frame: {bone: (pos, rot)}} component space, sampled with both hands and every weapon bone."""
    hands = [roles[h] for h in ('hand_l', 'hand_r') if roles.get(h)]
    keys = sorted(frames, key=int)
    rows, problems = {}, []
    for w in sorted(b for b in carried if b.lower().startswith('weapon') and b in frames[keys[0]]):
        drift = {}
        for h in hands:
            p0 = _hand_frame_pos(frames[keys[0]], h, w)
            drift[h] = max(math.dist(_hand_frame_pos(frames[k], h, w), p0) for k in keys)
        hand = min(drift, key=drift.get)
        rows[w] = {'hand': hand, 'drift_cm': round(drift[hand], 4), 'parent': parents.get(w),
                   'passed': drift[hand] <= tol_cm}
    if not rows:
        problems.append('no weapon bone sampled')
    return {'tol_cm': tol_cm, 'weapons': rows, 'problems': problems,
            'passed': not problems and all(r['passed'] for r in rows.values())}


def clearance_bones(profile):
    """The bones the strap clearance needs (#70): every dynamics chain's bones, its tails' leaf bones and the bone
    carrying every collider it should respect."""
    col = profile.get('colliders') or {}
    shapes = {s['name']: s for s in col.get('shapes', [])}
    out = {b for c in profile.get('chains', []) for b in c['bones']}
    for spec in (col.get('chains') or {}).values():
        out |= {t['bone'] for t in spec.get('tails', [])}
        out |= {shapes[n]['owner'] for n in spec.get('collides_with', []) if n in shapes}
    return sorted(out)


def strap_clearance(frames, profile, times):
    """Each dynamics chain against the colliders it should respect, on a baked clip with no dynamics (#70): the
    dynamics gate's own measure (dyn_analyze.collider_clearance: bone centres and tail ends against the profile's
    capsules placed by their owners' transforms, minus the particle radius; < 0 is inside). On a bake the straps
    hang rigidly from their parents, so this says whether the LEGS reach into where the straps rest, before any
    simulation moves them. frames: {frame: {bone: (pos, rot)}} component space; times: seconds, by frame index."""
    import dyn_analyze
    keys = sorted(frames, key=int)
    chain = {b for c in profile.get('chains', []) for b in c['bones']}
    p, f = [], []
    for k in keys:
        tm = {}
        for b, (pos, rot) in frames[k].items():
            w, x, y, z = acclaim._normalise(acclaim.quat_from_matrix([list(r) for r in rot]))
            tm[b] = list(pos) + [x, y, z, w]
        p.append({'tm': tm, 'chain': {b: list(frames[k][b][0]) for b in chain if b in frames[k]}})
        f.append({'t': times[int(k)]})
    return dyn_analyze.collider_clearance(p, f, profile)


CARRY_ROOT_ROLES = ('clavicle_l', 'clavicle_r')
CARRY_PREFIXES = ('weapon', 'ik_hand')    # weapon bones and the hand IK targets, wherever they hang


def carry_bones(parents, roles):
    """The bones an armed hero's own carry drives (#65): what hangs below the hands (fingers, anything held) and
    every bone named weapon* or ik_hand* with its descendants, but NOT the arms themselves (clavicle to hand): those
    take the source's retargeted motion around the carry pose (round 2: overwriting them made the arms stiff).
    Virtual bones (named 'VB ...') are the engine's to compute and are left out."""
    arms = set(arm_bones(roles, parents))
    return [b for b in _carry_tree(parents, roles) if b not in arms]


def _carry_tree(parents, roles):
    children = {}
    for b, p in parents.items():
        children.setdefault(p, []).append(b)
    roots = [roles[r] for r in CARRY_ROOT_ROLES if roles.get(r)]
    roots += [b for b in parents if b.lower().startswith(CARRY_PREFIXES)]
    out, todo = set(), list(roots)
    while todo:
        b = todo.pop()
        if b in out or b.startswith('VB '):
            continue
        out.add(b)
        todo += children.get(b, [])
    return sorted(out)


# --- the source's arm reversals (#65, round 3: "the right-hand weapon twitches") -----------------------------------
# Measured on the four round-2 bakes (07_01 and 93_03 on Aurora and Grux): the weapon is rigid on its hand (its
# rotation relative to the hand varies by 0 deg over every take), and the hand's twitch is the SOURCE's: CMU 07_01's
# rhand local track turns 16.1 deg in one frame (242 -> 243) and 14.7 deg back two frames later (244 -> 245), and
# again at 59-62, 109, 31, 48 (lhand at 30-39, 179, 220). The FK retarget carries it to the target hand (the bake's
# hand_r spikes on the same frames, scaled by the arm's alpha), the weapon's 1-2 m lever makes it visible. A real
# limb turns back only through rest (its angular velocity passes near zero, so both steps around the turn are short);
# a reversal at speed, out and straight back between consecutive frames, is the marker data's.
# So, before the retarget, each source arm bone's local track has every interior frame whose step in and step out
# reverse (their rotation vectors at more than 90 deg) with both steps faster than REVERSAL_DPS moved to the
# midpoint of its neighbours (slerp 0.5), pass after pass until no such frame is left. A monotone motion is never
# touched, however fast (the Charleston's arm flicks), and neither is a turn through rest.
# REVERSAL_DPS: a turn at that speed both ways needs 2 x 120 deg/s in one 1/120 s frame, 2.9e4 deg/s^2; the slowest
# reversal the walk's hand twitch makes at its spikes is 886 deg/s (both steps over 7 deg), the round-trip turns that
# are rest-to-rest stay below it by construction.
REVERSAL_DPS = 120.0
REVERSAL_PASSES = 200


def _qmul(a, b):
    """Hamilton product, [w, x, y, z]."""
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return [aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw]


def _qconj(q):
    return [q[0], -q[1], -q[2], -q[3]]


def _rotvec_deg(q):
    """q [w, x, y, z] as axis * angle (degrees), the short way."""
    w, x, y, z = q if q[0] >= 0 else [-c for c in q]
    s = math.sqrt(x * x + y * y + z * z)
    if s < 1e-15:
        return [0.0, 0.0, 0.0]
    a = math.degrees(2.0 * math.atan2(s, w)) / s
    return [x * a, y * a, z * a]


def _steps(track):
    """The rotation from each key to the next, as rotation vectors (degrees) in the parent's frame: q[k+1] q[k]^-1."""
    return [_rotvec_deg(_qmul(b, _qconj(a))) for a, b in zip(track, track[1:])]


def reversals(track, dt, tol_dps=REVERSAL_DPS):
    """[(frame, slower step deg/s, turn deg)]: the interior frames of a [w, x, y, z] track whose step in and step out
    turn back (more than 90 deg between them) with both faster than tol_dps."""
    out = []
    st = _steps(track)
    for k in range(1, len(track) - 1):
        a, b = st[k - 1], st[k]
        na, nb = math.sqrt(sum(c * c for c in a)), math.sqrt(sum(c * c for c in b))
        dot = sum(x * y for x, y in zip(a, b))
        slow = min(na, nb) / dt
        if dot < 0.0 and slow > tol_dps:
            out.append((k, slow, math.degrees(math.acos(max(-1.0, min(1.0, dot / (na * nb)))))))
    return out


def despike_track(track, dt, tol_dps=REVERSAL_DPS, passes=REVERSAL_PASSES):
    """(track, {frame: moved deg}, passes used, reversals left): the track ([w, x, y, z] keys at dt) with every
    reversal at speed (reversals) moved to the midpoint of its neighbours, pass after pass (each pass in frame
    order, on the keys as they now are) until none is left or `passes` is spent. The ends are never moved."""
    t = acclaim._sign_continuous(track)
    raw = [list(q) for q in t]
    used = 0
    for used in range(1, passes + 1):
        bad = reversals(t, dt, tol_dps)
        if not bad:
            used -= 1
            break
        for k, _, _ in bad:
            t[k] = acclaim._slerp(t[k - 1], t[k + 1], 0.5)
    moved = {}
    for k, (a, b) in enumerate(zip(raw, t)):
        d = math.sqrt(sum(c * c for c in _rotvec_deg(_qmul(b, _qconj(a)))))
        if d > 1e-9:
            moved[k] = d
    return t, moved, used, reversals(t, dt, tol_dps)


# --- the source's arm step-and-holds (#77: "the left-hand weapon twitches") ---------------------------------------
# Measured on CMU 07_01's lhand local track after the reversal fix: the hand jumps 9.9 deg in one frame (30 -> 31)
# from steps of 0.4 and 0.8 deg on either side, holds, crosses to the other side of its path (33 -> 36, 10 + 9.5 +
# 3.9 deg), holds again (0.4 deg steps), and jumps 14.2 deg back in one frame (38 -> 39) onto its path: key 39 is 2.0
# deg from key 30, less than the 0.4-0.9 deg steps around the span cover in 9 frames. The reversal fix sees no
# reversal at speed in it (each jump is followed by a hold, not a step back) and leaves it in; the lradius and lwrist
# tracks move smoothly through it (steps under 4.3 deg), so it is the hand's markers', not the arm's motion.
# A real limb cannot start and stop in one frame: its step at speed has neighbours of comparable size (a fast swing
# ramps up and down, a hand coming to rest is preceded by its fast steps). So, after the reversal fix, each source arm
# bone's local track has every span between an isolated jump out and an isolated jump that brings it back replaced
# by a cubic bridge (Hermite in the rotation's log about the span's first key, the outside steps as end velocities);
# every key outside such a span is left as it is.
#   a jump: a step faster than REVERSAL_DPS (the reversal fix's own speed floor: slower steps stay within the marker
#     noise both fixes leave alone) and at least HOLD_ISOLATION times both its neighbouring steps;
#   it comes back: within HOLD_MAX_S of the jump out, a jump after which the hand is back on its path to within
#     HOLD_RETURN of the smaller of the two jumps (a jump that never comes back is a lasting offset: which side of it
#     is right is unknown, so it is left and recorded as a lone jump).
# HOLD_ISOLATION: a velocity that rises and falls by two thirds of itself within one frame each way is an impulse, not
#   a limb's swing; the fault's jumps are 11.7x and 15.1x their neighbours. Alone it is not enough: the noisier hand
#   and wrist tracks of both takes have lone steps past it that go nowhere (07_01 rhand 49 at 22.6x), so only a pair
#   that brings the hand back is repaired. At 2x, steps of 1.4-3.8 deg on the noisier tracks would pair (07_01 rwrist
#   26 -> 62 comes back to 0.02 of its jumps), so 2x is too loose for the pair test below.
# HOLD_RETURN: the exit undoes at least half of the excursion, so the two jumps are one excursion and not two motions.
#   "Back" is measured against the path: key c against key a carried c - a frames on by the mean of the outside
#   steps (_return_gap), so a hold during fast motion is found too. Measured over every arm bone of 07_01 and 93_03:
#   the fault returns to 0.11 of its smaller jump, the next pair of jumps (any distance apart up to 1 s) to 0.65
#   (07_01 lhand 176 -> 179), so nothing else is bridged.
# HOLD_MAX_S: how far apart two jumps may still be one excursion (the bridge's longest span): a quarter second, over 3x
#   the fault's 9 frames; it keeps unrelated jumps seconds apart from pairing when a hand happens to pass its old
#   pose again, and a hold that long is a gap no cubic should invent.
HOLD_ISOLATION = 3.0
HOLD_RETURN = 0.5
HOLD_MAX_S = 0.25


def _norm(v):
    return math.sqrt(sum([c * c for c in v]))       # a list, not a generator: the same items, summed alike, faster


def _q_from_rotvec_deg(v):
    """The inverse of _rotvec_deg: [w, x, y, z] for axis * angle (degrees)."""
    a = _norm(v)
    if a < 1e-15:
        return [1.0, 0.0, 0.0, 0.0]
    h = math.radians(a) / 2.0
    s = math.sin(h) / a
    return [math.cos(h), v[0] * s, v[1] * s, v[2] * s]


def jumps(track, dt, tol_dps=REVERSAL_DPS):
    """[step k]: the isolated jumps of a [w, x, y, z] track, each the step k -> k+1, faster than tol_dps and at least
    HOLD_ISOLATION times both the step before and the step after it."""
    sp = [_norm(s) for s in _steps(track)]
    return [k for k in range(1, len(sp) - 1)
            if sp[k] > tol_dps * dt and sp[k] >= HOLD_ISOLATION * max(sp[k - 1], sp[k + 1])]


def _end_velocities(t, a, c):
    """The steps into key a and out of key c (degrees per frame, rotation vectors), the chord's where t ends."""
    n = c - a
    chord = [e / n for e in _rotvec_deg(_qmul(t[c], _qconj(t[a])))]
    v0 = _rotvec_deg(_qmul(t[a], _qconj(t[a - 1]))) if a > 0 else chord
    v1 = _rotvec_deg(_qmul(t[c + 1], _qconj(t[c]))) if c + 1 < len(t) else chord
    return v0, v1


def _return_gap(t, a, c):
    """Degrees between key c and where the motion outside the span a .. c carries key a in c - a frames (the mean of
    the step into a and the step out of c, held): how far off its path the hand comes back."""
    v0, v1 = _end_velocities(t, a, c)
    end = _rotvec_deg(_qmul(t[c], _qconj(t[a])))
    return _norm([e - (c - a) * (x + y) / 2.0 for e, x, y in zip(end, v0, v1)])


def holds(track, dt, tol_dps=REVERSAL_DPS):
    """([(a, c)], [lone jumps]): the step-and-hold spans of a [w, x, y, z] track, each from the key before a jump out
    (a) to the key after the jump that brings the hand back (c), its detached keys a+1 .. c-1; and the jumps that
    are no span's ends."""
    t = acclaim._sign_continuous(track)
    js = jumps(t, dt, tol_dps)
    sp = [_norm(s) for s in _steps(t)]
    most = int(round(HOLD_MAX_S / dt))
    spans, used = [], set()
    i = 0
    while i < len(js):
        a = js[i]
        for j in range(i + 1, len(js)):
            b = js[j]
            if b - a > most:
                break
            if _return_gap(t, a, b + 1) < HOLD_RETURN * min(sp[a], sp[b]):
                spans.append((a, b + 1))
                used.update(js[i:j + 1])
                i = j
                break
        i += 1
    return spans, [k for k in js if k not in used]


def _bridge(t, a, c):
    """The keys a+1 .. c-1 of track t on a cubic Hermite from t[a] to t[c] in the log of the rotation about t[a],
    with the steps into a and out of c as its end velocities (the chord's where the track ends)."""
    n = c - a
    end = _rotvec_deg(_qmul(t[c], _qconj(t[a])))
    v0, v1 = _end_velocities(t, a, c)
    out, prev = [], t[a]
    for i in range(1, n):
        u = i / float(n)
        h10, h01, h11 = u ** 3 - 2 * u * u + u, -2 * u ** 3 + 3 * u * u, u ** 3 - u * u
        p = [h10 * n * x + h01 * e + h11 * n * y for x, e, y in zip(v0, end, v1)]
        q = _qmul(_q_from_rotvec_deg(p), t[a])
        prev = q if sum(x * y for x, y in zip(q, prev)) >= 0 else [-x for x in q]
        out.append(prev)
    return out


def unhold_track(track, dt, tol_dps=REVERSAL_DPS):
    """(track, spans, lone jumps): the track ([w, x, y, z] keys at dt) with the detached keys of every step-and-hold
    span (holds) bridged (_bridge); every other key is returned as it came."""
    t = acclaim._sign_continuous(track)
    spans, lone = holds(t, dt, tol_dps)
    out = [list(q) for q in t]
    for a, c in spans:
        out[a + 1:c] = _bridge(t, a, c)
    return out, spans, lone


def source_despike(frames, parents, bones, dt, tol_dps=REVERSAL_DPS):
    """The source arms' fix as rotation keys to write (set_rotations): {bone: {frame: [w, x, y, z]}} for the frames
    it moves, and the record {bone: {'frames', 'max_deg', 'worst_frame', 'passes', 'left', 'holds', 'holds_left',
    'lone_jumps'}}: first the reversals at speed (despike_track), then the step-and-holds (unhold_track) of the
    reversal-fixed track. frames: {frame: {bone: (pos, rot)}} component space with every bone and its parent; each
    bone's LOCAL track is fixed on its own (a parent's fix moves its children with it, as the keys do)."""
    keys = sorted(frames, key=int)
    plan, rec = {}, {}
    for b in bones:
        track = acclaim._sign_continuous([acclaim.quat_from_matrix(_local_rot(frames[k], b, parents)) for k in keys])
        fixed, _, used, _ = despike_track(track, dt, tol_dps)
        fixed, spans, lone = unhold_track(fixed, dt, tol_dps)
        moved = {}
        for k, (a, q) in enumerate(zip(track, fixed)):
            d = _norm(_rotvec_deg(_qmul(q, _qconj(a))))
            if d > 1e-9:
                moved[k] = d
        worst = max(moved.items(), key=lambda kv: kv[1]) if moved else (None, 0.0)
        rec[b] = {'frames': len(moved), 'max_deg': round(worst[1], 4),
                  'worst_frame': None if worst[0] is None else int(keys[worst[0]]), 'passes': used,
                  'left': [(int(keys[k]), round(s, 1)) for k, s, _ in reversals(fixed, dt, tol_dps)],
                  'holds': [(int(keys[a]), int(keys[c])) for a, c in spans],
                  'holds_left': [(int(keys[a]), int(keys[c])) for a, c in holds(fixed, dt, tol_dps)[0]],
                  'lone_jumps': [int(keys[k]) for k in lone]}
        if moved:
            plan[b] = {int(keys[k]): fixed[k] for k in sorted(moved)}
    return plan, rec


# --- the source arms' broadband marker noise (round 4: "the right arm weapon is still jittering") ------------------
# After the two fixes above the CMU arm tracks still carry noise on every frame: above 6 Hz the bake's hand turns
# relative to its chest exactly as the source hand does times the arm swing amount (the retarget and the root add
# nothing), and the weapon's lever arm turns that degree and a half into centimetres at its tip, which the review's
# 30 fps sampling of the 120 fps bake folds into frame-to-frame jitter. The noise of the arm's joints partly cancels
# along the chain (filtering the upper arm alone raises the tip's), so the whole arm, clavicle to hand, is filtered
# together, at one cutoff per arm: a zero-phase low-pass (a Butterworth of SMOOTH_ORDER run forward and back, the
# cutoff corrected so the two passes are -3 dB at it; no lag) over each bone's sign-continuous local quaternion keys,
# each key renormalised. The cutoff is the arm's own, by residual analysis (Winter, Biomechanics and Motor Control of
# Human Movement, 4th ed., 3.4.4.3): the residual of the filter against its cutoff falls on a line where only noise
# is left; that line's intercept is the noise's rms, and the cutoff is where the residual comes down to it.
# The ends are padded by an odd reflection about the end key (value and slope continue through the edge, so a swing
# under way at the clip's edge neither rings nor drifts), the filter starting from its steady state on that key.
# SMOOTH_HZ: the clamp on the cutoff. Its floor is where walking's own motion ends (Winter: gait marker motion is
#   under 6 Hz), so the filter never reaches into a locomotion's swing and its harmonics whatever a noisy take's
#   residual says (at the floor a 3 Hz harmonic keeps 99.8%); a faster motion raises the residual, and with it the
#   cutoff, by itself (the Charleston's 2-6 Hz: 10.5-11 Hz). Its ceiling is below the review's 15 Hz Nyquist (30 fps),
#   so what the filter passes freely is never folded into frame jitter; above it is taken as noise, where the
#   residual's line is fitted (winter_cutoff). Measured: the walk 8.1-8.4 Hz, the Charleston 10.5-11.0 Hz.
# SMOOTH_MIN_DEG: a key the filter moves less than this is left as it is: 0.01 deg turns the tip of a 141 cm axe by
#   0.025 cm, a sixteenth of a pixel at the review framing, so writing it changes nothing anyone sees, and a clean
#   take is not rewritten (filtering each quaternion component leaves ~0.002 deg at a clean clip's ends: w is at its
#   turning point where the rotation crosses its reference).
SMOOTH_HZ = (6.0, 12.0)
SMOOTH_MIN_DEG = 0.01
WINTER_STEP_HZ = 0.5
# SMOOTH_ORDER: the Butterworth's order per pass. Winter's own is 2; at 4 the two passes are 1/(1 + (f/fc')^8): flat
#   where the motion is (a 6 Hz swing at a 10.6 Hz cutoff keeps 99.6% of itself, 96% at order 2) and deep where the
#   review folds the rest into frame jitter (at 15 Hz, a walk's 8.4 Hz cutoff passes 2% of the noise, 17% at order
#   2). Its price is ringing on a jump in position (7% each side, 3.6% at order 2), which the two fixes above remove
#   first; a hand stopping dead overshoots by 0.15% of its travel.
SMOOTH_ORDER = 4
_TWO_PASS = (math.sqrt(2.0) - 1.0) ** (1.0 / (2 * SMOOTH_ORDER))   # two passes, -3 dB at fc (Winter's correction)


def _biquads(fc, fs):
    """The SMOOTH_ORDER Butterworth low-pass as 2nd-order sections by the bilinear transform, prewarped and
    corrected for the two passes: [((b0, b1, b2), (a1, a2))]."""
    k = math.tan(math.pi * fc / fs) / _TWO_PASS
    out = []
    for i in range(SMOOTH_ORDER // 2):
        d = 2.0 * math.cos(math.pi * (2 * i + 1) / (2 * SMOOTH_ORDER))        # 1/Q of the section's pole pair
        n = 1.0 / (1.0 + d * k + k * k)
        b0 = k * k * n
        out.append(((b0, 2.0 * b0, b0), (2.0 * (k * k - 1.0) * n, (1.0 - d * k + k * k) * n)))
    return out


def _biquad_pass(x, b, a):
    """One pass (direct form II transposed), started from the steady state on x[0]."""
    (b0, b1, b2), (a1, a2) = b, a
    z2 = (b2 - a2) * x[0]
    z1 = (b1 - a1) * x[0] + z2
    out = []
    for v in x:
        y = b0 * v + z1
        z1 = b1 * v - a1 * y + z2
        z2 = b2 * v - a2 * y
        out.append(y)
    return out


def lowpass(x, fc, fs):
    """x (a list of numbers sampled at fs) low-passed at fc, zero-phase: odd-reflection padding at both ends (about
    the end sample, a few of the filter's settling times long; a series shorter than that is reflected whole and
    carried on along its far end's last step, so a short ramp stays a ramp), then the corrected Butterworth forward
    and back. fc must be below fs / 2."""
    n = len(x)
    if n < 3:
        return list(x)
    if not 0.0 < fc < fs / 2.0:
        raise ValueError('lowpass: cutoff %g Hz is not below the Nyquist of %g Hz' % (fc, fs / 2.0))
    pad = int(math.ceil(3.0 * fs / fc))

    def far(s, i):                   # s[i], continued past its end along its last step
        return s[i] if i < n else s[-1] + (i - n + 1) * (s[-1] - s[-2])
    rev = x[::-1]
    y = ([2.0 * x[0] - far(x, i) for i in range(pad, 0, -1)] + list(x)
         + [2.0 * x[-1] - far(rev, i) for i in range(1, pad + 1)])
    sections = _biquads(fc, fs)
    for _ in range(2):
        for b, a in sections:
            y = _biquad_pass(y, b, a)
        y = y[::-1]
    return y[pad:pad + n]


def residual(series, fc, fs):
    """The rms of every series (lists of numbers at fs) against its low-pass at fc, pooled."""
    sq, n = 0.0, 0
    for x in series:
        sq += sum((u - v) ** 2 for u, v in zip(x, lowpass(x, fc, fs)))
        n += len(x)
    return math.sqrt(sq / n) if n else 0.0


def winter_cutoff(series, fs, fit_hz=None):
    """(cutoff Hz, noise rms, {fc: residual}): Winter's residual analysis over the pooled series (lists at fs). The
    residual is taken every WINTER_STEP_HZ from that step to fs/4; a line fitted to it over fit_hz (default from the
    SMOOTH_HZ ceiling to fs/4, where only noise is left) gives the noise rms at its intercept, and the cutoff is the
    first frequency, interpolated between steps, where the residual is down to that rms (fs/4 when it never is)."""
    top = fs / 4.0
    grid = [WINTER_STEP_HZ * i for i in range(1, int(top / WINTER_STEP_HZ) + 1)]
    res = {f: residual(series, f, fs) for f in grid}
    lo, hi = fit_hz or (SMOOTH_HZ[1], top)
    fit = [f for f in grid if lo <= f <= hi]
    if len(fit) < 2:
        fit = grid[-2:]
    mf, mr_ = sum(fit) / len(fit), sum(res[f] for f in fit) / len(fit)
    var = sum((f - mf) ** 2 for f in fit)
    slope = sum((f - mf) * (res[f] - mr_) for f in fit) / var if var else 0.0
    noise = mr_ - slope * mf
    for f0, f1 in zip(grid, grid[1:]):
        r0, r1 = res[f0], res[f1]
        if r1 <= noise:
            u = 0.0 if r0 == r1 else max(0.0, min(1.0, (r0 - noise) / (r0 - r1)))
            return (f0 if r0 <= noise else f0 + u * (f1 - f0)), noise, res
    return grid[-1], noise, res


def smooth_track(track, fc, fs):
    """A [w, x, y, z] track low-passed at fc (lowpass on each component of the sign-continuous keys), renormalised."""
    t = acclaim._sign_continuous(track)
    comps = [lowpass([q[i] for q in t], fc, fs) for i in range(4)]
    return [acclaim._normalise([c[k] for c in comps]) for k in range(len(t))]


def _chains_of(bones, parents):
    """The bones grouped into connected chains (a bone joins its parent's group when the parent is among them),
    each in the given order: one group per arm."""
    root = {}
    for b in bones:
        p = b
        while parents.get(p) in bones:
            p = parents[p]
        root[b] = p
    out = {}
    for b in bones:
        out.setdefault(root[b], []).append(b)
    return out


# --- the hand's own cutoff (round 5: "the right hand weapon still jitters too much") -----------------------------
# The arm's one cutoff is chosen by residual analysis over the whole arm, and Winter's method reads noise as WHITE:
# its line is fitted where only noise is left (above SMOOTH_HZ's ceiling). The CMU hand segment's noise is not white:
# its markers sit centimetres apart, and on the 07_01 walk the right hand's raw rotation is flat at 0.8-1.5 deg per
# band from 4 Hz to 12 Hz and lower above (power density ~0.5 per Hz in 6-12 Hz against 0.08 above 12), while its
# real motion is below 4 Hz. The arm's 8.4 Hz then passes 1.3 deg of it, which the weapon's 100-140 cm lever turns
# into the tip's largest single high band (removing the wrist's high band alone takes 44% of Aurora's, 72% of
# Grux's right weapon's at the review's 30 fps); the bake's hand_r IS the source hand relative to its forearm.
# So the DISTAL segment (each arm's bones below its forearm, distal_bones: the CMU wrist and hand) gets its own
# cutoff, from the KNEE of its own spectrum, the frequency where it stops falling onto its plateau: the pooled
# power of its bones' quaternion components (linear trend off, Hann window, averaged in KNEE_STEP_HZ bands) on a log
# scale over KNEE_FIT_HZ is fitted by a falling line that turns flat at the knee (the knee searched every 0.25 Hz),
# against one straight line. The knee is used only where the data shows one: the two-piece fit's evidence over the
# line (BIC difference, m ln(sse_line / sse_knee) - ln m, m bands) is at least KNEE_EVIDENCE; otherwise, and when
# the knee is above the arm's cutoff, the segment keeps the arm's cutoff (recorded, with its reason). The spectrum
# is that of the segment's own rotation, the hand relative to the forearm (the product of the segment's local
# rotations: the bake's hand is driven by both CMU joints), and wrist and hand are filtered together at the one
# cutoff (their noise is shared and partly cancels in that product).
# A knee says where the spectrum turns flat, not that what lies above it is noise: so the segment is never smoothed
# harder than DISTAL_KEEP of the motion band allows, the floor being the cutoff whose amplitude response (this
# filter's, two passes) is DISTAL_KEEP at DISTAL_MOTION_HZ (keep_cutoff: 5.16 Hz at 120 fps). SMOOTH_HZ's 6 Hz floor
# is whole-body gait's; the hand's own floor follows its motion band.
# KNEE_FIT_HZ: from 1 Hz (below it the take's length leaves few bands) to SMOOTH_HZ's ceiling (the review's 15 Hz
#   Nyquist folds anything above it).
# KNEE_EVIDENCE: 6, "strong" on the BIC scale (Kass and Raftery 1995). Measured on the hand relative to the forearm:
#   see the record (arms[...]['distal']['knee']) and docs; only the 07_01 walk's right hand passes it.
# DISTAL_MOTION_HZ, DISTAL_KEEP: the hand's motion band on a walk (Winter: gait marker motion under 6 Hz; the walk's
#   hand measured below 4 Hz) and the share of its amplitude the hand's filter keeps there (95%).
KNEE_STEP_HZ = 0.5
KNEE_FIT_HZ = (1.0, 12.0)
KNEE_EVIDENCE = 6.0
DISTAL_MOTION_HZ = 4.0
DISTAL_KEEP = 0.95


def lowpass_gain(f, fc, fs):
    """The amplitude response of lowpass at fc (both passes) at frequency f: 1 / (1 + (tan(pi f / fs) / k)^(2N)),
    k the corrected section constant of _biquads."""
    k = math.tan(math.pi * fc / fs) / _TWO_PASS
    return 1.0 / (1.0 + (math.tan(math.pi * f / fs) / k) ** (2 * SMOOTH_ORDER))


def keep_cutoff(f, keep, fs):
    """The lowest cutoff whose lowpass keeps `keep` of a sinusoid's amplitude at f (the inverse of lowpass_gain)."""
    k = math.tan(math.pi * f / fs) / (1.0 / keep - 1.0) ** (1.0 / (2 * SMOOTH_ORDER))
    return fs / math.pi * math.atan(k * _TWO_PASS)


def band_power(series, fs, step=KNEE_STEP_HZ, top=KNEE_FIT_HZ[1]):
    """[(band centre Hz, mean power)]: the pooled periodogram of `series` (lists at fs, each less its least-squares
    line, Hann-windowed), averaged over each [lo, lo + step) band from `step` up to `top`; bands holding no DFT bin
    are left out."""
    n = min(len(x) for x in series)
    if n < 8:
        return []
    w = [0.5 - 0.5 * math.cos(2.0 * math.pi * k / (n - 1)) for k in range(n)]
    tm = (n - 1) / 2.0
    tv = sum((k - tm) ** 2 for k in range(n))
    det = []
    for x in series:
        x = x[:n]
        xm = sum(x) / n
        sl = sum((k - tm) * (v - xm) for k, v in enumerate(x)) / tv
        det.append([(v - xm - sl * (k - tm)) * w[k] for k, v in enumerate(x)])
    df = fs / n
    out = []
    lo = step
    while lo + step <= top + 1e-9:
        bins = [j for j in range(int(math.ceil(lo / df)), int(math.ceil((lo + step) / df))) if lo <= j * df < lo + step]
        if bins:
            p = 0.0
            for j in bins:
                c = [math.cos(2.0 * math.pi * j * k / n) for k in range(n)]
                s = [math.sin(2.0 * math.pi * j * k / n) for k in range(n)]
                for d in det:
                    re = sum(a * b for a, b in zip(d, c))
                    im = sum(a * b for a, b in zip(d, s))
                    p += re * re + im * im
            out.append((lo + step / 2.0, p / len(bins)))
        lo += step
    return out


def spectral_knee(series, fs, fit_hz=KNEE_FIT_HZ):
    """(knee Hz or None, record): the knee of the pooled spectrum of `series` (lists at fs) by the rule above. record:
    {'knee_hz', 'evidence', 'slope_dec_per_hz', 'bands'}."""
    pts = [(f, math.log10(max(p, 1e-30))) for f, p in band_power(series, fs) if fit_hz[0] <= f <= fit_hz[1]]
    m = len(pts)
    rec = {'knee_hz': None, 'evidence': None, 'slope_dec_per_hz': None, 'bands': m}
    if m < 6:
        return None, rec

    def fit(xs, ys):
        """least squares y = a + b x: (a, b, sse)"""
        mx, my = sum(xs) / len(xs), sum(ys) / len(ys)
        vx = sum((x - mx) ** 2 for x in xs)
        b = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / vx if vx else 0.0
        a = my - b * mx
        return a, b, sum((y - a - b * x) ** 2 for x, y in zip(xs, ys))
    fq, ys = [p[0] for p in pts], [p[1] for p in pts]
    sse_line = fit(fq, ys)[2]
    best = None
    k = fit_hz[0] + 1.0
    while k <= fit_hz[1] - 1.0 + 1e-9:
        xs = [min(f - k, 0.0) for f in fq]
        if any(x < 0.0 for x in xs) and any(x == 0.0 for x in xs):
            a, b, sse = fit(xs, ys)
            if b < 0.0 and (best is None or sse < best[2]):     # falling up to the knee: the slope on min(f - k, 0)
                best = (k, -b, sse)
        k += 0.25
    if best is None or sse_line <= 0.0:
        return None, rec
    ev = m * math.log(sse_line / max(best[2], 1e-30)) - math.log(m)
    rec.update(knee_hz=round(best[0], 3), evidence=round(ev, 3), slope_dec_per_hz=round(-best[1], 4))
    return (best[0] if ev >= KNEE_EVIDENCE else None), rec


def _segment_q(qs):
    """The product of local rotations [w, x, y, z] down a chain (parent first): the last bone relative to the first's
    parent."""
    out = [1.0, 0.0, 0.0, 0.0]
    for q in qs:
        out = _qmul(out, q)
    return acclaim._normalise(out)


def source_arm_smooth(frames, parents, bones, dt, plan=None, clamp_hz=SMOOTH_HZ, distal=()):
    """The source arms' noise fix (above), after source_despike: (plan, record). The bones' local tracks with
    `plan`'s keys ({bone: {frame: [w, x, y, z]}}, source_despike's) in place are low-passed, one cutoff per arm (each
    connected chain of `bones`, chosen by winter_cutoff over all its bones' quaternion components and clamped to
    clamp_hz); the bones of a chain that are in `distal` (distal_bones) are low-passed together at their own cutoff,
    from their spectrum's knee (the section above), else at the chain's. The plan returned holds every key that ends
    more than SMOOTH_MIN_DEG from the take's own (the despike's keys among them), so it replaces `plan`. frames:
    {frame: {bone: (pos, rot)}} component space. record: {'clamp_hz', 'min_deg', 'distal_keep': {'hz', 'keep'},
    'arms': {chain root: {'bones', 'cutoff_hz', 'winter_hz', 'noise_rms', 'distal': {'bones', 'cutoff_hz', 'floor_hz',
    'knee': spectral_knee's record, 'reason'} or None}}, 'bones': {bone: {'cutoff_hz', 'chain_cutoff_hz', 'frames',
    'max_deg', 'rms_deg'}}}."""
    keys = sorted(frames, key=int)
    fs = 1.0 / dt
    plan = plan or {}
    raw, fixed = {}, {}
    for b in bones:
        raw[b] = acclaim._sign_continuous([acclaim.quat_from_matrix(_local_rot(frames[k], b, parents)) for k in keys])
        by = plan.get(b) or {}
        fixed[b] = acclaim._sign_continuous([by.get(int(k), q) for k, q in zip(keys, raw[b])])
    out, rec = {}, {'clamp_hz': list(clamp_hz), 'min_deg': SMOOTH_MIN_DEG,
                    'distal_keep': {'hz': DISTAL_MOTION_HZ, 'keep': DISTAL_KEEP}, 'arms': {}, 'bones': {}}
    if clamp_hz[1] >= fs / 4.0:
        # too slow a take to tell noise from motion above the clamp (winter_cutoff fits its line from the ceiling
        # to fs/4): nothing is filtered, the despike's keys go through as they were planned
        rec['skipped'] = 'a %g fps take: the cutoff clamp reaches past fs/4' % fs
        return {b: dict(by) for b, by in plan.items()}, rec
    for top, chain in _chains_of(bones, parents).items():
        series = [[q[i] for q in fixed[b]] for b in chain for i in range(4)]
        found, noise, _ = winter_cutoff(series, fs)
        fc = max(clamp_hz[0], min(clamp_hz[1], found))
        cut = {b: fc for b in chain}
        tip = [b for b in chain if b in set(distal)]
        drec = None
        if tip:
            seg = acclaim._sign_continuous([_segment_q([fixed[b][k] for b in tip]) for k in range(len(keys))])
            knee, krec = spectral_knee([[q[i] for q in seg] for i in range(4)], fs)
            floor = keep_cutoff(DISTAL_MOTION_HZ, DISTAL_KEEP, fs)
            if knee is None:
                dfc, why = fc, 'no knee (evidence %s under %g): the arm\'s cutoff' % (krec['evidence'], KNEE_EVIDENCE)
            elif max(knee, floor) >= fc:
                dfc, why = fc, 'knee %.2f Hz (floor %.2f) at or above the arm\'s cutoff: the arm\'s' % (knee, floor)
            else:
                dfc, why = max(floor, knee), ('knee' if knee >= floor else 'knee under the floor: the floor')
            drec = {'bones': tip, 'cutoff_hz': round(dfc, 3), 'floor_hz': round(floor, 3), 'knee': krec, 'reason': why}
            cut.update({b: dfc for b in tip})
        rec['arms'][top] = {'bones': chain, 'cutoff_hz': round(fc, 3), 'winter_hz': round(found, 3),
                            'noise_rms': round(noise, 6), 'distal': drec}
        smoothed = {}
        for b in chain:
            sm = smoothed[b] = smooth_track(fixed[b], cut[b], fs)
            d = [_norm(_rotvec_deg(_qmul(q, _qconj(a)))) for a, q in zip(raw[b], sm)]
            moved = [k for k, v in enumerate(d) if v > SMOOTH_MIN_DEG]
            rec['bones'][b] = {'cutoff_hz': round(cut[b], 3), 'chain_cutoff_hz': round(fc, 3), 'frames': len(moved),
                               'max_deg': round(max(d), 4) if d else 0.0,
                               'rms_deg': round(math.sqrt(sum(v * v for v in d) / len(d)), 4) if d else 0.0}
            if moved:
                out[b] = {int(keys[k]): sm[k] for k in moved}
        if drec is not None and fs / 2.0 > DISTAL_BAND_HZ[1]:
            # the report-only row (DISTAL_BAND_HZ): the segment's rotation in the fixed band, before and after
            after = [_segment_q([smoothed[b][k] for b in tip]) for k in range(len(keys))]
            at_arm = after if cut[tip[0]] == fc else [_segment_q(qs) for qs in zip(
                *[smooth_track(fixed[b], fc, fs) for b in tip])]
            drec['band_deg'] = {'band_hz': list(DISTAL_BAND_HZ), 'gated': False,
                                'raw': round(band_deg(seg, DISTAL_BAND_HZ, fs), 4),
                                'at_arm_cutoff': round(band_deg(at_arm, DISTAL_BAND_HZ, fs), 4),
                                'after': round(band_deg(after, DISTAL_BAND_HZ, fs), 4)}
    return out, rec


# --- the planted toes (#104: "the toes are a bit twitchy when they should be planted to the ground") --------------
# Every body with a toe bone carries the source's toe 1:1 (its own one-bone FK chain, mocap_chains), and nothing above
# filters it: on the 93_03 Charleston the CMU toe bent back and forth 18 (left) and 8 (right) times over 0.5 deg per
# 30 fps frame while its ball was down, at up to ~330 deg/s, the same on every body. So, before the retarget, each
# source toe's local track (relative to its foot) is fixed while its ball is down, the foot's labelled 'ball' and
# 'both' phases (a 'heel' phase is a heel strike with the toe in the air, free to flick: left alone), and nowhere
# else: the reversals at speed out first (despike_track), then the zero-phase low-pass (smooth_track) at
# TOE_PLANT_HZ, each run on the window's own keys only (lowpass reflects them about the window's ends), so the swing
# before and after a plant does not leak into it; then eased in from each window's first key and out to its last
# (a raised cosine on the slerp from the take's key to the filtered one, over TOE_EASE_S and never fewer than
# TOE_EASE_MIN_KEYS keys), so the toe's own motion outside a plant, its lift-off included, is the take's key for key,
# nothing is delayed, and the weight leaves each edge flat: no step in the toe's speed there at any frame rate.
# TOE_PLANT_HZ: a planted toe follows the heel's rise and fall (the roll onto the ball), a turn of a few degrees to
#   ~20 over a quarter second or more, which 4 Hz passes nearly whole (DISTAL_MOTION_HZ, the hand's motion band, for
#   the same reason), while the markers' flutter above it goes. Measured on the canonical takes at the review's 30 fps
#   (reversals over 0.5 deg a frame inside the contacts, left / right): 93_03 18 / 8 -> 1 / 3, peak 326 / 337 -> 113 /
#   207 deg/s; 07_01 6 / 11 -> 1 / 1. At 3 Hz the counts were the same or one lower and the largest roll 0.6 deg
#   flatter; at 6 Hz 93_03's left foot kept 4.
# TOE_EASE_S: 50 ms, six keys at 120 fps: the shortest labelled contact (11 keys) still reaches the filtered toe.
# TOE_EASE_MIN_KEYS: at 20 fps 50 ms is one key, a weight from 0 straight to 1 (a step in speed); three keys put the
#   first weight past the edge at a quarter (the raised cosine's 1 - cos(pi / 3), halved).
TOE_PLANT_HZ = 4.0
TOE_EASE_S = 0.05
TOE_EASE_MIN_KEYS = 3
TOE_PLANT_LANDMARKS = ('ball', 'both')


def merge_windows(windows):
    """[(a, b)] key windows sorted, with windows that overlap or touch (one's last key next to the other's first:
    a contact's phases) joined into one."""
    out = []
    for a, b in sorted((int(a), int(b)) for a, b in windows):
        if out and a <= out[-1][1] + 1:
            out[-1] = (out[-1][0], max(out[-1][1], b))
        else:
            out.append((a, b))
    return out


def plant_weights(n, windows, dt, ease_s=TOE_EASE_S):
    """[w per key]: 1 inside each window [a, b] (key indices; touching windows, a contact's phases, are one:
    merge_windows), eased from 0 at a and to 0 at b over ease_s, never fewer than TOE_EASE_MIN_KEYS keys (a raised
    cosine; a window shorter than two eases peaks below 1 at its middle), 0 outside every window."""
    w = [0.0] * n
    e = max(TOE_EASE_MIN_KEYS, int(round(ease_s / dt)))
    for a, b in merge_windows(windows):
        a, b = max(0, int(a)), min(n - 1, int(b))
        for k in range(a, b + 1):
            u = min(k - a, b - k) / float(e)
            v = 1.0 if u >= 1.0 else 0.5 - 0.5 * math.cos(math.pi * u)
            w[k] = max(w[k], v)
    return w


def toe_plant(frames, parents, toes, windows, dt, fc=TOE_PLANT_HZ, ease_s=TOE_EASE_S, tol_dps=REVERSAL_DPS):
    """The planted toes' fix (above) as rotation keys to write (set_rotations): (plan {bone: {frame: [w, x, y, z]}},
    record {bone: {'windows', 'frames', 'max_deg', 'reversals' {'before', 'after'} (inside the windows, steps over
    TOE_TWITCH_DPS), 'peak_dps' {'before', 'after'}}}). frames: {frame: {bone: (pos, rot)}} component space with each
    toe and its parent; toes: {side: toe bone}; windows: {side: [(a, b)]}, key indices into the frames in order."""
    keys = sorted(frames, key=int)
    fs = 1.0 / dt
    plan, rec = {}, {}
    for s, b in sorted(toes.items()):
        wins = [(a, c) for a, c in merge_windows(windows.get(s) or []) if c > a]
        if not wins or len(keys) < 3:
            rec[b] = {'side': s, 'windows': [], 'frames': 0, 'reason': 'no contact phase on this foot'}
            continue
        raw = acclaim._sign_continuous([acclaim.quat_from_matrix(_local_rot(frames[k], b, parents)) for k in keys])
        fixed = [list(q) for q in raw]
        for a, c in wins:                  # each plant from its own keys: nothing outside it reaches in
            a, c = max(0, a), min(len(raw) - 1, c)
            seg, _, _, _ = despike_track(raw[a:c + 1], dt, tol_dps)
            if fc < fs / 2.0:
                seg = smooth_track(seg, fc, fs)
            fixed[a:c + 1] = acclaim._sign_continuous([raw[a]] + seg)[1:]
        w = plant_weights(len(raw), wins, dt, ease_s)
        out = [acclaim._slerp(q, f, u) if u > 0.0 else list(q) for q, f, u in zip(raw, fixed, w)]
        out = acclaim._sign_continuous(out)
        d = [_norm(_rotvec_deg(_qmul(q, _qconj(a)))) for a, q in zip(raw, out)]
        moved = [k for k, v in enumerate(d) if v > SMOOTH_MIN_DEG]
        inside = sorted({k for a, c in wins for k in range(a, c + 1)})
        rec[b] = {'side': s, 'windows': [[int(keys[a]), int(keys[c])] for a, c in wins], 'frames': len(moved),
                  'max_deg': round(max(d), 4), 'cutoff_hz': fc, 'ease_s': ease_s,
                  'reversals': {'before': toe_twitch(raw, inside, dt), 'after': toe_twitch(out, inside, dt)},
                  'peak_dps': {'before': round(_peak_dps(raw, inside, dt), 2), 'after': round(_peak_dps(out, inside, dt), 2)}}
        if moved:
            plan[b] = {int(keys[k]): out[k] for k in moved}
    return plan, rec


# a toe twitch, for the record: a reversal (consecutive steps turning back) with both steps over this speed: 0.5 deg
# per 30 fps frame, the measure the round-20 notes counted the Charleston's toe reversals by
TOE_TWITCH_DPS = 15.0


def toe_twitch(track, inside, dt, tol_dps=TOE_TWITCH_DPS):
    """The reversals (reversals, at tol_dps) of a [w, x, y, z] track whose frame lies in `inside` (key indices)."""
    keep = set(inside)
    return sum(1 for k, _, _ in reversals(track, dt, tol_dps) if k in keep and k - 1 in keep and k + 1 in keep)


def _peak_dps(track, inside, dt):
    keep = set(inside)
    st = _steps(track)
    return max((_norm(v) / dt for k, v in enumerate(st) if k in keep and k + 1 in keep), default=0.0)


# The hand's residual band (report-only, round 5): the distal segment's rotation (hand relative to forearm) in a FIXED
# 6-12 Hz band (DISTAL_BAND_HZ): raw (despiked), at the arm's cutoff (what the arm alone would ship) and after, as
# the rms angle between its low-passes at the band's two edges. Not gated: no statistic of the hand, the prop's tip or
# the wrist's part not explained by the proximal joints separates the round-5 walk from the heroes' authored clips
# (their attacks and emotes carry as much real motion in this band). Measured: the 07_01 walk's right hand 1.09 raw,
# 0.67 at the arm's cutoff (round 5), 0.25 after; 32 of the 78 authored hands are above 0.67 (up to 5.19, Grux's
# PrimaryAttack_RA); the Charleston's hands 1.59 and 1.98, unchanged.
DISTAL_BAND_HZ = (6.0, 12.0)


def band_deg(track, band, fs):
    """The rms angle (deg) between a [w, x, y, z] track's low-passes at the band's top and bottom edges."""
    lo, hi = smooth_track(track, band[0], fs), smooth_track(track, band[1], fs)
    d = [_norm(_rotvec_deg(_qmul(b, _qconj(a)))) for a, b in zip(lo, hi)]
    return math.sqrt(sum(v * v for v in d) / len(d)) if d else 0.0


def _world_accel(track, dt):
    """Angular acceleration magnitude (deg/s^2) per frame of a [w, x, y, z] world track: |w[k] - w[k-1]| / dt with
    w[k] the step k -> k+1 over dt; frame 0 and the last frame have none (0)."""
    st = [[c / dt for c in s] for s in _steps(track)]
    out = [0.0] * len(track)
    for k in range(1, len(track) - 1):
        out[k] = math.sqrt(sum((x - y) ** 2 for x, y in zip(st[k], st[k - 1]))) / dt
    return out


# The weapon jerk row (#65): the held weapon's angular acceleration on the bake against its grip hand's on the source
# (both in component space). A weapon that rides its hand and an arm that plays the source's motion, scaled down,
# never turns harder than the source hand; a twitch the retarget, the arm swing write or the carry adds, or a
# reversal the source fix left, turns it harder. Per frame k the band is
#     weapon(k) <= JERK_GAIN x max(source hand over k-JERK_WINDOW..k+JERK_WINDOW) + JERK_FLOOR_DPS2
# JERK_WINDOW frames absorb a one-frame lag between the two; JERK_GAIN leaves room for the chest's own motion that the
# target's taller body and carry pose add to the hand's; JERK_FLOOR_DPS2 for the quiet frames, where the source hand
# barely turns and any ratio is noise. Both are taken relative to their chest, which the arm swing does not scale.
# Measured on the round-2 bakes (chest-relative): against the raw source every weapon stays within 0.70x of its band
# (the bake adds nothing: the twitch is the source's, scaled by alpha); against the fixed source the right-hand
# weapons are 2.83x (Aurora) and 3.17x (Grux) over at 07_01 frame 244, and 1.66-1.68x at 93_03 frame 179, so the
# round-2 bakes fail this row and a bake of the fixed source must not.
JERK_GAIN = 1.5
JERK_WINDOW = 2
JERK_FLOOR_DPS2 = 5000.0


# The STEADIED chest (round 26): a weapon hefted in the component frame no longer copies its chest's own fast turning
# (the 07_01 take's thorax carries 42 % of its angular velocity's power above 10 Hz, marker noise the source fix,
# which cleans the arms, leaves), so against the raw chest it would read that noise back as its own acceleration: the
# heft's first bake was refused on the walk at frames where the chest alone turns at 7000-49000 deg/s^2, the same
# frames on both heroes and every arm. Such a weapon is measured against its chest low-passed at JERK_STEADY_HZ (the
# arm band whip_measure reads in): the chest's swing and lean stay in the reading, its noise does not. Its source hand
# keeps the raw chest: the hand's turn against its own chest is the arm's (the source fix cleans it), and against a
# steadied chest it would carry the chest's noise into the band and widen it (a 25 Hz chest wobble let a 30 Hz weapon
# twitch through). Every other weapon and hand keeps the raw chest, bit for bit.
# Where the heft is HELD BACK, the steadied band allows what the arm without it reads (round 26, the walk's recorded
# replay): that arm, which ships whenever the heft is refused, reads 4-6x over the steadied band on the walk's noisiest
# chest frames (Grux's right axe 45874 deg/s^2 at frame 14, 53132 at 309, against a band of 8419 and 11233), because
# it still copies the chest's noise; the heft at full share reads under the band there, but the lift's local hold put
# that arm back on a few keys and the absolute band then refused the heft at every scale. So on each key a frame over
# the steadied band counts only where the weapon reads more than JERK_REGRESS_TOL above the arm without the heft's
# reading times the share of that arm still played there (1 - the heft's share, the most over the acceleration's three
# keys): nothing is allowed where the heft plays in full, so a twitch the heft, the re-time or the floor adds there is
# caught whatever the arm without the heft read (a magnitude allowance everywhere let one through). The heft's guard,
# the re-time's and floor's on a hefted side, the arm stage's jerk score and the run's row read it, the run's off the
# finish record (heft_bare).
JERK_STEADY_HZ = 8.0
JERK_REGRESS_TOL = 0.05


def _chest_track(frames, keys, bone, chest, steady_hz=None, dt=None):
    if steady_hz:
        cq = smooth_track([acclaim.quat_from_matrix(_m(frames[k][chest][1])) for k in keys], steady_hz, 1.0 / dt)
        return [acclaim.quat_from_matrix(acclaim.mat_mul(acclaim.transpose(acclaim.matrix_from_quat(c)),
                                                         _m(frames[k][bone][1]))) for c, k in zip(cq, keys)]
    return [acclaim.quat_from_matrix(acclaim.mat_mul(acclaim.transpose(_m(frames[k][chest][1])), _m(frames[k][bone][1])))
            for k in keys]


def weapon_jerk(target, source, props, roles, parents, src_roles, src_parents, dt, steady=(), bare=None):
    """The weapon jerk row: per weapon (swing_props), its angular acceleration relative to the chest (the parent of
    its arm's clavicle) on the bake (`target`) against its grip hand's relative to the source chest (role
    hand_<side> of src_roles) on the source (`source`), both {frame: {bone: (pos, rot)}} component space on the same
    frames. Relative to the chest: the arm swing scales the arm's motion about the chest, not the chest's own.
    steady: the weapons hefted in the component frame, each measured against its steadied chest (JERK_STEADY_HZ,
    above; its source hand against its own raw chest), and where bare ({bone: per frame}, heft_bare) gives the same
    reading of the arm without the heft, held to no regression from it (jerk_over).
    {'weapons': {bone: {'worst': {...}, 'over': [frames], 'passed', 'chest'}}, 'passed'}."""
    keys = sorted(set(target) & set(source), key=int)
    rows, problems = {}, []
    if len(keys) != len(set(target) | set(source)):
        problems.append('the bake and the source are sampled on different frames')
    for p in props:
        s = p['side']
        hand = src_roles['hand_' + s]
        hz = JERK_STEADY_HZ if p['bone'] in steady else None
        aw = piece_accel(target, keys, p['bone'], parents[roles['clavicle_' + s]], dt, hz)
        ah = piece_accel(source, keys, hand, src_parents[src_roles['clavicle_' + s]], dt)
        b0 = (bare or {}).get(p['bone']) if hz else None
        if b0 is not None and len(b0) != len(keys):
            problems.append('%s: the arm without the heft is read on %d frames, the bake on %d'
                            % (p['bone'], len(b0), len(keys)))
            b0 = None
        over, worst = jerk_over(aw, ah, keys, b0)
        rows[p['bone']] = {'source_hand': hand, 'worst': worst, 'over': over, 'passed': not over,
                           'weapon_max_dps2': round(max(aw), 1), 'source_hand_max_dps2': round(max(ah), 1)}
        if hz:
            rows[p['bone']]['chest'] = 'steadied %g Hz' % hz
            rows[p['bone']]['no_regression'] = b0 is not None
            if b0 is not None:      # the absolute reading beside the one that counts: forgiven peaks stay visible
                rows[p['bone']]['worst_absolute'] = jerk_over(aw, ah, keys)[1]
                rows[p['bone']]['frames_allowed'] = len(jerk_over(aw, ah, keys)[0]) - len(over)
    return {'gain': JERK_GAIN, 'window_frames': JERK_WINDOW, 'floor_dps2': JERK_FLOOR_DPS2, 'weapons': rows,
            'problems': problems, 'passed': not problems and all(r['passed'] for r in rows.values())}


def piece_accel(frames, keys, bone, chest, dt, steady_hz=None):
    """A bone's angular acceleration relative to `chest` (deg/s^2) per frame of `keys`; steady_hz: against the chest
    low-passed there (JERK_STEADY_HZ)."""
    return _world_accel(_chest_track(frames, keys, bone, chest, steady_hz, dt), dt)


def source_hand_accel(source, src_roles, src_parents, dt, keys=None):
    """{'l': [...], 'r': [...]}: each source hand's chest-relative angular acceleration per frame (the jerk band's
    reference, arm_swing's source_accel). source: {frame: {bone: (pos, rot)}} component space."""
    keys = sorted(source, key=int) if keys is None else keys
    return {s: piece_accel(source, keys, src_roles['hand_' + s], src_parents[src_roles['clavicle_' + s]], dt)
            for s in 'lr' if src_roles.get('hand_' + s) and src_roles.get('clavicle_' + s)}


def jerk_over(aw, ah, keys, bare=None):
    """([frames over the band], worst {...}): the weapon jerk band (above) of acceleration aw against the source
    hand's ah, both per frame of keys. bare (per frame, the steadied band's allowance, heft_bare): a frame over the
    band counts only where aw is more than JERK_REGRESS_TOL above it there; the worst share is then of the frames
    that count (weapon_jerk keeps the absolute one beside it)."""
    over, worst = [], None
    for i in range(len(keys)):
        ref = max(ah[max(0, i - JERK_WINDOW):i + JERK_WINDOW + 1])
        band = JERK_GAIN * ref + JERK_FLOOR_DPS2
        r = aw[i] / band
        counts = bare is None or aw[i] > bare[i] * (1.0 + JERK_REGRESS_TOL)
        if (worst is None or r > worst['of_band']) and (counts or r <= 1.0):
            worst = {'frame': int(keys[i]), 'weapon_dps2': round(aw[i], 1), 'source_hand_dps2': round(ref, 1),
                     'band_dps2': round(band, 1), 'of_band': round(r, 4)}
        if aw[i] > band and counts:
            over.append(int(keys[i]))
    return over, worst


# The held prop jitter row (round 4: "the right arm weapon is still jittering"): what the eye sees, absolutely. The
# weapon jerk row above bands the weapon by its source hand, so a weapon copying a noisy source passes it by
# construction. This one measures each held prop's capsule ends relative to the chest of its arm (the arm swing and
# the noise are both about the chest): the rms of their motion above the arm's cutoff (each coordinate less its
# lowpass at that cutoff), at the bake's rate and at the review's (the nearest bake frame to each review frame, as
# mocap_review.sample_index picks it), the worse end (the tip) per prop. Only the capsule's axis ends are measured:
# a roll about the axis moves a flat blade's edges but not its ends, and is not seen by this row.
# PROP_JITTER_CM: one pixel rms at the review framing. mocap_review fits a 37.5 deg horizontal field of view across
#   1920 px to the lineup (fit_camera); rebuilt offline from the round-4 bakes, its camera stands 981 cm from the
#   bodies for the walk (2.88 px/cm, the vertical limit sets it) and 1166 cm for the Charleston (2.43 px/cm), so
#   0.4 cm is 1.15 and 0.97 px. Reported, not gated: measured on the heroes' authored clips it fits only locomotion
#   (15-17 of their 20 authored emotes are over it), because the high band grows with how fast the prop moves.
# The gate is speed-relative, at the review's sampling (the only rate comparable with authored data): per capsule
# end, its rms motion above the cutoff x 2 pi cutoff / its rms speed (the same end's, chest-relative, from its
# track low-passed at the cutoff), i.e. the high band against the displacement a motion of that speed would have at
# the cutoff; the worse end by that ratio counts (numerator and denominator from one end, never mixed). An end that
# does not move (rms speed below PROP_JITTER_STILL_CMS) has no jitter to ride on its motion: 0.
# PROP_JITTER_REL: the largest ratio over the heroes' authored non-attack clips, at review sampling and the
#   authored analysis's 10-11 Hz cutoffs (idles <= 0.034, locomotion <= 0.14, emotes <= 0.27). To recalibrate:
#   run prop_jitter over the heroes' authored clips (every non-attack clip, each held prop) and take the largest rel.
# PROP_JITTER_REVIEW_FPS: the review's frame rate (mocap_review --fps).
PROP_JITTER_CM = 0.4
PROP_JITTER_REL = 0.27
PROP_JITTER_STILL_CMS = 1e-6
PROP_JITTER_REVIEW_FPS = 30.0


def prop_ends(frames, keys, prop, chest):
    """{'a': [...], 'b': [...]}: the prop's capsule ends (swing_props' a and b, in its bone's frame) relative to
    `chest`, in the chest's frame (cm), per frame of keys. frames: {frame: {bone: (pos, rot)}} component space."""
    out = {'a': [], 'b': []}
    for k in keys:
        cp, cr = frames[k][chest]
        bp, br = frames[k][prop['bone']]
        ct = acclaim.transpose([list(x) for x in cr])
        for e in 'ab':
            v = acclaim.mat_vec([list(x) for x in br], prop[e])
            out[e].append(acclaim.mat_vec(ct, [bp[i] + v[i] - cp[i] for i in range(3)]))
    return out


def highpass_rms(points, fc, fs):
    """The rms length of 3D points' motion above fc: each coordinate less its lowpass at fc."""
    n = len(points)
    if n == 0:
        return 0.0
    sq = 0.0
    for i in range(3):
        c = [p[i] for p in points]
        sq += sum((u - v) ** 2 for u, v in zip(c, lowpass(c, fc, fs)))
    return math.sqrt(sq / n)


def prop_jitter(target, props, roles, parents, dt, cutoff_hz, review_fps=PROP_JITTER_REVIEW_FPS):
    """The held prop jitter row (above): per prop (swing_props: 'bone', 'side', 'a', 'b'), each end's motion relative
    to the chest (the parent of the side's clavicle) above cutoff_hz ({side: Hz}, or one number) on the review's
    frames, against its own speed (prop_jitter_rel); the worse end by that ratio is gated at PROP_JITTER_REL, with its
    absolute rms on every frame of `target` ({frame: {bone: (pos, rot)}} component space, dt apart) and on the
    review's beside it, reported. {'threshold_rel', 'threshold_cm' (reported only), 'review_fps', 'stride',
    'props': {bone: {...}}, 'problems', 'passed'}."""
    keys = sorted(target, key=int)
    fs = 1.0 / dt
    stride = fs / review_fps
    # the bake frame each review frame shows: the nearest one (mocap_review.sample_index), inside the clip
    seen = [int(round(k * stride)) for k in range(int(math.ceil(len(keys) / stride)))]
    seen = [i for i in seen if i < len(keys)]
    rows, problems = {}, []
    for p in props:
        s = p['side']
        fc = cutoff_hz.get(s) if isinstance(cutoff_hz, dict) else cutoff_hz
        if not fc:
            problems.append('%s: no cutoff for side %s' % (p['bone'], s))
            continue
        if fc >= review_fps / 2.0 or fc >= fs / 2.0 or len(seen) < 3:
            problems.append('%s: the review rate (%g fps) cannot hold %g Hz' % (p['bone'], review_fps, fc))
            continue
        worst, ends = None, {}
        for e, pts in sorted(prop_ends(target, keys, p, parents[roles['clavicle_' + s]]).items()):
            seen_pts = [pts[i] for i in seen]
            rel, review, speed = prop_jitter_rel(seen_pts, fc, review_fps)
            ends[e] = {'rel': round(rel, 4), 'bake_cm': round(highpass_rms(pts, fc, fs), 4),
                       'review_cm': round(review, 4), 'speed_cms': round(speed, 3)}
            if worst is None or rel > worst[1]:
                worst = (e, rel)
        row = dict(ends[worst[0]], end=worst[0], side=s, cutoff_hz=round(fc, 3), ends=ends,
                   worst_abs_cm={'bake': max(v['bake_cm'] for v in ends.values()),
                                 'review': max(v['review_cm'] for v in ends.values())})
        row['passed'] = worst[1] <= PROP_JITTER_REL
        rows[p['bone']] = row
    return {'threshold_rel': PROP_JITTER_REL, 'threshold_cm': PROP_JITTER_CM, 'threshold_cm_gated': False,
            'review_fps': review_fps, 'stride': stride, 'props': rows,
            'problems': problems, 'passed': not problems and all(r['passed'] for r in rows.values())}


def prop_jitter_rel(points, fc, fs):
    """(rel, high-band rms cm, rms speed cm/s) of one capsule end's track `points` (chest-relative, fs apart): the
    rms of its motion above fc, x 2 pi fc, over the rms of its speed (central differences of the track low-passed
    at fc; one-sided at the ends). A track whose rms speed is below PROP_JITTER_STILL_CMS: rel 0 (nothing moves)."""
    hp = highpass_rms(points, fc, fs)
    n = len(points)
    low = [lowpass([q[i] for q in points], fc, fs) for i in range(3)]
    sq = 0.0
    for k in range(n):
        a, b = max(0, k - 1), min(n - 1, k + 1)
        if b == a:
            continue
        sq += sum(((low[i][b] - low[i][a]) * fs / (b - a)) ** 2 for i in range(3))
    speed = math.sqrt(sq / n) if n else 0.0
    if speed < PROP_JITTER_STILL_CMS:
        return 0.0, hp, speed
    return hp * 2.0 * math.pi * fc / speed, hp, speed


# --- the arm swing amount (#65) ----------------------------------------------------------------------------------
# A body with a carry pose plays the source's arm motion around it: every arm bone's local rotation is carry * delta.
# The full delta is faithful but can swing a heavy weapon further than the source hand went, and none of it (the
# carry alone) is stiff. Each ARM gets an amount alpha in [0, 1]:
#     local(alpha) = carry * slerp(identity, inverse(carry) * baked, alpha)     (clavicle to hand of that arm)
# alpha = 1 is the bake, alpha = 0 the carry pose; fingers and weapons keep their locals and ride their hands.
# alpha has one job (round 4): the travel bound. The arm's hand travel relative to the chest (TRAVEL: the range of its
# chest-relative positions along their principal axis) is no more than the source hand's of the same side, relative
# to the source chest, times the body's pelvis height ratio: alpha is the largest multiple of SWING_STEP that fits.
# A second, independent bound (round 4, "the left arm weapon is swung up too high"): the LIFT. Travel is one scalar
# and cannot see direction, and lifting is the one direction that is physically special (work against gravity; a
# raised weapon reads as high). A hanging hand's fore-aft swing barely lifts it; the same shoulder swing on a
# forward-held carry lifts at first order. The LIFT is measured as an ANGLE (round 5, "grux's left weapon seems to be
# going too high on the upswing"): a lifted POINT's elevation seen from its shoulder (the upper arm bone), the
# direction shoulder -> point relative to the chest (the parent of its clavicle) in the chest's frame, against world
# up as the chest sees it averaged over the take (lift_axis): the chest's own tilt, which alpha cannot change, is left
# out, and the carry alone lifts 0. A point's lift is the most its elevation rises above its carry elevation; the
# arm's lift is the largest over its points: its hand and, for an armed arm, the far end of each held prop (the end
# further from the grip: an axe's head, a sword's tip), the part the eye judges. The source's lift is its hand's
# elevation rise above the neutral frame (the frame the carry is paired with). Each arm's lift is no more than the
# source's of its side x (1 + SWING_LIFT_TOL); the lift alpha is the largest multiple of SWING_STEP that fits,
# searched down to SWING_LIFT_FLOOR and no further: an arm still over the bound there keeps the floor and is recorded
# unmet (reported, not failed), it is not frozen. The arm's alpha is the smaller of the travel and lift alphas.
# Why an angle at the far end (round 5): the round-4 bound measured the hand's height in cm against the source's x
# the pelvis ratio. Two things hid Grux's walk upswing from it. The scale: his arm is 1.67x the performer's but his
# pelvis 1.30x, so a hand height cm-for-cm is not the same raise (an angle needs no ratio). The point: the elbow's
# flexion (the source's forearm pitch) lifts a hanging hand a few cm but tilts a 140 cm axe held forward by its whole
# length: on the 07_01 walk at the travel alpha 0.85 the upper arm alone raises the hand 17.5 deg and the axe head
# 16; the elbow adds 4 deg to the hand and 22 to the head, the wrist 6 more to the head: head 44.8 deg against the
# performer's hand 36.2. The heroes' authored locomotion and idle keep a carried head no higher than its hand rises
# (Grux's Jog/Run, TravelMode and Stampede: head -11 to 35 deg against hand 12 to 46).
# The DISTAL share (round 5): alpha scales the whole arm, so the lift bound alone lowered Grux's walk axe head 8 cm
# (alpha 0.85 -> 0.76): the head's extra rise is the elbow's and wrist's, not the shoulder's. An armed arm's elbow
# and wrist (its lowerarm and hand bones) play at alpha x e, its clavicle and upper arm at alpha; e is one number per
# arm per take. It applies to an arm whose held prop's far end sits ABOVE its hand at the carry (height along the
# lift axis, chest frame: a prop held upward, where the elbow's flexion lifts it toward the head; Grux's left axe, 61
# cm above his hand). There e is the largest multiple of SWING_STEP (down to 0, no floor: none has been judged) at
# which that far end lifts no further than max(the arm's own hand's lift, the far end's lift with the elbow and wrist
# at the carry) x (1 + SWING_LIFT_TOL), all measured as the lift measures, at the travel alpha, before the lift search
# (which then runs with it): the elbow and wrist add no lift past what the hand or the shoulder swing alone gives it.
# Grux's authored locomotion and idle hold that; a hanging prop does not need it (its tip rises toward horizontal,
# and Aurora's authored jog, the sword shouldered, breaks the ungated rule: tip 72 deg against hand 15), so an arm
# whose far ends hang below its hand keeps e = 1 and the e the bound would give it is only recorded. An empty arm,
# a carry.json override and a run without the lift bound keep e = 1 and record nothing. The record keeps e, the
# gate, both rises and the elbow's and wrist's travel kept (their local rotations' path over the take against
# e = 1), so a forearm held near its carry shows.
# The upward excursion, not the vertical range: the range also counts the backswing that drops a forward-held hand
# below its carry, which a hanging source hand cannot do, so a range bound demands that drop be near zero for no
# complaint anyone made.
# A hero's carry.json entry can set arm_swing (one number, with a why): it wins for every armed arm, as alpha.
# Clearance is the push-out below (rounds 3-4: scaling toward the carry could not clear an arm that swings THROUGH the
# body, only freeze it: Aurora's empty left arm in the Charleston kept a mean alpha of 0.015). What an arm keeps clear
# (its PIECES, each a capsule with stations along its axis, swept like a weapon):
#   - its weapons: the profile's held props (a prop bone that moves geometry, under a hand) with the capsule the intake
#     fitted to their own vertices (held_props[].capsule, hero_intake_fit; radii_cm one station per at most 15 cm,
#     sections their flat cross-sections, #75). A weapon* bone with nothing skinned to it is not a weapon;
#   - the arm itself, armed or not (round 3, #65: an empty arm went through the hips): its forearm, the profile's own
#     lowerarm capsule (the dynamics collider on that bone), and its hand, a capsule from the hand bone to its middle
#     finger's first bone with the forearm capsule's radius (the profile has no hand size of its own: the forearm's
#     fitted radius is the nearest measured one). An arm without a forearm capsule has no arm pieces.
# An arm's own pieces are not kept off the other arm (hands and forearms meeting are the performer's own contacts); a
# weapon is. Weapon against weapon is measured and reported, not gated.

SWING_STEP = 0.01
ARM_CHAIN = ('clavicle', 'upperarm', 'lowerarm', 'hand')
SWING_EPS_CM = 1e-6
# the lift's tolerance over the source's lift: as angles (round 5), the arms played at alpha 1 without a complaint
# reach 0.92x (Aurora's left, the 93_03 Charleston's overhead reach; her sword arm there 0.78x, on the walk 0.83x and
# 0.91x); the rejected arm is 1.24x at its travel alpha (Grux's left axe head, 07_01)
SWING_LIFT_TOL = 0.10
# the lowest alpha the lift bound may set: the lowest arm amount judged without a stiffness complaint (0.68, round 4;
# arms at 0 and 0.015 were rejected as completely stiff). Below it nothing is known, so the bound stops and says unmet
SWING_LIFT_FLOOR = 0.68
# a carry attitude turn below this is the arithmetic's (a pure heading difference leaves ~1e-14 deg): none applied
ATTITUDE_EPS_DEG = 1e-6
PROP_SAMPLES = 5
_IDENT_Q = [1.0, 0.0, 0.0, 0.0]


def _carry_number(value, key):
    a = value.get(key)
    if a is None:
        return None
    if isinstance(a, bool) or not isinstance(a, (int, float)) or not math.isfinite(a):
        raise ValueError('%s %r is not a number' % (key, a))
    if not value.get('why'):
        raise ValueError('a %s override needs a why' % key)
    return float(a)


def carry_entry(value):
    """(clip, arm_swing override or None) from a hero's carry.json value: the carry clip's path, or
    {'clip': path, 'arm_swing': a, 'aim_deg': d, 'why': reason} (arm_swing and aim_deg each optional; either needs
    the why). The arm_swing override is one number for every armed arm, clamped to [0, 1]; aim_deg is carry_aim's."""
    if value is None:
        return None, None
    if isinstance(value, str):
        return value, None
    if (not isinstance(value, dict)
            or set(value) - {'clip', 'arm_swing', 'aim_deg', 'floor_clear_cm', 'heft_hz', 'heft_frame', 'heft_aim',
                             'heft_follow_hz', 'why'}
            or not isinstance(value.get('clip'), str)):
        raise ValueError('carry entry %r: a clip path or {clip, arm_swing, aim_deg, floor_clear_cm, heft_hz, '
                         'heft_frame, heft_aim, heft_follow_hz, why}' % (value,))
    _carry_number(value, 'aim_deg')
    _carry_heft(value)
    fc = _carry_number(value, 'floor_clear_cm')
    if fc is not None and fc < 0.0:
        raise ValueError('floor_clear_cm %r is below the floor' % fc)
    a = _carry_number(value, 'arm_swing')
    return value['clip'], None if a is None else min(1.0, max(0.0, a))


def carry_aim(value):
    """The carry aim (deg) of a hero's carry.json value, or None (a clip path, or no aim_deg): each held prop's
    direction at the carry turned this far toward the body's forward about the chest's up (carry_aim_turn), before
    the arm swing. Validated as carry_entry validates it."""
    carry_entry(value)
    return _carry_number(value, 'aim_deg') if isinstance(value, dict) else None


def carry_floor_clear(value):
    """A hero's held props' floor clearance (cm, their surface above the floor; finish_held_props) from its carry.json
    value, or None (a clip path, or no floor_clear_cm). Validated as carry_entry validates it."""
    carry_entry(value)
    return _carry_number(value, 'floor_clear_cm') if isinstance(value, dict) else None


def _carry_hz(name, hz):
    if not isinstance(hz, dict) or not hz:
        raise ValueError('%s %r: {held prop bone: Hz}' % (name, hz))
    out = {}
    for bone, v in hz.items():
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or v <= 0.0:
            raise ValueError('%s %s: %r is not a frequency above 0' % (name, bone, v))
        out[bone] = float(v)
    return out


def _carry_heft(value):
    hz, frame, aim = value.get('heft_hz'), value.get('heft_frame'), value.get('heft_aim')
    follow = value.get('heft_follow_hz')
    if aim is not None and aim not in HEFT_AIMS:
        raise ValueError('heft_aim %r: one of %s' % (aim, HEFT_AIMS))
    if hz is None:
        if frame is not None or aim is not None or follow is not None:
            raise ValueError('heft_frame / heft_aim / heft_follow_hz without heft_hz')
        return None, None
    out = _carry_hz('heft_hz', hz)
    if follow is not None:
        missing = sorted(set(_carry_hz('heft_follow_hz', follow)) - set(out))
        if missing:
            # the follow runs on the heft's output: a prop with a follow and no heft would be silently left
            raise ValueError('heft_follow_hz %s: no heft_hz for it' % ', '.join(missing))
    if frame is not None and frame not in HEFT_FRAMES:
        raise ValueError('heft_frame %r: one of %s' % (frame, HEFT_FRAMES))
    if not value.get('why'):
        raise ValueError('a heft_hz needs a why')
    return out, frame or 'chest'


def carry_heft(value):
    """({held prop bone: Hz}, frame) of a hero's carry.json value (heft_hz, heft_frame; finish_held_props' heft), or
    (None, None): a clip path, or no heft_hz. Validated as carry_entry validates it."""
    carry_entry(value)
    return _carry_heft(value) if isinstance(value, dict) else (None, None)


def carry_heft_aim(value):
    """What a hero's carry.json heft low-passes (heft_aim, HEFT_AIMS; default 'turn'), or None without a heft.
    Validated as carry_entry validates it."""
    hz, _ = carry_heft(value)
    return None if hz is None else (value.get('heft_aim') or 'turn')


def carry_heft_follow(value):
    """A hero's held props' follow ({prop bone: Hz}, carry.json heft_follow_hz; finish_held_props' heft_follow), or
    None: a clip path, or no heft_follow_hz. Validated as carry_entry validates it."""
    carry_heft(value)
    f = value.get('heft_follow_hz') if isinstance(value, dict) else None
    return None if f is None else _carry_hz('heft_follow_hz', f)


def _pow_q(q, a, short=True):
    """slerp(identity, q, a) for a unit quaternion [w, x, y, z]: q's rotation scaled by a about its own axis. short:
    the short way (the same as acclaim._slerp(identity, q, a)); otherwise q's own sign decides, so a track made
    sign-continuous (_continuous) scales continuously through a half turn instead of snapping to the other side."""
    w, x, y, z = q if (q[0] >= 0 or not short) else [-c for c in q]
    s = math.sqrt(x * x + y * y + z * z)
    if s < 1e-12:
        return list(_IDENT_Q)
    h = a * math.atan2(s, w)
    k = math.sin(h) / s
    return [math.cos(h), x * k, y * k, z * k]


def _m(r):
    return [list(x) for x in r]


def _near(q, ref):
    """q on ref's hemisphere (ref None: w >= 0)."""
    flip = (q[0] < 0) if ref is None else (sum([a * b for a, b in zip(q, ref)]) < 0)
    return [-c for c in q] if flip else list(q)


def _continuous(track):
    """A quaternion track, each on its predecessor's hemisphere, the first with w >= 0."""
    out = []
    for q in track:
        out.append(_near(q, out[-1] if out else None))
    return out


# --- the arm's joint rules (round 8), on top of the carry * delta^alpha the stage writes ----------------------------
# The ELBOW HINGE (07_01 walk: "her right elbow looks like it bends back (breaks) on the back swing"). The retarget
# copies the source elbow's turn off its neutral frame into the target forearm's own frame around the carry. The
# performer's elbow is a one-axis joint (its forearm leaves its plane by 0.00 deg), and at each backswing end it
# extends 19.6 deg off its neutral (frame 139: 13.3 deg flexion against 28). Copied about Aurora's forearm axes at her
# carry (Idle frame 0: the sword arm 7.5 deg off straight), the same 19.6 deg takes her forearm 24.3 deg OUT of the
# plane her carry bends it in and 9.6 deg past straight in it (frames 0-27, 126-160, 252-284: 101 frames past
# straight on the round-6 bake; the arm stage adds 0.3 deg to the input's). Her authored clips never pass straight by
# more than 0.5 deg. Grux's carry axes take the same turn 1.7 deg out of his plane. An elbow is a hinge: the forearm's
# direction stays in the hinge plane (the plane the carry bends it in, its normal held in the upper arm's frame), at
# its in-plane flexion, which never goes below 0: below the knee k it is eased smoothly onto [0, k] (hinge_map: equal
# value and slope at k, straight reached flat only at the arm's deepest pass). The knee is as wide as the arm's
# deepest pass through straight on the stage's input, no wider than the carry's own bend, and ELBOW_KNEE_DEG at
# least: the elbow eases toward straight over as much flexion as it would have gone past it. A fixed 5 deg
# exponential knee stopped Aurora's left elbow in the 93_03 Charleston (carry 23 deg, 24 deg past straight at speed)
# so abruptly that her empty hand turned 1.35x harder than the run's jerk gate allows (weapon_jerk, frames 99,
# 133-134, 258, on the real bake and offline alike); the knee at 23 left 0.98x, the cubic at 23 0.94x. The forearm
# takes the shortest turn there (its roll kept). It
# acts on every armed body's arm the stage plays, after the push-out (the last word on the elbow); an arm whose carry
# is straighter than ELBOW_HINGE_MIN_DEG has no hinge plane and is recorded so.
# Round 12 tried giving the extension the hinge removes to the shoulder (the upper arm turned back about the hinge
# normal by hinge_map(th) - th); round 15 took it out: on the walk it moved Aurora's hand a further 5.4 cm toward her
# spine at the back of the swing (the round-9 review: "still there"), and with the upper arm's own axis (below) it
# swung the hand 3.1 cm outward there instead of 0.9 without it, while costing the Charleston's left arm a 45 deg
# push-out (21 without) and a dip to alpha 0.76 (0.51 without, as reviewed in rounds 7 and 8).
ELBOW_KNEE_DEG = 5.0
ELBOW_HINGE_MIN_DEG = 1.0
# The TWIST SHARE (07_01 walk: "his right shoulder quickly rotates backwards too far on the end of the backswing").
# At each backswing end (frames 118-142, 244-268) the performer's humerus twists about its own axis by 35 deg in 0.2 s
# (311 deg/s) while the elbow is at its straightest (13-18 deg): a turn that barely moves a near-straight forearm. The
# retarget carries it 1:1 (299 deg/s) onto Grux's carry elbow, bent 46-48 deg there, where the same twist swings the
# forearm and axe: the hand moves 203 cm/s against the source hand's 44 x the body ratio (frame 130). A twist moves
# the hand by sin(elbow flexion) x the forearm, so each upper arm's twist off its carry (the swing-twist split of its
# delta about the bone's own axis, the elbow's offset in its frame) is played at w = sin(source flexion) /
# sin(target flexion) per frame, at most 1 (target flexion: the stage's input, the full swing): the hand moves by the
# twist as far as the source hand did. The upper arm's axis direction (the swing) is untouched; w = 1 changes nothing.
# The share is low-passed at TWIST_SHARE_HZ (zero-phase, the source fix's Butterworth) before it plays: a share that
# dips for a few frames on a large twist offset turns the arm by the whole dip at once (Aurora's Charleston right arm,
# 6 frames at w 0.63 on a 38 deg twist: a 13.9 deg flick that put the sword tip's last 0.5 s at 3.7 cm above 6 Hz,
# against 2.6 before). 2 Hz keeps the walk's per-swing share (0.35 at the backswing end, 0.84 forward, at 0.9 Hz):
# Grux's right twist rate 71 deg/s (one share for the take: 124).
TWIST_MIN_SIN = math.sin(math.radians(1.0))
TWIST_SHARE_HZ = 2.0
# The UPPER ARM'S OWN AXIS (round 15, 07_01 walk: "the first right arm swing back seems to tick quickly behind her
# back unnaturally"; Grux: "the right-arm double hitch at the end of the back swing"). The retarget's arm chains are
# ONE_TO_ONE: each target bone takes its source bone's component-space turn off the retarget pose, so the performer's
# humerus axis, seen in the target upper arm's own frame, is a constant of the pair (source_axes; its spread over
# the walk is 0.00 deg on both heroes). It is not the target bone's axis: the carry holds the arm where the source's
# neutral frame does not, 16.2 deg off it on Aurora's right arm, 20.2 on Grux's. At each backswing end the performer
# turns the humerus 44 deg (frames 100-140) about an axis 7.8 deg off its own: an internal rotation, which swings the
# humerus 5.8 deg. The same turn about an axis 21 deg off Aurora's upper arm sweeps it round a cone, a 15.7 deg swing
# (2 sin 21.4 sin 22 = 0.27 rad), that takes her hand 14 cm toward her spine and back in 0.3 s (the stage's input, z
# in her chest frame 19.8 -> 5.5 -> 18.9 cm at 120-160; the performer's hand at her arm length moves 4.8 -> 8.3,
# outward). Each upper arm's delta off its carry D = swing * twist(source axis, a) (the swing-twist split about the
# performer's humerus axis) therefore plays as swing * twist(own axis, a) (_reaxed): the performer's axial turn about
# the upper arm's own axis, the swing as the retarget gives it. Reading the whole delta in a frame turned onto the
# upper arm's axis instead (K D K^-1) also turned the swing's axes, by 36 deg on the Charleston's right arm, and took
# the sword's jerk to 1.35x its gate (0.73x this way, as before). Its turn (a rule, first on the upper arm: the
# twist share and the hand-off read the twist it gives) is taken back out by the motion check. The axis comes from the
# retarget's own pair of poses (pairing_axes), which a ONE_TO_ONE chain follows exactly, so no clip, and no trim of
# one, moves it; an arm whose upper arm chain is not ONE_TO_ONE has no such constant and is left as the retarget gives
# it. The bake read against the source take (source_axes) is recorded beside it as the check that the bake followed
# the pairing.
# The CARRY AIM (93_03 Charleston, twice: "I want the sword to point more forward"): the sword's direction is the
# carry's own (Aurora's Idle frame 0 holds it 81 deg off her forward, 40 deg down; the stages move the take's mean by
# under 9 deg), so the lever is data: carry.json's aim_deg turns each held prop's hand at the carry about the chest's
# up toward the body's forward (carry_aim_turn), a constant in the forearm's frame on every frame, as the carry
# attitude is in the chest's.


def elbow_flexion(frames, keys, upper, lower, hand):
    """The elbow's flexion (deg, unsigned: the angle between upper -> lower and lower -> hand) per frame of keys."""
    out = []
    for k in keys:
        fr = frames[k]
        u = [fr[lower][0][i] - fr[upper][0][i] for i in range(3)]
        f = [fr[hand][0][i] - fr[lower][0][i] for i in range(3)]
        out.append(_vec_angle([c / _norm(u) for c in u], [c / _norm(f) for c in f]))
    return out


def source_elbow_flexion(frames, roles, keys=None):
    """{'l': [...], 'r': [...]}: each source elbow's flexion (elbow_flexion of its role chain) per frame."""
    keys = keys or sorted(frames, key=int)
    return {s: elbow_flexion(frames, keys, roles['upperarm_' + s], roles['lowerarm_' + s], roles['hand_' + s])
            for s in 'lr' if roles.get('upperarm_' + s) and roles.get('lowerarm_' + s) and roles.get('hand_' + s)}


# SOURCE_ELBOW_SIGN (review of 4b824a3): which way is flexion. A neutral frame's bend cannot say (the neutral is a
# medoid of the arms, not a flexed elbow: a neutral 0.5 deg past straight read -8 as +8, one 2 deg past read a whole
# take's +30 as -30). The side is the take's: every frame's bend normal (upper arm x forearm, in the upper arm's
# frame) summed over the take, so each frame weighs by how far it bends (the sine) and a pass past straight counts
# against it ('dominance': |sum| / sum of |normals|, 1 for a take that bends one way in one plane). Cross-checked on
# the anatomy: an elbow hyperextends a few degrees, so the flexion side must reach past ELBOW_PAST_STRAIGHT_MAX_DEG
# and the other side must not. A side that fails (the bend split, a near-straight arm all take, a bend past straight
# further than an elbow goes, a zero-length segment) is declined with its reason: its elbow stays the bake's.
SOURCE_ELBOW_METHOD = 'dominant_bend'
ELBOW_SIGN_DOMINANCE = 0.5
ELBOW_PAST_STRAIGHT_MAX_DEG = 15.0


def source_elbow_hinge(frames, roles, parents, keys=None, sides='lr'):
    """{side: {'flex' {key: deg} or None, 'method', 'dominance', 'peak_deg', 'past_straight_deg', 'reason'}}: each
    source elbow of `sides`, its signed in-plane flexion (deg) per frame of keys in its hinge plane (the normal held
    in the upper arm's frame, as ArmSwing.flexion reads a target's), positive the side SOURCE_ELBOW_SIGN calls
    flexion, < 0 past straight; 'flex' None with the 'reason' where that side is declined. 'normal': the hinge
    normal the whole take gives, in the upper arm's frame (the sum of R_upper^-1 (u x f), each frame weighted by the
    sine of its flexion), 'support' its evidence (_hinge_support); both None where no bend was read. The forearm runs from the
    lower arm's joint to the next joint toward the hand (a CMU radius ends at its wrist bone, not at the hand, which
    the wrist's own bend moves)."""
    keys = [str(k) for k in (keys or sorted(frames, key=int))]
    out = {}
    for s in sides:
        rec = out[s] = {'flex': None, 'method': SOURCE_ELBOW_METHOD, 'dominance': None, 'peak_deg': None,
                        'past_straight_deg': None, 'reason': None, 'normal': None, 'support': None}
        ua, la, ha = (roles.get(r + s) for r in PUSH_JOINT_ROLES)
        if not (ua and la and ha):
            rec['reason'] = 'the source has no upper arm, lower arm or hand on this side'
            continue
        while ha is not None and parents.get(ha) != la:
            ha = parents.get(ha)
        if ha is None:
            rec['reason'] = 'the source hand does not hang below its lower arm'
            continue
        dirs = {}
        for k in keys:
            fr = frames[k]
            u = [fr[la][0][i] - fr[ua][0][i] for i in range(3)]
            f = [fr[ha][0][i] - fr[la][0][i] for i in range(3)]
            if _norm(u) < SEGMENT_MIN_CM or _norm(f) < SEGMENT_MIN_CM:
                rec['reason'] = 'the source upper arm or forearm has no length at frame %s: no bend to read' % k
                break
            dirs[k] = ([c / _norm(u) for c in u], [c / _norm(f) for c in f], _m(fr[ua][1]))
        if rec['reason']:
            continue
        total, mag = [0.0, 0.0, 0.0], 0.0
        for u, f, r in dirs.values():
            c = acclaim.mat_vec(acclaim.transpose(r), _cross3(u, f))
            total = [total[i] + c[i] for i in range(3)]
            mag += _norm(c)
        if mag < 1e-12 or _norm(total) < 1e-12 * mag:
            rec['reason'] = 'the source elbow never bends to one side: no side to call flexion'
            continue
        n_local = [c / _norm(total) for c in total]
        rec['normal'] = list(n_local)
        rec['support'] = _hinge_support(dirs)
        got = {}
        for k, (u, f, r) in dirs.items():
            n = acclaim.mat_vec(r, n_local)
            d = sum(n[i] * u[i] for i in range(3))
            n = [n[i] - d * u[i] for i in range(3)]
            if _norm(n) < 1e-9:
                rec['reason'] = 'the hinge normal lies along the source upper arm at frame %s: no plane to read' % k
                break
            v = _cross3([c / _norm(n) for c in n], u)
            got[k] = math.degrees(math.atan2(sum(f[i] * v[i] for i in range(3)), sum(f[i] * u[i] for i in range(3))))
        if rec['reason']:
            continue
        dom, peak, past = _norm(total) / mag, max(got.values()), max(0.0, -min(got.values()))
        rec.update(dominance=round(dom, 4), peak_deg=round(peak, 4), past_straight_deg=round(past, 4))
        if dom < ELBOW_SIGN_DOMINANCE:
            rec['reason'] = ('the source elbow bends both ways (dominance %.3f, under %g): no side to call flexion'
                             % (dom, ELBOW_SIGN_DOMINANCE))
        elif peak <= ELBOW_PAST_STRAIGHT_MAX_DEG:
            rec['reason'] = ('the source elbow bends at most %.1f deg, no further than an elbow hyperextends (%g): '
                             'no side to call flexion' % (peak, ELBOW_PAST_STRAIGHT_MAX_DEG))
        elif past > ELBOW_PAST_STRAIGHT_MAX_DEG:
            rec['reason'] = ('the source elbow passes %.1f deg the other way, further than an elbow hyperextends '
                             '(%g): not one hinge' % (past, ELBOW_PAST_STRAIGHT_MAX_DEG))
        else:
            rec['flex'] = got
    return out


# A FREE ARM'S FACING (round 27, 07_01 walk / 93_03 Charleston, ParagonPhase: "the plane her elbow bends in is turned
# about the upper arm against the performer's"). A ONE_TO_ONE arm plays T(k) = S(k) S_ref^-1 T_ref, so the turn of the
# target's hinge about its upper arm against the performer's is whatever the rest pair sets, on every frame: the
# body's own rest (free_arm_offsets) bends its elbow in its reference pose's plane (Phase: bearing -74 deg, both arms,
# both takes), and the take's neutral holds the performer's humerus at whatever twist it has there (-81 to -102 deg on
# the four arms measured), so the offset was a per-take constant (walk right 28.5, left 22.3, Charleston left 5.9,
# right 17.0 deg, all four outward) that no later stage changed. The CMU radius is a one-axis hinge whose axis in the
# humerus frame is the same for both subjects: the take-dependence is the neutral's humeral twist alone, not the hinge.
# The pairing therefore pairs hinge to hinge as well as bone to bone: the free arm's rest upper arm is turned about its
# own shoulder-to-elbow axis (local' = local Q, everything below riding) by the angle that takes its bend direction onto
# the performer's hinge as the rest pair carries it into the upper arm's frame (T_ua_ref^-1 S_ua_ref n, n the whole
# take's hinge normal: source_elbow_hinge), solved jointly with the least turn-out that clears the body (arm_rest_pose:
# a turn after the rest was cleared moved the walk's right rest from +1.15 to -0.47 cm off the hips). The pairing axis
# (pairing_axes) reads the turned rest, so it is Q^-1 of the old one. The motion deltas still pair against the neutral,
# its upper arm swung onto the rest's aim (THE REST PAIR'S AIM, w36), and the facing is read on that swung humerus.
# Declined (the arm keeps today's rest, the reason recorded): no source hinge normal; fewer than FACING_MIN_SUPPORT
# frames bent past FACING_FLEX_MIN_DEG; a hinge fitted on half the take that misses the other half's bend direction by
# more than FACING_HOLDOUT_MAX_DEG (90th percentile); a neutral straighter than FACING_NEUTRAL_MIN_DEG (the CMU fit
# slides humerus twist into forearm roll near straight: the hand's own delta above); a target rest elbow with no plane;
# a carried normal within asin(FACING_MIN_SIN) of the upper arm's axis; a turn past FACING_MAX_DEG (the planes near
# antiparallel: the sign of the turn is not knowable).
# Replayed (the source pose rebuilt from the canon turned by the import's 90 deg yaw: its pairing axes within 0.11-0.22
# deg of the fitted ones; the target's FULL reference skeleton, 153 bones, as the editor runner reads it: a hierarchy
# cut to the fit's 56 bones drops the finger chains hand_axis needs): the turn walk left / right -19.36 / +31.04,
# Charleston -8.29 / +15.04 deg (turning the rest by it leaves 0.000 deg; by its opposite, twice it), the performer's
# hinge 18.7 / 12.5 / 13.4 / 11.0 deg out of the target arm's plane (out_of_plane_deg: what no turn about the upper
# arm can take up); the turn-out 21.5 / 21.75 / 20.5 / 20.5 deg (19.75 / 19.5 unfaced), the rest's gap measured on the
# retarget pose it ships on (review of 19027d1: not the reference pose) +1.16 / +1.02 / +1.08 / +1.02 cm where the
# same turn after the unfaced rest left -0.01 / -0.65 / +0.58 / +0.35. The elbow's bend direction against the performer's carried through the rest pair's chests,
# signed about the upper arm, mean over the frames bent past 30 deg on the stage as it ships: -17.1 / +31.7 / -11.3 /
# +13.2 deg -> +2.6 / +0.8 / -3.1 / -1.8. Twist helpers keep their bind reference, so a fitted helper's cap takes
# (retain - 1) x the turn, constant over the take (no rate added): with retain 0.19 / 0.21, +15.7 / -24.5 / +6.6 /
# -11.8 deg.
FACING_FLEX_MIN_DEG = 20.0
FACING_MIN_SUPPORT = 24
FACING_HOLDOUT_MAX_DEG = 15.0
FACING_NEUTRAL_MIN_DEG = 10.0
FACING_MIN_SIN = 0.5
FACING_MAX_DEG = 90.0
FACING_NO_HINGE = 'no_source_hinge'
FACING_WEAK = 'weak_support'
FACING_INCONSISTENT = 'inconsistent_hinge'
FACING_STRAIGHT_NEUTRAL = 'straight_neutral'
FACING_DEGENERATE = 'degenerate_target_hinge'
FACING_ALONG = 'transport_along_arm'
FACING_ANTIPARALLEL = 'antiparallel'
# review of 19027d1: the rest's own declines. FACING_NOT_CLEAR: no faced turn-out up to REST_MAX_DEG clears the body on
# the retarget pose while the unfaced rest does (the arm keeps the unfaced rest). FACING_COVERAGE: the source's keys do
# not cover its time grid (grid frames + 1), so the elbow and shoulder that pair with the bake by index would be
# declined after the rest was turned for them. FACING_NOT_ONE_TO_ONE: the upper arm's chain is not retargeted
# ONE_TO_ONE, the pairing the facing turn is derived for.
FACING_NOT_CLEAR = 'faced_not_clear'
FACING_COVERAGE = 'source_keys_short_of_grid'
FACING_NOT_ONE_TO_ONE = 'not_one_to_one'
# second review of 3b89fec: the facing is decided before anything later may decline the arm, and is never taken on a
# rest whose clearance cannot be read. FACING_UNMEASURED: no clearance read (no forearm or body capsule, or no station
# measured): today's rest, unfaced. FACING_NOT_DIRECT: the forearm or hand does not hang from the joint above it
# directly (a twist or wrist bone between): the elbow stage cannot play the performer's flexion on it (hinge_plane),
# so the arm keeps today's rest. FACED_WITHOUT_ELBOW: a faced arm whose elbow the stage then declined (the bake's grid
# not the source's, say): the run fails it (mocap_retarget_run.free_arm_check), since the rest was turned for that
# elbow. The fallback, and the reference every later verdict keeps to, is the rest the facing off ships (today's:
# free_arm_rest_locals, solved on the reference), never a second unfaced solve.
FACING_UNMEASURED = 'rest_unmeasured'
FACING_NOT_DIRECT = 'not_direct_parentage'
FACED_WITHOUT_ELBOW = 'faced_without_elbow'


def _hinge_support(dirs):
    """The evidence for a source hinge normal over dirs {frame: (u, f, R_upper)} (unit upper arm and forearm, the
    upper arm's rotation): 'frames' bent at least FACING_FLEX_MIN_DEG, and 'holdout_deg' the 90th percentile angle,
    over those frames of each half of the take (alternate frames), between the forearm's bend direction and the one
    the normal fitted on the other half predicts (None with fewer than 2 such frames)."""
    keys = sorted(dirs, key=int)
    bent = {k for k in keys if _vec_angle(dirs[k][0], dirs[k][1]) >= FACING_FLEX_MIN_DEG}
    halves = (keys[0::2], keys[1::2])
    errs = []
    for fit_on, test_on in (halves, halves[::-1]):
        tot = [0.0, 0.0, 0.0]
        for k in fit_on:
            u, f, r = dirs[k]
            c = acclaim.mat_vec(acclaim.transpose(r), _cross3(u, f))
            tot = [tot[i] + c[i] for i in range(3)]
        if _norm(tot) < 1e-12:
            continue
        n_local = [c / _norm(tot) for c in tot]
        for k in test_on:
            if k not in bent:
                continue
            u, f, r = dirs[k]
            n = acclaim.mat_vec(r, n_local)
            d = sum(n[i] * u[i] for i in range(3))
            n = [n[i] - d * u[i] for i in range(3)]
            e = sum(f[i] * u[i] for i in range(3))
            b = [f[i] - e * u[i] for i in range(3)]
            if _norm(n) < 1e-9 or _norm(b) < 1e-9:
                continue
            errs.append(_vec_angle(_cross3([c / _norm(n) for c in n], u), [c / _norm(b) for c in b]))
    errs.sort()
    return {'frames': len(bent), 'flex_min_deg': FACING_FLEX_MIN_DEG, 'holdout_frames': len(errs),
            'holdout_deg': round(errs[int(0.9 * (len(errs) - 1))], 4) if len(errs) >= 2 else None}


def source_facing(hinge, source_pose, parents, roles, side):
    """(the performer's hinge normal in component space on the source retarget pose, or None; record): hinge is
    source_elbow_hinge's record for that side, source_pose the source retarget pose {bone: (pos, rot)} (the take's
    neutral arm), parents / roles the source's (CMU_ROLES). record: {'normal_cs', 'neutral_flex_deg', 'support',
    'reason'} (FACING_* declines)."""
    rec = {'normal_cs': None, 'neutral_flex_deg': None, 'support': (hinge or {}).get('support'), 'reason': None}
    ua, la, tip = (roles.get(r + side) for r in PUSH_JOINT_ROLES)
    if not hinge or hinge.get('normal') is None or not (ua and la and tip) or ua not in source_pose:
        rec['reason'] = '%s: %s' % (FACING_NO_HINGE, (hinge or {}).get('reason') or 'no hinge normal read')
        return None, rec
    while tip is not None and parents.get(tip) != la:     # the forearm ends at the next joint (a CMU wrist)
        tip = parents.get(tip)
    sup = hinge.get('support') or {}
    u = [source_pose[la][0][i] - source_pose[ua][0][i] for i in range(3)]
    if tip in source_pose and _norm(u) > 1e-9:
        f = [source_pose[tip][0][i] - source_pose[la][0][i] for i in range(3)]
        if _norm(f) > 1e-9:
            rec['neutral_flex_deg'] = round(_vec_angle([c / _norm(u) for c in u], [c / _norm(f) for c in f]), 4)
    if hinge.get('flex') is None:
        rec['reason'] = '%s: %s' % (FACING_NO_HINGE, hinge.get('reason'))
    elif (sup.get('frames') or 0) < FACING_MIN_SUPPORT:
        rec['reason'] = '%s: %s frame(s) bent past %g deg, under %d' % (
            FACING_WEAK, sup.get('frames'), FACING_FLEX_MIN_DEG, FACING_MIN_SUPPORT)
    elif sup.get('holdout_deg') is None or sup['holdout_deg'] > FACING_HOLDOUT_MAX_DEG:
        rec['reason'] = '%s: half the take predicts the other half\'s bend to %s deg (over %g)' % (
            FACING_INCONSISTENT, sup.get('holdout_deg'), FACING_HOLDOUT_MAX_DEG)
    elif rec['neutral_flex_deg'] is None or rec['neutral_flex_deg'] < FACING_NEUTRAL_MIN_DEG:
        rec['reason'] = '%s: the neutral elbow bends %s deg (under %g)' % (
            FACING_STRAIGHT_NEUTRAL, rec['neutral_flex_deg'], FACING_NEUTRAL_MIN_DEG)
    if rec['reason']:
        return None, rec
    n = acclaim.mat_vec(_m(source_pose[ua][1]), hinge['normal'])
    rec['normal_cs'] = [c / _norm(n) for c in n]
    return rec['normal_cs'], rec


def facing_turn(frame, roles, side, normal_cs):
    """(turn deg or None, record): the turn about the upper arm's own oriented shoulder-to-elbow axis that takes the
    arm's bend direction (its forearm off the upper arm's line, in the upper arm's frame) onto the one the carried
    hinge normal normal_cs (component space) gives: atan2(u . (b x b'), b . b'), b' = (n square to u) x u. record:
    {'target_bend_sin', 'transport_sin', 'out_of_plane_deg' (the carried normal's angle out of the plane square to
    the upper arm, which the turn cannot answer: only its bearing is matched), 'reason'} (FACING_DEGENERATE: an arm
    with no plane, a zero-length upper arm or forearm included; FACING_ALONG, FACING_ANTIPARALLEL)."""
    ua, la, ha = (roles.get(r + side) for r in PUSH_JOINT_ROLES)
    rt = acclaim.transpose(_m(frame[ua][1]))
    u = acclaim.mat_vec(rt, [frame[la][0][i] - frame[ua][0][i] for i in range(3)])
    f = acclaim.mat_vec(rt, [frame[ha][0][i] - frame[la][0][i] for i in range(3)])
    rec = {'target_bend_sin': None, 'transport_sin': None, 'out_of_plane_deg': None, 'reason': None}
    if _norm(u) < 1e-9 or _norm(f) < 1e-9 or _norm(normal_cs) < 1e-9:
        rec['reason'] = '%s: a zero-length %s: no plane to turn' % (
            FACING_DEGENERATE, 'upper arm' if _norm(u) < 1e-9 else 'forearm' if _norm(f) < 1e-9 else 'hinge normal')
        return None, rec
    u = [c / _norm(u) for c in u]
    f = [c / _norm(f) for c in f]
    d = sum(f[i] * u[i] for i in range(3))
    b = [f[i] - d * u[i] for i in range(3)]
    n = acclaim.mat_vec(rt, [c / _norm(normal_cs) for c in normal_cs])
    e = sum(n[i] * u[i] for i in range(3))
    n = [n[i] - e * u[i] for i in range(3)]
    rec.update(target_bend_sin=round(_norm(b), 6), transport_sin=round(_norm(n), 6),
               out_of_plane_deg=round(math.degrees(math.asin(max(-1.0, min(1.0, abs(e))))), 6))
    if _norm(b) < math.sin(math.radians(ELBOW_HINGE_MIN_DEG)):
        rec['reason'] = '%s: the rest elbow bends under %g deg: no plane to turn' % (FACING_DEGENERATE,
                                                                                     ELBOW_HINGE_MIN_DEG)
        return None, rec
    if _norm(n) < FACING_MIN_SIN:
        rec['reason'] = '%s: the carried hinge normal is %.1f deg off the upper arm\'s axis' % (
            FACING_ALONG, math.degrees(math.asin(min(1.0, _norm(n)))))
        return None, rec
    b = [c / _norm(b) for c in b]
    want = _cross3([c / _norm(n) for c in n], u)
    deg = math.degrees(math.atan2(sum(u[i] * c for i, c in enumerate(_cross3(b, want))),
                                  sum(b[i] * want[i] for i in range(3))))
    if abs(deg) > FACING_MAX_DEG:
        rec['reason'] = '%s: the planes are %.1f deg apart (over %g)' % (FACING_ANTIPARALLEL, deg, FACING_MAX_DEG)
        return None, rec
    return deg, rec


def facing_turned(frame, parents, roles, side, deg):
    """frame with that side's upper arm (and all below it) turned deg about its shoulder-to-elbow axis through the
    shoulder: the upper arm's local times Q (about its own axis), every bone below keeping its local."""
    ua, la = roles['upperarm_' + side], roles['lowerarm_' + side]
    w = [frame[la][0][i] - frame[ua][0][i] for i in range(3)]
    rot = acclaim.matrix_from_quat(_axis_angle_q([c / _norm(w) for c in w], math.radians(deg)))
    return _turned_about(frame, _below(parents, ua, list(frame)), frame[ua][0], rot)


def sample_grid(reply):
    """{'frames', 'length_s'} of a 'sample' action's reply (the sequence's frame intervals and play length), or None
    for a reply without them."""
    if not isinstance(reply, dict) or reply.get('frames') is None or reply.get('length_s') is None:
        return None
    return {'frames': int(reply['frames']), 'length_s': float(reply['length_s'])}


def grid_covers(grid, n):
    """The n keys 0..n-1 cover a sample grid (sample_grid): one key per frame boundary, grid frames + 1. A grid not
    known is not covered."""
    return bool(grid) and int(grid['frames']) + 1 == int(n)


def readback_deg(got, want):
    """The angle (deg) between two [w, x, y, z] rotations, each made unit first: a key read back is compared as the
    rotation it is, whatever length the writer or the engine left it."""
    return acclaim.quat_between_deg(list(got), list(want))


def same_grid(a, b):
    """Two sample grids (sample_grid) are one time grid: as many frames over the same length (within half a frame).
    A grid not known is not the same."""
    if not a or not b or a['frames'] != b['frames']:
        return False
    return abs(a['length_s'] - b['length_s']) <= 0.5 * a['length_s'] / max(1, a['frames']) + 1e-9


SEGMENT_MIN_CM = 1e-6        # a humerus shorter than this has no direction


def _bone_axis(source, target, roles, s):
    """(the performer humerus' axis in the target upper arm's frame on one pair of poses, or None, why not)."""
    src = source_roles(roles)
    ua, su, sl = roles.get('upperarm_' + s), src.get('upperarm_' + s), src.get('lowerarm_' + s)
    if not (ua and su and sl) or ua not in target or su not in source or sl not in source:
        return None, 'a role missing on one side'
    d = [source[sl][0][i] - source[su][0][i] for i in range(3)]
    n = _norm(d)
    if n < SEGMENT_MIN_CM:
        return None, 'the source humerus has no length'
    return acclaim.mat_vec(acclaim.transpose(_m(target[ua][1])), [c / n for c in d]), None


def pairing_axes(source_pose, target_pose, roles, one_to_one):
    """{side: {'axis': unit vector or None, 'reason'}}: each performer humerus' axis (shoulder -> elbow joint) in the
    target upper arm's own frame, from the retarget's two poses (component space, {bone: (pos, rot)}). A ONE_TO_ONE
    chain plays T(k) = S(k) S_ref^-1 T_ref, so T(k)^-1 d_S(k) = T_ref^-1 d_S_ref on every frame: the axis is the
    pairing's, the same for any clip and any trim of it. one_to_one: the sides whose upper arm's chain is ONE_TO_ONE;
    on another the axis is not a constant and is not read."""
    out = {}
    for s in 'lr':
        if not roles.get('upperarm_' + s):
            continue
        if s not in one_to_one:
            out[s] = {'axis': None, 'reason': 'the upper arm\'s chain is not ONE_TO_ONE'}
            continue
        axis, why = _bone_axis(source_pose, target_pose, roles, s)
        out[s] = {'axis': axis, 'reason': why}
    return out


def axis_check(pairing, frames, source, roles):
    """pairing (pairing_axes) with the bake's reading of the same axis recorded beside each arm's (source_axes, when
    the source take is given): 'bake_off_deg' its mean's angle off the pairing's, 'bake_spread_deg' its spread. A
    record only: the axis played is the pairing's."""
    seen = source_axes(frames, source, roles) if source else {}
    out = {}
    for s, v in pairing.items():
        v, chk = dict(v), seen.get(s) or {}
        if v.get('axis') is not None and chk.get('axis') is not None:
            v['bake_off_deg'] = round(_vec_angle(v['axis'], chk['axis']), 4)
            v['bake_spread_deg'] = round(chk['spread_deg'], 4)
        elif chk:
            v['bake_reason'] = chk.get('reason')
        out[s] = v
    return out


def source_axes(frames, source, roles, keys=None):
    """{side: {'axis', 'spread_deg', 'frames', 'reason'}}: the same axis read off the bake against the source take,
    frame by frame (frames / source: {frame: {bone: (pos, rot)}}, component space): their mean and its largest angle
    off it, the check that the bake follows the pairing (0 on a ONE_TO_ONE chain). Frames where the humerus has no
    length are left out; no frames, or per-frame axes that cancel, give no axis and say why."""
    keys = [k for k in (keys or sorted(frames, key=int)) if k in frames and k in source]
    out = {}
    for s in 'lr':
        seen, why = [], 'no frame on both sides'
        for k in keys:
            v, why_k = _bone_axis(source[k], frames[k], roles, s)
            if v is None:
                why = why_k
            else:
                seen.append(v)
        if not seen:
            out[s] = {'axis': None, 'spread_deg': None, 'frames': 0, 'reason': why}
            continue
        mean = [sum(v[i] for v in seen) for i in range(3)]
        n = _norm(mean)
        if n < 1e-9 * len(seen):         # unit axes summing to nothing: no mean direction
            out[s] = {'axis': None, 'spread_deg': None, 'frames': len(seen), 'reason': 'the per-frame axes cancel'}
            continue
        mean = [c / n for c in mean]
        out[s] = {'axis': mean, 'spread_deg': max(_vec_angle(mean, v) for v in seen), 'frames': len(seen),
                  'reason': None}
    return out


def hinge_map(th, knee, depth):
    """The hinge's in-plane flexion (deg) for an input flexion th: th at or above the knee; below it eased onto
    [0, knee] with equal value and slope at the knee. depth (the arm's deepest pass through straight on the stage's
    input, >= 0): the cubic knee (a x^2 + b x^3), x = (th + depth) / (knee + depth), a + b = 1, 2a + 3b = r =
    (knee + depth) / knee, which reaches 0 with zero slope at -depth and holds there below it. Its curvature, which
    the forearm's speed squared turns into the hand's angular acceleration, is about half the exponential's (round 8:
    Aurora's 93_03 left elbow, 24 deg past straight at speed). Where that cubic would dip below 0 (r > 3: a pass more
    than twice the knee deep) or nothing passes straight, the exponential knee exp((th - knee) / knee), never 0."""
    if th >= knee:
        return th
    r = (knee + depth) / knee
    if depth <= 0.0 or r > 3.0:
        return knee * math.exp((th - knee) / knee)
    x = max(0.0, (th + depth) / (knee + depth))
    return knee * ((3.0 - r) * x * x + (r - 2.0) * x ** 3)


def twist_share(source_deg, target_deg):
    """The twist share w of one frame: sin(source flexion) / sin(target flexion), at most 1 (the target's sine no
    smaller than TWIST_MIN_SIN's)."""
    return min(1.0, abs(math.sin(math.radians(source_deg))) /
               max(abs(math.sin(math.radians(target_deg))), TWIST_MIN_SIN))


# The TWIST HAND-OFF (round 9, 07_01 walk: "the right shoulder swing back causes a large rotational movement on the
# shoulder pad"). Aurora's pad is skinned to shouler_helper (1275 vertices) and shouler_armor_helper (1107), children
# of upperarm_r that no clip of hers keys (0.04 deg over 191 clips): it is rigid on the upper arm and turns with all of
# its twist. Her clavicle holds the carry on the bake (0.0 deg range), so the shoulder's whole motion is the upper
# arm's. At each backswing end (frames 120-140, 244-264) the performer's humerus twists 36 deg in 0.17 s (310 deg/s)
# at a 13 deg elbow; the share is 1 there (the input elbow is as bent as the source's, 12-14 deg), so the round-7 bake
# twisted the pad 32 deg at 253 deg/s (range 38 deg over the take, against a 17.6 deg swing; her own Jog_Fwd: 11 deg
# at 81 deg/s). The elbow hinge then plays that elbow at 0.0-0.3 deg: the twist turns nothing but the hand's roll and
# what is rigid on the upper arm. A twist moves the hand by sin(elbow flexion) x the forearm, so where the played
# elbow is straighter than the source's, the upper arm keeps its twist at lever = sin(played target flexion) /
# sin(source flexion), at most 1 (the share's mirror: their product is min(a/b, b/a)), and the rest is handed to the
# forearm about the same axis in the upper arm's frame (forearm' = R(axis, the twist taken off) forearm): the forearm,
# hand and weapon keep their component rotation and place exactly, so the hand's travel, lift and jerk are the
# stage's without it. What changes is the elbow's bend plane against the untwisted upper arm, by the twist taken off x
# sin(played flexion), never more than a quarter of the source's own twist lever (lever x (1 - lever) <= 1/4). The
# played flexion is the hinge's output at alpha 1 (played_flexion); the lever is low-passed as the share is. The
# hand-off goes on last (after the corrections and the hinge). The push-out measures depths on the arm as it plays
# (an obstacle capsule on the other upper arm turns with it) but sets and aims its turns in the arm without it
# (_Push.plan_frame): the elbow's turn is set in the upper arm's frame, and set in the untwisted one its search ran
# a different path (the 07_01 sword arm's largest turn 24.2 -> 36.9 deg) for pieces the hand-off does not move. The lever is set before
# the alpha is known, so on each played frame it is raised to the lever of the elbow as it plays there (alpha, corrections, whip and hinge included), so the bound above holds on the pose that ships. The twist of
# a swing-twist split jumps by a full turn where the delta's swing passes a half turn, and a hand-off would play that
# jump: it fades out (smoothstep) between HANDOFF_SWING_DEG of the upper arm's swing off its carry (the walk: 18 deg).
HANDOFF_SWING_DEG = (90.0, 135.0)
# The HAND'S OWN DELTA (round 19, 07_01 walk: "the left handed weapon has a bit of jerky wobble to its motion"). Where
# the performer's elbow passes near straight (10-16 deg) the CMU fit cannot tell the humerus' twist from the forearm's
# roll, and it slides one into the other: on the left arm the humerus twists 427, -378, 341, -395, 368 deg/s (review
# frames 9, 23, 45, 56, 75 at 30 fps) and the wrist rolls -339, 334, -291, 331, -341 back, their sum 88, -44, 49, -64,
# 27; the right arm the same at 33 and 64 (-298 / 295, -168 / 201). The source hand's own turn in the chest frame
# carries none of it (one hump per swing), and a bake that plays every joint at 1 carries none either: the retarget
# copies each bone's component rotation, so the hand lands where the source's does. The stage plays the upper arm and
# the hand apart: the upper arm's own axis reads the twist about another axis (Grux's left, 50 deg off), the twist share
# plays it at w (0.09-1 there), the distal share plays the hand at alpha x e (0.26), so the hand's counter-roll undoes a
# twist the arm no longer makes. Grux's r2 bake turned hand_l on lowerarm_l at 89, 88, 76, 86, 89 deg/s on those frames
# (0.26 x the source wrist's 341, 340, 292, 333, 341), and his axe's world turn dipped mid-swing (135 -> 83 -> 133 deg/s,
# frames 21-25). So each hand plays its delta off the carry as the bake has it with its upper arm's twist taken out
# (rest = F^-1 Tw F H: H the hand's local, F the forearm's, Tw the upper arm's delta twist about the axis the bake twists
# it about, the performer's humerus axis where the own axis reads it), and its parent's played twist is taken back out
# of it (hand = F'^-1 Tw'^-1 F' carry rest^amount: F' the forearm as played before the hand-off, Tw' the twist factor
# the upper arm plays, own axis and share included, split as the bake's is). That last turn goes on outermost, after the
# carry aim and a push-out correction, so neither puts the twist back, and both turns fade out where the own axis does
# (HANDOFF_SWING_DEG: the split's half-turn singularity). The hand then turns with the arm's swing, the elbow and its own delta,
# never with a twist: a twist the performer's wrist undid stays undone at any share, and one it did not undo reaches
# the hand at the hand's own amount. Where nothing changes the twist (every amount 1, no share, no own axis read) the
# two cancel exactly: the bake's hand. The share still moves the hand as far as the source's (its place is the
# forearm's); only its turn is the hand's own. A rule on the hand (its turn on top, local = X C L), so the motion check
# and damp_whip take it out as they do the aim.


def twist_lever(source_deg, target_deg):
    """The twist hand-off's lever of one frame: sin(target flexion, as played) / sin(source flexion), at most 1 (the
    source's sine no smaller than TWIST_MIN_SIN's)."""
    return min(1.0, abs(math.sin(math.radians(target_deg))) /
               max(abs(math.sin(math.radians(source_deg))), TWIST_MIN_SIN))


def played_flexion(model, roles, side):
    """The elbow's flexion (deg) per frame of model.keys as the stage plays it at alpha 1: a hinge arm's in-plane
    flexion through hinge_map (set_rules first), any other arm's unsigned input flexion."""
    ua, la, ha = (roles.get(r + side) for r in PUSH_JOINT_ROLES)
    if la in model._hinge:
        _, _, knee, depth = model._hinge[la]
        return [hinge_map(model.flexion(k, la, _m(model.baked_q_m(k, la)))[0], knee, depth) for k in model.keys]
    return elbow_flexion(model.frames, model.keys, ua, la, ha)


def _reaxed(q, src, own, scale=1.0):
    """[w, x, y, z] q with its twist moved from unit axis src onto unit axis own: q = swing * twist(src, a) (the
    swing-twist split, twist first) becomes swing * twist(own, a) = q * C, C = twist(src, a)^-1 twist(own, a). The
    split is singular where the swing reaches a half turn: there w and the axial part both vanish and a is any angle
    (two deltas 0.00002 deg apart gave C 40 deg apart). Its sensitivity to q grows as 1 / cos(swing / 2) (1.4x at a
    90 deg swing, 2.6x at 135, unbounded at 180), the hand-off's case exactly, so C fades out as the hand-off does:
    q * C^x, x the smoothstep from 1 at HANDOFF_SWING_DEG[0] of swing to 0 at [1]; past it q is played as given;
    `scale` (0..1, a frame's ease: free_arm_ease) scales x.
    C^x is taken on C's own sign (_pow_q short=False). The quaternion C is continuous in q (a = 2 atan2(...) jumps
    by a full turn only where both half-angle factors change sign, which leaves their product as it was), but its w,
    cos^2(a/2) + sin^2(a/2) (src . own), goes through 0 when the axes are more than a right angle apart: the short
    way then flipped C^x to the other side, a half turn between two twists 0.02 deg apart (review of f41d6f2: src
    and own 120 deg apart, a 112.5 deg swing). Under a right angle w > 0 always and the two ways are the same, bit
    for bit: the cast's own axes are 3.6 to 55.4 deg off the performer's."""
    c = math.hypot(q[0], sum([q[i + 1] * src[i] for i in range(3)]))
    sw = math.degrees(2.0 * math.acos(min(1.0, c)))
    lo, hi = HANDOFF_SWING_DEG
    x = min(1.0, max(0.0, (hi - sw) / (hi - lo)))
    if x <= 0.0 or scale <= 0.0:
        return list(q)
    h = _twist_rad(q, src) / 2.0
    turn = _qmul([math.cos(h)] + [-v * math.sin(h) for v in src], [math.cos(h)] + [v * math.sin(h) for v in own])
    s = x * x * (3.0 - 2.0 * x)
    return _qmul(q, _pow_q(turn, s if scale >= 1.0 else s * scale, short=False))


def _reaxed_path_deg(q, src, own):
    """The whole turn (deg) _reaxed(q, src, own) puts on q at scale 1, along the path its scale follows: C^x on C's
    own sign, 2 atan2(|v|, w) x (0..360, not the matrix angle's 0..180); scale e takes e of it, so the turn given back
    at scale e is (1 - e) of this (free_arm_ease)."""
    c = math.hypot(q[0], sum(q[i + 1] * src[i] for i in range(3)))
    sw = math.degrees(2.0 * math.acos(min(1.0, c)))
    lo, hi = HANDOFF_SWING_DEG
    x = min(1.0, max(0.0, (hi - sw) / (hi - lo)))
    if x <= 0.0:
        return 0.0
    h = _twist_rad(q, src) / 2.0
    turn = _qmul([math.cos(h)] + [-v * math.sin(h) for v in src], [math.cos(h)] + [v * math.sin(h) for v in own])
    return math.degrees(2.0 * math.atan2(_norm(turn[1:]), turn[0])) * x * x * (3.0 - 2.0 * x)


def _rodrigues(axis, rad):
    return acclaim.matrix_from_quat(_axis_angle_q(axis, rad))


def _twist_rad(q, axis):
    """The twist angle (rad) of [w, x, y, z] q about the unit axis (the swing-twist split, twist applied first)."""
    return 2.0 * math.atan2(sum([q[i + 1] * axis[i] for i in range(3)]), q[0])


def body_axes(frame, chest, roles, up):
    """(lateral, forward) unit vectors in `chest`'s frame on one frame: lateral the left clavicle -> the right made
    square to `up` (chest frame), forward = lateral x up (the engine's component space: X forward, Y right, Z up)."""
    ct = acclaim.transpose(_m(frame[chest][1]))
    d = acclaim.mat_vec(ct, [frame[roles['clavicle_r']][0][i] - frame[roles['clavicle_l']][0][i] for i in range(3)])
    d = [d[i] - sum(d[j] * up[j] for j in range(3)) * up[i] for i in range(3)]
    lat = [c / _norm(d) for c in d]
    return lat, _cross3(lat, up)


def prop_azimuth(frame, chest, prop, up, lat, fwd):
    """(azimuth, elevation) deg of a held prop's grip -> far end in `chest`'s frame: azimuth 0 along forward, + toward
    the right; elevation against up."""
    near, far = (prop['a'], prop['b']) if _norm(prop['b']) >= _norm(prop['a']) else (prop['b'], prop['a'])
    pp, pr = frame[prop['bone']]
    ct = acclaim.transpose(_m(frame[chest][1]))
    v = acclaim.mat_vec(ct, acclaim.mat_vec(_m(pr), [far[i] - near[i] for i in range(3)]))
    n = _norm(v)
    v = [c / n for c in v]
    return (math.degrees(math.atan2(sum(v[i] * lat[i] for i in range(3)), sum(v[i] * fwd[i] for i in range(3)))),
            math.degrees(math.asin(max(-1.0, min(1.0, sum(v[i] * up[i] for i in range(3)))))))


def _mean_deg(angles):
    """The circular mean of angles (deg)."""
    return math.degrees(math.atan2(sum(math.sin(math.radians(a)) for a in angles),
                                   sum(math.cos(math.radians(a)) for a in angles)))


def carry_aim_turn(carry_frame, chest, parent, hand, props, roles, up, deg):
    """The carry aim: (Q [w, x, y, z] in the hand's parent's frame, record). On the carry (one frame of the arm at
x through the wrist so its held props' mean
    direction's azimuth moves `deg` toward the body's forward (never past it); hand' = Q hand in the parent's frame."""
    lat, fwd = body_axes(carry_frame, chest, roles, up)
    az = [prop_azimuth(carry_frame, chest, p, up, lat, fwd) for p in props]
    a0 = _mean_deg([a for a, _ in az])
    turn = min(deg, abs(a0)) if deg >= 0 else -deg          # deg < 0: that far away from forward
    ct = acclaim.transpose(_m(carry_frame[chest][1]))

    def q_for(sign):
        r = _rodrigues(up, math.radians(sign * turn))                      # chest frame
        par = acclaim.mat_mul(ct, _m(carry_frame[parent][1]))
        return acclaim.quat_from_matrix(acclaim.mat_mul(acclaim.mat_mul(acclaim.transpose(par), r), par))

    best = None
    for sign in (1.0, -1.0):
        q = q_for(sign)
        qm = acclaim.matrix_from_quat(q)
        fr = dict(carry_frame)
        hp, hr = carry_frame[hand]
        par = _m(carry_frame[parent][1])
        loc = acclaim.mat_mul(acclaim.transpose(par), _m(hr))
        nr = acclaim.mat_mul(par, acclaim.mat_mul(qm, loc))
        moved = acclaim.mat_mul(nr, acclaim.transpose(_m(hr)))
        for p in props:
            pp, prr = carry_frame[p['bone']]
            fr[p['bone']] = ([hp[i] + v for i, v in enumerate(acclaim.mat_vec(moved, [pp[j] - hp[j] for j in range(3)]))],
                             acclaim.mat_mul(moved, _m(prr)))
        a1 = _mean_deg([prop_azimuth(fr, chest, p, up, lat, fwd)[0] for p in props])
        key = abs(a1) if deg >= 0 else -abs(a1)
        if best is None or key < best[0]:
            best = (key, q, a1, fr)
    _, q, a1, fr = best
    el0 = sum(e for _, e in az) / len(az)
    el1 = sum(prop_azimuth(fr, chest, p, up, lat, fwd)[1] for p in props) / len(props)
    return q, {'deg': deg, 'turned_deg': round(turn, 4), 'azimuth_before_deg': round(a0, 4),
               'azimuth_after_deg': round(a1, 4), 'elevation_before_deg': round(el0, 4),
               'elevation_after_deg': round(el1, 4), 'props': [p['bone'] for p in props]}


def _arm_side(bone, parents, roles):
    """'l' or 'r': the arm whose clavicle the bone hangs from (the clavicle itself included), else None."""
    clav = {roles.get('clavicle_' + s): s for s in 'lr' if roles.get('clavicle_' + s)}
    b = bone
    while b is not None:
        if b in clav:
            return clav[b]
        b = parents.get(b)
    return None


def arm_alphas(alpha):
    """{'l': a, 'r': a}: one amount for both arms, or a per-arm dict (an arm not named keeps 1). Each arm's amount is
    a number or, an envelope, {frame: number} (frame keys as strings; a frame not named keeps 1)."""
    def one(a):
        return {str(k): float(v) for k, v in a.items()} if isinstance(a, dict) else float(a)
    if isinstance(alpha, dict):
        return {s: one(alpha.get(s, 1.0)) for s in 'lr'}
    return {s: float(alpha) for s in 'lr'}


def alpha_at(a, k):
    """An arm's amount at frame k: a number, or an envelope {frame: number} (string or int frame keys; a frame not
    in it: 1)."""
    if not isinstance(a, dict):
        return a
    v = a.get(str(k))
    if v is None:
        v = a.get(int(k), 1.0)
    return v


def _below_one(a):
    return any(v < 1.0 for v in a.values()) if isinstance(a, dict) else a < 1.0


class ArmSwing:
    """The bake's arms at any per-arm alpha. frames: {frame: {bone: (pos, rot)}} component space, sampled from the
    bake with each clavicle's parent and every arm bone; carry_local: {arm bone: local rot 3x3}, the target retarget
    pose's arm (the carry clip's first frame). Every other sampled bone below an arm bone (a weapon, a twist bone)
    rides its nearest arm ancestor rigidly, as it does when only the arm keys change; the rest is the bake's."""

    def __init__(self, frames, parents, roles, carry_local):
        self.keys = sorted(frames, key=int)
        self.frames, self.parents = frames, parents
        self.chains = [chain_bones(roles[a], roles[h], parents) for a, h in ARM_ROLES if roles.get(a) and roles.get(h)]
        self.arm = [b for c in self.chains for b in c]
        # the push-out's joints (#65 round 4): a correction turns the upper arm (and, as a second freedom, the
        # forearm) in its parent's frame: local' = C * local
        self.joint = {}
        for s in 'lr':
            for i, role in enumerate(PUSH_JOINT_ROLES):
                if roles.get(role + s) in self.arm:
                    self.joint[roles[role + s]] = (s, i)
        self.side = {b: _arm_side(b, parents, roles) for b in self.arm}
        self.root = {self.side[c[0]]: c[0] for c in self.chains if c}     # each arm's first written bone
        self.attitude, self._att = {}, {}
        self.distal = {}
        arm = set(self.arm)
        self.carry = {b: _m(carry_local[b]) for b in self.arm}
        self.t, self.dq, self.baked_q = {}, {}, {}
        for k in self.keys:
            fr = frames[k]
            for b in self.arm:
                pp, pr = fr[parents[b]]
                prt = acclaim.transpose(_m(pr))
                loc = acclaim.mat_mul(prt, _m(fr[b][1]))
                self.t[k, b] = acclaim.mat_vec(prt, [fr[b][0][i] - pp[i] for i in range(3)])
                self.dq[k, b] = acclaim.quat_from_matrix(acclaim.mat_mul(acclaim.transpose(self.carry[b]), loc))
                self.baked_q[k, b] = acclaim.quat_from_matrix(loc)
        for b in self.arm:      # each bone's delta sign-continuous over the take: alpha scales it without a snap
            for k, q in zip(self.keys, _continuous([self.dq[k, b] for k in self.keys])):
                self.dq[k, b] = q
        self.hang = {}
        for b in frames[self.keys[0]]:
            a = parents.get(b)
            while b not in arm and a is not None and a not in arm:
                a = parents.get(a)
            if b not in arm and a is not None:
                self.hang[b] = a
        self.rel = {}
        for k in self.keys:
            fr = frames[k]
            for b, a in self.hang.items():
                art = acclaim.transpose(_m(fr[a][1]))
                self.rel[k, b] = (acclaim.mat_vec(art, [fr[b][0][i] - fr[a][0][i] for i in range(3)]),
                                  acclaim.mat_mul(art, _m(fr[b][1])))

    def set_attitude(self, attitude):
        """The carry attitude turns {side: P [w, x, y, z]} (carry_attitude): each arm's root bone (its clavicle, the
        first bone the arm stage writes) becomes P * carry * delta^alpha, in its parent's (the chest's) frame. An arm
        with a turn is written at every alpha, 1 included; an arm without one is untouched."""
        self.attitude = {s: list(q) for s, q in attitude.items() if q is not None and s in self.root}
        self._att = {self.root[s]: acclaim.matrix_from_quat(q) for s, q in self.attitude.items()}

    # the joint rules (round 8, above the class): the elbow hinge {lowerarm: (hinge normal in the upper arm's frame,
    # hand)}, the twist share {upperarm: (lowerarm, {frame: w})} and the carry aim {hand: Q 3x3}; damp_whip turns
    # them off (rules False) while it splits the arm, and they go on top of its damped locals as on any other frame
    rules = True
    _hinge, _twist, _aim, _need, _handoff, _align = {}, {}, {}, frozenset(), {}, {}
    # a free arm's elbow (FREE_ELBOW): {lowerarm: {frame: in-plane flexion deg}} its hinge plays in place of hinge_map
    _elbow = {}
    # that elbow's out-of-plane bend {(frame, lowerarm): deg toward the hinge normal} (free_elbow_guard; a frame not
    # named: 0, in the plane)
    _elbow_out = {}
    # the own axis' ease {(frame, upper arm): 0..1} (free_arm_ease; a frame not named: 1, the full turn)
    _ease = {}
    # the hand's own delta (HANDOFF_SWING_DEG's neighbour above): {hand: (upper arm, forearm)} and {(frame, hand):
    # [w, x, y, z]} its delta off the carry with the upper arm's twist taken out, sign-continuous over the take
    _exch, _rest = {}, {}

    def hinge_plane(self, side, roles):
        """(the hinge normal in the upper arm's frame, the carry's flexion deg) of one arm, or (None, flexion) when
        its carry is straighter than ELBOW_HINGE_MIN_DEG or its hand does not hang from its forearm."""
        ua, la, ha = (roles.get(r + side) for r in PUSH_JOINT_ROLES)
        if not (ua in self.arm and la in self.arm and ha in self.arm) or self.parents[ha] != la \
                or self.parents[la] != ua:
            return None, None
        k = self.keys[0]
        u, f = self.t[k, la], acclaim.mat_vec(self.carry[la], self.t[k, ha])
        n = _cross3(u, f)
        flex = math.degrees(math.atan2(_norm(n), sum(a * b for a, b in zip(u, f))))
        if flex < ELBOW_HINGE_MIN_DEG:
            return None, flex
        return [c / _norm(n) for c in n], flex

    def set_rules(self, roles, hinge=(), twist=None, aim=None, lever=None, source_flex=None, align=None, elbow=None):
        """The joint rules: hinge, the sides whose elbow is a hinge (hinge_plane); elbow {side: {frame: deg}} a hinge
        whose in-plane flexion is these (a free arm's: the performer's own, FREE_ELBOW) instead of the input's
        through hinge_map (a frame not named: hinge_map's); twist {side: {frame: w}} the twist
        share; lever {side: {frame: l}} the twist hand-off (a frame not named: 1), raised on each played frame to
        twist_lever(source_flex {side: {frame: deg}}, the elbow as played there) where that is higher; aim {side: Q
        [w, x, y, z]} the carry aim turn of that arm's hand in its parent's frame; align {side: unit axis} the
        performer's humerus axis in that arm's upper arm frame (source_axes), read onto the upper arm's own (the
        upper arm's own axis, above). Every frame on which a rule changes an otherwise untouched arm (alpha 1, no
        turn) is touched."""
        self._hinge, self._twist, self._aim, self._handoff, self._align = {}, {}, {}, {}, {}
        self._elbow, self._elbow_out = {}, {}
        for s, axis in (align or {}).items():
            ua, la = roles.get('upperarm_' + s), roles.get('lowerarm_' + s)
            if axis is None or ua not in self.arm or ua in self._att or la not in self.arm or self.parents[la] != ua \
                    or _norm(self.t[self.keys[0], la]) < 1e-6 or _norm(axis) < 1e-9:
                continue                        # no own axis to read (a lower arm on its joint): none taken
            src, own = [c / _norm(axis) for c in axis], self._axis(self.keys[0], la)
            if _vec_angle(src, own) > ATTITUDE_EPS_DEG:
                self._align[ua] = (src, own)
        for s in hinge:
            n, carry_flex = self.hinge_plane(s, roles)
            if n is not None:
                la = roles['lowerarm_' + s]
                self._hinge[la] = (n, roles['hand_' + s], ELBOW_KNEE_DEG)
                # the knee: as wide as the arm's deepest pass through straight (the input's in-plane flexion at its
                # lowest), so the elbow eases toward straight over as much flexion as it would have gone past it,
                # and no wider than the carry's own bend (the carry stays the clip's)
                low = min(self.flexion(k, la, _m(self.baked_q_m(k, la)))[0] for k in self.keys)
                self._hinge[la] = (n, roles['hand_' + s],
                                   max(ELBOW_KNEE_DEG, min(-low, carry_flex)), max(0.0, -low))
        for s, by in (elbow or {}).items():
            n, _ = self.hinge_plane(s, roles)
            if n is not None and by:
                la = roles['lowerarm_' + s]
                self._hinge[la] = (n, roles['hand_' + s], ELBOW_KNEE_DEG, 0.0)
                self._elbow[la] = {str(k): float(v) for k, v in by.items()}
        for s in set(twist or {}) | set(lever or {}):
            ua, la = roles.get('upperarm_' + s), roles.get('lowerarm_' + s)
            if ua in self.arm and la in self.arm and self.parents[la] == ua \
                    and self.parents[ua] == roles.get('clavicle_' + s):
                w = {str(k): float(v) for k, v in ((twist or {}).get(s) or {}).items()}
                lev = {str(k): float(v) for k, v in ((lever or {}).get(s) or {}).items()}
                src = {str(k): float(v) for k, v in ((source_flex or {}).get(s) or {}).items()}
                hand = roles.get('hand_' + s)
                self._twist[ua] = (la, w, lev, src, hand if hand in self.arm and self.parents[hand] == la else None)
                if any(v < 1.0 for v in lev.values()):
                    self._handoff[la] = ua
        for s, q in (aim or {}).items():
            hand = roles.get('hand_' + s)
            # a turn the arithmetic leaves (an aim already at its forward) is none: the arm stays untouched
            if q is not None and hand in self.arm and self.parents[hand] == roles.get('lowerarm_' + s) \
                    and _norm(_q_rotvec(q)) > ATTITUDE_EPS_DEG:
                self._aim[roles['hand_' + s]] = acclaim.matrix_from_quat(q)
        self._exch, self._rest = {}, {}
        for s in 'lr':          # the hand's own delta: the bake's hand local with its upper arm's twist taken out
            ua, la, ha = (roles.get(r + s) for r in PUSH_JOINT_ROLES)
            if not (ua in self.arm and la in self.arm and ha in self.arm) or self.parents[ha] != la \
                    or self.parents[la] != ua or _norm(self.t[self.keys[0], la]) < 1e-6:
                continue
            rest = []
            for k in self.keys:
                ax = self._twist_axis(k, ua, la)
                f = self.baked_q_m(k, la)
                kb = acclaim.mat_mul(acclaim.mat_mul(acclaim.transpose(f),
                                                     _rodrigues(ax, _twist_rad(self.dq[k, ua], ax))), f)
                rest.append(acclaim.quat_from_matrix(acclaim.mat_mul(acclaim.transpose(self.carry[ha]),
                                                                     acclaim.mat_mul(kb, self.baked_q_m(k, ha)))))
            for k, q in zip(self.keys, _continuous(rest)):
                self._rest[k, ha] = q
            self._exch[ha] = (ua, la)
        need = set()
        for k in self.keys:
            for b in self._aim:
                need.add((self.side[b], k))
            for b, (src, own) in self._align.items():
                d = self.dq[k, b]
                if _norm(_q_rotvec(_qmul(_reaxed(d, src, own), _qconj(d)))) > 1e-9:
                    need.add((self.side[b], k))
            for b, (la, w, lev, _, _) in self._twist.items():
                if abs((w.get(k, 1.0) * lev.get(k, 1.0) - 1.0) * _twist_rad(self.dq[k, b], self._axis(k, la))) > 1e-12:
                    need.add((self.side[b], k))
            for b in self._hinge:
                if self._hinge_turn(k, b, _m(self.baked_q_m(k, b))) is not None:
                    need.add((self.side[b], k))
        self._need = frozenset(need)

    def baked_q_m(self, k, b):
        return acclaim.matrix_from_quat(self.baked_q[k, b])

    def own_axis_turn_deg(self, k, b, alpha=1.0):
        """The whole turn (deg) the own axis puts on upper arm b at frame k (_reaxed_path_deg of the delta _local
        reads it on), 0 where b has none."""
        if not (self.rules and b in self._align):
            return 0.0
        w = self._whip_at(self.side[b], k)
        if w is not None and w[0] == alpha and b in w[1]:
            loc = w[1][b]
        else:
            loc = acclaim.mat_mul(self.carry[b], acclaim.matrix_from_quat(
                _pow_q(self.dq[k, b], self._amount(b, alpha), short=False)))
        if b in self._att:
            loc = acclaim.mat_mul(self._att[b], loc)
        return _reaxed_path_deg(acclaim.quat_from_matrix(acclaim.mat_mul(acclaim.transpose(self.carry[b]), loc)),
                                *self._align[b])

    def _axis(self, k, child):
        t = self.t[k, child]
        n = _norm(t)
        return [c / n for c in t]

    def _hinge_turn(self, k, b, loc):
        """The hinge's turn (3x3, in the upper arm's frame: loc' = H loc) of forearm b's local `loc` at frame k, or
        None where the forearm is in its hinge plane at or above ELBOW_KNEE_DEG. The forearm's direction is taken
        into the plane (its out-of-plane bend dropped) at its in-plane flexion, compressed below the knee, by the
        shortest turn (the forearm's roll kept)."""
        th, nn = self.flexion(k, b, loc)
        _, hand, knee, depth = self._hinge[b]
        u = self._axis(k, b)
        t = self.t[k, hand]
        f = acclaim.mat_vec(loc, t)
        f = [c / _norm(f) for c in f]
        want, side = (self._elbow.get(b) or {}).get(k), 0.0
        if want is None:
            want = hinge_map(th, knee, depth)
        else:
            side = self._elbow_out.get((k, b), 0.0)
        v = _cross3(nn, u)
        w = math.radians(want)
        g = [math.cos(w) * u[i] + math.sin(w) * v[i] for i in range(3)]
        if side:                                # out of the plane by `side` deg, toward nn (free_elbow_guard)
            o = math.radians(side)
            g = [math.cos(o) * g[i] + math.sin(o) * nn[i] for i in range(3)]
        axis = _cross3(f, g)
        s, c = _norm(axis), sum([f[i] * g[i] for i in range(3)])
        ang = math.atan2(s, c)
        if ang < 1e-9:
            return None
        return _rodrigues([x / s for x in axis], ang)

    def flexion(self, k, b, loc):
        """(the signed in-plane flexion deg, the hinge normal made square to the upper arm) of forearm b's local
        `loc` at frame k (a hinge arm's): the forearm's angle off the upper arm's line about the normal, < 0 past
        straight."""
        n, hand = self._hinge[b][:2]
        u = self._axis(k, b)
        f = acclaim.mat_vec(loc, self.t[k, hand])
        d = sum([n[i] * u[i] for i in range(3)])
        nn = [n[i] - d * u[i] for i in range(3)]
        nn = [c / _norm(nn) for c in nn]
        v = _cross3(nn, u)
        return (math.degrees(math.atan2(sum([f[i] * v[i] for i in range(3)]), sum([f[i] * u[i] for i in range(3)]))),
                nn)

    # damp_whip's damped arm locals {side: {frame: (alpha, {bone: 3x3})}}, used at that alpha only. Each is the
    # damped carry * delta^alpha WITHOUT the carry attitude turn: the attitude goes on top of it here, exactly as on
    # an undamped frame, so the turn is the same constant inside a span, at its edges and outside it.
    whip = None
    # the held props' finish (finish_held_props): {hand bone: {frame: 3x3 turn in its forearm's frame}}, or None
    finish = None

    def _whip_at(self, side, k):
        return ((self.whip or {}).get(side) or {}).get(k)

    # the distal share {side: e} (_distal_share): an armed arm's elbow and wrist (its lowerarm and hand bones) at
    # alpha x e, its clavicle and upper arm at alpha; a side not in it: e = 1 (set in __init__, per model)

    def _amount(self, b, alpha):
        j = self.joint.get(b)
        return alpha * self.distal.get(self.side[b], 1.0) if j is not None and j[1] >= 1 else alpha

    # the twist hand-off plays on every frame the model gives (False: the arm without it, as the push-out plans its
    # elbow turns, which are set in the upper arm's frame)
    handoff = True

    def _lever_below_one(self, ua):
        return self._handoff.get(self._twist[ua][0]) == ua

    def _twist_now(self, k, b, alpha, swing=False):
        """Upper arm b's twist (rad) about its own axis in the delta it plays at frame k and this alpha (a damped
        local's: the delta it plays, on the delta track's side); swing: (twist, cos(half the delta's swing))."""
        amount = self._amount(b, alpha)
        q = _pow_q(self.dq[k, b], amount, short=False)
        w = self._whip_at(self.side[b], k)
        if w is not None and w[0] == alpha and b in w[1]:
            q = _near(acclaim.quat_from_matrix(acclaim.mat_mul(acclaim.transpose(self.carry[b]), w[1][b])), q)
        if self.rules and b in self._align:             # the delta's twist about the upper arm's own axis
            q = _reaxed(q, *self._align[b], scale=self._ease.get((k, b), 1.0))
        axis = self._axis(k, self._twist[b][0])
        tw = _twist_rad(q, axis)
        if not swing:
            return tw
        return tw, math.hypot(q[0], sum([q[i + 1] * axis[i] for i in range(3)]))

    def _handoff_rad(self, k, ua, alpha, corr, fore=None):
        """The twist the hand-off moves from upper arm ua to its forearm at frame k (rad): share x (1 - lever) x the
        twist, the lever raised to the elbow's as played here (fore: the forearm's local before the hand-off), faded
        out between HANDOFF_SWING_DEG where the swing-twist split nears its half-turn singularity."""
        la, share, lev, src, hand = self._twist[ua]
        lv = lev.get(k, 1.0)
        if lv >= 1.0:
            return 0.0
        if hand is not None and k in src:
            if fore is None:
                saved, self.handoff = self.handoff, False
                try:
                    fore = self._local(k, la, alpha, corr)
                finally:
                    self.handoff = saved
            f = acclaim.mat_vec(fore, self.t[k, hand])
            lv = max(lv, twist_lever(src[k], _vec_angle(self._axis(k, la), [c / _norm(f) for c in f])))
            if lv >= 1.0:
                return 0.0
        tw, c = self._twist_now(k, ua, alpha, swing=True)
        sw = math.degrees(2.0 * math.acos(min(1.0, c)))
        lo, hi = HANDOFF_SWING_DEG
        x = min(1.0, max(0.0, (hi - sw) / (hi - lo)))
        return share.get(k, 1.0) * (1.0 - lv) * tw * x * x * (3.0 - 2.0 * x)

    def _twist_axis(self, k, ua, la):
        """The axis the bake twists upper arm ua about at frame k (its frame): the performer's humerus axis where the
        own axis reads it, else the bone's own."""
        return self._align[ua][0] if ua in self._align else self._axis(k, la)

    def _hand_parts(self, k, b, alpha, amount, corr):
        """The hand's own delta (above the class) on hand b at frame k as two turns in the forearm's frame, (M, K),
        either None where it turns nothing: M = carry rest^amount (carry delta^amount)^-1 goes first on the hand's
        local, K = F'^-1 Tw'^-1 F' last (after the aim and a correction, so neither puts the twist back). F' is the
        forearm as played before the hand-off; Tw' the upper arm's played delta's twist factor, the same split as the
        bake's (rest): played delta = S Tw', S its swing in the split about the bake's twist axis, so where nothing
        changes the twist Tw' is the bake's own and K M = I exactly. Both fade out as the own axis does
        (HANDOFF_SWING_DEG), on the swing of the bake's delta and of the played one about that axis, where the split
        nears its half-turn singularity."""
        ua, la = self._exch[b]
        own, ax = self._axis(k, la), self._twist_axis(k, ua, la)
        q0 = _pow_q(self.dq[k, ua], self._amount(ua, alpha), short=False)
        w = self._whip_at(self.side[ua], k)
        if w is not None and w[0] == alpha and ua in w[1]:
            q0 = _near(acclaim.quat_from_matrix(acclaim.mat_mul(acclaim.transpose(self.carry[ua]), w[1][ua])), q0)
        lo, hi = HANDOFF_SWING_DEG
        s = 1.0
        for q in (self.dq[k, ua], q0):
            sw = math.degrees(2.0 * math.acos(min(1.0, math.hypot(q[0], sum([q[i + 1] * ax[i] for i in range(3)])))))
            x = min(1.0, max(0.0, (hi - sw) / (hi - lo)))
            s = min(s, x * x * (3.0 - 2.0 * x))
        if s <= 0.0:
            return None, None
        q2 = _reaxed(q0, *self._align[ua], scale=self._ease.get((k, ua), 1.0)) if ua in self._align else list(q0)
        if ua in self._twist:
            q2 = _qmul(q2, _axis_angle_q(own, (self._twist[ua][1].get(k, 1.0) - 1.0) * _twist_rad(q2, own)))
        tw = _qmul(_axis_angle_q(ax, _twist_rad(q0, ax)), _qmul(_qconj(q0), q2))      # S^-1 q2
        saved, self.handoff = self.handoff, False
        try:
            fore = self._local(k, la, alpha, corr)
        finally:
            self.handoff = saved
        kp = acclaim.mat_mul(acclaim.mat_mul(acclaim.transpose(fore), acclaim.transpose(acclaim.matrix_from_quat(tw))),
                             fore)
        old = acclaim.mat_mul(self.carry[b], acclaim.matrix_from_quat(_pow_q(self.dq[k, b], amount, short=False)))
        new = acclaim.mat_mul(self.carry[b], acclaim.matrix_from_quat(_pow_q(self._rest[k, b], amount, short=False)))
        def ident(t):
            return max(abs(t[i][j] - (1.0 if i == j else 0.0)) for i in range(3) for j in range(3)) < 1e-12
        out = []
        for t in (acclaim.mat_mul(new, acclaim.transpose(old)), kp):
            if s < 1.0:
                t = acclaim.matrix_from_quat(_pow_q(acclaim.quat_from_matrix(t), s))
            out.append(None if ident(t) else t)
        # K M = I with nothing between them (no aim, no correction): the bake's hand, no rule on it
        if None not in out and ident(acclaim.mat_mul(out[1], out[0])) and not (self.rules and b in self._aim) \
                and _corr_at(corr, k, self.joint.get(b)) is None:
            return None, None
        return tuple(out)

    # The locals' memo (a speed-up only: every number is the same with it or without it). _local is a pure function
    # of its arguments and the model's state; inside a memo() scope the state may not change except self.handoff and
    # the corrections, so a local is kept by (frame, bone, alpha exactly, handoff, the corrections it can read
    # exactly: _corr_key) and computed once. A scope is opened by frames_at and rotations around one call, and by the
    # push-out around one frame's solve (_Push._solve), where only its corrections move. None: no scope open.
    _memo = None

    @contextlib.contextmanager
    def memo(self):
        """A memo scope for _local (nested scopes share the outermost one). The caller promises no model state but
        handoff and the corrections changes inside it."""
        if self._memo is not None:
            yield
            return
        self._memo = {}
        try:
            yield
        finally:
            self._memo = None

    def _corr_sides(self, memo, b):
        """The sides whose corrections b's local can read: _corr_at on b, and on every bone its _local reaches (the
        hand's forearm via _hand_parts, the hand-off's forearm via _handoff_rad), closed over those links."""
        got = memo.get(('sides', b))
        if got is None:
            exch, twist, handoff = (getattr(self, n, None) or {} for n in ('_exch', '_twist', '_handoff'))
            seen, todo = set(), [b]
            while todo:
                x = todo.pop()
                if x in seen:
                    continue
                seen.add(x)
                todo.extend(exch.get(x) or ())
                if x in twist:
                    todo.append(twist[x][0])
                if x in handoff:
                    todo.append(handoff[x])
            got = memo[('sides', b)] = tuple(sorted({self.joint[x][0] for x in seen if x in self.joint}))
        return got

    def _corr_key(self, memo, corr, k, b):
        """The corrections b's local at frame k can read, exactly (repr: every float's own digits, -0.0 apart from
        0.0), as _corr_at reads them."""
        if not corr:
            return None
        sk = str(k)
        return tuple(repr((corr.get(s) or {}).get(sk)) for s in self._corr_sides(memo, b))

    def _local(self, k, b, alpha, corr=None, turns=None, parts=None):
        """_local_raw (below), through the memo where a scope is open (a call that collects turns or parts is never
        kept)."""
        memo = self._memo
        if memo is None or turns is not None or parts is not None:
            return self._local_raw(k, b, alpha, corr, turns, parts)
        key = (k, b, repr(alpha), self.handoff, self._corr_key(memo, corr, k, b))
        got = memo.get(key)
        if got is None:
            got = memo[key] = self._local_raw(k, b, alpha, corr)
        return got

    def _local_raw(self, k, b, alpha, corr=None, turns=None, parts=None):
        """b's local at frame k: carry * delta^amount (or damp_whip's), the carry attitude on the arm's root, the
        upper arm's own axis, the twist share and the carry aim, the push-out's correction, the elbow hinge, then the
        twist hand-off. turns (a dict): the rules' turn there, as X in the parent's frame with local = X (C L) (C the
        correction, L the local without rules), is put in it by bone. parts (a dict): the own axis' and the share's
        turns there (deg), apart."""
        w = self._whip_at(self.side[b], k)
        amount = self._amount(b, alpha)
        if w is not None and w[0] == alpha and b in w[1]:
            loc = w[1][b]
        else:
            loc = acclaim.mat_mul(self.carry[b], acclaim.matrix_from_quat(_pow_q(self.dq[k, b], amount, short=False)))
        if b in self._att:
            loc = acclaim.mat_mul(self._att[b], loc)
        rule, kp = None, None
        if self.rules and b in self._exch:
            # the hand's own delta, the hand's first rule (M) and its last (K): read off the undamped hand delta, on
            # top of the local the hand plays, damp_whip's included
            m, kp = self._hand_parts(k, b, alpha, amount, corr)
            if m is not None:
                loc = acclaim.mat_mul(m, loc)
                rule = m
        if self.rules and b in self._align:
            # the upper arm's own axis, first: carry * D -> carry * D' (D the delta it plays, damped or not; D' its
            # twist about the performer's humerus axis turned about its own)
            d = _reaxed(acclaim.quat_from_matrix(acclaim.mat_mul(acclaim.transpose(self.carry[b]), loc)),
                        *self._align[b], scale=self._ease.get((k, b), 1.0))
            new = acclaim.mat_mul(self.carry[b], acclaim.matrix_from_quat(d))
            rule = acclaim.mat_mul(new, acclaim.transpose(loc))
            loc = new
            if parts is not None:
                parts['align'] = _rot_angle(rule)
        if self.rules and b in self._twist:
            la, share = self._twist[b][:2]
            axis = self._axis(k, la)
            ang = (share.get(k, 1.0) - 1.0) * self._twist_now(k, b, alpha)
            if abs(ang) > 1e-12:
                new = acclaim.mat_mul(loc, _rodrigues(axis, ang))           # about the bone's own axis
                turn = acclaim.mat_mul(new, acclaim.transpose(loc))
                rule = turn if rule is None else acclaim.mat_mul(turn, rule)
                loc = new
                if parts is not None:
                    parts['share'] = abs(math.degrees(ang))
        if self.rules and b in self._aim:
            rule = self._aim[b] if rule is None else acclaim.mat_mul(self._aim[b], rule)
            loc = acclaim.mat_mul(self._aim[b], loc)
        c = _corr_at(corr, k, self.joint.get(b))
        if c is not None:
            cm = acclaim.matrix_from_quat(c)
            loc = acclaim.mat_mul(cm, loc)
            # the rules above went on under the correction: final = ... C R L, so the turn the motion check takes out
            # is C R C^-1 (what is left is C L, the push-out's own turn, reported on its frames)
            if rule is not None:
                rule = acclaim.mat_mul(acclaim.mat_mul(cm, rule), acclaim.transpose(cm))
        if kp is not None:              # the hand's own delta's K, outermost: nothing after it puts the twist back
            loc = acclaim.mat_mul(kp, loc)
            rule = kp if rule is None else acclaim.mat_mul(kp, rule)
        if self.rules and b in self._hinge:
            h = self._hinge_turn(k, b, loc)
            if h is not None:
                rule = h if rule is None else acclaim.mat_mul(h, rule)
                loc = acclaim.mat_mul(h, loc)
        if self.rules and self.handoff:
            # the twist hand-off, last: the upper arm gives up (1 - lever) of its shared twist about its own axis and
            # its forearm takes it back about the same axis (in the upper arm's frame), so the forearm and everything
            # below keep their component rotation whatever the corrections and the hinge did above
            ua = b if self._twist.get(b) and self._lever_below_one(b) else self._handoff.get(b)
            if ua is not None:
                la = self._twist[ua][0]
                ang = self._handoff_rad(k, ua, alpha, corr, None if b == ua else loc)
                if abs(ang) > 1e-12:
                    r = _rodrigues(self._axis(k, la), ang)
                    new = acclaim.mat_mul(loc, acclaim.transpose(r)) if b == ua else acclaim.mat_mul(r, loc)
                    turn = acclaim.mat_mul(new, acclaim.transpose(loc))
                    rule = turn if rule is None else acclaim.mat_mul(turn, rule)
                    loc = new
        fin = ((self.finish or {}).get(b) or {}).get(k)
        if fin is not None:
            # the held prop's finish (round 25, finish_held_props), outermost: a turn of the hand in its forearm's
            # frame on the arm as it ships; a rule, so the motion check takes it back out
            loc = acclaim.mat_mul(fin, loc)
            rule = fin if rule is None else acclaim.mat_mul(fin, rule)
        if turns is not None and rule is not None:
            turns[b] = acclaim.quat_from_matrix(rule)
        return loc

    def joint_turns(self, alpha, corr=None, whole_corr=False):
        """{bone: {frame: [w, x, y, z]}} each joint rule's turn C (local' = C local, in the bone's parent's frame) on
        every frame it acts at these alphas (the motion check takes them back out). whole_corr: corr is a turn the
        motion check knows exactly (a free arm's shoulder, THE SHOULDER PUSH) and is taken out with the rules: the
        joint's turn is then X = (C R C^-1) C = C R (local = X L), or C alone where no rule acts; otherwise (the
        push-out) C stays in the row, reported on its frames."""
        out = self._joint_turns(alpha, corr)
        if whole_corr and corr:
            bone = {j: b for b, j in self.joint.items()}
            for s, by in corr.items():
                for k in by:
                    for j in range(len(PUSH_JOINT_ROLES)):
                        c, b = _corr_at(corr, k, (s, j)), bone.get((s, j))
                        if c is None or b is None or _rot_angle(acclaim.matrix_from_quat(c)) < 1e-12:
                            continue
                        r = (out.get(b) or {}).get(str(k))
                        x = acclaim.matrix_from_quat(c) if r is None else \
                            acclaim.mat_mul(acclaim.matrix_from_quat(r), acclaim.matrix_from_quat(c))
                        out.setdefault(b, {})[str(k)] = acclaim.quat_from_matrix(x)
        return out

    def _joint_turns(self, alpha, corr=None):
        al = arm_alphas(alpha)
        out = {}
        if not self.rules:
            return out
        for k in self.keys:
            for b in (set(self._hinge) | set(self._twist) | set(self._aim) | set(self._handoff) | set(self._align)
                      | set(self._exch) | set(self.finish or {})):
                s = self.side[b]
                a = {x: alpha_at(al[x], k) for x in 'lr'}
                if not self._touched(a, corr, s, k):
                    continue
                got = {}
                self._local(k, b, a[s], corr, got)
                if b in got:
                    out.setdefault(b, {})[k] = got[b]
        return out

    def _touched(self, a, corr, side, k):
        w = self._whip_at(side, k)
        return (a[side] != 1.0 or side in self.attitude or (w is not None and w[0] == a[side])
                or self.distal.get(side, 1.0) != 1.0 or (self.rules and (side, k) in self._need)
                or any(_corr_at(corr, k, (side, j)) is not None for j in range(len(PUSH_JOINT_ROLES)))
                or any(k in by for b, by in (self.finish or {}).items() if self.side.get(b) == side))

    def frames_at(self, alpha, keys=None, corr=None):
        """{frame: {bone: (pos, rot)}}: the sampled bones with each arm at its alpha (one number, {'l', 'r'}, each a
        number or an envelope {frame: number}), on `keys` (default every frame); corr (push_out's corrections,
        {side: {frame: (upper arm quat, forearm quat)}}, [w, x, y, z] in each joint's parent frame) turns the upper
        arm and the forearm on top: local' = C * local. An arm at 1 with no correction on a frame and no carry
        attitude turn (set_attitude) is the bake's own, bit for bit."""
        tally('frames_at')
        al = arm_alphas(alpha)
        out = {}
        with self.memo():
            for k in (self.keys if keys is None else keys):
                a = {s: alpha_at(al[s], k) for s in 'lr'}
                touched = {s: self._touched(a, corr, s, k) for s in 'lr'}
                fr = dict(self.frames[k])
                for b in self.arm:
                    if not touched[self.side[b]]:
                        continue                    # the bake's own: bit for bit
                    pp, pr = fr[self.parents[b]]
                    fr[b] = ([pp[i] + v for i, v in enumerate(acclaim.mat_vec(pr, self.t[k, b]))],
                             acclaim.mat_mul(pr, self._local(k, b, a[self.side[b]], corr)))
                for b, h in self.hang.items():
                    if not touched[self.side[h]]:
                        continue
                    off, rot = self.rel[k, b]
                    pa, ra = fr[h]
                    fr[b] = ([pa[i] + v for i, v in enumerate(acclaim.mat_vec(ra, off))], acclaim.mat_mul(ra, rot))
                out[k] = fr
        return out

    def rotations(self, alpha, corr=None):
        """{arm bone: {frame: [w, x, y, z]}} local rotation keys of every arm whose alpha is below 1 or that has a
        correction anywhere (an untouched arm is not written; a written arm gets every frame): the first key on its
        baked key's hemisphere, each next on its predecessor's, so key interpolation never takes the long way
        between frames."""
        al = arm_alphas(alpha)
        out = {}
        for b in self.arm:
            s = self.side[b]
            if not (_below_one(al[s]) or (corr or {}).get(s) or s in self.attitude or (self.whip or {}).get(s)
                    or self.distal.get(s, 1.0) != 1.0 or (self.rules and any(x == s for x, _ in self._need))
                    or any(by and self.side.get(h) == s for h, by in (self.finish or {}).items())):
                continue
            prev = self.baked_q[self.keys[0], b]
            with self.memo():
                for k in self.keys:
                    prev = _near(acclaim.quat_from_matrix(self._local(k, b, alpha_at(al[s], k), corr)), prev)
                    out.setdefault(b, {})[int(k)] = prev
        return out


def _corr_at(corr, k, joint):
    """The correction quaternion of joint (side, 0 upper arm | 1 forearm) at frame k, or None."""
    if not corr or joint is None:
        return None
    c = (corr.get(joint[0]) or {}).get(str(k))
    return None if c is None else c[joint[1]]


def swing_props(profile, roles):
    """The weapons the arm swing keeps clear (#65): the profile's held props with the capsule the intake fitted to
    their own skinned vertices, each {'bone', 'side', 'a', 'b' (axis ends in the bone's frame), 'radius'}. A
    weapon* bone with nothing skinned to it is not a held prop, so it is not a weapon; a held prop without a fitted
    capsule (a profile from before the fit) is not used either."""
    side_of = {roles.get('hand_' + s): s for s in 'lr' if roles.get('hand_' + s)}
    out = []
    for p in profile.get('held_props') or []:
        cap = p.get('capsule')
        if cap and p.get('hand') in side_of:
            radii = [float(r) for r in cap['radii_cm']] if cap.get('radii_cm') else None
            secs = cap.get('sections')
            out.append({'bone': p['bone'], 'side': side_of[p['hand']], 'a': list(cap['a_local']),
                        'b': list(cap['b_local']), 'radius': float(cap['radius_cm']), 'radii': radii,
                        # the stations' flat cross-sections (#75): one per radius, else round stations
                        'sections': ([(float(s['width_cm']), float(s['thickness_cm']), list(s['width_axis_local']))
                                      for s in secs] if secs and radii and len(secs) == len(radii) else None)})
    return sorted(out, key=lambda p: p['bone'])


def prop_radii(prop):
    """The weapon's radius at each of its stations, end a to end b (held_props capsule radii_cm: a head wider than
    its haft); a weapon recorded with one radius has it at PROP_SAMPLES stations."""
    return prop.get('radii') or [prop['radius']] * PROP_SAMPLES


def _prop_axis(pos, rot, prop):
    return ([pos[i] + v for i, v in enumerate(acclaim.mat_vec(rot, prop['a']))],
            [pos[i] + v for i, v in enumerate(acclaim.mat_vec(rot, prop['b']))])


def prop_samples(pos, rot, prop):
    """The weapon's stations: evenly spaced points along its capsule's axis, end a to end b, from its bone at
    (pos, rot), one per radius in prop_radii."""
    a, b = _prop_axis(pos, rot, prop)
    n = len(prop_radii(prop))
    return [[a[i] + (b[i] - a[i]) * j / (n - 1) for i in range(3)] for j in range(n)]


def prop_end_points(bone_tq, props):
    """The weapon's extent at one sampled frame, for a camera to keep in frame besides the bones: each station's
    sphere (its point and radius) as its six extreme points along the world axes, so the station spheres' bounds are
    exact (the end stations' are the weapon's tips). bone_tq: {bone: {'t': [x, y, z], 'q': [w, x, y, z]}} (the
    'sample' action's reply)."""
    out = []
    for p in props:
        s = bone_tq.get(p['bone'])
        if s is None:
            continue
        for pt, r in zip(prop_samples(s['t'], acclaim.matrix_from_quat(s['q']), p), prop_radii(p)):
            for k in range(3):
                for sign in (-1.0, 1.0):
                    q = list(pt)
                    q[k] += sign * r
                    out.append(q)
    return out


def _radius_at(prop, t):
    """The weapon's radius at fraction t of its axis (a to b), linear between stations."""
    radii = prop_radii(prop)
    x = max(0.0, min(1.0, t)) * (len(radii) - 1)
    j = min(len(radii) - 2, int(x))
    return radii[j] + (radii[j + 1] - radii[j]) * (x - j)


def swing_capsules(profile):
    """The profile's capsules (the dynamics colliders the strap clearance places), each as (name, carrying bone,
    centre and half axis in that bone's frame, radius). A shape on the same bone at the same placement as a larger
    one (the shrunk rest copy of a body capsule) is inside it and dropped. The dynamics colliders on the hands
    (collider_autofit HAND_ROLE, and any rest copy of one) are not among them: an arm's hand is arm_parts' piece, and
    a weapon was never kept off the other hand (a two-handed grip holds it there)."""
    roles = profile.get('roles') or {}
    hands = {roles.get('hand_' + s) for s in 'lr'} - {None}
    best = {}
    for s in (profile.get('colliders') or {}).get('shapes', []):
        if s.get('type') != 'capsule' or 'local' not in s or s.get('owner') in hands:
            continue
        loc = s['local']
        x, y, z, w = loc['rotation_xyzw']
        half = acclaim.mat_vec(acclaim.matrix_from_quat([w, x, y, z]), [0.0, 0.0, loc['length_cm'] / 2.0])
        key = (s['owner'], tuple(round(v, 3) for v in loc['translation']), tuple(round(v, 3) for v in half))
        if key not in best or loc['radius_cm'] > best[key][4]:
            best[key] = (s['name'], s['owner'], list(loc['translation']), half, loc['radius_cm'])
    return sorted(best.values())


# _seg_dist and _seg_closest are written out by hand (hot: the push-out's every probe): sum() over the same items in
# the same order as the generator form, so bit for bit the same numbers (acclaim.mat_mul).
def _seg_dist(p, a, b):
    a0, a1, a2 = a[0], a[1], a[2]
    d0, d1, d2 = b[0] - a0, b[1] - a1, b[2] - a2
    n = sum((d0 * d0, d1 * d1, d2 * d2))
    t = 0.0 if n < 1e-18 else max(0.0, min(1.0, sum(((p[0] - a0) * d0, (p[1] - a1) * d1, (p[2] - a2) * d2)) / n))
    return math.dist(p, [a0 + t * d0, a1 + t * d1, a2 + t * d2])


def seg_seg_dist(p0, p1, q0, q1):
    """The closest distance between segments p0-p1 and q0-q1 (Ericson, Real-Time Collision Detection 5.1.9)."""
    d1 = [p1[i] - p0[i] for i in range(3)]
    d2 = [q1[i] - q0[i] for i in range(3)]
    r = [p0[i] - q0[i] for i in range(3)]
    dot = lambda u, v: sum(x * y for x, y in zip(u, v))       # noqa: E731
    a, e, f = dot(d1, d1), dot(d2, d2), dot(d2, r)
    if a < 1e-12 and e < 1e-12:
        return math.dist(p0, q0)
    if a < 1e-12:
        s, t = 0.0, max(0.0, min(1.0, f / e))
    else:
        c = dot(d1, r)
        if e < 1e-12:
            s, t = max(0.0, min(1.0, -c / a)), 0.0
        else:
            b = dot(d1, d2)
            den = a * e - b * b
            s = max(0.0, min(1.0, (b * f - c * e) / den)) if den > 1e-12 else 0.0
            t = (b * s + f) / e
            if t < 0.0:
                s, t = max(0.0, min(1.0, -c / a)), 0.0
            elif t > 1.0:
                s, t = max(0.0, min(1.0, (b - c) / a)), 1.0
    return math.dist([p0[i] + d1[i] * s for i in range(3)], [q0[i] + d2[i] * t for i in range(3)])


def capsule_sides(capsules, parents, roles):
    """{capsule name: 'l' / 'r' (on that arm) or None (the body)}."""
    return {c[0]: _arm_side(c[1], parents, roles) for c in capsules}


def _seg_closest(p, a, b):
    a0, a1, a2 = a[0], a[1], a[2]
    d0, d1, d2 = b[0] - a0, b[1] - a1, b[2] - a2
    n = sum((d0 * d0, d1 * d1, d2 * d2))
    t = 0.0 if n < 1e-18 else max(0.0, min(1.0, sum(((p[0] - a0) * d0, (p[1] - a1) * d1, (p[2] - a2) * d2)) / n))
    return [a0 + t * d0, a1 + t * d1, a2 + t * d2]


def _section_frames(prop):
    """Per station of a weapon with sections (#75): (width radius, thickness radius, thickness axis in the bone's
    frame); None for round stations. The thickness axis is the weapon's axis x the width axis."""
    secs = prop.get('sections')
    if not secs:
        return None
    ax = [prop['b'][i] - prop['a'][i] for i in range(3)]
    n = math.sqrt(sum(c * c for c in ax))
    ax = [c / n for c in ax] if n > 1e-9 else [0.0, 0.0, 1.0]
    out = []
    for rw, rt, u in secs:
        w = [ax[1] * u[2] - ax[2] * u[1], ax[2] * u[0] - ax[0] * u[2], ax[0] * u[1] - ax[1] * u[0]]
        m = math.sqrt(sum(c * c for c in w))
        out.append((rw, rt, [c / m for c in w] if m > 1e-9 else None))
    return out


def section_reach(rw, rt, w, n):
    """How far a flat station reaches along the unit direction n (#75): the support of an ellipsoid with radius rw
    across the blade and along the weapon, rt through its thickness (unit axis w): sqrt(rw^2 (1 - (n.w)^2) +
    rt^2 (n.w)^2). Round (rw == rt, or no axis): rw."""
    if w is None:
        return rw
    c = max(-1.0, min(1.0, sum(x * y for x, y in zip(w, n))))
    return math.sqrt(rw * rw * (1.0 - c * c) + rt * rt * c * c)


def swing_clearance(frames, parents, roles, capsules, props, floor_z=0.0):
    """{(weapon bone, station, capsule or 'floor', frame): cm}: each station along each weapon's capsule axis, its
    distance outside each capsule not on the weapon's own arm, minus the weapon's reach there (negative: the
    weapon's surface inside), and its height above the floor minus that reach. A round station reaches its radius
    every way (a sphere). A station with a section (#75: a flat blade) is an ellipsoid, its width radius across the
    blade and along the weapon, its thickness radius through the blade, and reaches section_reach along n, the unit
    direction from the station to its closest point q on the capsule's axis segment. That is a lower bound on the
    true gap, never above it: q is the projection of the station's centre p onto the convex segment, so every axis
    point s has (s - p).n >= |q - p|, and no ellipsoid point lies further than section_reach along n; the bound is
    exact for a round station and whenever the closest pair lies along n, and short of the truth by at most
    t^2 / (2 (|q - p| - reach)) otherwise, t the reach's offset across n. Against the floor (n = -z) it is exact.
    frames: {frame: {bone: (pos, rot)}} with every weapon bone and every capsule's bone."""
    tally('swing_clearance')
    out = {}
    side = capsule_sides(capsules, parents, roles)
    sections = [_section_frames(w) for w in props]     # each weapon's, the same on every frame
    for k, fr in frames.items():
        placed = []
        for name, host, centre, half, radius in capsules:
            if host not in fr:
                raise KeyError('capsule %s: its bone %s not sampled' % (name, host))
            p, r = fr[host]
            c = [p[i] + v for i, v in enumerate(acclaim.mat_vec(r, centre))]
            h = acclaim.mat_vec(r, half)
            placed.append((name, [c[i] - h[i] for i in range(3)], [c[i] + h[i] for i in range(3)], radius))
        for w, secs in zip(props, sections):
            pos, rot = fr[w['bone']]
            for j, (pw, rw) in enumerate(zip(prop_samples(pos, rot, w), prop_radii(w))):
                if secs is None:
                    out[w['bone'], j, 'floor', k] = pw[2] - floor_z - rw
                    for name, a, b, radius in placed:
                        if side[name] == w['side']:
                            continue            # a weapon cannot clear its own forearm: it is held by it
                        out[w['bone'], j, name, k] = _seg_dist(pw, a, b) - radius - rw
                    continue
                sw, st, wl = secs[j]
                ww = None if wl is None else acclaim.mat_vec(rot, wl)
                out[w['bone'], j, 'floor', k] = pw[2] - floor_z - section_reach(sw, st, ww, [0.0, 0.0, -1.0])
                for name, a, b, radius in placed:
                    if side[name] == w['side']:
                        continue
                    q = _seg_closest(pw, a, b)
                    d = math.dist(pw, q)
                    reach = sw if d < 1e-9 else section_reach(sw, st, ww, [(q[i] - pw[i]) / d for i in range(3)])
                    out[w['bone'], j, name, k] = d - radius - reach
    return out


def weapon_gap(frames, props):
    """Weapon against weapon (measured, not gated): over the frames, the closest surface distance between any two
    weapons, each station's sphere of one against the other's axis at its radius there (linear between stations),
    both ways, {'cm', 'pair', 'frame'}; None with fewer than two weapons."""
    def gap(p, q, fr):
        b0, b1 = _prop_axis(*fr[q['bone']], q)
        ab = [b1[i] - b0[i] for i in range(3)]
        n = sum(c * c for c in ab)
        best = None
        for pt, r in zip(prop_samples(*fr[p['bone']], p), prop_radii(p)):
            t = 0.0 if n < 1e-18 else max(0.0, min(1.0, sum((pt[i] - b0[i]) * ab[i] for i in range(3)) / n))
            d = math.dist(pt, [b0[i] + t * ab[i] for i in range(3)]) - r - _radius_at(q, t)
            best = d if best is None else min(best, d)
        return best

    best = None
    for k, fr in frames.items():
        for i, p in enumerate(props):
            for q in props[i + 1:]:
                d = min(gap(p, q, fr), gap(q, p, fr))
                if best is None or d < best[0]:
                    best = (d, [p['bone'], q['bone']], int(k))
    return None if best is None else {'cm': round(best[0], 4), 'pair': best[1], 'frame': best[2]}


def principal_range(pts):
    """The extent of a point set along its principal axis (the eigenvector of the 3x3 covariance with the largest
    eigenvalue, by Jacobi rotations: exact for any spread, no seed to get stuck on): max minus min projection, cm.
    0 for a point that does not move. Two near-equal top eigenvalues make the axis (so the range) unstable: the
    caller sees it only through the value."""
    n = len(pts)
    mean = [sum(p[i] for p in pts) / n for i in range(3)]
    d = [[p[i] - mean[i] for i in range(3)] for p in pts]
    a = [[sum(v[i] * v[j] for v in d) / n for j in range(3)] for i in range(3)]
    if a[0][0] + a[1][1] + a[2][2] < 1e-12:
        return 0.0
    vec = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]      # columns: the eigenvectors
    for _ in range(50):
        off = max(abs(a[0][1]), abs(a[0][2]), abs(a[1][2]))
        if off < 1e-15 * max(abs(a[i][i]) for i in range(3)):
            break
        for p, q in ((0, 1), (0, 2), (1, 2)):
            if abs(a[p][q]) < 1e-300:
                continue
            theta = 0.5 * math.atan2(2.0 * a[p][q], a[q][q] - a[p][p])
            c, s = math.cos(theta), math.sin(theta)
            for k in range(3):                                   # a <- J^T a J, J the (p, q) rotation
                akp, akq = a[k][p], a[k][q]
                a[k][p], a[k][q] = c * akp - s * akq, s * akp + c * akq
            for k in range(3):
                apk, aqk = a[p][k], a[q][k]
                a[p][k], a[q][k] = c * apk - s * aqk, s * apk + c * aqk
            for k in range(3):
                vkp, vkq = vec[k][p], vec[k][q]
                vec[k][p], vec[k][q] = c * vkp - s * vkq, s * vkp + c * vkq
    top = max(range(3), key=lambda i: a[i][i])
    axis = [vec[k][top] for k in range(3)]
    proj = [sum(u[i] * axis[i] for i in range(3)) for u in d]
    return max(proj) - min(proj)


def swing_travel(frames, parents, roles, points):
    """{point: cm}: each point's TRAVEL relative to the chest, the parent of the clavicle of the arm it hangs from
    (both sides' arm rotations are measured in that frame, so the carry pose alone travels 0)."""
    out = {}
    for w in points:
        s = _arm_side(w, parents, roles)
        chest = parents[roles['clavicle_' + s]] if s else _role(roles, 'spine_last')
        rel = []
        for k in sorted(frames, key=int):
            cp, cr = frames[k][chest]
            rel.append(acclaim.mat_vec(acclaim.transpose(_m(cr)), [frames[k][w][0][i] - cp[i] for i in range(3)]))
        out[w] = principal_range(rel)
    return out


def lift_axis(frames, chest):
    """World up (+Z) as `chest` sees it, averaged over the frames: the unit mean of each frame's up in the chest's
    frame (a turn about up leaves it alone). A chest whose up averages out (upside down half the take): its first
    frame's."""
    keys = sorted(frames, key=int)
    u = [sum(frames[k][chest][1][2][i] for k in keys) for i in range(3)]
    n = math.sqrt(sum(c * c for c in u))
    if n < 1e-9:
        u = [frames[keys[0]][chest][1][2][i] for i in range(3)]
        n = math.sqrt(sum(c * c for c in u))
    return [c / n for c in u]


def lift_elevations(frames, chest, shoulder, point, axis):
    """The elevation (deg) of `point` seen from `shoulder` on each frame (sorted): the direction shoulder -> point
    relative to `chest` in the chest's frame, against `axis` (lift_axis). point: (bone, offset in the bone's frame)."""
    bone, off = point
    out = []
    for k in sorted(frames, key=int):
        fr = frames[k]
        ct = acclaim.transpose(_m(fr[chest][1]))
        bp, br = fr[bone]
        p = [bp[i] + v for i, v in enumerate(acclaim.mat_vec(br, off))]
        d = acclaim.mat_vec(ct, [p[i] - fr[shoulder][0][i] for i in range(3)])
        n = math.sqrt(sum(c * c for c in d))
        s = 0.0 if n < 1e-9 else sum(d[i] * axis[i] for i in range(3)) / n
        out.append(math.degrees(math.asin(max(-1.0, min(1.0, s)))))
    return out


def lift_points(roles, side, props=()):
    """{name: (bone, offset)} the lift measures on one arm (above the section): its hand and the far end of each held
    prop on that side (the capsule end further from the grip)."""
    out = {'hand': (roles['hand_' + side], [0.0, 0.0, 0.0])}
    for p in props:
        if p['side'] == side:
            far = p['b'] if _norm(p['b']) >= _norm(p['a']) else p['a']
            out[p['bone']] = (p['bone'], list(far))
    return out


def source_hand_lift(frames, parents, roles, neutral):
    """{'l': deg, 'r': deg}: each source hand's LIFT (above the section): the most its elevation seen from its
    shoulder rises above the `neutral` frame's (the frame the carry pose is paired with), relative to its chest."""
    out = {}
    keys = sorted(frames, key=int)
    for s in 'lr':
        if not roles.get('hand_' + s) or not roles.get('clavicle_' + s) or not roles.get('upperarm_' + s):
            continue
        chest = parents[roles['clavicle_' + s]]
        h = lift_elevations(frames, chest, roles['upperarm_' + s], (roles['hand_' + s], [0.0, 0.0, 0.0]),
                            lift_axis(frames, chest))
        out[s] = max(h) - h[[int(k) for k in keys].index(int(neutral))]
    return out


def component_rot(local_q, parents, bone):
    """A bone's component-space rotation (3x3) from local rotations [w, x, y, z] of it and every ancestor."""
    chain = []
    b = bone
    while b is not None:
        chain.append(b)
        b = parents.get(b)
    r = [list(x) for x in _I3M]
    for b in reversed(chain):
        r = acclaim.mat_mul(r, acclaim.matrix_from_quat(local_q[b]))
    return r


_I3M = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


def carry_attitude(chest, carry_chest_rot, retarget_chest_rot):
    """The carry's attitude to gravity (round 4): the turn P (chest frame, [w, x, y, z]) that brings world up as the
    carry clip's chest sees it (on the carry pose's frame: carry_chest_rot, component 3x3) onto world up as the
    target RETARGET POSE's chest sees it (retarget_chest_rot, component 3x3: the pose the carry is paired with), the
    least turn between the two (its axis square to both ups: tilt only, no heading). It is the posture difference
    between the carry clip and the retarget pose (Grux's hunched idle against a chest swung onto the source's upright
    rest), one constant per character per arm and independent of the take: the retargeter plays the performer's own
    chest motion (a lean, a sway) on top of the retarget pose, and the arm keeps it. The arm's root bone turned by P
    in the chest's frame holds the carry at the carry clip's attitude to world up in the retarget pose. Returns (P,
    or None when it turns less than ATTITUDE_EPS_DEG, record)."""
    u_c = [carry_chest_rot[2][i] for i in range(3)]
    u_t = [retarget_chest_rot[2][i] for i in range(3)]
    cr = [u_c[1] * u_t[2] - u_c[2] * u_t[1], u_c[2] * u_t[0] - u_c[0] * u_t[2], u_c[0] * u_t[1] - u_c[1] * u_t[0]]
    sn, cs = math.sqrt(sum(c * c for c in cr)), sum(a * b for a, b in zip(u_c, u_t))
    ang = math.atan2(sn, cs)
    rec = {'chest': chest, 'deg': round(math.degrees(ang), 4), 'carry_up': [round(c, 6) for c in u_c],
           'retarget_up': [round(c, 6) for c in u_t]}
    if math.degrees(ang) < ATTITUDE_EPS_DEG:
        return None, dict(rec, q=None)
    if sn < 1e-12:
        raise ValueError('the retarget pose\'s chest is upside down against the carry clip\'s: no least turn')
    h = math.sin(ang / 2.0) / sn
    q = [math.cos(ang / 2.0), cr[0] * h, cr[1] * h, cr[2] * h]
    return q, dict(rec, q=q)


def _lift_up(frames, m):
    """(lift: the largest rise above its carry elevation over the arm's points, deg; the point that sets it; its
    elevations) of one arm (m: a model.lift entry)."""
    best = None
    for name, pt in sorted(m['points'].items()):
        h = lift_elevations(frames, m['chest'], m['shoulder'], pt, m['axis'])
        up = max(h) - m['carry_deg'][name]
        if best is None or up > best[0]:
            best = (up, name, h)
    return best


def lift_check(frames, lift, tol_deg=SWING_EPS_CM):
    """The lift row on a set of frames (the written bake, or a plan): per arm in `lift` ({side: {'chest',
    'shoulder', 'points', 'axis', 'carry_deg', 'bound_deg'}}, arm_swing's model.lift), the arm's lift above its carry
    against the bound (+ tol_deg, + the lift the push-out added on top of the arm at its alpha, m['push_deg'] when
    arm_swing has recorded it), the point that sets it, and that point's elevation range and mean above its carry
    beside it (reported). {side: {'lift_deg', 'point', 'bound_deg', 'push_deg', 'range_deg', 'mean_above_carry_deg',
    'passed'}}."""
    out = {}
    for s, m in sorted(lift.items()):
        up, name, h = _lift_up(frames, m)
        push = m.get('push_deg', 0.0)
        out[s] = {'lift_deg': round(up, 4), 'point': name, 'bound_deg': round(m['bound_deg'], 4),
                  'push_deg': round(push, 4), 'range_deg': round(max(h) - min(h), 4),
                  'mean_above_carry_deg': round(sum(h) / len(h) - m['carry_deg'][name], 4),
                  'passed': up <= m['bound_deg'] + push + tol_deg}
    return out


def hand_tip(parents, hand):
    """The hand's middle finger's first bone (the hand capsule's far end), or None."""
    tips = sorted(b for b, p in parents.items() if p == hand and b.lower().startswith('middle'))
    return tips[0] if tips else None


def hand_axis_bones(parents, hand, exclude=()):
    """The knuckle of each finger chain under the hand, by hierarchy (no names): every path from the hand down to a
    leaf (not through `exclude`, a held prop's bones) at least two bones long (a lone bone under the hand is a socket,
    such as an empty weapon bone, not a finger), and on it the third joint from its leaf (the proximal phalanx of a
    three-phalanx finger, under a metacarpal or straight off the hand), or the path's first joint when it is
    shorter. Sorted."""
    kids = {}
    for b, p in parents.items():
        kids.setdefault(p, []).append(b)
    skip = set(exclude)
    out = set()
    stack = [[c] for c in kids.get(hand, []) if c not in skip]
    while stack:
        path = stack.pop()
        nxt = [c for c in kids.get(path[-1], []) if c not in skip]
        if not nxt and len(path) >= 2:
            out.add(path[max(0, len(path) - 3)])
        stack.extend(path + [c] for c in nxt)
    return sorted(out)


def hand_axis(frame, parents, hand, exclude=()):
    """(unit vector, [knuckle bones used]): the hand's long axis in `frame`, the mean direction from the hand to its
    finger chains' knuckles (hand_axis_bones), the one nearest the hand (the thumb, which starts by the wrist) left
    out when there are three or more; None when the hand has no finger chain in the frame."""
    if hand not in frame:
        return None
    hp = frame[hand][0]
    ks = [(math.dist(frame[b][0], hp), b) for b in hand_axis_bones(parents, hand, exclude) if b in frame]
    ks = sorted(k for k in ks if k[0] > 1e-6)
    if len(ks) >= 3:
        ks = ks[1:]
    if not ks:
        return None
    d = [0.0, 0.0, 0.0]
    for dist, b in ks:
        for i in range(3):
            d[i] += (frame[b][0][i] - hp[i]) / dist
    n = _norm(d)
    if n < 1e-6:
        return None
    return [c / n for c in d], sorted(b for _, b in ks)


def arm_parts(profile, roles, parents, frames):
    """Each arm's own pieces (#65, round 3), as swing_props shapes ({'bone', 'side', 'a', 'b', 'radius', 'radii',
    'piece'}): its forearm, the profile's capsule on the lowerarm bone (swing_capsules), and its hand, from the hand
    bone to its middle finger's first bone (hand_tip, measured in the hand's frame on the first sampled frame: a bone
    offset, constant) with the forearm capsule's radius. No forearm capsule: no pieces for that arm (nothing measured
    to size them by)."""
    caps = swing_capsules(profile)
    k0 = sorted(frames, key=int)[0]
    out = []
    for s in 'lr':
        fore, hand = roles.get('lowerarm_' + s), roles.get('hand_' + s)
        mine = [c for c in caps if c[1] == fore]
        if not fore or not hand or not mine:
            continue
        name, host, centre, half, radius = max(mine, key=lambda c: c[4])
        out.append({'bone': host, 'side': s, 'a': [centre[i] - half[i] for i in range(3)],
                    'b': [centre[i] + half[i] for i in range(3)], 'radius': float(radius), 'radii': None,
                    'piece': 'forearm', 'capsule': name})
        tip = hand_tip(parents, hand)
        b = [0.0, 0.0, 0.0]
        if tip is not None and tip in frames[k0]:
            hp, hr = frames[k0][hand]
            b = acclaim.mat_vec(acclaim.transpose(_m(hr)), [frames[k0][tip][0][i] - hp[i] for i in range(3)])
        out.append({'bone': hand, 'side': s, 'a': [0.0, 0.0, 0.0], 'b': b, 'radius': float(radius), 'radii': None,
                    'piece': 'hand', 'tip': tip})
    return out


def swing_bones(profile, roles, parents, props):
    """Every bone arm_swing reads off the bake: each clavicle's parent (the chest), the chest role, the arm bones,
    the weapon bones, every capsule's bone and each hand's middle finger (the hand piece's far end)."""
    chests = {parents[roles['clavicle_' + s]] for s in 'lr' if roles.get('clavicle_' + s)}
    hosts = {c[1] for c in swing_capsules(profile)}
    tips = {hand_tip(parents, roles['hand_' + s]) for s in 'lr' if roles.get('hand_' + s)} - {None}
    return sorted(set(arm_bones(roles, parents)) | chests | {_role(roles, 'spine_last')} |
                  {p['bone'] for p in props} | hosts | tips)


# --- a free hand's rest pose (#104) ---------------------------------------------------------------------------------
# An armed arm plays the source's motion around its own carry (the retarget pose pairs the take's neutral arm with the
# carry clip's). An arm with no carry took the source's arms as they are, offsets included: on the 93_03 Charleston
# Phase's hands sat 17 (left) and 39 (right) deg outward off the forearm, the source's own (21, 42: the CMU wrist and
# hand markers), and her upper arms 5.8 and 14.1 deg out from the torso, the source's (5.9, 15.5): "wrists at an odd
# outward angle, arms too tight to the sides of the torso". A free arm now gets the same pairing as a carried one,
# with a rest pose of the body's own in place of the carry clip: the take's neutral arm (neutral_frame) on the source
# side; on the target side a pose made from the body alone, once per body and the same on every take
# (free_arm_offsets), from its reference stance:
#   the arm hung: the upper arm and all below it swung (the least swing, so the reference's elbow and twist are kept)
#     until the upper arm lies along the torso's axis (the last spine bone down to the pelvis);
#   the wrist straight: the hand turned (the least turn) so its axis, hand to its middle finger (hand_tip), lies along
#     the forearm (lower arm to hand), so the take's wrist plays around a neutral wrist instead of around its offset;
#   the arm out from the body: the upper arm (and all below it) turned outward about the shoulder in the torso's
#     frontal plane, in steps of REST_STEP_DEG, to the first angle at which the arm's forearm and hand (arm_parts)
#     clear the torso (torso_profile: the profile's body capsules on the pelvis and spine; accessory capsules, the
#     'rest' copies placed for a secondary chain such as a tail or hair, are not the body) by the profile's
#     margin_cm, never past REST_MAX_DEG. No padding: an arm the torso does not push out stays hanging, and an angle
#     under REST_SMALL_DEG is said so in the record.
#     ARM_WRAPS_SHOULDER: against a torso capsule that holds the arm's own shoulder (the upper arm's joint), the
#     arm's way out of it is excused (arm_capsule_gaps: its forearm and hand stations in order along the arm, from
#     the elbow; the leading run each inside or within the margin of its surface and further off its axis than the
#     one before), here and in the arm pose measure (arm_body_clearance), but only once the arm is seen to leave: the
#     station after the run past the margin and further out still. The arm is attached inside the capsule and
#     crosses its surface on the way out, so no turn about the shoulder clears that part; an arm that moves outward
#     yet ends inside, or turns back, never left, and all of it is measured. Everything past the way out is tested
#     against the capsule as against any other (#117: a hand back across the belly, or a forearm running down inside
#     a trunk-long capsule, is seen), and the stations excused are counted, each once (the rest's
#     'excused_stations', the measure's 'excused_stations' and 'frames_excusing').
#     Measured (round 22, cmu93 r2 93_03): Phase's chest capsule (spine_03, 26.1 cm, her shoulders 12.6 cm from its
#     axis) entered her profile at the wave-22 intake, unused by any chain; tested whole, her rest went from 19.75 /
#     19.5 deg (just clear of the hips) to 30 / 30 deg, not clear at REST_MAX_DEG, and on the take her upper arms rose
#     from 27.5 / 27.2 to 39.8 / 38.4 deg mean out from the torso, her hands 10 to 14 cm further from the hips
#     capsule. At 19.75 deg her upper arm leaves it 0.6 cm short of the elbow and the forearm's first station is
#     still 4.3 cm in (1.6 cm in at 30 deg), the arm still leaving: excused, the rest stays 19.75 / 19.5 with or
#     without that capsule. Round
#     23 dropped such a capsule whole instead, so a forearm or hand passing back into it went unseen and a body whose
#     every torso capsule held the shoulder was not turned out at all.
# The arms' local rotations from the clavicle down are written, so the rest sits on the chest the same way whatever
# the take does to the spine. Each side is posed from its own bones and capsules: symmetric unless the body is not.
# Only the pose the motion plays around changes: the source's swing (its timing and amplitude) is the delta the
# retargeter applies to it, as for the carry.
# REST_MAX_DEG: the most the rest turns an arm out. On a body whose capsules no turn this size clears (a collider set
#   that wraps the arm, a profile from before the fit), the arm is left at that angle and the record says it is not
#   clear: an arm held further out than this is no longer at rest.
REST_STEP_DEG = 0.25
REST_MAX_DEG = 30.0
REST_SMALL_DEG = 10.0
REST_CAPSULE_ROLE = 'body'
# The named problems a free arm's rest (arm_rest_pose) and the arm pose measure (arm_pose_measure) carry, and the run
# prints (mocap_retarget_run.arm_rest_lines); report-only, no gate:
#   ARM_NO_HAND_AXIS      the hand has no finger chain to give its long axis (hand_axis): the wrist is left bent;
#   ARM_NO_FOREARM        the profile has no capsule on the forearm: the arm is not turned out, nothing is measured;
#   ARM_NO_TORSO          the profile has no capsule on the torso (the rest's) or the body (the measure's);
#   ARM_UNMEASURED        there are capsules, but no frame (the measure's) or turn (the rest's) measured a station:
#                         every frame missing a bone a capsule or the arm needs (the clearance's 'error' says which);
#   ARM_NOT_CLEAR_AT_MAX  no turn up to REST_MAX_DEG clears the torso: the arm ships where it comes closest.
# And one that is a gate (review of 19027d1):
#   ARM_REST_NOT_CLEAR    with the facing on (the rest measured on the retarget pose it ships on), neither the faced
#                         rest nor the unfaced one clears the body at any turn up to REST_MAX_DEG: the run stops
#                         before the bake (mocap_retarget_run.rest_refusal).
ARM_NO_HAND_AXIS = 'no_hand_axis'
ARM_NO_FOREARM = 'no_forearm_capsule'
ARM_NO_TORSO = 'no_torso_capsule'
ARM_UNMEASURED = 'arm_unmeasured'
ARM_NON_FINITE = 'arm_non_finite'      # a position or rotation the free arm check reads is not a finite number
ARM_NOT_CLEAR_AT_MAX = 'not_clear_at_max'
ARM_REST_NOT_CLEAR = 'rest_not_clear'
ARM_DEGENERATE = 'zero_length_upper_arm'


def held_prop_sides(profile, roles):
    """[{'bone', 'side'}]: every prop the profile declares held (held_props), fitted capsule or not (review of
    4b824a3: a hand is occupied by the declaration; swing_props, which needs the capsule's geometry, would call a
    hand holding an unfitted prop free). A prop whose hand is neither arm's hand role cannot be put on a side: it
    occupies both."""
    side_of = {roles.get('hand_' + s): s for s in 'lr' if roles.get('hand_' + s)}
    out = []
    for p in profile.get('held_props') or []:
        s = side_of.get(p.get('hand'))
        out.extend({'bone': p.get('bone'), 'side': x} for x in ([s] if s else ['l', 'r']))
    return out


def free_arm_sides(roles, props):
    """The arms of a body with no held prop in their hand ('l' / 'r', clavicle to hand on the body): props are
    held_prop_sides (each held prop with a side)."""
    held = {p['side'] for p in props}
    return [s for s in 'lr' if all(roles.get(r + s) for r in ('clavicle_', 'upperarm_', 'lowerarm_', 'hand_'))
            and s not in held]


def _below(parents, bone, bones):
    """bone and every one of `bones` that hangs from it."""
    out = []
    for b in bones:
        p = b
        while p is not None and p != bone:
            p = parents.get(p)
        if p == bone:
            out.append(b)
    return out


def _turned_about(frame, bones, pivot, rot):
    """frame with each of `bones` turned by rot (3x3, component space) about the point pivot."""
    out = dict(frame)
    for b in bones:
        p, r = frame[b]
        d = acclaim.mat_vec(rot, [p[i] - pivot[i] for i in range(3)])
        out[b] = ([pivot[i] + d[i] for i in range(3)], acclaim.mat_mul(rot, _m(r)))
    return out


# THE BODY THE ARMS CLEAR (#120). The free arm's rest, its own-axis ease, the elbow's guard and the arm pose measure
# place the body by the profile's colliders.body_shapes (collider_autofit, THE BODY'S OWN SHAPES): every body shape the
# fit made, whatever the secondary chains collide with, its trunk fitted to the sides the hanging arm passes. A
# profile without it (an intake from before #120) falls back to colliders.shapes, the dynamics solver's list (only
# what some chain collides with, sized for the chains), and the record says so (ARM_BODY_FALLBACK). arm_body_view is
# the profile those readers see: colliders.shapes is that list, colliders.arm_body {'source': 'body_shapes' or
# 'shapes', 'reason', 'incomplete', 'evidence'}; every other key as it is. Nothing else reads it: the carried arms'
# swing (arm_swing, swing_capsules, arm_parts on the profile itself) and the dynamics rig keep colliders.shapes.
# A body_shapes that misses an anatomical segment (colliders.body_missing, a segment of colliders.body_segments with
# no shape, a shape not placed on its bone, or none at all) is never read as a smaller body: 'incomplete' names each
# with why, and the rest, the ease and guard's record and the measure carry ARM_BODY_INCOMPLETE. 'evidence' is
# colliders.body_fit's containment per trunk segment (the measured surface points outside the shape, per side): a
# clearance read against a shape that contains the surface bounds the skin's, one read against a fitted shape with
# points outside does not, and the record says which it was.
ARM_BODY_FALLBACK = ('no colliders.body_shapes in the profile (an intake from before #120): the arm is placed by '
                     'colliders.shapes, the dynamics colliders the secondary chains collide with; re-run '
                     'hero_intake.py')
ARM_BODY_INCOMPLETE = 'arm_body_incomplete'


def _arm_body_incomplete(col):
    """{segment: why} for the colliders' body_shapes (THE BODY THE ARMS CLEAR above); {} when complete."""
    shapes = col.get('body_shapes') or []
    out = dict(col.get('body_missing') or {})
    have = set()
    for s in shapes:
        seg = s.get('segment') or s['name']
        if 'local' in s:
            have.add(seg)
        else:
            out.setdefault(seg, 'shape %s not placed on its bone (no local transform)' % s['name'])
    for seg in col.get('body_segments') or []:
        if seg not in have and seg not in (col.get('body_empty') or {}):    # a segment with no vertex: no surface
            out.setdefault(seg, 'no shape')
    if not shapes:
        out['body_shapes'] = 'empty'
    return {k: out[k] for k in sorted(out)}


def _arm_body_evidence(col):
    return {seg: {'fit': f.get('fit'), 'shape': f.get('shape'),
                  'outside': {s: c['outside'] for s, c in (f.get('containment') or f.get('fitted_containment')
                                                           or {}).items()} or None,
                  'worst_outside_cm': {s: c['worst_outside_cm'] for s, c in (f.get('containment') or
                                                                             f.get('fitted_containment') or
                                                                             {}).items()} or None}
            for seg, f in sorted((col.get('body_fit') or {}).items())}


def arm_body_shapes(profile):
    """(shapes, reason): the body the arms clear (THE BODY THE ARMS CLEAR above), only shapes placed on their bone;
    reason None when the profile's own complete body_shapes, else why not."""
    col = profile.get('colliders') or {}
    if 'arm_body' in col:                   # a view already (arm_body_view)
        return list(col.get('shapes', [])), col['arm_body'].get('reason')
    if 'body_shapes' in col:
        bad = _arm_body_incomplete(col)
        return [s for s in col['body_shapes'] if 'local' in s], (
            None if not bad else '%s: %s' % (ARM_BODY_INCOMPLETE, '; '.join('%s %s' % kv for kv in bad.items())))
    return list(col.get('shapes', [])), ARM_BODY_FALLBACK


def arm_body_view(profile):
    """The profile with colliders.shapes the body the arms clear (arm_body_shapes) and colliders.arm_body {'source',
    'reason', 'incomplete' ({segment: why}), 'evidence'}; body_shapes itself left out (it is shapes now). A view of a
    view is itself."""
    col = dict(profile.get('colliders') or {})
    shapes, why = arm_body_shapes(profile)
    if 'arm_body' not in col:
        own = 'body_shapes' in col
        col['arm_body'] = {'source': 'body_shapes' if own else 'shapes', 'reason': why,
                           'incomplete': _arm_body_incomplete(col) if own else {},
                           'evidence': _arm_body_evidence(col) if own else {}}
    col.pop('body_shapes', None)
    col['shapes'] = shapes
    return dict(profile, colliders=col)


def arm_body_problems(profile):
    """[ARM_BODY_INCOMPLETE] when the body the arms clear misses a segment (arm_body_view's 'incomplete'), else []."""
    return [ARM_BODY_INCOMPLETE] if arm_body_view(profile)['colliders']['arm_body'].get('incomplete') else []


def arm_body_bones(profile):
    """The bones the arms' body capsules sit on (arm_body_view), sorted: sampled beside swing_bones wherever a free
    arm's clearance or the arm pose measure is read."""
    return sorted({c[1] for c in swing_capsules(arm_body_view(profile))})


def body_capsules(profile, parents, roles):
    """swing_capsules of the body the arms clear (arm_body_view) on no arm: the body's own."""
    return [c for c in swing_capsules(arm_body_view(profile)) if _arm_side(c[1], parents, roles) is None]


def torso_bones(roles):
    """The pelvis and the spine bones."""
    spine = roles.get('spine') or []
    return {roles['pelvis']} | set(spine if isinstance(spine, list) else [spine])


def torso_profile(profile, parents, roles):
    """The view (arm_body_view) with only the capsules a free arm's rest clears or is measured by: the body's own
    capsules (role REST_CAPSULE_ROLE, not the 'rest' copies a secondary chain's collider fit adds) on the torso
    (torso_bones), and those on the arms (the forearm piece, arm_parts). Every other key as it is."""
    torso = torso_bones(roles)
    view = arm_body_view(profile)
    col = dict(view['colliders'])
    col['shapes'] = [s for s in col.get('shapes', []) if s.get('role') == REST_CAPSULE_ROLE
                     and (s.get('owner') in torso or _arm_side(s.get('owner'), parents, roles) is not None)]
    return dict(view, colliders=col)


def _torso_down(frame, roles):
    """The unit torso axis, the last spine bone down to the pelvis."""
    d = [frame[roles['pelvis']][0][i] - frame[_role(roles, 'spine_last')][0][i] for i in range(3)]
    return [c / _norm(d) for c in d]


def arm_capsules_missing(profile, parents, roles, side):
    """ARM_NO_FOREARM when the profile has no capsule on that side's forearm, ARM_NO_TORSO when it has none off the
    arms (body_capsules), else None: what arm_body_clearance needs to measure anything. Both read the body the arms
    clear (arm_body_view)."""
    profile = arm_body_view(profile)
    fore = roles.get('lowerarm_' + side)
    caps = swing_capsules(profile)
    if not fore or not any(c[1] == fore for c in caps):
        return ARM_NO_FOREARM
    if not body_capsules(profile, parents, roles):
        return ARM_NO_TORSO
    return None


def capsule_wraps(capsule, frame, point):
    """True when `point` (component space) lies inside the swing_capsules capsule placed on its bone in `frame`."""
    name, host, centre, half, radius = capsule
    if host not in frame:
        raise KeyError('capsule %s: its bone %s not sampled' % (name, host))
    p, r = frame[host]
    c = [p[i] + v for i, v in enumerate(acclaim.mat_vec(r, centre))]
    h = acclaim.mat_vec(r, half)
    return _seg_dist(point, [c[i] - h[i] for i in range(3)], [c[i] + h[i] for i in range(3)]) < radius


def shoulder_capsules(frame, parents, roles, profile, side):
    """The body capsules (body_capsules) that hold that side's shoulder, the upper arm's joint, inside them in
    `frame` (ARM_WRAPS_SHOULDER above): sorted names."""
    ua = roles.get('upperarm_' + side)
    if not ua or ua not in frame:
        return []
    return sorted(c[0] for c in body_capsules(profile, parents, roles) if capsule_wraps(c, frame, frame[ua][0]))


def _arm_stations(fr, parts, pieces=None):
    """The arm's measured stations on one frame, in order along the arm from the shoulder: the forearm's (arm_parts:
    its capsule's stations end to end, from the end nearer its bone's joint, the elbow, decided once in the bone's
    frame) then the hand's (from the wrist out), each (position, radius). pieces (a list, filled): each station's
    piece ('forearm' / 'hand'), in the same order."""
    out = []
    for q in parts:
        pos, rot = fr[q['bone']]
        st = list(zip(prop_samples(pos, rot, q), prop_radii(q)))
        if q['piece'] == 'forearm' and _norm(q['b']) < _norm(q['a']):
            st.reverse()
        out += st
        if pieces is not None:
            pieces += [q['piece']] * len(st)
    return out


def arm_capsule_gaps(fr, parents, roles, caps, parts, side, margin=0.0, detail=None, detail_excused=None):
    """((cm, capsule) or None, {capsule: [station index, ...] excused}): on one frame, the least surface gap
    (negative: inside) of that arm's forearm and hand stations (parts: arm_parts on that side, _arm_stations' order)
    to the capsules `caps` (swing_capsules'), every capsule tested (ARM_WRAPS_SHOULDER above). Against a capsule
    holding the arm's shoulder (capsule_wraps) the arm's leading run of stations leaving it (each inside it or within
    `margin` of its surface, and further off its axis than the shoulder and the station before) is excused only when
    the arm is seen to leave: the station after the run is past the margin and further out still. The arm is
    attached inside the capsule and crosses its surface on the way out; no turn about the shoulder clears that part.
    A run that ends otherwise (the arm turning back or running along inside, or the arm ending in it) never left,
    and its stations are measured with the rest of the arm. None: no station measured (no capsule). detail (a dict,
    filled): {'capsule/piece': the least gap of that piece's stations to that capsule}, every pair measured, so a
    verdict can compare each part against each capsule (second review of 3b89fec: one least gap per frame let a hand
    go into one capsule behind a forearm already deeper in another). detail_excused (a dict, filled): {'capsule/
    piece': why} for each pair with a station excused (the arm leaving a capsule that holds its shoulder)."""
    ua = roles['upperarm_' + side]
    if ua not in fr:
        raise KeyError('the upper arm %s not sampled' % ua)
    shoulder = fr[ua][0]
    pieces = []
    stations = _arm_stations(fr, parts, pieces)
    best, excused = None, {}

    def take(g, name, j):
        nonlocal best
        if best is None or g < best[0]:
            best = (g, name)
        if detail is not None:
            key = '%s/%s' % (name, pieces[j])
            if key not in detail or g < detail[key]:
                detail[key] = g
    for c in caps:
        name, host, centre, half, radius = c
        if host not in fr:
            raise KeyError('capsule %s: its bone %s not sampled' % (name, host))
        p, r = fr[host]
        cc = [p[i] + v for i, v in enumerate(acclaim.mat_vec(r, centre))]
        h = acclaim.mat_vec(r, half)
        a, b = [cc[i] - h[i] for i in range(3)], [cc[i] + h[i] for i in range(3)]
        leaving = capsule_wraps(c, fr, shoulder)
        last = _seg_dist(shoulder, a, b)                  # off the capsule's axis: the shoulder, then each station
        run = []                                          # the leaving run so far: (index, gap)
        for j, (pw, rw) in enumerate(stations):
            d = _seg_dist(pw, a, b)
            g = d - radius - rw
            if leaving:
                if d > last and g < margin:
                    run.append((j, g))
                    last = d
                    continue
                leaving = False
                if d > last:                              # past the margin, further out: the arm left
                    if run:
                        excused[name] = [i for i, _ in run]
                        if detail_excused is not None:
                            for jr, _ in run:
                                detail_excused.setdefault('%s/%s' % (name, pieces[jr]), (
                                    'excused: the arm leaving %s, which holds its shoulder' % name))
                else:                                     # turned back or ran along: it never left
                    for jr, gr in run:
                        take(gr, name, jr)
                run = []
            take(g, name, j)
        for jr, gr in run:                                # the arm ended still leaving: it never left
            take(gr, name, jr)
    return best, excused


def arm_body_clearance(frames, parents, roles, profile, side, excused=None, unsampled=None, detail=None,
                       detail_excused=None):
    """{frame: (cm, capsule)}: per frame the arm's forearm and hand (arm_parts) against the body's own capsules
    (body_capsules), the least surface gap (negative: inside; arm_capsule_gaps: the arm's way out of a capsule that
    holds its shoulder excused); {} when the profile has no forearm capsule for that arm or no body capsule (nothing
    measured to place them by). excused (a dict, filled): {frame: stations excused (each station once, whatever
    capsules excused it)} for each frame that excused any. unsampled (a dict, filled): a frame missing a bone a
    capsule or the arm needs is left out and its error kept there, {frame: message}; without it, that raises
    KeyError. detail (a dict, filled): {frame: arm_capsule_gaps' detail} (each part against each capsule);
    detail_excused (a dict, filled): {frame: arm_capsule_gaps' detail_excused}. No frame: {}. The body and the
    forearm are the body the arms clear (arm_body_view)."""
    if not frames:
        return {}
    profile = arm_body_view(profile)
    caps = body_capsules(profile, parents, roles)
    parts = [p for p in arm_parts(profile, roles, parents, frames) if p['side'] == side]
    if not caps or not parts:
        return {}
    margin = float((profile.get('colliders') or {}).get('margin_cm', 0.0))
    out = {}
    for k, fr in frames.items():
        d = {} if detail is not None else None
        dx = {} if detail_excused is not None else None
        try:
            got, ex = arm_capsule_gaps(fr, parents, roles, caps, parts, side, margin, d, dx)
        except KeyError as exc:
            if unsampled is None:
                raise
            unsampled[k] = 'not sampled: %s' % exc
            continue
        if detail is not None:
            detail[k] = d
        if detail_excused is not None:
            detail_excused[k] = dx
        if ex and excused is not None:
            excused[k] = len({i for v in ex.values() for i in v})
        if got is not None:
            out[k] = got
    return out


def _outward(frame, roles, side):
    """The unit horizontal direction from the body's middle out past that side's shoulder (upper arms, else
    thighs)."""
    for a, b in (('upperarm_l', 'upperarm_r'), ('thigh_l', 'thigh_r')):
        if roles.get(a) in frame and roles.get(b) in frame:
            pl, pr = frame[roles[a]][0], frame[roles[b]][0]
            d = [pl[0] - pr[0], pl[1] - pr[1], 0.0]
            n = _norm(d)
            if n > 1e-6:
                return [(c / n) * (1.0 if side == 'l' else -1.0) for c in d]
    raise ValueError('no left and right upper arms or thighs to tell outward by')


def arm_rest_pose(frame, parents, roles, profile, side, step=REST_STEP_DEG, most=REST_MAX_DEG, hang=False,
                  facing=None, assemble=None):
    """(frame', record): a free arm's rest pose (the section above) from `frame` ({bone: (pos, rot)} component space,
    with the arm's hand tip and every capsule's bone); hang: first swing the arm so the upper arm lies along the
    torso's axis. The arm clears the capsules of `profile` on no arm (pass torso_profile's). record: {'hung_deg'
    (the hang's swing; None: not hung), 'wrist_deg' (the hand's turn onto the forearm; None: no hand tip), 'out_deg'
    (the upper arm's turn), 'clear_cm' (the arm's least gap to the body after), 'from_cm' (before the turn; None:
    nothing measured there), 'against', 'margin_cm', 'cleared', 'small' (out_deg under REST_SMALL_DEG), 'reason',
    'shoulder_in' (the torso capsules holding the shoulder: shoulder_capsules), 'excused_stations' (the arm's stations
    still inside those at the pose chosen, not cleared: arm_capsule_gaps), 'body' (arm_body_view's {'source',
    'reason'}: what the body was read from)}.
    facing (a unit vector, this frame's component space, or False: on, with no normal): the performer's hinge normal
    the rest pair carries (source_facing). Each turn-out tried is then faced (facing_turn / facing_turned: the upper arm
    about its own axis until its elbow bends in that hinge's plane) before its clearance is measured, so the turn-out
    chosen is the least that clears the FACED arm; a turn-out where the turn is declined is skipped, the search goes
    on (a decline at no turn-out does not end it). The faced rest is taken only where it clears; else the arm keeps
    today's rest, the one the facing off solves on `frame` itself (FACING_NOT_CLEAR, or the decline's reason:
    FACING_UNMEASURED, FACING_NOT_DIRECT, ...), measured where it ships; today's rest not clear there:
    ARM_REST_NOT_CLEAR (the run stops before the bake); not measurable there: kept, report-only, as today.
    record['facing']: {'deg' (the facing turn at the turn-out chosen; None: not faced), 'at_zero_deg' /
    'at_zero_reason' (at no turn-out), 'per_out_deg' (its change per degree of turn-out: the conditioning),
    'skipped_turns', 'target_bend_sin', 'transport_sin', 'out_of_plane_deg' (at the turn-out chosen, else at none),
    'unfaced_out_deg' / 'unfaced_clear_cm' (the rest without the facing), 'faced_out_deg' / 'faced_clear_cm' (the
    faced search's best, whether taken or not), 'reason' (FACING_* when not faced)}; clear_cm is the rest's gap.
    assemble (frame -> frame): the pose every candidate is measured on (free_arm_offsets: the retarget pose the arm's
    locals ship on); None: measured on `frame` itself."""
    profile = arm_body_view(profile)
    ua, la, hand = (roles['%s_%s' % (r, side)] for r in ('upperarm', 'lowerarm', 'hand'))
    bones = list(frame)
    out = dict(frame)
    rec = {'hung_deg': None, 'wrist_deg': None, 'out_deg': 0.0, 'margin_cm': None, 'clear_cm': None,
           'from_cm': None, 'against': None, 'cleared': None, 'small': None, 'reason': None, 'problems': [],
           'shoulder_in': [], 'excused_stations': None, 'body': dict(profile['colliders']['arm_body'])}
    rec['problems'] += arm_body_problems(profile)     # measured all the same, on the shapes it has: said, not hidden
    fc = None
    if facing is not None:
        rec['facing'] = fc = {'deg': None, 'at_zero_deg': None, 'at_zero_reason': None, 'per_out_deg': None,
                              'skipped_turns': 0, 'target_bend_sin': None, 'transport_sin': None,
                              'out_of_plane_deg': None, 'unfaced_out_deg': None, 'unfaced_clear_cm': None,
                              'faced_out_deg': None, 'faced_clear_cm': None, 'reason': None}

    def decline(why):           # the facing not taken: the arm keeps today's rest (what follows is today's solve)
        if fc is not None and fc['reason'] is None:
            fc['reason'] = why
    down = _torso_down(out, roles)
    if hang:
        up = [out[la][0][i] - out[ua][0][i] for i in range(3)]
        if _norm(up) < 1e-6:
            rec['problems'].append(ARM_DEGENERATE)
            rec['reason'] = '%s: the upper arm %s has no length: not hung, not turned out' % (ARM_DEGENERATE, ua)
            decline('%s: a zero-length upper arm: no plane to turn' % FACING_DEGENERATE)
            return out, rec
        up = [c / _norm(up) for c in up]
        rec['hung_deg'] = round(_vec_angle(up, down), 4)
        out = _turned_about(out, _below(parents, ua, bones), out[ua][0], _swing(up, down))
    got = hand_axis(out, parents, hand, [p['bone'] for p in swing_props(profile, roles)])
    fore = [out[hand][0][i] - out[la][0][i] for i in range(3)]
    if got is None or _norm(fore) < 1e-6:
        rec['problems'].append(ARM_NO_HAND_AXIS)       # the wrist stays as it is: said, not hidden
    else:
        axis, rec['hand_axis_bones'] = got
        fore = [c / _norm(fore) for c in fore]
        rec['wrist_deg'] = round(_vec_angle(axis, fore), 4)
        out = _turned_about(out, _below(parents, hand, bones), out[hand][0], _swing(axis, fore))
    margin = float((profile.get('colliders') or {}).get('margin_cm', 0.0))
    rec['margin_cm'] = margin
    missing = arm_capsules_missing(profile, parents, roles, side)
    if missing:
        rec['problems'].append(missing)
        rec['reason'] = '%s: the arm is not turned out and its clearance is not measured' % missing
        rec['clear_unknown'] = True
        decline('%s: %s, so no candidate can be measured' % (FACING_UNMEASURED, missing))
        return out, rec
    measured = (lambda f: f) if assemble is None else assemble
    gap = lambda f: min(arm_body_clearance({'0': measured(f)}, parents, roles, profile, side).values(),  # noqa
                        default=None)
    gap0 = lambda f: min(arm_body_clearance({'0': f}, parents, roles, profile, side).values(),  # noqa
                         default=None)          # on the frame itself: today's measure (free_arm_rest_locals')
    rec['shoulder_in'] = shoulder_capsules(measured(out), parents, roles, profile, side)
    first = gap(out)
    rec['from_cm'] = None if first is None else round(first[0], 4)
    o = _outward(out, roles, side)
    o = [o[i] - down[i] * sum(o[j] * down[j] for j in range(3)) for i in range(3)]    # in the torso's frontal plane
    turn = acclaim._normalise([0.0] + _cross3(down, o))[1:]
    arm = _below(parents, ua, bones)
    faced = {}                  # turn-out deg -> (the facing turn there or None: declined there, its record)
    if fc is not None:
        if facing is False:     # on, with no normal for this arm (source_facing declined it): today's rest,
            decline('no carried hinge normal')      # measured where it ships
        elif parents.get(la) != ua or parents.get(hand) != la:
            decline('%s: the forearm %s (parent %s) or the hand %s (parent %s) does not hang from the joint above '
                    'directly: the elbow stage cannot play the performer\'s flexion on it' % (
                        FACING_NOT_DIRECT, la, parents.get(la), hand, parents.get(hand)))
        else:
            phi0, frec = facing_turn(out, roles, side, facing)
            fc.update(at_zero_deg=None if phi0 is None else round(phi0, 4), at_zero_reason=frec['reason'],
                      target_bend_sin=frec['target_bend_sin'], transport_sin=frec['transport_sin'],
                      out_of_plane_deg=frec.get('out_of_plane_deg'))
    face = fc is not None and fc['reason'] is None

    def turned(deg):
        return out if deg == 0.0 else _turned_about(out, arm, out[ua][0],
                                                    acclaim.matrix_from_quat(_axis_angle_q(turn, math.radians(deg))))

    def posed(deg):
        f = turned(deg)
        phi, frec = facing_turn(f, roles, side, facing)
        faced[deg] = (phi, frec)
        return None if phi is None else facing_turned(f, parents, roles, side, phi)

    def least(posed_at, g_of=None):
        g_of = g_of or gap
        found, i = None, 0
        while True:
            deg = i * step
            if deg > most + 1e-9:
                break
            i += 1
            f = posed_at(deg)
            if f is None:
                continue
            g = g_of(f)
            if g is not None and g[0] >= margin:
                return (g, deg, f)
            if g is not None and (found is None or g[0] > found[0][0]):
                found = (g, deg, f)
        return found
    stop = unknown = False
    if fc is None:
        best = least(turned)
    else:
        # today's rest (the facing off: solved on the frame itself), measured where it ships: the fallback, the
        # reference of every later verdict, and what the facing turn costs in turn-out (second review of 3b89fec: a
        # second unfaced solve on the shipping pose was neither what the facing off ships nor what it measures)
        today = least(turned, gap0)
        best = None
        if today is None:
            decline('%s: no station of the arm measured at any turn' % FACING_UNMEASURED)
        else:
            g_t = gap(today[2])
            fc['unfaced_out_deg'] = round(today[1], 4)
            if g_t is None:
                decline('%s: today\'s rest is not measured on the pose it ships on' % FACING_UNMEASURED)
            else:
                fc['unfaced_clear_cm'] = round(g_t[0], 4)
            fbest = least(posed) if fc['reason'] is None else None
            if fbest is not None:
                fc.update(faced_out_deg=round(fbest[1], 4), faced_clear_cm=round(fbest[0][0], 4))
            if fbest is not None and fbest[0][0] >= margin:
                best = fbest
                phi, frec = faced[fbest[1]]
                z = (faced.get(0.0) or (None,))[0]
                fc.update(deg=round(phi, 4), skipped_turns=sum(1 for v in faced.values() if v[0] is None),
                          target_bend_sin=frec['target_bend_sin'], transport_sin=frec['transport_sin'],
                          out_of_plane_deg=frec.get('out_of_plane_deg'),
                          per_out_deg=round((phi - z) / fbest[1], 4) if fbest[1] > 0.0 and z is not None else None)
                # today's upper arm to hand, for the bake before the facing (unfaced_estimate)
                fc['unfaced_local_q'] = {b: list(acclaim.quat_from_matrix(_local_rot(today[2], b, parents)))
                                         for b in chain_bones(ua, hand, parents)}
            else:
                if face:
                    fc['skipped_turns'] = sum(1 for v in faced.values() if v[0] is None)
                    if fbest is None:   # declined at every turn-out tried: the reason read at none
                        decline(fc['at_zero_reason'] or next(
                            (v[1]['reason'] for v in faced.values() if v[0] is None), None) or FACING_NOT_CLEAR)
                    else:
                        decline('%s: no faced turn-out up to %g deg clears the body (best %.4f cm at %g deg, '
                                'margin %g)' % (FACING_NOT_CLEAR, most, fbest[0][0], fbest[1], margin))
                if g_t is None:         # not measurable where it ships: today's pose, its clearance unknown
                    best = today
                    unknown = True
                else:
                    # today's rest, measured where it ships; not clear there: the run stops before the bake
                    best = (g_t, today[1], today[2])
                    stop = g_t[0] < margin
    if best is None:
        # no station measured at any turn (arm_capsule_gaps measures every station unless the arm is seen to leave,
        # so only an arm with no station): said, the arm not turned
        rec['problems'].append(ARM_UNMEASURED)
        rec['reason'] = '%s: no station of the arm measured at any turn up to %g deg; not turned out' % (
            ARM_UNMEASURED, most)
        rec['clear_unknown'] = True
        return out, rec
    (cm, against), deg, out = best
    ex = {}
    arm_body_clearance({'0': measured(out)}, parents, roles, profile, side, ex)
    rec['excused_stations'] = ex.get('0', 0)
    small = deg < REST_SMALL_DEG
    if unknown:
        # the gap where it ships was not measured: the frame's own gap is not that one, so nothing is published as
        # cleared (it is kept apart, 'solve_clear_cm')
        rec.update(out_deg=round(deg, 4), clear_cm=None, solve_clear_cm=round(cm, 4), against=None, cleared=None,
                   small=small, clear_unknown=True,
                   reason='%s: today\'s rest kept; its clearance on the pose it ships on is unknown' % FACING_UNMEASURED)
        return out, rec
    if cm < margin:
        rec['problems'].append(ARM_NOT_CLEAR_AT_MAX)
    if stop:
        rec['problems'].append(ARM_REST_NOT_CLEAR)
    rec.update(out_deg=round(deg, 4), clear_cm=round(cm, 4), against=against, cleared=cm >= margin, small=small,
               reason=(('clear of the body at %g deg' % deg) + (' (under %g deg: the body needs no more, none added)'
                                                                 % REST_SMALL_DEG if small else ''))
               if cm >= margin else ('no turn up to %g deg clears the body: left where it comes closest' % most))
    return out, rec


def arm_rest_locals(frame, parents, bones):
    """{bone: local rotation 3x3} of `bones` in `frame` (component space), for arm_pose_offsets."""
    return {b: _local_rot(frame, b, parents) for b in bones}


def free_arm_rest_locals(ref_local, parents, order, roles, profile, sides, facing=None):
    """({bone: local rotation 3x3}, record): each free arm in `sides` at its rest pose (the section above), clavicle to
    fingers, from the body alone: its reference pose (ref_local, no retarget offsets) and its torso's capsules
    (torso_profile). record: {side: arm_rest_pose's record}. facing: {side: hinge normal in the reference pose's
    component space} (arm_rest_pose's facing; a side missing or None: not faced)."""
    frame = pose_globals(ref_local, parents, order)
    prof = torso_profile(profile, parents, roles)
    rec = {}
    for s in sides:
        frame, rec[s] = arm_rest_pose(frame, parents, roles, prof, s, hang=True, facing=(facing or {}).get(s))
    bones = [b for b in arm_bones(roles, parents) if _arm_side(b, parents, roles) in sides]
    return arm_rest_locals(frame, parents, bones), rec


def free_arm_offsets(ref_local, parents, order, roles, offsets, profile, sides, facing=None):
    """(offsets, record): the target retarget pose `offsets` (pose_offsets') with each free arm in `sides` at its rest
    pose (free_arm_rest_locals: the body's own, the same on every take; its local rotations, so the take's spine
    offsets do not move it on the chest). Every other bone keeps its offset. record: {side: arm_rest_pose's
    record}. facing: None (--no-arm-facing): the rest as before the facing, solved and measured on the body's
    reference. Else {side: the performer's hinge normal in the component space of the source retarget pose
    (source_facing), or None}: each arm is solved on the reference (the hang, the wrist, the turn-out's axis: the
    body's own), its normal carried there by its chest's turn between the two poses (the facing turn is read in the
    upper arm's own frame, which that turn leaves alone), and EVERY candidate (faced and unfaced turn-out) measured on
    the retarget pose its locals ship on: these offsets with the arm's locals in, each arm solved before it in
    (review of 19027d1: the chest the arm rides moves against the hips capsule between the two poses). A side with
    None is not faced but measured the same way; arm_rest_pose picks faced, else unfaced, else neither
    (ARM_REST_NOT_CLEAR)."""
    if facing is None:
        locals_, rec = free_arm_rest_locals(ref_local, parents, order, roles, profile, sides)
        return dict(offsets, **arm_pose_offsets(ref_local, locals_)), rec
    frame = pose_globals(ref_local, parents, order)
    ret = pose_globals(ref_local, parents, order, offsets)
    prof = torso_profile(profile, parents, roles)
    cur, rec = dict(offsets), {}
    for s in sides:
        bones = [b for b in arm_bones(roles, parents) if _arm_side(b, parents, roles) == s]
        n = facing.get(s)
        if n is not None:
            chest = parents[roles['clavicle_' + s]]
            n = acclaim.mat_vec(acclaim.mat_mul(_m(frame[chest][1]), acclaim.transpose(_m(ret[chest][1]))), n)

        def assemble(f, bones=bones, base=dict(cur)):
            return pose_globals(ref_local, parents, order,
                                dict(base, **arm_pose_offsets(ref_local, arm_rest_locals(f, parents, bones))))
        frame, rec[s] = arm_rest_pose(frame, parents, roles, prof, s, hang=True,
                                      facing=False if n is None else n, assemble=assemble)
        cur.update(arm_pose_offsets(ref_local, arm_rest_locals(frame, parents, bones)))
    return cur, rec


# THE REST PAIR'S AIM (w36, 93_03 Charleston, ParagonPhase: "her left upper arm is held out sideways from the
# performer's for the whole take", +16.0 deg sideways, sd 2.6; the right +4.7). A ONE_TO_ONE arm plays
# T(k) = S(k) S_ref^-1 T_ref, so the angle between the two reference upper arms stays on every frame. Those were the
# take's neutral humerus (one frame for both arms, neutral_frame: 93_03's 139, the left elbow bent 57.8 deg, its
# humerus 2.7 deg out and 12.8 deg back) and the body's free-arm rest (the body's own, turned out to clear its torso:
# Phase 16.75 / 15.25 deg), so the gap was a constant per take and per arm that no later stage took out. Each free
# side's source upper arm on the source retarget pose is therefore swung (the least rotation: its twist about its own
# axis kept, everything below it riding) until its direction in the chest's frame (chest_axes: the upper-arm joints'
# line, the pelvis-to-neck axis made square to it) is the rest upper arm's in the target's (rest_pair_aim). The facing
# (source_facing reads the swung humerus) and the rest solved with it are then built on the new pair, in rounds until
# the rest asks for no further swing (mocap_retarget_run.arm_rest_pair: PAIR_AIM_TOL_DEG, PAIR_AIM_ROUNDS); the swing
# written is always the last rest's, so the aim gap is zero by construction. The rest itself is untouched (the body's
# own pose, the one its clearance is solved on): the arm now plays the performer's chest-relative aim, and the rest's
# turn-out no longer rides on every frame; what the body needs out of the way on a frame is given there, by THE
# SHOULDER PUSH (the free arm stage's guard), with the same margin. On for every free arm the push runs on, and only
# those (below; the replay at the end of FREE_ELBOW's note).
PAIR_AIM_ROUNDS = 6
PAIR_AIM_TOL_DEG = 0.01
# The swing is played only with the push that gives the body its room: the run swings a free arm only where the stage
# will push it (mocap_retarget_run.push_arms: retargeted ONE_TO_ONE, the push on, the performer's elbow played, the
# source keys covering their grid); elsewhere the arm ships the pair before the swing (the neutral and the turned-out
# rest) as before. SWUNG_WITHOUT_PUSH: a swung arm the stage then did not push (the bake's grid not the source's,
# say): the bake precheck drops the bake and the landed check fails it. PAIR_UNSETTLED: an arm whose rest and swing do
# not settle within PAIR_AIM_ROUNDS on the pose that ships (the facing read on the swung humerus flips the rest it asks
# for, round to round): that arm is not swung, said why. FREE_ARM_NOT_ONE_TO_ONE: a free arm whose upper arm is not
# retargeted ONE_TO_ONE while the push is on: the swing, the push's reference (pair_shift) and the own axis are all
# derived for that pairing, and no shipped hero has such an arm, so the run refuses it before anything is written
# (--no-arm-shoulder runs it as before the push).
SWUNG_WITHOUT_PUSH = 'swung_without_push'
PAIR_UNSETTLED = 'pair_unsettled'
FREE_ARM_NOT_ONE_TO_ONE = 'free_arm_not_one_to_one'


def chest_axes(pose, roles):
    """[lateral, up, back] (unit rows, component space) of a pose's chest, from its joints: lateral the left upper
    arm's joint to the right's, up the pelvis to the neck made square to it, back their cross. None where a joint is
    missing or either line has no length."""
    names = [roles.get(r) for r in ('upperarm_l', 'upperarm_r', 'pelvis', 'neck')]
    if not all(names) or any(b not in pose for b in names):
        return None
    left, right, pelvis, neck = (pose[b][0] for b in names)
    lat = [right[i] - left[i] for i in range(3)]
    if _norm(lat) < SEGMENT_MIN_CM:
        return None
    lat = [c / _norm(lat) for c in lat]
    up = [neck[i] - pelvis[i] for i in range(3)]
    d = sum(up[i] * lat[i] for i in range(3))
    up = [up[i] - d * lat[i] for i in range(3)]
    if _norm(up) < SEGMENT_MIN_CM:
        return None
    up = [c / _norm(up) for c in up]
    return [lat, up, _cross3(up, lat)]


def rest_pair_aim(source_pose, target_pose, src_parents, src_roles, roles, sides):
    """({source upper arm: local rotation 3x3}, record): THE REST PAIR'S AIM above. source_pose: the source retarget
    pose with the take's neutral arms ({bone: (pos, rot)}, component space); target_pose: the target retarget pose with
    the rest. Each side of `sides` gets its source upper arm's local rotation swung, by the least rotation about its
    joint, so that the upper arm (its joint to the lower arm's) points in source_pose's chest frame where the target's
    points in target_pose's (chest_axes). record: {side: {'swing_deg' (the swing; None: not swung), 'reason' (why
    not)}}; a side not swung keeps the neutral's upper arm."""
    gs, gt = chest_axes(source_pose, src_roles), chest_axes(target_pose, roles)
    out, rec = {}, {}
    for s in sides:
        r = rec[s] = {'swing_deg': None, 'reason': None}
        su, sl = src_roles.get('upperarm_' + s), src_roles.get('lowerarm_' + s)
        tu, tl = roles.get('upperarm_' + s), roles.get('lowerarm_' + s)
        if not (su and sl and tu and tl) or su not in source_pose or sl not in source_pose \
                or tu not in target_pose or tl not in target_pose:
            r['reason'] = 'an upper or lower arm role missing on one side: the neutral\'s upper arm kept'
            continue
        if gs is None or gt is None:
            r['reason'] = 'no chest frame on the %s pose (upper arms, pelvis and neck): the neutral\'s upper arm kept' % (
                'source' if gs is None else 'target')
            continue
        ds = [source_pose[sl][0][i] - source_pose[su][0][i] for i in range(3)]
        dt = [target_pose[tl][0][i] - target_pose[tu][0][i] for i in range(3)]
        if _norm(ds) < SEGMENT_MIN_CM or _norm(dt) < SEGMENT_MIN_CM:
            r['reason'] = 'an upper arm with no length: the neutral\'s upper arm kept'
            continue
        ds = [c / _norm(ds) for c in ds]
        c = [sum(gt[j][i] * dt[i] for i in range(3)) / _norm(dt) for j in range(3)]       # in the target's chest
        want = [sum(gs[j][i] * c[j] for j in range(3)) for i in range(3)]                  # the same in the source's
        want = [x / _norm(want) for x in want]
        try:
            w = _swing(ds, want)
        except ValueError:
            r['reason'] = 'the source upper arm points exactly opposite the rest\'s: the neutral\'s upper arm kept'
            continue
        g = acclaim.mat_mul(w, _m(source_pose[su][1]))
        p = src_parents.get(su)
        out[su] = g if p is None else acclaim.mat_mul(acclaim.transpose(_m(source_pose[p][1])), g)
        r['swing_deg'] = round(_vec_angle(ds, want), 4)
    return out, rec


# A FREE ARM'S OWN AXIS (round 24, 07_01 walk: "the right shoulder over-rotates on the backswing", ParagonPhase). The
# rest pairs the take's neutral arm with a pose of the body's own, so the performer's humerus no longer lies along
# the target upper arm: in Phase's upper arm frame it is 15.9 deg off her own axis (her rest 19.75 / 19.5 deg out,
# the take's neutral 1 deg out and 11 deg further back), 23.4 deg at round 22's 30 deg rest, 6.4 deg at round 20
# (no rest). A ONE_TO_ONE chain turns the target bone by the source bone's component-space turn, so the performer's
# humerus twist (16 -> -20 deg over review frames 30-35, at the end of the right backswing) sweeps her upper arm round
# that cone, the round-15 mechanism (THE UPPER ARM'S OWN AXIS above) the armed arms already take out; a free arm has
# no carry and never reached the arm stage. Measured on the renders against the take: the source's right upper arm
# peaks 10.7 deg behind its neutral at frame 30 and is on its way forward by 34 (6.4); round 23's kept going back to
# frame 34 (14.3 behind its rest; 16.1 at 66 against the source's 10.9), round 22's to 20.6, round 20's followed the
# source (11.0 at 30, 6.6 at 34). Each free arm's upper arm delta off its rest therefore plays its twist about its
# own axis, the rule the armed arms take (ArmSwing's align rule, nothing else of the arm stage: no alpha, push-out,
# hinge or share); replayed on the round-23 render the right arm peaks at frame 30, 10.6 deg behind its rest.
# Free sides (rest_arm_sides): an arm with nothing in its hand on a body with no carry clip. A hand holding a prop on
# a body with no carry clip is not one: it gets no rest, so its upper arm stays on the performer's axis and has no
# cone to take out; it plays the bake.
# OWN_AXIS_EASE (review of f41d6f2): the own axis turns the upper arm, so it moves the forearm and hand, and nothing
# downstream rejects a hand it puts into the body (the clearance measure is report-only). Per free arm and frame the
# forearm and hand's clearance to the body (arm_body_clearance on the profile's body capsules, role
# REST_CAPSULE_ROLE: not the 'rest' copies a secondary chain's fit adds) is read on the bake and with the turn; where
# the turn takes a frame from at or over the margin to under it, or deepens a shortfall the bake had, the turn there is
# taken back by the least angle that does neither (GUARD_RATE below; all of it is the bake itself), and read again
# until no frame is worse than the bake. Recorded per arm.
# GUARD_RATE (w25 render, review of ffe0eec): a guard's give-back is motion the performer did not make, so it may
# change no faster than GUARD_RATE_DEG_PER_S. The first guard spread a weight over 6 stage frames (1/6 of the turn
# per frame, whatever the turn): where the turn was large it popped (the elbow stepped up to 27 deg in one 30 fps
# frame against the source's 12; w24, which had no elbow guard, never stepped more than 1.7 deg off the source).
# Each guarded frame now asks for a give-back that restores min(margin, the bake's clearance) there (_rate_guard: the
# least on a GUARD_STEP_DEG probe grid, bisected to GUARD_TOL_DEG), and every frame takes 0 held between the
# positive needs' max_j (need_j - rate x |t_k - t_j|) and the negative needs' min_j (need_j + rate x |t_k - t_j|),
# t the frame's time (_rate_fit): the least give-back that meets every need and changes no faster than the rate, so
# it starts as early as the size of the need asks. Two cases may step faster, each named per frame in the record
# and on the stage's lines (FREE_ARM_GUARD_STEP): where a bound cuts the value ('clipped': the elbow held at
# straight where the performer's runs through it, or at the bake's own: the arm holds or plays the bake there), and
# where needs of both signs lie closer than the rate allows ('infeasible': the clearance wins). Any other step above
# the rate on the keys as written is FREE_ARM_GUARD_STEP. A frame given all its reach back is the bake's own there,
# reached through the same ramp (no switch to the bake). 90 deg/s is 0.75 deg per 120 fps stage frame, 3 deg per
# 30 fps review frame: about the performer's own elbow at its median speed on these takes (1.9 / 2.8 deg per review frame on the walk's right / left, 5.7 on the
# Charleston's), so a give-back reads as motion the arm could make, where the pops it replaces were 6 to 27 deg in
# one review frame; w24's elbow, unguarded, stayed within 1.7 deg per review frame of the source's motion.
GUARD_RATE_DEG_PER_S = 90.0
GUARD_STEP_DEG = 0.5
GUARD_TOL_DEG = 0.01
GUARD_ROUNDS = 40
STAGE_DT = 1.0 / 120.0
ELBOW_GUARD_ORDER = ('side', 'flex')
ELBOW_GUARD_PASSES = 4
# FREE_ELBOW (round 25, 07_01 walk, review frames 33 and 65: "right shoulder still over-rotates backwards"). The rest
# pairs the take's neutral arm (one frame for both arms: 07_01's 97, right elbow 32.9 deg, left 20.2; 93_03's 139,
# left 57.8, right 31.6) with the target's rest, whose elbow is its reference pose's (15.25 deg on Phase: the hang
# keeps it). A ONE_TO_ONE forearm plays its turn off the source's neutral, about the source's hinge axis carried
# through the pairing, so the free elbow played the performer's flexion less about the two rests' difference, out of
# its own plane. Measured on the bake, signed in each arm's own hinge plane (the source's: its neutral's): the walk's
# right elbow at review frame 33 1.1 deg against the source's 15.6, past straight at 34-36 (-0.6 at 34) where the
# source never is, 8.1 deg out of plane; the Charleston's left 21.8 deg past straight against the source's 19.4 bent
# (review 32). The upper arm's roll matched (-28.7 against -30.2 at 33): the flexion, not the shoulder, tipped the
# shoulder-to-hand line back. A carried arm's elbow keeps its offset (the carry's bend is the hero's own, chosen); a
# free arm's rest elbow is no such choice. Each free arm's elbow is therefore the hinge (THE ELBOW HINGE: the forearm
# in its hinge plane, the normal held in the upper arm's frame from the rest, the forearm's roll kept) at the
# performer's own in-plane flexion (source_elbow_hinge, its flexion side the take's: SOURCE_ELBOW_SIGN, so past
# straight only where the source is), in place of hinge_map's; a rest elbow straighter than ELBOW_HINGE_MIN_DEG has no
# plane and keeps the bake's, said so, as does an arm whose source side is declined or whose source frames are not
# the bake's (the run pairs them by index only on one time grid: sample_grid). Bending the rest's elbow to the
# neutral's instead would make the rest depend on the take (Phase's left rest elbow would move 38 deg between these
# two takes; it is the body's own, the same on every take), could change the turn-out the clearance search picks,
# and keeps the sideways bend; unbending the neutral's on the source side keeps the sideways bend too (a turn about
# the hinge axis leaves the axis the pairing maps it to).
# The ELBOW'S GUARD (free_elbow_guard, review of 4b824a3): the performer's flexion can bring a forearm or hand into
# the body where the bake's elbow kept it out (the walk's right hand at review frames 4-6, 38-39, 60, 70-71,
# the Charleston's right at 0-2 and 7-9: up to 1.7 cm closer than the bake and under the margin). The bake itself is
# the reference (read whether or not the upper arm has an own axis): on a frame the played elbow takes under
# min(margin, the bake's), the elbow gives back the least that restores it, at GUARD_RATE (free_elbow_guard: first
# out of its hinge plane toward the bake's own sideways bend, then in-plane flexion toward the bake's, never past
# straight where the performer is not; past straight as far as the bake only where nothing short of it restores the
# frame, which the replays never needed). In plane only, as first asked, does not hold: the walk's right hand at
# review frames 4-6, 38-39 and 70-71 is kept off the hips by the bake's 4-7 deg sideways bend, and all of the bake's
# flexion with none of it leaves those frames under (the fallback to the bake there stepped 15.9 deg). The own axis
# is then eased against the arm with the guarded elbow, and the arm as written is read once more against the bake
# (FREE_ARM_WORSE_THAN_BAKE), and its steps on the keys as written (FREE_ARM_GUARD_STEP). Replayed on the w23 bakes
# (cmu07 r2 / cmu93 r2) at 30 fps review frames (dt 1/30): no frame worse than the bake and under the margin
# (4b824a3: 8 on the walk's right arm, 6 on the Charleston's); no elbow step off the source's above 3.00 deg per
# review frame (ffe0eec: 12.0 on the walk's right, 11.4 on the Charleston's), the sideways bend's and the own axis'
# give-back's at most 3.00 (ffe0eec's own axis: 3.70 on the Charleston's left); no past-straight frame the source has
# not. The guard gives back on 27 review frames of the walk's right arm (11 of them sideways, at most 6.4 deg:
# review frames 37-39 keep the performer's flexion, 0.9-3.9 deg to the side; 57-72 ramp to 17.7 deg of flexion,
# where the needs at 58-60 and 69-71 lie closer than the rate lets it come back between) and 10 of the Charleston's
# right (3 sideways, at most 1.8), none of either left arm; Phase's least clearance per arm (walk left / right,
# Charleston left / right) went from 2.49 / -1.92 / -4.42 / -0.58 cm (w24) to 2.67 / -1.58 / -0.74 / -0.06.
# On the stage's grid (the same bakes brought to 120 fps by interpolation, the take's own 120 fps elbow, dt 1/120):
# ffe0eec eased the Charleston's left elbow on 12 stage frames as the w25 stage did, down to the bake's elbow 12.4
# deg past straight at stage frame 182 (review 45.5: the render's pop and its past-straight frame); here that elbow
# keeps the performer's flexion, 0.44 deg to the side at one frame, the own axis giving back instead; every arm's
# guard steps at most 0.75 deg per stage frame where no bound cuts it (ffe0eec: 7.3 on that arm, 3.2 on the walk's
# right), none worse than the bake. The rest's upper arm hung off the take's neutral humerus (07_01 right: 10.5 deg
# further forward, 4.6 deg behind the chest's axis against 15.1), an offset the pairing kept; the elbow's deficit had
# hidden it on the walk's backswing start (review frame 29: the shoulder-to-hand line 7.7 deg ahead of the source's,
# at most 3.9 deg at 33-37). Measured chest-relative over each take (the humerus' pitch, played less the source's):
# walk right / left +10.0 / +5.1 deg, the Charleston's -10.3 / +15.8, near constant within a take (sd 0.8-3.0) but
# not between takes (the take's neutral sets it). w36 takes the whole aim out at the pair (THE REST PAIR'S AIM,
# rest_pair_aim) and gives the body's room back frame by frame (THE SHOULDER PUSH), margins unchanged. Replayed offline
# (Phase; the run's own pair solve, the bake emulated as T(k) = S(k) S_ref^-1 T_ref on the w33 shipped chest, this
# stage at the review grid, dt 1/30; aim = the upper arm off the performer's in the chest frame, forward / sideways,
# outward positive). The swing alone matches the performer (left less right sideways +0.4 on the Charleston, +0.0 on
# the walk) and takes the hands into the thighs: under the margin 55 / 55 of 111 review frames, worst -16.05 / -7.25
# cm (93_03, left / right), 62 / 67 of 79, worst -8.57 / -10.02 (07_01). With the push (the rate-bounded dilation; the
# gate on the absolute margin against the bake the pair before the swing would have made): under the margin on no
# frame of either arm of either take, no problem raised (worst +1.01 / +1.01 and +1.01 / +1.01 cm; shipped w33 15 / 2
# and 0 / 34 under it). It is needed on 58 / 61 frames of the Charleston (median 12.8 / 6.3 deg, most 21.2 / 11.3)
# and 66 / 78 of the walk (7.6 / 10.7, most 13.1 / 15.9), and played on 111 / 110 and 79 / 79 (the Charleston median
# 13.5 / 5.5 deg; the walk 9.1 / 12.0), at most 28.3 deg/s on all four arms, the wrist's bound (25 cm/s over the
# arm's 50.6 cm reach) the tighter on every edge; no short frame, none left to the elbow, no leg, no ease; the landed
# check, the push's steps read again on what landed, passes. Played aim: Charleston left -4.6 / +12.4, right -4.4 /
# +4.5, left less right sideways +7.9 (shipped +11.3); walk left +1.8 / +9.2, right +0.7 / +12.2, left less right
# -3.0 (shipped +3.5). The sideways left is the push, what the body asks
# for: the performer holds the Charleston's left arm closer to the body than the right. The push of each arm is the
# same with the other arm pushed first or second (the body capsules hang from no arm bone). Thighs at the mesh's own
# surface where the hands meet them (10.93 cm against 12.70 / 12.17; their fit is the 90th percentile of the
# thigh-weighted vertices, the jacket's hem in front and behind among them, plus 1 cm): the need's median 12.2 / 5.1
# deg, left less right +8.2 (Charleston), 7.0 / 9.0 and -2.4 (walk), under the w36 hold envelope; the waist and hips
# set the rest. The stage ran 11.1 s on the Charleston replay (10.5 on the walk) against w33's 25.6 s.


def _body_only(profile):
    """The view (arm_body_view) with only its body capsules (role REST_CAPSULE_ROLE), every other key as it is."""
    view = arm_body_view(profile)
    col = dict(view['colliders'])
    col['shapes'] = [s for s in col.get('shapes', []) if s.get('role') == REST_CAPSULE_ROLE]
    return dict(view, colliders=col)


def _rate_fit(keys, need, reach, step, zero=(), zeroed=None, times=None):
    """zero (frames): held at 0 exactly, a constraint of the fit, not a cut after it: every frame is then within
    step x its distance to the nearest of them (a ramp from that zero at the rate), so a need that cannot be met from
    there within the rate is short of it ('zeroed' [frames], a list, filled, when given). times {frame: t}: the
    frames' positions the rate runs over (default int(key)); a rate that is not the same on every edge (the
    shoulder's per-frame lever) is a constant step over warped times.
    (dev, clipped, infeasible): GUARD_RATE's give-back {frame: signed deg, none where 0} over keys. Each frame takes
    0 held between L = max_j (need_j - step |t - t_j|) over the positive needs ({frame: signed deg}) and
    H = min_j (need_j + step |t - t_j|) over the negative ones, t the frame (int(key)): both change by at most step
    per frame of key time, so the value between them does (keys 0 and 4: four frames' worth), and it is the least
    that meets every need. Then bounded by reach {frame: signed deg} (between 0 and it): 'clipped' [frames that bound
    cut], where the arm plays the bake's own (reach's end) or the performer's (0) and the rate is not the guard's.
    'infeasible' [frames where a positive and a negative need lie closer than the rate lets the give-back turn
    between them, L > H]: the clearance wins, a need frame takes its need and any other the ramp of the nearer need's
    sign (L or H), so the step above the rate falls between the two signs only, said by the frames named."""
    t = {k: (float(times[k]) if times is not None else int(k)) for k in keys}
    lo = [(t[j], v) for j, v in need.items() if v > 0.0]
    hi = [(t[j], v) for j, v in need.items() if v < 0.0]
    zt = [t[j] for j in zero if j in t]
    dev, clipped, infeasible = {}, [], []
    for k in keys:
        top = max([v - step * abs(t[k] - tj) for tj, v in lo] or [-float('inf')])
        bot = min([v + step * abs(t[k] - tj) for tj, v in hi] or [float('inf')])
        if top > bot + 1e-12:
            infeasible.append(k)
            near_lo = min(abs(t[k] - tj) for tj, _ in lo)
            near_hi = min(abs(t[k] - tj) for tj, _ in hi)
            v = need[k] if k in need else (top if near_lo <= near_hi else bot)
        else:
            v = min(max(0.0, top), bot)
        if zt:
            cap = min(step * abs(t[k] - tz) for tz in zt)
            if abs(v) > cap + 1e-12:
                v = max(-cap, min(cap, v))
                if zeroed is not None and k not in zero:      # a need short of its zero-bound ramp
                    zeroed.append(k)
        r = reach.get(k, 0.0)
        c = max(min(v, max(r, 0.0)), min(r, 0.0))
        if abs(c - v) > 1e-12:
            clipped.append(k)
        if abs(c) > 1e-12:
            dev[k] = c
    return dev, clipped, infeasible


class ClearanceGauge:
    """What a free arm's guards keep to, per part and per capsule: the landed gate (mocap_retarget_run.
    free_arm_check) fails a frame where any part (forearm, hand) ends under min(margin, its own reference gap to that
    capsule), so a guard that read only the least gap of the arm could leave a hand deeper in one capsule behind a
    forearm already deeper in another (the walk's right arm, frames 24, 25, 57-59). clr {frame: (cm, capsule)} and
    detail {frame: {'capsule/piece': cm}} (arm_body_clearance's, detail None: the least gap alone) are the reference.
    'before' {frame: (min(margin, reference least), capsule)}; relate() maps a measurement onto that same scale:
    before + the worst of (the least against the reference's least, each part-capsule pair against its own
    min(margin, reference)), so the guards' one comparison now < min(margin, before) holds exactly where no pair (and
    not the least) ends worse, and a search that raises it raises the worst pair. Each pair's floor is part_floor's
    (a pair the reference has no gap for gets the margin), the landed gate's rule (parts_worse) with its tolerance
    (PART_TOL_CM: a pair that close under its floor is not asked for: the third review's Charleston left arm, a
    forearm 0.0008 cm under its floor on frame 13 ramped 41.7 deg of elbow over 22 frames). The least against the
    reference's least keeps the guards' own 1e-6 (cd8f324's), stricter than the gate. excused {frame: {'capsule/piece':
    why}}: the reference's excused pairs (arm_body_clearance's detail_excused). why {frame: the pair that set the
    frame's value, its candidate and reference gap and floor} (the last measured), for the record."""

    def __init__(self, clr, detail, margin, excused=None):
        self.margin = margin
        self.clr = dict(clr or {})
        self.detail = None if detail is None else dict(detail)
        self.excused = dict(excused or {})
        self.before = {k: (min(margin, v[0]), v[1]) for k, v in self.clr.items()}
        self.why = {}
        self.each = None

    def relate(self, now, detail=None):
        out = {}
        for k, v in now.items():
            if k not in self.before:
                out[k] = v
                continue
            b = self.before[k][0]
            m, name = v[0] - b, v[1]
            info = {'pair': 'least', 'cm': v[0], 'ref_cm': self.clr[k][0], 'floor_cm': b, 'why': None}
            if self.detail is not None:
                ref, ex = self.detail.get(k) or {}, self.excused.get(k) or {}
                for p, g in ((detail or {}).get(k) or {}).items():
                    fl, why = part_floor(p, ref, ex, self.margin)
                    d = g - fl
                    if -PART_TOL_CM <= d < 0.0:
                        d = 0.0                 # within the verdict's tolerance: the gate does not fail it either
                    if d <= m:                  # a tie names the pair (the least is some pair's gap)
                        m, name = d, p
                        info = {'pair': p, 'cm': g, 'ref_cm': ref.get(p), 'floor_cm': fl, 'why': why}
                        if self.each is not None:       # a merged gauge: each source's own gap for the pair
                            info['ref_each_cm'] = [((e or {}).get(k) or {}).get(p) for e in self.each]
            self.why[k] = info
            out[k] = (b + m, name)
        return out

    def measure(self, frames, parents, roles, prof, side, unsampled=None):
        det = {}
        now = arm_body_clearance(frames, parents, roles, prof, side, unsampled=unsampled, detail=det)
        return self.relate(now, det)

    @classmethod
    def stricter(cls, a, b):
        """Each frame, each pair, the higher of the two floors (the stricter), each computed as the gauge itself
        computes it (part_floor): a pair one gauge measured a frame on and has no gap for gets the margin there, so a
        pair one side lacks is never floored on the other side's small gap; a tie keeps the reason (excused, or no
        gap). A frame only one gauge read keeps that one's pairs. Any excuse is kept with a measured floor (the pair
        then says both)."""
        clr = {k: (b.clr[k] if k in b.clr and (k not in a.clr or b.clr[k][0] > a.clr[k][0]) else a.clr[k])
               for k in set(a.clr) | set(b.clr)}
        det, exc = {}, {}
        for k in set(a.detail or {}) | set(b.detail or {}):
            read = [g for g in (a, b) if k in (g.detail or {})]
            det[k], exc[k] = {}, {}
            pairs = set()
            for g in read:
                pairs |= set(g.detail[k]) | set(g.excused.get(k) or {})
            for p in pairs:
                best = None
                for g in read:
                    d, x = g.detail[k], g.excused.get(k) or {}
                    fl, why = part_floor(p, d, x, g.margin)         # each gauge's floor by its own margin
                    if best is None or fl > best[0] or (fl == best[0] and why is not None and best[1] is None):
                        best = (fl, why, d.get(p))
                if best[2] is not None:
                    det[k][p] = best[2]
                    ex = next((g.excused.get(k, {}).get(p) for g in read if (g.excused.get(k) or {}).get(p)), None)
                    if ex is not None:
                        exc[k][p] = ex
                else:
                    exc[k][p] = best[1]
        out = cls(clr, det, max(a.margin, b.margin), exc)
        out.each = (a.detail, b.detail)         # both gauges' measured detail, for the record (relate's why)
        return out


# PART_TOL_CM: the one tolerance of the per-part rule (part_floor): a part this close under its floor is not worse,
# in the landed gate (parts_worse) and the guards (ClearanceGauge) alike.
PART_TOL_CM = 1e-3
PART_NO_CONTACT = 'no gap on the reference: the margin is its floor'


def part_floor(pair, ref, ref_excused, margin):
    """(floor cm, why): the least gap the part-capsule pair ('capsule/piece') may end at on a frame whose reference
    detail is ref {pair: cm} and excused pairs ref_excused {pair: why}: min(margin, the reference's gap); a pair the
    reference excused (the arm leaving a capsule that holds its shoulder) or has no gap for at all: the margin (it had
    no contact to inherit), with the reason, so the change from excused to measured is seen (why None: measured on
    the reference). A pair with stations of both (some measured, some excused) floors on its measured gap and keeps
    its excuse as the why, so the record says both."""
    if pair in ref:
        ex = (ref_excused or {}).get(pair)
        return min(margin, ref[pair]), (None if ex is None else '%s (its other stations measured)' % ex)
    if pair in (ref_excused or {}):
        return margin, ref_excused[pair]
    return margin, PART_NO_CONTACT


def parts_worse(now, ref, ref_excused, margin, tol=PART_TOL_CM):
    """{pair: {'cm', 'ref_cm', 'floor_cm', 'why'}}: the pairs of one frame's detail now {pair: cm} that end under
    their part_floor by more than tol."""
    out = {}
    for p, g in (now or {}).items():
        fl, why = part_floor(p, ref or {}, ref_excused, margin)
        if g < fl - tol:
            out[p] = {'cm': round(g, 4), 'ref_cm': None if p not in (ref or {}) else round(ref[p], 4),
                      'floor_cm': round(fl, 4), 'why': why}
    return out


def _gauge_of(entry, margin):
    """A ClearanceGauge from a base entry (clearance, unsampled[, detail[, excused]])."""
    return ClearanceGauge(entry[0], entry[2] if len(entry) > 2 else None, margin,
                          entry[3] if len(entry) > 3 else None)


def _rate_guard(keys, before, margin, measure, apply, reach, step, need=None, zero=(), times=None, explain=None):
    """GUARD_RATE's search. apply(dev) puts a give-back {frame: signed deg} on the model; measure(keys) reads the
    clearance {frame: (cm, ...)} as it stands. A frame is bad where it is measured under min(margin, before's) (a
    frame before does not have is not read here: free_arm_align reports it). Each bad frame asks for a need: from
    its give-back as it stands toward reach {frame: signed deg, the most it may take}, every other frame's as it
    stands, probed in GUARD_STEP_DEG steps to the first probe that restores it, then bisected to GUARD_TOL_DEG
    against the probe before. The clearance is not monotone in the give-back (the hand clears one capsule and nears
    another; an excused station comes or goes), so what this finds is a give-back that restores the frame with one
    a tolerance less that does not, the least on the probe grid: a clear stretch narrower than a probe step can be
    passed over. A frame no probe restores asks for all of its reach. The give-back is _rate_fit's of the needs (zero
    and times passed through: frames held at 0, the rate's positions; 'zeroed' the frames that zero cut), and
    every frame is read again, up to GUARD_ROUNDS. Then each need, smallest first, is searched down to the least
    (0: dropped) that leaves every frame it moves restored, so one another leg or a neighbour's ramp has made
    needless goes; a frame still short (for another leg to finish) keeps all it has. The end is read once more: a frame still bad is 'unresolved'. need: an earlier pass's needs to start from.
    {'dev', 'need', 'clipped', 'infeasible', 'unresolved', 'zeroed', 'requested'}: requested {frame: explain(frame)}
    read when the frame was first found bad (explain: the measure's own account of it, e.g. ClearanceGauge.why)."""
    need = dict(need or {})
    meas = [k for k in keys if k in before]
    requested = {}

    def fit(nd):
        tally('guard_fit')
        return _rate_fit(keys, nd, reach, step, zero=zero, times=times)[0]

    def bad_at(ks, dv):
        tally('guard_read')
        apply(dv)
        if not ks:
            return []
        now = measure(ks)
        return [k for k in ks if k in now and now[k][0] < min(margin, before[k][0]) - 1e-6]

    dev = fit(need)
    for _ in range(GUARD_ROUNDS):
        tally('guard_round')
        bad = bad_at(meas, dev)
        if explain is not None:
            for k in bad:
                if k not in requested:
                    requested[k] = explain(k)
        grew = False
        for k in bad:
            r = reach.get(k, 0.0)
            if abs(r) < 1e-12:
                continue                        # nothing to give back there
            s = 1.0 if r > 0.0 else -1.0
            lo = d = max(0.0, dev.get(k, 0.0) * s)
            hi, trial = None, dict(dev)
            while d < abs(r) - 1e-12:
                d = min(abs(r), d + GUARD_STEP_DEG)
                trial[k] = s * d
                if not bad_at([k], trial):
                    hi = d
                    break
                lo = d
            if hi is None:
                hi = abs(r)                     # all of it, ramped like any need: the bake's own there
            else:
                while hi - lo > GUARD_TOL_DEG:
                    mid = 0.5 * (lo + hi)
                    trial[k] = s * mid
                    if bad_at([k], trial):
                        lo = mid
                    else:
                        hi = mid
            if need.get(k, 0.0) * s < hi - 1e-12:
                need[k] = s * hi
                grew = True
        if not grew:
            break
        dev = fit(need)
    was = set(bad_at(meas, dev))
    for k in sorted(need, key=lambda j: abs(need[j])):

        def keeps(v):
            nd = dict(need)
            if v:
                nd[k] = v
            else:
                nd.pop(k)
            dv = fit(nd)
            moved = [j for j in meas if abs(dv.get(j, 0.0) - dev.get(j, 0.0)) > 1e-12]
            if was & set(moved):                # a frame still short (another leg's to finish) keeps all it has
                return False, nd, dv
            return not bad_at(moved, dv), nd, dv

        s = 1.0 if need[k] > 0.0 else -1.0
        ok, nd, dv = keeps(0.0)
        if not ok:
            lo, hi = 0.0, abs(need[k])
            while hi - lo > GUARD_TOL_DEG:
                mid = 0.5 * (lo + hi)
                good, n2, d2 = keeps(s * mid)
                if good:
                    hi, nd, dv = mid, n2, d2
                else:
                    lo = mid
            ok = hi < abs(need[k]) - 1e-12
        if ok:
            need, dev = nd, dv
    zeroed = []
    dev, clipped, infeasible = _rate_fit(keys, need, reach, step, zero=zero, zeroed=zeroed, times=times)
    unresolved = sorted(bad_at(meas, dev), key=int)
    return {'dev': dev, 'need': need, 'clipped': clipped, 'infeasible': infeasible, 'unresolved': unresolved,
            'zeroed': zeroed, 'requested': requested}


def corrected_frames(leg, g):
    """{frame: {'leg', 'direct', 'deg', 'pair', 'cm', 'ref_cm', 'floor_cm', 'why'}}: each frame a guard leg (g:
    _rate_guard's record) gave back on. direct: the frame asked for it itself (its need kept), with the part-capsule
    pair that set it bad when first read (signed candidate and reference gaps and the floor); else it was moved by the
    rate fit's ramp toward a neighbour's need (pair None)."""
    out = {}
    req = g.get('requested') or {}
    for k, v in (g.get('dev') or {}).items():
        if abs(v) <= 1e-9:
            continue
        info = req.get(k) or {}
        direct = abs((g.get('need') or {}).get(k, 0.0)) > 1e-12
        out[k] = {'leg': leg, 'direct': direct, 'deg': round(v, 4),
                  'pair': info.get('pair') if direct else None,
                  'cm': None if not direct or info.get('cm') is None else round(info['cm'], 4),
                  'ref_cm': None if not direct or info.get('ref_cm') is None else round(info['ref_cm'], 4),
                  'floor_cm': None if not direct or info.get('floor_cm') is None else round(info['floor_cm'], 4),
                  'why': info.get('why') if direct else None}
    return out


def _guard_record(dev, need, unresolved, margin, uns, what, rate, weights=None, reach=None):
    """the guard's record: 'frames' given back, 'least' (the least share of the played turn kept: weights', else
    1 - give-back / reach), 'most_deg', 'deg' {frame: give-back}, 'needs' (frames that asked), 'unresolved',
    'weights', the rate, 'margin_cm', 'frames_unsampled', 'reason'."""
    eased = {k: v for k, v in dev.items() if abs(v) > 1e-9}
    least = 1.0
    if weights is not None:
        least = min(weights.values()) if weights else 1.0
    elif reach:
        least = min([1.0] + [max(0.0, 1.0 - abs(v) / abs(reach[k])) for k, v in eased.items()
                             if abs(reach.get(k, 0.0)) > 1e-9])
    return {'frames': len(eased), 'least': round(least, 4),
            'most_deg': round(max([0.0] + [abs(v) for v in eased.values()]), 4),
            'deg': {k: round(v, 4) for k, v in eased.items()}, 'needs': len(need), 'unresolved': unresolved,
            'weights': {k: round(w, 4) for k, w in (weights or {}).items()}, 'rate_deg_per_s': GUARD_RATE_DEG_PER_S,
            'rate_deg_per_frame': round(rate, 6), 'margin_cm': margin, 'frames_unsampled': len(uns),
            'reason': ('%s would take the forearm or hand into the body (or deeper) on %d frame(s): given back there, '
                       'at most %g deg per frame' % (what, len(need), round(rate, 6))) if eased
            else '%s keeps the arm as clear as the bake' % what}


# THE SHOULDER PUSH (w36; it replaces round 27's rate-bound shoulder search): with the rest's aim on the pair (THE REST
# PAIR'S AIM) a free arm plays the performer's chest-relative upper arm, so its hand passes where the performer's
# passed, through the hero's thighs, hips and trunk where the hero is wider. Each frame the arm is pushed out by the
# least abduction that brings its forearm and hand (arm_body_clearance on the body capsules) back to the margin: the
# upper arm turned about the chest's front-to-back axis through its joint (shoulder_frames: square to the torso's axis
# and the outward line; component space W, written as the correction C = P^-1 W P on the upper arm in its clavicle's
# frame, P the clavicle as played: shoulder_corr, model.corr), read on the arm as intended (the performer's flexion,
# the own axis whole) and with the own axis off (what the ease may give back to), the lesser of the two. The need is
# searched outward in SHOULDER_PUSH_STEP_DEG steps up to SHOULDER_PUSH_MAX_DEG, then halved down to
# SHOULDER_PUSH_TOL_DEG, to the margin plus SHOULDER_PUSH_PAD_CM (the gate below allows no tolerance; the pad keeps a
# float32 key's landing on the right side of it). A frame no turn within the reach restores is 'short' and always a
# problem (SHOULDER_PUSH_SHORT); it is pushed to the turn that clears it most only where that turn gains at least
# SHOULDER_PUSH_SHORT_SHARE of what the frame lacks, else not pushed for at all (one glitch frame deep in a capsule
# does not hold the arm out at the reach). The push played is the least that meets every frame's need at a bounded
# rate (push_envelope, a rate-bounded dilation): push(t) = max over s of need(s) - the most the push may turn between
# s and t, on each edge the tighter of GUARD_RATE_DEG_PER_S and SHOULDER_WRIST_CM_S at the wrist's lever (its distance
# to the shoulder joint, at least its distance to the turn's axis: shoulder_rate), planned on the arm's straight reach
# (arm_reach: the most that lever can be whatever the elbow legs then do). Never under a frame's need, never faster
# than the bound, reaching a need before its frame and leaving after it by exactly as long as the rate asks; no
# smoothing on top (a centred mean would dip under a peak's need or overshoot by its half-width). free_arm_steps reads
# the push as played against the same absolute bound at the lever measured on the arm as written, and the landed check
# again on the keys as they landed. A frame whose best turn clears the margin but not its pad (SHOULDER_PUSH_PAD_CM,
# landing headroom) takes that turn and is not short. Held above a frame's own
# need, the push can take the arm onto another shape where the gap closes again further out ('left'); the elbow legs
# finish what the push leaves, measured with it in place. A pushed arm is then gated on the absolute margin
# (FREE_ARM_UNDER_MARGIN) as well as on the bake the pair before the swing would have made (free_arm_align's
# shipped). Replayed: FREE_ELBOW's note.
SHOULDER_PUSH_MAX_DEG = 45.0
SHOULDER_PUSH_STEP_DEG = 1.0
SHOULDER_PUSH_TOL_DEG = 0.01
SHOULDER_PUSH_PAD_CM = 0.01
SHOULDER_PUSH_SHORT_SHARE = 0.5
SHOULDER_WRIST_CM_S = 25.0
# a frame the push could not bring to the margin within its reach (named with its gap, the best turn's and whether
# it was taken): always a problem, whatever the elbow legs then do
SHOULDER_PUSH_SHORT = 'shoulder_push_short'
# a pushed arm's forearm or hand under the margin on a frame, by how much (no tolerance): a problem unless the bake the
# pair before the swing would have made (shipped) was already under it there and this is no worse than that
FREE_ARM_UNDER_MARGIN = 'free_arm_under_margin'


def _ones():
    return {'l': 1.0, 'r': 1.0}


def pushed_sides(shoulder, sides):
    """The sides THE SHOULDER PUSH runs on: shoulder True every one of sides, False or None none, else the sides it
    names (a collection of 'l' / 'r')."""
    if shoulder is True:
        return set(sides)
    if not shoulder:
        return set()
    return set(shoulder) & set(sides)


def shoulder_frames(model, roles, side):
    """{frame: (unit abduction axis, component space; the rotation P of the upper arm's own parent, the frame its
    correction is written in; the shoulder joint)}: the axis through the upper arm's joint, square to the torso's
    axis (_torso_down) and the outward line (_outward) in its frontal plane, a positive turn about it taking the arm
    out; all off the bake (the stage turns no torso, clavicle or bone between them and the upper arm)."""
    ua = roles['upperarm_' + side]
    par = model.parents[ua]
    out = {}
    for k in model.keys:
        fr = model.frames[k]
        down = _torso_down(fr, roles)
        o = _outward(fr, roles, side)
        o = [o[i] - down[i] * sum(o[j] * down[j] for j in range(3)) for i in range(3)]
        a = _cross3(down, [c / _norm(o) for c in o])
        out[k] = ([c / _norm(a) for c in a], _m(fr[par][1]), list(fr[ua][0]))
    return out


def shoulder_corr(axes, k, deg):
    """The upper arm's correction [w, x, y, z] in its clavicle's frame for a turn of deg about frame k's abduction
    axis: P^-1 W P."""
    a, p, _ = axes[k]
    w = acclaim.matrix_from_quat(_axis_angle_q(a, math.radians(deg)))
    return acclaim._normalise(acclaim.quat_from_matrix(acclaim.mat_mul(acclaim.mat_mul(acclaim.transpose(p), w), p)))


def played_shoulder(model, roles, side, played=None, keys=None):
    """({frame: the shoulder's turn as played, signed deg about that frame's abduction axis}, (the largest turn about
    any other axis, deg; its frame)): the upper arm's component turn on the arm as played (model.corr in; or played,
    {frame: {bone: (pos, rot)}}, e.g. the keys as they landed) against the same arm with no correction, W = R_played
    R_bare^-1 (its parent untouched), read off the arm, not the plan. keys: the frames to read (model.keys)."""
    ua = roles['upperarm_' + side]
    if played is None:
        played = model.frames_at(_ones(), corr=getattr(model, 'corr', None))
    bare = model.frames_at(_ones())
    axes = shoulder_frames(model, roles, side)
    val, off = {}, (0.0, None)
    for k in (model.keys if keys is None else keys):
        w = acclaim._normalise(acclaim.quat_from_matrix(acclaim.mat_mul(
            _m(played[k][ua][1]), acclaim.transpose(_m(bare[k][ua][1])))))
        a = axes[k][0]
        tw = 2.0 * math.atan2(sum(w[i + 1] * a[i] for i in range(3)), w[0])
        tw = (tw + math.pi) % (2.0 * math.pi) - math.pi
        rest = acclaim.mat_mul(acclaim.matrix_from_quat(w),
                               acclaim.transpose(acclaim.matrix_from_quat(_axis_angle_q(a, tw))))
        val[k] = math.degrees(tw)
        if _rot_angle(rest) > off[0]:
            off = (_rot_angle(rest), k)
    return val, off


def wrist_lever(frames, roles, side, keys):
    """{frame: cm}: the wrist's (the hand's joint) distance to the shoulder joint (the upper arm's), the most it can be
    from any axis through that joint: what a turn there moves it by per radian, at most."""
    ua, ha = roles['upperarm_' + side], roles['hand_' + side]
    return {k: _norm([frames[k][ha][0][i] - frames[k][ua][0][i] for i in range(3)]) for k in keys}


def arm_reach(frames, roles, side, keys):
    """{frame: cm}: the upper arm's length plus the forearm's (shoulder joint to elbow, elbow to wrist), the most
    wrist_lever can be whatever the elbow does: the push plans its rate on this, so the elbow legs that follow it
    (which turn the elbow and lengthen the lever) cannot take the push over the bound read on the arm as written."""
    ua, la, ha = roles['upperarm_' + side], roles['lowerarm_' + side], roles['hand_' + side]
    return {k: _norm([frames[k][la][0][i] - frames[k][ua][0][i] for i in range(3)])
            + _norm([frames[k][ha][0][i] - frames[k][la][0][i] for i in range(3)]) for k in keys}


def shoulder_rate(keys, lever, dt):
    """{frame: deg per frame of key time on the edge from that frame to the next key}: THE SHOULDER PUSH's absolute
    bound, the tighter of GUARD_RATE_DEG_PER_S and SHOULDER_WRIST_CM_S over the edge's longer lever (wrist_lever)."""
    out = {}
    for a, b in zip(keys, keys[1:]):
        lv = max(lever.get(a, 0.0), lever.get(b, 0.0))
        wrist = math.degrees(SHOULDER_WRIST_CM_S / lv) if lv > 1e-9 else GUARD_RATE_DEG_PER_S
        out[a] = min(GUARD_RATE_DEG_PER_S, wrist) * dt
    return out


def push_envelope(keys, need, rate):
    """{frame: deg}: THE SHOULDER PUSH's push over keys (frame strings) from need {frame: deg >= 0, 0 where absent}:
    the rate-bounded dilation push(t) = max_s (need(s) - the most the push may turn between s and t), rate {frame:
    deg per frame of key time on the edge to the next key} (shoulder_rate). Never under a need, never stepping faster
    than the rate: a forward and a backward pass, each frame the larger of its need and its neighbour's push less the
    edge's allowance. A need that is not a finite number raises (nothing to bound)."""
    v = []
    for k in keys:
        x = need.get(k, 0.0)
        if not _finite_number(x):
            raise ValueError('the shoulder push\'s need at frame %s is not a finite number: %r' % (k, x))
        v.append(max(0.0, float(x)))
    allow = [rate[a] * (int(b) - int(a)) for a, b in zip(keys, keys[1:])]
    d = list(v)
    for i in range(1, len(d)):
        d[i] = max(d[i], d[i - 1] - allow[i - 1])
    for i in range(len(d) - 2, -1, -1):
        d[i] = max(d[i], d[i + 1] - allow[i])
    return {k: d[i] for i, k in enumerate(keys)}


def shoulder_push(model, parents, roles, prof, side, margin, dt):
    """THE SHOULDER PUSH above, on one arm (prof: the body capsules, _body_only): puts the push on model.corr[side]
    and returns the record {'deg' {frame: deg out, as played}, 'need' {frame: deg}, 'short' [frames the reach did not
    bring to the margin], 'short_detail' {frame: {'cm', 'best_cm', 'best_deg', 'taken'}}, 'left' [frames still under
    the margin with the push played], 'frames', 'need_frames', 'need_median_deg', 'need_most_deg', 'most_deg',
    'speed_deg_s' (the push's fastest change), 'wrist_cm_s' (the most the turn rate moves the wrist: rate x the arm's
    reach, arm_reach), 'rate_deg_s' {'least', 'most'} (the bound over the take), 'lever_cm' {'least', 'most'} (the
    reach it was planned on), 'reach_deg', 'margin_cm',
    'aim_cm' (margin + SHOULDER_PUSH_PAD_CM), 'corrected' {frame: corrected_frames' entry, leg 'shoulder'; on a frame
    that needed it, the capsule and gap it was read at}}."""
    ua = roles['upperarm_' + side]
    keys = model.keys
    axes = shoulder_frames(model, roles, side)
    model.corr = dict(getattr(model, 'corr', None) or {})
    model.corr.pop(side, None)
    joints = len(PUSH_JOINT_ROLES)
    aim = margin + SHOULDER_PUSH_PAD_CM
    lever = arm_reach(model.frames_at(_ones()), roles, side, keys)
    rate = shoulder_rate(keys, lever, dt)

    def apply(dv):
        mine = {k: [shoulder_corr(axes, k, v)] + [list(_IDENT_Q)] * (joints - 1)
                for k, v in dv.items() if abs(v) > 1e-12}
        if mine:
            model.corr[side] = mine
        else:
            model.corr.pop(side, None)

    def least(ks):
        # the least gap of the forearm and hand, the own axis whole and off (the ease's two ends): the lesser
        got = arm_body_clearance(model.frames_at(_ones(), keys=ks, corr=model.corr), parents, roles, prof, side)
        out = {k: v for k, v in got.items()}
        if ua in model._align:
            saved = model._ease
            model._ease = dict(saved)
            model._ease.update({(k, ua): 0.0 for k in ks})
            try:
                off = arm_body_clearance(model.frames_at(_ones(), keys=ks, corr=model.corr), parents, roles, prof,
                                         side)
            finally:
                model._ease = saved
            out = {k: (off[k] if k in off and off[k][0] < v[0] else v) for k, v in out.items()}
        return out
    apply({})
    now = least(keys)
    need, short = {}, {}
    for k in keys:
        if k not in now or now[k][0] >= aim:
            continue

        def gap(a):
            apply({k: a})
            got = least([k]).get(k)
            return -math.inf if got is None else got[0]
        lo, hi, best = 0.0, None, (now[k][0], 0.0)
        a = SHOULDER_PUSH_STEP_DEG
        while a <= SHOULDER_PUSH_MAX_DEG + 1e-9:
            g = gap(a)
            if g > best[0] + 1e-9:
                best = (g, a)
            if g >= aim:
                hi = a
                break
            lo = a
            a += SHOULDER_PUSH_STEP_DEG
        if hi is None and best[0] >= margin:
            # the pad not reached but the margin is (the pad is landing headroom, not a margin): the best turn,
            # not short; the gate reads the absolute margin on what lands
            need[k] = best[1]
            continue
        if hi is None:
            # short: the best turn only where it gains at least the share of what the frame lacks
            taken = best[0] - now[k][0] >= SHOULDER_PUSH_SHORT_SHARE * (aim - now[k][0])
            need[k] = best[1] if taken else 0.0
            short[k] = {'cm': round(now[k][0], 4), 'best_cm': round(best[0], 4), 'best_deg': round(best[1], 4),
                        'taken': taken, 'against': now[k][1]}
            continue
        while hi - lo > SHOULDER_PUSH_TOL_DEG:
            mid = 0.5 * (lo + hi)
            if gap(mid) >= aim:
                hi = mid
            else:
                lo = mid
        need[k] = hi
    push = push_envelope(keys, need, rate)
    apply(push)
    # the push held above a frame's own need can take the arm onto another shape there (a gap that closes again
    # further out): said, and the elbow legs, measured with the push in place, finish it
    after = least(keys)
    left = sorted((k for k, v in after.items() if v[0] < margin), key=int)
    speed, wrist = 0.0, 0.0
    for a, b in zip(keys, keys[1:]):
        n = int(b) - int(a)
        if n > 0:
            w = abs(push[b] - push[a]) / (n * dt)
            speed = max(speed, w)
            wrist = max(wrist, math.radians(w) * max(lever[a], lever[b]))
    nz = sorted(v for v in need.values() if v > 1e-9)
    corrected = {}
    for k, v in push.items():
        if v <= 1e-9:
            continue
        direct = need.get(k, 0.0) > 1e-9
        corrected[k] = {'leg': 'shoulder', 'direct': direct, 'deg': round(v, 4),
                        'pair': now[k][1] if direct else None, 'cm': round(now[k][0], 4) if direct else None,
                        'ref_cm': None, 'floor_cm': margin if direct else None, 'why': None}
    rates = [r / dt for r in rate.values()]
    return {'deg': {k: round(v, 4) for k, v in push.items() if v > 1e-9},
            'need': {k: round(v, 4) for k, v in need.items()}, 'short': sorted(short, key=int),
            'short_detail': {k: short[k] for k in sorted(short, key=int)}, 'left': left,
            'frames': len(corrected), 'need_frames': len(nz),
            'need_median_deg': round(nz[len(nz) // 2], 4) if nz else 0.0, 'need_most_deg': round(nz[-1], 4) if nz else 0.0,
            'most_deg': round(max([0.0] + list(push.values())), 4), 'speed_deg_s': round(speed, 4),
            'wrist_cm_s': round(wrist, 4),
            'rate_deg_s': {'least': round(min(rates), 4) if rates else None,
                           'most': round(max(rates), 4) if rates else None},
            'lever_cm': {'least': round(min(lever.values()), 4), 'most': round(max(lever.values()), 4)},
            'reach_deg': SHOULDER_PUSH_MAX_DEG, 'margin_cm': margin, 'aim_cm': aim,
            'corrected': {k: corrected[k] for k in sorted(corrected, key=int)}}


def shoulder_wrist(played, bare, roles, side, keys, dt):
    """What the shoulder's correction adds to the wrist (the hand's joint), per frame: {'disp_cm' {frame: cm},
    'speed_cm_s' {frame: cm/s, the change of that displacement to the next frame over its key time}, 'most_disp_cm',
    'most_speed_cm_s'}."""
    ha = roles['hand_' + side]
    d = {k: [played[k][ha][0][i] - bare[k][ha][0][i] for i in range(3)] for k in keys}
    disp = {k: round(_norm(v), 4) for k, v in d.items()}
    speed = {}
    for a, b in zip(keys, keys[1:]):
        n = int(b) - int(a)
        if n > 0:
            speed[a] = round(_norm([d[b][i] - d[a][i] for i in range(3)]) / (n * dt), 4)
    return {'disp_cm': disp, 'speed_cm_s': speed, 'most_disp_cm': max(disp.values(), default=0.0),
            'most_speed_cm_s': max(speed.values(), default=0.0)}


def free_elbow_guard(model, parents, roles, profile, sides, base, dt=STAGE_DT, shoulder=False):
    """{side: record}: guards the elbows model._elbow plays on `sides` (FREE_ELBOW's guard, GUARD_RATE): the arm with
    its elbow so played and its own axis off may end no frame worse than the bake (base: {side: (arm_body_clearance of
    the bake on the body capsules, unsampled[, its detail])}) or the margin: with the detail, each part against each
    capsule (ClearanceGauge, the landed gate's reading). shoulder (True: every side; a collection: those sides): the
    arm is first pushed out (THE SHOULDER PUSH, recorded under 'shoulder'), the legs measured with it in place and
    keeping to the margin plus SHOULDER_PUSH_PAD_CM, as the push does. Two legs give back toward the bake's elbow, each
    through _rate_guard (the least that restores its frames, changing no faster than GUARD_RATE_DEG_PER_S x dt per
    frame of key time), in ELBOW_GUARD_ORDER and again from their needs until a pass leaves no frame unrestored (at
    most ELBOW_GUARD_PASSES), then once more each to drop what the other made needless: 'side', the forearm out of its
    hinge plane toward the bake's own sideways bend (never further, never the other way), and 'flex', its in-plane
    flexion toward the bake's: one angle, so one bound holds on all of it, reaching no further than straight where the
    performer is not past it; only on a frame both legs leave unrestored does its reach go on past straight as far as
    the bake's flexion ('past_straight', none on the replays). All of both legs is the bake's elbow, so a frame
    neither restores plays the bake there, ramped like any other ('unresolved': the read says it). Side first
    (ELBOW_GUARD_ORDER, measured): the hand gets off the hips sideways, so a few degrees of the bake's bend restore
    what the flexion alone could not by giving all of it back (the walk's right arm, review frames 37-39: 3.9 deg
    sideways against 23 deg of flexion, which ramped over 31-41 and bent the elbow to 2-8 deg through the reviewed
    backswing). Read whether or not the upper arm has an own-axis rule. record: _guard_record's of the flexion
    ('deg', signed), with 'sideways' {frame: deg out of the plane}, 'past_straight' {frame: deg past the performer's
    floor}, 'clipped' / 'infeasible' {leg: [frames]} (_rate_fit's), 'sideways_most_deg', 'order', and 'frames' either
    leg gave back on."""
    prof = _body_only(profile)
    margin0 = float((prof.get('colliders') or {}).get('margin_cm', 0.0))
    pushed = pushed_sides(shoulder, sides)
    step = GUARD_RATE_DEG_PER_S * dt
    out = {}
    own = dict(model._ease)
    for s in sides:
        ua, la = roles.get('upperarm_' + s), roles.get('lowerarm_' + s)
        if la not in model._elbow:
            continue
        margin = margin0 + (SHOULDER_PUSH_PAD_CM if s in pushed else 0.0)
        entry = base.get(s) or ({}, {})
        uns = entry[1]
        gauge = _gauge_of(entry, margin)     # per part and capsule, where the base carries the detail
        before = gauge.before
        src = dict(model._elbow[la])
        if not before:
            out[s] = _guard_record({}, {}, [], margin, uns, 'the performer\'s elbow', step)
            out[s]['reason'] = 'nothing measured on the bake (no body capsule, or none sampled): not guarded'
            continue
        hand = model._hinge[la][1]
        sh = shoulder_push(model, parents, roles, prof, s, margin0, dt) if s in pushed else None
        inp, side = {}, {}
        for k in model.keys:                    # the bake's elbow: in-plane flexion and sideways bend (deg)
            loc = model.baked_q_m(k, la)
            th, nn = model.flexion(k, la, loc)
            f = acclaim.mat_vec(loc, model.t[k, hand])
            f = [c / _norm(f) for c in f]
            inp[k] = th
            side[k] = math.degrees(math.asin(max(-1.0, min(1.0, sum(f[i] * nn[i] for i in range(3))))))
        # the in-plane reach: toward the bake's flexion, no further than straight where the performer is not past it
        floor = {k: max(inp[k], min(src[k], 0.0)) - src[k] for k in model.keys}
        off = dict(own)
        off.update({(k, ua): 0.0 for k in model.keys})

        def measure(keys):
            model._ease = off
            got = gauge.measure(model.frames_at({'l': 1.0, 'r': 1.0}, keys=keys, corr=getattr(model, 'corr', None)),
                                parents, roles, prof, s)
            model._ease = own
            return got

        def put_side(dv):
            for k in model.keys:
                if abs(dv.get(k, 0.0)) > 1e-12:
                    model._elbow_out[(k, la)] = dv[k]
                else:
                    model._elbow_out.pop((k, la), None)

        def put_flex(dv):
            model._elbow[la] = {k: src[k] + dv.get(k, 0.0) for k in model.keys}
        put = {'side': put_side, 'flex': put_flex}
        reach = {}

        def legs():
            put_side({})
            put_flex({})
            reach.update({'side': side, 'flex': dict(floor)})
            got = {name: {'dev': {}, 'need': {}, 'clipped': [], 'infeasible': [], 'unresolved': []}
                   for name in ELBOW_GUARD_ORDER}

            def leg(name):
                was = got[name].get('requested') or {}
                got[name] = _rate_guard(model.keys, before, margin, measure, put[name], reach[name], step,
                                        need=got[name]['need'], explain=lambda k: dict(gauge.why.get(k) or {}))
                got[name]['requested'] = dict(got[name]['requested'], **was)     # the first reading of each frame
            for _ in range(ELBOW_GUARD_PASSES):     # each leg in turn, from its needs, until a pass leaves none
                for name in ELBOW_GUARD_ORDER:
                    leg(name)
                left = got[ELBOW_GUARD_ORDER[-1]]['unresolved']
                more = [k for k in left if abs(inp[k] - src[k] - reach['flex'][k]) > 1e-9]
                if not more:
                    break
                for k in more:                      # the last resort there: on past straight as far as the bake
                    reach['flex'][k] = inp[k] - src[k]
            for name in ELBOW_GUARD_ORDER:          # each leg's needs searched down once the other's are in
                leg(name)
            return got
        got = legs()
        last = got[ELBOW_GUARD_ORDER[-1]]
        dev, sdev = got['flex']['dev'], got['side']['dev']
        nz = lambda d: {k: round(v, 4) for k, v in d.items() if abs(v) > 1e-9}  # noqa: E731
        past = {k: v - floor[k] for k, v in dev.items() if abs(v) > abs(floor[k]) + 1e-9}
        out[s] = _guard_record(dev, got['flex']['need'], last['unresolved'], margin, uns, 'the performer\'s elbow',
                               step, reach={k: inp[k] - src[k] for k in model.keys})
        out[s].update(order=list(ELBOW_GUARD_ORDER), sideways=nz(sdev), past_straight=nz(past),
                      sideways_most_deg=round(max([0.0] + [abs(v) for v in sdev.values()]), 4),
                      frames=len(set(nz(dev)) | set(nz(sdev))),
                      clipped={n: list(g['clipped']) for n, g in got.items()},
                      infeasible={n: list(g['infeasible']) for n, g in got.items()})
        # each corrected frame, per leg: asked for directly (the pair that set it bad, its gaps and floor) or moved by
        # a rate fit's ramp (pair None)
        corrected = {}
        for name in ELBOW_GUARD_ORDER:
            for k, v in corrected_frames('elbow_' + name, got[name]).items():
                corrected.setdefault(k, []).append(v)
        for k, v in ((sh or {}).get('corrected') or {}).items():
            corrected.setdefault(k, []).append(v)
        out[s]['corrected'] = {k: corrected[k] for k in sorted(corrected, key=int)}
        if sh is not None:
            out[s]['shoulder'] = sh
            out[s]['frames'] = len(set(nz(dev)) | set(nz(sdev)) | set(sh['deg']))
    return out


def free_arm_ease(model, parents, roles, profile, sides, dt=STAGE_DT, base=None, pushed=()):
    """{side: record}: sets model._ease (OWN_AXIS_EASE above, GUARD_RATE) for the upper arms model._align turns on
    `sides`. The reference each frame may not end worse than: the bake with its elbow as model._elbow plays it
    (FREE_ELBOW, guarded against the bake by free_elbow_guard first), the own axis off; with base {side:
    (arm_body_clearance, unsampled)} (free_arm_align's: the bake, or the bake before the facing, the reference the
    elbow guard and the last read keep to; second review of 3b89fec: a reference of its own let the last read reject
    what this guard accepted), each frame the stricter of the two. The give-back is the turn's
    angle along the path its scale takes (ArmSwing.own_axis_turn_deg: _reaxed's scale is linear in it, and it runs
    past a half turn where the matrix angle would fold back), so weight = 1 - give-back / the frame's whole turn; a
    frame no part of it restores takes all of it (weight 0) through the same ramp. record: _guard_record's, with
    'weights' {frame: scale under 1}, 'clipped' and 'infeasible' (_rate_fit's). pushed (sides): arms THE SHOULDER
    PUSH ran on keep to the margin plus SHOULDER_PUSH_PAD_CM, as the push and the elbow guard did."""
    prof = _body_only(profile)
    margin0 = float((prof.get('colliders') or {}).get('margin_cm', 0.0))
    step = GUARD_RATE_DEG_PER_S * dt
    out = {}
    ease = dict(model._ease)
    for s in sides:
        ua = roles.get('upperarm_' + s)
        if ua not in model._align:
            continue
        margin = margin0 + (SHOULDER_PUSH_PAD_CM if s in pushed else 0.0)
        uns = {}
        model._ease = dict(ease)
        model._ease.update({(k, ua): 0.0 for k in model.keys})
        corr = getattr(model, 'corr', None)     # the shoulder's correction (THE SHOULDER PUSH) in, as written
        ref = model.frames_at({'l': 1.0, 'r': 1.0}, corr=corr)
        model._ease = {kk: w for kk, w in ease.items() if kk[1] != ua}
        theta = {k: model.own_axis_turn_deg(k, ua) for k in model.keys}
        d0, x0 = {}, {}
        gauge = ClearanceGauge(arm_body_clearance(ref, parents, roles, prof, s, unsampled=uns, detail=d0,
                                                  detail_excused=x0), d0, margin, x0)
        if base is not None and s in base:
            # each frame and pair kept to the stricter of the two: the guards' reference (what the last read keeps
            # to) and the arm as the elbow guard left it (this guard's own, never looser than that read's)
            gauge = ClearanceGauge.stricter(gauge, _gauge_of(base[s], margin))
            uns.update(base[s][1])
        before = gauge.before
        if not before:
            out[s] = _guard_record({}, {}, [], margin, uns, 'the full turn', step, weights={})
            out[s]['reason'] = 'nothing measured on the bake (no body capsule, or none sampled): not eased'
            continue

        def weights(dv):
            return {k: max(0.0, 1.0 - v / theta[k]) for k, v in dv.items() if v > 1e-9 and theta[k] > 1e-9}

        def apply(dv):
            e = {kk: w for kk, w in ease.items() if kk[1] != ua}
            e.update({(k, ua): w for k, w in weights(dv).items()})
            model._ease = e

        def measure(keys):
            return gauge.measure(model.frames_at({'l': 1.0, 'r': 1.0}, keys=keys, corr=corr), parents, roles, prof, s)
        g = _rate_guard(model.keys, before, margin, measure, apply, theta, step,
                        explain=lambda k: dict(gauge.why.get(k) or {}))
        ws = weights(g['dev'])
        ease = {kk: w for kk, w in ease.items() if kk[1] != ua}
        ease.update({(k, ua): w for k, w in ws.items()})
        model._ease = dict(ease)
        out[s] = _guard_record(g['dev'], g['need'], g['unresolved'], margin, uns, 'the full turn', step, weights=ws)
        out[s].update(clipped=list(g['clipped']), infeasible=list(g['infeasible']),
                      corrected={k: [v] for k, v in sorted(corrected_frames('own_axis', g).items(),
                                                           key=lambda kv: int(kv[0]))})
    model._ease = ease
    return out


# FREE_ARM_WORSE_THAN_BAKE: the free arm's last word (review of 4b824a3). Each free arm's forearm and hand, as the
# keys will play them (own axis and elbow, each eased), read once more against the bake itself, the independent
# reference: a frame under min(margin, the bake's) is listed with this code. The guards make none by construction;
# the read is what says so. A frame the bake was measured on and the played arm was not is ARM_UNMEASURED (never
# read as clear); the frames the bake itself was not measured on are counted ('frames_unmeasured_bake'), and none
# measured at all on an arm with its capsules is ARM_UNMEASURED too.
FREE_ARM_WORSE_THAN_BAKE = 'free_arm_worse_than_bake'
# FREE_ARM_GUARD_STEP (review of 012b7aa): the guards' own proof on the stage's grid. Per free arm, on the keys as
# written, the step per frame of key time of (a) the elbow's in-plane flexion less the performer's, (b) its bend out
# of the hinge plane, (c) the own axis' give-back (its whole turn less the turn played): one above the rate (plus
# GUARD_STEP_TOL_DEG) on an edge where no bound of that channel cut the value (_rate_fit's 'clipped') and no need
# pair outran the rate ('infeasible') is this problem.
FREE_ARM_GUARD_STEP = 'free_arm_guard_step'
# FREE_ARM_EASE_UNRESOLVED: the own axis' ease (free_arm_ease) left frames it could not bring to every floor it keeps
# to (each pair the stricter of the guards' reference and the arm as the elbow guard left it, floors that need not
# be reachable together): the landed read keeps to the weaker of the two, so this is said on its own and fails.
FREE_ARM_EASE_UNRESOLVED = 'free_arm_ease_unresolved'
GUARD_STEP_TOL_DEG = 0.01


def under_margin_record(now, ref, margin, keys):
    """FREE_ARM_UNDER_MARGIN's read of one pushed arm: now / ref {frame: (cm, capsule)} (arm_body_clearance's, of the
    arm as played and of its reference bake). {'under_margin' [every frame under the margin], 'under_margin_cm' {frame:
    cm under it}, 'below_floor' {frame: {'cm', 'depth_cm', 'against', 'ref_cm'}} (under the margin, no tolerance,
    except a frame the reference was under it on too and this is no worse than: the gate's problems),
    'unmeasured_frames' [keys not read on now]}."""
    under, below = {}, {}
    for k in sorted(now, key=int):
        g, against = now[k]
        if g >= margin:
            continue
        under[k] = round(margin - g, 4)
        r = ref.get(k)
        if r is not None and r[0] < margin and g >= r[0]:
            continue                        # the reference was under it here too, and this is no worse
        below[k] = {'cm': round(g, 4), 'depth_cm': round(margin - g, 4), 'against': against,
                    'ref_cm': None if r is None else round(r[0], 4)}
    return {'under_margin': sorted(under, key=int), 'under_margin_cm': under, 'below_floor': below,
            'unmeasured_frames': sorted((str(k) for k in keys if str(k) not in now), key=int)}


def unfaced_estimate(frames, parents, roles, side, faced_local, unfaced_local):
    """{frame: {bone: (pos, rot)}}: the bake as the unfaced rest would have made it (the stage-1 read, review of
    19027d1), from the bake the faced rest made. A ONE_TO_ONE bone plays T(k) = S(k) S_ref^-1 T_ref, so a rest that
    differs only from the upper arm down gives T'(k) = T(k) F_b^-1 U_b, F_b / U_b the products of the faced / unfaced
    rest locals from the upper arm down to b (the chest and clavicle above cancel). Each upper arm to hand bone is so
    turned, placed by its bake local translation from its moved parent; every other bone below the upper arm rides its
    nearest such bone rigidly. faced_local / unfaced_local: {bone: local rotation 3x3 or [w, x, y, z]} of the upper arm
    to hand. An estimate: exact for a ONE_TO_ONE chain and bones that carry no IK or later stage."""
    ua, ha = roles['upperarm_' + side], roles['hand_' + side]
    chain = chain_bones(ua, ha, parents)
    d, f, u = {}, None, None
    for b in chain:
        f = _m(_mat3(faced_local[b])) if f is None else acclaim.mat_mul(f, _mat3(faced_local[b]))
        u = _m(_mat3(unfaced_local[b])) if u is None else acclaim.mat_mul(u, _mat3(unfaced_local[b]))
        d[b] = acclaim.mat_mul(acclaim.transpose(f), u)
    return pair_estimate(frames, parents, roles, side, d)


def _mat3(r):
    return acclaim.matrix_from_quat(r) if len(r) == 4 else _m(r)


def pair_shift(src_a, src_b, tgt_a, tgt_b, src_roles, roles, parents, side):
    """{target bone: [w, x, y, z]}: what turns a free arm's bake made by retarget pose pair A into the bake pair B
    would make (pair_estimate), every bone of the upper arm to hand chain. A ONE_TO_ONE bone plays
    T(k) = S(k) S_ref^-1 T_ref (component space), so T_B(k) = T_A(k) D, D = T_A,ref^-1 S_A,ref S_B,ref^-1 T_B,ref; the
    two source poses differ by one rotation W of the source upper arm and all below it (the rest pair's swing:
    rest_pair_aim, everything below riding), so S_A,ref S_B,ref^-1 = W for every bone of the arm. src_a / src_b,
    tgt_a / tgt_b: the poses ({bone: (pos, rot)}, component space)."""
    su = src_roles['upperarm_' + side]
    w = acclaim.mat_mul(_m(src_a[su][1]), acclaim.transpose(_m(src_b[su][1])))
    out = {}
    for b in chain_bones(roles['upperarm_' + side], roles['hand_' + side], parents):
        d = acclaim.mat_mul(acclaim.mat_mul(acclaim.transpose(_m(tgt_a[b][1])), w), _m(tgt_b[b][1]))
        out[b] = list(acclaim._normalise(acclaim.quat_from_matrix(d)))
    return out


def pair_estimate(frames, parents, roles, side, shift):
    """{frame: {bone: (pos, rot)}}: the bake with each bone of one arm's upper arm to hand chain turned in its own frame
    by shift {bone: 3x3 or [w, x, y, z]} (T'(k) = T(k) D_b: unfaced_estimate's, pair_shift's), placed by its bake local
    translation from its moved parent; every other bone below the upper arm rides its nearest such bone rigidly."""
    ua = roles['upperarm_' + side]
    d = {b: _mat3(v) for b, v in shift.items()}

    def depth(b):
        n = 0
        while parents.get(b) is not None:
            b, n = parents[b], n + 1
        return n
    out = {}
    for k, fr in frames.items():
        new = dict(fr)
        for b in sorted(_below(parents, ua, list(fr)), key=depth):      # parents first
            if b in d:
                rot = acclaim.mat_mul(_m(fr[b][1]), d[b])
                if b == ua:
                    pos = list(fr[b][0])
                else:
                    p = parents[b]
                    t = acclaim.mat_vec(acclaim.transpose(_m(fr[p][1])), [fr[b][0][i] - fr[p][0][i] for i in range(3)])
                    pos = [new[p][0][i] + v for i, v in enumerate(acclaim.mat_vec(_m(new[p][1]), t))]
            else:
                a = parents[b]
                while a not in d:
                    a = parents[a]
                rel = acclaim.mat_mul(_m(new[a][1]), acclaim.transpose(_m(fr[a][1])))
                rot = acclaim.mat_mul(rel, _m(fr[b][1]))
                pos = [new[a][0][i] + v for i, v in enumerate(acclaim.mat_vec(rel, [fr[b][0][i] - fr[a][0][i]
                                                                                    for i in range(3)]))]
            new[b] = (pos, rot)
        out[k] = new
    return out


def _channel_steps(keys, val, step, causes):
    """{'deg', 'frame', 'to', 'cause'} of the largest step per frame of key time in val {frame: deg} (0 where not
    named), and [{'frame', 'to', 'deg', 'cause'}] every one above step + GUARD_STEP_TOL_DEG. causes {frame: name}: a
    step above the rate touching such a frame is explained by it; otherwise 'unexplained'. step: one number, or
    {frame: the rate on the edge from it to the next key} (the shoulder's per-frame lever). The take's last key to its
    first is no edge: no clip reaching this stage is declared a loop."""
    worst, over = None, []
    for a, b in zip(keys, keys[1:]):
        n = int(b) - int(a)
        if n <= 0:
            continue
        d = (val.get(b, 0.0) - val.get(a, 0.0)) / n
        cause = causes.get(a) or causes.get(b)
        if worst is None or abs(d) > abs(worst['deg']):
            worst = {'deg': round(d, 4), 'frame': a, 'to': b, 'cause': cause or 'rate'}
        if abs(d) > (step.get(a, 0.0) if isinstance(step, dict) else step) + GUARD_STEP_TOL_DEG:
            over.append({'frame': a, 'to': b, 'deg': round(d, 4), 'cause': cause or 'unexplained'})
    return worst, over


def free_arm_steps(model, roles, side, src_flex, guard, att, step):
    """FREE_ARM_GUARD_STEP's read of one free arm on model as written: {'rate_deg_per_frame', 'elbow_in_plane',
    'elbow_out_of_plane', 'own_axis' (each _channel_steps' largest, with 'legs' the elbow legs giving back at either
    end; None where the arm has no such channel), 'over_rate' [{'channel', ...}], 'unexplained' (how many),
    'eased' {'side', 'flex', 'past_straight', 'own_axis': frames}, 'problem' FREE_ARM_GUARD_STEP or None}."""
    keys = model.keys
    ua, la = roles.get('upperarm_' + side), roles.get('lowerarm_' + side)
    rec = {'rate_deg_per_frame': round(step, 6), 'elbow_in_plane': None, 'elbow_out_of_plane': None,
           'own_axis': None, 'over_rate': [], 'eased': {}}       # 'shoulder' only with one (OFF: cd8f324's record)
    played = model.frames_at({'l': 1.0, 'r': 1.0}, corr=getattr(model, 'corr', None))
    if la in model._elbow and src_flex is not None and guard is not None:
        hand = model._hinge[la][1]
        inpl, outp = {}, {}
        for k in keys:
            loc = acclaim.mat_mul(acclaim.transpose(_m(played[k][ua][1])), _m(played[k][la][1]))
            th, nn = model.flexion(k, la, loc)
            f = acclaim.mat_vec(loc, model.t[k, hand])
            f = [c / _norm(f) for c in f]
            inpl[k] = th - src_flex[k]
            outp[k] = math.degrees(math.asin(max(-1.0, min(1.0, sum(f[i] * nn[i] for i in range(3))))))
        legs = {k: [n for n, d in (('side', guard.get('sideways') or {}), ('flex', guard.get('deg') or {}),
                                   ('past_straight', guard.get('past_straight') or {})) if k in d] for k in keys}
        for name, val, leg in (('elbow_in_plane', inpl, 'flex'), ('elbow_out_of_plane', outp, 'side')):
            causes = {k: 'clip' for k in (guard.get('clipped') or {}).get(leg, [])}
            causes.update({k: 'infeasible' for k in (guard.get('infeasible') or {}).get(leg, [])})
            worst, over = _channel_steps(keys, val, step, causes)
            if worst is not None:
                worst['legs'] = sorted(set(legs[worst['frame']]) | set(legs[worst['to']]))
            rec[name] = worst
            rec['over_rate'] += [dict(o, channel=name) for o in over]
        rec['eased'].update(side=len(guard.get('sideways') or {}), flex=len(guard.get('deg') or {}),
                            past_straight=len(guard.get('past_straight') or {}))
        sh = guard.get('shoulder')
        if sh is not None:
            # the push's own channel, read off the arm as played (played_shoulder), against the absolute bound (THE
            # SHOULDER PUSH: GUARD_RATE_DEG_PER_S, and SHOULDER_WRIST_CM_S at the wrist's lever, read here on the arm
            # as written). No bound explains a step above it, so every one is unexplained; a turn about any other
            # axis is too
            val, off = played_shoulder(model, roles, side)
            dt = step / GUARD_RATE_DEG_PER_S
            bound = shoulder_rate(keys, wrist_lever(played, roles, side, keys), dt)
            worst, over = _channel_steps(keys, val, bound, {})
            rec['shoulder'] = worst
            rec['shoulder_bound_deg_per_frame'] = {'least': round(min(bound.values()), 6) if bound else None,
                                                   'most': round(max(bound.values()), 6) if bound else None}
            rec['shoulder_off_axis'] = {'deg': round(off[0], 6), 'frame': off[1]}
            rec['over_rate'] += [dict(o, channel='shoulder') for o in over]
            if off[0] > GUARD_STEP_TOL_DEG:
                rec['over_rate'].append({'channel': 'shoulder_off_axis', 'frame': off[1], 'to': off[1],
                                         'deg': round(off[0], 4), 'cause': 'unexplained'})
            rec['eased']['shoulder'] = sum(1 for v in val.values() if abs(v) > 1e-9)
    if ua in model._align and att is not None:
        back = {k: model.own_axis_turn_deg(k, ua) * (1.0 - model._ease.get((k, ua), 1.0)) for k in keys}
        causes = {k: 'clip' for k in att.get('clipped') or []}
        causes.update({k: 'infeasible' for k in att.get('infeasible') or []})
        worst, over = _channel_steps(keys, back, step, causes)
        rec['own_axis'] = worst
        rec['over_rate'] += [dict(o, channel='own_axis') for o in over]
        rec['eased']['own_axis'] = len(att.get('weights') or {})
    rec['unexplained'] = sum(1 for o in rec['over_rate'] if o['cause'] == 'unexplained')
    rec['problem'] = FREE_ARM_GUARD_STEP if rec['unexplained'] else None
    return rec


def _finite_number(v):
    try:
        return math.isfinite(float(v))
    except (TypeError, ValueError):
        return False


def free_elbow_decline(got, keys, hinge):
    """Why a free arm keeps the bake's elbow (None: it plays the performer's), the one decision free_arm_align makes
    and the run's bake precheck (mocap_retarget_run.faced_elbow_refusal) reads before any stage writes: got, the
    arm's source_elbow_hinge record; keys, the bake's frames; hinge, ArmSwing.hinge_plane's normal (None: none). The
    source's frames must be exactly the bake's (as strings)."""
    flex = (got or {}).get('flex')
    if not got:
        return 'no source elbow read for this arm: the elbow as the bake has it'
    if flex is None:
        return '%s: the elbow as the bake has it' % (got.get('reason') or 'no source elbow')
    if set(str(k) for k in flex) != set(str(k) for k in keys):
        return ('the source elbow\'s frames are not the bake\'s (%d against %d): the elbow as the bake has it'
                % (len(flex), len(keys)))
    bad = sorted((str(k) for k, v in flex.items() if not _finite_number(v)), key=lambda k: (len(k), k))
    if bad:
        return ('the source elbow\'s flexion is not a finite number on %d frame(s) (%s): the elbow as the bake has '
                'it' % (len(bad), ', '.join(bad[:8])))
    if hinge is None:
        return ('no hinge plane (the rest elbow straighter than %g deg, or the hand or forearm not hanging from the '
                'arm directly): the elbow as the bake has it' % ELBOW_HINGE_MIN_DEG)
    return None


def free_arm_align(frames, parents, roles, rest_local, source_axis, sides, profile=None, source_flex=None,
                   dt=STAGE_DT, shoulder=False, unfaced=None, shipped=None):
    """(model, record): the free arms of `sides` on the bake (frames: {frame: {bone: (pos, rot)}} component space,
    every arm bone and each clavicle's parent; with profile, every bone its capsules and hand tips need too), each
    upper arm's delta off its rest read about its own axis (the section above), eased where it would take the
    forearm or hand into the body (free_arm_ease; profile None: not read). rest_local: {bone: local rotation 3x3} of
    every arm bone on the target retarget pose (the rest the bake turns off); source_axis: pairing_axes'. record:
    {side: {'applied', 'cone_deg' (the performer's humerus off the upper arm's own axis; None without one), 'reason',
    'attenuation' (free_arm_ease's, with a profile), 'clearance' (with a profile: {'worse_than_bake' [frames],
    'unmeasured' [frames the bake was measured on and the played arm not], 'frames', 'frames_unmeasured_bake',
    'frames_unsampled', 'problems' [FREE_ARM_WORSE_THAN_BAKE, ARM_UNMEASURED]}), 'steps' (with a profile:
    free_arm_steps')}}. An arm whose lower arm does not hang from its upper arm
    directly (a twist bone between) or sits on its joint has no own axis to read: not turned, said why.
    source_flex: source_elbow_hinge's {side: {'flex' {frame: deg}, 'method', ..., 'reason'}}, which each free arm
    with a hinge plane plays on the bake's frames (FREE_ELBOW; recorded per arm as 'elbow': {'applied', 'rest_deg',
    'method', 'dominance', 'peak_deg', 'past_straight_deg', 'reason', 'guard' (free_elbow_guard's, with a
    profile)}); a side it lacks or declines, or whose frames are not the bake's, keeps the bake's elbow, said why.
    None: the elbow as the bake has it, nothing recorded. model: an ArmSwing whose rotations at alpha 1 are the keys
    to write (none where no side has a rule) and whose .turns the motion check takes back out. dt: the frames'
    spacing (s), which sets the guards' give-back per frame (GUARD_RATE). shoulder (True: every side; a collection:
    those sides, pushed_sides): each such guarded elbow's arm is first pushed out at its shoulder (THE SHOULDER PUSH),
    its correction left on model.corr (the keys and every read take it: ArmSwing.rotations / frames_at / joint_turns
    with model.corr), recorded under the elbow's guard ('shoulder') with 'wrist' {'disp_cm', 'speed_cm_s' {frame:
    ...}, 'most_disp_cm', 'most_speed_cm_s'}: what it adds to the wrist. A pushed arm's clearance record adds
    'under_margin' [every frame under the margin], 'under_margin_cm' {frame: cm under it}, 'below_floor' {frame:
    {'cm', 'depth_cm', 'against', 'ref_cm'}} (under the margin, no tolerance, and not excused: the reference was
    already under it there and this is no worse) with FREE_ARM_UNDER_MARGIN, and 'short' (the push's short frames,
    SHOULDER_PUSH_SHORT, always a problem).
    unfaced {side: {bone: [w, x, y, z]}} (a faced rest's facing.unfaced_local_q; review of 19027d1): the bake the
    guards and the clearance verdict keep to is the bake before the facing (unfaced_estimate), not the faced one they
    are given, so the facing cannot spend clearance today's rest had. Replayed (Phase, walk right): the guards then
    leave no frame under min(margin, the unfaced gap), against 7 when they kept to the faced bake.
    shipped {side: {bone: [w, x, y, z]}} (the rest pair's 'shipped_shift': pair_shift from this bake's pair to the pair
    before the swing, unfaced): that side's reference is pair_estimate of the bake by it, the bake the pair before THE
    REST PAIR'S AIM would have made, so the swing cannot spend the clearance the pair before it had; it takes the place
    of unfaced for that side.
    Frame keys are read as strings at this boundary (frames, each source flex), whatever the caller keyed them by."""
    frames = {str(k): v for k, v in frames.items()}
    if source_flex is not None:
        source_flex = {s: (dict(v, flex={str(k): x for k, x in v['flex'].items()})
                           if isinstance(v, dict) and v.get('flex') is not None else v)
                       for s, v in source_flex.items()}
    model = ArmSwing(frames, parents, roles, rest_local)
    model.corr = {}
    align, rec, elbow, erec = {}, {}, {}, {}
    for s in sides if source_flex is not None else ():
        got = source_flex.get(s) or {}
        flex = got.get('flex')
        n, rest_deg = model.hinge_plane(s, roles)
        why = free_elbow_decline(got, model.keys, n)
        if why is None:
            elbow[s] = {k: float(flex[k] if k in flex else flex[int(k)]) for k in model.keys}
        erec[s] = {'applied': why is None, 'rest_deg': None if rest_deg is None else round(rest_deg, 4),
                   'method': got.get('method'), 'dominance': got.get('dominance'), 'peak_deg': got.get('peak_deg'),
                   'past_straight_deg': got.get('past_straight_deg'),
                   'reason': why or 'the performer\'s flexion in the rest\'s hinge plane'}
    k0 = model.keys[0]
    for s in sides:
        v = (source_axis or {}).get(s) or {}
        ua, la = roles.get('upperarm_' + s), roles.get('lowerarm_' + s)
        why = None
        if v.get('axis') is None:
            why = v.get('reason') or 'no pairing axis'
        elif ua not in model.arm or la not in model.arm or parents.get(la) != ua:
            why = 'the lower arm %s does not hang from the upper arm %s directly (its parent %s): no own axis to read' \
                  % (la, ua, parents.get(la))
        elif _norm(model.t[k0, la]) < 1e-6:
            why = 'the lower arm %s has no length off the upper arm %s: no own axis to read' % (la, ua)
        elif _norm(v['axis']) < 1e-9:
            why = 'the pairing axis has no length'
        if why:
            rec[s] = {'applied': False, 'cone_deg': None, 'reason': why}
        else:
            align[s] = v['axis']
    model.set_rules(roles, align=align, elbow=elbow)
    for s, axis in align.items():
        ua, la = roles['upperarm_' + s], roles['lowerarm_' + s]
        cone = _vec_angle([c / _norm(axis) for c in axis], model._axis(k0, la))
        rec[s] = {'applied': ua in model._align, 'cone_deg': round(cone, 4),
                  'reason': None if ua in model._align else
                  'the performer\'s humerus lies along the upper arm\'s own axis: nothing to turn'}
    for s, e in erec.items():
        rec[s]['elbow'] = e
    if profile is not None:
        prof = _body_only(profile)
        margin = float((prof.get('colliders') or {}).get('margin_cm', 0.0))
        base = {}
        for s in sides:                     # the bake itself: the reference the guards and the last read keep to
            uns = {}
            ref = frames
            if (shipped or {}).get(s):      # the bake the pair before the swing would have made (pair_estimate)
                ref = pair_estimate(frames, parents, roles, s, shipped[s])
            elif (unfaced or {}).get(s):    # the bake before the facing (unfaced_estimate), where the rest has one
                ref = unfaced_estimate(frames, parents, roles, s, rest_local, unfaced[s])
            det, dex = {}, {}       # each part against each capsule: what the guards and the landed gate keep to
            base[s] = (arm_body_clearance(ref, parents, roles, prof, s, unsampled=uns, detail=det,
                                          detail_excused=dex), uns, det, dex)
        guards = free_elbow_guard(model, parents, roles, profile, sides, base, dt, shoulder=shoulder)
        for s, g in guards.items():
            rec[s]['elbow']['guard'] = g
        pushed = {s for s, g in guards.items() if g.get('shoulder') is not None}
        # the ease keeps to the guards' own reference with the facing or the shoulder on; with both off it is
        # cd8f324's (its own reference), so the proven-OFF stays what it was
        ease_base = base if (pushed_sides(shoulder, sides) or any((unfaced or {}).values())
                             or any((shipped or {}).values())) else None
        for s, a in free_arm_ease(model, parents, roles, profile, sides, dt, base=ease_base, pushed=pushed).items():
            rec[s]['attenuation'] = a
        played = model.frames_at({'l': 1.0, 'r': 1.0}, corr=model.corr)
        bare = model.frames_at({'l': 1.0, 'r': 1.0}) if model.corr else played
        for s in sides:
            before, bake_uns = base[s][0], base[s][1]
            gauge = _gauge_of(base[s], margin)
            uns, det = {}, {}
            now = arm_body_clearance(played, parents, roles, prof, s, unsampled=uns, detail=det) if before else {}
            rel = gauge.relate(now, det)       # each part against each capsule, as the landed gate reads it
            worse = sorted((k for k in before if k in rel and rel[k][0] < gauge.before[k][0] - 1e-6), key=int)
            lost = sorted((k for k in before if k not in now), key=int)
            problems = [FREE_ARM_WORSE_THAN_BAKE] if worse else []
            if lost or (not before and not arm_capsules_missing(prof, parents, roles, s)):
                problems.append(ARM_UNMEASURED)
            problems += arm_body_problems(prof)
            rec[s]['clearance'] = {'worse_than_bake': worse, 'unmeasured': lost, 'frames': len(model.keys),
                                   'frames_unmeasured_bake': len(model.keys) - len(before),
                                   'frames_unsampled': len(set(bake_uns) | set(uns)), 'problems': problems}
            if s in pushed:
                # the absolute margin (FREE_ARM_UNDER_MARGIN): every frame under it named with its depth; a problem,
                # no tolerance, unless the reference (the bake before the swing) was under it there too and this is
                # no worse than that. The push's short frames are a problem whatever the legs then did
                sh = rec[s]['elbow']['guard']['shoulder']
                clr = rec[s]['clearance']
                clr.update(under_margin_record(now, before, margin, model.keys))
                if clr['below_floor']:
                    problems.append(FREE_ARM_UNDER_MARGIN)
                if clr['unmeasured_frames'] and ARM_UNMEASURED not in problems:
                    problems.append(ARM_UNMEASURED)     # a pushed arm's frame not read is never read as clear
                clr['short'] = list(sh['short'])
                if sh['short']:
                    problems.append(SHOULDER_PUSH_SHORT)
            rec[s]['steps'] = free_arm_steps(model, roles, s, elbow.get(s), (rec[s].get('elbow') or {}).get('guard'),
                                             rec[s].get('attenuation'), GUARD_RATE_DEG_PER_S * dt)
            sh = ((rec[s].get('elbow') or {}).get('guard') or {}).get('shoulder')
            if sh is not None:
                sh['wrist'] = shoulder_wrist(played, bare, roles, s, model.keys, dt)
            rec[s]['body'] = dict(prof['colliders']['arm_body'])
    # the shoulder's correction is known exactly: the motion check takes it out with the rules and bands what is left
    # on every frame (review of 19027d1: its frames were exempted whole, so a wrong turn there passed)
    model.turns = model.joint_turns({'l': 1.0, 'r': 1.0}, model.corr, whole_corr=True)
    return model, rec


def arm_pose_measure(frames, parents, roles, profile, sides='lr'):
    """REPORT-ONLY (#104): per arm, over the frames ({frame: {bone: (pos, rot)}} component space):
      upperarm_out_deg  the upper arm's angle out from the torso's axis (spine_last to pelvis) in the body's frontal
                        plane, outward positive (the side from the thighs), mean / min / max;
      wrist_deg         the hand's long axis (hand_axis, from its finger chains) against the forearm's (lower arm to
                        hand), mean / max, and its outward part (in the plane of the forearm and the body's outward
                        direction), mean / min / max; None without a finger chain;
      clearance_cm      the arm's forearm and hand against the body's own capsules (arm_body_clearance): the least,
                        its frame and capsule, the mean of each frame's least, and the frames under the profile's
                        margin_cm, over the frames measured; with 'frames', 'frames_unmeasured', 'frames_unsampled'
                        (a frame missing a bone a capsule or the arm needs: left out, the first one's 'error'
                        kept), 'excused_stations' and 'frames_excusing' (the arm's way out of a capsule holding its
                        shoulder, each station once, and the frames that excused any), so no frame drops out
                        unsaid; on no frame measured, min None with ARM_UNMEASURED and a 'reason'; None when the
                        profile has no capsules to measure by (its problem says so);
      problems          the named reasons a part was not measured (ARM_NO_HAND_AXIS, ARM_NO_FOREARM, ARM_NO_TORSO,
                        ARM_UNMEASURED).
    The body and the forearms are the body the arms clear (arm_body_view, #120): 'body' says which list and why."""
    profile = arm_body_view(profile)
    keys = sorted(frames, key=int)
    margin = float((profile.get('colliders') or {}).get('margin_cm', 0.0))
    stat = lambda v: None if not v else {'mean': round(sum(v) / len(v), 3), 'min': round(min(v), 3),  # noqa: E731
                                         'max': round(max(v), 3)}
    out = {}
    pelvis, chest = roles['pelvis'], _role(roles, 'spine_last')
    for s in sides:
        ua, la, hand = (roles.get('%s_%s' % (r, s)) for r in ('upperarm', 'lowerarm', 'hand'))
        if not (ua and la and hand):
            continue
        held = [p['bone'] for p in swing_props(profile, roles)]
        ab, dev, outw = [], [], []
        for k in keys:
            f = frames[k]
            down = [f[pelvis][0][i] - f[chest][0][i] for i in range(3)]
            down = [c / _norm(down) for c in down]
            o = _outward(f, roles, s)
            o = [o[i] - down[i] * sum(a * b for a, b in zip(o, down)) for i in range(3)]
            o = [c / _norm(o) for c in o]
            u = [f[la][0][i] - f[ua][0][i] for i in range(3)]
            ab.append(math.degrees(math.atan2(sum(a * b for a, b in zip(u, o)), sum(a * b for a, b in zip(u, down)))))
            got = hand_axis(f, parents, hand, held)
            if got is not None:
                e = [f[hand][0][i] - f[la][0][i] for i in range(3)]
                e, h = [c / _norm(e) for c in e], got[0]
                oe = [o[i] - e[i] * sum(a * b for a, b in zip(o, e)) for i in range(3)]
                oe = [c / _norm(oe) for c in oe] if _norm(oe) > 1e-9 else oe
                dev.append(_vec_angle(e, h))
                outw.append(math.degrees(math.atan2(sum(a * b for a, b in zip(h, oe)), sum(a * b for a, b in zip(h, e)))))
        problems = ([] if dev else [ARM_NO_HAND_AXIS]) + arm_body_problems(profile)
        missing = arm_capsules_missing(profile, parents, roles, s)
        if missing:
            problems.append(missing)
        ex, uns = {}, {}
        # a frame missing a capsule's bone or the hand tip is left out and said, not guessed; the others stand
        clr = arm_body_clearance(frames, parents, roles, profile, s, ex, uns)
        counts = {'frames': len(keys), 'frames_unmeasured': len(keys) - len(clr), 'frames_unsampled': len(uns),
                  'excused_stations': sum(ex.values()), 'frames_excusing': len(ex)}
        if uns:
            counts['error'] = uns[min(uns, key=int)]
        crec = None
        if clr:
            k0 = min(clr, key=lambda k: clr[k][0])
            crec = dict({'min': round(clr[k0][0], 3), 'frame': int(k0), 'against': clr[k0][1],
                         'mean': round(sum(c for c, _ in clr.values()) / len(clr), 3), 'margin_cm': margin,
                         'frames_under_margin': sum(1 for c, _ in clr.values() if c < margin)}, **counts)
        elif not missing:
            # capsules to measure by, and no frame measured (every one unsampled): a different failure from none
            problems.append(ARM_UNMEASURED)
            crec = dict({'min': None, 'frame': None, 'against': None, 'mean': None, 'margin_cm': margin,
                         'frames_under_margin': None,
                         'reason': '%s: no frame measured (%d of %d not sampled)' % (ARM_UNMEASURED, len(uns),
                                                                                     len(keys))}, **counts)
        out[s] = {'upperarm_out_deg': stat(ab),
                  'wrist_deg': None if not dev else dict(stat(dev), outward=stat(outw)),
                  'clearance_cm': crec, 'problems': problems}
    return {'gated': False, 'arms': out, 'body': dict(profile['colliders']['arm_body'])}


def _worst(values):
    if not values:
        return None
    (w, j, against, k), c = min(values.items(), key=lambda kv: kv[1])
    return {'cm': round(c, 4), 'weapon': w, 'sample': j, 'against': against, 'frame': int(k)}


def _grid_down(a, step):
    """The largest multiple of step strictly below a (0 at least)."""
    return max(0.0, round((math.ceil(a / step - 1e-9) - 1) * step, 10))


def _axis_angle_q(axis, rad):
    s = math.sin(rad / 2.0)
    return [math.cos(rad / 2.0), axis[0] * s, axis[1] * s, axis[2] * s]


def _q_rotvec(q):
    """[w, x, y, z] -> rotation vector, degrees (the short way)."""
    return _rotvec_deg(q)


def _rotvec_q(v):
    """Rotation vector (degrees) -> [w, x, y, z]."""
    n = math.sqrt(sum(c * c for c in v))
    if n < 1e-12:
        return [1.0, 0.0, 0.0, 0.0]
    return _axis_angle_q([c / n for c in v], math.radians(n))


def _cross3(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


# --- the push-out (#65, round 4): clearance without freezing the arm ---------------------------------------------
# Scaling toward the carry cannot clear an arm that swings THROUGH the body, it only freezes it (round 3: Aurora's
# empty left arm, Charleston, mean alpha 0.015). So alpha keeps one job, the travel bound (and the carry.json
# override), and clearance is a correction on top, the arm analogue of the pivot's floor fix. Per frame, per arm,
# after the alpha scaling: while any of the arm's points (its pieces' stations: forearm, hand, weapons with their
# sections) is deeper inside an obstacle than its allowance, the worst one is turned out by the smallest rotation
# that brings it to the allowance: the upper arm about the shoulder, about the axis perpendicular to shoulder -> point
# and the obstacle's outward normal there, turned the way that goes back toward the carry (the way the swing came: the
# other way can be a smaller turn but carries the arm over the obstacle, away from its pose, and flips from frame to
# frame), the angle bisected to the least that clears. A held prop's point goes out first on the side of the obstacle
# its CARRY holds it on (round 5, Charleston, "weapon should be pointed a bit more forward": the near way out of her
# thigh turned Aurora's sword backwards, its mean direction in her pelvis frame 22 deg off her carry's against 10
# before the push-out, mostly by wrist turns up to 45 deg); only a frame that side does not clear is solved again the
# near way (_Push.solve). Arm pieces go the near way. A rotation that does not lower the worst depth over all the arm's points
# (the point near the shoulder, or it drives another point in) is undone and the forearm turns about the elbow
# instead; when neither helps, or PUSH_ITERS run out, the frame is recorded as not clearable, never looped on.
# Obstacles: every body capsule (not on an arm) and the floor for every piece; the other arm's capsules for a weapon.
# Allowance per (point, obstacle): the profile margin outside the capsule, or the carry's own distance where the hero's
# idle already holds that point closer or inside (the authored baseline: never pushed further out than the idle holds
# it); the floor: z >= 0. A point is clear within PUSH_TOL_CM of its allowance.
# Each frame's correction is a rotation of each joint in its parent's frame. They are spread over time so the
# correction adds no twitch: per joint, over +-W frames the largest one is held, then a (2W + 1)-frame Hann pass
# averages it (never smaller than a frame needs where neighbours agree in direction; every frame is checked again
# after, and one that still misses gets its own need added and the spread redone, up to PUSH_SPREAD_ROUNDS). W is half
# the arm's own swing period (swing_half_period_s, round 5): a correction is a pose offset, so it changes no faster
# than the swing it corrects, and one that is on for most of the take is close to a constant. The round-4 ladder took
# the shortest window inside the weapon jerk band, 0.05-0.15 s, and its step-shaped corrections put Aurora's walk sword
# tip's 4-6 Hz band up from 0.74 to 1.08 cm (her forearm corrected on 296 of 315 frames, up to 21.7 deg). The jerk
# against the source hand is still measured and reported for the window taken. Where that window's spread leaves
# clearable frames past their allowance (corrections turning different ways average out over a long window: Grux's
# left axe on the Charleston), it is halved, down to one frame, and the longest that holds them all is kept.
# A frame the push-out leaves past its allowance (#80: no joint turn within PUSH_MAX_DEG clears it, as Grux's left axe
# head in his left calf on the Charleston, or the spread could not hold it) lowers the arm's swing there instead: its
# alpha dips to the largest probe that clears the frame, else to the probe that leaves it least deep past its
# allowance over every obstacle, and only when that is less deep than undipped (_dip_choice: a dip never trades one
# hit for a worse one; the first version committed the floor where nothing cleared and put Grux's left axe from his
# calf into his neck and head), no lower than SWING_LIFT_FLOOR (the lowest arm amount judged without a stiffness
# complaint: an unfloored dip took Grux's left to a mean alpha 0.54), eased over the same window the way the
# corrections are (swing_dip: the lowest need held, then a Hann average, so never above a need and never a step); the
# whip and the push-out then run again on it, and the shipped pose is checked frame by frame (arm_swing).
PUSH_ITERS = 32
PUSH_TOL_CM = 0.05
PUSH_LEVER_CM = 2.0                 # a joint with less lever than this on the point cannot turn it out
PUSH_SPREAD_ROUNDS = 8
# the round-4 ladder: an arm with no usable swing period takes the shortest of these whose corrected arm keeps its
# weapons (an empty arm: its hand) inside the weapon jerk band against the source hand; its longest also caps the
# half-swing window
PUSH_WINDOWS_S = (0.05, 0.1, 0.15, 0.2, 0.3, 0.4, 0.6)
# the swing's dip is computed again on the dipped arm's own push-out at most this many times (the dip changes the
# whip and the corrections, which can leave a neighbouring frame past its allowance)
SWING_DIP_ROUNDS = 3
# A joint is never turned further than this off its swing: past it the arm would be thrown, not nudged (measured on
# the round-2 Grux bakes: his 37.7 cm neck capsule asks up to 87 deg of the shoulder on the walk and the Charleston);
# the frame is recorded as not clearable instead.
PUSH_MAX_DEG = 45.0
# The joints a correction turns, each in its parent's frame (local' = C * local), and which may turn a point: a held
# prop's point the hand, the shoulder and the elbow (round 5: the wrist's lever on a weapon station is the shaft
# itself), an arm piece (forearm, hand) the shoulder and the elbow (the hand does not move its own base). Every joint
# with lever is planned and the one whose accepted turn is the SMALLEST is kept (ties: the more distal): Grux's axe
# takes the wrist, Aurora's sword in the Charleston (frames 263-269) the shoulder, where a fixed hand-first order
# bent her wrist 40 deg and left six frames in her thigh.
PUSH_JOINT_ROLES = ('upperarm_', 'lowerarm_', 'hand_')
PUSH_WEAPON_JOINTS = (2, 0, 1)
PUSH_ARM_JOINTS = (0, 1)


class _Push:
    """The push-out of one body on one clip (see the section above): the arms at their alphas, the obstacles and
    allowances, and the corrections found, {side: {frame: [upper arm q, forearm q]}}."""

    def __init__(self, model, parents, roles, caps, pieces, need, alphas):
        self.model, self.parents, self.roles, self.caps, self.need = model, parents, roles, caps, need
        self.alphas = alphas
        self.cap_side = capsule_sides(caps, parents, roles)
        self.mine = {s: [p for p in pieces if p['side'] == s] for s in 'lr'}
        self.piece = {p['bone']: p for p in pieces}
        self.weapons = {p['bone'] for p in pieces if 'piece' not in p}
        self.corr = {'l': {}, 'r': {}}
        self.joints = {s: tuple(roles.get(r + s) for r in PUSH_JOINT_ROLES) for s in 'lr'}
        self._carry = {}

    def frame(self, k):
        return self.model.frames_at(self.alphas, [k], self.corr)[k]

    def plan_frame(self, k, fr):
        """The frame a correction is planned in: fr (frame(k) at the current corrections) without the twist hand-off
        (ArmSwing.handoff), the frame the elbow's turn is set in; fr itself where no arm hands off."""
        if not self.model._handoff:
            return fr
        saved, self.model.handoff = self.model.handoff, False
        try:
            return self.model.frames_at(self.alphas, [k], self.corr)[k]
        finally:
            self.model.handoff = saved

    def carry_frame(self, k):
        if k not in self._carry:
            self._carry[k] = self.model.frames_at(0.0, [k])[k]
        return self._carry[k]

    def depths(self, fr, s, k):
        """{key: depth past the allowance (cm, > 0: too deep)} of side s's pieces on one posed frame."""
        out = {}
        for key, c in swing_clearance({k: fr}, self.parents, self.roles, self.caps, self.mine[s]).items():
            if key in self.need:
                out[key] = self.need[key] - c
        return out

    def _station(self, fr, bone, j):
        pos, rot = fr[bone]
        return prop_samples(pos, rot, self.piece[bone])[j]

    def _axis_point(self, fr, obstacle, p):
        cap = next(c for c in self.caps if c[0] == obstacle)
        hp, hr = fr[cap[1]]
        c = [hp[i] + v for i, v in enumerate(acclaim.mat_vec(hr, cap[2]))]
        h = acclaim.mat_vec(hr, cap[3])
        return _seg_closest(p, [c[i] - h[i] for i in range(3)], [c[i] + h[i] for i in range(3)])

    def _contact(self, fr, key):
        """(the point to move, the unit direction that moves it out: the obstacle's outward normal there) for a key
        (piece bone, station, obstacle). The floor: +z. A held prop's point, while self.carry_side holds (solve's
        first pass), goes out on the side of the obstacle its carry holds it on (the same frame at alpha 0, that
        side carried in the obstacle's bone frame); otherwise out from the obstacle's axis the near way, and a point
        on the axis takes its carry's side."""
        bone, j, obstacle = key[0], key[1], key[2]
        p = self._station(fr, bone, j)
        if obstacle == 'floor':
            return p, [0.0, 0.0, 1.0]
        q = self._axis_point(fr, obstacle, p)
        cf = self.carry_frame(key[3])
        p0 = self._station(cf, bone, j)
        if self.carry_side and bone in self.weapons:
            q0 = self._axis_point(cf, obstacle, p0)
            d0 = math.dist(p0, q0)
            if d0 > 1e-6:
                host = next(c for c in self.caps if c[0] == obstacle)[1]
                n0 = acclaim.mat_vec(acclaim.transpose(_m(cf[host][1])), [(p0[i] - q0[i]) / d0 for i in range(3)])
                return p, acclaim.mat_vec(_m(fr[host][1]), n0)
        for a, b in ((p, q), (p0, self._axis_point(cf, obstacle, p0))):
            d = math.dist(a, b)
            if d > 1e-6:
                return p, [(a[i] - b[i]) / d for i in range(3)]
        return p, None

    def _toward_carry(self, fr, k, bone):
        """The world rotation vector that takes this bone onto its carry orientation (the same frame at alpha 0)."""
        cur = _m(fr[bone][1])
        want = _m(self.carry_frame(k)[bone][1])
        return _q_rotvec(acclaim.quat_from_matrix(acclaim.mat_mul(want, acclaim.transpose(cur))))

    def _plan(self, s, fr, which, point, n, depth):
        """(bone, world axis, angle) turning joint `which` (0 shoulder, 1 elbow) so `point` moves `depth` along n,
        about the joint, axis (point - joint) x n; None when the lever is too short."""
        bone = self.joints[s][which]
        if bone is None or bone not in fr:
            return None
        jp, _ = fr[bone]
        r = [point[i] - jp[i] for i in range(3)]
        axis = _cross3(r, n)
        lever = math.sqrt(sum(c * c for c in axis))
        if lever < PUSH_LEVER_CM:
            return None
        axis = [c / lever for c in axis]
        # the point's displacement along n after turning theta: a (cos theta - 1) + b sin theta, a = r.n, b = lever;
        # = depth at theta = asin((depth + a) / R) - atan2(a, b), R = hypot(a, b) (else the small-angle step)
        a = sum(r[i] * n[i] for i in range(3))
        x = (depth + a) / math.hypot(a, lever)
        ang = math.asin(x) - math.atan2(a, lever) if abs(x) <= 1.0 else math.asin(min(1.0, depth / lever))
        return bone, axis, max(ang, 1e-6)

    def _set(self, s, k, fr, which, bone, axis, ang, before):
        world = acclaim.matrix_from_quat(_axis_angle_q(axis, ang))
        par = _m(fr[self.parents[bone]][1])
        local = acclaim.mat_mul(acclaim.mat_mul(acclaim.transpose(par), world), par)      # P^-1 R P
        cur = before or [list(_IDENT_Q) for _ in PUSH_JOINT_ROLES]
        new = list(cur)
        new[which] = acclaim._normalise(_qmul(acclaim.quat_from_matrix(local), cur[which]))
        self.corr[s][k] = new

    def _restore(self, s, k, before):
        if before is None:
            self.corr[s].pop(k, None)
        else:
            self.corr[s][k] = before

    carry_side = True

    def solve(self, s, k):
        """Push frame k of arm s out (_solve), a held prop's points first on their carry's side of each obstacle
        (round 5: the near way turned Aurora's sword out of her thigh backwards, 11 deg off her carry); where that
        does not clear the frame (the point crossed over the obstacle and no joint takes it back within
        PUSH_MAX_DEG), the frame is solved again from its own turns, the near way. Returns as _solve, the turns of
        both passes counted."""
        before = self.corr[s].get(k)
        self.carry_side = True
        state, turns = self._solve(s, k)
        if state == 'clear':
            return state, turns
        self._restore(s, k, before)
        self.carry_side = False
        try:
            state, more = self._solve(s, k)
        finally:
            self.carry_side = True
        return state, [a + b for a, b in zip(turns, more)]

    def _solve(self, s, k):
        """_solve_frame in one memo scope of the model's (ArmSwing.memo): only the corrections and the hand-off flag
        change while a frame is solved, so the arm the probes do not turn is posed once, not on every probe."""
        memo = getattr(self.model, 'memo', None)
        with (memo() if memo is not None else contextlib.nullcontext()):
            return self._solve_frame(s, k)

    def _solve_frame(self, s, k):
        """Push frame k of arm s out; returns ('clear' | 'not clearable', turns kept per joint). Each turn is the least
        angle about its axis that brings the worst point to its allowance (bisected below the planned angle when
        that overshoots), kept only when it lowers the worst depth over all the arm's points (or, two points tied,
        the sum of their depths)."""
        elbow = [0] * len(PUSH_JOINT_ROLES)
        tally('push_solve')
        for _ in range(PUSH_ITERS):
            tally('push_iter')
            fr = self.frame(k)
            dep = self.depths(fr, s, k)
            key, deep = max(dep.items(), key=lambda kv: kv[1], default=(None, 0.0))
            if deep <= PUSH_TOL_CM:
                return 'clear', elbow
            point, n = self._contact(fr, key)
            if n is None:
                return 'not clearable', elbow
            before = self.corr[s].get(k)
            pf = self.plan_frame(k, fr)    # the turns are set and aimed in the arm without the twist hand-off
            total = sum(max(0.0, v) for v in dep.values())
            ob0 = _by_obstacle(dep)        # a turn may deepen no obstacle (round 5: leg -> face at Grux's 119)
            best = None             # (angle, -joint, joint, the turn) of the least accepted turn
            for which in (PUSH_WEAPON_JOINTS if key[0] in self.weapons else PUSH_ARM_JOINTS):
                plan = self._plan(s, fr, which, point, n, deep)
                if plan is None:
                    continue
                bone, axis, ang = plan
                # the turn goes back toward the carry, the way the swing came: the least turn out the other side
                # (over the capsule) can be smaller but carries the arm further from its pose and flips between
                # frames. Turning the other way, the angle that clears is found by stepping out to 120 deg.
                tc = self._toward_carry(pf, k, bone)
                flipped = sum(x * y for x, y in zip(axis, tc)) < 0.0 and sum(c * c for c in tc) > 1e-8
                if flipped:
                    axis = [-c for c in axis]

                def at(theta):
                    self._set(s, k, pf, which, bone, axis, theta, before)
                    return self.depths(self.frame(k), s, k)
                if flipped:
                    ang = math.radians(2.0)
                    while ang < math.radians(120.0) and at(ang).get(key, 0.0) > PUSH_TOL_CM:
                        ang *= 1.5
                new = at(ang)
                if new.get(key, 0.0) <= PUSH_TOL_CM:        # overshoots: the least angle that still clears it
                    lo, hi = 0.0, ang
                    for _b in range(14):
                        mid = (lo + hi) / 2.0
                        if at(mid).get(key, 0.0) <= PUSH_TOL_CM:
                            hi = mid
                        else:
                            lo = mid
                    ang = hi
                    new = at(hi)
                after = max(new.values(), default=0.0)
                turned = math.sqrt(sum(c * c for c in _q_rotvec(self.corr[s][k][which])))
                no_deeper = all(v <= max(ob0.get(o, v), PUSH_TOL_CM) + 1e-6 for o, v in _by_obstacle(new).items())
                if turned <= PUSH_MAX_DEG and no_deeper and (after < deep - 1e-6 or (
                        after <= deep + 1e-6 and sum(max(0.0, v) for v in new.values()) < total - 1e-6)):
                    cand = (round(math.degrees(ang), 6), -which, which, list(self.corr[s][k]))
                    if best is None or cand[:2] < best[:2]:
                        best = cand
                self._restore(s, k, before)
            done = best is not None
            if done:                # the joint whose accepted turn is the smallest (ties: the more distal one)
                self.corr[s][k] = best[3]
                elbow[best[2]] += 1
            if not done:
                return 'not clearable', elbow
        fr = self.frame(k)
        return ('clear' if max(self.depths(fr, s, k).values(), default=0.0) <= PUSH_TOL_CM
                else 'not clearable'), elbow

    def worst(self, s, keys):
        """{frame: worst depth past the allowance} of arm s over keys, at the current corrections."""
        fr = self.model.frames_at(self.alphas, keys, self.corr)
        out = {}
        for k in keys:
            out[k] = max(self.depths(fr[k], s, k).values(), default=0.0)
        return out


def spread_corrections(raw, keys, window):
    """Per joint, the corrections {frame: [q upper, q fore]} spread over +-window frames: the largest rotation in the
    window held (dilation), then a (2 window + 1)-frame Hann average of the rotation vectors; frames that end at the
    identity are left out. window 0: raw as it is."""
    if window <= 0 or not raw:
        return {k: list(v) for k, v in raw.items()}
    n = len(keys)
    idx = {k: i for i, k in enumerate(keys)}
    out = {}
    vecs = [[[0.0, 0.0, 0.0] for _ in PUSH_JOINT_ROLES] for _ in keys]
    for k, qs in raw.items():
        vecs[idx[k]] = [_q_rotvec(q) for q in qs]
    ker = [math.cos(math.pi * i / (2.0 * (window + 1))) ** 2 for i in range(-window, window + 1)]
    ks = sum(ker)
    for j in range(len(PUSH_JOINT_ROLES)):
        mag = [math.sqrt(sum(c * c for c in v[j])) for v in vecs]
        held = []
        for i in range(n):
            lo, hi = max(0, i - window), min(n, i + window + 1)
            best = max(range(lo, hi), key=lambda t: mag[t])
            held.append(vecs[best][j])
        for i in range(n):
            v = [0.0, 0.0, 0.0]
            for w, d in zip(ker, range(-window, window + 1)):
                h = held[min(n - 1, max(0, i + d))]
                v = [v[c] + w * h[c] / ks for c in range(3)]
            if sum(c * c for c in v) > 1e-18:
                out.setdefault(keys[i], [list(_IDENT_Q) for _ in PUSH_JOINT_ROLES])[j] = _rotvec_q(v)
    return out


def swing_half_period_s(frames, keys, chest, hand, dt):
    """Half the period of an arm's swing (round 5: the push-out's spread window), seconds, or None when the arm has
    no usable period: the hand's chest-relative position along the chest axis it moves most on, low-passed at
    WHIP_BAND_HZ, the mean time between its crossings of its mean (two per swing). A crossing counts
    only once the hand has gone TRAVEL_MIN_CM / 4 past the mean on the far side (a Schmitt trigger: a half swing must
    travel at least TRAVEL_MIN_CM / 2, so noise about the mean sets no period). None: no frames, a range under
    TRAVEL_MIN_CM (no swing for a direction to mean anything), or fewer than two counted crossings (not one full
    swing). Never longer than PUSH_WINDOWS_S[-1], the round-4 ladder's longest window."""
    if not keys:
        return None
    rel = []
    for k in keys:
        cp, cr = frames[k][chest]
        rel.append(acclaim.mat_vec(acclaim.transpose(_m(cr)), [frames[k][hand][0][i] - cp[i] for i in range(3)]))
    x = max(([r[i] for r in rel] for i in range(3)), key=lambda c: max(c) - min(c))
    fs = 1.0 / dt
    if WHIP_BAND_HZ < fs / 2.0 and len(x) > 12:
        x = lowpass(x, WHIP_BAND_HZ, fs)
    if max(x) - min(x) < TRAVEL_MIN_CM:
        return None
    mean = sum(x) / len(x)
    h = TRAVEL_MIN_CM / 4.0
    side, at = 0, []
    for i, v in enumerate(x):
        now = 1 if v > mean + h else (-1 if v < mean - h else 0)
        if now and side and now != side:
            at.append(i)
        side = now or side
    if len(at) < 2:
        return None
    return min(PUSH_WINDOWS_S[-1], (at[-1] - at[0]) * dt / (len(at) - 1))


# the dip's probes: the floor and these fractions of the way from it to the arm's alpha (clearance need not improve
# monotonically as alpha falls, so a fixed scan, not a bisection)
SWING_DIP_PROBES = (0.0, 0.25, 0.5, 0.75)


def _by_obstacle(depths):
    """{obstacle: the deepest past its allowance against it (cm)} of a depths dict keyed (piece, station, obstacle,
    frame)."""
    out = {}
    for key, d in depths.items():
        out[key[2]] = max(out.get(key[2], d), d)
    return out


def _probe_worst(push, s, k, a):
    """{obstacle: depth past its allowance (cm)}, every obstacle the arm's pieces are gated against, on frame k of
    arm s with its alpha at a there and that frame's own push-out solved; the push's state is restored."""
    saved, before = push.alphas, push.corr[s].get(k)
    try:
        push.alphas = dict(saved, **{s: {k: a}})
        push.corr[s].pop(k, None)
        push.solve(s, k)
        return _by_obstacle(push.depths(push.frame(k), s, k))
    finally:
        push.alphas = saved
        push._restore(s, k, before)


def _arm_obstacles(push, s, keys):
    """{frame: {obstacle: depth past its allowance}} of arm s on its current alphas and corrections."""
    fr = push.model.frames_at(push.alphas, keys, push.corr)
    return {k: _by_obstacle(push.depths(fr[k], s, k)) for k in keys}


def _dip_choice(push, s, k, a0, step, floor):
    """(alpha or None, worst at it, worst at a0, below the floor) for frame k of arm s at alpha a0 (above the push-out
    section). A probe (SWING_DIP_PROBES between floor and a0, on the step grid) is a candidate only when no obstacle is
    hit deeper there than at a0 (never trade one hit for a worse one: Grux's axe out of his calf into his head); of
    those, the largest that clears the frame. Where none clears, the same probes between 0 and the floor (round 5,
    #80: Grux's Charleston frame 119 clears at 0.5 and at nothing from 0.68 up): the largest candidate there that
    clears, flagged below the floor. Else the candidate (above the floor) whose worst depth is smallest and smaller
    than a0's; else None (no dip). The worst depths are over every obstacle."""
    d0 = _probe_worst(push, s, k, a0)
    w0 = max(d0.values(), default=0.0)

    def scan(lo, hi):
        probes = sorted({round(math.floor((lo + f * (hi - lo)) / step + 1e-9) * step, 10) for f in SWING_DIP_PROBES}
                        - {hi}, reverse=True)
        out = []
        for a in (a for a in probes if lo - 1e-9 <= a < hi):
            d = _probe_worst(push, s, k, a)
            if all(v <= max(d0.get(o, v), PUSH_TOL_CM) + 1e-6 for o, v in d.items()):
                out.append((a, max(d.values(), default=0.0)))
        return out
    got = scan(floor, a0)
    clear = [g for g in got if g[1] <= PUSH_TOL_CM]
    if clear:
        return clear[0][0], clear[0][1], w0, False
    if floor > 0.0:
        low = [g for g in scan(0.0, floor) if g[1] <= PUSH_TOL_CM]
        if low:
            return low[0][0], low[0][1], w0, True
    best = min(got, key=lambda g: (g[1], -g[0]), default=None)
    if best is not None and best[1] < w0 - 1e-6:
        return best[0], best[1], w0, False
    return None, None, w0, False


def swing_dip(base, needs, keys, window):
    """The arm's alphas by frame with the dips (round 5, #80): each frame of `needs` lowered to its need, the rest at
    base, eased over +-window frames the way the push-out's corrections are spread: the lowest need within the window
    held (erosion), then the (2 window + 1)-frame Hann average of that; never above base nor, on a needing frame,
    above its need (every value averaged there is at or below it). {frame: alpha}."""
    n = len(keys)
    raw = [min(base[k], needs.get(k, base[k])) for k in keys]
    if window <= 0:
        return {k: raw[i] for i, k in enumerate(keys)}
    held = [min(raw[max(0, i - window):min(n, i + window + 1)]) for i in range(n)]
    ker = [math.cos(math.pi * i / (2.0 * (window + 1))) ** 2 for i in range(-window, window + 1)]
    ks = sum(ker)
    out = {}
    for i, k in enumerate(keys):
        v = sum(w * held[min(n - 1, max(0, i + d))] for w, d in zip(ker, range(-window, window + 1))) / ks
        out[k] = min(base[k], v)
    return out


def swing_range_deg(frames, parents, roles, side):
    """How far the arm swings (degrees): the shoulder -> hand direction relative to the chest on each frame, its
    spread along its principal axis as an angle (2 asin(range / 2) on the unit sphere)."""
    chest = parents[roles['clavicle_' + side]]
    sh, hand = roles['upperarm_' + side], roles['hand_' + side]
    dirs = []
    for k in sorted(frames, key=int):
        fr = frames[k]
        ct = acclaim.transpose(_m(fr[chest][1]))
        v = acclaim.mat_vec(ct, [fr[hand][0][i] - fr[sh][0][i] for i in range(3)])
        n = math.sqrt(sum(c * c for c in v))
        dirs.append([c / n for c in v])
    return math.degrees(2.0 * math.asin(min(1.0, principal_range(dirs) / 2.0)))


def _track(values, keys):
    """An arm's amounts by frame as arm_alphas takes them: one number when they are all equal, else {frame: a}."""
    vals = [values[k] for k in keys]
    if all(v == vals[0] for v in vals):
        return vals[0]
    return {k: values[k] for k in keys}


def alpha_summary(a):
    """An arm's alpha for the record's summary: the number, or an envelope (the swing's dip) as {'min', 'mean',
    'max', 'frames_dipped' (under its max), 'max_step_per_frame'}; the per-frame values stay in the arm's 'alpha'."""
    if not isinstance(a, dict):
        return a
    v = [a[k] for k in sorted(a, key=int)]
    top = max(v)
    return {'min': round(min(v), 4), 'mean': round(sum(v) / len(v), 4), 'max': round(top, 4),
            'frames_dipped': sum(1 for x in v if x < top - 1e-12),
            'max_step_per_frame': round(max((abs(y - x) for x, y in zip(v, v[1:])), default=0.0), 6)}


def _joint_path_deg(model, b, alpha):
    """The angle a joint's local rotation travels over the take (the sum of its frame-to-frame turns), deg."""
    qs = [acclaim.quat_from_matrix(model._local(k, b, alpha)) for k in model.keys]
    return sum(_angle_q_deg(q1, q0) for q0, q1 in zip(qs, qs[1:]))


def _carry_heights(model, s, m):
    """{point: height (cm)} of the arm's lift points at the carry (alpha 0): relative to the chest in its frame,
    along the lift axis, averaged over the take (the carry is fixed to the chest, so it barely varies)."""
    fr = model.frames_at({s: 0.0})
    out = {}
    for n, (bone, off) in m['points'].items():
        h = []
        for k in model.keys:
            f = fr[k]
            bp, br = f[bone]
            p = [bp[i] + v for i, v in enumerate(acclaim.mat_vec(br, off))]
            d = acclaim.mat_vec(acclaim.transpose(_m(f[m['chest']][1])), [p[i] - f[m['chest']][0][i] for i in range(3)])
            h.append(sum(d[i] * m['axis'][i] for i in range(3)))
        out[n] = sum(h) / len(h)
    return out


def _distal_share(model, s, alpha, m, step=SWING_STEP):
    """The distal share e of armed arm s at alpha (above the arm_swing section's DISTAL paragraph). The arm is GATED
    when a held prop's far end sits above its hand at the carry (height along the lift axis, chest frame); then e is
    the largest multiple of step, down to 0, at which no such far end rises (lift elevation above its carry) further
    than max(the arm's own hand's rise, that far end's rise with the elbow and wrist at the carry) x (1 +
    SWING_LIFT_TOL): the elbow and wrist add no lift past what the hand or the shoulder swing alone gives it.
    An ungated arm keeps e = 1; the e the bound would give it is recorded beside ('e_ungated'). Sets
    model.distal[s] (only when e < 1) and returns the record, with the elbow's and wrist's travel kept (their local
    rotations' path over the take against e = 1)."""
    heights = _carry_heights(model, s, m)
    far = {n: pt for n, pt in m['points'].items() if n != 'hand'}
    above = sorted(n for n in far if heights[n] > heights['hand'])

    # each share's rises, read once: inside this call nothing but model.distal[s] moves, so the same e (exactly) poses
    # the same arm (the searches below each start again from e = 1 and step down the same grid)
    seen = {}

    def rises(e):
        model.distal[s] = e
        key = repr(e)
        if key not in seen:
            fr = model.frames_at({s: alpha})
            out = {}
            for n, pt in m['points'].items():
                out[n] = max(lift_elevations(fr, m['chest'], m['shoulder'], pt, m['axis'])) - m['carry_deg'][n]
            seen[key] = out
        return seen[key]

    r0 = rises(0.0)

    def over(r, names):
        return max((r[n] - (lambda b: b + SWING_LIFT_TOL * abs(b))(max(r['hand'], r0[n])) for n in names),
                   default=-1.0)

    def search(names):
        e, r = 1.0, rises(1.0)
        while e > 0.0 and over(r, names) > SWING_EPS_CM:
            e = _grid_down(e, step)
            r = rises(e)
        return e, r
    r1 = rises(1.0)
    e_all, r_all = search(sorted(far))
    e, r = search(above) if above else (1.0, r1)
    kept = {}
    for role in ('lowerarm_', 'hand_'):
        b = next(b for b, j in model.joint.items() if j == (s, PUSH_JOINT_ROLES.index(role)))
        model.distal[s] = 1.0
        full = _joint_path_deg(model, b, alpha)
        model.distal[s] = e
        kept['elbow' if role == 'lowerarm_' else 'wrist'] = (round(_joint_path_deg(model, b, alpha) / full, 4)
                                                             if full > 0 else 1.0)
    if e == 1.0:
        del model.distal[s]             # untouched: the arm is the one alpha alone makes, bit for bit
    else:
        model.distal[s] = e
    return {'gated': bool(above), 'gated_by': above, 'e': e, 'e_ungated': e_all, 'at_alpha': alpha,
            'met': over(r, above) <= SWING_EPS_CM, 'tol': SWING_LIFT_TOL,
            'carry_height_cm': {n: round(v, 4) for n, v in sorted(heights.items())},
            'hand_rise_deg': round(r['hand'], 4), 'far_rise_deg': {n: round(r[n], 4) for n in far},
            'shoulder_only_far_rise_deg': {n: round(r0[n], 4) for n in far},
            'before': {'hand_rise_deg': round(r1['hand'], 4), 'far_rise_deg': {n: round(r1[n], 4) for n in far}},
            'ungated': {'hand_rise_deg': round(r_all['hand'], 4),
                        'far_rise_deg': {n: round(r_all[n], 4) for n in far}},
            'travel_kept': kept}


def arm_score(rec, s):
    """{bound: how far arm s misses it} for every bound the stage holds an arm to, 0 where met: 'clearance_cm' (the
    deepest weapon or arm piece past its allowance on a frame the push-out could not clear), 'whip_run' (the damping's
    run past WHIP_DAMP_RUN where damp_whip left it unmet), 'whip_after_push' (the run on the final arm, after the
    push-out, past WHIP_DAMP_RUN), 'travel_cm' (the hand's travel past its budget), 'lift_deg' (past the lift
    bound) and 'jerk_of_band' (the run's weapon jerk row on the final arm past its band: round 16, Aurora's empty
    left hand at 1.0063x its band on the 93_03 Charleston read about its own axis, 0.9444x as retargeted)."""
    a = rec['arms'].get(s) or {}
    jk = a.get('jerk') or {}
    w = ((rec.get('whip') or {}).get('arms') or {}).get(s) or {}
    over = (a.get('push') or {}).get('min_over_allowance_cm')
    trav, lift = a.get('travel') or {}, a.get('lift') or {}
    after = (w.get('after_push') or {}).get('run')
    return {'clearance_cm': round(max(0.0, -over), 4) if a.get('feasible') is False and over is not None else 0.0,
            'whip_run': max(0, (w.get('run_after') or 0) - WHIP_DAMP_RUN) if w.get('whip_unmet') else 0,
            'whip_after_push': max(0, after - WHIP_DAMP_RUN) if after is not None else 0,
            'travel_cm': round(max(0.0, trav['after_cm'] - trav['budget_cm']), 4) if trav.get('passed') is False else 0.0,
            'lift_deg': round(max(0.0, lift['after_deg'] - lift['bound_deg']), 4) if lift.get('passed') is False else 0.0,
            'jerk_of_band': round(max(0.0, jk['of_band'] - 1.0), 4) if jk.get('frames_over') else 0.0}


def _misses(score):
    return sum(1 for v in score.values() if v > 0)


def _better(a, b):
    """Score a strictly better than b: fewer bounds missed, or the same bounds missed and none by more, one by less."""
    if _misses(a) != _misses(b):
        return _misses(a) < _misses(b)
    return all(a[k] <= b[k] for k in a) and any(a[k] < b[k] for k in a)


def arm_swing(frames, parents, roles, carry_local, profile, props, source_hand_travel, ratio, override=None,
              source_axis=None, **kw):
    """_arm_swing (below, every argument but source_axis as there), with each upper arm read about its own axis where
    source_axis gives one (pairing_axes), never trading a bound the stage holds for it (arm_score). The reading runs
    first; where any arm then misses a bound, the arms run again as the retarget gives them and each arm keeps the
    reading unless the retarget's is strictly better for it (_better); a mix of the two runs again, and is kept only if
    no arm scores worse in it than in the run its choice came from (else the run of the two missing fewer bounds in
    all, ties the reading's). Round 15, 93_03 Charleston: Grux's left axe 55 deg off his upper arm's axis reached his
    neck by 0.4 cm (frames 349-352, not clearable) and his right whip run stayed at 3 against the stage's 1; Aurora's
    right whip ran 2. record['arms'][side]['rules']['align'] has each reading's score ('scores': 'own_axis',
    'as_retargeted', and 'chosen' for a mix) and which the arm kept and why; record['align_runs'] the runs made."""
    axes = {s: v for s, v in (source_axis or {}).items() if v.get('axis') is not None}
    rec, model = _arm_swing(frames, parents, roles, carry_local, profile, props, source_hand_travel, ratio, override,
                            source_axis=source_axis, **kw)
    read = {s for s in axes if (((rec['arms'].get(s) or {}).get('rules') or {}).get('align') or {}).get('applied')}
    own = {s: arm_score(rec, s) for s in rec['arms']}
    first = {s: dict(rec['arms'][s]['rules']['align']) for s in read}
    runs = [{'own_axis': sorted(read), 'misses': {s: _misses(v) for s, v in own.items()}}]
    if not read or not any(_misses(v) for v in own.values()):
        for s in read:
            rec['arms'][s]['rules']['align'].update(scores={'own_axis': own[s], 'as_retargeted': None},
                                                    kept='own_axis', why='it meets every bound the stage holds')
        rec['align_runs'] = runs
        return rec, model
    off = {s: dict(v, axis=None, reason='as the retarget gives it (the comparison run)') for s, v in axes.items()}
    rec0, model0 = _arm_swing(frames, parents, roles, carry_local, profile, props, source_hand_travel, ratio, override,
                              source_axis=dict(source_axis, **off), **kw)
    plain = {s: arm_score(rec0, s) for s in rec0['arms']}
    runs.append({'own_axis': [], 'misses': {s: _misses(v) for s, v in plain.items()}})
    keep = {s for s in read if not _better(plain[s], own[s])}
    chosen, mixed = (rec, model), None
    if keep == read:
        pass
    elif not keep:
        chosen = (rec0, model0)
    else:
        part = {s: v if s in keep else dict(v, axis=None, reason='as the retarget gives it (the mixed run)')
                for s, v in axes.items()}
        rec1, model1 = _arm_swing(frames, parents, roles, carry_local, profile, props, source_hand_travel, ratio,
                                  override, source_axis=dict(source_axis, **part), **kw)
        mixed = {s: arm_score(rec1, s) for s in rec1['arms']}
        runs.append({'own_axis': sorted(keep), 'misses': {s: _misses(v) for s, v in mixed.items()}})
        source = {s: (own if s in keep else plain)[s] for s in rec1['arms']}
        if not any(_better(source[s], mixed[s]) for s in rec1['arms']):
            chosen = (rec1, model1)
        else:
            total = lambda sc: sum(_misses(v) for v in sc.values())     # noqa: E731
            chosen = (rec0, model0) if total(plain) < total(own) else (rec, model)
            keep = set() if chosen[0] is rec0 else set(read)
            runs[-1]['rejected'] = 'an arm scored worse in the mix than in the run its choice came from'
    rec, model = chosen
    for s in read:
        rules = rec['arms'][s].setdefault('rules', {})
        al = dict(rules.get('align') if s in keep else first[s], applied=s in keep)
        al['scores'] = {'own_axis': own[s], 'as_retargeted': plain[s]}
        if mixed is not None:
            al['scores']['mixed'] = mixed[s]
        al['kept'] = 'own_axis' if s in keep else 'as_retargeted'
        al['why'] = ('the retarget\'s reading meets the stage\'s bounds strictly better for this arm' if s not in keep
                     else 'the retarget\'s reading is no better for this arm')
        if s not in keep:
            al.pop('max_turn_deg', None)
            al.pop('frames_turned', None)
        rules['align'] = al
    rec['align_runs'] = runs
    return rec, model


def _arm_swing(frames, parents, roles, carry_local, profile, props, source_hand_travel, ratio, override=None,
               step=SWING_STEP, dt=1.0 / 120.0, window_s=None, source_accel=None, source_hand_lift=None,
               carry_chest=None, retarget_chest=None, whip=True, source_elbow_flex=None, carry_aim_deg=None,
               source_axis=None, retime=True, floor_clear=None, heft=None, heft_frame='chest', heft_aim='turn',
               heft_follow=None):
    """The arm swing of each arm of one body with a carry pose, on one clip: its alpha (the smaller of the travel
    bound and the lift bound, or the carry.json override for an armed arm) and the push-out on top (see the sections
    above). frames: the bake sampled with swing_bones; props: swing_props (its weapons); source_hand_travel: {'l': cm,
    'r': cm} (swing_travel of the source hands); source_hand_lift: {'l': deg, 'r': deg} (source_hand_lift of the
    source hands; none: no lift bound); ratio: the body's pelvis height ratio (the travel budget's scale); dt: the
    bake's frame time;
    carry_chest / retarget_chest: {chest bone: component 3x3} the carry clip's chest on the carry pose's frame and
    the target retarget pose's chest: each arm's carry is first turned by the tilt between the two (carry_attitude),
    and everything after (alpha, push-out) is on top of that; either none: no turn;
    source_accel: {'l': [...], 'r': [...]} each source hand's chest-relative angular acceleration on the bake's
    frames (source_hand_accel), which the spread correction must not outrun; none: no such check, the first window.
    window_s: one spread window (seconds) for every arm instead of half each arm's swing (0: each frame's own
    correction).
    whip: the damp_whip stage (round 4; on by default since round 5, as in the run) on the arms at their alphas,
    before the push-out;
    the joint rules (round 8): every arm with a hinge plane gets the elbow hinge; source_elbow_flex {'l': [...],
    'r': [...]} (source_elbow_flexion on the bake's frames) gives each arm its twist share (none: no share);
    carry_aim_deg (carry.json's aim_deg) turns each armed arm's hand at the carry (carry_aim_turn; none: no turn);
    source_axis {side: (axis, spread deg)} (source_axes) reads each upper arm's delta about its own axis (none: as the
    retarget gives it);
    record['arms'][side]['rules'] says what each did on the final arm;
    record['whip'] holds it, with each arm's run re-measured on the final arm ('after_push');
    retime, floor_clear, heft, heft_frame, heft_aim and heft_follow: the held props' finish (finish_held_props),
    record['finish'];
    Returns (record, ArmSwing): record['alpha'] {'l', 'r'} and the model's corr (model.corr) are what to write;
    record['arms'][side] what was done and why; the model keeps the thresholds (need, budget) the run's check
    re-applies to the written bake."""
    model = ArmSwing(frames, parents, roles, carry_local)
    keys = model.keys
    caps = swing_capsules(profile)
    margin = float((profile.get('colliders') or {}).get('margin_cm', 0.0))
    cap_side = capsule_sides(caps, parents, roles)
    parts = arm_parts(profile, roles, parents, frames)
    pieces = list(props) + parts
    sides = sorted({p['side'] for p in pieces})
    armed = sorted({p['side'] for p in props})
    hands = {s: roles['hand_' + s] for s in sides}
    weapon_bones = {p['bone'] for p in props}
    piece_side = {p['bone']: p['side'] for p in pieces}
    # first, the carry's attitude to gravity: each arm's carry turned by the retarget pose's chest tilt against the
    # carry clip's (a constant of the character; the take does not enter it)
    attitude = {}
    for s in sides:
        chest = parents[roles['clavicle_' + s]]
        if carry_chest and retarget_chest and chest in carry_chest and chest in retarget_chest:
            attitude[s] = carry_attitude(chest, carry_chest[chest], retarget_chest[chest])
    model.set_attitude({s: a[0] for s, a in attitude.items()})
    # then the joint rules on top of the carry (round 8): the carry aim (a constant of the hero, measured on the
    # carry as the bake holds it), each arm's twist share (the take's) and its elbow hinge
    aim_q, aim_rec, share, share_rec = {}, {}, {}, {}
    if carry_aim_deg:
        carry0 = model.frames_at(0.0, [keys[0]])[keys[0]]
        for s in armed:
            held = [p for p in props if p['side'] == s and parents.get(p['bone']) == roles['hand_' + s]]
            hand = roles['hand_' + s]
            if not held or hand not in model.arm:
                continue
            ch = parents[roles['clavicle_' + s]]
            aim_q[s], aim_rec[s] = carry_aim_turn(carry0, ch, parents[hand], hand, held, roles,
                                                  lift_axis(frames, ch), carry_aim_deg)
    if source_elbow_flex:
        for s in sides:
            ua, la, ha = (roles.get(r + s) for r in PUSH_JOINT_ROLES)
            if s not in source_elbow_flex or not (ua and la and ha):
                continue
            tgt = elbow_flexion(frames, keys, ua, la, ha)
            src = source_elbow_flex[s]
            raw = [twist_share(src[i], tgt[i]) for i in range(len(keys))]
            low = lowpass(raw, TWIST_SHARE_HZ, 1.0 / dt) if len(keys) > 2 and TWIST_SHARE_HZ < 0.5 / dt else raw
            share[s] = {k: min(1.0, max(0.0, low[i])) for i, k in enumerate(keys)}
            share_rec[s] = {'w_min': round(min(share[s].values()), 4),
                            'w_mean': round(sum(share[s].values()) / len(keys), 4),
                            'frames_below_1': sum(1 for v in share[s].values() if v < 1.0)}
    # each upper arm's own axis (round 15): source_axis {side: {'axis': unit vector or None, 'reason', ...}}
    align, align_rec = {}, {}
    for s, given in (source_axis or {}).items():
        ua, la = roles.get('upperarm_' + s), roles.get('lowerarm_' + s)
        if s not in sides or ua not in model.arm or la not in model.arm:
            continue
        align_rec[s] = {k: v for k, v in given.items() if k != 'axis'}
        axis = given.get('axis')
        if axis is not None:
            align_rec[s]['axis_off_deg'] = round(_vec_angle([c / _norm(axis) for c in axis], model._axis(keys[0], la)),
                                                 4)
            align[s] = axis
    model.set_rules(roles, hinge=sides, twist=share, aim=aim_q, align=align)
    for s, r in align_rec.items():          # what was applied: set_rules declines an axis that is the bone's own
        r['applied'] = roles['upperarm_' + s] in model._align
        if s in align and not r['applied']:
            r['reason'] = 'the axis is the upper arm\'s own (within %g deg): nothing to turn' % ATTITUDE_EPS_DEG
    # the twist hand-off (round 9): its lever from the elbow as the hinge plays it, so the hinge goes on first
    lever = {}
    if share:
        for s in share:
            tgt = played_flexion(model, roles, s)
            src = source_elbow_flex[s]
            raw = [twist_lever(src[i], tgt[i]) for i in range(len(keys))]
            low = lowpass(raw, TWIST_SHARE_HZ, 1.0 / dt) if len(keys) > 2 and TWIST_SHARE_HZ < 0.5 / dt else raw
            # the filter's ripple on a lever of 1 (1 - 1e-14) is no lever
            lever[s] = {k: 1.0 if low[i] > 1.0 - 1e-9 else max(0.0, low[i]) for i, k in enumerate(keys)}
            share_rec[s].update({'lever_min': round(min(lever[s].values()), 4),
                                 'lever_mean': round(sum(lever[s].values()) / len(keys), 4),
                                 'lever_frames_below_1': sum(1 for v in lever[s].values() if v < 1.0)})
        model.set_rules(roles, hinge=sides, twist=share, aim=aim_q, lever=lever,
                        source_flex={s: dict(zip(keys, source_elbow_flex[s])) for s in share}, align=align)

    def gated(key):
        """One obstacle mask for the push-out, the record and the run's check: every piece against the body and
        the floor; a weapon also against the other arm's capsules; an arm piece never against the other arm."""
        cs = cap_side.get(key[2])
        return key[2] == 'floor' or cs is None or (key[0] in weapon_bones and cs != piece_side[key[0]])

    base = swing_clearance(model.frames_at(0.0), parents, roles, caps, pieces)
    # the allowance: the margin, or the carry's own distance where its idle is closer; the floor: z >= 0
    need = {key: (0.0 if key[2] == 'floor' else min(margin, c)) - SWING_EPS_CM for key, c in base.items()
            if gated(key)}
    budget = {s: source_hand_travel[s] * ratio for s in sides}
    model.need, model.budget, model.hands = need, budget, hands
    # the lift bound's measure per arm: its chest and shoulder, world up as that chest sees it, its points (the hand,
    # each held prop's far end) and their carry elevations
    model.lift = {}
    if source_hand_lift is not None:
        carry0 = model.frames_at(0.0)
        for s in sides:
            if s not in source_hand_lift or not roles.get('upperarm_' + s):
                continue
            chest = parents[roles['clavicle_' + s]]
            axis = lift_axis(frames, chest)
            pts = lift_points(roles, s, props)
            c0 = {n: lift_elevations(carry0, chest, roles['upperarm_' + s], pt, axis) for n, pt in pts.items()}
            model.lift[s] = {'chest': chest, 'shoulder': roles['upperarm_' + s], 'hand': hands[s], 'points': pts,
                             'axis': axis, 'carry_deg': {n: sum(h) / len(h) for n, h in c0.items()},
                             'bound_deg': source_hand_lift[s] * (1.0 + SWING_LIFT_TOL)}

    # alpha: the smaller of the travel bound (the largest step whose hand travel fits the budget) and the lift bound
    # (the largest step whose hand lift fits, down to the floor), or the override
    alphas, travel_c, lift_c, lift_met, distal = {s: 1.0 for s in 'lr'}, {}, {}, {}, {}
    for s in sides:
        c = 1.0
        while c > 0.0 and swing_travel(model.frames_at({s: c}), parents, roles, [hands[s]])[hands[s]] > \
                budget[s] + SWING_EPS_CM:
            c = _grid_down(c, step)
        travel_c[s] = alphas[s] = c
        if s in model.lift and s in armed and override is None:
            distal[s] = _distal_share(model, s, c, model.lift[s], step)
        if s in model.lift:
            m = model.lift[s]
            c = 1.0
            while c > SWING_LIFT_FLOOR and _lift_up(model.frames_at({s: c}), m)[0] > m['bound_deg'] + SWING_EPS_CM:
                c = max(SWING_LIFT_FLOOR, _grid_down(c, step))
            lift_c[s] = c
            # the smaller of the two; the lift need not fall with alpha everywhere, so where the travel's smaller
            # alpha lifts past the bound, the same search goes on from there (to the floor)
            c = min(travel_c[s], c)
            while c > SWING_LIFT_FLOOR and _lift_up(model.frames_at({s: c}), m)[0] > m['bound_deg'] + SWING_EPS_CM:
                c = max(SWING_LIFT_FLOOR, _grid_down(c, step))
            alphas[s] = c
            # met: at the arm's alpha, before the push-out (the record's 'passed' is the final arm's)
            lift_met[s] = _lift_up(model.frames_at({s: c}), m)[0] <= m['bound_deg'] + SWING_EPS_CM
    if override is not None:
        for s in armed:
            alphas[s] = override
    chest = {s: parents[roles['clavicle_' + s]] for s in sides}
    jerk_bones = {s: [p['bone'] for p in props if p['side'] == s] or [hands[s]] for s in sides}
    # each arm's spread window (round 5): half its own swing's period, or the caller's
    spread_s = {s: (swing_half_period_s(frames, keys, chest[s], hands[s], dt) if window_s is None else window_s)
                for s in sides}

    def whip_and_push(alphas):
        """damp_whip, then the push-out, at these alphas: (whip record, the _Push, its stats per arm)."""
        model.whip = None
        wr = damp_whip(model, alphas, props, dt) if whip else {'enabled': False, 'reason': 'off (--no-damp-whip)'}
        push = _Push(model, parents, roles, caps, pieces, need, alphas)
        stats = {s: {} for s in sides}

        def jerk(s):
            if not source_accel or s not in source_accel:
                return None
            fr = model.frames_at(alphas, None, push.corr)
            over, worst = set(), None
            for b in jerk_bones[s]:
                o, w = jerk_over(piece_accel(fr, keys, b, chest[s], dt), source_accel[s], keys)
                over |= set(o)
                worst = w if worst is None or w['of_band'] > worst['of_band'] else worst
            return sorted(over), worst

        for rnd in range(2):            # twice: a weapon's obstacles include the other arm, which its own push moves
            for s in sides:
                if rnd and s not in armed:
                    continue
                push.corr[s] = {}
                raw, state, elbow = {}, {}, [0] * len(PUSH_JOINT_ROLES)
                for k in keys:                      # each frame's own correction, alone
                    if max(push.depths(push.frame(k), s, k).values(), default=0.0) <= PUSH_TOL_CM:
                        continue
                    state[k], e = push.solve(s, k)
                    elbow = [x + y for x, y in zip(elbow, e)]
                    c = push.corr[s].pop(k, None)
                    # a frame no turn clears does not drive its neighbours: its partial turn is no frame's need, and
                    # held over the window it overrode the needs around it (Aurora's sword, Charleston 263-269)
                    if c is not None and state[k] != 'not clearable':
                        raw[k] = c
                # the half swing first; where its spread leaves frames past their allowance (corrections turning
                # different ways average out over a long window), half that, down to one frame: the longest that
                # holds every clearable frame (else the one leaving fewest) is kept
                tried, results = [], []
                ladder = spread_s[s] is None        # no usable swing period: the round-4 ladder (jerk band)
                rungs = list(PUSH_WINDOWS_S) if ladder else None
                w = rungs.pop(0) if ladder else spread_s[s]
                while True:
                    need_k, st_k = dict(raw), dict(state)
                    for _r in range(PUSH_SPREAD_ROUNDS):
                        push.corr[s] = spread_corrections(need_k, keys, int(round(w / dt)))
                        miss = [k for k, d in push.worst(s, keys).items() if d > PUSH_TOL_CM and
                                st_k.get(k) != 'not clearable']
                        if not miss:
                            break
                        for k in miss:      # that frame's own need on top of what the spread gave it, spread again
                            st, e = push.solve(s, k)
                            elbow = [x + y for x, y in zip(elbow, e)]
                            if st == 'not clearable':
                                st_k[k] = st
                            elif k in push.corr[s]:
                                need_k[k] = push.corr[s][k]
                        # what still misses after the last round goes to the swing's dip (below), never an
                        # unspread repair, which is a twitch
                    push.corr[s] = spread_corrections(need_k, keys, int(round(w / dt)))
                    left = sum(1 for k, d in push.worst(s, keys).items() if d > PUSH_TOL_CM and
                               st_k.get(k) != 'not clearable')
                    j = jerk(s)
                    tried.append({'window_s': w, 'residual_frames': left, 'jerk_over': None if j is None else len(j[0]),
                                  'jerk_worst': None if j is None else j[1]})
                    results.append((w, dict(push.corr[s]), st_k))
                    if ladder:
                        if (not left and not tried[-1]['jerk_over']) or not rungs:
                            break
                        w = rungs.pop(0)
                        continue
                    if not left or w <= dt:
                        break
                    w = max(dt, w / 2.0)
                pick = min(range(len(results)), key=lambda i: (tried[i]['residual_frames'],
                                                               tried[i]['jerk_over'] or 0 if ladder else 0, i))
                w, push.corr[s], state = results[pick]
                stats[s] = {'raw': raw, 'state': state, 'window_s': w, 'elbow_turns': elbow, 'repaired': [],
                            'tried': tried}
        return wr, push, stats

    whip_rec, push, stats = whip_and_push(alphas)
    # the swing's dip (round 5, #80): a frame the push-out leaves past its allowance (no turn within PUSH_MAX_DEG
    # clears it, or the spread could not hold it) lowers the arm's alpha there instead (_dip_choice: the largest probe
    # that clears it, else the one that leaves it least deep, and only when that is less deep than undipped, over every
    # obstacle: a dip never trades one hit for a worse one), no lower than SWING_LIFT_FLOOR (the lowest arm amount
    # judged without a stiffness complaint), spread as the corrections are (swing_dip): the arm eases toward its carry
    # and back over its spread window. The whip and the push-out then run again on the dipped arm, and the shipped pose
    # is checked: every frame the dip lowered must be no deeper past its allowance than undipped (the probes see the
    # arm undamped; the damping is recomputed on the dipped arm); the needs within a window of a frame that got deeper
    # are dropped and the arm run again, at most SWING_DIP_ROUNDS times, and an arm still worse after that is undipped.
    dips, ref, base0, needs_all, rejected, win = {}, {}, {}, {}, {}, {}
    for s in sides:
        if override is not None and s in armed:
            continue
        ref[s] = _arm_obstacles(push, s, keys)
        base0[s] = {k: alpha_at(arm_alphas(alphas)[s], k) for k in keys}
        needs_all[s], rejected[s] = {}, set()
        # the dip eases over half the arm's swing (the window the corrections aim for, before any halving), or,
        # with no usable period, the corrections' own window
        ease = spread_s[s] if spread_s[s] is not None else stats[s].get('window_s')
        win[s] = int(round(ease / dt)) if ease else 0

    def deeper(s):
        """The frames the dip lowered on which any obstacle is now hit deeper than undipped (the shipped pose)."""
        env = {k: alpha_at(arm_alphas(alphas)[s], k) for k in keys}
        low = [k for k in keys if env[k] < base0[s][k] - 1e-12]
        cur = _arm_obstacles(push, s, low)
        return [k for k in low if any(v > max(ref[s][k].get(o, v), PUSH_TOL_CM) + PUSH_TOL_CM
                                      for o, v in cur[k].items())]

    for _round in range(SWING_DIP_ROUNDS + 1):
        changed = False
        for s in list(ref):
            cur = push.worst(s, keys)
            worse = deeper(s) if needs_all[s] else []
            if worse:                     # the shipped pose went deeper: drop the needs that lowered those frames
                idx = {k: i for i, k in enumerate(keys)}
                drop = {n for n in needs_all[s] for w in worse if abs(idx[n] - idx[w]) <= win[s]}
                for n in drop:
                    needs_all[s].pop(n, None)
                    rejected[s].add(n)
                changed = True
            if _round < SWING_DIP_ROUNDS:
                stuck = [k for k in keys if cur[k] > PUSH_TOL_CM and k not in needs_all[s] and k not in rejected[s]]
                for k in stuck:
                    a, w_at, w0, below = _dip_choice(push, s, k, base0[s][k], step,
                                                     min(base0[s][k], SWING_LIFT_FLOOR))
                    if a is None:
                        rejected[s].add(k)
                        continue
                    needs_all[s][k] = a
                    d = dips.setdefault(s, {'frames': [], 'need': {}, 'probe_worst_cm': {}, 'window_s': win[s] * dt})
                    d['probe_worst_cm'][int(k)] = [round(w0, 4), round(w_at, 4)]
                    if below:
                        d.setdefault('below_floor_needs', []).append(int(k))
                    changed = True
            if changed or worse:
                env = swing_dip(base0[s], needs_all[s], keys, win[s])
                alphas[s] = _track(env, keys)
        if not changed:
            break
        whip_rec, push, stats = whip_and_push(alphas)
    for s in list(ref):                  # still deeper after the last round: the arm keeps no dip at all
        if needs_all[s] and deeper(s):
            needs_all[s] = {}
            alphas[s] = _track(base0[s], keys)
            dips.setdefault(s, {})['reverted'] = True
            whip_rec, push, stats = whip_and_push(alphas)
    for s, d in dips.items():
        env = {k: alpha_at(arm_alphas(alphas)[s], k) for k in keys}
        d['frames'] = sorted(int(k) for k in needs_all[s])
        d['need'] = {int(k): a for k, a in sorted(needs_all[s].items(), key=lambda kv: int(kv[0]))}
        d['not_dipped'] = sorted(int(k) for k in rejected[s])
        d['min_alpha'] = round(min(env.values()), 4)
        d['frames_lowered'] = sum(1 for k in keys if env[k] < base0[s][k] - 1e-12)
        d['max_step_per_frame'] = round(max((abs(env[b] - env[a]) for a, b in zip(keys, keys[1:])), default=0.0), 6)
        d['mean_alpha'] = round(sum(env.values()) / len(env), 4)
        d['below_floor_needs'] = sorted(f for f in d.get('below_floor_needs', []) if str(f) in needs_all[s])
        under = [env[k] < min(base0[s][k], SWING_LIFT_FLOOR) - 1e-12 for k in keys]
        run = longest = 0
        for u in under:
            run = run + 1 if u else 0
            longest = max(longest, run)
        d['below_floor_frames'] = sum(under)
        d['below_floor_longest_s'] = round(longest * dt, 4)
        # more than one swing period in a row under the floor: arm stiffness the eye must judge (flagged in the log)
        period = 2.0 * spread_s[s] if spread_s[s] is not None else None
        d['below_floor_long'] = bool(period and longest * dt > period)
        hand = hands[s]
        t_dip = swing_travel(model.frames_at({s: _track(env, keys)}), parents, roles, [hand])[hand]
        t_base = swing_travel(model.frames_at({s: _track(base0[s], keys)}), parents, roles, [hand])[hand]
        d['hand_travel_kept'] = round(t_dip / t_base, 4) if t_base > 0 else 1.0
    dips = {s: d for s, d in dips.items() if d.get('frames') or d.get('reverted')}
    model.corr = {s: dict(push.corr[s]) for s in 'lr'}
    # the held props' finish (round 25): the heft (round 26), the swing re-time and the floor clearance, on the
    # arm as it ships
    finish_rec = finish_held_props(model, alphas, props, parents, roles, caps, pieces, need, dt, source_accel,
                                   retime=retime, floor_clear=floor_clear, heft=heft, heft_frame=heft_frame,
                                   heft_aim=heft_aim, heft_follow=heft_follow, travel_budget=budget)
    steady = heft_steady_sides(finish_rec)

    damped, model.whip, shares, model.distal, finished = model.whip, None, model.distal, {}, model.finish
    model.finish = None
    full = model.frames_at(1.0)             # the full swing: the bake's, undamped, every joint at 1
    model.whip, model.distal, model.finish = damped, shares, finished
    final = model.frames_at(alphas, None, model.corr)
    whip_after_push(whip_rec, final, keys, props, parents, roles, dt)
    # the run's weapon jerk row on the arm as it ships (weapon_jerk: each held prop, or an empty arm's hand, against
    # its source hand): a bound the run holds every arm to, so the own axis' comparison scores it (arm_score)
    jerk_final = {}
    for s in sides:
        if source_accel and s in source_accel:
            worst, n_over = None, 0
            st = s in steady            # a hand hefted in the component frame: its weapons against the steadied chest
            bare = heft_bare(finish_rec) if st else {}
            for b in jerk_bones[s]:
                o, w = jerk_over(piece_accel(final, keys, b, chest[s], dt, JERK_STEADY_HZ if st else None),
                                 source_accel[s], keys, bare.get(b))
                n_over += len(o)
                worst = w if worst is None or w['of_band'] > worst['of_band'] else worst
            jerk_final[s] = dict(worst, bones=jerk_bones[s], frames_over=n_over)
            if st:
                jerk_final[s]['chest'] = 'steadied %g Hz' % JERK_STEADY_HZ
    # the lift the push-out adds on top of the arm at its alpha (a forearm turned out of the thigh tilts a sword's
    # tip up): the bound governs the swing amount, the push-out its own turn (PUSH_MAX_DEG), so the check allows it
    # (the finish's own lift counts with the push-out's: both go on top of the arm at its alpha)
    finished, model.finish = model.finish, None
    pre_push = model.frames_at(alphas) if model.lift else None
    model.finish = finished
    for s, m in model.lift.items():
        m['push_deg'] = max(0.0, _lift_up(final, m)[0] - _lift_up(pre_push, m)[0])
    # the joint rules on the final arm: each turn (the motion check takes them back out), the elbow's flexion with
    # and without its hinge, the twist share's and the aim's
    model.turns = model.joint_turns(alphas, model.corr)
    # the elbow's and the share's own records without the twist hand-off (its turn is recorded on its own)
    model.handoff = False
    bare = model.joint_turns(alphas, model.corr)
    hinged, model._hinge = model._hinge, {}
    unhinged = model.frames_at(alphas, None, model.corr)
    model._hinge = hinged
    model.handoff = True
    rules = {}
    for s in sides:
        r = rules[s] = {}
        ua, la, ha = (roles.get(x + s) for x in PUSH_JOINT_ROLES)
        n_h, carry_flex = model.hinge_plane(s, roles)
        if la in model._hinge:
            def flex(fr_):
                return [model.flexion(k, la, acclaim.mat_mul(acclaim.transpose(_m(fr_[k][ua][1])), _m(fr_[k][la][1])))[0]
                        for k in keys]

            def off_plane(fr_):
                out = []
                for k in keys:
                    loc = acclaim.mat_mul(acclaim.transpose(_m(fr_[k][ua][1])), _m(fr_[k][la][1]))
                    f = acclaim.mat_vec(loc, model.t[k, ha])
                    nn = model.flexion(k, la, loc)[1]
                    out.append(abs(math.degrees(math.asin(max(-1.0, min(1.0, sum(
                        f[i] * nn[i] for i in range(3)) / _norm(f)))))))
                return max(out)
            before, after = flex(unhinged), flex(final)
            t = bare.get(la, {})
            r['elbow'] = {'knee_deg': round(model._hinge[la][2], 4), 'carry_deg': round(carry_flex, 4),
                          'out_of_plane_max_before_deg': round(off_plane(unhinged), 4),
                          'out_of_plane_max_after_deg': round(off_plane(final), 4),
                          'min_before_deg': round(min(before), 4), 'min_after_deg': round(min(after), 4),
                          'frames_past_straight_before': sum(1 for v in before if v < 0.0),
                          'frames_turned': len(t), 'max_turn_deg': round(max(
                              (_norm(_q_rotvec(q)) for q in t.values()), default=0.0), 4)}
        else:
            r['elbow'] = {'hinge': None, 'carry_deg': None if carry_flex is None else round(carry_flex, 4),
                          'reason': 'no forearm-hand chain' if carry_flex is None else
                          'the carry elbow is straighter than %g deg: no hinge plane' % ELBOW_HINGE_MIN_DEG}
        # each upper-arm rule's own turn on the arm as it ships (the share's and the own axis', apart: bare holds them
        # composed)
        ua_parts = []
        if ua in model.arm:
            al = arm_alphas(alphas)[s]
            for k in keys:
                p = {}
                model._local(k, ua, alpha_at(al, k), model.corr, parts=p)
                ua_parts.append(p)
        if s in share_rec:
            share_deg = [p.get('share', 0.0) for p in ua_parts]
            r['twist'] = dict(share_rec[s], frames_turned=sum(1 for v in share_deg if v > 1e-9),
                              max_turn_deg=round(max(share_deg, default=0.0), 4))
            if la in model._handoff:     # the hand-off as it plays: the twist moved to the forearm, per frame
                al = arm_alphas(alphas)
                moved = [abs(math.degrees(model._handoff_rad(k, ua, alpha_at(al[s], k), model.corr))) for k in keys]
                r['twist'].update({'handoff_frames': sum(1 for v in moved if v > 1e-6),
                                   'handoff_max_deg': round(max(moved), 4)})
        if s in aim_rec:
            r['aim'] = aim_rec[s]
        if s in align_rec:              # the upper arm's own axis: its turn on the delta as played (damped or not)
            r['align'] = dict(align_rec[s])
            if r['align'].get('applied'):
                moved = [p.get('align', 0.0) for p in ua_parts]
                r['align'].update(max_turn_deg=round(max(moved, default=0.0), 4),
                                  frames_turned=sum(1 for v in moved if v > 1e-9))
        if ha in model._exch:           # the hand's own delta: its turn on the hand as it ships (with it, without it)
            al = arm_alphas(alphas)[s]
            exch = model._exch
            model._exch = {}
            without = [model._local(k, ha, alpha_at(al, k), model.corr) for k in keys]
            model._exch = exch
            moved = [_rot_angle(acclaim.mat_mul(model._local(k, ha, alpha_at(al, k), model.corr), acclaim.transpose(o)))
                     for k, o in zip(keys, without)]
            r['hand'] = {'frames_turned': sum(1 for v in moved if v > 1e-4),      # acos's own noise: ~1e-6
                         'max_turn_deg': round(max(moved, default=0.0), 4),
                         'mean_turn_deg': round(sum(moved) / len(moved), 4) if moved else 0.0}
    clear_full = swing_clearance(full, parents, roles, caps, pieces)
    clear = swing_clearance(final, parents, roles, caps, pieces)
    trav_full = swing_travel(full, parents, roles, list(hands.values()))
    trav = swing_travel(final, parents, roles, list(hands.values()))
    out = {}
    for s in 'lr':
        if s not in sides:
            out[s] = {'alpha': 1.0, 'bound_by': 'nothing to keep clear', 'weapons': [], 'pieces': []}
            continue
        bones = {p['bone'] for p in push.mine[s]}
        part = lambda d: {k: v for k, v in d.items() if k[0] in bones and k in need}  # noqa: E731  (gated only)
        viol = {k: c for k, c in part(base).items() if c < (0.0 if k[2] == 'floor' else margin)}
        after = {k: c - need[k] for k, c in part(clear).items()}
        missing = {k[3] for k, v in after.items() if v < -PUSH_TOL_CM - 1e-3}
        # not clearable: the solver found no turn that helps (recorded, reported); residual: anything else still past
        # its allowance on the final track (the spread or the other arm undid it), which the run fails on
        not_clear = sorted((k for k in missing if stats[s]['state'].get(k) == 'not clearable'), key=int)
        residual = sorted(missing - set(not_clear), key=int)
        corrected = sorted(model.corr[s], key=int)
        per = [[math.sqrt(sum(c * c for c in _q_rotvec(model.corr[s][k][j]))) for k in corrected]
               for j in range(len(PUSH_JOINT_ROLES))]
        angles = [max(v) for v in zip(*per)] if corrected else []
        from_override = override is not None and s in armed
        st = stats[s]
        al = arm_alphas(alphas)[s]
        a0 = max(al.values()) if isinstance(al, dict) else al
        bound = 'override' if from_override else ('dip' if s in dips else (
            'lift' if a0 < travel_c[s] else ('travel' if travel_c[s] < 1.0 else 'none')))
        lift = None
        if s in model.lift:
            m = model.lift[s]
            lift = dict(lift_check(final, {s: m})[s], hand=m['hand'], chest=m['chest'], shoulder=m['shoulder'],
                        points=sorted(m['points']), axis=[round(c, 6) for c in m['axis']],
                        carry_deg={n: round(v, 4) for n, v in sorted(m['carry_deg'].items())},
                        source_lift_deg=round(source_hand_lift[s], 4), tol=SWING_LIFT_TOL,
                        floor=SWING_LIFT_FLOOR, before_deg=round(_lift_up(full, m)[0], 4), lift_alpha=lift_c[s],
                        met=lift_met[s])
            lift['after_deg'] = lift.pop('lift_deg')
        out[s] = {'alpha': alphas[s], 'bound_by': bound, 'from_override': from_override, 'travel_alpha': travel_c[s],
                  'jerk': jerk_final.get(s),
                  'dip': dips.get(s),
                  'lift_alpha': lift_c.get(s), 'lift': lift, 'distal': distal.get(s),
                  'attitude': attitude[s][1] if s in attitude else None,
                  'rules': rules.get(s),
                  'feasible': not not_clear and not residual,
                  'weapons': [p['bone'] for p in props if p['side'] == s],
                  'pieces': [{'bone': p['bone'], 'piece': p.get('piece', 'weapon')} for p in push.mine[s]],
                  'push': {'frames_needing': len(st['raw']), 'frames_corrected': len(corrected),
                           'corrected_frames': [int(k) for k in corrected],
                           'max_deg': round(max(angles, default=0.0), 4),
                           'mean_deg': round(sum(angles) / len(angles), 4) if angles else 0.0,
                           'joints': {r.rstrip('_'): {'turns': st['elbow_turns'][j],
                                                     'max_deg': round(max(per[j], default=0.0), 4),
                                                     'mean_deg': round(sum(per[j]) / len(per[j]), 4) if per[j] else 0.0}
                                      for j, r in enumerate(PUSH_JOINT_ROLES)},
                           'elbow_turns': st['elbow_turns'][1], 'window_s': st['window_s'], 'tried': st['tried'],
                           'repaired_unspread_frames': [int(k) for k in st['repaired']],
                           'not_clearable_frames': [int(k) for k in not_clear],
                           'residual_frames': [int(k) for k in residual],
                           'min_over_allowance_cm': round(min(after.values()), 4) if after else None},
                  # the arm's swing as written against the full swing (the source's, retargeted)
                  'swing_range_deg': {'written': round(swing_range_deg(final, parents, roles, s), 2),
                                      'full_swing': round(swing_range_deg(full, parents, roles, s), 2),
                                      'carry': round(swing_range_deg(model.frames_at(0.0), parents, roles, s), 2)},
                  'clearance': {'passed': not not_clear and not residual, 'min': _worst(part(clear)),
                                'min_against_body': _worst({k: v for k, v in part(clear).items() if k[2] != 'floor'}),
                                'full_swing_min': _worst(part(clear_full)),
                                'baseline': {'min': _worst(part(base)), 'below_margin': len(viol),
                                             'worst_below_margin': _worst(viol)}},
                  'travel': {'passed': trav[hands[s]] <= budget[s] + SWING_EPS_CM, 'hand': hands[s],
                             'source_hand_cm': source_hand_travel[s], 'ratio': ratio,
                             'budget_cm': round(budget[s], 4), 'before_cm': round(trav_full[hands[s]], 4),
                             'after_cm': round(trav[hands[s]], 4)}}
    rec = {'alpha': {s: out[s]['alpha'] for s in 'lr'}, 'arms': out, 'override': override, 'whip': whip_rec,
           'attitude': {s: {'chest': attitude[s][1]['chest'], 'q': q, 'deg': attitude[s][1]['deg']}
                        for s, q in model.attitude.items()},
           'attitude_deg': {s: a[1]['deg'] for s, a in sorted(attitude.items())},
           # per arm at a glance: the alpha written, which bound set it, each bound's alpha, limit and measure
           'summary': {s: {'alpha': alpha_summary(out[s]['alpha']), 'bound_by': out[s]['bound_by'],
                           'attitude_deg': (out[s].get('attitude') or {}).get('deg'),
                           'distal_e': (out[s].get('distal') or {}).get('e'),
                           'travel': None if 'travel' not in out[s] else {
                               'alpha': out[s]['travel_alpha'], 'budget_cm': out[s]['travel']['budget_cm'],
                               'measured_cm': out[s]['travel']['after_cm'], 'passed': out[s]['travel']['passed']},
                           'lift': None if not out[s].get('lift') else {
                               'alpha': out[s]['lift_alpha'], 'bound_deg': out[s]['lift']['bound_deg'],
                               'measured_deg': out[s]['lift']['after_deg'], 'point': out[s]['lift']['point'],
                               'met': out[s]['lift']['met'],
                               'passed': out[s]['lift']['passed']}}
                       for s in 'lr'},
           'feasible': all(out[s].get('feasible', True) for s in 'lr'), 'step': step, 'margin_cm': margin,
           'floor_z_cm': 0.0, 'push_tol_cm': PUSH_TOL_CM, 'weapon_stations': {p['bone']: len(prop_radii(p)) for p in props},
           'capsules': [c[0] for c in caps],
           'weapons': {p['bone']: {'side': p['side'], 'radius_cm': p['radius'], 'radii_cm': prop_radii(p),
                                   'sections': p.get('sections'), 'a_local': p['a'], 'b_local': p['b']}
                       for p in props},
           'arm_pieces': {p['bone']: {'side': p['side'], 'piece': p['piece'], 'radius_cm': p['radius'],
                                      'a_local': p['a'], 'b_local': p['b']} for p in parts},
           'travel_definition': 'the hand\'s chest-relative principal-axis range (cm)',
           'lift_definition': 'the most the elevation seen from the shoulder (chest frame, against the chest\'s mean '
                              'world up) of the hand or a held prop\'s far end rises above its carry elevation (deg), '
                              'against the source hand\'s rise above its neutral frame',
           'lift_tol': SWING_LIFT_TOL, 'lift_floor': SWING_LIFT_FLOOR,
           'distal': {s: d['e'] for s, d in sorted(distal.items())},
           'distal_definition': 'an armed arm whose held prop\'s far end sits above its hand at the carry plays its '
                                'elbow and wrist at alpha x e: the largest e (step, down to 0) at which that far end '
                                'lifts no further than max(its hand\'s lift, its own lift with the elbow and wrist at '
                                'the carry) x (1 + lift_tol); any other armed arm e = 1, the would-be e recorded',
           'weapon_vs_weapon': {'measured_only': True, 'chosen': weapon_gap(final, props),
                                'full_swing': weapon_gap(full, props)},
           'finish': finish_rec}
    return rec, model


# --- the held prop's finish (round 25) -------------------------------------------------------------------------------
# Two notes on the 07_01 walk, every round since round 8: on each right back swing the weapon "slows down and
# accelerates" again (review frames ~30 and ~60), and Aurora's sword tip comes "too close to the ground". Measured on
# the round-14 capture and an offline rebuild of this stage (Grux's right weapon to 0.005 deg): the dip is in the
# weapon's turn, its SWING square to the blade (its roll about the blade is under 20 deg/s there), and the hand's
# chest-relative travel slows evenly through it. The source hand has it at every stage (raw, despiked, low-passed; a
# looser low-pass deepens it): the performer's wrist. The tip is low because the back swing tilts a 104 cm blade
# 18-22 deg below the carry's 35 deg (the carry alone holds the tip 22 cm up; the performer's proportions would hold
# it lower still). Both are finished on the arm as it ships, after the push-out, by turning the hand alone (the wrist
# takes it): finish_held_props.
#
# SWING RE-TIME. Per armed arm, the prop's far end (the TIP) and the hand's chest-relative turn, key by key. The tip's
# travel on that turn alone (a roll about the blade moves no tip) is the turn's arc length. A half swing runs between
# two reversals of that travel along its principal direction (its signed speed low-passed at RETIME_BAND_HZ, the speed
# profile as the eye reads it). Its DIP: the deepest its band speed falls below the lower of its highest speeds before
# and after, as a share of that (0: one hump; it cannot invent a dip nor miss one). A half swing is re-timed when it is
# whole (not cut by the take's ends: its humps are unknown there), at least RETIME_MIN_HALF_S long, travels at least
# RETIME_MIN_TRAVEL_CM and dips at least RETIME_DIP. The duration is what tells a carried swing from a gesture: the
# walk's back swings last 0.58-0.67 s and dip 0.14-0.39; every 93_03 Charleston half swing that dips (0.11-0.50, the
# lead-in to a flick) lasts at most 0.43 s; the walk's left axe dips at most 0.056 inside its whole half swings. One
# take of each: provisional, like every threshold here. The target is the tip's WHOLE chest-relative speed (the hand's
# own travel included) made one hump: its L2-nearest single hump (unimodal regression), eased (Gaussian,
# RETIME_EASE_S) on the stretch the fit changes and blended back over 3 sigma at each end, that stretch's travel kept.
# The turn's speed takes the difference (target - whole) on top of its own, and the hand plays the same turns, key
# for key, at the new times (slerp between keys): the path is the take's, only its timing changes, and every key
# outside the stretch keeps its time and pose. Bounded: no key more than RETIME_MAX_SHIFT_S off its time, no hand more
# than RETIME_MAX_DEG off its turn. Guarded: the weapon jerk row's band (weapon_jerk) and the push-out's allowances
# must hold where they held; else the shift is scaled back (RETIME_SCALES), and then the half swing is left.
#
# FLOOR CLEARANCE. A hero's carry.json floor_clear_cm (with its why): every held prop's surface stays that far above
# the floor. Each frame short of it turns its hand about the hand, in the vertical plane of the prop (the least turn
# that clears it); the turns are eased over FLOOR_RAMP_S either side (raised cosine bumps, their upper envelope,
# Gaussian-eased, scaled to cover every short frame). Bounded by FLOOR_MAX_DEG, guarded as the re-time. Not the
# push-out's floor allowance: its spread holds a correction over half a swing each way (a second), and a frame it
# cannot clear lowers the arm's alpha.
#
# Inert where nothing qualifies: model.finish stays None and the arm is the push-out's, bit for bit.
RETIME_BAND_HZ = 4.0
RETIME_DIP = 0.1
RETIME_MIN_HALF_S = 0.5
RETIME_MIN_TRAVEL_CM = 20.0
RETIME_EASE_S = 0.04
RETIME_MAX_SHIFT_S = 0.05
RETIME_MAX_DEG = 5.0
RETIME_SCALES = (1.0, 0.75, 0.5, 0.25)
RETIME_FLOOR_SHARE = 0.05          # the turn's re-timed speed never below this share of its own
RETIME_CHANGE_TOL = 1e-6           # of the half swing's mean step: below it the fit left the step as it was
FLOOR_RAMP_S = 0.25
FLOOR_MAX_DEG = 10.0

# THE HEFT (round 26, the round-15 review: the 93_03 sword "is moving as though its way too light, especially the tip
# of the sword it jittering around in places, when it should feel heavier and more spatially dampened"; Grux on the
# 07_01 walk: "the weapon movement should be smoother through space. there is still some jitter coming through").
# Measured on the round-15 review captures (30 fps; research/weapon-heft-r26.md): the tip's motion above 5 Hz is the
# weapon's TURN about its grip far more than the grip's travel (93_03 sword 3.5 against 1.1 cm rms), and the hand's
# chest-relative turn carries more of its motion above 5 Hz than the source hand it was made from (93_03 sword 0.110
# of it against the 6 Hz-cleaned source's 0.014): the arm stage adds it. On the Charleston the worst frames sit at the
# ends of damp_whip's spans, where the arm passes between undamped and damped over 0.15 s. A held weapon has mass: its
# orientation cannot change faster than the hand can torque it.
# The heft is that inertia, everywhere and not only inside a whip span: per armed arm whose held prop has a heft
# (carry.json heft_hz {prop bone: Hz}), the prop's orientation in its arm's chest frame (or the component frame,
# heft_frame 'component') is low-passed by a CRITICALLY DAMPED filter (two equal first-order poles: the step response
# of a mass on a critically damped spring, no overshoot and so no wobble of its own), run forward and back (zero
# phase: no lag, the swing's timing kept; the impulse response is symmetric and positive, so the tip never rings past
# where the hand took it). heft_hz is the whole filter's half-power frequency: motion of the weapon's turn slower than
# it passes, faster is held back as a heavy body's would be. The hand turns about itself to carry the filtered
# orientation (the weapon rides the hand, so its grip never leaves the palm; the wrist takes the difference).
# Bounded: the hand's turn off the arm's own stays under HEFT_MAX_DEG on every frame (where the filter wants more the
# filtered turn is blended back toward the hand's own over a smoothed envelope: a wrist limit, not a clamp). Guarded
# as the finish: no new weapon jerk band frame, no clearance deeper past its allowance, no longer whip run, no higher
# lift, and the tip's swing range kept (HEFT_RANGE_KEEP); else the whole arm's heft is scaled back (HEFT_SCALES), and
# then left. It runs before the re-time and
# the floor clearance, which then work on the hefted arm. An arm with no heft is untouched, bit for bit.
HEFT_ORDER = 2                  # equal first-order poles per direction: 2 is critically damped
HEFT_MAX_DEG = 20.0             # damp_whip's wrist bound (WHIP_WRIST_P95_DEG), held on every frame
HEFT_SCALES = (1.0, 0.75, 0.5, 0.25)
HEFT_FRAMES = ('chest', 'component')
# What the heft low-passes (round 26, the second walk bake): 'turn', the prop's orientation (above); 'tip', the path
# of its far end (the head), the hand turning the haft about itself to point it there (heft_aim_plan). On the 07_01
# walk the tips sway 2.75-3.55 cm in 2-5 Hz on screen at each footfall, mostly where the grip itself is carried by the
# step; the orientation's low-pass leaves that (the grip's bob turns no orientation), aiming the head does not: offline
# on the round-15 capture at 2 Hz Grux's right head 3.55 -> 2.62 cm, left 2.75 -> 1.79, the haft turned 3.1 deg at most.
HEFT_AIMS = ('turn', 'tip')
# the swing's extremes: a filter that never overshoots rounds them (at 2.5 Hz a 0.9 Hz walk swing keeps ~0.95 of its
# amplitude), so the tip's chest-relative range over the take must keep this share, or the heft is scaled back
HEFT_RANGE_KEEP = 0.9
# Where the heft would put the weapon deeper into the body past its allowance, over the weapon jerk band, or a lifted
# point above the highest the arm reaches without it (round 26's second bake: the walk's right arms refused for a
# 0.3 deg higher lift peak), on some keys (the first bake: Grux's Charleston axes, 4-69 keys of 442), it is held back
# THERE, not over the whole
# take: those keys keep the arm's own turn and the heft eases back in around them (heft_hold, sigma HEFT_HOLD_S), up to
# HEFT_HOLD_ROUNDS times as the neighbours are checked again; only what is left after that scales the whole arm.
HEFT_HOLD_S = 0.04
HEFT_HOLD_ROUNDS = 6
# THE FOLLOW (round 39, the 07_01 walk: "the heavy weapons should have a bit more weight and should have more weighty
# follow through on the swings. not feel weightless like styrofoam"; the sword in the same round: "a nice weighty
# feel now"). Measured on the round-39 capture (research/weapon-follow-r39.md): the zero-phase heft adds no lag and
# no overshoot by design, and the axes' turn tracked the arm's within half a frame at 30 fps (left -0.1, right +0.4;
# the sword +0.2), turning back with it at every reversal (the left within 0.35 frame and 0.02 deg past the arm's
# extreme, the right 0.2-1.7 frames late and 0.75 deg past at most): a weapon with no inertia of its own, as light
# as the sword. A heavy weapon held in a hand is a mass on a spring (the
# grip): it is turned late and carries on past where the arm turns back. The follow is that: per held prop with a
# follow (carry.json heft_follow_hz {prop bone: Hz}, the weapon's natural frequency on the grip: the lower, the
# heavier), its hefted turn goes on through a CAUSAL second-order low-pass w^2 / (s^2 + 2 zeta w s + w^2), slightly
# underdamped (HEFT_FOLLOW_ZETA): below its frequency the weapon follows with a lag of about 2 zeta / w, near it it
# carries on past the hand's turn-back (a step overshoots exp(-pi zeta / sqrt(1 - zeta^2)), 16 % at 0.5, and comes
# back under 3 %), settling in under one swing, never ringing.
# It is a second layer ON the heft's accepted result (follow_plan, in finish_held_props after the heft), in the heft's
# frame: the hand's whole turn off its own stays within HEFT_MAX_DEG; guarded as the heft (the jerk band, the
# clearances, the whip run, the lift, the tip's range) against the arm without the finish; where it would cross one,
# it is held back THERE to the heft's own result (heft_hold), which passed them, never to the raw arm; what is left
# scales the follow (HEFT_SCALES), then leaves the heft alone. A prop with no follow is the heft as before, bit for
# bit, and so is the heft's own record with one.
# The tip's range is read on the follow inside the take less HEFT_FOLLOW_EDGE_S at each end: a causal lag cannot
# reach, before the take stops, an extreme the hand reaches in its last frames (the 07_01 bake's right axe: its whole
# range 0.85 of the arm's at 2 Hz, its range inside the take as the heft's, 42.3 against 41.9 deg).
# The filter is warmed up on a past the take could have had, so its first key already carries the lag (no start-up
# transient): a take that loops (heft_loops) is run on its own end, so the weapon's follow through the seam is the
# one it has everywhere else; any other take on its first key travelling back at its first step's speed (nothing the
# take does later is mirrored into its past). The 07_01 and 93_03 bakes do not loop (the 07_01 weapons' turn from
# the last key to the first is 41-56 deg): the follow leaves their seam the input's own, give or take the follow's
# offset at the last key.
# The follow's own share (its wrist bound's and its hold's) eases over HEFT_FOLLOW_EASE_S, not the heft's 0.04 s: a
# ~10 deg layer switched in and out over 0.04 s is itself a 5-10 Hz twitch (the 93_03 bake's left axe, capped on 401
# of 442 keys: its tip above 5 Hz 1.62 with the heft alone, 2.35 cm rms with the fast ease). Where the heft itself
# fades back to the arm, the follow, a low-pass of the heft's result, fades with it smoothly; it is not also cut to
# the heft's share key by key (that re-made the heft's fast fades on top). And the follow may not raise the tip's motion
# above HEFT_FOLLOW_JITTER_HZ, in space, over the heft's result by more than HEFT_FOLLOW_JITTER_TOL (the heft's own
# reason: "smoother through space"; HEFT_FOLLOW_JITTER_FLOOR_CM beside it): else it is scaled back with the rest.
# THE FOLLOW HELD IN PART, IN THE FRAME IT KEEPS MOST IN (round 45, the 93_03 dance: "weapons should feel a bit
# heavier still"; research/weapon-follow-r45.md). On that bake the follow was held back on 121 keys of the left axe and
# 38 of the right, every one but 12 (the lift) by a clearance: the whole follow there would have put the left axe up
# to 23 cm inside the neck's capsule, from a heft that cleared it. A real collision, so the guard stands; but each such
# key dropped ALL of the follow, and the hold's widening (3 sigma of HEFT_FOLLOW_EASE_S, which keeps the share smooth
# enough for the jerk band: at 1 or 0 sigma the band refused the follow down to scale 0.25) spread that over 427 and
# 345 of 442 keys: the left axe kept none of it at 8 of its 9 reversals, lag ~0 ms, 0.15 deg carried on.
# Now a key a clearance or the lift holds keeps the most of the follow found to pass
# there (bisected, HEFT_FOLLOW_PART_STEPS; the jerk band, read over three keys, still holds its keys in full), and the
# whole take is checked again at every scale as before. And the follow is run in each HEFT_FRAMES frame from the same
# heft and the frame that delivers the most of it (its applied turn's mean) is kept: in the component frame the
# follow also lags the torso's own turns, which on a dance swing the axe into the body (the left axe's follow asked up
# to 44 deg there), in the chest frame it lags the arm against the torso only (29 deg); on the 07_01 walk the
# component frame delivers the most (the chest frame's right axe is held back on every key), on the dance the chest.
# THE ARM CARRIES WHAT THE WRIST CANNOT (round 45, still: the dance's left axe, 11 ms late, 0.44 deg carried on, its
# hand at 19.9 of HEFT_MAX_DEG). A heavy weapon's lag is not the wrist's alone: it drags the arm. Where the hand would
# turn past HEFT_MAX_DEG off its forearm, the least share of the follow that brings it back within (follow_arm_split,
# eased as the follow's own share) is carried by the whole arm, turned about the shoulder with the elbow's bend as it
# was (the upper arm's finish), the hand and its weapon riding it: the weapon's attitude is the follow's, its grip
# moved with the arm, the hand on the handle and within its bound. The arm carries the follow's swing of the haft
# only (its roll about the haft stays at the wrist). Every guard reads the moved arm: the clearances (the weapon's
# and, gated, the forearm's and the hand's), the lift (the shoulder's raise of the hand and the tip), the jerk band,
# the whip run, the tip's range and jitter, the hand's travel against the arm swing's budget (travel_over), and,
# where a grip moved, the other side's weapons and arm (pair_deeper: no deeper into them than the arm without the
# finish or the heft it rides on), read as that side's finish left them; the re-time and the floor after re-check
# the wrist and the other side where an arm moved. In two tiers: the follow within the wrist's envelope first (as
# above, its holds as above), then the arm's share beyond it, held back on its own where IT crosses a guard, never
# below the first tier, and applied whole or not at all (else the first tier's own ladder, as before): the arm adds,
# it never costs (the whole follow planned at once, without the envelope, asked so much more that its holds took
# the 93_03 right axe from 59 ms late to none). Where the wrist takes the whole follow (the 07_01 walk) the arm is
# not turned: that follow is as before, bit for bit.
HEFT_FOLLOW_ZETA = 0.5
HEFT_FOLLOW_EASE_S = 0.12
HEFT_FOLLOW_JITTER_HZ = 5.0
HEFT_FOLLOW_JITTER_TOL = 0.0
HEFT_FOLLOW_JITTER_FLOOR_CM = 0.02      # beside it this much: rounding, nothing a render shows
HEFT_FOLLOW_SETTLE = 1e-4         # the warm-up: the slowest pole decayed to this share
HEFT_FOLLOW_EDGE_S = 0.15         # the tip's range read inside the take less this at each end
HEFT_FOLLOW_PART_STEPS = 8       # a held key's share bisected this often (to 1/256 of the share it had)
HEFT_LOOP_STEPS = 0.5             # heft_loops: the seam's mismatch, in its neighbourhood's largest step
HEFT_LOOP_KEYS = 5                # heft_loops: that neighbourhood, keys each side of the seam
HEFT_LOOP_CLOSED = 0.05           # heft_loops: a last key within this share of that step of the first closes the loop


def heft_pole(fc, fs, order=HEFT_ORDER):
    """The smoothing factor a of the first-order section y += a (x - y) whose 2 x order passes (order forward, order
    back) have their half-power frequency at fc: |H1(fc)|^(4 order) = 1/2 with |H1|^2 = a^2 / (1 - 2 b cos w + b^2),
    b = 1 - a, solved exactly for the discrete section. fc must be above 0 and below fs / 2."""
    if not 0.0 < fc < fs / 2.0:
        raise ValueError('heft: %g Hz is not between 0 and the Nyquist of %g Hz' % (fc, fs / 2.0))
    g = 0.5 ** (1.0 / (2.0 * order))           # |H1|^2 at fc
    c = 1.0 - math.cos(2.0 * math.pi * fc / fs)
    # a^2 (1 - g) + 2 g c a - 2 g c = 0
    return (-2.0 * g * c + math.sqrt(4.0 * g * g * c * c + 8.0 * g * (1.0 - g) * c)) / (2.0 * (1.0 - g))


def heft_lowpass(x, fc, fs, order=HEFT_ORDER):
    """x (numbers at fs) through the critically damped zero-phase low-pass (above): odd-reflection padding at both
    ends as lowpass pads (a few of the section's time constants long), then `order` first-order sections forward and
    `order` back, each started from its first sample."""
    n = len(x)
    if n < 3:
        return list(x)
    a = heft_pole(fc, fs, order)
    pad = int(math.ceil(6.0 * order / a))

    def far(s, i):
        return s[i] if i < n else s[-1] + (i - n + 1) * (s[-1] - s[-2])
    rev = x[::-1]
    y = ([2.0 * x[0] - far(x, i) for i in range(pad, 0, -1)] + list(x)
         + [2.0 * x[-1] - far(rev, i) for i in range(1, pad + 1)])
    for _ in range(2):
        for _ in range(order):
            out, v = [], y[0]
            for u in y:
                v += a * (u - v)
                out.append(v)
            y = out
        y = y[::-1]
    return y[pad:pad + n]


def heft_track(track, fc, fs):
    """A [w, x, y, z] track through heft_lowpass (each component of the sign-continuous keys), renormalised."""
    t = acclaim._sign_continuous(track)
    comps = [heft_lowpass([q[i] for q in t], fc, fs) for i in range(4)]
    return [acclaim._normalise([c[k] for c in comps]) for k in range(len(t))]


def _follow_coeffs(fn, fs, zeta):
    """(b0, b1, b2, a1, a2) of the follow's section: w^2 / (s^2 + 2 zeta w s + w^2) by the bilinear transform
    prewarped at fn."""
    w = 2.0 * fs * math.tan(math.pi * fn / fs)
    k = 2.0 * fs
    a0 = k * k + 2.0 * zeta * w * k + w * w
    return (w * w / a0, 2.0 * w * w / a0, w * w / a0, (2.0 * w * w - 2.0 * k * k) / a0,
            (k * k - 2.0 * zeta * w * k + w * w) / a0)


def heft_follow_pad(fn, fs, zeta=HEFT_FOLLOW_ZETA):
    """Keys of warm-up for the follow: until the discrete section's slowest pole has decayed to HEFT_FOLLOW_SETTLE
    of itself (its own magnitude, not the continuous decay time, which misjudges it near Nyquist)."""
    b0, b1, b2, a1, a2 = _follow_coeffs(fn, fs, zeta)
    disc = a1 * a1 - 4.0 * a2
    mag = math.sqrt(a2) if disc < 0.0 else max(abs((-a1 + s * math.sqrt(disc)) / 2.0) for s in (1.0, -1.0))
    return int(math.ceil(math.log(HEFT_FOLLOW_SETTLE) / math.log(mag))) if 0.0 < mag < 1.0 else 1


def heft_follow(x, fn, fs, zeta=HEFT_FOLLOW_ZETA, loop=False):
    """x (numbers at fs) through the follow (above): the causal second-order low-pass w^2 / (s^2 + 2 zeta w s + w^2),
    w = 2 pi fn, by the bilinear transform prewarped at fn, run forward only (the lag is the point). Warmed up over
    heft_follow_pad keys of a past: x itself repeating when loop (x without a closing key: heft_loops), else x's
    first key travelling back at its first step's speed (the take's start carried on backwards: no event of the take
    is mirrored into its past); the filter starts settled on that past's first sample. fn above 0 and below fs / 2,
    zeta above 0."""
    if not 0.0 < fn < fs / 2.0:
        raise ValueError('follow: %g Hz is not between 0 and the Nyquist of %g Hz' % (fn, fs / 2.0))
    if not zeta > 0.0:
        raise ValueError('follow: damping %r is not above 0' % (zeta,))
    n = len(x)
    if n < 3:
        return list(x)
    b0, b1, b2, a1, a2 = _follow_coeffs(fn, fs, zeta)
    pad = heft_follow_pad(fn, fs, zeta)
    if loop:
        past = [x[(i - pad) % n] for i in range(pad)]
    else:
        v = x[1] - x[0]
        past = [x[0] - i * v for i in range(pad, 0, -1)]
    seq = past + list(x)
    z2 = (b2 - a2) * seq[0]
    z1 = (b1 - a1) * seq[0] + z2
    out = []
    for u in seq:
        y = b0 * u + z1
        z1 = b1 * u - a1 * y + z2
        z2 = b2 * u - a2 * y
        out.append(y)
    return out[pad:]


def heft_loops(track):
    """How a take loops for the follow: 'closed' (its last key repeats its first, as an engine loop's closing frame
    does: the keys before it loop), 'open' (the step from its last key onto its first carries the motion on, in
    place and direction, from both sides) or None. Each side within HEFT_LOOP_STEPS x the largest step among the
    HEFT_LOOP_KEYS keys either side of the seam (the seam's own neighbourhood, not the take's fastest swing). A take
    that only comes back to its first place, moving the other way, does not loop. track: vectors per key."""
    n = len(track)
    if n < 2 * HEFT_LOOP_KEYS + 3:
        return None
    near = track[-HEFT_LOOP_KEYS - 1:] + track[:HEFT_LOOP_KEYS + 1]
    step = max(math.dist(a, b) for a, b in zip(near, near[1:]))
    if step <= 0.0:
        return 'open'
    if math.dist(track[-1], track[0]) <= HEFT_LOOP_CLOSED * step:
        return 'closed' if heft_loops(track[:-1]) == 'open' else None
    ahead = [2.0 * a - b for a, b in zip(track[-1], track[-2])]
    behind = [2.0 * a - b for a, b in zip(track[0], track[1])]
    return 'open' if max(math.dist(ahead, track[0]), math.dist(behind, track[-1])) <= HEFT_LOOP_STEPS * step else None


def heft_follow_track(track, fn, fs, zeta=HEFT_FOLLOW_ZETA):
    """A [w, x, y, z] track through heft_follow (each component of the sign-continuous keys), renormalised, and how
    it was run (heft_loops: 'open', 'closed', or None: not a loop). A closed loop's closing key is its first."""
    t = acclaim._sign_continuous(track)
    n = len(t)
    # a loop's components must join at the seam too: a sign-continuous track that ends on the far sign of its first
    # key (it wound a whole turn) is not run as one
    loop = heft_loops(t) if sum(a * b for a, b in zip(t[-1], t[0])) >= 0.0 else None
    body = t[:-1] if loop == 'closed' else t
    comps = [heft_follow([q[i] for q in body], fn, fs, zeta, bool(loop)) for i in range(4)]
    out = [acclaim._normalise([c[k] for c in comps]) for k in range(len(body))]
    return (out + [list(out[0])] if loop == 'closed' else out), loop


def follow_plan(chest_q, prop_q, heft_q, fn, fs, frame='chest', cap=HEFT_MAX_DEG, share=None):
    """The follow of one hefted prop (above): chest_q its arm's chest, prop_q the prop as the arm without the finish
    holds it and heft_q as the heft left it, component [w, x, y, z] per key. Returns (turns, record): turns per key
    the component turn taking heft_q onto its followed orientation (heft_follow_track in `frame` at fn), to be put
    on top of the heft's own turn, the hand's whole turn off its own within cap deg (the share of the follow kept
    eased as heft_weights eases the heft's); share (per key, 0-1, heft_hold's): at most that share of the follow
    there, the rest the heft's result."""
    if frame not in HEFT_FRAMES:
        raise ValueError('follow frame %r: one of %s' % (frame, HEFT_FRAMES))
    n = len(heft_q)
    if frame == 'chest':
        rel = [_qmul(_qconj(c), p) for c, p in zip(chest_q, heft_q)]
    else:
        rel = [list(p) for p in heft_q]
    rel = acclaim._sign_continuous(rel)
    low, loop = heft_follow_track(rel, fn, fs)
    low = [lo if sum(a * b for a, b in zip(lo, q)) >= 0.0 else [-c for c in lo] for lo, q in zip(low, rel)]
    dev = [_angle_q_deg(lo, q) for lo, q in zip(low, rel)]
    own = [_angle_q_deg(h, p) for h, p in zip(heft_q, prop_q)]       # the heft's own turn off the arm's
    need = [1.0 if d <= 1e-9 or cap is None else min(1.0, max(0.0, (cap - o) / d)) for d, o in zip(dev, own)]
    w = _eased_share(need, 1.0 / fs, HEFT_FOLLOW_EASE_S)
    if share is not None:
        w = [min(a, b) for a, b in zip(w, share)]
    turns = []
    for k in range(n):
        q = acclaim._slerp(rel[k], low[k], w[k]) if w[k] < 1.0 else low[k]
        want = _qmul(chest_q[k], q) if frame == 'chest' else q
        turns.append(acclaim.matrix_from_quat(_qmul(want, _qconj(heft_q[k]))))
    got = [_rot_angle(t) for t in turns]
    rec = {'hz': fn, 'zeta': HEFT_FOLLOW_ZETA, 'frame': frame, 'loop': loop, 'cap_deg': cap,
           'wanted_max_deg': round(max(dev), 3) if dev else 0.0, 'max_deg': round(max(got), 3) if got else 0.0,
           'p95_deg': round(_percentile(got, 95.0), 3), 'mean_deg': round(sum(got) / n, 3) if n else 0.0,
           'frames_capped': sum(1 for v in w if v < 1.0 - 1e-9), 'min_share': round(min(w), 4) if w else 1.0,
           'wrist_bound_keys': sum(1 for v in need if v < 1.0 - 1e-9),
           'share_mean': round(sum(w) / n, 4) if n else 1.0, '_share': list(w)}
    return turns, rec


def follow_arm_split(follow, heft, cap, dt, f=1.0, axis=None, over=None):
    """The follow carried by the arm where the wrist cannot (above): follow[i] the follow's component turn on top of
    the heft's heft[i] (3x3 each, per key), taken at scale f. Per key the least share a of what the arm can carry
    (below) that, carried by the whole arm about the shoulder, leaves the wrist's turn off the arm's own (the hand's
    whole turn, heft and follow, less the arm's) within cap deg, eased as the follow's own share
    (_eased_share, HEFT_FOLLOW_EASE_S: the arm's share never below what is needed, no step). Returns (arm, shares):
    arm[i] the arm's component turn about the shoulder, or None where the wrist takes it all.
    axis[i] (unit, component): the haft under the heft's result. The arm then carries only the follow's swing of
    the haft (the least turn taking axis[i] where the follow puts it), never its roll about the haft, which stays at
    the wrist; with no axis, the whole follow turn.
    over (a list, optional): filled per key with how far (deg) the wrist's turn stays past cap at the share the arm
    takes, 0.0 where it is within: where even the whole carry leaves the wrist over (the heft's own turn, or the roll
    the arm never carries, beyond cap), the arm takes all it can and the rest is reported here, not hidden.
    The share is found by bisection, which assumes the wrist's turn falls monotonically as the arm carries more. That
    is not guaranteed: the angle of the hand's turn less a growing part of another rotation need not be monotonic in
    that part when their axes differ, so the share found may not be the least one within cap (it is one at which the
    bisection's last within-cap probe held). The residual reported in `over` is measured at the share used either way."""
    ident = [1.0, 0.0, 0.0, 0.0]
    fq = [_pow_q(acclaim.quat_from_matrix(t), f) for t in follow]
    hq = [acclaim.quat_from_matrix(t) for t in heft]
    whole = [_qmul(q, h) for q, h in zip(fq, hq)]          # the hand's whole turn
    if axis is None:
        carried = fq
    else:
        carried = [_swing_q(u, acclaim.mat_vec(acclaim.matrix_from_quat(q), u)) for q, u in zip(fq, axis)]
    keep = []                    # per key the most of what the arm could carry that the wrist keeps
    for c, t in zip(carried, whole):
        def wrist(x):
            return _angle_q_deg(_qmul(_qconj(_pow_q(c, 1.0 - x)), t), ident)
        if wrist(1.0) <= cap:
            keep.append(1.0)
            continue
        lo, hi = 0.0, 1.0
        for _ in range(30):
            mid = 0.5 * (lo + hi)
            if wrist(mid) <= cap:
                lo = mid
            else:
                hi = mid
        keep.append(lo)
    w = _eased_share(keep, dt, HEFT_FOLLOW_EASE_S)
    shares = [max(0.0, 1.0 - v) for v in w]
    arm = [None if a <= 1e-12 else acclaim.matrix_from_quat(_pow_q(c, a)) for c, a in zip(carried, shares)]
    if over is not None:
        over[:] = [max(0.0, _angle_q_deg(_qmul(_qconj(_pow_q(c, a)), t), ident) - cap)
                   for c, t, a in zip(carried, whole, shares)]
    return arm, shares


def _swing_q(u, v):
    """The least turn [w, x, y, z] taking unit direction u onto unit direction v."""
    c = sum(a * b for a, b in zip(u, v))
    if c < -1.0 + 1e-9:
        return [0.0, 1.0, 0.0, 0.0]         # opposite: no follow turns a haft half round
    return acclaim._normalise([1.0 + c] + list(_cross3(u, v)))


def heft_weights(dev, cap, dt, ease_s=RETIME_EASE_S):
    """Per key, the share of the filtered turn kept (0-1) so that the hand turns no more than `cap` deg off its own
    where the full filter would turn it dev[k]: the needed share min(1, cap / dev) widened (a running minimum over 3
    sigma) and eased (Gaussian, sigma ease_s): never above the needed share anywhere, no step."""
    return _eased_share([1.0 if d <= cap else cap / d for d in dev], dt, ease_s)


def _eased_share(need, dt, ease_s=RETIME_EASE_S):
    """need (per key, 0-1) widened (a running minimum over 3 sigma) and eased (Gaussian, sigma ease_s): never above
    need anywhere, no step; need itself where it is 1 everywhere."""
    if all(v >= 1.0 for v in need):
        return need
    sig = ease_s / dt
    r = int(math.ceil(3 * sig))
    n = len(need)
    wide = [min(need[max(0, i - r):min(n, i + r + 1)]) for i in range(n)]
    return [min(v, w) for v, w in zip(_gauss(wide, sig), need)]


def heft_hold(bad, n, dt, ease_s=HEFT_HOLD_S):
    """Per key the share of the heft kept (0-1) when the keys at indices `bad` must keep the arm's own turn: 0 there,
    widened (a running minimum over 3 sigma) and eased back to 1 (Gaussian, sigma ease_s): 0 on every bad key."""
    return heft_hold_to({i: 0.0 for i in bad}, n, dt, ease_s)


def heft_hold_to(limits, n, dt, ease_s=HEFT_HOLD_S):
    """heft_hold with a share per held key: limits {key index: the most kept there, 0-1}; at most that on the key,
    widened (a running minimum over 3 sigma) and eased back to 1 (Gaussian, sigma ease_s). All 0: heft_hold."""
    need = [1.0] * n
    for i, v in limits.items():
        need[i] = min(need[i], max(0.0, float(v)))
    if not limits:
        return need
    sig = ease_s / dt
    r = int(math.ceil(3 * sig))
    wide = [min(need[max(0, i - r):min(n, i + r + 1)]) for i in range(n)]
    return [min(v, w) for v, w in zip(_gauss(wide, sig), need)]


def _swing_between(u, v):
    """(unit axis or None, deg): the least turn taking direction u onto direction v."""
    u, v = _norm_v(u), _norm_v(v)
    c = max(-1.0, min(1.0, sum(a * b for a, b in zip(u, v))))
    ax = _cross3(u, v)
    s = _norm(ax)
    if s < 1e-12:
        return None, 0.0
    return [x / s for x in ax], math.degrees(math.atan2(s, c))


def heft_aim_plan(chest_q, chest_p, pivot, tip, fc, fs, frame='chest', cap=HEFT_MAX_DEG, share=None):
    """The heft aimed at the HEAD (heft_aim 'tip', above): the prop's far end's path (tip, component cm per key)
    through heft_lowpass in `frame` (each coordinate; in the chest frame, about the chest at chest_q / chest_p), and
    per key the least turn about the hand (pivot, component cm) that points the far end at its low-passed place:
    a swing of the haft, its roll kept. Within cap deg, and share as heft_plan. Returns (turns, record)."""
    if frame not in HEFT_FRAMES:
        raise ValueError('heft frame %r: one of %s' % (frame, HEFT_FRAMES))
    n = len(tip)
    if frame == 'chest':
        cm = [acclaim.matrix_from_quat(q) for q in chest_q]
        pts = [acclaim.mat_vec(acclaim.transpose(cm[k]), [tip[k][i] - chest_p[k][i] for i in range(3)])
               for k in range(n)]
    else:
        pts = [list(t) for t in tip]
    comps = [heft_lowpass([p[i] for p in pts], fc, fs) for i in range(3)]
    low =[[comps[i][k] for i in range(3)] for k in range(n)]
    if frame == 'chest':
        low = [[chest_p[k][i] + v for i, v in enumerate(acclaim.mat_vec(cm[k], low[k]))] for k in range(n)]
    sw = [_swing_between([tip[k][i] - pivot[k][i] for i in range(3)], [low[k][i] - pivot[k][i] for i in range(3)])
          for k in range(n)]
    dev = [d for _, d in sw]
    w = heft_weights(dev, cap, 1.0 / fs)
    if share is not None:
        w = [min(a, b) for a, b in zip(w, share)]
    turns = [_I3M if ax is None else acclaim.matrix_from_quat(_axis_angle_q(ax, math.radians(wk * d)))
             for (ax, d), wk in zip(sw, w)]
    got = [_rot_angle(t) for t in turns]
    rec = {'hz': fc, 'frame': frame, 'aim': 'tip', 'order': HEFT_ORDER, 'cap_deg': cap,
           'wanted_max_deg': round(max(dev), 3) if dev else 0.0, 'max_deg': round(max(got), 3) if got else 0.0,
           'p95_deg': round(_percentile(got, 95.0), 3), 'mean_deg': round(sum(got) / n, 3) if n else 0.0,
           'frames_capped': sum(1 for v in w if v < 1.0 - 1e-9), 'min_share': round(min(w), 4) if w else 1.0,
           '_share': list(w)}
    return turns, rec


def heft_plan(chest_q, prop_q, fc, fs, frame='chest', cap=HEFT_MAX_DEG, share=None):
    """The heft of one prop (above): chest_q, prop_q its arm's chest and the prop's component [w, x, y, z] per key.
    Returns (turns, record): turns per key the component turn (3x3) taking the prop onto its hefted orientation
    (the hand turned by it about itself carries it), within cap deg of its own; share (per key, 0-1, heft_hold's):
    at most that share of the filter's turn there."""
    if frame not in HEFT_FRAMES:
        raise ValueError('heft frame %r: one of %s' % (frame, HEFT_FRAMES))
    n = len(prop_q)
    if frame == 'chest':
        rel = [_qmul(_qconj(c), p) for c, p in zip(chest_q, prop_q)]
    else:
        rel = [list(p) for p in prop_q]
    rel = acclaim._sign_continuous(rel)
    low = heft_track(rel, fc, fs)
    dev = [_angle_q_deg(lo, q) for lo, q in zip(low, rel)]
    w = heft_weights(dev, cap, 1.0 / fs)
    if share is not None:
        w = [min(a, b) for a, b in zip(w, share)]
    turns = []
    for k in range(n):
        q = acclaim._slerp(rel[k], low[k], w[k]) if w[k] < 1.0 else low[k]
        want = _qmul(chest_q[k], q) if frame == 'chest' else q
        turns.append(acclaim.matrix_from_quat(_qmul(want, _qconj(prop_q[k]))))
    got = [_rot_angle(t) for t in turns]
    rec = {'hz': fc, 'frame': frame, 'order': HEFT_ORDER, 'cap_deg': cap,
           'wanted_max_deg': round(max(dev), 3) if dev else 0.0, 'max_deg': round(max(got), 3) if got else 0.0,
           'p95_deg': round(_percentile(got, 95.0), 3), 'mean_deg': round(sum(got) / n, 3) if n else 0.0,
           'frames_capped': sum(1 for v in w if v < 1.0 - 1e-9), 'min_share': round(min(w), 4) if w else 1.0,
           '_share': list(w)}
    return turns, rec


def _pava_up(x):
    """The L2-nearest non-decreasing sequence (pool adjacent violators)."""
    blocks = []
    for v in x:
        blocks.append([v, 1])
        while len(blocks) > 1 and blocks[-2][0] / blocks[-2][1] > blocks[-1][0] / blocks[-1][1]:
            s, c = blocks.pop()
            blocks[-1][0] += s
            blocks[-1][1] += c
    out = []
    for s, c in blocks:
        out += [s / c] * c
    return out


def unimodal_fit(x):
    """The L2-nearest single hump: non-decreasing up to a mode, non-increasing after (each side's sum kept)."""
    best = None
    for m in range(len(x)):
        fit = _pava_up(x[:m + 1]) + [-v for v in _pava_up([-v for v in x[m + 1:]])]
        e = sum((a - b) ** 2 for a, b in zip(fit, x))
        if best is None or e < best[0] - 1e-12:
            best = (e, fit)
    return best[1] if best else []


def unimodal_dip(s):
    """(depth, index): the deepest s falls below the lower of its highest values before and after, as a share of
    that; (0, None) for a single hump."""
    n = len(s)
    if n < 3:
        return 0.0, None
    left, right = [s[0]], [s[-1]]
    for v in s[1:]:
        left.append(max(left[-1], v))
    for v in reversed(s[:-1]):
        right.append(max(right[-1], v))
    right.reverse()
    best = (0.0, None)
    for i in range(1, n - 1):
        low = min(left[i - 1], right[i + 1])
        if low > 1e-9 and s[i] < low and 1.0 - s[i] / low > best[0]:
            best = (1.0 - s[i] / low, i)
    return best


def _gauss(x, sigma):
    """Gaussian smoothing (sigma in samples), the kernel renormalised at the ends."""
    if sigma <= 0:
        return list(x)
    r = int(math.ceil(3 * sigma))
    ker = [math.exp(-0.5 * (j / sigma) ** 2) for j in range(-r, r + 1)]
    out, n = [], len(x)
    for i in range(n):
        acc = wsum = 0.0
        for j, w in zip(range(-r, r + 1), ker):
            if 0 <= i + j < n:
                acc += w * x[i + j]
                wsum += w
        out.append(acc / wsum)
    return out


def _principal_dir(vecs):
    """The unit principal direction of 3-vectors (power iteration on their scatter), or None."""
    m = [[sum(v[i] * v[j] for v in vecs) for j in range(3)] for i in range(3)]
    a = [1.0, 0.3, 0.1]
    for _ in range(200):
        b = [sum(m[i][j] * a[j] for j in range(3)) for i in range(3)]
        nb = _norm(b)
        if nb < 1e-15:
            return None
        a = [c / nb for c in b]
    return a


def _band(x, fs, band=RETIME_BAND_HZ):
    return lowpass(x, band, fs) if band < fs / 2.0 and len(x) > 12 else list(x)


def swing_halves(rel, tip, dt, band=RETIME_BAND_HZ):
    """The half swings of a held prop (above): rel the hand's chest-relative turns [w, x, y, z] per key
    (sign-continuous), tip the prop's far end in the hand's frame. (steps: the tip's travel on the turn per key step,
    cm; [{'from', 'to' (key indices: steps from..to-1), 'travel_cm', 'dip', 'dip_at', 'whole'}])."""
    n = len(rel)
    pts = [acclaim.mat_vec(acclaim.matrix_from_quat(q), tip) for q in rel]
    steps = [[pts[i + 1][j] - pts[i][j] for j in range(3)] for i in range(n - 1)]
    m = [_norm(v) for v in steps]
    axis = _principal_dir(steps)
    if axis is None:
        return m, []
    fs = 1.0 / dt
    p = _band([sum(v[j] * axis[j] for j in range(3)) / dt for v in steps], fs, band)
    sl = _band([x / dt for x in m], fs, band)
    cuts = [0] + [i for i in range(1, len(p)) if (p[i - 1] > 0) != (p[i] > 0)] + [len(p)]
    out = []
    for a, b in zip(cuts, cuts[1:]):
        d, at = unimodal_dip(sl[a:b])
        out.append({'from': a, 'to': b, 'travel_cm': sum(m[a:b]), 'dip': d, 'dip_at': None if at is None else a + at,
                    'whole': a > 0 and b < len(p)})
    return m, out


def _eased_target(x, dt, ease_s=RETIME_EASE_S):
    """(target, (lo, hi) or None): x's single hump, eased on the stretch the fit changes and blended back over 3
    sigma at each end; the stretch's total kept."""
    fit = unimodal_fit(x)
    mean = sum(x) / len(x) if x else 0.0
    changed = [i for i, (f, v) in enumerate(zip(fit, x)) if abs(f - v) > RETIME_CHANGE_TOL * mean]
    if not changed:
        return list(x), None
    sig = ease_s / dt
    r = int(math.ceil(3 * sig))
    lo, hi = max(0, changed[0] - r), min(len(x) - 1, changed[-1] + r)
    g = _gauss(fit, sig)
    w = []
    for i in range(len(x)):
        if i < lo or i > hi:
            w.append(0.0)
        elif changed[0] <= i <= changed[-1]:
            w.append(1.0)
        else:
            t = 1.0 - ((changed[0] - i) if i < changed[0] else (i - changed[-1])) / float(r + 1)
            w.append(t * t * (3 - 2 * t))
    u = [max(0.0, v + wi * (gi - v)) for v, wi, gi in zip(x, w, g)]
    ex = sum(u[lo:hi + 1]) - sum(x[lo:hi + 1])
    den = sum(w[i] * u[i] for i in range(lo, hi + 1))
    if den > 1e-12:
        u = [v - ex * w[i] * v / den if lo <= i <= hi else v for i, v in enumerate(u)]
    return u, (lo, hi)


def _path_at(rel, s):
    i = min(len(rel) - 2, max(0, int(math.floor(s))))
    return acclaim._slerp(rel[i], rel[i + 1], min(1.0, max(0.0, s - i)))


def swing_retime_plan(rel, hpos, tip, dt):
    """The re-time of every half swing that qualifies (above). rel / hpos: the hand's chest-relative turn [w, x, y, z]
    and place per key; tip: the prop's far end in the hand's frame. Returns [half record], each qualifying one with
    'times' {key index: fractional key it now plays} (the plan at scale 1)."""
    m, halves = swing_halves(rel, tip, dt)
    pts = [acclaim.mat_vec(acclaim.matrix_from_quat(q), tip) for q in rel]
    full = [_norm([hpos[i + 1][j] + pts[i + 1][j] - hpos[i][j] - pts[i][j] for j in range(3)])
            for i in range(len(rel) - 1)]
    fs = 1.0 / dt
    full_band = _band([v / dt for v in full], fs)
    out = []
    for h in halves:
        row = {'from': h['from'], 'to': h['to'], 'seconds': round((h['to'] - h['from']) * dt, 4),
               'travel_cm': round(h['travel_cm'], 3), 'dip': round(h['dip'], 4), 'dip_at': h['dip_at'],
               'whole_tip_dip': round(unimodal_dip(full_band[h['from']:h['to']])[0], 4)}
        why = ('cut by the take\'s end' if not h['whole'] else
               'shorter than %g s' % RETIME_MIN_HALF_S if (h['to'] - h['from']) * dt < RETIME_MIN_HALF_S - 1e-9 else
               'travels under %g cm' % RETIME_MIN_TRAVEL_CM if h['travel_cm'] < RETIME_MIN_TRAVEL_CM else
               'dips under %g' % RETIME_DIP if h['dip'] < RETIME_DIP else None)
        if why:
            row.update(qualifies=False, why=why)
            out.append(row)
            continue
        a, b = h['from'], h['to']
        xr, xf = m[a:b], full[a:b]
        uf, span = _eased_target(xf, dt)
        row['qualifies'] = True
        if span is None:
            row['why'] = 'already one hump'
            out.append(row)
            continue
        u = [max(RETIME_FLOOR_SHARE * r, r + (f - x)) for r, f, x in zip(xr, uf, xf)]
        lo, hi = span
        ex = sum(u[lo:hi + 1]) - sum(xr[lo:hi + 1])
        den = sum(abs(u[i] - xr[i]) for i in range(lo, hi + 1))
        if den > 1e-12:
            u = [v - ex * abs(v - xr[i]) / den if lo <= i <= hi else v for i, v in enumerate(u)]
        A, B = [0.0], [0.0]
        for v in xr:
            A.append(A[-1] + v)
        for v in u:
            B.append(B[-1] + v)
        times, i = {}, 0
        for j in range(lo + 1, hi + 1):         # keys strictly inside the stretch move; its ends keep their time
            t = B[j]
            while i < len(xr) - 1 and A[i + 1] < t:
                i += 1
            while i > 0 and A[i] > t:
                i -= 1
            f = 0.0 if xr[i] <= 1e-12 else min(1.0, max(0.0, (t - A[i]) / xr[i]))
            times[a + j] = a + i + f
        row['times'] = times
        row['stretch'] = [a + lo, a + hi + 1]
        out.append(row)
    return out


_NO_ARM = {}                # frames_with's arm: none turned (None: the one applied)


def _turned_frame(fr, hand, hang, turn, about):
    """fr with `hand` and the bones in `hang` (riding it) turned by the 3x3 `turn` (component) about the point
    `about`."""
    out = dict(fr)
    for b in [hand] + hang:
        p, r = fr[b]
        out[b] = ([about[i] + v for i, v in enumerate(acclaim.mat_vec(turn, [p[j] - about[j] for j in range(3)]))],
                  acclaim.mat_mul(turn, _m(r)))
    return out


def heft_steady_sides(rec):
    """The sides a finish record (finish_held_props') hefted and guarded against the steadied chest (its heft
    applied in the component frame): their weapons are measured so by the weapon jerk row too."""
    return {s for s, h in ((rec or {}).get('heft') or {}).items()
            if h.get('applied') and str(h.get('jerk_chest', '')).startswith('steadied')}


def heft_bare(rec):
    """{prop bone: per frame}: the steadied jerk band's allowance for each weapon (the arm without the heft's reading
    where the heft is held back, 0 where it plays in full; JERK_REGRESS_TOL above), for every side heft_steady_sides
    names (weapon_jerk's bare)."""
    out = {}
    for s in heft_steady_sides(rec):
        out.update((rec['heft'][s].get('bare_steady_dps2') or {}))
    return out


def finish_held_props(model, alphas, props, parents, roles, caps, pieces, need, dt, source_accel=None, retime=True,
                      floor_clear=None, heft=None, heft_frame='chest', heft_aim='turn', heft_follow=None,
                      travel_budget=None):
    """The held props' finish (above) on the arm as it ships (model at alphas with model.corr): sets model.finish
    ({hand: {frame: 3x3 turn in the forearm's frame}}, or None: nothing qualified) and returns its record
    {'heft': {side: ...}, 'retime': {side: ...}, 'floor': {side: ...}, 'applied'}. heft ({prop bone: Hz}, carry.json
    heft_hz) None or empty: no heft (heft_frame: HEFT_FRAMES' chest or component); heft_follow ({prop bone: Hz},
    carry.json heft_follow_hz): the follow on a hefted prop's turn (heft_plan's follow; none: none, the record as
    before); retime False: no re-time;
    floor_clear None: no floor clearance. A hand hefted in the component frame is guarded, and then re-timed, against
    its steadied chest (JERK_STEADY_HZ): the re-time works in that frame, so it puts none of the chest's noise back.
    travel_budget ({side: cm}, the arm swing's): the hand's travel a follow carried by the arm may not take past it
    (or further past it than the arm without the finish)."""
    model.finish = None
    keys = model.keys
    heft = {b: float(v) for b, v in (heft or {}).items() if v}
    if heft and heft_frame not in HEFT_FRAMES:
        raise ValueError('heft frame %r: one of %s' % (heft_frame, HEFT_FRAMES))
    if heft and heft_aim not in HEFT_AIMS:
        raise ValueError('heft aim %r: one of %s' % (heft_aim, HEFT_AIMS))
    rec = {'retime_enabled': bool(retime), 'floor_clear_cm': floor_clear, 'retime': {}, 'floor': {},
           'heft_hz': dict(heft) or None, 'heft_frame': heft_frame if heft else None, 'heft': {},
           'bounds': {'band_hz': RETIME_BAND_HZ, 'dip': RETIME_DIP, 'min_half_s': RETIME_MIN_HALF_S,
                      'min_travel_cm': RETIME_MIN_TRAVEL_CM, 'ease_s': RETIME_EASE_S,
                      'max_shift_s': RETIME_MAX_SHIFT_S, 'max_deg': RETIME_MAX_DEG, 'floor_ramp_s': FLOOR_RAMP_S,
                      'floor_max_deg': FLOOR_MAX_DEG, 'heft_order': HEFT_ORDER, 'heft_max_deg': HEFT_MAX_DEG}}
    follow = {b: float(v) for b, v in (heft_follow or {}).items() if v and b in heft}
    if follow:
        rec['heft_follow_hz'] = dict(follow)
        rec['bounds']['follow_zeta'] = HEFT_FOLLOW_ZETA
    if not retime and floor_clear is None and not heft:
        rec['applied'] = False
        return rec
    base = model.frames_at(alphas, None, model.corr)
    idx = {k: i for i, k in enumerate(keys)}
    fin = {}
    mine = {s: [p for p in pieces if p['side'] == s] for s in 'lr'}
    base_rows = {}          # {(side, frame): {key: cm}}: swing_clearance of base (fixed here) for deeper

    arm_of = {}             # {hand: {k: component turn of its whole arm about the shoulder}}: the follow's, applied
    chain_of = {}           # {hand: (shoulder bone, the bones that turn with the arm)}
    for s_ in 'lr':
        h_, ua_ = roles.get('hand_' + s_), roles.get('upperarm_' + s_)
        if h_ in model.arm and ua_ in model.arm:
            def under(b, top=ua_):
                while b is not None and b != top:
                    b = parents.get(b)
                return b == top
            moved = [b for b in model.arm if under(b)]
            chain_of[h_] = (ua_, moved + sorted(b for b, h in model.hang.items() if h in moved))

    def frames_with(turns, hand, hang, sub, arm=None):
        """{k: frame} on keys `sub`: base with the hand turned by turns[k] (component) about the hand; where the arm
        carries part of the follow (arm, default the one applied: arm_of), the whole arm first turned by arm[k] about
        the shoulder, and the hand then by turns[k] arm[k]^-1 about where it went (turns[k] stays the hand's whole
        component turn: the weapon's attitude is the same, its grip moved with the arm)."""
        arm = arm_of.get(hand) if arm is None else arm
        out = {}
        for k in sub:
            a = arm.get(k) if arm else None
            if a is None:
                out[k] = _turned_frame(base[k], hand, hang, turns[k], base[k][hand][0]) if k in turns else base[k]
                continue
            ua, moved = chain_of[hand]
            fr = _turned_frame(base[k], moved[0], moved[1:], a, base[k][ua][0])
            t = acclaim.mat_mul(turns.get(k, _I3M), acclaim.transpose(a))
            out[k] = _turned_frame(fr, hand, hang, t, fr[hand][0])
        return out

    steady = set()          # the sides hefted in the component frame: their jerk band reads the steadied chest
    _bare = {}

    def bare_steady(bone, s):
        """The steadied jerk reading of `bone` on the arm without the finish (base), every key."""
        if bone not in _bare:
            _bare[bone] = piece_accel(base, keys, bone, parents[roles['clavicle_' + s]], dt, JERK_STEADY_HZ)
        return _bare[bone]

    allowed = {}            # {side: {bone: per key}}: the steadied band's allowance where the heft is held back

    def allowance(s, share, f=1.0):
        """{bone: per key} the steadied reading the arm without the heft has, on the share of it the hefted arm still
        plays there (1 - f x the heft's share, the most over the three keys an acceleration reads): where the heft is
        held back the weapon IS that arm and may read as it does; where the heft plays in full, nothing is allowed
        and the band holds absolutely (a twitch the heft or a later stage adds is caught whatever the arm without it
        read there)."""
        n = len(keys)
        left = [1.0 - f * v for v in share]
        u = [max(left[max(0, i - 1):min(n, i + 2)]) for i in range(n)]
        return {p['bone']: [b * x for b, x in zip(bare_steady(p['bone'], s), u)] for p in props if p['side'] == s}

    def jerk_new(turns, hand, hang, s, sub, st=None, allow=None, arm=None):
        """The weapon jerk row's regressions on `sub`: frames over its band that were not, or, where any frame was
        already over, a worse worst share (none without a reference). st: against the steadied chest (default: if
        side s is hefted in the component frame), as the run's row will read the arm. arm: frames_with's (each guard
        below takes it too: the arm's turn under trial, default the one applied)."""
        st = (s in steady) if st is None else st
        ref = source_accel
        if not ref or s not in ref:
            return []
        hz = JERK_STEADY_HZ if st else None
        chest = parents[roles['clavicle_' + s]]
        want = None
        if st:                  # the chest is steadied over the whole take, as the row reads it, then cut to sub
            want, sub = {int(k) for k in sub}, keys
        ah = [ref[s][idx[k]] for k in sub]
        new = []
        fr = frames_with(turns, hand, hang, sub, arm)
        for p in props:
            if p['side'] != s:
                continue
            if st:
                # the steadied reading is the row's own once the heft applies, its band absolute except where the
                # heft is held back (allowance, above: there the weapon is the arm without it, and may read so)
                al = (allow if allow is not None else allowed.get(s) or {}).get(p['bone'])
                o1, _ = jerk_over(piece_accel(fr, sub, p['bone'], chest, dt, hz), ah, sub, al)
                new += [f for f in o1 if f in want]
                continue
            o1, w1 = jerk_over(piece_accel(fr, sub, p['bone'], chest, dt, hz), ah, sub)
            o0, w0 = jerk_over(piece_accel(base, sub, p['bone'], chest, dt, hz), ah, sub)
            new += sorted(set(o1) - set(o0))
            if o0 and w1['of_band'] > w0['of_band'] + 1e-9:
                new.append(w1['frame'])
        return new

    def deeper(turns, hand, hang, s, sub, arm=None):
        """[(key, depth before, after)] of side s's gated clearances on `sub` past their allowance now, deeper than
        before (arm_score's clearance and the run's allowance check must read as they did): its weapons' and, the arm
        moved by the follow, its forearm's and hand's (arm_parts)."""
        fr = frames_with(turns, hand, hang, sub, arm)
        # base's own clearance, frame by frame (swing_clearance reads each frame alone), measured once per side
        todo = [k for k in sub if (s, k) not in base_rows]
        if todo:
            for k in todo:
                base_rows[s, k] = {}
            for key, c in swing_clearance({k: base[k] for k in todo}, parents, roles, caps, mine[s]).items():
                base_rows[s, key[3]][key] = c
        c0 = {}
        for k in sub:
            c0.update(base_rows[s, k])
        c1 = swing_clearance(fr, parents, roles, caps, mine[s])
        out = []
        for key, c in c1.items():
            if key in need:
                d0, d1 = need[key] - c0[key], need[key] - c
                if d1 > max(d0, 0.0) + 1e-6:
                    out.append((key, round(d0, 4), round(d1, 4)))
        return out

    def whip_up(turns, hand, hang, s, arm=None):
        """The props of side s whose whip run (whip_measure, as whip_after_push reads it) grows."""
        chest = parents[roles['clavicle_' + s]]
        fr = frames_with(turns, hand, hang, keys, arm)
        return [p['bone'] for p in props if p['side'] == s and
                whip_measure(fr, keys, p, chest, dt)['run'] > whip_measure(base, keys, p, chest, dt)['run']]

    def lift_up(turns, hand, hang, s, arm=None):
        """How far (deg) side s's lift (_lift_up, the lift bound's measure) rises with the turns, or 0."""
        m = (getattr(model, 'lift', None) or {}).get(s)
        if not m:
            return 0.0
        up = _lift_up(frames_with(turns, hand, hang, keys, arm), m)[0] - _lift_up(base, m)[0]
        return round(up, 4) if up > 1e-6 else 0.0

    def lift_frames(turns, hand, hang, s, arm=None):
        """The key indices where a lifted point of side s rises past the arm's lift without the turns (_lift_up's:
        the largest rise of any point above its own carry elevation): where the turns would raise the lift the bound
        reads (lift_up), and only there."""
        m = (getattr(model, 'lift', None) or {}).get(s)
        if not m:
            return set()
        top = _lift_up(base, m)[0]
        fr = frames_with(turns, hand, hang, keys, arm)
        out = set()
        for name, pt in sorted(m['points'].items()):
            for i, e in enumerate(lift_elevations(fr, m['chest'], m['shoulder'], pt, m['axis'])):
                if e - m['carry_deg'][name] > top + 1e-6:
                    out.add(i)
        return out

    def tip_kept(turns, hand, hang, prop, far, chest, edge=0, arm=None):
        """(the share of the prop's far end's chest-relative principal range kept with the turns, the most it moves
        off its own place on any key, cm). edge: the range read on both without that many keys at each end (the
        follow's: HEFT_FOLLOW_EDGE_S)."""
        def tips(frames):
            out = []
            for k in keys:
                cp, cr = frames[k][chest]
                bp, br = frames[k][prop['bone']]
                v = acclaim.mat_vec(_m(br), far)
                out.append(acclaim.mat_vec(acclaim.transpose(_m(cr)), [bp[i] + v[i] - cp[i] for i in range(3)]))
            return out
        t0 = tips(base)
        t1 = tips(frames_with(turns, hand, hang, keys, arm))
        inner = slice(edge, len(keys) - edge) if edge and len(keys) > 4 * edge else slice(0, len(keys))
        r0 = principal_range(t0[inner])
        return (principal_range(t1[inner]) / r0 if r0 > 1e-9 else 1.0), max(math.dist(a, b) for a, b in zip(t0, t1))

    turns_of = {}           # {hand: its turns as applied}, each side's once its finish is done

    def pair_gap(fa, p, fb, q):
        """The clearance (cm, negative: into each other) of piece p on frame fa and piece q on frame fb: their
        stations' spheres (prop_samples, prop_radii: the intake's radius at each station), the closest pair."""
        sa = list(zip(prop_samples(*fa[p['bone']], p), prop_radii(p)))
        sb = list(zip(prop_samples(*fb[q['bone']], q), prop_radii(q)))
        return min(math.dist(x, y) - rx - ry for x, rx in sa for y, ry in sb)

    def pair_deeper(turns, hand, hang, s, sub, arm=None, ref=None, ref_arm=_NO_ARM):
        """The key indices of `sub` where a piece of side s (its weapons, its forearm and hand: mine[s]), with the
        turns (and arm), comes into a piece of the other side (as that side's finish left it, or as baked before it
        ran) deeper than the two arms without the finish had that pair, or into it at all where they cleared it
        (pair_gap), pair by pair. ref (side s's turns a later layer rides on, the heft's: no pair guard before the
        follow, so what it ships stands): nor deeper than with those. The body's capsules on the other arm (deeper)
        are read as baked; this reads the other arm where its finish moved it."""
        o = 'r' if s == 'l' else 'l'
        oh = roles.get('hand_' + o)
        theirs = mine.get(o) or []
        # read where a grip moved with its arm (this side's arm under trial or applied, or the other's applied):
        # a follow the wrist takes alone moves no grip, and stays as it was
        mine_arm = arm_of.get(hand) if arm is None else arm
        their_arm = arm_of.get(oh) or {}
        sub = [k for k in sub if (mine_arm and k in mine_arm) or k in their_arm]
        if not mine[s] or not theirs or not sub:
            return set()
        other = (frames_with(turns_of[oh], oh, sorted(b for b, h in model.hang.items() if h == oh), sub)
                 if oh in turns_of else {k: base[k] for k in sub})
        fr = frames_with(turns, hand, hang, sub, arm)
        fref = frames_with(ref, hand, hang, sub, ref_arm) if ref is not None else None
        out = set()
        for k in sub:
            for p in mine[s]:
                for q in theirs:
                    if p.get('piece') and q.get('piece'):
                        continue            # an arm against the other arm: the push-out's, not a held prop's
                    c1 = pair_gap(fr[k], p, other[k], q)
                    if c1 >= 0.0:
                        continue
                    allow = min(pair_gap(base[k], p, base[k], q), 0.0)
                    if fref is not None:
                        allow = min(allow, pair_gap(fref[k], p, other[k], q))
                    if c1 < allow - 1e-6:
                        out.add(idx[k])
                        break
                if idx[k] in out:
                    break
        return out

    def travel_over(turns, hand, hang, s, arm=None):
        """How far (cm) the hand's travel (swing_travel) with the turns and arm goes past the arm swing's budget,
        or past the arm without the finish where that was already over it; 0 within, or with no budget."""
        if not arm or not travel_budget or s not in travel_budget:
            return 0.0
        t1 = swing_travel(frames_with(turns, hand, hang, keys, arm), parents, roles, [hand])[hand]
        t0 = swing_travel(base, parents, roles, [hand])[hand]
        over = t1 - max(travel_budget[s] + SWING_EPS_CM, t0)
        return round(over, 4) if over > 1e-6 else 0.0

    def follow_stage(fw, s, hand, hang, prop, far, chest, cq, pq, turns, st, kidx, frame):
        """The follow (above) in `frame` on side s's applied heft (turns, left as they are): planned on the heft's
        result, held back locally toward the heft's result where it would cross a guard (the jerk band read with the
        heft's allowance; a clearance or the lift to the most of it that passes there), then scaled; its record, the
        hand's turns with it under '_turns' when it applies. Not cut to the heft's own share key by key: the follow
        low-passes the heft's RESULT, its fades included, so where the heft eases back to the arm the follow eases
        with it, smoothly (cutting it to that share re-made the heft's 0.04 s fades on top: the walk's right axe, its
        tip above 5 Hz 0.45 -> 0.51 cm)."""
        hq = [acclaim.quat_from_matrix(acclaim.mat_mul(turns.get(k, _I3M), _m(base[k][prop['bone']][1])))
              for k in keys]
        edge_j = int(round(0.1 / dt))
        carry = hand in chain_of            # the arm can carry what the wrist cannot (follow_arm_split)
        hturn = [turns.get(k, _I3M) for k in keys]
        haft = [_norm_v(acclaim.mat_vec(acclaim.mat_mul(turns.get(k, _I3M), _m(base[k][prop['bone']][1])), far))
                for k in keys]              # the haft under the heft's result: the arm carries its swing only

        def tip_jitter(trial, arm=None):
            """rms (cm) of the far end's motion in space above HEFT_FOLLOW_JITTER_HZ with the hand turned by trial
            (each coordinate less its zero-phase Butterworth low-pass, lowpass: flat below), the take's first and
            last 0.1 s left out (a filter's ends)"""
            fr = frames_with(trial, hand, hang, keys, arm)
            pts = []
            for k in keys:
                bp, br = fr[k][prop['bone']]
                pts.append([bp[i] + v for i, v in enumerate(acclaim.mat_vec(_m(br), far))])
            low = [lowpass([p[i] for p in pts], HEFT_FOLLOW_JITTER_HZ, 1.0 / dt) for i in range(3)]
            hp = [math.dist(p, [low[i][j] for i in range(3)]) for j, p in enumerate(pts)][edge_j:len(pts) - edge_j]
            return math.sqrt(sum(v * v for v in hp) / len(hp)) if hp else 0.0
        jit0 = tip_jitter(turns)

        # two tiers: first the follow the wrist takes within its bound (HEFT_MAX_DEG's envelope), held back where it
        # crosses a guard; then, with an arm to carry it, the follow beyond that envelope, carried by the arm
        # (follow_arm_split), held back on its own where IT crosses one: never below what the wrist's tier kept
        tier = {'arm': False, 'floor': None, 'ceil': None}

        def fplan(hold=None):
            if not tier['arm']:
                return follow_plan(cq, pq, hq, fw, 1.0 / dt, frame, cap=HEFT_MAX_DEG, share=hold)
            h = hold or [1.0] * len(keys)
            sh = [max(a, min(c, b)) for a, c, b in zip(tier['floor'], tier['ceil'], h)]
            return follow_plan(cq, pq, hq, fw, 1.0 / dt, frame, cap=None, share=sh)

        def composed(ft, f=1.0):
            """(the hand's whole turns, the arm's turns) of the follow ft at scale f on the heft."""
            cand = {k: acclaim.mat_mul(ft[i] if f == 1.0 else
                                       acclaim.matrix_from_quat(_pow_q(acclaim.quat_from_matrix(ft[i]), f)),
                                       turns.get(k, _I3M)) for i, k in enumerate(keys)}
            if not tier['arm']:
                return cand, {}
            arm, _ = follow_arm_split(ft, hturn, HEFT_MAX_DEG, dt, f, haft)
            return cand, {k: a for k, a in zip(keys, arm) if a is not None}
        frec = {'hz': fw, 'zeta': HEFT_FOLLOW_ZETA, 'applied': False, 'tried': [], 'arm_carries': carry}
        al = allowed.get(s) if st else None
        try:
            fplan()
        except ValueError as exc:
            frec['why'] = str(exc)
            return frec

        def clear_at(trial, idx):
            """The key indices of idx where the follow at per-key hold trial crosses a clearance (the body's, or
            the other side's where a grip moved) or the lift."""
            ft, _ = fplan(trial)
            cand, arm = composed(ft)
            sub = [keys[i] for i in idx]
            out = {kidx[int(key[-1])] for key, _, _ in deeper(cand, hand, hang, s, sub, arm)}
            out |= pair_deeper(cand, hand, hang, s, sub, arm, turns)
            return out | (lift_frames(cand, hand, hang, s, arm) & set(idx))

        def safe_share(idx, top):
            """Per key index of idx the most of the hold (of top there, bisected HEFT_FOLLOW_PART_STEPS times, all
            keys at once: a key's hand turn is its own share's alone; the arm's share is eased over its neighbours,
            which the whole take's check after catches) that crosses neither a clearance nor the lift."""
            lo, hi = {i: 0.0 for i in idx}, {i: top[i] for i in idx}
            for _ in range(HEFT_FOLLOW_PART_STEPS):
                trial = list(top)
                for i in idx:
                    trial[i] = 0.5 * (lo[i] + hi[i])
                bad_now = clear_at(trial, idx)
                for i in idx:
                    (hi if i in bad_now else lo)[i] = trial[i]
            return lo

        def run_holds(top_of):
            """The hold loop of the tier fplan plans: (follow turns, plan record, shares, hold, held record)."""
            fp, plan = fplan()
            cur, hold = plan.pop('_share'), None
            lim, rounds = {}, 0
            by = {'jerk band': set(), 'clearance': set(), 'other side': set(), 'lift': set()}
            while rounds < HEFT_HOLD_ROUNDS:
                cand, arm = composed(fp)
                hj = {kidx[int(f)] for f in jerk_new(cand, hand, hang, s, keys, st, al, arm)}
                hc = {kidx[int(key[-1])] for key, _, _ in deeper(cand, hand, hang, s, keys, arm)}
                hw = pair_deeper(cand, hand, hang, s, keys, arm, turns)
                hl = lift_frames(cand, hand, hang, s, arm)
                by['jerk band'] |= hj
                by['clearance'] |= hc
                by['other side'] |= hw
                by['lift'] |= hl
                hit = {i for i in hj | hc | hw | hl if lim.get(i, 1.0) > 0.0}
                if not hit:
                    break
                for i in hj & hit:              # the jerk band reads three keys at once: held back in full
                    lim[i] = 0.0
                part = sorted(hit - hj)         # a clearance and the lift read each key alone: the most that passes
                if part:
                    for i, v in safe_share(part, top_of(cur, hold)).items():
                        lim[i] = min(lim.get(i, 1.0), v)
                rounds += 1
                hold = heft_hold_to(lim, len(keys), dt, HEFT_FOLLOW_EASE_S)
                fp, plan = fplan(hold)
                cur = plan.pop('_share')
            held = None
            if lim:
                held = {'keys': len(lim), 'frames_reduced': sum(1 for v in hold if v < 1.0 - 1e-9),
                        'rounds': rounds, 'first_keys': sorted(int(keys[i]) for i in lim)[:12],
                        'by_guard': {g: len(v) for g, v in by.items()},
                        'kept_mean': round(sum(lim.values()) / len(lim), 4),
                        'kept_none': sum(1 for v in lim.values() if v <= 0.0),
                        'share_mean': round(sum(hold) / len(hold), 4)}
            return fp, plan, cur, hold, held

        fp, frec['plan'], cur, hold, held = run_holds(lambda cur_, hold_: cur_)
        if held:
            frec['held'] = held
        # the ladders tried, in order: the arm's tier whole, else the wrist's tier as before, scaled
        ladders = [(False, fp, frec['plan'], HEFT_SCALES)]
        if carry:
            tier.update(arm=True, floor=list(cur), ceil=hold or [1.0] * len(keys))
            fpa, plana, cura, _, helda = run_holds(lambda cur_, hold_: hold_ or [1.0] * len(keys))
            if helda:
                frec['held_arm'] = helda
            if max(b - a for a, b in zip(cur, cura)) > 1e-9:     # it adds follow past the wrist's tier somewhere
                ladders.insert(0, (True, fpa, plana, (1.0,)))
            tier['arm'] = False
        edge = int(round(HEFT_FOLLOW_EDGE_S / dt))
        frec['tip_jitter_heft_cm'] = round(jit0, 4)

        def ladder(frec_, fp_, scales_, armed_, edge_, jit0_, al_):
            return follow_ladder(frec_, fp_, scales_, armed_, edge_, jit0_, al_, s, hand, hang, prop, far, chest, st,
                                 turns, composed, tip_jitter)
        for armed, fp, plan_, scales in ladders:
            tier['arm'] = armed
            frec['plan'] = plan_
            if ladder(frec, fp, scales, armed, edge, jit0, al):
                break
        return frec

    def follow_ladder(frec, fp, scales, armed, edge, jit0, al, s, hand, hang, prop, far, chest, st, turns,
                      composed, tip_jitter):
        """The follow's scale ladder (follow_stage's) on the follow fp of one tier (armed: the arm's): the first
        scale that crosses no guard is applied (frec updated, True); none: False, every scale tried recorded."""
        for f in scales:
            cand, arm = composed(fp, f)
            fdeg = max(_rot_angle(t) for t in fp) * f
            if fdeg < 1e-6:
                frec['why'] = 'held back on every key'
                return False
            jn = jerk_new(cand, hand, hang, s, keys, st, al, arm)
            dp = deeper(cand, hand, hang, s, keys, arm)
            pw = pair_deeper(cand, hand, hang, s, keys, arm, turns)
            tv = travel_over(cand, hand, hang, s, arm)
            wu = whip_up(cand, hand, hang, s, arm)
            lu = lift_up(cand, hand, hang, s, arm)
            kept, moved = tip_kept(cand, hand, hang, prop, far, chest, edge, arm)
            # the wrist's turn: the hand's whole turn less what the arm carries (frames_with), per key
            wrist = {k: _rot_angle(c if k not in arm else acclaim.mat_mul(c, acclaim.transpose(arm[k])))
                     for k, c in cand.items()}
            deg = max(wrist.values())
            adeg = [_rot_angle(a) for a in arm.values()]
            jit = tip_jitter(cand, arm)
            shaky = jit > jit0 * (1.0 + HEFT_FOLLOW_JITTER_TOL) + HEFT_FOLLOW_JITTER_FLOOR_CM
            frec['tried'].append({'tier': 'arm' if armed else 'wrist', 'scale': f, 'follow_max_deg': round(fdeg, 3),
                                  'hand_max_deg': round(deg, 3),
                                  'arm_max_deg': round(max(adeg, default=0.0), 3), 'arm_keys': len(adeg),
                                  'jerk_new_frames': [int(x) for x in jn], 'deeper': len(dp),
                                  'other_side': len(pw), 'travel_over_cm': tv, 'whip_up': wu,
                                  'lift_up_deg': lu, 'tip_range_kept': round(kept, 4),
                                  'tip_moved_max_cm': round(moved, 3), 'tip_jitter_cm': round(jit, 4)})
            # each key the wrist stays past its bound on (with the arm's carry where there is one: the residual the
            # whole carry could not take), not only the largest: the trial below is refused on any of them
            frec['tried'][-1]['wrist_over_keys'] = {str(k): round(v - HEFT_MAX_DEG, 3) for k, v in wrist.items()
                                                    if v > HEFT_MAX_DEG + 1e-6}
            if jn or dp or pw or tv or wu or lu or kept < HEFT_RANGE_KEEP or deg > HEFT_MAX_DEG + 1e-6 or shaky:
                frec['why'] = ('the jerk band' if jn else 'a clearance' if dp else 'the other side' if pw
                               else 'the hand\'s travel' if tv else 'the whip run' if wu
                               else 'the lift' if lu else 'the tip\'s range' if kept < HEFT_RANGE_KEEP
                               else 'the wrist bound' if deg > HEFT_MAX_DEG + 1e-6
                               else 'the tip\'s jitter') + ' at scale %g' % f
                continue
            frec.update(applied=True, scale=f, why=None, hand_max_deg=round(deg, 3), tip_range_kept=round(kept, 4),
                        tip_moved_max_cm=round(moved, 3), tip_jitter_cm=round(jit, 4),
                        tier='arm' if armed else 'wrist', arm_max_deg=round(max(adeg, default=0.0), 3),
                        arm_keys=len(adeg), arm_mean_deg=round(sum(adeg) / len(keys), 4),
                        delivered_mean_deg=round(sum(_rot_angle(t) for t in fp) * f / len(fp), 4), _turns=cand,
                        _arm=arm)
            return True
        return False

    def follow_side(fw, s, hand, hang, prop, far, chest, cq, pq, turns, st, kidx):
        """The follow of side s run in each HEFT_FRAMES frame from the same applied heft, the heft's frame first:
        the one that delivers the most follow (its applied turn's mean, deg) is kept (turns updated), a tie the
        heft's frame's; its record, with every frame's outcome."""
        order = [heft_frame] + [f for f in HEFT_FRAMES if f != heft_frame]
        runs = {f: follow_stage(fw, s, hand, hang, prop, far, chest, cq, pq, turns, st, kidx, f) for f in order}
        best = max(order, key=lambda f: runs[f]['delivered_mean_deg'] if runs[f]['applied'] else -1.0)
        cand = {f: r.pop('_turns', None) for f, r in runs.items()}
        arms = {f: r.pop('_arm', None) for f, r in runs.items()}
        if cand[best] is not None:
            turns.update(cand[best])
            if arms[best]:
                arm_of[hand] = arms[best]
        out = dict(runs[best], frame=best)
        out['frames'] = {f: {'applied': r['applied'], 'scale': r.get('scale'), 'why': r.get('why'),
                             'delivered_mean_deg': r.get('delivered_mean_deg', 0.0)} for f, r in runs.items()}
        return out

    for s in sorted({p['side'] for p in props}):
        hand = roles.get('hand_' + s)
        held = [p for p in props if p['side'] == s and parents.get(p['bone']) == hand]
        if not held or hand not in model.arm:
            continue
        fore = parents[hand]
        chest = parents[roles['clavicle_' + s]]
        hang = sorted(b for b, h in model.hang.items() if h == hand)
        prop = max(held, key=lambda p: max(_norm(p['b']), _norm(p['a'])))
        far = prop['b'] if _norm(prop['b']) >= _norm(prop['a']) else prop['a']
        k0 = keys[0]
        hr0 = acclaim.transpose(_m(base[k0][hand][1]))
        wp, wr = base[k0][prop['bone']]
        tip = acclaim.mat_vec(hr0, [wp[i] + v - base[k0][hand][0][i]
                                    for i, v in enumerate(acclaim.mat_vec(_m(wr), far))])
        ct = {k: acclaim.transpose(_m(base[k][chest][1])) for k in keys}
        turns = {}               # {k: component turn of the hand about itself}
        hz = heft.get(prop['bone'])
        if hz:
            hrec = {'prop': prop['bone'], 'hz': hz, 'applied': False, 'tried': []}
            # one hand turns for all it holds: its farthest-reaching prop's heft sets it, any other's is not used
            others = sorted(p['bone'] for p in held if p is not prop and p['bone'] in heft)
            if others:
                hrec['not_used'] = others
            # measured as the row will read it once applied: a component-frame heft against the steadied chest
            st = heft_frame == 'component'
            hrec['jerk_chest'] = 'steadied %g Hz' % JERK_STEADY_HZ if st else 'raw'
            cq = [acclaim.quat_from_matrix(_m(base[k][chest][1])) for k in keys]
            pq = [acclaim.quat_from_matrix(_m(base[k][prop['bone']][1])) for k in keys]
            kidx = {int(k): i for i, k in enumerate(keys)}
            hrec['aim'] = heft_aim
            if heft_aim == 'tip':
                cp_ = [list(base[k][chest][0]) for k in keys]
                piv = [list(base[k][hand][0]) for k in keys]
                tips = [[base[k][prop['bone']][0][i] + v for i, v in
                         enumerate(acclaim.mat_vec(_m(base[k][prop['bone']][1]), far))] for k in keys]

                def plan_of(share=None):
                    return heft_aim_plan(cq, cp_, piv, tips, hz, 1.0 / dt, heft_frame, share=share)
            else:
                def plan_of(share=None):
                    return heft_plan(cq, pq, hz, 1.0 / dt, heft_frame, share=share)
            try:
                plan, hrec['plan'] = plan_of()
            except ValueError as exc:
                plan, hrec['why'] = None, str(exc)
            share = (hrec.get('plan') or {}).pop('_share', None)
            # held back where it would deepen a clearance or cross the jerk band, on those keys only (HEFT_HOLD_*)
            bad, rounds = set(), 0
            while plan and rounds < HEFT_HOLD_ROUNDS:
                cand = {k: plan[i] for i, k in enumerate(keys)}
                hit = {kidx[int(f)] for f in jerk_new(cand, hand, hang, s, keys, st,
                                                      allowance(s, share) if st else None)}
                hit |= {kidx[int(key[-1])] for key, _, _ in deeper(cand, hand, hang, s, keys)}
                hit |= lift_frames(cand, hand, hang, s)
                if arm_of:              # the other side's follow moved its arm: not into it (pair_deeper)
                    hit |= pair_deeper(cand, hand, hang, s, keys)
                if not hit - bad:
                    break
                bad |= hit
                rounds += 1
                plan, hrec['plan'] = plan_of(heft_hold(sorted(bad), len(keys), dt))
                share = hrec['plan'].pop('_share', None)
            if bad:
                hs = heft_hold(sorted(bad), len(keys), dt)
                hrec['held'] = {'keys': len(bad), 'frames_reduced': sum(1 for v in hs if v < 1.0 - 1e-9),
                                'rounds': rounds, 'first_keys': sorted(int(keys[i]) for i in bad)[:12]}
            for f in (HEFT_SCALES if plan else ()):
                cand = {k: (plan[i] if f == 1.0 else
                            acclaim.matrix_from_quat(_pow_q(acclaim.quat_from_matrix(plan[i]), f)))
                        for i, k in enumerate(keys)}
                al = allowance(s, share, f) if st else None
                jn = jerk_new(cand, hand, hang, s, keys, st, al)
                dp = deeper(cand, hand, hang, s, keys)
                wu = whip_up(cand, hand, hang, s)
                lu = lift_up(cand, hand, hang, s)
                kept, moved = tip_kept(cand, hand, hang, prop, far, chest)
                deg = max(_rot_angle(c) for c in cand.values())
                if deg < 1e-6:          # held back on every key: nothing to apply, and no reading to change
                    hrec['why'] = 'held back on every key'
                    break
                pw = pair_deeper(cand, hand, hang, s, keys) if arm_of else set()
                hrec['tried'].append({'scale': f, 'max_deg': round(deg, 3), 'jerk_new_frames': [int(x) for x in jn],
                                      'deeper': len(dp), 'whip_up': wu, 'lift_up_deg': lu,
                                      'tip_range_kept': round(kept, 4), 'tip_moved_max_cm': round(moved, 3)})
                if pw:
                    hrec['tried'][-1]['other_side'] = len(pw)
                if jn or dp or wu or lu or kept < HEFT_RANGE_KEEP or pw:
                    hrec['why'] = ('the jerk band' if jn else 'a clearance' if dp else 'the whip run' if wu
                                   else 'the lift' if lu else 'the tip\'s range' if kept < HEFT_RANGE_KEEP
                                   else 'the other side') + ' at scale %g' % f
                    continue
                turns.update(cand)
                hrec.update(applied=True, scale=f, max_deg=round(deg, 3), why=None, tip_range_kept=round(kept, 4),
                            tip_moved_max_cm=round(moved, 3))
                if st:
                    steady.add(s)
                    allowed[s] = al
                    # the allowance the re-time's and floor's guards, the arm stage's jerk score and the run's row
                    # read (heft_bare): nonzero only where the heft is held back
                    hrec['bare_steady_dps2'] = {b: [round(v, 3) for v in vals] for b, vals in al.items()}
                break
            fw = follow.get(prop['bone'])
            if fw:
                hrec['follow'] = (follow_side(fw, s, hand, hang, prop, far, chest, cq, pq, turns, st, kidx)
                                  if hrec.get('applied') else
                                  {'hz': fw, 'applied': False, 'why': 'the heft it rides on was not applied'})
            rec['heft'][s] = hrec
        # the frame the re-time works in: the chest, or for a hand hefted in the component frame the steadied chest
        # (re-timing against the raw one would play its noise back onto the weapon at the shifted times)
        cm = {k: _m(base[k][chest][1]) for k in keys}
        if s in steady:
            cm = {k: acclaim.matrix_from_quat(q) for k, q in zip(keys, smooth_track(
                [acclaim.quat_from_matrix(cm[k]) for k in keys], JERK_STEADY_HZ, 1.0 / dt))}
            ct = {k: acclaim.transpose(cm[k]) for k in keys}
        rel = acclaim._sign_continuous([acclaim.quat_from_matrix(acclaim.mat_mul(
            ct[k], acclaim.mat_mul(turns.get(k, _I3M), _m(base[k][hand][1])))) for k in keys])
        # the hand where it is: moved with the arm where the arm carries part of the follow (frames_with)
        hpl = frames_with({}, hand, hang, keys) if arm_of.get(hand) else base
        hpos = [acclaim.mat_vec(ct[k], [hpl[k][hand][0][i] - base[k][chest][0][i] for i in range(3)]) for k in keys]

        def whole_tip_dip(trial):
            """The tip's whole chest-relative speed (band) per key step with the hand turned by trial."""
            q2 = acclaim._sign_continuous([acclaim.quat_from_matrix(acclaim.mat_mul(acclaim.mat_mul(
                ct[k], trial.get(k, _I3M)), _m(base[k][hand][1]))) for k in keys])
            pts = [acclaim.mat_vec(acclaim.matrix_from_quat(q), tip) for q in q2]
            return _band([_norm([hpos[i + 1][j] + pts[i + 1][j] - hpos[i][j] - pts[i][j] for j in range(3)]) / dt
                          for i in range(len(keys) - 1)], 1.0 / dt)

        def moved_arm_over(trial, sub):
            """Where the follow moved an arm (either side's), the keys of `sub` a later stage's trial turns would
            take past the wrist's bound on this arm (or further past what it is now) or into the other side
            (pair_deeper); nothing where no arm was moved (those stages as before)."""
            if not arm_of:
                return []
            arm = arm_of.get(hand) or {}
            out = set()
            for k in sub:
                if k in arm and k in trial:
                    a_t = acclaim.transpose(arm[k])
                    new = _rot_angle(acclaim.mat_mul(trial[k], a_t))
                    if new > max(HEFT_MAX_DEG, _rot_angle(acclaim.mat_mul(turns.get(k, _I3M), a_t))) + 1e-6:
                        out.add(k)
            out |= {keys[i] for i in pair_deeper(trial, hand, hang, s, list(sub), None, turns, None)}
            return sorted(out, key=int)

        def turn_to(i, q):
            """The component turn taking the hand at key index i onto chest-relative turn q."""
            k = keys[i]
            want = acclaim.mat_mul(cm[k], acclaim.matrix_from_quat(q))
            return acclaim.mat_mul(want, acclaim.transpose(_m(base[k][hand][1])))
        if retime:
            halves = swing_retime_plan(rel, hpos, tip, dt)
            for h in halves:
                times = h.pop('times', None)
                if not times:
                    h['applied'] = False
                    continue
                lo, hi = h['stretch']
                sub = keys[max(0, lo - 3):min(len(keys), hi + 4)]
                h['applied'], h['tried'] = False, []
                for f in RETIME_SCALES:
                    cand = {keys[i]: turn_to(i, _path_at(rel, i + f * (t - i))) for i, t in times.items()}
                    shift = max(abs(t - i) for i, t in times.items()) * f * dt
                    # the re-time's own turn, on top of the heft's (cand replaces it: both are from the arm's hand)
                    deg = max(_rot_angle(acclaim.mat_mul(c, acclaim.transpose(turns.get(k, _I3M))))
                              for k, c in cand.items())
                    trial = dict(turns, **cand)
                    # the tip as it would play, evaluated forward (the target's arithmetic is only a guide): the
                    # half swing's whole-tip dip must fall
                    after = whole_tip_dip(trial)[h['from']:h['to']]
                    dip_after = unimodal_dip(after)[0]
                    jn = jerk_new(trial, hand, hang, s, sub)
                    dp = deeper(trial, hand, hang, s, [k for k in sub if k in cand])
                    wu = whip_up(trial, hand, hang, s)
                    mo = moved_arm_over(trial, list(cand))
                    h['tried'].append({'scale': f, 'shift_s': round(shift, 4), 'max_deg': round(deg, 3),
                                       'whole_tip_dip_after': round(dip_after, 4),
                                       'jerk_new_frames': [int(x) for x in jn], 'deeper': len(dp), 'whip_up': wu})
                    if mo:
                        h['tried'][-1]['moved_arm_over'] = len(mo)
                    if shift > RETIME_MAX_SHIFT_S + 1e-12 or deg > RETIME_MAX_DEG:
                        h['why'] = 'past the bounds at scale %g' % f
                        continue
                    if dip_after >= h['whole_tip_dip'] - 1e-6:
                        h['why'] = 'no better at scale %g' % f
                        continue
                    if jn or dp or wu or mo:
                        h['why'] = ('the jerk band' if jn else 'a clearance' if dp else 'the whip run' if wu
                                    else 'the moved arm\'s wrist or the other side') + ' at scale %g' % f
                        continue
                    turns.update(cand)
                    h.update(applied=True, scale=f, shift_s=round(shift, 4), max_deg=round(deg, 3), why=None,
                             whole_tip_dip_after=round(dip_after, 4))
                    break
            rec['retime'][s] = {'prop': prop['bone'], 'halves': halves,
                                'applied': any(h.get('applied') for h in halves)}
        if floor_clear is not None:
            fr0 = frames_with(turns, hand, hang, keys)

            def floor_at(fr):
                c = [v for key, v in swing_clearance({0: fr}, parents, roles, [], held).items() if key[2] == 'floor']
                return min(c)
            low = {k: floor_at(fr0[k]) for k in keys}
            short = [k for k in keys if low[k] < floor_clear - 1e-9]
            frec = {'clear_cm': floor_clear, 'min_before_cm': round(min(low.values()), 4),
                    'frames_short': len(short), 'applied': False}
            if short:
                axis, need_deg = {}, {}
                for k in keys:
                    hp_, hr_ = fr0[k][hand]
                    t = [v + hp_[i] for i, v in enumerate(acclaim.mat_vec(_m(hr_), tip))]
                    ax = _cross3([t[i] - hp_[i] for i in range(3)], [0.0, 0.0, 1.0])
                    # the prop's lever square to up: an upright prop has none (the push-out's PUSH_LEVER_CM)
                    axis[k] = None if _norm(ax) < PUSH_LEVER_CM else [c / _norm(ax) for c in ax]

                def lifted(k, deg):
                    rot = acclaim.matrix_from_quat(_axis_angle_q(axis[k], math.radians(deg)))
                    return _turned_frame(fr0[k], hand, hang, rot, fr0[k][hand][0])
                for k in short:
                    if axis[k] is None or floor_at(lifted(k, FLOOR_MAX_DEG)) < floor_clear:
                        need_deg = None
                        frec['why'] = 'frame %s cannot clear within %g deg' % (k, FLOOR_MAX_DEG)
                        break
                    lo_, hi_ = 0.0, FLOOR_MAX_DEG
                    for _ in range(30):
                        mid = 0.5 * (lo_ + hi_)
                        if floor_at(lifted(k, mid)) >= floor_clear:
                            hi_ = mid
                        else:
                            lo_ = mid
                    need_deg[k] = hi_
                if need_deg:
                    ramp = FLOOR_RAMP_S / dt
                    env = []
                    for i, k in enumerate(keys):
                        v = 0.0
                        for kk, d in need_deg.items():
                            x = abs(i - idx[kk]) / ramp
                            if x < 1.0:
                                v = max(v, d * math.cos(0.5 * math.pi * x) ** 2)
                        env.append(v)
                    env = _gauss(env, RETIME_EASE_S / dt)
                    scale = max(need_deg[k] / env[idx[k]] for k in need_deg)
                    env = [v * max(1.0, scale) for v in env]
                    # the envelope is checked forward, as played: where a short frame is still short (an axis that
                    # moved, another station now lowest), the whole envelope is scaled up by what it lacks there
                    for _round in range(4):
                        cand = {}
                        for i, k in enumerate(keys):
                            if env[i] > 1e-9 and axis[k] is not None:
                                rot = acclaim.matrix_from_quat(_axis_angle_q(axis[k], math.radians(env[i])))
                                cand[k] = acclaim.mat_mul(rot, turns.get(k, _I3M))
                        trial = dict(turns, **cand)
                        sub = [k for k in keys if k in cand]
                        frl = frames_with(trial, hand, hang, sub)
                        got = {k: floor_at(frl[k]) for k in sub}
                        lack = [k for k in need_deg if got.get(k, low[k]) < floor_clear - 1e-6]
                        if not lack:
                            break
                        env = [v * 1.05 for v in env]
                    wide = keys[max(0, idx[sub[0]] - 3):min(len(keys), idx[sub[-1]] + 4)]
                    jn = jerk_new(trial, hand, hang, s, wide)
                    dp = deeper(trial, hand, hang, s, sub)
                    wu = whip_up(trial, hand, hang, s)
                    mo = moved_arm_over(trial, sub)
                    after = min(list(got.values()) + [low[k] for k in keys if k not in cand])
                    frec.update(frames_lifted=len(sub), max_deg=round(max(env), 3), min_after_cm=round(after, 4),
                                jerk_new_frames=[int(x) for x in jn], deeper=len(dp), whip_up=wu)
                    if mo:
                        frec['moved_arm_over'] = len(mo)
                    if max(env) > FLOOR_MAX_DEG:
                        frec['why'] = 'past %g deg' % FLOOR_MAX_DEG
                    elif lack:
                        frec['why'] = 'frames %s still short after easing' % [int(k) for k in lack[:5]]
                    elif jn or dp or wu or mo:
                        frec['why'] = ('the jerk band' if jn else 'a clearance' if dp else 'the whip run' if wu
                                       else 'the moved arm\'s wrist or the other side')
                    else:
                        turns.update(cand)
                        frec['applied'] = True
            # unmet is never silent: the record says so, and the run's log prints it
            frec['met'] = frec['applied'] or not short
            rec['floor'][s] = frec
        turns_of[hand] = dict(turns)
        arm = arm_of.get(hand) or {}
        if turns:
            fin[hand] = {}
            for k, t in turns.items():
                f_ = _m(base[k][fore][1])
                if k in arm:            # the forearm turned with the arm: the wrist takes the rest, A^-1 T
                    t = acclaim.mat_mul(acclaim.transpose(arm[k]), t)
                fin[hand][k] = acclaim.mat_mul(acclaim.mat_mul(acclaim.transpose(f_), t), f_)
        if arm:
            # the arm's share of the follow: the upper arm turned about the shoulder in its parent's frame, P^-1 A P,
            # the forearm and the hand riding it (the elbow's bend as it was)
            ua = chain_of[hand][0]
            fin[ua] = {}
            for k, a in arm.items():
                p_ = _m(base[k][parents[ua]][1])
                fin[ua][k] = acclaim.mat_mul(acclaim.mat_mul(acclaim.transpose(p_), a), p_)
    model.finish = fin or None
    rec['applied'] = bool(fin)
    rec['frames'] = {h: len(by) for h, by in fin.items()}
    hands_ = {roles.get('hand_' + x) for x in 'lr'}
    rec['hand_turn_max_deg'] = {h: round(max(_rot_angle(d) for d in by.values()), 4) for h, by in fin.items()
                                if h in hands_}
    arms_ = {h: by for h, by in fin.items() if h not in hands_}       # the arm's share of a follow (upper arm)
    if arms_:
        rec['arm_turn_max_deg'] = {b: round(max(_rot_angle(d) for d in by.values()), 4) for b, by in arms_.items()}
    return rec


# --- the held prop's whip (round 4, the Charleston: "the weapons are being flung around as though completely
# weightless. it needs to have some mass and inertia") ------------------------------------------------------------
# What a heavy prop cannot do is whip back and forth fast many times in a row: past its own pendulum rate every
# reversal costs its holder a torque spike. Raw load or acceleration does not tell our Charleston from the heroes'
# authored clips (their dances and attacks swing harder; a torque-limit design built on it was discarded); the run of
# fast reversals does. The measure (prop_whip, every armed bake; whip_measure):
#   w_n, the prop's pendulum rate: sqrt(g d / I) of a uniform solid of its held_props capsule (prop_inertia: its
#     stations' radii and flat sections) swinging about its bone's origin (the grip); d the distance from the grip to
#     its centre of mass, I its moment about the axes through the grip perpendicular to that line (the two averaged).
#   the SWING: the prop's angular velocity relative to its arm's chest (the parent of the clavicle: the arm makes it,
#     the body's own turn is not the arm's to damp), both world tracks low-passed at WHIP_BAND_HZ first, without the
#     component along the prop's own axis (a roll moves no mass across the swing).
#   a PEAK of the swing speed: a local maximum at least WHIP_PEAK_HEIGHT x its 99th percentile (and WHIP_PEAK_MIN_DPS)
#     high and WHIP_PEAK_PROMINENCE x the 99th percentile prominent, no nearer than WHIP_PEAK_GAP_S to a higher one
#     (scipy.signal.find_peaks' height, distance and prominence: the calibration's own peak picking).
#   a FAST REVERSAL: two consecutive peaks less than WHIP_GAP_S apart, both faster than WHIP_FAST x w_n, the second
#     turning back on the first (the cosine between their swing directions below WHIP_COS). The RUN: the most fast
#     reversals in an unbroken row; the WINDOW: the most of them (each at its second peak) inside any WHIP_WINDOW_S.
# A take is measured as it is, not as a loop: nothing here knows that a take loops, and the low-passes reflect it at
# both ends.
# PROP_WHIP_LIMIT: the pooled maximum RUN over the heroes' authored clips (round 4, 39 clips resampled to 120 Hz,
#   this measure: Aurora's sword 3 in Ability_RMB_Fwd, 2 in Ability_R, Cast and Emote_Ice_Sculpture; Grux's axes 2,
#   Emote_Skywalk's right; every locomotion clip 0); our round-4 Charleston bakes run 7 (Aurora), 5 and 6 (Grux left,
#   right), the 07_01 walk 0. Comparing the two peaks' directions in world axes instead (the first calibration) let a
#   body turning between them break a reversal (Aurora's RMB dash: 1, Grux's Skywalk: 1, pooled 2). The margin is
#   threshold-sensitive, so the row reports it and gates nothing. To recalibrate: run
#   whip_measure over each hero's authored clips (sampled at the bake's rate, its held props, the chest its clavicle
#   hangs from) and take the largest run over all of them.
GRAVITY_CM_S2 = 980.665
PROP_WHIP_LIMIT = 3
WHIP_FAST = 1.5
WHIP_GAP_S = 0.6
WHIP_COS = -0.5
WHIP_WINDOW_S = 2.0
# the arm band the calibration measured in: the walk's source arm cutoff (8.1-8.4 Hz) rounded down, one cutoff for
# every take (the authored clips have no source cutoff of their own)
WHIP_BAND_HZ = 8.0
WHIP_PEAK_MIN_DPS = 30.0
WHIP_PEAK_HEIGHT = 0.2
WHIP_PEAK_PROMINENCE = 0.15
WHIP_PEAK_GAP_S = 0.06
# The damp_whip stage (the arm swing's, after the alpha and before the push-out; the run's default since round 5,
# "damped version is better", --no-damp-whip its proven-OFF): an armed arm whose run is over WHIP_DAMP_RUN (the
# stage's limit) has its fast content split at the prop's pendulum frequency f_n = w_n / 2 pi
# (zero-phase, the source fix's Butterworth, lowpass) and scaled, only inside the time spans of its offending runs:
#   the arm: each of its clavicle-to-hand local rotations at its alpha (one chain: one beta for every bone), as a
#     rotation vector off its mean over the take, keeps its band below f_n and beta x the rest;
#   the wrist: then the prop's orientation in its chest's frame keeps its band below f_n and g x the rest, the hand
#     turning about the wrist to carry it (the prop rides the hand, as it does).
# beta and g are searched on the ladder WHIP_BETAS x WHIP_GS in order of the total cut (1 - beta) + (1 - g), the
# least first (ties: the more even split, then the larger beta): the first pair whose damped arm runs within the
# limit on every prop it holds is kept. Floors: beta >= WHIP_BETA_FLOOR (the lowest arm amount judged without a
# stiffness complaint, round 4: 0.68, the lift floor's, at a 0.1 step) and the hand's local rotation within
# WHIP_WRIST_P95_DEG of the stage's input at the 95th percentile over the damped frames (a pair past it is not taken);
# when no pair inside the floors meets the limit, the pair with the shortest run (ties: the most damping, the floor)
# is kept and the arm recorded whip_unmet with its residual run; it is never frozen.
# A span starts at the second peak of its run's first reversal (that reversal is the input's own: the anticipation
# into the action) and ends at the run's last peak, carried on over a later run that starts within WHIP_GAP_S of
# it (whip_spans: the damping would join the two); the damping fades in from the span's start and out after its end
# over WHIP_FADE_S, a raised cosine (no step in the arm's position or speed: the fade starts and ends flat). 0.15 s
# fits between two of the run's peaks (the runs' reversals come 0.2-0.4 s apart), so the second reversal's far peak
# is damped in full, and is long enough that the fade's own rate adds little speed (a 0.3 cut of a 30 deg swing over
# it: 60 deg/s against the 350 deg/s and more of a fast peak). Every frame outside the fades and spans, a free arm and
# an arm within the limit are the stage's input bit for bit.
# WHIP_DAMP_RUN (round 5, "damped version is better. could use a little more damping even", both heroes): the run the
# stage damps down to. Measured on the authored set (the calibration's 39 clips, 59 prop tracks, this measure): 34
# tracks run 0, 20 run 1, 4 run 2, one runs 3 (Aurora's RMB dash, an ability). PROP_WHIP_LIMIT (3, the pooled
# maximum) stays the report row's limit. Lowering the stage to 2 changes nothing on two of our three Charleston arms
# (Aurora's damped sword and Grux's right axe already run 2) and Grux's left cannot reach it inside the floors; 1, the
# run of nearly every authored prop that reverses fast at all, damps all three: on the round-6 Charleston Aurora's
# wrist share g 0.9 -> 0.8 (her arm's beta stays at its 0.6 floor, hand travel kept 0.64 in the spans as before),
# Grux's right beta 0.7 -> 0.6 and g 0.6 -> 0.5 (kept 0.72 -> 0.63), his left beta 1.0 -> 0.7, g 0.8 -> 0.7 (kept 1.0
# -> 0.72; whip_unmet at run 3: the floors stop it, it is not frozen).
WHIP_DAMP_RUN = 1
WHIP_BETAS = (1.0, 0.9, 0.8, 0.7, 0.6)
WHIP_GS = (1.0, 0.9, 0.8, 0.7, 0.6, 0.5, 0.4, 0.3, 0.2, 0.1, 0.0)
WHIP_BETA_FLOOR = 0.6
WHIP_WRIST_P95_DEG = 20.0
WHIP_FADE_S = 0.15


def prop_inertia(prop):
    """(r_c, S): the prop's centre of mass from its bone's origin (cm) and its second-moment tensor about that origin
    (cm^2, 3x3), both per unit mass and in the bone's frame, of uniform density over its stations (prop_radii, flat
    where it has sections): each station a slice of the axis around it (half a slice at either end). The inertia
    about the origin is trace(S) I - S."""
    radii = prop_radii(prop)
    n = len(radii)
    secs = _section_frames(prop)
    a, b = prop['a'], prop['b']
    ax = [b[i] - a[i] for i in range(3)]
    length = math.sqrt(sum(c * c for c in ax))
    if n < 2 or length < 1e-9:
        raise ValueError('prop %s: no axis to spread a mass along' % prop.get('bone'))
    u = [c / length for c in ax]
    h = length / (n - 1)
    mass, first = 0.0, [0.0, 0.0, 0.0]
    second = [[0.0] * 3 for _ in range(3)]
    for j in range(n):
        # the slice's centroid as a point mass, then its disc (width radius across, thickness radius through, w the
        # thickness axis) and its length along u
        t0, t1 = max(0.0, (j - 0.5) * h), min(length, (j + 0.5) * h)
        cell = t1 - t0
        c = [a[i] + u[i] * 0.5 * (t0 + t1) for i in range(3)]
        rw, rt, w = (radii[j], radii[j], None) if secs is None else secs[j]
        if w is None:
            rt = rw
        m = math.pi * rw * rt * cell
        mass += m
        for i in range(3):
            first[i] += m * c[i]
            for k in range(3):
                across = (1.0 if i == k else 0.0) - u[i] * u[k] - (0.0 if w is None else w[i] * w[k])
                disc = rw * rw / 4.0 * across + (0.0 if w is None else rt * rt / 4.0 * w[i] * w[k])
                second[i][k] += m * (c[i] * c[k] + disc + cell * cell / 12.0 * u[i] * u[k])
    if not mass > 0.0 or not math.isfinite(mass):
        raise ValueError('prop %s: its stations hold no volume' % prop.get('bone'))
    return [v / mass for v in first], [[v / mass for v in row] for row in second]


def pendulum_rate(prop):
    """The prop's pendulum rate w_n (rad/s, above): ValueError for a prop without an axis or a centre of mass off its
    grip (nothing to swing)."""
    r_c, S = prop_inertia(prop)
    d = math.sqrt(sum(c * c for c in r_c))
    if d < 1e-6:
        raise ValueError('prop %s: its centre of mass is at its grip' % prop.get('bone'))
    u = [c / d for c in r_c]
    a = _cross3(u, [0.0, 0.0, 1.0])
    if math.sqrt(sum(c * c for c in a)) < 1e-6:
        a = _cross3(u, [1.0, 0.0, 0.0])
    a = _norm_v(a)
    b = _cross3(u, a)
    tr = S[0][0] + S[1][1] + S[2][2]
    quad = lambda v: sum(v[i] * S[i][k] * v[k] for i in range(3) for k in range(3))    # noqa: E731
    inertia = 0.5 * ((tr - quad(a)) + (tr - quad(b)))
    return math.sqrt(GRAVITY_CM_S2 * d / inertia)


def _norm_v(v):
    n = math.sqrt(sum(c * c for c in v))
    return [c / n for c in v]


def _percentile(values, q):
    """numpy's percentile (linear between the order statistics)."""
    s = sorted(values)
    if not s:
        return 0.0
    x = q / 100.0 * (len(s) - 1)
    i = int(math.floor(x))
    j = min(len(s) - 1, i + 1)
    return s[i] + (s[j] - s[i]) * (x - i)


def find_peaks(x, height, distance, prominence):
    """scipy.signal.find_peaks(x, height=, distance=, prominence=) in pure Python: the indices of x's local maxima (a
    flat top: its middle sample, the left one of two) at least `height` high, then no nearer than `distance`
    samples to a higher kept one (the highest kept first), then at least `prominence` above the higher of the two
    lowest points between it and the nearest higher sample on either side (or the series' end)."""
    n = len(x)
    peaks, i = [], 1
    while i < n - 1:
        if x[i - 1] < x[i]:
            ahead = i + 1
            while ahead < n - 1 and x[ahead] == x[i]:
                ahead += 1
            if x[ahead] < x[i]:
                peaks.append((i + ahead - 1) // 2)
                i = ahead
        i += 1
    peaks = [p for p in peaks if x[p] >= height]
    gap = int(math.ceil(distance))
    if gap > 1 and peaks:
        keep = [True] * len(peaks)
        # the highest first; of equal ones the later (scipy walks its ascending argsort from the end)
        for j in sorted(range(len(peaks)), key=lambda t: (x[peaks[t]], t), reverse=True):
            if not keep[j]:
                continue
            k = j - 1
            while k >= 0 and peaks[j] - peaks[k] < gap:
                keep[k] = False
                k -= 1
            k = j + 1
            while k < len(peaks) and peaks[k] - peaks[j] < gap:
                keep[k] = False
                k += 1
        peaks = [p for p, kept in zip(peaks, keep) if kept]
    out = []
    for p in peaks:
        lows = []
        for step in (-1, 1):
            i, low = p, x[p]
            while 0 <= i < n and x[i] <= x[p]:
                low = min(low, x[i])
                i += step
            lows.append(low)
        if x[p] - max(lows) >= prominence:
            out.append(p)
    return out


def _omega(track, fs):
    """World angular velocity (rad/s) per frame of a [w, x, y, z] world track: q[k+1] q[k-1]^-1 over two frames,
    one-sided at the ends."""
    n, out = len(track), []
    for k in range(n):
        lo, hi = max(0, k - 1), min(n - 1, k + 1)
        if hi == lo:
            out.append([0.0, 0.0, 0.0])
            continue
        f = math.radians(1.0) * fs / (hi - lo)
        out.append([c * f for c in _rotvec_deg(_qmul(track[hi], _qconj(track[lo])))])
    return out


def whip_track(frames, keys, prop, chest, fs):
    """The prop's SWING (above) per frame of keys: [x, y, z] rad/s in the chest's frame (so a reversal is a reversal
    relative to the chest however the body turns between two peaks). frames: {frame: {bone: (pos, rot)}}."""
    tp = [acclaim.quat_from_matrix(_m(frames[k][prop['bone']][1])) for k in keys]
    tc = [acclaim.quat_from_matrix(_m(frames[k][chest][1])) for k in keys]
    if WHIP_BAND_HZ < fs / 2.0 and len(keys) >= 3:
        tp, tc = smooth_track(tp, WHIP_BAND_HZ, fs), smooth_track(tc, WHIP_BAND_HZ, fs)
    wp, wc = _omega(tp, fs), _omega(tc, fs)
    ax = [prop['b'][i] - prop['a'][i] for i in range(3)]
    out = []
    for q, p, c, qc in zip(tp, wp, wc, tc):
        u = _norm_v(acclaim.quat_rotate(q, ax))
        w = [p[i] - c[i] for i in range(3)]
        along = sum(w[i] * u[i] for i in range(3))
        out.append(list(acclaim.quat_rotate(_qconj(qc), [w[i] - along * u[i] for i in range(3)])))
    return out


def whip_runs(w, fs, wn):
    """(peaks, runs): the swing speed's peaks (indices into w) and its runs of fast reversals, each [(i, j)] of
    consecutive peak indices (above)."""
    s = [math.sqrt(sum(c * c for c in v)) for v in w]
    p99 = _percentile(s, 99.0)
    pk = find_peaks(s, max(WHIP_PEAK_HEIGHT * p99, math.radians(WHIP_PEAK_MIN_DPS)), max(1, int(WHIP_PEAK_GAP_S * fs)),
                    WHIP_PEAK_PROMINENCE * p99)
    runs, cur = [], []
    for i, j in zip(pk, pk[1:]):
        fast = s[i] >= WHIP_FAST * wn and s[j] >= WHIP_FAST * wn and (j - i) / fs < WHIP_GAP_S
        if fast and sum(a * b for a, b in zip(w[i], w[j])) / (s[i] * s[j]) < WHIP_COS:
            cur.append((i, j))
            continue
        if cur:
            runs.append(cur)
        cur = []
    if cur:
        runs.append(cur)
    return pk, runs


def whip_measure(frames, keys, prop, chest, dt, wn=None):
    """The prop's whip on frames of keys: {'run', 'window', 'peaks', 'runs': [{'reversals', 'from_frame', 'to_frame',
    'peaks' (frames)}], 'pendulum_rate_rad_s', '_runs' (index pairs)}."""
    fs = 1.0 / dt
    wn = pendulum_rate(prop) if wn is None else wn
    pk, runs = whip_runs(whip_track(frames, keys, prop, chest, fs), fs, wn)
    at = sorted(j for r in runs for _, j in r)          # frame indices: no rounding at the window's open end
    span = WHIP_WINDOW_S * fs
    window = max((sum(1 for u in at if t <= u and u - t < span - 1e-9) for t in at), default=0)
    return {'run': max((len(r) for r in runs), default=0), 'window': window, 'peaks': len(pk),
            'pendulum_rate_rad_s': wn, 'pendulum_hz': wn / (2.0 * math.pi),
            'runs': [{'reversals': len(r), 'from_frame': int(keys[r[0][0]]), 'to_frame': int(keys[r[-1][1]]),
                      'peaks': [int(keys[r[0][0]])] + [int(keys[j]) for _, j in r]} for r in runs],
            '_runs': runs}


def _whip_public(m):
    return {k: v for k, v in m.items() if not k.startswith('_')}


def prop_whip(target, props, roles, parents, dt, limit=PROP_WHIP_LIMIT):
    """The held prop whip row (above), REPORT-ONLY: per prop (swing_props), its run and window of fast reversals on
    `target` ({frame: {bone: (pos, rot)}} component space, dt apart) against `limit`. It gates nothing: no 'passed'.
    {'limit', 'report_only', 'props': {bone: {..., 'within_limit'}}, 'within_limit'}."""
    keys = sorted(target, key=int)
    rows = {}
    for p in props:
        try:
            wn = pendulum_rate(p)
        except ValueError as exc:
            rows[p['bone']] = {'side': p['side'], 'skipped': str(exc)}
            continue
        m = _whip_public(whip_measure(target, keys, p, parents[roles['clavicle_' + p['side']]], dt, wn))
        rows[p['bone']] = dict(m, side=p['side'], within_limit=m['run'] <= limit)
    return {'limit': limit, 'report_only': True, 'fast_over_wn': WHIP_FAST, 'gap_s': WHIP_GAP_S,
            'window_s': WHIP_WINDOW_S, 'band_hz': WHIP_BAND_HZ, 'props': rows,
            'within_limit': all(r.get('within_limit', True) for r in rows.values())}


def _raised(x, fade):
    """0 at x <= 0, 1 at x >= fade, a raised cosine between."""
    if x <= 0:
        return 0.0
    if x >= fade:
        return 1.0
    return 0.5 - 0.5 * math.cos(math.pi * x / fade)


def whip_spans(measures, limit, fs, n=None):
    """[(start, end)] frame indices the damping covers (above): each run over the limit from its first reversal's
    second peak to its last peak, carried on over any later run (of any length) starting within WHIP_GAP_S of its
    end: the two would join into one run as the damping lowers the speeds and its fade-out releases the swing
    between them (Grux's right axe, Charleston 93_03: a 2-reversal run 35 frames after a 6-reversal one joined it).
    n (the take's frame count): a span ending within WHIP_GAP_S of the take's last frame is carried on to it (round
    8, the Charleston: "a bit too jittery towards the end"). Aurora's span ended at frame 377 of 441 (0.53 s short of
    the end), and its fade-out handed the last 0.4 s back to the undamped input, whose sword tip runs 4.2 cm above
    6 Hz there (3.1 once faded, against 1.0-1.8 inside the span, and the swing 321 deg/s against the input's 246
    while the fade released it); what remains is shorter than one reversal gap, as a run that close would join."""
    runs = sorted((r[0][0], r[0][1], r[-1][1], len(r)) for m in measures for r in m['_runs'])
    gap = WHIP_GAP_S * fs
    spans = set()
    for _, a, b, count in runs:
        if count <= limit:
            continue
        grown = True
        while grown:
            grown = False
            for c0, _, c1, _ in runs:
                if b < c1 and c0 - b < gap:
                    b, grown = c1, True
        if n is not None and (n - 1) - b < gap:
            b = n - 1
        spans.add((a, b))
    merged = []
    for a, b in sorted(spans):              # overlapping spans are one
        if merged and a <= merged[-1][1]:
            merged[-1] = (merged[-1][0], max(b, merged[-1][1]))
        else:
            merged.append((a, b))
    return merged


def _band_split(track, fc, fs):
    """(mean, rotation vectors off it (deg), their low-pass at fc) of a [w, x, y, z] track: the split the damping
    scales (rotation vectors off the take's mean stay small, so scaling them is near linear)."""
    t = _continuous(track)
    m = acclaim._normalise([sum(q[i] for q in t) for i in range(4)])
    d = []
    for q in t:                 # unwrapped: past a half turn off the mean, the vector the long way, nearer its last
        v = _rotvec_deg(_qmul(_qconj(m), q))
        a = _norm(v)
        if d and a > 1e-9:
            alt = [c * (1.0 - 360.0 / a) for c in v]
            if math.dist(alt, d[-1]) < math.dist(v, d[-1]):
                v = alt
        d.append(v)
    lo = [lowpass([v[i] for v in d], fc, fs) for i in range(3)]
    return m, d, [[lo[i][k] for i in range(3)] for k in range(len(d))]


def _band_at(split, k, gain):
    m, d, lo = split
    return _qmul(m, _rotvec_q([lo[k][i] + gain * (d[k][i] - lo[k][i]) for i in range(3)]))


def _angle_q_deg(a, b):
    return _norm(_rotvec_deg(_qmul(a, _qconj(b))))


def damp_whip(model, alphas, props, dt, limit=WHIP_DAMP_RUN):
    """The damp_whip stage (above) on an ArmSwing model at the arms' alphas: sets model.whip ({side: {frame: (alpha,
    {arm bone: local 3x3})}}, the damped frames only) and returns the record, per armed arm: run before and after,
    the spans and frames damped, beta and g, whip_unmet and its residual run, the hand travel kept (its
    chest-relative path over the damped stretch), the wrist's deviation and the prop tip's displacement from the
    input (over the damped frames) and the ladder tried."""
    fs = 1.0 / dt
    keys = model.keys
    n = len(keys)
    fade = max(1, int(round(WHIP_FADE_S * fs)))
    al = arm_alphas(alphas)
    model.whip, final = {}, {}
    rec = {'enabled': True, 'limit': limit, 'betas': list(WHIP_BETAS), 'gs': list(WHIP_GS),
           'cost': '(1 - beta) + (1 - g), the least first; ties: |beta - g|, then the larger beta',
           'beta_floor': WHIP_BETA_FLOOR, 'wrist_p95_deg': WHIP_WRIST_P95_DEG, 'fade_s': WHIP_FADE_S,
           'fade_frames': fade, 'arms': {}}
    base = model.frames_at(al)
    for s in sorted({p['side'] for p in props}):
        chain = next((c for c in model.chains if model.side[c[0]] == s), None)
        row = rec['arms'][s] = {'damped': False}
        held = []
        for p in props:
            if p['side'] != s:
                continue
            try:
                held.append((p, pendulum_rate(p)))
            except ValueError as exc:
                row.setdefault('skipped', {})[p['bone']] = str(exc)
        if chain is None or not held:
            row['reason'] = 'no arm chain' if chain is None else 'no prop with a swing'
            continue
        chest, hand = model.parents[chain[0]], chain[-1]
        before = {p['bone']: whip_measure(base, keys, p, chest, dt, wn) for p, wn in held}
        row['before'] = {b: {'run': m['run'], 'window': m['window']} for b, m in before.items()}
        row['run_before'] = max(m['run'] for m in before.values())
        if row['run_before'] <= limit:
            row.update(run_after=row['run_before'], reason='within the limit: untouched')
            continue
        # the arm's spans: every run over the limit, from its first reversal's second peak to its last peak
        spans = whip_spans(before.values(), limit, fs, n)
        env = [max(min(_raised(i - a, fade), _raised(b + fade - i, fade)) for a, b in spans) for i in range(n)]
        idx = [i for i in range(n) if env[i] > 0.0]
        stretches = []
        for i in idx:
            if stretches and i == stretches[-1][1] + 1:
                stretches[-1][1] = i
            else:
                stretches.append([i, i])
        worst, wn = max(held, key=lambda pw: (before[pw[0]['bone']]['run'], pw[0]['bone']))
        fn = wn / (2.0 * math.pi)
        a_k = [alpha_at(al[s], k) for k in keys]
        loc_in = {b: [acclaim.quat_from_matrix(acclaim.mat_mul(acclaim.transpose(_m(base[k][model.parents[b]][1])),
                                                               _m(base[k][b][1]))) for k in keys] for b in chain}
        # the arm's root carries the carry attitude turn P on top (ArmSwing.set_attitude): it is taken back out, the
        # delta relative to carry damped, and _local puts P on top again, as on an undamped frame (the split is
        # mean-referenced, so damping P L or L is the same rotation either way; this keeps one composition)
        for b in chain:
            if b in model._att:
                pt = acclaim.quat_from_matrix(acclaim.transpose(model._att[b]))
                loc_in[b] = [_qmul(pt, q) for q in loc_in[b]]
        # and the joint rules (round 8) the same way: each rule's turn C (local = C local') is taken back out, the
        # arm damped as the stage plays it before them, and _local puts them on top of the damped locals (the
        # damping and its measures see the arm as it ships)
        turns = model.joint_turns(al)
        for b in chain:
            if b in turns:
                loc_in[b] = [_qmul(_qconj(turns[b][k]), q) if k in turns[b] else q for k, q in zip(keys, loc_in[b])]
        split = {b: _band_split(loc_in[b], fn, fs) for b in chain}
        hand_rel = [model.rel[k, worst['bone']][1] for k in keys]          # hand -> prop, rigid
        far = worst['b'] if _norm(worst['b']) >= _norm(worst['a']) else worst['a']

        def trial(beta, g):
            whip = {}
            for i in idx:
                gain = 1.0 - env[i] * (1.0 - beta)
                whip[keys[i]] = (a_k[i], {b: acclaim.matrix_from_quat(_band_at(split[b], i, gain)) for b in chain})
            model.whip = {s: whip}
            if g < 1.0:
                fr = model.frames_at(al, [keys[i] for i in idx])
                prop_c = [acclaim.quat_from_matrix(acclaim.mat_mul(acclaim.transpose(_m(
                    (fr.get(k) or base[k])[chest][1])), _m((fr.get(k) or base[k])[worst['bone']][1]))) for k in keys]
                wsplit = _band_split(prop_c, fn, fs)
                for i in idx:
                    k = keys[i]
                    q = acclaim.matrix_from_quat(_band_at(wsplit, i, 1.0 - env[i] * (1.0 - g)))
                    hw = acclaim.mat_mul(acclaim.mat_mul(_m(fr[k][chest][1]), q), acclaim.transpose(_m(hand_rel[i])))
                    whip[k][1][hand] = acclaim.mat_mul(acclaim.transpose(_m(fr[k][model.parents[hand]][1])), hw)
                    got = {}            # the hand's rules (its own delta, the aim) go back on top in _local
                    model._local(k, hand, a_k[i], None, got)
                    if hand in got:
                        whip[k][1][hand] = acclaim.mat_mul(acclaim.transpose(acclaim.matrix_from_quat(got[hand])),
                                                           whip[k][1][hand])
            out = model.frames_at(al)
            after = {p['bone']: whip_measure(out, keys, p, chest, dt, w) for p, w in held}
            # the wrist as it ships, against the input's: the hand's own delta turns it with the damped arm above
            def wrist_q(fr_, k):
                return acclaim.quat_from_matrix(acclaim.mat_mul(acclaim.transpose(_m(fr_[k][model.parents[hand]][1])),
                                                                _m(fr_[k][hand][1])))
            wrist = sorted(_angle_q_deg(wrist_q(out, keys[i]), wrist_q(base, keys[i])) for i in idx)
            tips = []
            for i in idx:
                k = keys[i]
                pts = [[fr_[k][worst['bone']][0][c] + v for c, v in
                        enumerate(acclaim.mat_vec(_m(fr_[k][worst['bone']][1]), far))] for fr_ in (base, out)]
                tips.append(math.dist(pts[0], pts[1]))
            def path(fr_):          # summed over each damped stretch alone, not the undamped gaps between them
                total = 0.0
                for lo_i, hi_i in stretches:
                    rel = []
                    for k in keys[max(0, lo_i - 1):hi_i + 2]:
                        cp, cr = fr_[k][chest]
                        rel.append(acclaim.mat_vec(acclaim.transpose(_m(cr)),
                                                   [fr_[k][hand][0][c] - cp[c] for c in range(3)]))
                    total += sum(math.dist(u, v) for u, v in zip(rel, rel[1:]))
                return total
            p0 = path(base)
            return {'beta': beta, 'g': g, 'run': max(m['run'] for m in after.values()), 'after': after, 'whip': whip,
                    'wrist_dev_p95_deg': _percentile(wrist, 95.0), 'wrist_dev_max_deg': wrist[-1],
                    'tip_disp_p95_cm': _percentile(tips, 95.0), 'tip_disp_max_cm': max(tips),
                    'hand_travel_kept': path(out) / p0 if p0 > 0 else 1.0}

        ladder = sorted(((b, g) for b in WHIP_BETAS for g in WHIP_GS if b >= WHIP_BETA_FLOOR and (b, g) != (1.0, 1.0)),
                        key=lambda bg: (round(2.0 - bg[0] - bg[1], 9), round(abs(bg[0] - bg[1]), 9), -bg[0]))
        tried, best, chosen = [], None, None
        for beta, g in ladder:
            # every pair is tried: a lower g need not turn the wrist further (it can undo the arm's own change)
            t = trial(beta, g)
            tried.append([beta, g, t['run'], round(t['wrist_dev_p95_deg'], 3)])
            if t['wrist_dev_p95_deg'] > WHIP_WRIST_P95_DEG:
                continue
            cost = 2.0 - beta - g
            if best is None or (t['run'], -cost) < (best['run'], -(2.0 - best['beta'] - best['g'])):
                best = t
            if t['run'] <= limit:
                chosen = t
                break
        pick = chosen or best
        if pick is None:                    # nothing inside the floors at all: the input, recorded
            row.update(run_after=row['run_before'], whip_unmet=True, residual_run=row['run_before'],
                       reason='no ladder pair inside the floors', tried=tried)
            continue
        final[s] = pick['whip']
        row.update(damped=True, beta=pick['beta'], g=pick['g'], run_after=pick['run'],
                   after={b: {'run': m['run'], 'window': m['window']} for b, m in pick['after'].items()},
                   whip_unmet=chosen is None, residual_run=pick['run'] if chosen is None else 0,
                   pendulum_hz=round(fn, 4), prop=worst['bone'],
                   spans=[{'from_frame': int(keys[a]), 'to_frame': int(keys[b]), 'kept_first_reversal': True}
                          for a, b in spans],
                   damped_frames=[int(keys[i]) for i in idx],
                   hand_travel_kept=round(pick['hand_travel_kept'], 4),
                   wrist_dev_p95_deg=round(pick['wrist_dev_p95_deg'], 4),
                   wrist_dev_max_deg=round(pick['wrist_dev_max_deg'], 4),
                   tip_disp_p95_cm=round(pick['tip_disp_p95_cm'], 4), tip_disp_max_cm=round(pick['tip_disp_max_cm'], 4),
                   tried=tried)
    model.whip = final
    return rec


def whip_after_push(whip_rec, final, keys, props, parents, roles, dt):
    """Each damped-or-measured arm's run re-measured on the final arm (after the push-out, which can bring reversals
    back), into whip_rec['arms'][side]['after_push']: reported, the two stages are not iterated."""
    if not whip_rec.get('enabled'):
        return
    for s, row in whip_rec['arms'].items():
        if 'run_before' not in row:
            continue
        got = {}
        for p in props:
            if p['side'] == s and p['bone'] not in (row.get('skipped') or {}):
                m = whip_measure(final, keys, p, parents[roles['clavicle_' + s]], dt)
                got[p['bone']] = {'run': m['run'], 'window': m['window']}
        row['after_push'] = {'run': max((v['run'] for v in got.values()), default=0), 'props': got}


def editor_pose_local(unreal, anim_path, time_s, bones):
    """Local rotations [w, x, y, z] of `bones` in `anim_path` at `time_s` (AnimPose, raw data)."""
    anim = unreal.load_asset(anim_path)
    if anim is None:
        return {'error': 'animation %s does not load' % anim_path}
    ape = unreal.AnimPoseExtensions
    pose = ape.get_anim_pose_at_time(anim, float(time_s), unreal.AnimPoseEvaluationOptions())
    out = {}
    for b in bones:
        q = ape.get_bone_pose(pose, b, unreal.AnimPoseSpaces.LOCAL).rotation
        out[b] = [q.w, q.x, q.y, q.z]
    return {'animation': anim.get_path_name(), 'local_q': out}


# The engine stores a rotation key within ENGINE_IDENTITY_TOL of the identity, per component, AS the identity
# (FQuat's KINDA_SMALL_NUMBER, 1e-4: up to 2 asin(1e-4) = 0.0115 deg). Measured on the 07_01 walk's source fix
# (round 5): rwrist frame 129 planned [1, 0, 9e-05, 0] (0.0104 deg about its one DOF, ry, as the 6 Hz wrist cutoff
# swings it through zero) was stored and read back as exactly the identity, failing the 0.001 deg read-back band;
# every other key read back within 5e-5 deg. engine_keys plans such a key as the identity, so what is written is what
# is stored and the read-back and landing checks keep their bands.
ENGINE_IDENTITY_TOL = acclaim.ENGINE_IDENTITY_TOL


def engine_keys(rotations):
    """{bone: {frame: [w, x, y, z]}} with every key the engine stores as the identity (above) set to the identity
    (its sign kept, so the key stays on its neighbours' hemisphere). The rule is acclaim.snap_identity, which
    twist_helpers.helper_plan applies to its own plan so its landing target is what plays."""
    return {b: {k: acclaim.snap_identity(q, ENGINE_IDENTITY_TOL) for k, q in by.items()}
            for b, by in rotations.items()}


def editor_set_rotations(unreal, sequence, rotations, translate=None, add_tracks=None):
    """Replace the local ROTATION keys of some bones in `sequence` (translations and scales kept from the sequence
    itself), for frames given: rotations {bone: {frame: [w, x, y, z]}}; frames not given keep their key. translate
    {bone: {'parent': name, 'frames': {frame: [dx, dy, dz]}}}: those bones' local translation keys moved by a
    component-space offset on the frames given (the pelvis reach, mocap_reach), turned into the parent's space through
    the parent's component transform on that frame (its inverse on both ends of the move, scale included); its other
    keys kept. The sequence is a fresh
    bake each run, so the move is from the baked key. Saves, then reads every written key back; returns the worst
    angle in degrees and, with translate, the worst component-space miss of a moved bone in cm."""
    seq = unreal.load_asset(sequence)
    if seq is None:
        return {'error': 'sequence %s does not load' % sequence}
    ape, space, lib = unreal.AnimPoseExtensions, unreal.AnimPoseSpaces, unreal.AnimationLibrary
    n = lib.get_num_frames(seq) + 1
    options = unreal.AnimPoseEvaluationOptions()
    poses = [ape.get_anim_pose_at_frame(seq, k, options) for k in range(n)]
    translate = translate or {}
    want_cs = {}
    for b, spec in translate.items():
        for k, d in spec['frames'].items():
            w = ape.get_bone_pose(poses[int(k)], b, space.WORLD).translation
            want_cs[(b, int(k))] = [w.x + d[0], w.y + d[1], w.z + d[2]]
    # add_tracks: bones the caller asks to give a track when the bake carries none (a twist helper the retargeter left
    # at its retarget pose), as editor_carry does; their keys not given are their pose as evaluated before the write.
    # Only on request: every other write leaves the track set as it is
    add = sorted(set(add_tracks or ()))
    if set(add) - set(rotations):
        return {'error': 'add_tracks names bones with no rotation keys: %s' % sorted(set(add) - set(rotations))}
    have = {str(t) for t in lib.get_animation_track_names(seq)} if add else set()
    ctrl = seq.controller
    ctrl.open_bracket(unreal.Text('MT mocap pivot'), False)
    try:
        for b in add:
            if b not in have:
                ctrl.add_bone_curve(unreal.Name(b), False)
        for b in sorted(set(rotations) | set(translate)):
            by_frame = rotations.get(b) or {}
            moves = (translate.get(b) or {}).get('frames') or {}
            parent = (translate.get(b) or {}).get('parent')
            t, r, s = [], [], []
            for k in range(n):
                x = ape.get_bone_pose(poses[k], b, space.LOCAL)
                q = by_frame.get(str(k), by_frame.get(k))
                d = moves.get(str(k), moves.get(k))
                if d and parent:
                    # the parent-space move: the wanted and the baked component positions, each brought into the
                    # parent's space (rotation and scale undone), differenced
                    pw = ape.get_bone_pose(poses[k], parent, space.WORLD)
                    w = ape.get_bone_pose(poses[k], b, space.WORLD).translation
                    a = pw.inverse_transform_location(w)
                    c = pw.inverse_transform_location(unreal.Vector(w.x + d[0], w.y + d[1], w.z + d[2]))
                    t.append(unreal.Vector(x.translation.x + c.x - a.x, x.translation.y + c.y - a.y,
                                           x.translation.z + c.z - a.z))
                elif d:
                    t.append(unreal.Vector(x.translation.x + d[0], x.translation.y + d[1], x.translation.z + d[2]))
                else:
                    t.append(x.translation)
                r.append(unreal.Quat(x=q[1], y=q[2], z=q[3], w=q[0]) if q else x.rotation)
                s.append(x.scale3d)
            if not ctrl.set_bone_track_keys(unreal.Name(b), t, r, s, False):
                return {'error': 'set_bone_track_keys refused %s' % b}
    finally:
        ctrl.close_bracket(False)
    if not unreal.EditorAssetLibrary.save_asset(sequence, only_if_is_dirty=False):
        # unsaved, the edited bake lives only in memory: a review would render it while its file (the bake's identity,
        # mocap_review.bake_identity) is the one before
        return {'error': 'save_asset refused %s after writing its keys' % sequence}
    worst = 0.0
    for b, by_frame in rotations.items():
        for k, q in by_frame.items():
            got = ape.get_bone_pose(ape.get_anim_pose_at_frame(seq, int(k), options), b, space.LOCAL).rotation
            worst = max(worst, readback_deg([got.w, got.x, got.y, got.z], q))
    out = {'sequence': seq.get_path_name(), 'bones': sorted(rotations), 'readback_worst_deg': worst}
    if want_cs:
        miss = 0.0
        for (b, k), want in want_cs.items():
            got = ape.get_bone_pose(ape.get_anim_pose_at_frame(seq, k, options), b, space.WORLD).translation
            miss = max(miss, math.dist([got.x, got.y, got.z], want))
        out['translate_readback_worst_cm'] = miss
    return out


def editor_carry(unreal, sequence, carry_anim, bones):
    """Replace `bones`' local tracks in the baked `sequence` with `carry_anim`'s at the same time, looped: the hero
    holds its weapon as its own idle does. Read back on three frames against the carry clip. Saves the sequence."""
    seq, idle = unreal.load_asset(sequence), unreal.load_asset(carry_anim)
    if seq is None or idle is None:
        return {'error': 'sequence %s or carry clip %s does not load' % (sequence, carry_anim)}
    ape, space, lib = unreal.AnimPoseExtensions, unreal.AnimPoseSpaces, unreal.AnimationLibrary
    n = lib.get_num_frames(seq) + 1
    dt = lib.get_time_at_frame(seq, 1)
    length = idle.get_play_length()
    options = unreal.AnimPoseEvaluationOptions()
    keys = {b: ([], [], []) for b in bones}
    for k in range(n):
        pose = ape.get_anim_pose_at_time(idle, (k * dt) % length, options)
        for b in bones:
            x = ape.get_bone_pose(pose, b, space.LOCAL)
            keys[b][0].append(x.translation)
            keys[b][1].append(x.rotation)
            keys[b][2].append(x.scale3d)
    have = {str(t) for t in lib.get_animation_track_names(seq)}
    ctrl = seq.controller
    ctrl.open_bracket(unreal.Text('MT mocap carry'), False)
    try:
        for b in bones:
            if b not in have:
                ctrl.add_bone_curve(unreal.Name(b), False)
            if not ctrl.set_bone_track_keys(unreal.Name(b), keys[b][0], keys[b][1], keys[b][2], False):
                return {'error': 'set_bone_track_keys refused %s' % b}
    finally:
        ctrl.close_bracket(False)
    if not unreal.EditorAssetLibrary.save_asset(sequence, only_if_is_dirty=False):
        return {'error': 'save_asset refused %s after writing the carry' % sequence}
    worst = 0.0
    for k in (0, n // 2, n - 1):
        a = ape.get_anim_pose_at_frame(seq, k, options)
        c = ape.get_anim_pose_at_time(idle, (k * dt) % length, options)
        for b in bones:
            pa, pc = ape.get_bone_pose(a, b, space.LOCAL), ape.get_bone_pose(c, b, space.LOCAL)
            qa, qc = pa.rotation, pc.rotation
            # cm for translation; the rotation as the angle between the two, in degrees
            worst = max(worst, (pa.translation - pc.translation).length(),
                        readback_deg([qa.w, qa.x, qa.y, qa.z], [qc.w, qc.x, qc.y, qc.z]))
    return {'sequence': seq.get_path_name(), 'carry': idle.get_path_name(), 'bones': len(bones),
            'readback_worst': worst}


def editor_sample(unreal, sequence, bones, frames):
    """Component-space position and rotation of `bones` at each frame of `sequence` (raw data, AnimPose API)."""
    seq = unreal.load_asset(sequence)
    if seq is None:
        return {'error': 'sequence %s does not load' % sequence}
    ape, space = unreal.AnimPoseExtensions, unreal.AnimPoseSpaces
    options = unreal.AnimPoseEvaluationOptions()
    out = {}
    for i in frames:
        pose = ape.get_anim_pose_at_frame(seq, int(i), options)
        have = {str(x) for x in ape.get_bone_names(pose)}
        missing = sorted(set(bones) - have)
        if missing:
            return {'error': 'frame %d of %s lacks %s' % (i, sequence, missing)}
        out[str(i)] = {}
        for b in bones:
            w = ape.get_bone_pose(pose, b, space.WORLD)
            out[str(i)][b] = {'t': [w.translation.x, w.translation.y, w.translation.z], 'q': _qlist(w.rotation)}
    return {'sequence': seq.get_path_name(), 'frames': unreal.AnimationLibrary.get_num_frames(seq),
            'length_s': float(seq.get_play_length()), 'samples': out}


if 'MOCAP_RETARGET_ACTION' in globals():        # run_file(path, MOCAP_RETARGET_ACTION=..., ...)
    import unreal                                # noqa: E402  (editor only)
    _g = globals()
    _act = _g['MOCAP_RETARGET_ACTION']
    MT_RESULT = {'ref_pose': lambda: editor_ref_pose(unreal, _g['MESH']),
                 'pose_build': lambda: editor_pose_build(unreal, _g['SPEC']),
                 'pose_describe': lambda: editor_pose_describe(unreal, _g['RETARGETER'], _g['SIDE'], _g['POSE']),
                 'set_preview': lambda: editor_set_preview(unreal, _g['RETARGETER'], _g['SIDE'], _g['MESH']),
                 'sample': lambda: editor_sample(unreal, _g['SEQUENCE'], _g['BONES'], _g['FRAMES']),
                 'root_motion': lambda: editor_root_motion(unreal, _g['RETARGETER'], _g.get('SETTINGS')),
                 'pelvis_motion': lambda: editor_pelvis_motion(unreal, _g['RETARGETER'], _g.get('SETTINGS')),
                 'carry': lambda: editor_carry(unreal, _g['SEQUENCE'], _g['CARRY'], _g['BONES']),
                 'set_rotations': lambda: editor_set_rotations(unreal, _g['SEQUENCE'], _g['ROTATIONS'],
                                                               _g.get('TRANSLATE'), _g.get('ADD_TRACKS')),
                 'pose_local': lambda: editor_pose_local(unreal, _g['ANIM'], _g.get('TIME', 0.0), _g['BONES']),
                 'ik': lambda: editor_ik(unreal, _g['RETARGETER'], _g.get('LEGS'), _g.get('BLEND'),
                                         _g.get('IK_ENABLED'), _g.get('SCALE'), _g.get('OFFSETS'))}[_act]()
