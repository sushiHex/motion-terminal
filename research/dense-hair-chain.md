# Dense helper chains: hair bones through the forearm (2026-12-04)

Phase's hair strands cut through her forearm capsules on a Charleston (bone segments up to 7.4 cm inside). The solver
collides particles with capsules, never the links between them (`RigParticleSimulation.cpp` SolveContactConstraint
629-673, SolveColliderContacts 709-745), so a forearm (R 4.64 cm) passes between two hair particles (r 1.5 cm) that are
more than 2(R + r) = 12.3 cm apart without touching either. Her strand links are 13.7 to 29.8 cm.

## Design (Scripts/dyn_dense.py, Scripts/dynamics_rig.py)

- **Rule.** Gap = 2(R_limb + r) - MARGIN_CM, with R_limb the thinnest limb collider the chain collides with. A
  collider is a limb by the bone that owns it: the profile's upper-arm, forearm, thigh and calf roles. A chain's rest
  copy of a forearm (`rest_<root>_lowerarm_l`) therefore counts as a forearm. A link of length L becomes
  n = ceil(L / gap) links, capped at 4. A link still longer than the gap at the cap is logged and returned by
  `dyn_dense.shortfall`; no profile has one today.
- **Which chains.** A chain is changed only if all of these hold: it is linear, it is not a flap, its behaviour has no
  twist/flutter/confine/rigid_hub, every curve of its behaviour has a plain per-particle setter, it collides with a
  limb, and some n > 1. Every other chain is built exactly as before.
- **Helper chain.** One Null per joint (bones, then tail) in a line under the chain's root bone, and n - 1 probe Nulls
  per link as children of the link's first joint. The spawner's root is the first joint Null (the chain search takes
  any element, `RigDynamicsExecutionHelpers.cpp` 158-197); it has no particle parent, so it is kinematic
  (`RigDynamicsSolver.cpp` 334-340), as the root bone's particle was. The deform bones carry no particles.
- **Curves.** The engine's chain position is depth / (depth + the longest path from the element down to a leaf)
  (`RigDynamicsExecutionHelpers.cpp` 92-119). For a joint it is unchanged: joint j has depth j, and the line of joints
  below it is still its longest path to a leaf (a probe adds one step, and every joint above the tip has at least one
  joint below it), so it reads j / m like the bone it replaces. A probe is a leaf, so the engine reads every curve at 1,
  the tip. The rig therefore overwrites each probe's curve-driven properties after the spawner (Set Dynamics Particle
  Strength / AngleLimit / AngleLimitStrength / ..., plain setters, `RigDynamicsParticleExecution.cpp` 19-28, 272-380).
  The values are taken at its link's end-joint position, (j + 1) / m (`dyn_dense.probe_properties`). Damping has no
  plain setter (its setter also switches the damping mode, :334), so a behaviour with a Damping curve is left alone.
- **Probes.** Mass 0.25 times the joint's mass. They collide with the chain's limb colliders only (Set Dynamics
  Particle No-Collision Colliders). One cone per probe (Spawn Dynamics Cone Limit, Angle 0, 600 Hz, damping 1) holds it
  on its link's line.
- **Every frame, before the step:** each helper is set to the animated pose (SetTranslation, global). A joint goes to
  the element it follows; a probe goes to the lerp between its link's two joints. Control Rig resets only bones to the
  input pose (`ControlRig.cpp` 1456), and the solver's targets are the particle elements' globals
  (`RigDynamicsSolver.cpp` 622-631).
- **After the step: what the helpers hold.** The engine writes the helpers back (`RigDynamicsSolver.cpp` 848-952;
  bReadBoneOrientations defaults to true, bReadBonePositions to false, `RigDynamicsData.h` 205-211). At alpha 1 a joint
  helper ends up as follows:
  - J0 is kinematic and stays at its target, the animated root.
  - A joint with probes has more than one child, so it is set to its own particle position (865-878).
  - A joint whose parent has more than one child (a split link) is set to its particle position by the parent's
    branch rule (902-905 force the position, 939-949).
  - A joint whose parent has exactly one child (an unsplit link) is not written itself. The parent is turned so the
    child points at the child particle (908-933), and the child is carried to parent + animated link length along that
    direction. The skeletal distance pass ends each step at the rest length (child only), so this equals the particle
    position when the animated link has its reference length.
  In every case the joint lies on the solved direction from the previous joint, which is all the aim reads. Below
  alpha 1 the readback blends each helper toward its pre-step (animated) position by alpha.
- **After the step: saved positions.** Every joint helper's position is saved into a rig variable (`DnSave_<chain>_<j>`)
  right after the step, before any bone is turned. The helper line hangs under the root bone, so turning the root
  (propagated) also turns every helper. Reading the helpers live after that would turn the rest of the chain a second
  time.
- **After the step: aims.** Each bone, root to tip, is turned by QuaternionFromTwoVectors(its current direction to
  its next element, after the turns above it, to the saved next joint) times its rotation. This is SetRotation, global,
  propagated; it is the engine's own aim (882-935). `dyn_dense.aim_chain` is that maths on positions, tested on a
  rigidly turned straight solution, with and without the defect.
- **Alpha 0.** The turn's weight is BoolToFloat(DynamicsAlpha > 0). At alpha 0 the step is a pass-through that returns
  before the readback (`RigDynamicsSolver.cpp` 1445-1492), and a weight-0 SetTransform writes nothing
  (`RigUnit_SetTransform.cpp`:80). The bones are therefore exactly the animation. Between 0 and 1, the readback blends
  the helpers toward the animated pose by alpha, and the bones follow them.

## Behaviour mapping (hair_swing)

The per-segment curves are unchanged on the joints: spring 5 / 4 / 3 / 2.2 / 1.6 Hz, limit 9 / 18 / 24.75 / 33.75 /
40.5 deg, limit strength 9 / 9 / 9 / 12 / 15 Hz at chain positions 0, 1/4, ... 1. A probe on link j gets the values of
joint j + 1, set explicitly (above). Its target lies on the animated link. Its direction target comes from the same
parent joint, so it has the same animated direction, and its angle limit is the same absolute cone around it
(`RigDynamicsSolver.cpp` 959-1059).

**Mass is not neutral.** The spring's compliance is (InvMass + TargetMode^2 x parent InvMass) / W^2
(`RigParticleSimulation.cpp` 1023-1044), and the angle limit's is (child + parent InvMass) / W^2 (1023). With one
solver iteration both are solved moving the child only (`RigParticleSimulation.cpp` 326-345), so the correction per
step depends on the parent/child mass ratio. For a 0.25 probe under a joint of mass 1, the factor is 1 + 0.25 = 1.25
against 2 for a joint under a joint; a probe on the first link (kinematic parent) gets 1. Besides that, the skeletal
distance passes before the last split their correction by inverse mass (379), and so does the cone (509-532): a light
probe takes four fifths of a distance correction against its joint.

The model makes all of these assumptions explicitly:

- one solver iteration, with the engine's pass order;
- spring and angle-limit compliance from the summed inverse masses, solved moving the child only;
- distance passes mass-weighted except the last, which moves the child only;
- XPBD cones with inverse-mass-weighted gradients;
- two solver steps per captured frame.

Its numbers include the mass effects; they are not a frequency argument.

Probe mass was swept offline with no collisions, comparing mean segment swing against the chain without probes:

- 0.25 (16 passes): all segments within 7 percent;
- 0.5 (16 passes): within 11 percent;
- 1 (3 passes): up to 18 percent.

Passive probes (no spring of their own) swung up to 28 percent more. A plain dense chain, with the helpers as the
whole chain and the bones as rigid chords, swung 20 to 50 percent more.

## Offline model

The model is a Python port of the solver: integration, acceleration-mode spring at TargetMode 0.5, angle limit, XPBD
cone, capsule contact, and skeletal distance, with the engine's pass order. It drives the bake's targets and capsules
(captures/mocap/<take>_review_nodyn). With no helpers it reproduces the shipped rig's numbers exactly.

- "Seg" is the bone segment's closest distance to a capsule's surface; negative means inside.
- "Far" frames are frames with no arm within 10 cm in the bake.
- "Turn" is the largest per-frame change of a bone's rotation.

### Charleston (cmu93_r2_93_03, 101 frames scored)

| | shipped (3 passes) | no helpers, 16 passes | dense, 16 passes |
|---|---|---|---|
| arm seg frames inside | 57 | 59 | 57 |
| frames under -1 / -2 cm | 41 / 33 | 43 / 33 | 22 / 1 |
| deepest arm seg | -7.44 | -7.43 | -2.10 |
| mean depth when inside | -2.79 | -2.77 | -0.90 |
| head/neck/torso seg frames, deepest | 101, -7.66 | 101, -8.06 | 101, -7.81 |
| head/neck/torso particle frames, deepest | 44, -0.39 | 46, -0.05 | 42, -0.09 |

The bake's own bones are inside head/neck/torso on all 101 frames, at -12.29 cm.

Swing per segment (mean/p95/max deg) and tip travel (cm), no collisions, isolating the dynamics:

| | shipped | dense, 16 passes |
|---|---|---|
| strand1 | 3.9/8.1/13.7, 13.2/26.6/34.4, 19.4/35.8/42.1, 29.8/45.3/52.1; tip 14.9/28.9/41.4 | 4.8/10.2/15.6, 12.8/25.9/34.5, 18.1/35.2/42.6, 28.0/44.4/49.7; tip 14.3/29.3/42.3 |
| strand2 | 6.6/13.2/19.1, 10.5/23.5/28.6, 14.9/33.0/36.7, 22.5/42.4/46.6; tip 13.5/33.1/40.6 | 7.5/14.9/20.0, 11.1/24.8/29.1, 13.3/29.9/37.4, 21.6/41.8/47.0; tip 13.0/32.2/41.1 |

With collisions, on far frames (14 for strand1, 7 for strand2):

- strand1, shipped: 3.7/6.3/7.1, 16.1/24.5/27.0, 26.0/35.7/35.8, 38.5/45.3/45.4; tip 20.0/26.7/28.1; turn 63.0.
- strand1, dense: 4.2/6.6/6.7, 15.1/24.1/24.9, 22.2/33.1/33.1, 38.2/43.4/44.0; tip 17.4/24.0/25.2; turn 42.6.
- strand2, shipped: 3.8/6.4/6.5, 9.9/14.2/14.3, 10.9/15.1/17.4, 25.1/27.9/29.6; tip 13.4/15.7/15.9; turn 34.2.
- strand2, dense: 4.6/7.7/7.7, 7.8/14.1/15.6, 8.7/12.4/13.3, 16.6/28.8/30.0; tip 7.5/11.0/11.8; turn 27.9.

Far frames on this take fall right after contacts, so they mostly measure the contacts.

### Walk (cmu07_r2_07_01): no arm contact

| | shipped | dense, 16 passes |
|---|---|---|
| arm seg frames inside, deepest | 1, -0.00 | 1, -0.00 |
| head/neck/torso seg frames, deepest | 69, -7.44 | 69, -7.73 |
| strand1 swing | 2.6/3.5/3.9, 4.9/8.2/10.3, 6.1/9.9/11.5, 15.7/25.2/27.0; tip 5.3/8.3/9.2; turn 11.1 | 3.9/5.3/5.6, 5.3/9.4/11.2, 6.1/9.7/10.9, 14.9/23.2/24.6; tip 5.5/8.2/9.0; turn 12.7 |
| strand2 swing | 3.4/4.9/5.3, 4.1/6.3/7.5, 5.1/10.2/11.5, 9.7/18.4/19.8; tip 5.0/8.5/9.2; turn 7.2 | 4.3/6.5/7.2, 5.4/8.6/9.3, 5.4/10.8/12.2, 9.8/18.7/20.3; tip 5.2/8.5/9.6; turn 7.5 |

The bake's bones are inside head/neck/torso on 69 frames, at -6.92 cm.

### The first build's defects, reproduced in the model

The first dense build (merged at a0a18a6) had two defects. Its aims read the helpers live, so the root bone's turn
turned them too and every later bone was aimed a second time. Its probes read every curve at the tip. All runs below
use 16 passes:

| Charleston | as first built | aims fixed only | both fixed |
|---|---|---|---|
| arm seg frames under -1 / -2 cm | 30 / 20 | 22 / 0 | 22 / 1 |
| deepest arm seg | -7.35 | -1.74 | -2.10 |
| head/neck/torso seg deepest | -13.68 | -7.88 | -7.81 |
| strand1 mean swing per segment | 4.9 / 27.3 / 23.3 / 31.3 | 4.9 / 18.2 / 22.3 / 30.5 | 4.3 / 18.1 / 22.9 / 30.6 |

| Walk | as first built | aims fixed only | both fixed |
|---|---|---|---|
| arm seg frames inside, deepest | 12, -4.74 | 2, -0.01 | 1, -0.00 |
| strand1 mean swing per segment | 4.4 / 15.8 / 6.3 / 14.6 | 4.4 / 5.4 / 6.3 / 15.0 | 3.9 / 5.3 / 6.1 / 14.9 |
| strand1 tip travel mean | 9.2 | 5.7 | 5.5 |

- **The double aim.** As first built, the hair was turned away from the pose. It cut deeper into the head and torso
  than the bake itself (-13.68 against -12.29), and on the walk the second segment swung three times as much.
- **The tip curves.** On their own they raised the root segment's swing by about 14 percent.
- **After both fixes.** The numbers are the "dense" columns of the tables above.

## Checking a build in the editor

The plain particle setters do nothing and log nothing when their key misses (`RigDynamicsParticleExecution.cpp`
19-28), so a literal that reads back right is not proof of construction. What to check after `dynamics_graph.py
--hero ParagonPhase`:

- **The build log.**
  - One `KHAIDYN dense` line per strand, with links [3, 2, 2, 2] / [2, 2, 3, 2], gap_cm 11.28, an empty shortfall,
    and probe_props. A first-link probe must read Strength 4.0, AngleLimit 18.0, AngleLimitStrength 9.0, Mass 0.25;
    a probe on the last link reads 1.6 / 40.5 / 15.0.
  - No "Unable to find particle" warnings from SetDynamicsParticleNoCollisionColliders.
- **The KHAIDYN report.**
  - `dense` per strand: helpers 10, probes 5 (both strands: 5 joints, and 2+1+1+1 or 1+1+2+1 probes). Probe setters are
    4 x probes
    (Strength, AngleLimit, AngleLimitStrength, Mass), cones = probes, saved = aims = 4.
  - `dense_aims`: 8 entries.
  - `spawn_roots`: each strand maps to its own root bone.
- **The manifest.** It must carry the same `dense` record, and `dyn_gate.build_problems` must be [] for it.
- **One frame by hand.** At DynamicsAlpha 1, on a Charleston frame where the forearm crosses the hair: each
  `DnSave_<strand>_<j>` variable, the end of bone j after the aims, and the joint Null after the step should be the same
  point (to within animation stretch). The probe Nulls should lie on the line between their joint Nulls, outside the
  forearm. At DynamicsAlpha 0, every hair bone should equal the animation.

## Findings

- **More passes are needed.** At 3 passes the dense chain left the arm segments at -6.5 to -6.9 cm. At 8 passes it
  reached -3.6 to -4.0, and at 16 passes -2.0 to -2.1. A probe pushed out of a capsule reaches its link's joints only
  through the cone and distance passes, and the final distance pass moves the child only. With no helpers, 16 passes
  change nothing (-7.43).
- **Most of the motion change comes from the 16 passes.** No-collision means, dense against no helpers both at 16
  passes: strand1 4.5 / 12.4 / 17.5 / 27.4 against 4.8 / 12.8 / 18.1 / 28.0, and tip 13.9 against 14.3 (2 to 7
  percent). The 16 passes alone raise the root segment's mean against 3 passes: on the walk 2.6 to 3.7 deg, on the
  Charleston 3.9 to 4.5. They also deepen the worst head/neck/torso segment frame: Charleston -7.66 to -8.06, walk -7.44
  to -7.69. Tip travel stays within 5 percent.
- **The probes make the turns smaller.** The largest per-frame turn drops on the Charleston (63.0 to 42.6 deg on
  strand1) because the contacts are gentler.
- **Rejected designs.**
  - A dense chain whose deform bones are rigid chords between joint helpers did not reduce the depth: the helper line
    bent around the arm while the chord still cut through it.
  - Cones alone, with every helper colliding with the body, pushed the root segment off the pose: the animation lays
    the strands inside the head.
  - A side branch on a bone turns off the engine's aim of that bone, because the bone then has more than one child.

## Round 23 on screen: the hair mesh, not the centre line (2026-12-05)

The round-23 render still reads as the arm passing through the hair. The centre-line measure above is the wrong
measure for that. A mesh measure was built offline: Phase's hair section (12,606 vertices, parsed from the skeletal
mesh with its skin weights), linear-blend skinned from each review frame's bone transforms. A vertex counts as inside
when it lies under the arm's own surface, not the capsule. The surface radius is read per 2 cm along each arm capsule
axis from the skinned sleeve and skin vertices (p95). The pipeline was checked two ways: the arm skin lands inside its
capsules, and the model's numbers match both renders (below).

| Charleston, frames 10-110 | bind pose | bake | round 22 | round 23 |
|---|---|---|---|---|
| hair vertices under the arm surface, mean share | 1.5 % | 1.93 % | 1.87 % | 1.67 % |
| frames with more than 100 such vertices | - | 89 | 83 | 83 |
| frames with any vertex more than 2 cm in | - | 96 | 93 | 100 |
| centre-line deepest (for comparison) | - | -7.4 | -7.0 | -1.9 |

- **Where.** Almost all of it is the left upper arm, the sleeve from shoulder to elbow. The hair involved is skinned to
  `hair_strand1_02`, `hair_strand1_03` and `hair_strand2_03`: the simulated mid-lengths, from shoulder to chest height.
  It is not the tips, and not hair skinned to the head (under 0.3 % of the vertex-frames).
- **Why the centre line misses it.** Around each strand bone the hair is a volume about 18 cm wide and 9 to 15 cm thick.
  The vertices inside the arm lie a median 6 to 7 cm from the strand's centre line (p90 11 cm), on both sides across
  its width. The centre line itself is a median 2.3 cm clear of the arm.
- **The asset.** In the mesh's own bind pose, 192 hair vertices are already up to 3.9 cm inside the left sleeve.
- **What round 23 bought.** The dense chain moved the centre line out of the arm, but the volume barely changed: 1.87 %
  to 1.67 %.

### The 103 degree kink, reproduced

The offline model reproduces the round-23 render once it is driven by the round-23 bake (the arm rest pose had changed
since its last run):

| strand1, Charleston | render | model |
|---|---|---|
| bend at hair_strand1_02 | 102.7 deg at k41 | 102.5 deg at k41 |
| bone 02 swing, mean / p95 / max | 18.4 / 52.9 / 86.3 | 18.3 / 54.6 / 86.5 |
| deepest centre-line segment in an arm | -1.91 cm at k41 | -1.96 cm at k41 |

Neither the solver nor the readback was what the model lacked: it was the input.

**Mechanism (k36-44).**

- The bake moves the upper arm through the place where the strand hangs, so the strand's target ends up on the far
  side of the arm.
- Contacts are hard projections repeated in each of the 16 constraint passes (`RigParticleSimulation.cpp` 1220-1227),
  so the strand cannot cross. It lies along the top of the arm, 8 to 12 cm from its axis, while its target is 25 to
  37 cm away.
- Bone 02 is dragged along the arm, up to 86 deg off its animated direction, pivoting at hair_strand1_02.
- The per-particle angle limit cannot stop it. It runs once per outer iteration (1132-1155), before the passes, and
  it is soft: at 9 Hz and two substeps a frame it removes about 31 % of the excess per substep (`SolveTargetAngleConstraint`
  326-330, compliance 1022-1027).
- With collisions off there is no kink (largest bend 44 deg). With no head or torso collisions it remains (108 deg),
  so the cause is the arm itself, not a pinch against the chest.

### Offline options (stock solver, model, Charleston)

| | mesh share inside | frames > 100 vertices | largest bends, strand1 / strand2 | frames with a bone turning > 30 deg/frame, strand1 + strand2 | free swing at the tip, no collisions |
|---|---|---|---|---|---|
| round 22 | 1.79 % | 81 | 48/56/84, 33/54/77 | 4 + 5 | 29.9 deg |
| round 23 | 1.68 % | 82 | 103/53/77, 39/66/66 | 4 + 1 | 28.0 deg |
| probes 10 cm against limbs, 16 passes | 0.32 % | 10 | 44/64/52, 99/135/80 | 11 + 14 | 28.0 deg |
| the same plus hard bend cones at the joints | 0.25 % | 6 | 44/60/42, 34/97/57 | 10 + 11 | not run |
| probes 10 cm, NumIterations 16 x 1 pass | 0.20 % | 6 | 36/56/46, 19/47/39 | 4 + 2 | 19.8 deg |
| the same, 4 x 4 | 0.20 % | 6 | 38/57/52, 18/52/39 | 5 + 2 | 20.2 deg |

- **The 10 cm radius.** It is the measured half-extent of the hair volume. It applies to the probes only, which
  collide with limbs only.
- **NumIterations.** It is the stock way to run the angle limit in the same loop as the contacts. It holds the bends
  at the round-22 level and removes about 88 % of the visible intersection.
- **What it costs.** It also stiffens the hair everywhere, not just at contacts. The tip's swing with no collisions
  falls 30 % on the Charleston (29.9 to 19.8 deg). On the walk it falls 46 % (14.8 to 8.0 deg on strand1), and the
  root's swing rises.
- **Cause of the stiffening.** It comes from the extra outer iterations, not from the probes. Outer iterations before
  the last also move the parent (1134, 254-257, 338-342).
- **Not tried.** Re-tuning hair_swing for that iteration count.
- **Bend cones alone do not fix it.** Even hard cones in the passes lose to the hard contacts while the target is on
  the far side of the arm.

## Round 24: the dense solver (2026-12-05)

### Design

- **A solver of its own.** A dense chain whose profile entry carries the mesh's link radii
  (`colliders.chains.<root>.link_radius_cm`) runs on `MT_DenseSolver` (`dyn_dense.SOLVER_COMPONENT`). It has the main
  solver's settings, but NumIterations 4 and NumConstraintSubIterations 4 (`dyn_dense.SOLVER_SETTINGS`), so the angle
  limit is solved in the same loop as the contacts. The main solver is back to the inherited 3 passes:
  `HeroProfiles/dynamics/ParagonPhase.json` no longer sets 16. Every other part of Phase is authored as in round 22.
- **Its colliders.** A collider belongs to one solver (`RigDynamicsColliderExecution.cpp` 42-44). Every built shape a
  chain on the dense solver collides with is spawned again on it, under the component name `MT_<shape>_Dn`. This
  covers the limbs the probes meet and the head, neck and torso the joints meet. Its own space motion and air field
  are fed from the same air graph (`DnSetMotion`, `DnAirField`). `StepDense` runs right after `StepSolver` on the same
  alpha, before the joints are saved.
- **Probe radius from the mesh.** A probe's radius is its link's radius
  (`collider_autofit.link_radius`). That is the 80th percentile distance from the link of the vertices its bone
  dominates, the same percentile as a chain's half-width.
  - Phase: strand1 8.04 / 10.72 / 10.33 / 9.48 cm, strand2 8.44 / 8.40 / 11.46 / 11.80 cm.
  - Joints keep the chain's 1.5 cm. They also collide with the head, neck and torso, so a mesh radius would push the
    strand off the scalp.
- **Where the radii come from.** `hero_intake_fit` now measures them for every chain (`links`).
  `collider_autofit.build` writes them into the profile, with a reason, only for a chain that `dyn_dense.select` gives
  a helper chain in the reference pose. Every other chain gets the reason why not. So the profile alone says which
  chains the dense solver carries.
  - The cached fit had none, so Phase's were measured offline and the profile was regenerated through
    `collider_autofit.build`. The profile's reason says so.
  - To measure them again:
    `python Scripts/dense_link_radii.py Saved/MotionTerminalTests/intake/ParagonPhase_mesh.json
    Saved/MotionTerminalTests/intake/ParagonPhase_fit.json HeroProfiles/ParagonPhase.json`.
    It prints 8.04 / 10.72 / 10.33 / 9.48 and 8.44 / 8.40 / 11.46 / 11.80, the committed values.
  - The rule is `hero_intake_fit`'s: every section's vertices, each by its largest weight, in the mesh's own bind
    pose. The links run from the mesh's reference bone positions to the next bone, and the last to the fit's tail end.
  - The mesh dump (`ParagonPhase_mesh.json`, gitignored, beside the fit) is LOD 0 of `Phase_GDC.uasset`, parsed
    offline with a reader that is not in the repo.
  - A real re-intake of Phase must reproduce the radii.
  - A re-intake of Khaimera will also give his axe cords radii, which moves them to the dense solver. That is a change
    to review then.
- **A regeneration cannot drop them.** `hero_intake` refuses to write a profile that would lose measured link radii
  (`collider_autofit.lost_link_radii`), whatever its flags. Otherwise Phase's strands would go back to the main solver's
  1 x 3 passes without a word.
- **No mesh data, no change.** A chain without link radii is built as in round 23: main solver, behaviour radius, no
  conversion. Khaimera's two axe cords (`hanging_cord`, links [2, 2]) are the only such chains. Khaimera never had
  extra passes, so they are built exactly as before. The build log's `KHAIDYN dense` line gives the reason.
- **Build record.**
  - Each dense chain records its solver and its `joint_setters`.
  - The build records each solver (`solvers`): its NumIterations and NumConstraintSubIterations, its bone, and the
    shapes of the colliders linked to its key. For each step keyed to it, it records the bone and name of the key,
    what runs before and after it, and its alpha's source. It also records which of its reset flags feed the witness
    curves.
  - `dyn_dense.expected_record(profile colliders, library)` derives from the profile what the dense solver must carry:
    - every chain with link radii;
    - per chain, one converted limit setter for each simulated joint that has a limit (none for a behaviour without
      one, such as hanging_cord);
    - every shape those chains collide with.
  - `dyn_dense.record_problems(dense, solvers, expected)` refuses:
    - a chain the profile puts on the dense solver that is missing, or that is on the main solver;
    - a chain without radii on the dense solver;
    - the wrong number of limit setters;
    - other iterations;
    - a collider set that is not the expected one;
    - anything but one step keyed to the dense solver on its bone, run right after `StepSolver` and before the first
      `DnSaveSet_`, on `AlphaGet`;
    - a dense solver whose three reset flags do not reach the witnesses.
  - `dyn_gate.build_problems` passes the profile's expectation.
- **Resets are seen.** `DnSolverData` reads the dense solver's flags. Each witness curve (`MT_DynTeleport`,
  `MT_DynPosReset`, `MT_DynKinReset`) is the OR of both solvers' flags, so a reset on the dense solver shows like one
  on the main solver.

### The conversion (engine maths, tested in `test_dyn_dense.py`)

The behaviours are authored for one iteration (round 22).

- **The spring needs no conversion.** `SolveTargetConstraint` is XPBD with a lambda that carries over the iterations
  (`RigParticleSimulation.cpp` 239-251). After the first iteration, an isolated particle's
  `-C - A lambda - G v dt` is zero, so later iterations do nothing. The test runs a transcription of 183-258 and
  1043-1058 at 1 and 4 iterations and gets the same positions to 1e-9.
- **The angle limit does, and only approximately.** It has no lambda. Each pass rotates the link by the excess, and
  moves the particle Alpha = q / (q + 1) of the way along the straight chord to that point (321-345), where
  q = (2 pi f dt)^2 for an isolated particle (compliance 1022-1027).
  - For a small excess the chord is the arc, so k passes leave (1 + q)^-k of it. `dyn_dense.limit_strength_hz` sets
    q_k = (1 + q)^(1/k) - 1. At dt 1/60 and k 4: 9 Hz becomes 3.96, 12 becomes 4.94, 15 becomes 5.77.
  - It is a small-angle calibration. For a large excess the chord cuts inside the arc, so four converted passes leave
    more than one authored pass. 100 deg at 9 Hz is left at 62.2 deg against 54.0.
  - Range Phase reaches: in the model, the limit passes on the Charleston meet an excess of p50 4.3, p99 27.2 and at
    most 34.4 deg. On the walk no pass meets an excess at all.
  - Error over that range at dt 1/60: within 0.4 deg (+0.22 at 30 deg, +0.05 at 20, +0.01 at 10).
  - The test (`test_dyn_dense`) runs a transcription of the vector update. It checks the 0.4 deg bound up to 35 deg at
    9, 12 and 15 Hz, and the 100 deg counterexample.
  - The step. The value is computed for dt = MaxTimeStep (1/60). The solver splits a frame into
    ceil(frame / MaxTimeStep) equal steps (1286-1292). So dt is 1/60 at 60, 30, 20 and 15 fps.
  - The review renders 30 fps frames with the rig ticking once a frame (`mocap_review`), so it is two steps of 1/60:
    the calibrated case.
  - At a 120 fps tick the step is 1/120. There the converted limit leaves 3 to 15 percent more of the excess than the
    authored one (9 to 15 Hz; tested). It is the same at 45 or 50 fps (1/90, 1/100).
- **How it is applied.** The rig sets the converted strength on every probe (with its radius) and on every simulated
  joint, at the joint's chain position j / segments (`DnJProp*` setters).

**The coupled chain does not follow.** On the chain, outer iterations before the last also move the parent: the
spring by Alpha x dlambda x w_p (254-257) and the limit (338-342). Under four iterations the strand therefore moves
more as one piece. The root segment swings more and the tip segment less. These variants of the coupled model did not
bring the free tip back:

| Variant (Charleston, no collisions) | Free tip swing |
|---|---|
| Round 22, one iteration | 30.6 deg |
| hair_swing values as authored, at 4 x 4 | 20.2 to 20.8 deg |
| Spring x0.5 | 24.2 deg, root swing up 124 % |
| Damping ratio 0 | 25.3 deg |
| Target mode 0 | 20.9 deg |
| Limit off | 20.2 deg |

So no re-tune of hair_swing at equal masses holds. Only removing the parent's share does: parents heavier per joint
toward the root (mass ratio R), with the spring's mass-dependent compliance converted. At R = 3 the free swing comes
back within 10 % (strand1 4.4 / 15.0 / 20.3 / 29.6 deg against 4.1 / 13.7 / 20.1 / 30.6). It costs the contact and
the turn targets; see the tables. Built: equal masses (R = 1). R = 3 is the measured alternative.

### Results (offline model; the model reads the round-22 and round-23 renders within 0.1 % mesh share and the round-23 kink to 0.2 deg)

The mesh measure is the share of the 12,606 hair vertices under the arm's surface, over frames 10-110.

| Charleston | Round 22 | Round 23 | Built (4 x 4, mesh probes) | R = 3 alternative |
|---|---|---|---|---|
| Mesh share under the sleeve | 1.79 % (render 1.87) | 1.68 % (render 1.67) | 0.17 % | 0.27 % |
| Frames > 100 vertices / > 20 / any > 2 cm | 81 / 96 / 93 | 82 / 101 / 100 | 5 / 32 / 34 | 9 / 46 / 57 |
| Largest bend j02 / j03 / j04, strand1 | 48 / 56 / 84 | 103 / 53 / 77 | 42 / 63 / 49 | 47 / 72 / 44 |
| Largest bend j02 / j03 / j04, strand2 | 33 / 54 / 77 | 39 / 66 / 66 | 23 / 57 / 51 | 32 / 58 / 67 |
| Frames turning > 30 deg/frame (strand1 + strand2) | 4 + 5 (render 7 + 2) | 4 + 1 | 3 + 1 | 12 + 9 |
| Frames turning > 40 deg/frame | 0 + 1 | 1 + 0 | 0 + 0 | 1 + 0 |
| Centre line deepest in an arm | -7.2 cm | -2.0 cm | +2.6 cm (clear) | +3.0 cm (clear) |
| Head mesh share > 1 cm in / neck / torso | 14.21 / 0.19 / 5.58 % | 14.47 / 0.19 / 5.61 % | 12.89 / 0.26 / 3.24 % | 12.95 / 0.20 / 3.42 % |
| Centre line deepest, head / neck / torso | 4.18 / -1.31 / 3.05 cm | 4.17 / -1.43 / 2.75 | 3.82 / -1.84 / 2.72 | 4.14 / -1.32 / 2.67 |

| Walk | Round 22 | Round 23 | Built | R = 3 alternative |
|---|---|---|---|---|
| Mesh share under the sleeve | 0.31 % (render 0.44) | 0.43 % (render 0.39) | 0.07 % | 0.08 % |
| Frames > 100 vertices / any > 2 cm | 8 / 44 | 9 / 55 | 0 / 8 | 0 / 18 |
| Turns > 30 deg/frame | 0 | 0 | 0 | 0 |
| Head / neck / torso mesh share | 15.74 / 0.28 / 3.32 % | 16.45 / 0.30 / 3.82 % | 15.76 / 0.30 / 3.20 % | 15.39 / 0.27 / 3.03 % |
| Neck mesh, mean deepest vertex | 4.68 cm | 4.79 | 4.93 | 4.71 |

The swing table is per-segment swing off the bake (mean deg) and tip travel (mean cm). On the Charleston it uses the
frames with no arm part within 10 cm of the animated strand (16 / 9 frames); on the walk, within 5 cm (69 / 61).

| | Round 22 | Round 23 | Built | R = 3 |
|---|---|---|---|---|
| Charleston strand1 | 4.1 / 17.2 / 24.0 / 36.8, tip 17.0 | 5.2 / 12.7 / 22.2 / 33.8, 15.8 | 5.4 / 14.3 / 23.2 / 33.4, 15.2 | 5.2 / 19.4 / 32.4 / 41.4, 22.9 |
| Walk strand1 | 2.6 / 5.0 / 6.2 / 14.8, tip 5.2 | 3.9 / 5.4 / 5.9 / 14.1, 5.4 | 3.9 / 4.6 / 5.6 / 8.0, 4.3 | 2.1 / 10.0 / 6.5 / 11.9, 4.6 |
| Walk strand2 | 3.2 / 4.0 / 5.2 / 10.5, tip 5.2 | 4.2 / 5.2 / 5.3 / 10.5, 5.5 | 5.6 / 5.3 / 5.2 / 6.7, 5.2 | 3.6 / 4.1 / 5.3 / 9.7, 5.3 |

- **Met.**
  - The mesh target (0.20 % / 6 frames): 0.17 % / 5.
  - Turns: 4 frames against round 22's 9 in the render.
  - No fold: the largest bend is 63 deg, against round 22's 84.
  - Arms clear on the centre line.
  - Head and torso better than round 22 on both takes.
- **Not met.**
  - Swing away from contact. On the walk the tip segment is 46 % / 36 % below round 22. Tip travel is 17 % below on
    strand1 and equal on strand2. The root segment is 50 % / 75 % above: strand2's root breaks the 60 % bound.
  - The neck mesh is a little worse than round 22: 0.26 against 0.19 % on the Charleston, 0.30 against 0.28 % on the
    walk, mean deepest 4.93 against 4.68 cm. On the walk that is round 23's level.
- **The remaining frames (Charleston).**
  - k29-32, 109-146 vertices: the raised left upper arm presses into the middle of both strands (bones 03). The vertices
    lie a median 1.2-1.4 cm under the sleeve's surface, deepest 5.7.
  - k64, 108 vertices: the upper arm meets strand1's first link beside the head. That link hangs from the kinematic
    root, so its probes can only bend the strand away about the scalp.
  - No projection render was made.

### The zipper flips

A one-particle flap model (`hairsim_col` solver) on the round-23 bake, with the zippers' profile colliders. Swing is
mean / max deg; "flips" are frames where the direction changes by more than 30 deg in one frame (in the boot's frame).

| Charleston | 3 passes | 16 passes |
|---|---|---|
| zipper_l, round-23 trinket (9.8 deg, 60 Hz) | 9.6 / 64, flips k68-69, largest 61 | 9.9 / 91, flips k68-69, largest 90 (render: 91 at k68) |
| zipper_r | 10.0 / 52, flips k38-39, 43-44, largest 47 | 10.2 / 71, same frames, largest 68 (render: 71 at k38, 38 at k43) |
| zipper_l, round-22 trinket (25 deg, 8 Hz) | 21.3 / 80, 13 flips, largest 61 | the same frames, largest 68 |
| teddy_bear_zipper_body, round 23 | 7.7 / 9, none | 7.7 / 9, none |

- **Cause.** The flips come from the contacts: with the colliders off, none of these frames changes more than 22 deg.
  The 16 passes did not create them; they made them larger (90 against 61 deg) by pushing the flap fully out within one
  step.
- **Back to 3 passes.** The model predicts the round-23 zipper with the round-22 pass count: the same 2-4 frames at up
  to 61 / 47 deg. Round 22 had 13 / 23 such frames.
- **The trinket rule stays.** No change of the limit removes a contact flip, so the model shows no trinket fix.
- **Walk.** No flips in any row.

Every collided non-hair part of Phase, 3 passes (rounds 22 and 24) against 16 (round 23), round-23 bake, today's
behaviours. Each cell is swing mean / max (deg), the largest one-frame turn, and the frames turning more than 30 deg; a
chain gives its worst segment.

| Charleston | 3 passes | 16 passes |
|---|---|---|
| zipper_l / zipper_r | 9.7 / 64, 61, k68-69 / 10.0 / 52, 47, k38-39 43-44 | 10.0 / 91, 90, same / 10.3 / 71, 68, same |
| teddy_bear_zipper_body | 7.7 / 9, 17, none | the same |
| teddy_bear arms and legs (4 flaps) | 15.9-16.4 / 25, 21-28, none | the same |
| necklass_long | 6.1 / 14, 7, none | the same |
| teddy_bear_tail_01 (hanging_cord chain) | 39.5 / 73, 68, 9 frames (k30-97) | 37.6 / 71, 68, 7 frames |

- **On the walk** no part turns more than 30 deg at either pass count. The tail's worst turn is 21 deg against 16.
- **3 passes against 16.** The zippers' flips stay on the same frames and get smaller. The bear's limbs, its zipper
  body and the necklace do not change. The tail turns fast on 9 frames against 7 and swings 2 deg more.

### Probes that start inside the upper arm (reference pose)

In the reference pose (the cached fit's bones), these probes overlap the left upper arm's capsule at their mesh
radius. At the chain radius of 1.5 cm every one of them is clear.

| Probe | Distance from the capsule's surface | Clearance at the mesh radius |
|---|---|---|
| strand1 link 2 | 4.25 cm | -6.47 (10.72 cm) |
| strand1 link 3 | 4.82 cm | -5.51 (10.33 cm) |
| strand1 link 4 | 9.17 cm | -0.31 (9.48 cm) |
| strand2 link 3, first probe | 9.30 cm | -2.16 (11.46 cm) |

The solver pushes them out on the first step in that pose. What that does was measured in the model, with the pose
held for 90 frames at 30 fps. The table gives the strands' offset from their animated pose over the last 30 frames
(cm, joints 02 / 03 / 04 / tail) and the hair mesh under the sleeve.

| Hold | Round 22 | Built (mesh radii) | Radii capped at the reference clearance less 2 cm, floor 1.5 |
|---|---|---|---|
| Reference pose: strand1 offset | 0.8 / 1.6 / 1.8 / 2.5 | 4.1 / 8.8 / 7.8 / 6.8 | 1.6 / 2.7 / 2.6 / 3.1 |
| Reference pose: strand2 offset | 0.5 / 1.5 / 1.3 / 1.6 | 1.2 / 3.3 / 3.0 / 1.6 | 1.1 / 2.4 / 2.1 / 2.2 |
| Reference pose: mesh under the sleeve | 2.11 %, 266 vertices, 5.3 cm deep | 0.22 %, 27 vertices, 1.7 cm | 2.41 %, 314, 6.3 cm |
| Reference pose: head / torso mesh share | 14.90 / 4.37 % | 12.59 / 2.86 % | 15.50 / 5.13 % |
| Reference pose: first-frame moves (cm) | 0.5, 0.6, 0.5 | 6.6, 3.3, 2.8, 4.5, 3.5, 4.9, settled by frame 22 | 0.7, 0.9, 0.8 |
| Walk's first frame: strand1 offset | 0.8 / 2.0 / 2.7 / 4.2 | 1.0 / 2.0 / 2.2 / 3.8 | 1.8 / 3.7 / 4.6 / 5.5 |
| Walk's first frame: mesh under the sleeve | 0.02 % | 0.00 % | 0.03 % |

| What the cap costs (takes) | Built | Capped |
|---|---|---|
| Charleston: mesh share / frames > 100 vertices | 0.17 % / 5 | 0.99 % / 53 |
| Walk: mesh share / frames > 100 vertices | 0.07 % / 0 | 0.37 % / 7 |

- **The overlap is a real intersection, not an authored contact.** In the reference pose round 22 leaves 266 hair
  vertices inside the sleeve, up to 5.3 cm deep. They are skinned to hair_strand1_03 (129), hair_strand1_02 (109) and
  hair_strand2_03 (23): exactly the links of the overlapping probes. The probes push that hair out: 27 vertices are
  left. The cap puts it back (314) and gives up most of the takes' gain.
- **What it costs.** The first time the pose is met, the strands move out over about 0.3 s, up to 6.6 cm in the first
  frame, then hold 4 to 9 cm off the animated pose, clear of the sleeve. In the walk's standing first frame (arm 41 deg
  from the body against the reference pose's 31.5) the probes are clear, and the strands sit as in round 22.
- **Built: no cap.** The mesh radius stays. The settle at a first contact is the one open cost, and only a render can
  show whether it reads as a pop.

### Checking a build in the editor

The dense build adds these to the checks above:

- **The build log.**
  - Each `KHAIDYN dense` line reads `"solver": "MT_DenseSolver"` and `"why": null`.
  - `joint_props` holds AngleLimitStrength 3.963 / 3.963 / 4.937 / 5.766 Hz for joints 1-4.
  - A first-link probe adds Radius 8.04 (strand1) and AngleLimitStrength 3.963.
- **The KHAIDYN report.**
  - Probe setters are 5 x probes. `joint_setters` is 4 per strand, with `solver` `MT_DenseSolver`.
  - `solvers.MT_DenseSolver` reads:
    - NumIterations 4 and NumConstraintSubIterations 4;
    - 17 colliders, the union of both strands' `collides_with`;
    - one step, `StepDense`, keyed to `root` / `MT_DenseSolver`, with exec_in `StepSolver`, exec_out `DnSaveSet_...`
      and alpha `AlphaGet`;
    - witness `bKinematicSpeedResetTriggered`, `bPositionResetTriggered`, `bTeleportDetected`.
  - `solvers.MT_PhaseDynamicsSolver` (the hero's solver component, `dyn_hero`) reads NumIterations 1 and
    NumConstraintSubIterations 3, with the same three witness flags.
- **The manifest.** It must carry `solvers`, and `dyn_gate.build_problems` must be [].
- **A cheap check in the editor.** At DynamicsAlpha 1, scrub the Charleston to k30 and k41.
  - At k30 the left upper arm should lie against the strands' surface, not inside it.
  - At k41 strand1 should bend less than about 60 deg at hair_strand1_02 (round 23: 103).
  - Then check the walk at k70: the strands should still swing, not hang as one stiff piece.

## What stays unfixed

- **Swing on the walk.** The four outer iterations stiffen the free strand (see the conversion above). The stock
  alternative, parents three times heavier per joint, restores it but costs contact and turns.
- **Wide mesh sheets.** The probes now carry the sheet's radius against the limbs. The joints, which also meet the
  head and torso, stay at the centre line's 1.5 cm, so the sheet's edge can still cross an arm near a joint.
- **The bake.** The animated strands lie inside the head and torso. The probes leave those shapes alone, so the bone
  segments there stay as deep as today's.

## Round 25: the strands cross over each other (2026-12-05)

An animator saw Phase's hair "sort of cross over on itself internally" and suggested holding neighbouring clumps
together softly with spring constraints, while still letting them move on their own.

### Measured on the round-24 renders (head frame, against the reference arrangement)

The crossing is between the two strands, not inside either one. Neither strand folds through itself: the largest
joint bend is 63 deg (strand1) and 53 deg (strand2) on the Charleston, far below the angle a fold needs.

| | Reference | Charleston (w24) | Walk (w24) |
|---|---|---|---|
| Closest approach of the strands' centre lines | 11.8 cm | 0.0 cm | 11.4 cm |
| Link volumes (centre line plus link radius) | overlap 5.9 | overlap 22.2 | overlap 6.9 |
| Frames with centre lines under 3 cm (through each other) | 0 | 21 (k61-67, 92, 97-109) | 0 |
| Frames turned more than 90 deg about each other (swapped sides) | 0 | 29 (k54-56, 61-67, 85-92, 96-99, 104-110), worst 179.8 deg | 0, worst 25.5 deg |

The swaps happen in the lower half of the strands, toward the tips. The turn is measured about the pair's mean
tangent, from the reference side, so the pair swinging as one piece does not count as a swap. Contact sheet:
`captures/hair-links/charleston_worst_crossing_frames.png` (gitignored).

### The mechanism (Spawn Dynamics Constraint, Soft)

- **The node.** `RigUnit_SpawnDynamicsConstraint` (RigDynamicsConstraintExecution.h:20-89). It runs in Construction
  only (cpp:48-52) and appends its component to the keyed solver's constraints (cpp:76-79).
- **Target distance.** For a Soft constraint this is the two particles' animated distance, refreshed every update and
  scaled by LengthMultiplier plus ExtraLength (RigParticleSimulation.h:535-559, RigDynamicsSolver.cpp:715-727). So
  the link keeps the arrangement the animation gives and adds no rest pose of its own.
- **Strength.** In acceleration mode Strength is a mass-free frequency: compliance is (w_a + w_b) / W^2 (h:552-558).
- **Same solver.** Both particles must be on the solver the constraint is added to. A key that does not resolve is
  skipped without a word (RigDynamicsSolver.cpp:61-71, 486-492). So links join dense chains only, and the rig refuses
  any other link.

### The rule (dyn_dense.link_pairs / neighbour_links; the profile's colliders.chain_links)

- **Candidates.** Each simulated joint of either chain is paired with the other chain's simulated joint nearest it in
  the reference pose (the rungs). Each two consecutive rungs also give their two diagonals.
- **Only where they touch.** A candidate is kept only when its own joints' volumes touch: the link volumes of the
  segments meeting at one joint and those meeting at the other are within `LINK_GAP_CM` (0 cm) of each other in the
  reference pose. Two chains are neighbours when at least one pair is kept.
- **Why.** Two chains that touch only near their roots are linked only there. Two 20 cm chains at right angles from
  one root get the single pair 1-1, not tip-to-tip springs 28 cm apart across open space. A short chain beside a long
  one is linked to the joints beside it, not to the long chain's far tip.
- **Why diagonals.** Rungs alone keep the distance but let the pair rotate around each other, and the swaps stayed.
- **The roots.** Kinematic roots are never linked.
- **Phase's links.** Nine pairs: 1-1, 1-2, 2-2, 2-3, 3-2, 3-3, 3-4, 4-3, 4-4. Every candidate touches; her strands
  overlap all along (closest approach -5.88 cm).
- **The first rule.** It paired joints by share of length and linked the whole length on any contact. For Phase it
  gave 1-3 where the nearest-joint rule gives 3-2.

### Offline model (both strands in one dense solver, round-24 model, matched to the w24 render)

| Charleston | Swaps | Through (< 3 cm) | Closest centre lines | Under the sleeve | Deepest | Strand1 tip travel | Tips' relative motion | Turns > 30 deg/frame (s1+s2) |
|---|---|---|---|---|---|---|---|---|
| no links | 30 | 22 | 0.0 cm | 0.16 % | 6.09 cm | 21.2 cm | 20.9 cm | 3+1 |
| Phase's links, 3 Hz, damping ratio 1 | 10 | 0 | 4.5 cm | 0.10 % | 4.29 cm | 19.8 cm | 15.0 cm | 4+0 |
| particle contact only (engine radii) | 12 | 0 | 10.2 cm | 0.22 % | 6.82 cm | 24.0 cm | 26.2 cm | 8+2 (4 over 40) |
| links + particle contact | 5 | 0 | 10.1 cm | 0.12 % | 4.59 cm | 19.6 cm | 15.0 cm | 2+0 |
| particle contact, 1.5 cm spheres | 30 | 21 | 0.1 cm | 0.16 % | 6.09 cm | 21.1 cm | 21.2 cm | 3+1 |
| links + contact, 1.5 cm spheres | 10 | 0 | 4.5 cm | 0.10 % | 4.29 cm | 19.8 cm | 15.0 cm | 4+0 |

- **Free motion.** With no collisions the links keep about 84 % of the strands' relative tip motion (6.8 to 5.7 cm).
- **The walk.** With the links: 0 swaps, hair under the sleeve 0.04 %, strand1 tip travel 4.3 to 4.0 cm.
- **Range of values.** In earlier tests on the first rule's links, stiffer links (4 to 6 Hz) or a damping ratio of 2
  cut swaps to 7 or 8. 3 Hz is the top of the 1 to 3 Hz range the animator's "softly" allows.
- **Remaining swaps.** About 10 swap frames remain at 3 Hz (k54, 61-67, 85, 86). They are where the arm pushes
  through the pair, so the strands turn together rather than through each other.

### Particle contact (modelled, not built)

- **The engine.** `HierarchyEnableDynamicsCollisionWithParticle` runs in Construction only. It adds a particle to
  another's `CollisionParticles` (RigDynamicsParticleExecution.cpp:174-189). The solver keeps each pair once
  (RigDynamicsSolver.cpp:422-443).
- **The solve.** Each pass pushes two overlapping spheres apart to the sum of their radii, by inverse mass, and never
  pulls them together (RigParticleSimulation.cpp:921-950). It runs after hard constraints and before the collider
  contacts (cpp:1203-1218).
- **The radius.** The sphere is the particle's one Radius, the same one it uses against the limbs. On the dense
  solver the probes carry their link's mesh radius (8 to 12 cm), so the strands' probes push each other apart even
  in the reference arrangement.
- **Contact alone.** It stops the strands passing through each other, but whips them: the tips move further, 8+2
  frames turn more than 30 deg, and hair under the sleeve rises to 0.22 % from 0.16 %.
- **Contact on top of the links.** Swaps fall from 10 to 5, at a cost: hair under the sleeve rises 0.10 to 0.12 %,
  and the deepest point 4.29 to 4.59 cm.
- **Small spheres.** At the joints' 1.5 cm radius, contact does nothing: the particles pass between each other.
- **Verdict.** Not added. The links do what the animator asked; contact is a possible next step for the arm-driven
  frames, to be judged on a render.

### Gate and build record

- **Expected record.** `dyn_dense.expected_record` carries `links`. Each link has its pins, its Owner pin (the parent
  joint helper Null) and its own component name.
- **Found by struct.** `dynamics_rig.report` finds every Spawn Dynamics Constraint node and every constraint setter
  by its struct, not by what it is linked to. Each one belongs to the solver whose spawn feeds its solver key.
- **What the record carries.** For each link (`dyn_dense.link_record` with the graph's facts):
  - its exec chain back to the Construction event;
  - the chains spawned before it;
  - the pins linked into its solver key;
  - any other pin of it a link drives;
  - whether its Owner element is a Null in the hierarchy.
- **Why these.** The engine registers a link only when the node runs in Construction. AddComponent must return a
  valid key on a real Owner element, and the solver key must resolve (RigDynamicsConstraintExecution.cpp:48-52, 58-79).
- **What fails the gate.** `record_problems` names:
  - a link that is lost, an extra link, or a wrong type, strength, damping, mode, length, key, Owner pin or name;
  - a link not on the Construction chain, or one that runs before SpawnDense or before either chain's spawner;
  - a solver key from anywhere but `SpawnDense.DynamicsSolverComponentKey`, or any driven pin;
  - a missing Owner element;
  - a physical pair built more than once, either way round, with every copy compared;
  - a link or constraint setter on any other solver, or any constraint setter at all.
- **Intake.** `collider_autofit.lost_chain_links` names a chain pair the old profile linked and a regeneration does
  not, while both chains are still dense, and hero_intake refuses it. A pair lost with its chain is left to the gate
  that names that removal: the parts change, or `lost_link_radii`.
- **Bodies without links.** A profile without `chain_links` authors nothing new and records nothing new. Aurora,
  Grux and Khaimera are unchanged in graph and record. Their build manifests still go stale, because they hash
  dynamics_rig.py, collider_autofit.py and dyn_dense.py.

### Not verified in the editor

- **Enum literal.** That the pin takes 'Soft' as its default value string. The rig reads it back and stops if it did
  not take.
- **Order of the soft solve.** Links are solved before cones and collisions in each pass, so a collision can undo
  part of a link's correction within a step. The model solves them in the same order.
- **Registered count.** Whether the debugged instance's hierarchy is reachable from a build session. If it is,
  `bp.get_debugged_control_rig().get_hierarchy().get_all_component_keys()` (ControlRigBlueprintLegacy.h:148-149,
  RigHierarchy.h:957-958) should list one `MT_DenseLink_*` component per link.
- **Model scale.** All numbers above are from the offline model, not a render.

## Round 25, second pass: the links on the current arm motion (2026-12-05)

### What the w25 render showed

The w25 render was built with the nine links: Soft, 3 Hz, and the build record and gate are clean.

| Charleston | w24 render | predicted | w25 render |
|---|---|---|---|
| Swap frames | 29 | 10 | 23 |
| Through frames | 21 | 0 | 3 |
| Closest centre lines | 0.01 cm | 4.5 cm | 0.62 cm |
| Relative tip motion | 20.8 cm | 15.0 cm | 14.3 cm |
| Hair under the sleeve | 0.156 % | 0.10 % | 0.110 % |

### Why the prediction missed: the arm motion changed under it

- **The model's input.** The model drives the strands from the no-dynamics render's samples
  (`cmu93_r2_93_03_review_nodyn`), and that render supplies the limbs too.
- **It was re-rendered.** It was re-rendered for w25 after the prediction was made: samples at 14:28, the prediction
  at 13:11. Its left hand now runs up to 17.9 cm from where w24's did. Its head did not move (0.55 cm).
- **The w24 arms still give the old answer.** Re-run on the w24 render's limbs, with the hair taken from the bake on
  that head, the model gives the old answer (10 swap frames).
- **The w25 arms give the render.** Re-run on the current samples, it gives 23 swap frames, the same 23 frames the
  w25 render has. It also gives 2 through frames (97, 98; the render has 97, 98, 106), relative tip motion 14.6 cm
  (render 14.3), and hair under the sleeve 0.11 % (render 0.110 %).
- **No model fault.** No solver or collider change was needed to calibrate.
- **Why nine links failed.** On the new arm motion the hand and upper arm push through the pair at k54-67, 85-87,
  96-98 and 104-110. There the nine links sit 5 to 15 cm shorter than their targets: the arm crushes them, and at 3 Hz
  they are too weak to hold. Distance links carry no side, so once the pair has turned they hold the new arrangement
  as readily as the old one.

### Candidates (calibrated model, Charleston, current arm motion)

| | Swap frames | Through | Relative tip motion | Turns > 30 / > 40 deg a frame (s1+s2) | Under the sleeve | Strand2 tail, frames 0-9 max |
|---|---|---|---|---|---|---|
| no links | 28 | 17 | 20.7 cm | 8+1 / 0 | 0.17 % | 4.9 cm |
| nine links, 3 Hz (w25) | 23 | 2 | 14.6 cm | 3+0 / 0 | 0.11 % | 8.3 cm |
| nine, 4 Hz | 12 | 0 | 13.6 cm | 4+1 / 0 | | 9.0 cm |
| nine, 5 Hz | 4 | 0 | 12.7 cm | 4+1 / 0 | 0.08 % | 9.6 cm |
| nine, 8 Hz | 8 | 0 | 13.0 cm | 5+1 / 1 | | 10.3 cm |
| nine, 3 Hz, damping ratio 2 | 9 | 0 | 14.4 cm | 1+0 / 0 | | 7.6 cm |
| nine + each joint to the other strand's root, 3 Hz | 21 | 3 | 15.0 cm | 2+0 / 0 | | 8.6 cm |
| all 16 joint pairs, 3 Hz | 5 | 0 | 13.3 cm | 3+1 / 0 | 0.09 % | 9.2 cm |
| **every touching joint pair (14), 3 Hz** | **5** | **0** | **13.6 cm** | **4+1 / 0** | **0.09 %** | **9.2 cm** |
| touching pairs, 2 Hz | 22 | 9 | 14.8 cm | 3+0 / 0 | 0.12 % | 8.1 cm |
| touching pairs, 4 Hz | 6 | 0 | 13.1 cm | 4+1 / 0 | 0.08 % | 9.9 cm |
| touching pairs, 3 Hz, damping ratio 0.8 | 12 | 0 | 14.1 cm | 3+1 / 0 | | 9.5 cm |
| touching pairs, 3 Hz, damping ratio 1.5 | 3 | 0 | 12.8 cm | 2+1 / 0 | | 8.7 cm |
| particle contact only | 19 | 0 | 31.2 cm | 9+1 / 1 | | 9.7 cm |
| nine + particle contact | 3 | 0 | 14.5 cm | 3+1 / 1 | 0.14 % | 6.9 cm (joint 02: 5.4) |

- **Remaining swaps.** With every touching pair at 3 Hz, the swaps left are k57, 86 and 96-98: the hand at 96-99 is
  inside the pair.
- **The walk.** No candidate changes the walk: 0 swap frames, hair under the sleeve 0.04 %, relative tip motion 1.9 cm.
- **The model is sensitive here.** Swap counts do not fall steadily with strength (nine links: 23, 12, 4 and 8 at 3,
  4, 5 and 8 Hz). Read single rows as plus or minus a few frames, and prefer a choice whose neighbours also do well:
  touching pairs at 3 to 4 Hz and damping ratio 1 to 1.5 give 3 to 6.
- **Roots carry little side information.** Links to the other strand's kinematic root barely help (21). Near the
  root, a turn of the pair changes distances to the roots by only a few percent.

### Particle contact

- **One radius.** The contact sphere is the particle's one Radius. `FParticleCollider` holds a single `Radius`
  (RigParticleSimulation.h:159-163), set from the particle's Radius property (h:626). Contact with another particle
  uses it (RigParticleSimulation.cpp:921-950), and so does contact with the limb capsules (cpp:637).
- **What that forces.** On the dense solver the probes' Radius is their link's mesh radius (8 to 12 cm), so contact
  pushes the strands apart in their own reference arrangement, which overlaps by 5.9 cm. A small contact radius would
  need particles of their own: more helper particles riding the strands, at that radius, with `bCollideWithColliders`
  false (cpp:715). That is a new particle set, not the smallest change.
- **With the nine links.** Contact on top gives 3 swap frames, but hair under the sleeve is 0.14 % and one turn goes
  over 40 deg. It also pulls strand2's joint 02 off its hold by 5.4 cm.

### Chosen: link every joint pair whose own volumes touch (dyn_dense.link_pairs)

- **The rule.** No rung and diagonal candidates any more. Every pair of simulated joints, one of each chain, is
  linked when the link volumes of the segments meeting at the two joints touch in the reference pose.
- **Why.** Every joint is braced to the other strand's joints beside, above and below it, so the pair cannot turn
  about itself without stretching or crushing some link.
- **What stays the same.** Chains at right angles from one root are still linked only at 1-1, and a short chain only
  along the span it touches. The strength stays at 3 Hz, damping ratio 1.
- **Phase.** 14 pairs: every pair except 1-4 and 4-1.
- **What does not change.** The profile block, the rig authoring, the build record and the gate are unchanged in
  form. `chain_links` simply lists 14 pairs, the rig authors 14 links, and the gate expects 14.

### Strand2's tail offset at frame 0, and the k60 turn

- **The tail offset.** Strand2's tail at Charleston frame 0 was 1.81 cm off its bake on w24 and is 5.12 cm on w25.
  It is strand2 pulled into strand1's sag. Strand1 hangs 5 to 11 cm off its bake over the first frames: its first
  link is 30 cm. The links hold the animated distance, so strand2 follows.
  - In the model, strand2's tail offset grows over frames 0-9 to strand1's size and turns to strand1's direction
    (cosine 0.23 to 0.82 with the nine links; with none, unrelated and 0.2 to 4.9 cm).
  - Every candidate that cuts swaps couples the strands more. Touching pairs at 3 Hz take the frames 0-9 maximum
    from 8.3 to 9.2 cm in the model. Expect about 1 cm more on the render: worse, not better.
  - The model starts each take at rest with no pre-roll, so its frame-0 value (1.1 to 1.4 cm) does not read the
    render's 5.12 cm directly.
- **The k60 turn.** Strand1's tail turns 40 deg in one frame at k60 on w25. The left upper arm sweeps through
  strand1 at k59-60; w25's raised arm reaches it, w24's did not. Without links the model has 8 frames over 30 deg on
  strand1.
  - The model reads that frame a few degrees low: 0 frames over 40 deg with either link set, against the render's
    40.0 deg.
  - Touching pairs leave the over-30 count about where it was (4+1 against 3+0). The k60 frame is expected to stay
    near 40 deg.

### Editor steps

1. Rebuild Phase's rig with `dynamics_graph.py --hero ParagonPhase`, run from PowerShell.
2. Check the build record: `solvers.MT_DenseSolver.links` should list 14 links, and `dyn_gate.build_problems` should
   be [].
3. Render the Charleston and walk reviews.
4. Measure them against the w25 render: swap and through frames, sleeve share, relative tip motion, turns, and the
   frame-0 hold offsets.

## Round 26: contact keeps the strands apart, the springs only draw them back (2026-12-05)

The 14-link render (w25b) failed on look: the inner-hair links were too strong and added too much structure. The
numbers agree. The links cut swaps from 29 to 5 and through frames from 21 to 0, but the two strands moved as one.

| Charleston render | w24 (no links) | w25 (9 links, 3 Hz) | w25b (14 links, 3 Hz) |
|---|---|---|---|
| tip velocity correlation, world / head frame | 0.59 / 0.69 | 0.82 / 0.86 | 0.80 / 0.84 |
| tip separation in the head frame | 25.8 ± 12.9 cm | 17.8 ± 4.2 cm | 19.0 ± 3.3 cm |
| relative / common tip motion | 1.09 | 0.66 | 0.67 |
| swap / through frames | 29 / 21 | 23 / 3 | 5 / 0 |
| strand2 start offset | 1.81 cm | 5.12 cm | 6.24 cm |
| strand1 sharpest bend | 63 deg | 63 deg | 71 deg |

### The model's independence scorecard

- **Definitions.** These are the render measure's own (`measure_b.independence`, `measure.motion`), applied to model
  output:
  - correlation of the two tip velocities, world and head frame;
  - mean and spread of the tip separation in the head frame;
  - relative over common tip motion;
  - each strand's start offset at frame 0 and its frames 0-9 maximum;
  - the sharpest bend on each strand.
- **Pre-roll.** The model now runs a 1.5 s pre-roll holding frame 0, as the review renders do (`mocap_review.PREROLL_S`).
  - Without it, the start offsets read 0.2 to 1.4 cm.
  - With it, they match the renders to 0.1 cm.
- **Calibration, Charleston.** The values are model / render.

| | no links | 9 links, 3 Hz | 14 links, 3 Hz |
|---|---|---|---|
| swaps | 28 / 29 | 23 / 23 | 4 / 5 |
| through | 17 / 21 | 2 / 3 | 0 / 0 |
| correlation, world / head | 0.57 / 0.67 against 0.59 / 0.69 | 0.82 / 0.87 against 0.82 / 0.86 | 0.80 / 0.84 against 0.80 / 0.84 |
| separation spread | 13.6 / 12.9 | 3.9 / 4.2 | 3.3 / 3.3 |
| relative / common | 1.08 / 1.09 | 0.68 / 0.66 | 0.66 / 0.67 |
| strand2 start offset | 1.8 / 1.8 | 5.1 / 5.1 | 6.3 / 6.2 |
| strand1 sharpest bend | 68 / 63 | 63 / 63 | 71 / 71 |

The one clear miss is strand2's sharpest bend with 9 links: 69 in the model against 62 on the render.

### What the engine offers (Spawn Dynamics Constraint)

- **No one-sided or slack spring.** `ERigParticleSimulationConstraintType` has two values, Hard and Soft
  (RigParticleSimulation.h:35-42). Both pull toward the target distance from either side:
  - SolveHardDistanceConstraint, RigParticleSimulation.cpp:347-393;
  - SolveSoftDistanceConstraint, XPBD, cpp:396-444.
- **No dead zone.** The target is the animated distance × LengthMultiplier + ExtraLength (h:545). Those pins only move
  the target. They give no band in which the spring is idle.
- **ExtraDamping.** It is added to 2·ratio·W (h:558). With Strength 0 the constraint is a pure damper along the link
  (h:546-551 keeps it valid). A damper still couples the two velocities.
- **Particle contact is one-sided.** SolveParticleToParticleContact pushes apart to the sum of the radii and never
  pulls (cpp:921-950).
  - It runs after the hard constraints and before the collider contacts (cpp:1203-1218).
  - A particle has one Radius, used against limbs too (cpp:926, h:159-163). Hence the contact needs particles of its
    own.
  - `bCollideWithColliders` false skips the collider contacts (cpp:715). Its setter is
    `HierarchySetDynamicsParticleCollideWithColliders` (RigDynamicsParticleExecution.cpp:383-396).
- **Enabling contact.** Enable Dynamics Collision With Particle only adds the other key to the particle's list. It
  runs in Construction only and only on a spawned particle (RigDynamicsParticleExecution.cpp:174-195).
  - The solver resolves the pairs among its own particles when it instantiates them.
  - It keeps each pair once, and drops one it cannot find without a word (RigDynamicsSolver.cpp:427-443).

### The frontier (calibrated model, Charleston)

Through means centre lines within 3 cm. Contact helpers: per segment, one per 7 cm, mass 0.25 × the joint's.

| design | swap | thru | corr world / head | sep (cm) | rel/common | s2 start | s1 / s2 bend |
|---|---|---|---|---|---|---|---|
| none | 28 | 17 | 0.57 / 0.67 | 25.1 ± 13.6 | 1.08 | 1.8 | 68 / 54 |
| 14 links 3 Hz (w25b) | 4 | 0 | 0.80 / 0.84 | 18.9 ± 3.3 | 0.66 | 6.3 | 71 / 54 |
| **fewer links** | | | | | | | |
| roots 1-1, 3 or 8 Hz | 28 | 17 | 0.56 / 0.67 | 25.1 ± 13.4 | 1.08 | 1.8 | 69-74 / 54 |
| root row (1-1, 1-2, 2-1) 3 Hz | 27 | 15 | 0.58 / 0.68 | 25.2 ± 12.2 | 1.08 | 1.9 | 68 / 58 |
| one per row (diagonal) 3 Hz | 17 | 2 | 0.78 / 0.84 | 21.7 ± 5.8 | 0.91 | 2.9 | 70 / 62 |
| one per row 1 Hz | 30 | 20 | 0.68 / 0.74 | 23.6 ± 12.4 | 1.06 | 2.1 | 67 / 52 |
| root + mid (1-1, 2-2) 3 Hz | 27 | 19 | 0.59 / 0.71 | 23.8 ± 12.7 | 1.01 | 1.8 | 65 / 54 |
| tips (3-3, 4-4) 3 Hz | 18 | 2 | 0.77 / 0.83 | 22.0 ± 6.0 | 0.96 | 3.1 | 72 / 61 |
| **lower strength / damping, 14 links** | | | | | | | |
| 1 Hz | 22 | 21 | 0.71 / 0.79 | 21.0 ± 10.1 | 0.94 | 2.8 | 65 / 49 |
| 1.5 Hz | 21 | 15 | 0.75 / 0.82 | 18.8 ± 7.8 | 0.81 | 3.8 | 62 / 48 |
| 3 Hz, ratio 0.3 | 18 | 0 | 0.69 / 0.78 | 21.2 ± 5.5 | 0.92 | 6.8 | 66 / 46 |
| 9 links 2 Hz | 24 | 17 | 0.78 / 0.84 | 18.3 ± 6.9 | 0.77 | 3.9 | 63 / 56 |
| **taper root to tip, 14 links** | | | | | | | |
| 3 / 2 / 1 / 0.5 Hz | 24 | 20 | 0.68 / 0.76 | 23.3 ± 11.3 | 1.03 | 2.1 | 67 / 51 |
| 4 / 2 / 0.5 / 0 Hz | 26 | 14 | 0.62 / 0.72 | 24.2 ± 12.3 | 1.06 | 1.8 | 68 / 53 |
| 0.5 / 1 / 2 / 3 Hz (tips strong) | 17 | 2 | 0.80 / 0.85 | 19.3 ± 5.0 | 0.82 | 6.2 | 66 / 46 |
| **longer target (bilateral push apart), 14 links** | | | | | | | |
| 1 Hz, LengthMultiplier 1.2 | 27 | 11 | 0.66 / 0.74 | 24.3 ± 10.9 | 1.04 | 1.7 | 63 / 55 |
| 1 Hz, LengthMultiplier 1.5 | 16 | 0 | 0.34 / 0.47 | 38.3 ± 7.9 | 1.87 | 2.4 | **142** / 53 |
| 0.5 Hz, ExtraLength 10 cm | 25 | 17 | 0.60 / 0.65 | 26.3 ± 14.4 | 1.20 | 1.6 | 62 / 50 |
| **damper only (Strength 0), 14 links** | | | | | | | |
| ExtraDamping 8 | 24 | 16 | 0.60 / 0.63 | 25.9 ± 14.8 | 1.22 | 1.7 | 66 / 49 |
| **contact** | | | | | | | |
| joints and probes, their own radii (8-12 cm) | 17 | 0 | 0.36 / 0.42 | 37.0 ± 12.1 | 1.57 | 1.2 | **165** / 58 |
| joints only, 1.5 cm | 28 | 17 | identical to none | | | | |
| helpers 3.5 cm, no springs | 22 | 0 | 0.41 / 0.54 | 30.8 ± 13.5 | 1.43 | 1.8 | **103** / 56 |
| **helpers 3.5 cm + 14 links 0.6 Hz, ratio 1.5 (chosen)** | **15** | **0** | **0.63 / 0.70** | **25.1 ± 12.5** | **1.04** | **2.0** | **67 / 66** |

Reading the table:

- **Every spring design trades crossings for independence on one line.**
  - Each that gets through frames to 0 or 2 lifts the correlation to 0.69-0.80 and cuts the spread to 5-6 cm.
  - The one exception is LengthMultiplier 1.5. It pushes the strands 38 cm apart and folds strand1 to 142 deg.
  - Each that keeps the correlation under 0.70 leaves 11-20 through frames.
  - Springs cannot hold strands apart without holding them together.
- **Contact needs its own small particles.**
  - At the probes' radius it shoves the strands apart: 37 cm, with a 165 deg fold.
  - On the joints alone it never touches, since the crossings happen mid-segment.
- **Contact alone traps a strand.** With helpers of 3.5 cm and no springs, from k96 to k110 strand1 sits on the far
  side of strand2.
  - Tip spacing is 28-47 cm there, against 7-17 cm free, and strand1 bends to 103 deg.
  - Contact never pulls, so nothing brings it back.
  - Springs at 0.6 Hz do: the spacing is 6-15 cm over the same frames, and the separation mean returns to 25.1 cm.

### Chosen, and its neighbours

- **The design.** Contact helpers of 3.5 cm on every segment of both strands, one per 7 cm: [5, 3, 3, 2] on strand1
  and [2, 3, 4, 3] on strand2. Each helper collides with every helper of the other strand, 156 pairs. The 14
  touching-pair springs stay, at 0.6 Hz with damping ratio 1.5.
- **Neighbours, varying one setting at a time.** Every neighbour keeps through at 0. The correlation stays 0.60-0.64
  world and 0.68-0.72 head frame. The spread stays 11.6-13.4 cm and strand2's start offset 1.9-2.2 cm.

| neighbour | swap | corr world / head | sep spread | rel/common | s1 / s2 bend |
|---|---|---|---|---|---|
| 0.45 / 0.5 / 0.75 Hz | 16 / 15 / 17 | 0.60-0.64 / 0.68-0.72 | 13.4 / 13.2 / 11.6 | 1.10 / 1.09 / 1.01 | 66-68 / 64-69 |
| ratio 1 / 2 | 17 / 15 | 0.62-0.63 / 0.70 | 12.8 / 12.2 | 1.06 / 1.04 | 66-68 / 65-68 |
| radius 3 / 4 cm | 21 / 14 | 0.63-0.64 / 0.70 | 12.6 / 12.2 | 1.08 / 1.05 | 67 / 60-70 |
| spacing 5 / 6 / 8 / 9 cm | 15 / 14 / 14 / 15 | 0.62-0.63 / 0.70 | 12.5-12.9 | 1.04-1.06 | 67-68 / 66-69 |
| helper mass 0.15 / 0.35 | 15 / 16 | 0.61-0.64 / 0.69-0.71 | 12.2 / 12.8 | 1.04 / 1.07 | 67-68 / 65-68 |

- **Where it breaks.** Farther out it degrades:
  - helper mass 0.5: 31 swaps, relative/common 1.20 (trapping);
  - ratio 3: strand1 bends to 80 deg, with 5 turns over 40 deg a frame.
  - Around the first centre tried (0.5 Hz, ratio 1), ratio 0.7 and 0.4 Hz trapped (relative/common 1.17-1.37). That
    is why the springs sit at 0.6 Hz and ratio 1.5.
- **The walk** (model, no pre-roll velocity, so its start offsets do not read the render's). Every variant has 0 swap
  and 0 through frames. Correlation and separation are as without links.

### What it costs

- **Swaps.** 15 swap frames come back, against 5 on w25b. The strands go round each other instead of through.
- **Strand2's sharpest bend.** It is 66 deg, against 55 on w25b and 53 on w24.
- **Hair under the sleeve.** The model reads 0.19 %, against 0.09 % for w25b and 0.17 % without links in the model.
  - Expect the render about at w24's 0.16 %, not w25b's 0.10 %.
  - 3 frames go over 100 vertices in the model (none for w25b).
- **Build size.** 25 more helper particles, 25 cones, 4 or more setters per helper, and 156 contact nodes in
  Construction.

### Build (dyn_dense, dynamics_rig, collider_autofit)

- **Profile.** `colliders.chain_links` entries gain
  `'contact': {'radius_cm', 'helpers': {root: helpers per segment}}`, and the springs drop to 0.6 Hz with ratio 1.5.
  `neighbour_links` writes the contact block (`contact_counts`: one helper per 2 radii of segment).
- **Rig.** Contact helpers `<root>_MTdc<segment>_<k>` are Nulls under the segment's first joint, at
  `contact_share` = (k - 0.5) / n. Each one gets:
  - a cone (joint, helper, next joint) at the probes' 600 Hz, Angle 0;
  - a probe's properties with the contact radius, and `CollideWithColliders` false (`DnCProp<property>_<helper>`);
  - placement before each step like a probe.
  - After the springs, one `DnTouch_<helper>__<other>` node per pair, keys read back.
- **Record and gate.** The record counts `contact_helpers` and `contact_setters` per chain. On the dense solver it
  keeps `contacts` (`contact_record`: keys, Construction chain, spawned before, driven pins, both Nulls present) and
  `contact_props`. `contact_problems` names:
  - a pair lost, extra, or built twice either way round;
  - a pair the engine would not register;
  - a helper whose radius or collider flag is not the profile's.
  - Contact recorded on any other solver is refused.
- **Intake.** `lost_chain_links` also names a pair still linked whose contact a regeneration drops
  (`'a+b contact'`), and `hero_intake` refuses it.

### Predicted render (Charleston; model value, render expected within the calibration error above)

| scorecard line | prediction | w25b |
|---|---|---|
| tip velocity correlation, world / head | 0.63 / 0.70 | 0.80 / 0.84 |
| tip separation in head frame | 25.1 ± 12.5 cm | 19.0 ± 3.3 cm |
| relative / common tip motion | 1.04 | 0.67 |
| swap frames | about 15 (neighbours 14-21) | 5 |
| through frames | 0 | 0 |
| min centre-line distance | about 5 cm | 6.1 cm |
| strand1 / strand2 start offset | 6.0 / 2.0 cm | 6.8 / 6.2 cm |
| strand1 / strand2 sharpest bend | about 67 / 66 deg | 71 / 55 deg |
| hair under the sleeve | about 0.16-0.19 % | 0.095 % |
| walk | unchanged: 0 swap, 0 through | same |

### Not verified

- **The contact is unrendered.** The springs' calibration is against three renders. The contact rests on the engine
  source above and the model only.
- **The model's contact order.** The model solves contact after the cones and before the collider contacts, as the
  engine does. Its skeletal pass is the calibrated one.
- **Cost of 156 contact pairs.** These are sphere-sphere tests over 16 passes a step. Not measured.
- **Whether a chain spawner turns the new Nulls into particles.** Probes under the same joints are spawned this way.
  Check the record's `contact_helpers` and the cones in the build.
- **What the gate cannot see.** It reads the graph, not the running solver.
  - A spawner exclude mask that left the helpers out would keep every Null and every contact node, and so every
    record (RigDynamicsExecutionHelpers.cpp:184-191). The probes share that gap.
  - Contact is a sphere test at the current positions, skipped for coincident centres (cpp:926-948), and the
    skeletal pass runs after it. A fast pair can still pass between samples.
- **The through measure.** Through is centre lines within 3 cm, while the strands' mesh radii are 8-12 cm. Zero
  through frames is not zero mesh overlap: the render must be looked at.
- **Unsampled ground.** The swap count is noisy (14-33 across settings). Only through frames and independence were
  steady across the sweep.

### Editor steps

1. Rebuild Phase's rig from PowerShell with `dynamics_graph.py --hero ParagonPhase`.
2. Check the build record:
   - `dense.hair_strand1_01.contact_helpers` is 13 and `hair_strand2_01` is 12;
   - `solvers.MT_DenseSolver.contacts` lists 156 pairs;
   - `contact_props` gives every helper Radius 3.5 and CollideWithColliders false;
   - 14 links are at 0.6 Hz;
   - `dyn_gate.build_problems` is [].
3. Render the Charleston and walk reviews.
4. Measure them with `measure_b.independence` against w24 and w25b. Check the correlation, the separation spread,
   the start offsets, swap and through frames, and the sleeve share.

## Round 28: the hands collide with the hair (2026-12-06)

- **What was seen.** On the Charleston, review frames 97-101, Phase's left hand runs up to ~4 cm into her hair.
- **Why.** The autofit gave every limb a collider but the hands none (`body_segments` stopped at the forearm). Nothing
  recorded that as a choice.
- **The fix.** Each hand gets a box (`collider_autofit.hand_box`; held props left out of its vertices). The box runs
  along the hand bone to its middle knuckle (`hand_tip`, stepping past a metacarpal that starts at the wrist, as on
  Aurora's left hand and both of Grux's). Its width is the widest axis of the palm's cross-section. Its thickness is
  perpendicular to both. Each side spans the 5th to 95th percentile of the hand's vertices along that axis, so the
  length reaches the fingertips, and each face gets the 1 cm margin. A capsule round a palm would be about as thick as
  the hand is wide, so the box stands in for it.
  - A hand the fit measured without a box (under 20 vertices) takes a capsule of its forearm's radius, and says so.
  - A hand with no middle finger gets no collider, and the reason names what the hierarchy has: no `middle` bone, or a
    middle metacarpal with nothing under it.
  - The two hands are not mirrored. Each keeps its own fit, and a difference over the symmetry tolerance is named in the
    reasons. Aurora's hands have different bone counts (21 and 16, from the metacarpals and the weapon socket), which
    is not evidence that their skin differs.
  - A box has no rest copy. A chain that rests against a hand box in the reference pose does not collide with it, and
    says so.
- **The gauges.** The clearance gate (`dyn_analyze.collider_clearance`) scores the same shapes it scored before: the
  hand-owned shapes are left out (`hand_owned`), as `swing_capsules` leaves them out. The hands get a row of their own,
  `hands`, marked `gated: False`, printed as "hands (not gated)" in the review report. Checked on the w28 and nodyn
  review samples of cmu07 r2 and cmu93 r2 with Phase's predicted profile: every gated row is identical to the one from
  the committed profile.
- **The intake keeps what other tools wrote.** A re-intake builds the profile from scratch. Under `secondary` it writes
  only `parts` and the override-set `behaviours`, so it dropped every block a tool writes later (Grux's `strap_cloth`
  and `cloth_falloff`: 200 values). `hero_intake_core.carry_tool_blocks` carries every other `secondary` block as it
  was, with any counted override into the block laid on top, and prints HERO_INTAKE_CARRIED. A test greps the scripts
  for writers under `secondary`, so a new tool's block cannot fall into the intake's own keys unnoticed.
- **Who collides with it.** A chain that reaches the forearm also collides with the hand. On the dense solver the probes
  meet the hands too (`dyn_dense.probe_bones`): they carry the strand's mesh radius, and the joints alone would let the
  hand into the sheet by about that much.
- **What did not change.** The hand is not a limb (`LIMBS`, `limb_bones`), so link counts, the gap and the soft links
  stay as they were. The retarget's arm clearance ignores the hand colliders (`mocap_retarget.swing_capsules`), and the
  hit reaction keeps its own hand body (the shape's role is `hand`, not `body`).
- **Offline estimate for Phase** (her mesh dump, the fit's rule; boxes with the margin): left 12.52 x 10.82 x 8.45 cm,
  right 12.47 x 10.82 x 8.45 cm, along a 6.8 cm hand-to-knuckle axis. The thumb stays in: with it, the palm is 4.65 cm
  thick, and 4.59 cm without it. It widens the palm (9.0 cm against 7.2 cm), but it is part of the hand. Aurora has no
  mesh dump, so her numbers wait for the intake.
- **First frames.** At the first simulated frame of each review sample (cmu07 r2 and cmu93 r2, w28 and nodyn), no
  chain point Phase collides with is inside a hand box. The closest is the teddy bear's tail against the right hand,
  14 to 24 cm away. Over the whole take, the hands' ungated row on the cmu93 w28 run reads -2.4 cm (hair_strand1, left
  hand, frame 96): the contact this round is about.
