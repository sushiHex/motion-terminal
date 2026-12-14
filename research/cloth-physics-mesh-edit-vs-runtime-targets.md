# Moving a legacy clothing asset's attach rows: asset edit vs runtime targets (UE 5.9)

Question (#90, ParagonGrux belt plate over the front loin cloth): can the attach rows of a legacy clothing asset
(`UClothingAssetCommon`, Chaos-simulated) be moved by editing the physics mesh's rest positions? Read in the 5.9
engine source; what only an engine run can confirm is marked.

## The asset edit is not sound

- Chaos reads `PhysicalMeshData` (positions, normals, indices, weight maps, tethers with stored rest lengths, bone
  data) straight from the asset (`ChaosClothingSimulationSkeletalMesh.cpp` 88-276). Tethers, inverse masses and the
  self-collision set would need recomputing (`ClothPhysicalMeshData.cpp` 96-274); LOD transition data and ray-tracing
  LOD-bias mappings are not rebuilt by `InvalidateFlaggedCachedData` (`ClothingAsset.cpp` 918, 748).
- The drawn cloth is rebuilt every frame from the simulation through `FMeshToMeshVertData` (barycentric + distance
  along the normal of a simulation triangle, `GpuSkinCacheComputeShader.usf` 277-357). With the mapping built on the
  authored simulation, a rigid move carries the drawn cloth along.
- But any rebuild of the skeletal mesh (a new derived-data key: `InvalidateDeriveDataCacheGUID`, the paint tool's
  `ApplyParameterMasks`, a reimport, a cook for another platform, a mesh-builder version) runs the mesh builder
  (`SkeletalMesh.cpp` 7085-7090), whose `FinalizeContext` re-binds the cloth (`SkeletalMeshBuilder.cpp` 859 ->
  `LODUtilities.cpp` 3567 -> `ClothingAsset.cpp` 651-656): the unmoved render mesh is re-embedded on the moved
  simulation mesh, so the drawn cloth no longer sits where the simulation is. On a cache hit the sections (with their
  mappings) come from the cache (`SkeletalMeshRenderData.cpp` 468-531), so a hand-patched mapping does not persist.
- Render vertices whose influences are all on kinematic particles (`0xFFFF`) or blended (`bSmoothTransition`) keep
  their own skin (`ClothingMeshUtils.cpp` 1161-1188), and the skin cache cannot add a morph to a cloth section
  ("Cloth and morph are mutually exclusive", `GPUSkinCache.cpp` 905-909).
- A sound asset edit would have to move the render cloth's source geometry (mesh description) by the same field and
  rebuild, per rung of any ladder.

## What is used instead: the solver's pre-solve event

`FPhysicsSolverEvents::AddPreAdvanceCallback` on the component's `FClothingSimulationSolver` is broadcast after the
cloth's skinning and `ApplyPreSimulationTransforms`, before the step (`ChaosClothingSimulationSolver.cpp` 2140-2188).
There the animation targets (where kinematic particles go, where max distance, backstop and anim drive are centred)
can be offset; the animation velocities (computed at 1881 from the unoffset targets) must be recomputed. Targets are in
component-to-world minus the solver's local-space location, scaled, no rotation (`ChaosClothingSimulationAccessoryMesh
.cpp` 94-100). A reset (`ResetStartPose`, 644-663) leaves particle, previous target and raw target equal, velocity 0.
The relative-velocity clamp (1884) is off by default (`p.ChaosCloth.Solver.MaxVelocity` 0). Only the targets move: the
constraints keep their authored rest data, so an offset should keep the piece's own lengths.

Linking: `FClothingSimulationSkeletalMesh` is `final` and its overrides are not exported; called through the derived
type they are devirtualised into direct calls that do not link (LNK1120). Call them through the base
`FClothingSimulationMesh` pointer (`Cloth->GetMesh()`); `GetAsset()` is inline.

Round-18 ladder (Grux, plate and garment turned together, 0-25 deg): the edge of the garment the plate hides is the
held attach row, so every leg depth as seen is a render vertex on that row; on the Charleston the raised knee comes 21-26
cm in front of the attach plane, and moving the corners forward puts them deeper into the thigh (4.66 -> 6.34 cm at
20 deg) while on the walk it takes them out (2.67 -> 1.26 at 25). Read by what the eye sees (plate front cells with cloth
further out, `cloth_belt.hidden`), the plate turned alone hides less behind the cloth than plate and garment turned
together at the same angle (the cloth comes forward with it): the plate is render-only, so one render per garment
set-up reads every plate angle (`cloth_belt.py --matrix`).

Round 19-20 (the plate through the garment on the Charleston): a cloth collision body behind the turned plate (four
capsules on the belt bone) made it worse, hidden share 17 -> 23 % mean. On the samples, whenever a hip flexes past
~33 deg the plate's lower half lies inside that thigh's cloth body (56 of 111 frames, up to 11 cm deep), so the garment
resting on the thigh is already in front of the plate; a body behind the plate cannot push it back into the thigh, and
no particle was ever inside one of its capsules: they only held the garment in front. The plate yields instead: per
frame the least angle at or above the turn that keeps its lower half 2 garment thicknesses off the thigh bodies,
drawn by blending two morph-set rungs 5 deg apart (`cloth_belt.yield_pose`, `UHeroDynamicsTools::
SetVertexOffsetWeights`). Read on the round-19 render (the plate is drawn only, so one render reads any rule; 2
thicknesses, facet margins and the drawn blend counted): 17.3 -> 1.3 % mean, hidden on 79 -> 32 of 111 frames, plate
25-63.9 deg, no frame short of its clearance; the walk 1.5 -> 1.15 %, 25-30.7 deg. Waits on an engine run: that weights set in the
Slate pre-tick reach the same MRQ frame (MRQ renders on `FCoreDelegates::OnEndFrame`, `MoviePipeline.cpp` 273/687;
`BeginRenderingViewFamily` sends end-of-frame updates first, `SceneRendering.cpp` 5416). Re-marking the component's
dynamic data dirty after the world tick re-sends its skinning and cloth render data that frame; it does not advance
the cloth (the provider copies the cached simulation, `SkeletalMeshComponentPhysics.cpp` 3849-3862). The clearance is
read on the blend actually drawn; each probe vertex is held to it less a facet margin (a face's interior can come
r - sqrt(r^2 - L^2/3) nearer a body of radius r than its corners, L its longest edge, here estimated as twice the
vertex's nearest-neighbour gap: the record holds the belt's vertices, not its triangles). The plate's shapes are morph
sets on LOD 0 non-cloth sections only (`SetVertexOffsets` skips a section with clothing data, and the GPU skin cache
takes no morph on a cloth section, `GPUSkinCache.cpp` 905-909): if the strap-cloth duplicate makes the plate's section
a cloth section, the flare and the yield are refused there (every position must find its vertex), not drawn wrong.

Implemented as `UHeroDynamicsTools::SetClothParticleOffsets` (`HeroClothParticleOffsets.cpp`); the rule and the
ladder in `Scripts/cloth_belt.py` (the plate turn). Waits on an engine run: that the callback fires every rendered
step on Grux, that no render vertex of Grux_APEX the moved particles carry keeps a skin share (the tool refuses if one
does), and what the ladder measures.

Round 15 (walk: "the front belt attachment ... has too hard of a tick forward and back"). Read on the round-14
renders: the walk's plate sat at 25 deg and jumped to 30.5 in one frame (5.5 deg/frame, 165 deg/s) on seven 1-3
frame episodes, one per step, falling back as fast; the Charleston moved up to 19.2 deg/frame. The cause is the rule:
the least clearing angle per frame floored at the turn's, a max() that moves exactly as fast as the thigh crosses the
2 cm band (clearance at 25 deg: 4.1 -> 2.1 -> 0.5 cm over frames 11-13). Tried offline on the same samples (the plate
is drawn only): a softer stateless rule (the mean of the least angles over a 1-4 cm clearance band) kept 5.8-6.2
deg/frame; an ease-down follower removes only the fall; carrying the pose ahead on its last velocity overshot (walk
plate to 47 deg). On a known take (a render of a baked clip) the rule's angle is known for every frame from the
bake-only render (its belt and thighs match the dynamics render within 0.005 cm / 0.002 deg): the track is the max
over +-H frames blurred by a triangle on +-H, never under the rule (each tap reads a window holding the frame), and the
driver draws each output frame at the track or the least clearing angle above it (`cloth_belt.smooth_track`,
`yield_targets`, `yield_pose(floor_deg)`; `secondary.plate_yield.smooth_s`; `mocap_review.yield_tracks` refuses a
smoothed yield without a comparable `_nodyn` render). At H = 4 frames (0.133 s): walk 5.50 -> 1.07 deg/frame, accel
5.50 -> 0.33 deg/frame^2, plate 25.2-30.7 deg (mean 25.45 -> 27.16); Charleston 19.2 -> 4.4 deg/frame, accel 27.3 ->
0.9, and the cloth through the plate's lower half 51 -> 7 frames, deepest 3.15 -> 2.19 cm (plate in front of the
fast lifts before they arrive; mean 33.2 -> 43.0 deg). H = 3: Charleston 5.45 deg/frame, 8 frames; H = 6: 3.2
deg/frame but the walk plate never returns under 25.9 deg. A live drive (no known future) keeps the per-frame rule.
The render proves the smoothing ran, not only the clearance: each output frame must record the track's floor and a
belt / thigh pose within 0.5 cm / 0.5 deg of the bake-only render it was read from (`mocap_review.track_misses`, a
stale `_nodyn` fails the render); the pre-roll holds frame 0's track angle so frame 0 does not jump onto the track.

## The belt's pouches (round 15)

"The satchels on the belt are swinging far too loosely. Their motion should be taken down 70%" (walk). The satchels
are `big_pack_l/r` and `small_pack_l/r`, attachments of the `belt` rigid hub, each one Control Rig Dynamics particle
(its tail null, 14.0 / 10.5 cm) spawned with the strips' `heavy_strap` properties; the straps as cloth do not touch
them. Round 13 (r24b) and round 14 (r28) recorded identical pack motion (same rig manifest), so the rig rebuild did
not change them. They hang 74-78 deg off their bake direction, at the 75 deg flip guard, and swung about that hang
(belt frame) 3.1-4.0 cm rms, 13-22 deg rms, peaks 330-790 deg/s on the walk; 5.6-6.3 cm, 28-41 deg rms on the
Charleston. A one-particle model of the solver driven by the bake (`RigParticleSimulation.cpp` 24-344, 960-1059; no
colliders) over-reads the walk by 1.1-1.4x. ExtraDamping (damping toward the target's velocity) keeps the hang and
removes the swing: 25 / 40 / 50 / 60 Hz leave 0.39 / 0.32 / 0.30 / 0.28 of the walk's swing (Charleston 0.45 / 0.40 /
0.38 / 0.36, the rest being the belt tilting under a hanging pouch). A 3 Hz pose spring cut as much but lifted the
packs 60 deg toward their authored pose. One spawner per chain gave every attachment the chain's properties, so an
attachment pick was added: `secondary.behaviours.<part>/<attachment>` (native properties only, everything else the
chain's; `dyn_behaviours.attachment_picks`, one `Chain_<root>__<behaviour>` spawner per group). Grux's packs pick
`heavy_pouch` (heavy_strap + ExtraDamping 50). Unmeasured in a render at the time of the change.

## Cloth for vertices that are not cloth yet (thin straps, UE 5.9 source)

- `UClothingAssetFactory::CreateFromSkeletalMesh` builds a physical mesh from one whole section of the imported model
  (`FSkeletalMeshClothBuildParams` has LOD and section, no vertex subset: `SkeletalMesh.h` 253-291). Every vertex of
  the section becomes a particle, welded within 1e-8 cm (`ClothingAssetFactory.cpp` 362-404), keeping the first
  coincident vertex's weights and normal (440); one welded triangle under the area limit refuses the import (483-499);
  the new `UClothingAssetCommon` is a subobject of the mesh (175), nothing saved. A section already bound is refused
  (165).
- `FSkeletalMeshClothingSystemUtilities::AssignClothingToSection` (SkeletalMeshEditor, exported) unbinds a section's
  current asset before binding the new one and does not restore it on failure (`SkeletalMeshClothingSystemUtilities.cpp`
  59-76); the binding persists in `UserSectionsData` keyed by the original section. A cloth LOD maps to one mesh LOD
  (`ClothingAsset.cpp` 587-608): chunked sibling sections cannot share one.
- Binding maps each render vertex to the nearest simulation triangle with no distance cutoff
  (`ClothingMeshUtils.cpp` 440-486); a render vertex whose three particles are all kinematic keeps its own skin
  (1150-1190). So a strap-only physical mesh bound to a section shared with a belt drags belt vertices mapped onto
  moving strap triangles; the whole shared section as the physical mesh, everything but the strap painted 0, does not.
- Kinematic particles are skipped by collision (`PerParticlePBDCollisionConstraint.cpp` 171): a pinned row inside a
  collider stays there, and its free neighbours take the impossible step (stretch, fold or jitter at the root).
  Free particles keep their max distance and anim drive centred on their bone-skinned target whatever simulates the
  bones (`PBDSphericalConstraint.h` 135-142).
- Measured on Grux's r21 takes (`captures/mocap/*_review_r21/samples.json`, the profile's tapered thigh bodies): the
  front straps' `_01` joint sits 10-13 cm inside the lifted thigh's body on the Charleston (frames 27-36 left, 77-83
  right), 8.5 cm on the walk, the first span up to 16 cm. Whether the strap's actual attach vertices sit inside the
  thigh's skin there (and not only inside an over-reaching collider) decides whether cloth can clear the root.
- Probe: `UHeroDynamicsTools::SectionSkin` + `Scripts/strap_cloth.py` (sections, strap pieces, rows, borders).
  Grux (editor run): every strap is in section 3 `M03_Accessory` (11410 vertices, 9694 unique, 2 degenerate welded
  triangles: the whole section cannot be imported); 42 rows each, 2.33 cm apart (max 6.45); the front straps share no
  vertex with the belt, the back ones join it through 20 vertices on `_01`.
- A section split is a mesh-description edit: the builder makes one import material per polygon group, named by its
  slot (`SkeletalMeshLODImporterData.cpp` 2786-2795), so moving polygons into a new group with a new material slot
  and `USkeletalMesh::CommitMeshDescription` (`SkeletalMesh.cpp` 2926) rebuilds LOD 0 with a section of their own.
  `UHeroDynamicsTools::SplitSection` / `CreateSectionCloth` do it on a `/Game/MT/` duplicate only.
- A clothing asset's simulation space is its reference bone, the deepest common ancestor of every weighted bone
  (`ClothingAsset.cpp` 1042-1130), and its kinematic particles, max distances and anim drive follow the skin. A strap
  left skinned to its chain therefore rides the chain the Dynamics rig still swings: on the r2 Charleston render with
  the first strap as cloth, every `loin_cloth_*_01` stayed at its joint (0.00 cm) but turned from the bake relative to
  `belt` (front left 17-38 deg on frames 27-36; the four up to 60-76 deg over the take), while `belt` itself followed
  the bake within 0.7 deg. The
  held band (467 particles on `_01`) swung 9-12 cm into the thigh with it. The build now binds the moved strap
  vertices wholly to the chain root (`belt`) on the duplicate: the cloth no longer reads the strap bones at all.
- Separate clothing assets do not collide with each other (body colliders only), so a strap can pass through the
  loin-cloth panels; `strap_cloth_review.pass_through` reports it from the particle data.

## Held rows inside the collision bodies, and what launches the straps (UE 5.9 source, strapcloth4 particle data)

- Measured against the cloth collision bodies (the profile's `cloth_room` bodies posed by each frame's bones, depth as
  `FTaperedCapsule::PhiWithNormal` takes it, `strap_cloth_review.held_in_bodies`), not the skin: the front straps' held
  rows go up to 15.7 cm into the thigh body on the Charleston (left, frame 28; right 14.3, frame 81), 11.2 / 10.3 cm on
  the walk; the skin measure on the same frames reads 9.4. The thigh body reaches about 6 cm past the skin at the
  hip. The loin cloth's held edge: 17 of 23 particles sit 2.5 cm inside the pelvis body on every frame (an overlap of
  the art), up to 11.8 cm into a thigh. The back straps' held rows stay clear (-0.6 cm).
- The free particles next to the held band sit on the body surface (-0.5 cm, thickness 0.65) while their own targets
  are up to 18 cm inside: collision (applied last) beats their max distance every step.
- The launch: the left strap's two biggest launches (free end 780-980 cm/s, 85 deg) follow the two fastest sinkings of
  the held band (+5 cm per frame, frames 27 and 67), but over the take the correlation of the held depth's rise with
  the free end's speed is weak (r 0.20 left, -0.02 right), the right strap's largest launches (frames 46-49, 90-91)
  come with the held rows outside the thigh, and a back strap (held rows never inside) launched at 680 cm/s. The held
  rows are one cause on some frames, not the main one.
- Collision-source bodies have no motion of their own in the solver: `FClothCollisionSource::ExtractCollisions` bakes
  each body into component space and drops its bone (`SkeletalMeshComponentPhysics.cpp` 274-282), the collider re-adds
  the External slot's geometry every frame (`ChaosClothingSimulationCollider.cpp` 919-931) with the transform base x
  component-to-solver (453-459). The per-substep interpolation (`ChaosClothingSimulationSolver.cpp` 253-286) therefore
  moves only the component and the reference space, and a limb's motion arrives whole at the first substep: a particle
  pushed out by d moves at about d / (dt / substeps). A bone-mapped collider (the clothing asset's own physics asset:
  the LODless slot, `ChaosClothingSimulation.cpp` 395-402; or a plugin-owned `FClothingSimulationCollider` added to the
  cloth) interpolates with its bone across substeps. Not yet tried; the next lever on the launch.
- `UHeroDynamicsTools::SetClothSurfaceRide` (`HeroClothSurfaceRide.cpp`): per step, each target of an asset (held and
  free) is kept out of the collision physics asset's bodies posed by the cloth mesh's bones; a held particle may stay
  as deep in each body as it is at the reference pose (its own allowance per body), a free one is kept a thickness out
  (collision demands it anyway). Pushes are summed over bodies (two passes), continuous in the depth. Off by default:
  `secondary.cloth_ride.assets` or a review's `--cloth-ride`. Risk to look for: with the thigh body past the skin at
  the hip, a held row moved to the body's surface leaves the belt by up to about 13 cm on the Charleston's lifts.

## The bodies as each clothing asset's own physics asset (built; effect on the launch not yet measured)

- Source re-read (UE 5.9): a collision source's capsule is built from its two component-space sphere centres with an
  identity base transform (`ChaosClothingSimulationCollider.cpp` 162-200) and re-added every frame (919-931); its
  particle transform is base x component-to-solver (455-458), interpolated old-to-new per substep
  (`ChaosClothingSimulationSolver.cpp` 253-286; the default legacy evolution, `ChaosClothingSimulation.cpp` 69, at
  339-357). The limb's motion is in the geometry, which is replaced whole before the first substep. A clothing asset's
  own `PhysicsAsset` is extracted in bone space with the outer mesh's reference skeleton (`ChaosClothingSimulation.cpp`
  395-402, `ChaosClothingSimulationCollider.cpp` 594-600); its transform is base x bone x component-to-solver, so it
  turns with the bone across substeps. The bone index is the mesh's own (`FindBoneIndex` on the asset's outer mesh;
  the cloth's bone transforms are the component's, indexed the same): no `UsedBoneNames` / `RefreshBoneMapping` step
  is involved. A body whose bone the mesh lacks gets `INDEX_NONE` and stays fixed in component space (455-458).
- The source reaches every cloth of the component (one `ExternalCollisionData` per simulation, given to each cloth's
  collider, `ChaosClothingSimulation.cpp` 402; `CopyClothCollisionSources`, `SkeletalMeshComponentPhysics.cpp`
  3286-3298): it cannot be left out for some assets. With only some assets on their own bodies, those meet the same
  bodies twice (one copy per substep, one landing at the first); the review says so (`CLOTH_COLLISION ... WARNING
  mixed`) and keeps both.
- Built: `UHeroDynamicsTools::SetClothingPhysicsAsset` (project-owned meshes only, refused in play, re-registers the
  mesh's components, optional save) and `ClothCollisionBodies` (per asset: its physics asset, bodies and shapes, and
  how many map to the mesh's bones through the engine's own `ExtractPhysicsAssetCollision`), `HeroStrapCloth.cpp`.
  `strap_cloth.py --build` sets the hero's cloth collision bodies (`PA_MT_<hero>_ClothCollision`, the `cloth_room`
  bodies the source adds today and the ride poses) on every clothing asset of the duplicate, checks every body and
  shape mapped, and records what each asset had before (`secondary.strap_cloth.collision.before`). Thickness and
  friction stay per asset.
- Profile key `secondary.cloth_collision.assets: {asset: true|false}` (absent: off). When every clothing asset of a
  project-owned body is on, the source is not added; when some are, both (warned); a licensed mesh always takes the
  source; refused with `"source": false`. A review's `--cloth-collision asset|source` replaces it for one run. The
  review sets the loaded mesh to the run's path (unsaved; a body off the path gets its pre-build physics asset back)
  and restores it after the render; the driver's readback in play prints `CLOTH_COLLISION` lines and the render
  fails when the path taken is not the plan's (`mocap_review.collision_ok`).
- Not yet measured: whether the straps' launch (80-92 deg, 3-8 frames after a fast thigh rise) drops with the bodies
  moving per substep. Run both paths with tags and compare `strap_cloth_review` on the same frames.

## The ride's held-row limit (round 15: "erratic on the thigh collision")

- Measured on the r30d dance (particle samples): the held rows' offset is the ride's push to 0.01 cm mean (recomputed
  from the skinned positions and the posed `cloth_room` bodies, allowance -thickness). On the lifts it grows 3.2 ->
  5.0 -> 8.2 -> 13.3 -> 16.4 cm (front left, frames 24-28) and stops: the held rows accelerate at up to 7300 / 6850
  cm/s^2 in the belt frame (left k27, right k78), and the upper strap (s 0.05-0.35) at 16-22k on the same frames; over
  the take the two correlate at 0.73 / 0.87. A correlation, not a proof: the rising thigh drives both.
- Offline, per held particle (frame updates, the ride's own push recomputed), limits on the offset scored by the held
  rows' belt-frame acceleration and their depth past the allowance:
  | front left / right, dance | lift peak cm/s^2 | past allowance |
  |---|---|---|
  | exact (today) | 7330 / 7040 | 0 |
  | speed 3 cm/frame | 5220 / 4580 | 4.8 / 2.3 cm, 5 / 3 frames over 1 cm |
  | speed 3, accel 1 cm/frame^2, no floor | 1390 / 1340 | 5.1 / 6.3 cm, 30 / 32 frames over 1 cm |
  | the same, floor 1 cm | 3440 / 1930 | 1.0 |
  | anticipating, speed 3, accel 1.5, floor 0.5 | 1880 / 1720 | 0.5 (0.15 cm outside the body: allowance -0.65) |
  | anticipating, speed 4, accel 2, floor 0 | 2420 / 2520 | 0 |
  A pure low-pass trails into the thigh for a second; the floor is what keeps the tops out, and anticipation (aiming at
  the push one step ahead) buys back most of what the floor's late shove costs. On the walk none of them passes 1 cm.
- Built (`SetClothSurfaceRideLimit`, `HeroClothSurfaceRide.cpp`): per held particle its offset from the raw target and
  that offset's velocity, in component space (a teleport or the solver's local space moving leaves them), cm and cm/s
  in the solver's step time, vector norms; aimed with `anticipate` at the push predicted one step ahead (each body's
  bone advanced rigidly by its last step's relative motion, the raw target linearly); then pushed out again to at most
  `floor_cm` past the allowance. The velocity carried on is the applied one, floor included. It restarts at the exact
  push, at rest, on a solver reset (every free particle on its previous target at rest, as `HeroClothParticleOffsets`
  reads it; on that step the ride now also moves particle and previous target with its push, which it did not before),
  on a LOD or mismatch skip, and when set; an update of zero time (a LOD switch, `ChaosClothingSimulation.cpp` 759)
  re-applies the last offsets and advances nothing. Free particles stay exact. Profile
  `secondary.cloth_ride.held_limit {speed_cm_s, accel_cm_s2, floor_cm, anticipate}`, off when absent; a review's
  `--ride-limit` JSON or `none` replaces it for a run. Readback (`ClothSurfaceRideStatus(.., bResetPeaks)`, the first
  output frame's read resets the peaks): in force and as asked, limited on every positive-time step but its
  restarts, and the deepest held target past its allowance at most the floor + 0.05 cm, else the render fails
  (`mocap_review.ride_limit_ok`); also printed: the peak floor push, lag behind the exact push, held acceleration and
  per-step move.
- Known limits, kept as risks (not solved here): the floor's clearance is checked at the callback's endpoints,
  not at the substeps between them (held targets interpolate linearly while bone-mapped bodies slerp,
  `ChaosClothingSimulationSolver.cpp` 269; held particles get no collision rescue); summed per-body pushes are not a
  projection onto the intersection of several bodies' allowances (the residual is re-measured and is what the gate
  reads); the floor can itself shove a lagging top (counted in the held acceleration readback); offline acceleration of
  the attachment is not the strap's rendered curvature: the render decides. And a defect found on the way, not
  changed: a multicast delegate broadcasts in reverse order of adding (`MulticastDelegateBase.h` 299), so the ride,
  registered after the plate turn, runs before the turn's offsets on Grux_APEX (the driver's comment said the
  opposite); UE promises no order (`DelegateSignatureImpl.inl` 1083). The fix is one callback composing turn then ride.
- Rendered (r32a / r32b / r32c, the limit off / on / stricter, in force on every asset: front left held acceleration
  2640 cm/s^2, lag 8.3 cm): the upper strap's acceleration on the lifts did not move (front left 21.8k / 21.5k / 21.1k
  cm/s^2, right 13.2k / 14.1k / 14.2k). The held rows' jolt is not what drives it: the limit stays, off by default, and
  is not the fix.

## The strap top's hook on the lifts: what the particles do (round 15, measured on r32a)

- The particles over 15k cm/s^2 (belt frame) on the left lift: on frame 26 the free end (82-107 cm from the top, no
  contact); on 27-31 the band 4-13 cm under the held rows, none held, 59-100 % of them within a thickness of a leg body.
  The same pattern in round 13's r24b. On the right lift (r32a) only frame 77, 6 particles.
- Those free targets sink to 19 cm (0.80-0.84 of the thigh capsule's radius) from frame 27; the ride's push on them
  then changes by 37-43 cm in one frame and its direction by 150-173 deg (left 27, 28, 30, 31; right 78, 83); on frame
  28, 44 % of the band's pushed targets end on the far side of the thigh's axis from the cloth.
- Against their max distance (9-28 cm): the simulated particles sit up to 18-28 cm OUTSIDE their spheres around the
  pushed targets on 27-29 and 31 (right 78: 14 cm). The particles are not being held by max distance there: what the
  render shows is collision's result after max distance (and the anim drive) pulled toward a centre that jumped
  (`PBDSphericalConstraint.h` 135 projects onto the sphere; collision follows it each iteration). Without the push, the
  skinned targets would leave 51-65 % of the band with no point of its sphere clear of the leg (depth + thickness
  over the max distance): held-only riding is a fight too, but with a centre that does not jump.
- A push toward the particle's own side was drafted and withdrawn before it shipped: it removes the 150-173 deg turns
  offline, but a target entering a body on the far side jumps by up to the body's diameter at the moment of entry, and
  in an end cap it can be placed inside the shaft. Not a continuous fix.
- Built for the next renders: `secondary.cloth_ride.push_free` (true, the default, as before) / `--ride-free off`
  (`SetClothSurfaceRideFree`): the ride on the held rows only, read back (`push_free`; the render fails when not in
  force). The status also reports, over the output frames, a particle's largest step-to-step offset turn and change and
  how many turned past 90 deg (the sum over bodies, readback only). What separates the hypotheses still needs: the
  same particle ids followed through the event (does the cloth or its target change sides first), the per-body and
  per-pass push and the residual, clearance at the substeps, and the skin as well as the proxy on those rows (the thigh
  body reaches about 6 cm past the skin at the hip).
