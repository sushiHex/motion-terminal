# Per-strap cloth settings (secondary.strap_cloth.config, --strap-config)

Grux's straps (MT_Strap_loin_cloth_{fr,bk}_{l,r}) copy Grux_APEX's cloth config at build time
(HeroStrapCloth.cpp 289-316) and then took the hero's garment settings at render time like every other cloth
(mocap_review_dynamics.py, mt_drive.apply_garment). Values tuned for a wide loin-cloth panel (damping 0.02, local
damping 0, gravity x3, friction 0.05) left the 100 cm strips whipping: 400-530 deg/s p95 at the front, flung to
80-110 deg after thigh contact.

## How a setting reaches the Chaos solver (UE 5.9)

| Setting | Scope | Where |
|---|---|---|
| damping, local damping | per cloth, re-read each update | ChaosClothingSimulationInteractor.cpp 126-133; ChaosClothingSimulationCloth.cpp 1211-1215 |
| gravity scale | per cloth, each update | Interactor 170-178; Cloth 1191 |
| friction, collision thickness, CCD | per cloth, each update | Interactor 108-117; Cloth 1213-1219 |
| edge / bending / area stiffness, tethers, anim drive | per cloth, through each constraint's SetProperties | Interactor 69-106, 193-200; ChaosClothConstraints.cpp 1970-2030 |
| velocity scales | per cloth | Interactor 202-210; Cloth 1136 |
| iterations, max iterations, substeps | solver-wide (one per component, shared by every cloth on the mesh) | Interactor 322-344 write the solver's config |
| mass (density / total / uniform) | asset build time only: intrinsic, not animatable | ChaosClothingSimulationConfig.cpp 79-81; set when the cloth is added, Cloth 303-332 |

A weighted property (stiffness, tether, anim drive) exists in a cloth's config only when the asset's own config made
it (ChaosClothingSimulationConfig.cpp 85-155). If the property is absent, its setter does nothing. Bending set through
SetMaterial is a bending *spring*, so it has no effect on a config that bends by elements (line 96).

Mass makes no difference in this set-up. With the point-based wind model the straps copy, every force is multiplied by
the particle's mass and then by its inverse (ChaosClothingSimulationSolver.cpp 1645-1691), and a uniform-density strip
weighs its particles alike in every constraint. So density is not a lever here.

## The mechanism

- `secondary.strap_cloth.config` holds per-asset keys (strap_cloth.STRAP_CONFIG_KEYS) for every strap, plus an
  optional `"per_asset": {asset: keys}` that wins for one strap. A key that is not per asset (iterations, substeps,
  density, max distance scale, typos) is an error. Half of a setter's group is also an error. A rebuild keeps the
  config.
- `mocap_review.py ... --strap-config '<json>'` replaces that value whole for one run.
- Values must be finite and inside UChaosClothConfig's own ranges (ChaosClothConfig.h ClampMin / ClampMax; the
  tether scale 0.01..10 is also what the constraint clamps to, PBDLongRangeConstraintsBase.h 28-29). The gravity
  scale has no engine range.
- The driver sets the config through each strap's own clothing interactor after the garment. A collision key left
  out keeps the garment's value, not the asset's (mt_drive.collision_after). On the first output frame and on every
  later one it reads the running cloth's config back (UHeroDynamicsTools.ClothRuntimeState: asset name and values).
  A cloth config refresh rebuilds the config from the asset (ChaosClothingSimulation.cpp 899-905), so the host checks
  both the first and the last readback. It prints `STRAP_CONFIG <hero> <asset> ...` lines from them: the cloth's
  config, not its constraints. A value not in force, a key the config does not hold, or a missing readback fails
  the render.
- No key is applied at build time, so there is nothing to restore after a run.

## Starting ladder (untested proposals)

Each rung includes the one before it.

1. Internal whip: `{"damping": 0.05, "local_damping": 0.3}`. Local damping takes out velocity that differs from the
   strap's own rigid motion (PerParticleDampVelocity.h 41). That is the wiggle along a dense 240-row strip. The swing
   as a whole is left alone. Global damping goes from 0.02 back toward the loin cloth's earlier 0.035 range.
2. Weight without snap: add `"gravity_scale": 2.0, "friction": 0.3`. Gravity x3 makes a 100 cm pendulum swing back
   sqrt(3) times faster than true gravity, which reads as snappy. 2.0 keeps the fall-back without the snap. Friction
   0.3 lets the thigh carry a strap it touches (a contact drags up to friction x the push per step,
   PerParticlePBDCCDCollisionConstraint.h 113-123) instead of flicking it off.
   `{"damping": 0.05, "local_damping": 0.3, "gravity_scale": 2.0, "friction": 0.3}`
3. Leather: add the stiffnesses and tethers at full value, so the strip neither stretches nor folds like thin cloth:
   `{"damping": 0.05, "local_damping": 0.3, "gravity_scale": 2.0, "friction": 0.3, "stiffness_edge": 1.0,
   "stiffness_bending": 1.0, "stiffness_area": 1.0, "tether_stiffness": 1.0, "tether_scale": 1.0}`
   If the strap config bends by elements or has no tethers, the readback fails this rung by name.

Not known without Unreal: which weighted properties the straps' copied config holds (bending model, tethers, anim
drive), and how each rung reads on the render.

## Round 15: "too goaled" (the cloth tracks its pose instead of hanging free)

Rung 2 above was rendered (tag r28 = r26b). Read back on it: every strap and Grux_APEX holds edge, bending-spring and
area stiffness, tethers [1, 1] and anim drive stiffness and damping [0, 1]; linear and angular velocity scale 0.375 on
all five cloths (the converted asset's, not set by the review).

Measured from the renders' per-particle samples (sim vs skinned target, s = distance from the nearest kinematic
particle over the piece's largest, belt frame; ladder r24b = round 13, r26n = bone-mapped colliders and no strap config,
r26a = + damping 0.05 local damping 0.3, r26b = + gravity 2.0 friction 0.3):

| front strap, dance / walk | r24b | r26n | r26a | r26b |
|---|---|---|---|---|
| free-end swing in the belt frame, cm (fr_l) | 143 / 116 | 166 / 105 | 64 / 32 | 77 / 38 |
| swing at s 0.8 over swing at s 0.3 (fr_l; ~1 = the lower strip moves as a block) | 2.6 / 2.7 | 2.9 / 2.6 | 1.2 / 1.3 | 1.5 / 1.3 |
| free end's lag behind the same-side knee, frames (fr_l) | 5 / 4 | 5 / 4 | 1 / 1 | 1 / 1 |

The step that makes the straps read goaled is r26n -> r26a, the damping pair; gravity and friction change little.
Local damping is applied once per solver substep, not scaled by the step (PBDEvolution.cpp 285-412,
PerParticleDampVelocity.h 38-43): 0.3 at 4 substeps, taken alone, leaves 0.7^4 = 24 % of the non-rigid velocity per
1/30 s. The global damping in the same rung (0.05 at its 60 Hz reference, PBDEvolution.cpp 316) removes about 10 % per
frame and is not separated by these renders: the next ladder isolates it.

The hold along the length today: a kinematic band (17 % of a front strap's particles), then max distance 2 x d +
thickness, which binds on 41 % of frames within the first tenth of the length and almost never below; past that only
uniform settings. On Grux_APEX: 0 on the held row, about 19.5 cm on the next, 80 cm (never binding) elsewhere. So the
hold is a hard step at the attachment, then the same everywhere: no falloff.

Anim drive: the configs carry it at [0, 1], but it is weighted by the AnimDriveStiffness / AnimDriveDamping maps
(ChaosClothingSimulationConfig.cpp 145-154). A factory-built strap has the stiffness map empty and no damping map
(ClothPhysicalMeshData.cpp 84-93, ClothingAssetFactory.cpp 467), and an empty or wrong-sized map is a one-entry table at
the low end (PBDWeightMap.h 163-192): 0, inert. Grux_APEX's own maps were not read; ClothRuntimeState now reports them
(weight_maps: anim drive and backstop, per running cloth).

The thigh frames (dance 26-31, 77-82): the surface ride moves the front straps' held rows up to 16.4 cm off their skin
(+5.2 cm in one frame) as the knee rises 12 cm a frame; the upper strap's belt-frame acceleration p95 rises from 2-5k to
17-22k cm/s^2 on the same frames in every rung (r24b too); in r28 the free end is kicked 44 cm forward in two frames
and then stays propped about 38 cm up for eight frames while the knee falls 20 cm. With the bone-mapped colliders 300+
of a front strap's 869 free particles lie within a thickness of the thigh on most frames (10-20 with the source). The
ride and the rising thigh move together, so these renders do not separate them.

## The anim drive falloff (secondary.cloth_falloff, Scripts/cloth_falloff.py; off by default)

A hold strongest at the attachment that falls off smoothly to nothing: the engine's anim drive, weighted per particle.
`cloth_falloff.py --paint '<json>'` paints the AnimDriveStiffness and AnimDriveDamping maps of the strap cloth
duplicate's clothing assets (UHeroDynamicsTools.SetClothWeightMap: project-owned meshes, every editor mask of the
target set alike, since ApplyParameterMasks rebuilds the physical maps from the enabled masks, ClothLODData.cpp 70-81;
a map it did not paint is never overwritten) and records the spec in the profile; the review sets each asset's range to
[0, stiffness] and [0, damping] (SetAnimDrive) and fails a range not in force, an asked asset whose map is not painted,
and a painted map left under a range above 0 with nothing asked (the authored [0, 1] would drive it at full). A run
without the drive's cloth set-up refuses a painted duplicate.

The weights are not the falloff itself: the solver turns v = w x high into a per-substep pull fit(v) = (1000^v - 1) /
999 (PBDStiffness.h 115-151) through a 16-level table indexed by floor(15 w) (PBDWeightMap.h 168-181). Painting a
smoothstep would put nearly all of the hold in the top rows. The painter inverts it: each particle takes the least level
whose pull is at least fit(high) x (1 - smoothstep(s / end)), painted a quarter level above the floor; --paint prints
the levels and their pulls. Kinematic particles are skipped by the drive (PBDAnimDriveConstraint.cpp 130): the hold
starts at the first free row.

### Round 16: the falloff was painted down the whole strap

Notes on the round-15 render (r34): "a wire is in them", "jittery when they should move more on their own accord"
(dance), "too stiff still" (walk). Measured with `Scripts/cloth_strip_score.py` (per strip, centreline in the belt
frame), front straps, dance / walk:

| | r28 (round 14) | r34 (round 15) |
|---|---|---|
| chord / arc of the centreline (skinned rest 0.977) | 0.974-0.979 / 0.973-0.984 | 0.956-0.965 / 0.966-0.976 |
| sd of the angle between the upper and lower halves, deg | 6.1-6.3 / 4.4-6.9 | 13.5-17.3 / 7.1-8.0 |
| tip velocity lag behind the upper strip, frames (corr) | 1 (0.67-0.73) / 0-1 (0.71-0.80) | 2 (0.59-0.62) / 5 (0.37-0.55) |
| tip motion above 6 Hz, rms cm | 1.32-1.42 / 0.60-0.61 | 1.29-1.59 / 0.64-0.71 |
| tip acceleration reversals per s | 7.8-10.3 / 8.0-12.9 | 5.4-7.8 / 5.3-6.5 |
| share of the tip's velocity not explained by its target | 0.64-0.68 / 0.13-0.14 | 0.89-0.98 / 0.46-0.48 |
| tip swing p5-95, cm | 77-82 / 27-37 | 100-120 / 68-73 |

Round 15 freed the swing (twice the range, most of the motion its own) and bent the strip a little more, but it stays
about as straight as its authored hang and the lag from top to tip is 1-3 frames where a free 1 m strip would carry a
visible wave. The shake above 6 Hz did not change. Both rounds read as a wire, so what they share is the larger part:
the strap's own stiffness (below). Round 15 added a second hold on top of it.

A bug in round 15's hold: `cloth_falloff.paint_plan` split each asset with `cloth_attach.panels`, a nearest-neighbour split. The
straps' rows are farther apart (2.33 cm) than the vertices across a row, so a front strap fell into 80 pieces: its
rows. 77 of them had no kinematic particle, so `distances` gave each row its own top tenth as an attachment and painted
the drive in every row down to the tip (re-run on the render's first-frame skinned pose: 270 of 869 free particles,
99 in the top tenth and 14-28 in every tenth below it; the readback counts 268, a count, not which particles). The
drive pulled the strip toward its belt-rigid hang along its length. Now the pieces with no kinematic particle are
measured from the asset's kinematic particles (`distances`; a piece holding its own keeps its own measure), the strap
assets are painted as one piece (`paint_plan(..., whole=strap assets)`), and `--paint` refuses a plan whose drive
reaches past `end` (`reach_lines`). On the same geometry the fixed rule drives 342 particles, all in the top quarter
(reach 0.247): more particles, nearer the belt. The paint rule's revision is part of the digest (`PAINT_RULE`), so
the review refuses the round-15 paint: **repaint the duplicate (`cloth_falloff.py --paint`, same spec) before the next
render.**

What both rounds share (not changed by code this round; the ladder rungs below): each strap section is a closed surface (front:
1050 welded vertices, 2096 triangles = 2V - 4; 3.46 x 1.29 cm across), run with edge, bending and area stiffness 1:
a hollow beam. The belt is rigid on the pelvis (no motion relative to it), so it does not shake them. The tips' shake
correlates with the pelvis's own motion above 6 Hz (+0.35 to +0.66) more than with leg contacts, and 330-500 of a
front strap's particles are within a thickness of a leg body on every frame. These are correlations, not a cause:
pelvis motion reaches the strip through the rigid carry (velocity scales 0.375: about 62 % of the reference bone's
move applied as a transform before the step, ChaosClothingSimulationSolver.cpp 1202-1330), the held rows and the
contacts alike. Not yet separated: constraint chatter at 8 iterations x 4 substeps.

What the edge / bending / area keys do to that closed surface (UE 5.9): edge springs keep mesh edge lengths, which
is what bending the tube's faces needs to change; bending springs brace opposite vertices of adjacent triangles;
"area" is axial springs from each vertex to its opposite edge. Lowering bending alone can leave the tube stiff;
edge releases it most directly. The 0..1 value is not linear: per-iteration correction at 4 substeps and 8
iterations is 100 % at 1.0, 8.3 % at 0.9, 3.5 % at 0.8, 0.39 % at 0.5, 0.09 % at 0.3. Tethers only stop a particle
getting farther from its anchor than at rest: they keep neither the cross-section nor the local length, and the
straps run without self collision (HeroStrapCloth.cpp 310), so a softened tube can flatten or pass through itself.
Read the render for that before softening further.

Round-16 ladder (after the repaint; each render with `--cloth-particles --ride-limit none --ride-free off`, scored with
`python Scripts/cloth_strip_score.py <dir> [<r34 dir>]`). Base strap config, round 15's:
`{"damping": 0.05, "local_damping": 0.0, "gravity_scale": 2.0, "friction": 0.3, "linear_velocity_scale": 0.375,
"angular_velocity_scale": 0.375, "fictitious_angular_scale": 1.0}`

1. r16a: base + `"stiffness_edge": 0.9, "stiffness_bending": 0.5, "stiffness_area": 0.5` (the drive in the top
   quarter only, and the tube allowed to bend). Expect chord / arc below the rest's 0.977, kink sd and lag up.
2. r16b: base alone (the repaint alone: what the paint bug was worth).
3. r16c: r16a with `"linear_velocity_scale": 0.75, "angular_velocity_scale": 0.75` (less rigid carry, more inertia:
   own accord and lag up; the shake may go either way).

Not yet rendered: the drive off altogether (`cloth_falloff.py --paint '{}'`), and edge, bending and area one at a
time.

### Round 17: "they maintain their curvature and kinks", "crinkled and kinky"

Measured on the round-16 renders (r36 dance and r39 walk: edge 0.9, bending 0.5, area 0.5, the falloff to 0.25) and on
the earlier dance renders with the asset's stiffness 1 / 1 / 1 (r28, r34, r35b). Centreline of 24 bins in the belt
frame; turning = the angle between successive ~4.5 cm segments; the skinned pose is belt-rigid (0.013 cm, the
recording's resolution), so it is the strap's authored rest shape.

| per strap, dance unless marked | stiffness 1 / 1 / 1 (r28, r34, r35b) | 0.9 / 0.5 / 0.5 (r35a, r36; walk r39) |
|---|---|---|
| turning profile's correlation with the rest's, median frame (back / front) | 0.95-0.98 / 0.61-0.80 | 0.53-0.70 / 0.17-0.34 |
| summed turning, median, over the rest's (180-214 deg) | 0.90-1.07 | 1.11-1.65 |
| lower half, mean turning per segment (rest 7.2-7.6 deg) | 5.7-9.2 deg | 9.1-14.0 deg |
| centreline segment length over rest, p50 / p95 (bin means, a proxy) | +0.4-2 % / +1-9 % | +2-11 % / +21-77 % |

A free inextensible chain on the same rest centreline, carried by the same recorded belt motion (gravity x2, no
bending, no legs; `cloth_strip_score` `free_*`) turns 0.39-0.64 of the rest's in all, and its lower half 10-20 deg per
10 cm (dance 13-20, walk 10). The soft strips' lower halves turn 20-31 deg per 10 cm (walk 25-31: 2.4-3.1 times the
chain), the stiff ones' 13-16, their rest's 16-17.

So the two notes are two regimes of one thing. Stiff, the strip keeps its authored curve (the "wire" of rounds 14-15).
Softened, it stops holding its rest curve but neither keeps its length nor bends smoothly: the lower half crinkles to
well above its rest turning, and the top 30 cm still keep their authored bends (back straps: 31-33 deg at 5 cm against a
rest 33.5, sd 2.5-9). The renders show it (r36 k 36, 42, 60, 66, 72; r39 k 18, 36, 48, 72: S-bends and zig-zags along
the strips). Kinks do not sit at fixed rows below the attachment (the frame's sharpest joint moves between rows 9 and
21); in the top quarter they sit on the authored bends at 5-10 cm and 24-29 cm.

What it is not: max distance (binds on 0 % of free particles, 5-9 % of frames on the front straps' first bin only);
the render mesh's skinning (the render draws the simulation; the skinned targets are belt-rigid); too few rows (46,
2.33 cm apart); the falloff (the retained authored bends are the same with no drive at all, r28; the drive's end, s
0.25, falls on an authored bend at 24-29 cm, which is coincidence of placement); leg contact for the lower-half
crinkle (under 10 % of frames touch a thigh or calf there on the dance).

Why, the leading explanation (not yet isolated): each strap's simulation mesh is its render section, a closed tube
(1050 particles, 2096 triangles = 2V - 4; 3.46 x 1.29 cm across). A closed triangulated surface whose edge lengths are
held is rigid, so held edges keep the rest curve; edges soft enough to let it bend let it stretch and its cross-section
collapse (face separation p5 0.5 cm against at least 1.07 at rest) and crumple. `strap_cloth.measure` now reads
`closed` / `boundary_edges` on the factory's exact weld and the probe's verdict fails a closed strap.

Not yet separated (the two regimes change edge, bending and area together): edge alone (1 / 0 / 0); the geodesic
tethers; the anim drive. The legacy config also has bending elements with a flatness ratio (rest dihedrals scaled by
1 - ratio, PBDBendingConstraintsBase.cpp 44) and buckling (ChaosClothConfig.h 144, settable at runtime through
SetMaterialBuckling); the straps run bending springs, so neither is in force today. On a tube, flatness 1 also targets
the cross-section's corners flat: untested.

The fix the evidence points to is an open simulation mesh: a ribbon on the tube's mid-surface, the render tube bound to
it by the engine's mesh-to-mesh skinning (ClothingAsset.cpp 650-690). The factory can build an asset from one section
and bind it to another (ClothingAssetFactory.cpp 183), but no ribbon section exists in the mesh, and the asset's LOD
data is not reachable from Python (`LodData` is a bare UPROPERTY, ClothingAsset.h 328): a plugin change.

`cloth_strip_score.py` prints these as a `curve:` line per strip: `rest_corr`, `bend_x_rest`, `crinkle` (lower half,
deg per 10 cm) with `crinkle_rest`, `arc_x_rest`, and the free chain's `free_bend_x`, `free_crinkle`, `free_rest_corr`.
A strip that hangs like a strap reads `bend_x_rest` under 1 toward `free_bend_x`, `rest_corr` toward `free_rest_corr`,
`crinkle` near `free_crinkle` and `arc_x_rest` within 2 % of 1. Retained curve: `rest_corr` above 0.9 with
`bend_x_rest` near 1. Crinkle: `bend_x_rest` above 1.1 with `crinkle` above `crinkle_rest`.

Round-17 ladder (dance, the r36 flags, only the strap config changed; no rebuild):
1. r17a edge alone: `"stiffness_edge": 1.0, "stiffness_bending": 0.0, "stiffness_area": 0.0`. Back straps'
   `rest_corr` still above 0.9 says the edge network alone holds the rest curve (the tube); under 0.6 with
   `bend_x_rest` at or under 1 and `arc_x_rest` within 2 % would make edge-only a config fix.
2. r17b r17a with the tethers off: `"tether_stiffness": 0.0, "tether_scale": 1.0`.
3. r17c the r36 config with the drive off (`cloth_falloff.py --paint '{}'` before, the r36 paint again after).

Risks to read on the render: the drive's targets are the ride's pushed targets and its damping follows their velocity
(the ride rewrites it, HeroClothSurfaceRide.cpp 248-256), so a drive reaching far down the strap couples it to the
thigh's motion: keep `end` short and read stiffness-only against stiffness-plus-damping. s is straight-line distance to
the nearest held particle, not distance along a folded panel. The readback compares the range and the map's counts on
the first and last output frame, not every frame or the map's shape.

Round-17 results: edge 1 / bending 0 / area 0 (r17a) brought the crinkle to 13-16 deg
per 10 cm and `arc_x_rest` to 1.01-1.04, but `rest_corr` stayed 0.86 / 0.87 (back) and 0.68 / 0.67 (front) on the
dance against the free chain's 0.61 / 0.48 and 0.17 / 0.20; tethers off as well (r17b) left `rest_corr` unchanged and
stretched the strip 18-22 %; the drive off (r17c) changed nothing. The curve is held by the simulation mesh itself.

### Round 18: the straps simulate on a ribbon, the tube is drawn on it

Each strap's clothing asset now simulates a flat ribbon along the tube's mid-surface (two particles a row, one row per
ring of the tube), and the strap's render section, the tube, is bound to the ribbon. Code:
`UHeroDynamicsTools::CreateRibbonCloth` (HeroStrapCloth.cpp), `Scripts/strap_ribbon.py` (the ribbon, read off the
section, and a mirror of the engine's binding), `Scripts/strap_cloth.py` (build, spec, checks, probe).

How the engine allows it (UE 5.9 source):

- The factory builds the asset's LOD 0 physical mesh from one whole section: the section's vertices welded, each
  particle's skin weights indexed into the asset's `UsedBoneNames`, a max distance map of zeros
  (ClothingAssetFactory.cpp 131-209, 324-534; bone data 446-463, max distance 466-473). `LodData` is a public
  `UPROPERTY` of `UClothingAssetCommon` (ClothingAsset.h 328-330), so editor C++ can replace
  `LodData[0].PhysicalMeshData` before the asset is bound. Python cannot (no reflection on it).
- Binding reads whatever physical mesh the LOD holds then: `BindToSkeletalMesh` takes the section's render vertices
  (positions, normals, tangents) as the target and `ClothLodData.PhysicalMeshData.Vertices / Indices` as the source
  (ClothingAsset.cpp 650-656), so a physical mesh that is not the section is legal. Every later rebuild of the mesh
  re-binds through the same function on the asset's stored physical mesh (LODUtilities.cpp 3544-3579, from the
  builder), so the ribbon persists with the asset.
- The binding: each render vertex takes its nearest simulation triangle (closest point, `GetBestTriangleBaseIndex`,
  ClothingMeshUtils.cpp 293-327; single influence by default, `bUseMultipleInfluences = false`, ClothLODData.h 29),
  and its barycentric coordinates and distance on that triangle swept along the particles' averaged normals
  (`GetPointBaryAndDistWithNormals`, 1035-1148; plane projection when that solve fails, 829-835); normal and tangent
  are bound the same way as points one unit off (476-478). A render vertex whose three particles are all held keeps
  its own skin (`ComputeVertexContributions`, 1150-1201).
- Drawing: the skin cache rebuilds each bound vertex as sum_i b_i (P_i + d N_i) on the simulated particles and their
  normals (GpuSkinCacheComputeShader.usf 305-321). So the tube's faces ride the ribbon at their distance: bending and
  twisting carry the thickness with the ribbon's normals, with no candy-wrapper (each vertex follows its own
  triangle, not a blend of rotations). The shader does not renormalise sum_i b_i N_i: between particles whose normals
  differ by an angle a the drawn offset shrinks to cos(a/2) of d, so a fold sharper than one row (2.25 cm) thins the
  drawn strap there (4 % at a 4 cm bend radius); a fold tighter than half the thickness pinches on its inside.
- After the swap the asset's cached data is rebuilt on the ribbon with the configs in place
  (`InvalidateFlaggedCachedData(All)`, ClothingAsset.cpp 1594-1673: influence counts, tethers when the config runs
  them; Chaos sets masses itself when the cloth is added). `FClothPhysicalMeshData::Reset` clears the self collision
  set and the weight maps (ClothPhysicalMeshData.cpp 64-94); the tethers are cleared explicitly.

What `CreateRibbonCloth` does: the factory's asset as before, then the ribbon replaces its physical mesh (each ribbon
particle takes the skin weights and colour of the nearest section particle; every weight map and painting mask is
carried by row, the least for a max distance), then configs (sphere self collision off as well), then the binding.
It refuses a malformed ribbon (sizes, rows not 0..n without a gap, degenerate or repeated-index triangles, unused
particles, over 65535 particles) and one more than 10 cm from the section anywhere, and returns the binding as read
back from the section (render vertices, largest offset, how many lie past their triangle's edges, how many keep their
own skin). The build refuses a binding whose largest offset exceeds the mirror's prediction (the spec's
`bind_max_cm`) by more than 0.25 cm, and the duplicate's check (`mismatch`) refuses an asset whose particles or
triangles are not the ribbon's.

The ribbon (`strap_ribbon.derive`, nothing per asset): the two ends farthest apart over the surface, the attachment the
higher; a centreline traced from it by planes square to the strap 1 cm apart (each step's centre the middle of the
section the plane cuts, the piece nearest the predicted point, so a flap or another part of the strap in the plane is
not taken); a row on each ring of the tube (vertex projections clustering within 0.5 cm), rows at the rings' spacing
through stretches without rings and to each tip; per row the section's wide axis, width, thickness and middle, the
axis carried from the most strap-like ring (a row keeps its own only within 45 deg, 15 for rows that are not rings,
and when its section is clearly wider than thick); rows that are not rings evened out and their width capped at 1.3
ring widths. A sheet (open boundary spanning the strap) or a flat strap passes through as itself; a strap that cannot
be traced, or a rest ribbon folded more than 60 deg between neighbouring triangles, is refused. Proven on synthetic
tubes (`Scripts/test_strap_ribbon.py`: straight, curved, twisted 180 deg, tapered to half, three columns, pointed
caps, open ends, tilted rings, a fin joined to the side, a sheet, a flat tube, no ring structure), including the tube
redrawn from its binding at rest (exactly, straight, twisted and curved) and after the ribbon is bent (radius 10 and
4 cm) or twisted (4.5 deg/cm): every ring keeps its width within 5 % and its thickness within 8 %.

On Grux's straps (the saved duplicate's tube geometry read offline): the top 15-20 cm of each strap is a knot around
the belt with a tail flap (front, z 94-100), not a tube; below it regular 14-vertex rings 2.25 cm apart, tapering to a
point. Front: 47 rows (37 rings), back: 44 (36); width 3.50, thickness 1.30 cm (medians; the knot rows 2.3-3.6 thick);
twist +-36 deg (front), +-34 (back) along the strap; the rest ribbon folds at most 10 deg between triangles. Bound
offsets: on the ring rows at most 1.09 (back) / 1.63 (front, next to the knot), in the knot up to 2.10; 0-3 ring
vertices and 150-230 knot vertices lie past their triangle's edges (bound by extrapolation: they follow the nearest
triangle rigidly). The knot is where the belt holds the strap; where the held band ends inside it, its loose part
moves with the ribbon.

The back straps are open at the top (19 boundary edges, a small loop where they met the belt), not closed: the same
tube, open at one end, and the ribbon applies to them as to the closed front ones.

Collision: legacy Chaos collides particles, not faces (PerParticlePBDCollisionConstraint.cpp 167-190), and the ribbon's
particles are on the mid-surface, at its edges. The ribbon's collision thickness is set so the drawn inner face stays
out of a body of the thigh's radius r pressing on a cell's middle: c = sqrt((r + h/2)^2 + (a^2 + b^2) / 4) - r (h
the tube's thickness, a the particles' spacing across, b along): Grux (r 14.73, h 1.30, a 3.50, b 2.25) 0.79 cm, not
the garment's thickness. Self collision stays off; separate clothing assets do not collide with each other.

What the flags need:

- `--strap-config` / `secondary.strap_cloth.config`: unchanged keys, now acting on the ribbon. Stiffness on a 2-column
  ribbon: edge springs hold its length and width, bending resists folding along the strap (not a tube's cross-
  section any more), area the shear. The `thickness` key overrides the build's collision thickness at runtime: keep
  it at or above the ribbon's (`straps.<chain>.thickness_cm` in the profile record), or the drawn tube sinks into the
  thigh; the surface ride keeps the asset's authored thickness (HeroClothSurfaceRide.cpp), so a different runtime
  thickness also makes the ride and the solver disagree.
- `cloth_falloff.py --paint`: paints the asset's particles, whichever they are; the rebuild makes new assets with no
  anim drive maps, so repaint after it (the review fails an asked asset whose map is not painted).
- `--cloth-ride` / `set_ride`: no change. The ride pushes the asset's particles' targets out of the bodies with
  allowances from their rest depth; the ribbon's rest particles are inside the tube, half a thickness from its faces.
- The paint (`paint_for`): the same rule on the ribbon's particles. The seam hold (a particle at a belt vertex) no
  longer finds one (mid-surface particles), but the top rows are always held (PIN_ROWS), so the back straps' seam
  render vertices, bound to held triangles, keep their own skin.
- `cloth_strip_score.py`: reads particles; a ribbon row's two particles fall in the same or neighbouring bins, so the
  centreline is the mid-surface's. The rest shape it compares against is the ribbon's own rest.

Expected on the strip score after the rebuild, same config as r17a (edge 1, bending 0, area 0) and the r36 flags:
`rest_corr` falling from 0.86-0.87 (back) and 0.67-0.68 (front) toward the free chain's (0.48-0.61, 0.17-0.20 on the
dance), `bend_x_rest` at or under 1, `crinkle` near the free chain's (dance 13-20 deg per 10 cm), `arc_x_rest` within
1.02. If `rest_corr` stays high with bending 0 the hold is elsewhere (the drive, the held band, the velocity scales);
if the crinkle returns, raise bending (a ribbon's bending resists folds only).

What a second reading of the design against the repository and the engine source changed:
- Adopted: the derivation was rebuilt after it was shown to fail on Grux's real geometry (the knot and flap had
  folded the first version's ribbon 134-165 deg at rest and split rings into uniform rows): traced centreline, plane
  sections, ring rows plus spacing rows, carried axis, evened loose rows, fold refusal; the mirrored binding now
  solves the engine's swept-normal embedding (the plane projection had missed twisted rests by 0.09 cm); `ReadRibbon`
  bounds the rows (a sparse row id could have allocated without limit); the physical normals take the engine's sign
  ((P2 - P0) x (P1 - P0)); sphere self collision off (its vertex set is built once from the all-zero max distances);
  the collision thickness counts the cell's diagonal (a width-only allowance let the inner face sink: 0.83 < 0.89 cm
  on a sphere of 8 cm); the binding gate compares with the mirror per strap instead of a thickness rule; the duplicate
  check compares the asset's triangles too; `held_bones` matches ribbon particles at any distance.
- Not adopted (as they were): a failed creation after the asset is added to the mesh leaves it there (the build's
  `asset_pipeline.realize` deletes the whole duplicate on any failure); the section index is used across the build
  (read fresh before each call); the factory's physics asset is not copied (the build sets the collision bodies
  after).
- Open (needs the engine): the binding read back after the paint and after a save and reload; the knot's vertices
  bound by extrapolation, how they read where the held band ends inside the knot.

### Round 18, rendered (r41, ribbon, r17a config, falloff repainted; against r17a, tube)

The frames read the ribbon straps as looser and flatter, but the first strip score read them worse (dance `rest_corr`
0.92-0.97 against 0.67-0.87, crinkle 19-26 against 14-16). The score was misreading both strips:

- It binned single particles by their projection on the strip's overall axis. A row of the ribbon is two particles
  across a 3.5 cm width; on a strip that curves or twists, its two particles project to different places, so a bin held
  one edge of a row and not the other (bins of 2 to 6 particles on r41) and its mean sat up to half a width off the
  strip, in the same particles on every frame. The rest and the frames then shared a zigzag: read as curve kept
  (`rest_corr`) and as crinkle. The tube had the same split on a smaller scale (its rings cut by the axis, the knot in
  bins of 100-240 particles). The free chain was built on that zigzag rest, so it moved with the particle set too.
- Fix (`cloth_strip_score.strip_rows`, `bins_along`): bins take whole rows, a ribbon's rows by its storage (two or three
  particles a row, checked as rows: across the strip, evenly spaced, a path no longer than the strip), a tube's rings
  by their projections on a centreline refined from its own rows. Tested on a ribbon curving in the plane of its width,
  and on a tube and a ribbon of one arc, which now score alike.
- A like-for-like line (`tail:`): the same 78 cm up from the tip on any strip, whatever its held band or particle
  set, on the rows' centreline: shape departure after the best rigid fit, summed turning over the rest's, lower-half
  crinkle, curled-tip frames; with the free chain's beside them.

Corrected numbers, dance (cmu93) / walk (cmu07), per strap bk_l bk_r fr_l fr_r:

| | r17a tube | r41 ribbon | free chain (on r41's rest) |
|---|---|---|---|
| tail_bend_x, dance | 1.03 0.99 1.04 1.06 | 1.55 1.34 1.76 1.81 | 0.93 1.01 0.68 0.80 |
| tail_bend_x, walk | 1.07 1.18 1.19 0.94 | 1.43 1.75 1.61 1.47 | 0.40 0.46 0.48 0.50 |
| tail_crinkle (rest 21.6 tube, 13.9 ribbon), dance | 18.5 18.7 18.6 17.4 | 26.4 15.7 24.5 20.8 | 13.6 14.4 12.0 12.8 |
| tail_crinkle, walk | 16.2 26.7 15.4 16.0 | 17.8 52.4 17.6 17.5 | 6.6 8.3 7.7 9.8 |
| tail_shape_cm, dance | 1.97 2.12 2.23 2.22 | 1.82 1.47 2.60 2.26 | 1.90 1.47 1.47 1.38 |
| tail_hook frames, dance | 0 0 0 0 | 5 0 3 0 | |
| rest_corr (whole rows), dance | 0.35 0.48 0.32 0.28 | 0.56 0.58 0.56 0.48 | 0.35 0.49 0.70 0.76 |

Read: the tube keeps its rest curve (summed turning 0.94-1.19 of the rest's); the ribbon leaves it, but by curling
more (1.34-1.81, crinkle above its rest), not by hanging out straight like the free chain (0.40-1.01). Shape departure
after the swing is taken out is small for all three (1.4-2.6 cm over 78 cm), and `rest_corr` on whole rows no longer
separates anything (the free chain reads 0.35-0.78): the turning profile of these takes is mostly noise along a
nearly straight lower strap, so `tail_bend_x` and `tail_crinkle` are the numbers to read.

Nothing pins the ribbon: free particles at their max distance on 0-1.3 % of particle-frames; the tip at most 1.7 %
farther from the held rows than at rest (tethers); the anim drive painted on the top quarter only; held rows over
1.6-3.3 cm of drop (the tube's over 3.5-4.0: in both the knot below them is free).

Defects in r41 (particles and the review's penetration record, confirmed on the frames):
- curled tips: dance bk_l 5 frames (worst 174 deg), fr_l 3 (144); none on the tube;
- the walk's bk_r lower strap folds (tail crinkle 52) and passes into the calf and foot, 2-6 cm on frames 13-17 and
  46-48 (the tube 0): the ribbon swings where the tube did not, into bodies the cloth may not collide with there;
- the front straps' knot render vertices sit 0.4-1.0 cm inside the thigh from the first frame on (97-110 of 111
  dance frames over tolerance; the tube 0): the knot is free above the held rows and bound past its triangles' edges;
- twist flips (neighbouring rows' width turned past 90 deg): at most 3 frames; thinning: not measurable from the
  samples, none seen on the frames.

Next, not done here: a small bending stiffness on the ribbon (bending 0 lets a two-column ribbon fold at any row,
which is the extra curl), and the knot held (its rows are the ribbon's loose rows at the top).

### Round 18: the knot held, the ribbon to the tip (code; needs a rebuild and a render)

The knot held. `strap_ribbon.knot_rows`: the rows from the attachment before the strap's regular run (the first three
rings in a row; a lone ring inside the knot does not start it; never more than half the rows; 0 for a strap that starts
on its rings). `strap_cloth.hold_knot`: their particles painted max distance 0 (kinematic, the mechanism the held band
already uses) on top of the band, in the build, the plan and the duplicate's check alike. Offline on Grux: back straps
7 knot rows (15.5 cm), front 9 (20.0 cm). Every knot render vertex is then bound to a triangle whose three particles
are held, so it keeps its own skin (ClothingMeshUtils.cpp 1161-1168): bk_l 255, fr_l 453 vertices, among them the 58 and
150 bound past their triangle's edges. Past-edge bindings left on cloth-drawn vertices: 37-38 per strap (the tip's
taper and the side walls, worst barycentric -1.10).

What it costs, measured on r41's recorded animation targets against the cloth collision bodies (the ride's own measure,
`capsule_depth`): the back knots never go past their rest depth (at most 0.13 cm); the front knots do, because the
lifted thigh sweeps through the hanging knot: dance fr_l / fr_r on 91 / 96 of 111 frames, up to 18 cm; walk fr_l 52 of
79 frames up to 16 cm, fr_r 14 frames up to 3 cm. Held, a front knot is drawn where its skin is, the thigh passing
through it (r41's free knot was pushed out by the collision instead, at a 0.4-1.0 cm cost). `--build --knot-free` builds
without the knot hold (recorded in the spec) for that case. Read the dance's front knot on the render before keeping it.

The falloff's end: `cloth_falloff.distances` already measures s from the held particles (0 there, 1 at the farthest
free particle, straight-line distance). With the knot held, s = 0 at the knot's last row, so `end` 0.25 is a quarter
of the free strap below the knot: about 22 cm below the knot on the front straps (free strap ~88 cm) where it used to
end about 25 cm below the top, inside or at the end of the knot. Kept that way: the drive is a hold for the free
strap's attachment, and the free strap now starts below the knot. Straight-line distance stays (on the first quarter
of a hanging strap it is within a few % of the arc). Repaint after the rebuild (the new assets carry no drive map).

The ride (`--cloth-ride`, `set_ride`): it pushes the held particles' targets out of the bodies; the held knot is now
held particles, but its render vertices draw their own skin, so the visible knot does not follow the push; the push
of the knot's last row moves the first free rows, drawn from the particles. Where the thigh sweeps the front knot this
is a step at the knot's lower edge of up to the push. Run the front straps without the ride, or with the ride limit,
when the knot is held.

The ribbon to the tip (the walk's bk_r in the calf, 2-6 cm on frames 13-17 and 46-48). Not collision thickness: every
free particle stayed 0.74-0.81 cm out of the calf and foot capsules (the 0.79 thickness) on those frames. Not a missing
body: the cloth collision bodies are pelvis, thighs, calves and feet (7), the calf and foot among them. The vertices in
the calf were 5.7-8.5 cm past the ribbon's last row, bound by extrapolation from its last triangle, which turned 64-130
deg at the folded tip: the lever swung them into the calf. The derivation had stopped short of the tube's pointed tip:
it left out the tip's narrowing sections (under 0.5 of the median width) from the traced line, extended it by 1 cm
only, and dropped rows under 0.3 of the median width. Now the line is extended 15 cm past each end, so the tip's
vertices project onto it and get rows, and narrow rows at an end are kept at the floor width; offline the tube now
reaches 1.6 cm past the last row on every strap (3.9 before the floor, and r41's ribbon had 4 rows fewer: 44 against
48 back, 47 against 50 front). The fold itself remains (the bending rungs).

What should change on the `tail:` line after the rebuild (same config as r41): the curled-tip count (`tail_hook`) and
the lower-half crinkle are read on the particles and should move little from the knot hold (the knot is above the
78 cm tail); the tail now reaches the tip rows r41 lacked, so `tail_crinkle` may rise slightly at the tip; the shape
departure and `tail_bend_x` should stay within r41's ranges. The knot hold shows in the review's penetration record
instead: the front straps' free vertices over tolerance from frame 1 (97-110 of 111 on r41) should fall to the frames
where the free strap itself touches the thigh, and the knot's own crossings move to the held counts. The walk's bk_r
calf crossings should fall from 2-6 cm to the fold's own depth.

### Round 18, bending rungs (r42a-d: stiffness_bending 0.1 / 0.3 / 0.6 / 1.0 on the r41 build)

The rungs moved `tail_bend_x` little (dance 1.29-1.87, walk 1.40-1.63 at every value). Read from the captures and the
engine:

- The setting reaches the straps: each strap's running config reads back `bending_spring_stiffness` [1, 1] on r42d and
  [0, 0] on r41 (the asset's own config made the property: BendingStiffnessWeighted > 0 at build,
  ChaosClothingSimulationConfig.cpp 92-121; SetMaterial writes it, ChaosClothingSimulationInteractor.cpp 69-77).
- But the rungs were not evenly spaced: at the solver's 8 iterations x 4 substeps the 0..1 value is fitted to a
  per-projection coefficient (PBDStiffness.h 115-151) of about 0.0001 / 0.0009 / 0.008 / 1.0 for 0.1 / 0.3 / 0.6 / 1.0
  (0.9 / 0.95 / 0.99 give about 0.08 / 0.14 / 0.29). The rungs tested 0 against 1.0; the range between is 0.9-0.99.
- The springs: one distance spring per edge two triangles share, between the two opposite vertices
  (TriangleMesh.cpp 332-342; ChaosClothConstraints.cpp 814-841): on the two-column ribbon, per quad the other
  diagonal, per rung one chord from row k to row k + 2 on one rail. At 1.0 they hold (median strain 0.15-0.2 %,
  p95 3-9 %, against 1-3 % at 0), and the strip still turns 1.3-1.8 times its rest over the tail: a chord across a
  hinge changes only to second order in the fold near flat, so held chords still let the rows fold.
- Not contact: on frames with no particle within thickness + 0.5 cm of a thigh or calf body, `tail_bend_x` is the
  same as on all frames (dance 1.30-1.81, walk 1.13-1.64 clear). The feet's transforms are not in the captures, so a
  foot contact is not excluded.
- The tip reversals (`tail_hook`) are not one mechanism: of 37 flagged strap-frames, 19 had the tip descending and
  only 5 at the take's p95 speed; some are sharp terminal folds (dance r41 bk_l k 25: a rung folded 176 deg; walk
  r42c bk_r: quad diagonals folded 150-179 deg, edges at length), some a reversal spread over several mild hinges
  (dance r42d bk_l k 33: largest fold 23 deg). Not edge compression; floor contact not recorded.
- The free chain the tail is read against was not converged: at 8 projection iterations its links ran 13-16 % long
  (p95 37-44 %, up to 1.86x) and it read straighter than it is. At 32 (now `FREE_ITERATIONS`) its links stay within
  3-4 % (p95 10-13 %) and its `tail_bend_x` rises: walk bk_r 0.46 -> 0.62, dance bk_l 0.93 -> 1.19, fr_l 0.68 -> 0.93.
  On the dance the ribbon's 1.3-1.5 is then not far from a free chain's.
- The rest ribbon turns ~69-79 deg over the tail, and ~63 deg of it (34 net) is in its own plane: its two rails'
  lengths differ. Held edges keep that whatever the bending setting or a flatness ratio; it is the strap's authored
  course across its width. A flattened copy (every dihedral 0, edges kept) still reads `tail_bend_x` ~0.84.

Changes (code; a rebuild, then renders, decide):
- `cloth_strip_score.FREE_ITERATIONS` 8 -> 32 (the reference converged).
- `strap_ribbon._even_rails`: the rows evened (1-2-1 twice) after the axes are carried: the rest ribbon's largest fold
  21 -> 7.5 deg (back), 10 -> 7 (front). The rule is now `ribbon-3` (with round 18's knot and tip rows): a rebuild.
- Bending by elements, opt-in at build: `strap_cloth.py --build --bending '{"stiffness": s, "flatness": 1}'` sets the
  ribbons' Chaos config (`UHeroDynamicsTools.SetClothBendingElements`: bUseBendingElements, BendingStiffness and
  BucklingStiffness at s, FlatnessRatio and its High alike at 1, BucklingRatio 0), recorded in the spec and checked on
  the built configs (`bending_gaps`, from `ClothConfigs`). A dihedral constraint on every shared edge, rungs and
  diagonals, first order in the fold (PBDBendingConstraintsBase.cpp 44-81, 145-188). No runtime setter writes the
  element stiffness, so each value is a rebuild; the strap config's `stiffness_bending` must then be the built value
  (the readback says so by name).

Next rungs, in order (fresh session each): springs at 0.9 / 0.95 / 0.99 on the current build (config only); then
elements at the same per-projection strengths by rebuild. What neither can remove is the in-plane course above.

### Round 18: the tips pick up the body's motion (the frame's rotation is carried)

Note on r41: "the ends of the ribbon are picking up motion directly from the body making them jitter in space, when
they should be more free floating." r43d drew no strap note; measured, it has the same coupling.

Measured in world space (`cloth_strip_score` `follow:` line; scratch counterfactuals beside it): the last two rows'
mean against their skinned target (the tip carried rigidly with the belt), both band-passed above 1.5 Hz (a free
~85 cm strap at gravity x2 swings at ~0.9 Hz, so above that a free end lags and filters the body's motion).
`follow` = zero-lag least-squares gain of the tip's horizontal velocity on the target's (1 = rides the body, 0 =
ignores its quick motion). The free chain (velocity scales 1) and the same chain carried at the strap's scales
(`carry_step`, the solver's pre-step move, below) are the references.

| per strap bk_l bk_r fr_l fr_r | r41 | r43d | chain carried 0.375 / 0.375 | free chain |
|---|---|---|---|---|
| follow, dance | 0.56 0.55 0.28 0.26 | 0.44 0.56 0.27 0.42 | 0.64-0.72 | -0.05-0.07 |
| follow, walk | 0.44 0.57 0.56 0.56 | 0.53 0.46 0.44 0.64 | 0.63-0.75 | -0.09-0.25 |
| best lag, frames | 0 (fr_r dance 4) | 0 (walk fr_l 10, weak) | 0 | 2-10 or none |
| tip motion above 6 Hz, cm, dance | 0.84 0.85 2.14 1.83 | 0.90 0.94 2.17 2.42 | 0.90-1.47 | 0.48-0.63 |
| tip motion above 6 Hz, cm, walk | 0.61 0.51 0.80 0.85 | 0.63 0.51 0.92 0.74 | 0.43-0.54 | 0.25-0.45 |

(Read on every recorded frame, the take's late last sample included; `contiguous`, below, now drops it, which moves
`follow` by up to ~0.05; "tip motion above 6 Hz" is horizontal, the scorer's `shake_cm`.) So every strap tip rides
the body's quick motion at zero lag with about half to three quarters of the gain the carry alone produces, and
shakes above 6 Hz as much as the carried chain or more, two to four times the free chain. r43d's bending and knot
changes did not change it. On the frames (r41 and r43d dance k 25-30, r43d walk k 26-31, cropped to the straps) the
tips change place in steps between consecutive frames in time with the hips and the lifted knee, rather than
trailing them: on the dance k 28-29 the front tips jump from the feet to beside the shin in one frame.

The mechanism (UE 5.9 source). Once per frame, before the substeps, `FClothingSimulationSolver::SetReferenceVelocityScale`
splits the reference bone's frame-to-frame motion into an applied part (linear scale x its translation, angular scale x
its rotation, ChaosClothingSimulationSolver.cpp 1202-1212) and the rest (1313-1314), and builds from the rest a rigid
`PreSimulationTransform` about the bone (1321-1324). `ApplyPreSimulationTransforms` moves every particle's position by
it and turns its velocity (1764-1765, 1871-1872), the old animation targets too (1771, 1878). The reference bone is the
clothing asset's common ancestor of its weighted bones (ClothingAsset.cpp 1042-1146) in world space
(ChaosClothingSimulationSkeletalMesh.cpp 233-245), read each update (ChaosClothingSimulationCloth.cpp 1003-1006), the
scales from the cloth's config (1134-1138, defaults 0.75 at 44-46), the reference-bone space (44, 1195-1198). At
0.375 / 0.375, 62.5 % of the belt's translation and rotation is applied to every particle as a teleport, the tip
included, with no lag: the strap is carried, not hung.

Which part does it: the frame's rotation. Of the body's motion at the tip above 1.5 Hz (horizontal 4.1-4.6 cm rms on
the walk, 6.8-8.2 on the dance), the belt's translation is 1.4 / 1.7 cm and its rotation, on a ~90 cm lever, 3.3-3.8 /
6.2-8.0 cm. Chain counterfactuals on the recorded belt (bk_l; the other straps alike):

| linear / angular scale, damping | follow walk / dance | above 6 Hz walk / dance, cm | trail along travel, walk, cm |
|---|---|---|---|
| 0.375 / 0.375, 0.05 (the renders) | 0.67 / 0.64 | 0.48 / 0.99 | +2.4 |
| 0.375 / 1.0, 0.05 | 0.03 / 0.04 | 0.07 / 0.20 | +2.4 |
| 1.0 / 0.375, 0.05 | 0.57 / 0.59 | 0.46 / 1.05 | -16.6 |
| 1.0 / 1.0, 0.05 | -0.09 / -0.03 | 0.06 / 0.26 | -16.4 |
| 1.0 / 1.0, 0.019 | -0.04 / -0.14 | 0.11 / 0.35 | +0.7 |

Front straps at 0.375 / 1.0: follow 0.17-0.19 walk, 0.03 dance (against 0.70-0.72 at 0.375 / 0.375), above 6 Hz
0.07 / 0.13 cm (against 0.55 / 1.47), trail unchanged. (trail: the tip's mean offset from its target along the belt's smoothed travel while it moves over 20 cm/s; negative =
behind; the walk's belt runs 177 cm/s.) The angular scale alone sets the coupling; the linear scale alone sets the
trail. The global damping takes velocity out in the solver's frame (PBDEvolution.cpp 316-334, 455-457), so with the
translation applied (linear scale 1) it is a drag on the walk's world speed and the strap streams back 16 cm: that is
the known cost of raising the linear scale (flowing back on a walk, dragged between the legs). Raising the angular
scale does not touch it.

The change: `"angular_velocity_scale": 1.0, "fictitious_angular_scale": 0.0` in the strap config, linear 0.375 and
damping 0.05 unchanged. The fictitious (centrifugal, 1662-1673) force's angular input depends on the config's
`FictitiousForcesModel` (1330-1345): `Legacy` uses the carried rotation (0 at angular 1), but `FullScale`, the default
of a new UChaosClothConfig (ChaosClothConfig.h 479; older configs migrate to `Legacy`, ChaosClothConfig.cpp 226), uses
the whole rotation, and `AppliedScale` the applied one, which angular 1 would raise. The readback does not report the
model, so the scale goes to 0 with it (the applied factor is min(2, scale), 1327): with the rotation no longer carried,
the cloth simulates in a non-rotating frame and no fictitious force belongs there under any model. Every other cloth
of the hero already runs angular 1.0 (Grux_APEX's readback).

Not changed by it: the front straps' held rows ride the thigh (below), the translation carry (1.4-1.7 cm of the
body's quick motion at the tip, and the footfalls' vertical jolt, which a taut strap carries anyway), and the
point-based wind's drag on a particle's velocity normal to the surface, which acts in the solver frame when wind
adaptation is above 0 (ChaosClothingSimulationSolver.cpp 1676-1691).

A second reading of this diagnosis against the engine source changed: the fictitious force model (above, adopted:
the scale to 0); the scorer reads a take up to its first gap in time (`contiguous`: both r43d takes' last sample comes
two frames after the one before; dropping it moves walk bk_l's `follow` 0.53 -> 0.48); `follow` is a gain along the
body's motion, so a tip moving as much at right angles reads 0 and the line now carries `shake_cm` (horizontal world
motion above 6 Hz of the same rows) and the free chain's beside it. Noted, not changed: the carry is about the previous
reference origin, on the previous simulated position (so a trailing tip's lever differs from its target's); the
recorded positions are component space, and both takes' component did not move or turn; the scratch chain damped
velocity by the per-substep factor where PBD integrates the displacement (the coupling numbers do not depend on it,
the trail numbers do a little); the effective ratios assume steady 30 Hz with no hitch (both takes report a constant
solver delta).

Ruled out, from the same captures:
- max distance: the tip's is 366-412 cm, never within 0.5 cm of binding;
- the anim drive: its stiffness map is non-zero on 25-26 of a strap's 96-100 particles (the top quarter), the damping
  range is 0;
- tethers: unilateral and at rest length when hung, like the reference chain's links, which does not follow;
- the ride on the back straps: their held rows' simulated minus skinned position is 0.000 cm. The front straps' held
  rows ride the thigh 4.4-4.5 cm rms on the walk, 6.0-6.4 on the dance (0.25-0.54 cm above 6 Hz): a second, smaller path for the front straps only,
  left as is (render ladder, rung 2);
- leg contact: a tip row within 1.8 cm of a leg body on 0-15 of 79-111 frames; the shake on clear frames is the same as
  on contact frames (dance 1.07-2.57 vs 1.29 cm);
- the tip bound past the last row (r41): r43d's ribbon reaches the tip and its particles carry the same coupling;
- substeps against the 30 fps capture: the carry is one move per frame, the capture samples once per frame.

Render ladder (r43d build and paint as they are, both takes, every rung with the r43d flags `--cloth-particles
--cloth-collision asset --cloth-ride all --ride-limit none --ride-free off` and the r43d `--garment`; only the strap
config changes; score with `python Scripts/cloth_strip_score.py <dir> <r43d dir>`):
1. r44a: r43d's strap config with `"angular_velocity_scale": 1.0, "fictitious_angular_scale": 0.0`. Pass: `follow`
   within 0.15 of `free_follow` (under ~0.2) on every strap, `follow_lag` no longer 0 or `follow_c` under 0.3, and
   `shake_cm` at most half of r43d's (walk 0.5-0.9 -> under 0.45, dance 0.9-2.4 -> under 1.0 on the back straps); the
   walk's tip trail and the review's leg crossings no worse than r43d's.
2. r44b (only if r44a's front straps miss while the back ones pass): r44a with the front straps not ridden
   (`--cloth-ride` naming every ridden asset but the two front straps), to read what the ride's held rows add.
3. r44c (only if the walk's straps stream back or cross the legs in r44a): r44a with `"linear_velocity_scale": 1.0,
   "damping": 0.019` (the same drag on the walk's speed, 0.375 x 0.05, with none of the translation carried).

## The accepted strap set-up (round 18, rendered as r45; the profile's defaults)

r45 (r44a's config) read `follow` -0.06 to 0.24 on the walk and -0.14 to 0.14 on the dance, `shake_cm` about half of
r43d's, and drew no strap note on either take. It is now what `HeroProfiles/ParagonGrux.json` records, so a build, a
paint and a review with no flags reproduce it:

| r45's flag | where it lives now |
|---|---|
| `strap_cloth.py --build --enable --knot-free --bending '{"stiffness": 0.99, "flatness": 1}'` | `secondary.strap_cloth`: `enabled` true, `knot` "free" (new key, written by the build), `bending` (the build's own record); `strap_cloth.build_options` takes each from the record when its flag is left out (`--disable`, `--knot-held`, `--bending none` turn them off) |
| `--strap-config '{...}'` | `secondary.strap_cloth.config` (kept across a rebuild, as before) |
| `cloth_falloff.py --paint '{"assets": {each strap: {"end": 0.25, "stiffness": 0.45, "damping": 0.0}}}'` | `secondary.cloth_falloff` (as the paint writes it); a plain `cloth_falloff.py --paint` paints the recorded assets |
| `set_ride.py` + `--cloth-ride all --ride-free off --ride-limit none` | `secondary.cloth_ride`: `{"assets": {"*": true}, "push_free": false}` and no `held_limit` (`"*"` alone in the profile is now every asset of the mesh rendered, as `--cloth-ride all`) |
| `--cloth-collision asset` | `secondary.cloth_collision.assets`: the duplicate's five clothing assets true (path `asset`; the licensed mesh keeps the source) |
| `--garment '{"linear_velocity_scale": 0.75, "angular_velocity_scale": 1.0, "fictitious_angular_scale": 1.0, "max_distance_scale": 2.0}'` | `secondary.garment` |
| `--cloth-particles` | stays a flag: it records the particles (what `cloth_strip_score.py` reads), it sets nothing up |

The hand-set keys (`garment`, `cloth_collision`, `cloth_ride`) are their counted overrides' values, as every other
hand-set key; `strap_cloth` and `cloth_falloff` are the tools' own records. `secondary.strap_cloth` is the record the
r45 build wrote (read from its log), plus `knot` and `config`.

What each step writes into the profile (a session that restores the profile afterwards should find it unchanged when
the build is the same):
- `strap_cloth.py --build`: `secondary.strap_cloth` whole (the rebuilt record; `config`, `enabled`, `knot`, `bending`
  as they were), and `secondary.cloth_falloff`'s `painted` record dropped: the rebuilt clothing assets carry no anim
  drive map, so the review refuses to render until it is painted again, and a render without the drive's set-up
  (`--no-dynamics`) is no longer refused in between (it refused only a recorded paint).
- `cloth_falloff.py --paint`: `secondary.cloth_falloff.painted` written back (the same mesh and digest).
- `mocap_review.py`: nothing.

The ride and the garment now also reach every other run that takes the review's cloth set-up from the profile: the
site contract take (`site_contract_capture`, through `mocap_review.cloth_spec`) rides Grux_APEX's held rows on the
licensed mesh, and the dynamics drive (`pie_dynamics_drive`, the verification tiers) runs Grux_APEX with the garment's
velocity and max distance scales. Neither was rendered with them here.
