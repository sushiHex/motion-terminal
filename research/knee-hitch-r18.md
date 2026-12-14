# The knee hitch on the 07_01 walk (Grux, round 18)

Note, verbatim: "there is a hitch in his leg on the walk animation that needs to be fixed. it happens when his knee
goes straight on leg extentions."

## Measured (r2 bake, before the fix)

Knee flexion = the angle between hip -> knee and knee -> ankle (0 straight). Grux at 120 fps from the arm stage's
recording of the bake (thigh and calf after the pivot), the CMU source from its tibia's local turn:

| leg | frames at exactly 0 deg | what put them there | release |
|---|---|---|---|
| left | 65-85, 119-120 | the contact pivot: wanted ankle 0.006-0.99 cm past reach (both-phase 69-117 and its ramps) | 85 -> 86: 0 -> 5.7; 120 -> 122: 0 -> 2.3 -> 9.4 |
| right | 48-52, 174-182, 303-314 | the pivot at the end of each ball phase (0.004-1.35 cm past reach) | 52 -> 54: 0 -> 9.8 -> 14.6; 182 -> 184: 0 -> 9.3 -> 16.2 |
| right | 112-113 | the bake's own leg solve at heel strike (not a pivot frame) | 111 -> 112: 13.2 -> 0 (source 32 -> 30 deg) |
| left | 303-307 | the same, at heel strike | 302 -> 303: 14.1 -> 0 (source 33 -> 30) |

On the r43d review (30 fps, frame k = bake frame 4k) the same spans: right k12-13 at 0 then k14 14.3 deg; left
k29-31 13.9 -> 0 -> 8.0; right k27-28 33.3 -> 0. Read on the frames (legs cropped, consecutive): the rear leg stands
as a straight column on k12-13 and is bent at k14; on k29-31 the rear leg straightens fully at k30 and bends again.

`Scripts/knee_hitch.py` (frames locked straight while the source bends past 10 deg): 26 left / 15 right at 120 fps;
7 left / 5 right on the r43d review. The source's own knee sits at 0 deg on other spans (its solve holds a knee at
its joint limit at terminal stance), so the plain second-difference "hitch" number does not separate the body from
the take (source 25.8 / 20.6 deg at 30 fps, Grux 32.4 / 35.4); the source-relative count does.

Aurora: her pivot clamps left 65-85 too (up to 1.43 cm), but her review samples carry no calf or foot, so her knee
was not measured.

Why Grux: his stance is widened 7-10 cm per foot (mocap_stance, his thick lower legs; Aurora 1-1.6 cm) and the
pivot pulls his floating feet down to the floor (entry heights to 2.3 cm, ankle moved up to 5.7 cm), both asking
more of a leg the bake already left near straight. Ruled out: a twist flip (the knee stays in its plane), the source
(30 deg there), a later stage (the frames match the pivot's clamp list exactly).

## The fix

A two-bone leg at full reach is singular; rotation keys cannot hold a plant and bend a knee whose ankle is at or past
reach (the 'both' phase pins the sole's midpoint, so no foot roll is free either). `Scripts/mocap_reach.py` lowers
the pelvis by the least eased amount that keeps every planned ankle within the leg's reach at a bend of
min(10 deg, the source's), and the pivot solves its plan from the lowered hips. Rejected: a soft-IK reach (it moves
planted feet off their anchors and regressed the stance clearance fixture), a blanket smoothing of the legs, a
constant pre-bake pelvis offset (cannot see the pivot's frame-specific wants).

## Next bake

`python Scripts/mocap_intake.py cmu07 2 --stage retarget --record-arms --record-legs`, then
`python Scripts/leg_replay.py Saved/MotionTerminalTests/mocap/cmu07/r2/retarget/legs/cmu07_r2_ParagonGrux_legs.json`
and `python Scripts/knee_hitch.py <review dir> --canon Saved/MotionTerminalTests/mocap/cmu07/r2/convert/07_01.canon.json`.
The retarget row's `pivot.knee.final` and the review's locked-while-the-source-bends count should read 0.

## Round 19: "legs still have a jutter just before the heel plant" (both bodies, r45)

Measured per heel plant from the leg records (120 fps, the 24 frames before each labelled contact; raw bake, stance,
final, beside the CMU source's FK and its heel proxy, `mocap_evaluate_run.source_landmarks`):

* **In the bake itself (the retargeter):** both bodies' swing knees are straight (0 deg) for most of the ~20 frames
  before each plant (Grux left 45-75, Aurora left 46-65): the leg goals are past reach through late swing. The heel
  then reverses about 0.1 s before contact (frame c-12): Grux left at 191 -> 192 moves forward -1.11 -> +0.27 cm per
  frame, Aurora -0.33 -> +0.75, where the source heel goes +0.23 -> +0.83 and never reverses (heel accel in the
  0.15 s window: Grux 23800 / 17700 cm/s^2 left / right, Aurora 18300 / 13400, source 9900 / 9800; forward reversals
  7 / 4 and 9 / 10 against the source's 1 / 2). It is the sole pitching down (about 2 deg per frame) about a heel that
  sits behind and below the ankle while the ankle slows: re-solving the ankle onto the reconstructed goal still leaves
  the reversal (-1.30 -> +0.13 on Grux). Ruled out as its cause: the stance (it changes the knee, not the heel's
  path), the pelvis reach (the drop is smooth there), the foot's retarget pitch (Grux's sole stands 11.5 deg toes-up at
  his plants, Aurora's 3; laying it flat by a constant foot-local turn left every reversal count unchanged).
* **In the contact pivot's entry ramp:** the 4-frame linear blend to the planted pose put the correction in over the
  last 33 ms: the heel's vertical speed reversing inside it (Grux left 65-69: -0.65 -> +0.24 cm per frame as it lifted
  a heel 0.9 cm under the floor; Aurora: 0 -> -1.05 as it pulled her sole 2.2 cm down), the sole laid flat 13 deg in
  4 frames, a knee dip 22.7 -> 10.0 -> 18.0 deg (Grux) / 22.4 -> 10.0 -> 18.1 (Aurora), then a dead stop at contact.

Changed: the run's ramps (`mocap_pivot.RAMP_FRAMES`, 15 frames) ease the contact's own correction onto the bake's
swing with smoothstep weights (C1 at both ends), instead of blending toward each frame's planted pose. Rejected after
replay: the same blend lengthened (doubled the pelvis drop: it asks the anchored pose of straight-legged swing
frames), and an approach that re-aims the planted landmark onto the source heel's path into the plant (cut the heel's
acceleration 15-50 % but not its reversals, and dropped a Charleston knee to 0.02 deg).

Not fixed here: the bake's c-12 heel reversal (above). It needs the swing's foot to arrive along a path that does not
swing its heel backward: a change to the retargeter's leg goals / foot rotation, to be measured on the next bake.

### Round 19, part 1: the legs scale by the leg

Why the swing goals were out of reach on both bodies: the retargeter scaled the pelvis's travel and the leg goals'
x, y by r, target over source pelvis height (Grux 1.30, Aurora 1.23 on 07_01), while their legs (hip to ankle, both
91.8 cm) are 1.13x the source's (80.8 cm on 07_01, 86.6 on the Charleston). The bodies' ankles stand far higher than
the source's (median 25-27 / 17-19 cm against 5-6), which inflates r. At the source's own extension a goal at r asked
1.14 (Grux) / 1.08 (Aurora) of the leg.

Changed (`mocap_retarget.leg_scale`, `pelvis_motion_settings`; `mocap_retarget_run`): k, target over source leg
length (thigh -> calf -> foot) from the two retarget poses, scales the goals' x, y (Scale Goals) and, through the
Pelvis Motion op (scale_horizontal = scale_vertical = k / r, translation_offset_global = ((k/r - 1) T0.xy, At - k As +
Pt - k Ps), affect_ik_vertical 1), the pelvis's travel and the hips' height above the ankles. Where r stood for two
things it is split: k for the stride (goals, travel and root motion, stance goal spacing, the slide band), r for the
body's size (the Pelvis Motion op's own ratio, the arm swing's hand travel budget). Both bodies' k is the same on a
take (equal legs), so they travel alike; the review's camera fits every bone of every body either way.

Host side, the approach into each plant (`mocap_pivot` approach, `APPROACH_FRAMES` 30): the planted landmark arrives
along the source's same landmark's path into the plant (scaled by k), the foot turning from the bake's onto its
contact pose, eased in from the bake's swing; every run-mode ramp frame keeps its sole on or above the floor.
Replayed on the r45 leg records (still r-scaled bakes, so the approach scaled by their stride ratio there): walk heel
reversals before the plants 7 / 4 -> 1 / 8 (Grux; the right one rose), 9 / 10 -> 1 / 2 (Aurora) against the source's 1 / 2; heel
acceleration 23.9k / 17.6k -> 13.7k / 10.0k (Grux), 18.2k / 13.2k -> 11.5k / 10.8k (Aurora) against the source's
9.9k / 9.8k; swing soles never below the floor. On those r-scaled bakes the legs cannot reach the source-shaped path
without the pelvis dropping 3-4 cm (walk) and 3.4-5 cm (Charleston), which is what the k scaling removes.

### Round 19, plant3: what the r46 (k-scaled) raw bake still got wrong

The r46 bake carried k (walk 1.1364, Charleston 1.0596; both bodies' legs are 91.77 cm, the segments differ: Aurora
46.43 + 45.34, Grux 60.29 + 31.48, and the render's world positions match the bake's). Its raw bake still locked
knees straight while the source bent (120 fps: Aurora left 39 frames, Grux left 101, right 27; 0 after the host
stages). Decomposed against k x the source (the take's own joint chain turned as the import turns it):

- the pelvis bone lands at exactly k x the source's (0.00 cm over the take);
- the ankle, measured from the pelvis, sits at k x the source's (the goals: Blend to Source x, y, then Scale Goals);
- the hips, measured from the pelvis, sit 5.9 / 6.1 cm (Aurora) and 4.6 / 4.4 cm (Grux) BEHIND k x the source's along
  the travel, steady over the take: the two pelvis bones sit differently over their hips, and the Pelvis Motion op
  places the pelvis bone, not the hips. Predicted from the retarget poses (k x the source's pelvis-to-hips offset less
  the target's): 6.11 cm (Aurora), 4.97 (Grux). The late-swing foot ends up that much further ahead of its hips;
- the vertical: Run IK places the goal at the moved thigh plus span x the source's thigh -> foot drop (span 1.1346 /
  1.1382 left / right on 07_01, the straight retarget legs' chain ratio, within 0.2 % of k), and Offset Goals adds
  the stance offset turned by the goal's rotation. That model fits the raw ankle to 0.00 cm on every bent frame of
  both bodies on both takes. The stance offset was laid sideways in the target foot's retarget-pose frame, but the
  goal turns with the source foot's turn from its retarget pose, 25.6 / 27.4 deg on 07_01's planted frames (21-23 deg
  of tilt on 93_03): the sideways offset tipped Grux's ankles 0.65 / 1.17 cm low (3.0 cm offset; 2.0 / 2.2 cm on
  93_03 with 5.6 cm) and Aurora's 0.84 / 0.94 cm high. The span ratio is not the cause (rejected: 0.2 %).

Changed: the Pelvis Motion op's `translation_offset_local` carries k x the source's pelvis-to-hips offset less the
target's (in the target pelvis's retarget-pose frame, so it turns with the pelvis: the op turns it by
source turn x target initial rotation, checked on the bake to 0.0001 deg), and `translation_offset_global.z` is
At - k As; the stance offsets are laid in the goal's frame on the foot's planted frames (the lowest quarter of the
source ankle), level there to 0.04-0.23 cm (walk) and 0.13-0.88 (Charleston). Host side, the approach follows the
source path whole over the last 19 frames (42-frame window, full from 0.55): Grux's raw right heel, with its heel
23.7 cm behind the ankle, steps back from 18 frames before the plant at 271 (15 before 139) as the foot pitches
down, and the 12-frame whole span carried that into the plan.

Replayed on the r46 leg records with the raw bake rebuilt as the changed retargeter would give it (hips moved, goals
per the fitted model, the leg re-solved in its own bend plane):

| | raw locked vs source (r46 -> new) | pelvis drop max (cm) | final heel pre-plant fwd reversals 120 / 30 fps (source) |
|---|---|---|---|
| walk Aurora L / R | 39 -> 0 / 0 -> 0 | 2.36 -> 0.13 | 1 / 0 , 2 / 0 (1 / 0, 2 / 0) |
| walk Grux L / R | 101 -> 0 / 27 -> 0 | 0.37 -> 0.92 | 1 / 0 , 3 / 0 (1 / 0, 2 / 0; r46 8 / 2) |
| Charleston Aurora L / R | 0 -> 0 / 0 -> 0 | 0.02 -> 1.46 | 2 / 3 , 10 / 3 (2 / 2, 8 / 4) |
| Charleston Grux L / R | 0 -> 0 / 8 -> 0 | 0.42 -> 1.27 | 3 / 3 , 11 / 5 (2 / 2, 8 / 4) |

Travel unchanged (hips 406.7 cm on the 316-frame walk for both bodies, as r46). The raw planted soles still sit
below the floor (median, walk: Grux -1.91 -> -1.25 cm, Aurora +0.86 -> -0.66; Charleston Grux -2.96 -> -1.11, Aurora
+1.39 -> +0.30): the stance offset's tip had lifted Aurora's by chance; what is left follows the foot's own
turn from its retarget pose (above), which this change does not touch. The new drops sit where the source leg is
itself near straight (walk 306-315 and 177-183, Charleston 196-203).

### Round 19, plant4: the r47 bake's two failed checks

- The Charleston's motion check failed its travel row (pelvis travel 8.69 deg off the source's at frame 353 on
  Aurora, 7.08 at 219 on Grux; r46 0.0). Read on the r47 leg records: the pelvis bones' travel reproduces those
  numbers exactly, the hips' (thighs' midpoint) is 0.001 deg off on both. plant3 placed the hips at k x the source's
  on purpose, so the pelvis bone now swings about them by the turning pelvis-to-hips offset wherever the body turns
  in place (15 cm of travel against a 5-6 cm offset). The row now follows the hips (`mocap_retarget._travel_point`),
  the point the retargeter maps; the band is unchanged and the row still fails hips that travel another way. The
  worst segment (89.58 / 98.66 deg, forearm to hand) and end effector (16.5 / 16.7 deg, foot) were the r46 rows'
  values too (89.58 / 98.66, 15.7 / 15.8): not the failing criteria.
- The walk's evaluation failed parity: Aurora's PIE posed probe read frame 0's pose one second after frame 105 was
  set, with the editor ticking at 9.5 fps (delta_time 0.105 s), while the sampler moved: the bake was complete (the
  retarget stage passed). The probe is now read again, up to five times a second apart, before stale_pose judges the
  last read, which still fails a probe that never moves.
- Knee minimum 0.02 / 0.73 deg on Aurora's walk: on frames 118 / 183, where the source's own knee is at 0.00; no
  frame on any leg is straighter than min(10, source) - 0.5 deg. The floor follows the source down to straight.

## The r44 bake (with the pelvis reach), replayed from its leg records

`leg_replay.py` on the recordings reproduces the render's numbers (Grux 07_01 at 30 fps: hitch 23.3 deg at frame 11,
25.5 at 50; largest step 26.1 at 11, 24.8 at 60).

| take, body | pelvis drop max / mean (cm) | pivot frames past reach, off -> on | knees locked while the source bends, off -> on (120 fps) | min knee on |
|---|---|---|---|---|
| 07_01 Grux | 1.69 / 0.54 | 22 + 26 -> 0 | 26 + 15 -> 0 | 9.3 / 9.1 deg |
| 07_01 Aurora | 1.93 / 0.40 | 21 + 0 -> 0 | 33 + 0 -> 0 | 10.0 / 10.0 |
| 93_03 Grux | 0.72 / 0.18 | 0 + 3 -> 0 | 7 + 28 -> 0 | 10.0 / 10.0 |
| 93_03 Aurora | 0.43 / 0.07 | 0 -> 0 | 0 + 7 -> 0 | 13.3 / 7.4 |

The largest knee change between 120 fps frames on 07_01 is now 8.4 deg (Grux left, frame 44) against the source's own
12.3. The remaining 30 fps steps are not at the drop's edges (the drop moves at most 0.12 cm per frame there):

* right frame 50 (bake 196-204) is the source's own: its knee lets go of its joint limit at toe-off (0 -> 10.2 ->
  20.6 deg over 197-200; plain hitch 20.6 at 30 fps); Grux follows it;
* left frame 11 (bake 40-48) and right frame 60 (bake 236-244) are heel strikes: the bake's swing knee extends at
  ~8 deg per 120 fps frame and stops within two frames as the foot lands (left 34.3 -> 27.5 -> 19.1 -> 16.1 -> 16.2;
  right 22.4 -> 14.4 -> 10.0 -> 10.1, there at the 10 deg floor), where the source decelerates over ~10 frames
  (36.2 -> 32.6 -> 29.2 ...). Without the reach the same frames ran into 8 / 6 deg (r43d steps 32 / 33). On the frames
  the knee stays bent through the landing; the stop reads as a quick plant, not a lock. Its cause is the swing's
  speed into a planted foot (stride and leg goals in the bake), not the pelvis reach.

Bob: the hips' vertical travel is unchanged (07_01 Grux 6.83 -> 6.80 cm peak to peak, Aurora 6.50 -> 6.44; the
largest 30 fps second difference 1.09 -> 1.11 cm), so the drop adds no visible bob.

The r44 review renders exited 1 on dynamics_ok: every dynamics sub-check passed but the plate yield's track_misses.
Grux's smoothed plate yield read its track from the take's bake-only (_nodyn) render of 2026-11-29, before this bake
moved his belt and thighs (up to 1.69 cm / 7.9 deg on 55 of 79 frames of 07_01, 0.71 cm / 4.2 deg on 34 of 111 of
93_03; short of clearance on 0 frames). `reference_mismatch` compared only fps, pre-roll and revision, so a reference of an earlier bake passed it
and the render failed only at its end. It now also compares each body's bake (`bake_id`: the saved package's
sha256), refusing before the render.
