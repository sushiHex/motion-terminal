# The planted knee bends more than the source's (#110, round 23)

Issue: on the cmu07 r2 07_01 walk the planted knee sits 5-20 deg more bent than the source's and re-bends after the
heel lands (Phase right, review 60-64: 34.3 29.1 26.7 33.0 39.0 against the source's 31.8 25.7 24.6 25.1 28.4).

Outcome: no code change. The excess is the price of the bodies' foot geometry under a pelvis height the swing and
trailing legs need. Every pelvis-side correction tried moved the error somewhere else (below).

## Method

Offline replays of the leg plan (`mocap_retarget_run.leg_plan`, the code at origin/main):

- Aurora and Grux: their recorded leg inputs (`Saved/.../legs/*_legs.json`). The replay matches the round-22
  render to within 0.2 deg on the left knees and 1.05 deg on the right.
- Phase: it has no recording. Its legs were rebuilt from the round-22 render, then taken back to a bake by the
  invariant the two recorded bodies hold: the bake keeps |hip -> ankle| = k x the source's, to within 0.3 %
  (median ratio 1.1338-1.1382, k 1.1364). The replay's knee is within 2.3 deg of the render.

The knee's excess over the source, broken down along the pipeline one step at a time, 120 fps:

- prop: the bake against the source (the retarget's IK, proportions).
- stance: the widened stance (`mocap_stance`).
- drop: the pelvis reach's drop (`mocap_reach`).
- lift: the hold's vertical move of the planted ankle.
- horiz: the hold's horizontal move (anchor or approach).

## Decomposition (walk, deg; "held" = mean over the contact's held frames, "end" = its last 16)

| body | contact | where | excess | prop | stance | drop | lift | horiz | lift cm |
|---|---|---|---|---|---|---|---|---|---|
| Aurora | l 69-117 | held / end | +8.5 / +16.2 | +0.6 / +0.6 | +1.0 / +2.1 | +2.0 / +5.7 | +4.9 / +7.1 | 0.0 / +0.6 | +0.69 / +0.98 |
| Aurora | l 204-244 | held / end | +5.9 / +8.2 | +1.0 / +1.4 | +0.9 / +1.5 | +0.3 / +0.8 | +3.9 / +4.7 | -0.2 / -0.2 | +0.57 |
| Aurora | r 271-311 | plant / held | +3.4 / +1.6 | +1.0 / +1.9 | +0.5 / +0.9 | 0 / 0 | +2.6 / -2.3 | -0.6 / +1.2 | +0.62 / -0.19 |
| Grux | l 69-117 | held / end | +11.1 / +19.8 | -0.5 / -0.8 | +5.4 / +8.9 | 0 / 0 | +6.2 / +6.4 | 0.0 / +5.4 | +0.93 |
| Grux | l 204-244 | held / end | +10.2 / +15.8 | -0.7 / -1.5 | +5.4 / +8.0 | 0 / 0 | +5.2 / +5.3 | +0.3 / +4.0 | +0.83 |
| Grux | r 139-179 | held / end | +5.8 / +7.8 | -1.3 / -2.8 | +5.7 / +8.5 | +2.3 / +5.4 | -2.8 / -9.1 | +1.9 / +5.8 | -0.30 / -1.18 |
| Grux | r 271-311 | held / end | +5.8 / +5.7 | -2.3 / -3.4 | +7.6 / +10.1 | +2.7 / +5.6 | -5.0 / -13.9 | +2.8 / +7.3 | -0.52 / -1.70 |
| Phase | l 69-117 | held / end | +11.1 / +17.7 | -1.3 / -1.4 | (in bake) | +2.8 / +8.3 | +9.3 / +10.0 | +0.3 / +0.7 | +1.32 |
| Phase | l 204-244 | held / end | +9.1 / +11.3 | -1.2 / -1.6 | | 0 / 0 | +10.1 / +12.4 | +0.2 / +0.5 | +1.39 |
| Phase | r 4-49 | held / end | +7.7 / +10.1 | +0.9 / +1.2 | | +0.2 / 0 | +6.3 / +8.4 | +0.2 / +0.4 | +1.17 |
| Phase | r 271-311 | plant / held | +6.1 / +8.2 | +0.6 / +1.1 | | 0 / 0 | +5.7 / +6.8 | -0.2 / +0.3 | +1.39 / +1.16 |

What the decomposition shows:

- The bake's knee follows the source's within 1-2 deg (prop).
- The lift owns the excess. The hold pins the planted sole to the floor (`mocap_pivot.pivot_leg`: the anchor at
  floor_z and `want_for`/`pose_for`, then `_solve` from the unchanged hip). Through the stance the bake's sole sits
  below the floor by 0.6-1.4 cm (Phase about 1.2 throughout), so the hold raises the ankle by that much. Near a
  straight leg, 1 cm of lost reach costs 8-20 deg.
- Grux's widened stance adds 5-10 deg. Its 7-10 cm per foot keeps his thick lower legs apart.
- At the end of each plant, the pelvis reach's drop adds up to 8 deg, including the 1 cm release-rate drop.

Why the sole sinks:

- The retarget sets the hips at the target's retarget-pose ankle height plus k x the source hips' height above its
  own pose ankle (`mocap_retarget.leg_scale` / `pelvis_motion_settings`, `gz = At - k As`). The IK foot follows the
  hips at k x the source's hip -> ankle.
- When the target's sole is on the floor in the walk, its ankle stands higher than in its pose: Aurora 13.9 cm
  (pose 13.0), Grux 23.7 (22.3), Phase 11.7 (10.3). The source's rises less, even scaled by k.
- The ankle's height over the sole depends on the foot's own geometry and its turn, which leg length does not scale.
- The sign changes with the take. On the 93_03 Charleston (ball contacts) Aurora's bake floats instead: lift -0.1 to
  -1.4 cm and planted knees 1-6 deg straighter than the source. Grux's lift there ranges from -2.0 to +1.3 cm.

So knee angle is not an invariant these bodies can keep through the whole stance. With the sole on the floor and the
hips at the leg-scaled source height, the knee absorbs the target's foot geometry.

## What was tried (offline, same replays)

| variant | mean held excess | pre-plant re-bend (deg/frame, c-10..c) | regressions |
|---|---|---|---|
| eased pelvis raise where a planted knee bends past max(10, bake, source), bounded by every planned leg's straight floor | Phase r 271: +7.8 -> -0.9; Grux l: +11.4 -> +3.7 | Phase l 204: 8.4 -> 11.3; Aurora l 69: 4.2 -> 5.9 | the swing leg's pre-plant dip deepens; Phase knee min 6.5 -> 0.0; pelvis offset change up to 0.68 cm per review frame (was 0.16-0.29) |
| the same, no planned knee made straighter than the lesser of its plan and its source | most gains gone (only Phase r 271 +7.8 -> +2.1) | Grux l 69: 7.6 -> 8.1; Grux r 271: 2.8 -> 3.8 | as above, smaller |
| constant raise by the median held lift (what a retarget offset would do) | Phase r 271: +7.8 -> +0.9 | Phase r 271: 5.8 -> 3.0 | heel reversals 0 -> 1 on three Phase contacts (the pre-plant hover is back: Phase r heel 1.4, 1.4, 2.0, 0.8 cm before landing); 4 Phase frames at 0 deg; the reach's drop grows to 0.9-1.5 cm |

All of these are blocked by the same thing. During nearly every frame of the stance the other leg is either planted
or in its 42-frame approach, near straight at heel strike or terminal stance. Raising the hips straightens that leg
past its source, or keeps its heel off the floor.

## Unproven

- Phase's numbers rest on the rebuilt bake (the k x source invariant), not a recording.
