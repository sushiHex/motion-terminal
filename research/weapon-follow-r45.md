# The follow on the 93_03 dance (round 45): held in part, in the frame it keeps most in

Note on the round-45 render of the 93_03 Charleston, Grux: "weapons should feel a bit heavier still." The walk
(07_01) follow from round 39 (research/weapon-follow-r39.md) was approved; Aurora's sword passed on both takes and
must not change.

## 1. Measured (r45 capture, 30 fps; weapon_swing_score.py follow row)

| | lag | turn-back late | carry-on past the arm's turn-back |
|---|---|---|---|
| left axe | -6 ms | -5.7 ms | 0.14 deg (max 0.47) |
| right axe | 0 ms | +11.8 ms | 0.61 deg (max 2.75) |

The walk reads 50-110 ms and 2-5 deg. On the dance both axes turn with the arm, so they read light.

## 2. Why: what held the follow back (host replay of the re-recorded cmu93 Grux arm record)

Per guard, the keys the follow's hold took back (finish record `follow.held.by_guard`):

| | jerk band | clearance | lift | keys held | keys whose share fell |
|---|---|---|---|---|---|
| left axe | 0 | 121 | 0 | 121 | 427 / 442 |
| right axe | 0 | 26 | 12 | 38 | 345 / 442 |

The whip run, the tip's range, the wrist bound and the tip's jitter did not refuse it: scale 1 passed on both sides.
The wrist bound (`(cap - own) / dev`) cut the share on 222 (left) and 163 (right) keys, but at the arm's reversals
it left 0.65-0.98 of the follow. The hold left 0.00 at 8 of the left axe's 9 reversals.

The clearance hits are real. Over the arm without the finish (signed clearance less the 1 cm allowance), the whole
follow would put the left axe up to 23.3 cm inside the neck's capsule and 15.9 cm inside the head's. The heft it
rides on clears both by 1-30 cm. So the guard is not misreading the motion and must stand. Two things in the follow
itself were the problem:

1. A held key dropped ALL of the follow, even where most of it would have cleared.
2. The hold widens each held key over 3 sigma of 0.12 s before it eases back. Narrower widening (1 or 0 sigma) was
   tried: the share then changes sharply, the jerk band fires (keys 169-333), and the follow falls to scale 0.25,
   or on the right is refused. So the widening stays.

The component frame (the heft's frame for Grux) also lags the torso's own turns and bounce. On the Charleston that
asked the left axe's follow for up to 44 deg, and that is what swings it into the neck.

## 3. The change (Scripts/mocap_retarget.py)

- `heft_hold_to(limits, n, dt, ease_s)`: `heft_hold` with a share per held key. With every limit at 0 it is
  `heft_hold`, and `heft_hold` now calls it.
- `follow_stage`: a key a clearance or the lift holds keeps the most of the follow found to pass there, bisected
  `HEFT_FOLLOW_PART_STEPS` (8) times, all held keys at once. A key's turn depends only on its own share: the filter
  and the wrist envelope come from fixed inputs, then a per-key min and slerp. A jerk-band key is still held in
  full, since the band reads three keys at once. The whole take is checked again at every scale, as before. The
  bisection finds a passing share, not a proven maximum: a blade's arc can enter and leave a capsule. That
  whole-take check is what protects the result.
- `follow_side`: the follow is run in each `HEFT_FRAMES` frame from the same applied heft, the heft's frame first.
  The frame whose applied follow turn has the larger mean (`delivered_mean_deg`) is kept; a tie keeps the heft's
  frame. The record carries `frame` and `frames` (each frame's outcome).
- The record's `held` gains `by_guard`, `kept_mean`, `kept_none` and `share_mean`. The plan gains
  `wrist_bound_keys` and `share_mean`.

Delivered follow (mean applied turn, deg):

| | component | chest | kept |
|---|---|---|---|
| walk left | 7.05 | 2.20 (scale 0.75) | component |
| walk right | 7.14 | refused (held on every key) | component |
| dance left | 2.68 | 3.74 | chest |
| dance right | 4.32 | 8.11 | chest |

## 4. Host replay (arm_swing_replay inputs, the four round-2 records, carry.json as committed)

"before" is fc196e3 on the same records: it matches each record's recorded finish. Follow measures are read
on the final 120 Hz arm (chest frame) by weapon_swing_score.follow.

| record | prop | lag ms | late ms | carry deg (max) | tip jitter >5 Hz cm | tip range kept | hand deg |
|---|---|---|---|---|---|---|---|
| 93_03 Grux | left | -6.0 -> 11.0 | -8.9 -> 26.1 | 0.15 -> 0.44 (0.48 -> 1.37) | 1.63 -> 1.62 | 0.93 -> 0.93 | 13.0 -> 19.9 |
| 93_03 Grux | right | -0.6 -> 59.1 | 9.8 -> 51.4 | 0.72 -> 1.95 (2.98 -> 3.68) | 2.16 -> 1.83 | 0.97 -> 0.95 | 20.0 -> 19.9 |
| 07_01 Grux | left | 50.2 -> 93.0 | 92.3 -> 133.0 | 1.71 -> 2.67 (3.13 -> 3.13) | 0.46 -> 0.45 | 1.02 -> 1.03 | 15.1 -> 15.1 |
| 07_01 Grux | right | unchanged: 109.7 | 131.9 | 5.14 (6.09) | 0.49 | 0.87 | 15.6 |
| 07_01 Aurora | sword | finish record identical to the recorded one | | | | | |
| 93_03 Aurora | sword | finish record identical to the recorded one | | | | | |

On the walk, the left axe's 29 held keys (take start and end: clearance, 6 by the lift) now keep 0.80 of the
follow instead of none, so the left axe gets heavier, still inside the walk's 50-110 ms / 2-5 deg. One more re-time
half then qualifies on it (keys 206-270). The right axe is unchanged.

## 5. Second opinion (an independent model asked to attack the diagnosis and design)

Taken:
- Select the frame on the motion delivered, not on "share x scale". The two frames ask for different motions, so
  their shares have different denominators.
- Run both frames from the same heft. `follow_stage` no longer mutates `turns`; it returns `_turns`.
- Describe the bisection as "a passing share", not "the largest". Rely on the whole-take check at each scale.
- Choosing the frame alone cannot keep the walk unchanged once the partial hold runs. That is true, and the walk's
  left axe is reported above.

Not taken: deflecting the follow sideways around the neck instead of shortening it, and letting the forearm carry
part of the lag where the wrist bound binds. Each moves the grip and needs new clearance and lift geometry; that
is a separate design. The second opinion also noted that the wrist budget `(cap - own) / dev` is conservative. The
exact composed bound differs by under 0.02 of share on this take (mean need 0.834, exact 0.842, left).

## 6. Open after the first pass

- The dance's left axe is still light: lag 11 ms, carry 0.44 deg. In the chest frame it is held on 102 keys (98 by
  a clearance, 4 by the lift, keeping 0.41 of the follow there), and the wrist bound cuts it on 99 keys (the hand
  at 19.9 of 20 deg). More weight there needs the arm to carry part of the lag, or the follow deflected around the
  neck.
- The walk's left axe changes (section 4). It is heavier, still inside the walk's range, but it needs a look on
  the next walk render.

## 7. The arm carries what the wrist cannot (second pass, on the stride-by-leg-length bake)

Records: the arm records the r16 bake at 5a933b5 wrote (stride scaled by leg length). The 93_03 Grux record replays
to the same follow as the round-45 one: the hold-back counts did not change (before the first pass: 121 keys
left, all by a clearance; 38 right, 26 by a clearance and 12 by the lift; after it, in the chest frame: 102 left,
98 + 4; 6 right, all by the lift).

The design (`follow_arm_split`, `frames_with`'s arm, `follow_stage`'s two tiers):
- Where the hand would turn past `HEFT_MAX_DEG` off its forearm, the least eased share of the follow's swing of
  the haft that brings it back within is carried by the whole arm. The arm turns about the shoulder with the
  elbow's bend kept (the upper arm's finish), and the hand and its weapon ride it. The roll about the haft stays
  at the wrist. The weapon's attitude is unchanged; its grip moves with the arm.
- Every guard reads the moved arm: the clearances (the weapon's, and the gated forearm and hand pieces), the lift,
  the jerk band, the whip run, the tip's range and jitter, and the hand's travel against the arm swing's budget
  (`travel_over`). Where a grip moved, the guard also reads the other side's weapons and arm, as that side's
  finish left them: no deeper into them than the arm without the finish or the heft (`pair_deeper`, per pair, on
  the intake's per-station radii). The re-time and the floor re-check the wrist and the other side where an arm
  moved.
- Two tiers. First the follow within the wrist's envelope, held as in the first pass. Then the arm's share beyond
  it, held back on its own where it crosses a guard, never below the first tier. That second tier is applied whole
  or not at all; otherwise the first tier's ladder runs as before. The arm only adds.

Planning the whole follow at once, without the envelope, was tried first and rejected: it asked so much more that
its holds took the 93_03 right axe from 59 ms late to none. Reading the other side on every key (not only where a
grip moved) was also rejected: it held 8 keys of the walk's wrist-only right follow. That changed `arm_swing`'s
choice between its two whole-arm runs, which reads `arm_score`, and so changed the walk's arm itself (left axe
93 -> 16 ms).

Replay (before = 5a933b5 on the same new records; the follow measured against the arm without the finish, as the
viewer compares it):

| record | prop | lag ms | late ms | carry deg (max) | tip jitter cm | tier applied |
|---|---|---|---|---|---|---|
| 93_03 Grux | left | -6.0 -> 11.0 | -8.9 -> 26.1 | 0.15 -> 0.44 (0.48 -> 1.37) | 1.61 -> 1.60 | wrist (arm tier held on 32 of 33 keys by the other axe) |
| 93_03 Grux | right | -0.6 -> 59.1 | 9.8 -> 51.4 | 0.72 -> 1.95 (2.98 -> 3.68) | 2.12 -> 1.81 | wrist (arm tier, up to 15.6 deg at the shoulder, into the other side on 20 keys) |
| 07_01 Grux | left | 50.2 -> 93.0 | 92.3 -> 133.0 | 1.71 -> 2.67 (3.13) | 0.46 -> 0.45 | wrist (never bound) |
| 07_01 Grux | right | unchanged: 109.7 | 131.9 | 5.14 (6.09) | 0.48 | wrist (never bound) |
| 07_01 / 93_03 Aurora | sword | finish identical to the recorded one | | | | |

So on these two takes the arm tier is refused: on the Charleston the two arms swing past each other, and a grip
dragged by the lag runs into the other axe. The dance stays at the first pass's numbers.

## 8. Open after the second pass

- The 93_03 left axe stays light (11 ms, 0.44 deg) and the right one is at the bottom of the walk's range (59 ms,
  1.95 deg). What holds them now is geometry, not a wrist bound: the neck and head capsules (left) and the other
  axe (both, once the arm moves). Moving the follow sideways around those (a deflected path) is the remaining lever.
- The weapon-pair guard reads only where a grip moved. A follow the wrist takes alone is not checked against the
  other axe, as it never was (the heft is not either); on the round-45 dance the heft alone already brings the axes
  closer than baked on many keys (station spheres, a conservative proxy).
- The second side's heft is checked against the first side's moved arm only where an arm moved.
