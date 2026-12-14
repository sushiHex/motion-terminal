# The heavy weapons' follow-through: the 07_01 axes "weightless like styrofoam" (round 39)

Note on the round-39 walk render (cmu07 07_01, `captures/mocap/cmu07_r2_07_01_review_r39`), verbatim: "the heavy
weapons should have a bit more weight and should have more weighty follow through on the swings. not feel weightless
like styrofoam." In the same round Aurora's sword passed on both clips ("sword has a nice weighty feel now"); Grux's
93_03 weapons drew no complaint.

## 1. Measured in the note's terms (r39 capture, 30 fps, frames 3-74)

Swing angles against the chest (spine_03): the arm is the shoulder-to-hand direction's angle in its own principal
plane; the weapon is the grip-to-tip direction's angle in the same plane. Lag: the cross-correlation of their angular
velocities (sub-frame). At each reversal of the arm (its angle low-passed at 4 Hz): how much later the weapon turns
back, and how far past its own place at the arm's reversal it carries.

| weapon | arm swing / weapon swing (deg p2p) | weapon behind the arm | at the arm's reversals: late (frames) / carried on (deg) |
|---|---|---|---|
| Aurora sword (passed) | 38.3 / 41.5 | +0.18 frame (6 ms) | +0.20/+0.04, +1.87/+0.52, +0.44/+0.23, +0.30/-0.03 |
| Grux left axe | 35.0 / 28.5 | -0.01 frame (0 ms) | -0.16/-0.01, -0.09/+0.01, -0.35/+0.02, -0.10/+0.02 |
| Grux right axe | 28.1 / 38.4 | +0.44 frame (15 ms) | +0.22/+0.03, +1.65/+0.75, +0.38/+0.10, +0.52/+0.16 |

(`weapon_swing_score.py`'s follow row; the lag is the haft read in the arm's plane. Read against the haft's own plane
the left axe gives -0.10 frame: either way under a frame.)

Tip speed per half swing (chest frame): the left axe's tip peaks on the same frame as the wrist in all three whole
half swings (26/25, 41/41, 58/58); the right's in one of three (42/42), earlier in one (53 against 59).

Frames looked at: contact sheet of Grux, frames 18-70 every 2nd, and every frame of 28-39 (the right arm's reversal at
33). The near (left) axe translates with the hand and keeps its attitude to the forearm through the back-swing end
(30-31) and the turn forward; the far (right) axe pitches with the forearm and stops with it at 33-34. Nothing in
the frames swings on after the hand.

Reading: the hypothesis holds. The axes ride the hand with no lag (under half a frame, 17 ms) and no follow-through
(at most 0.75 deg past the arm's extreme, the left axe 0.02): the zero-phase heft adds neither by design (its impulse
response is symmetric and positive). The passing sword reads the same: it is light, and moves as a light object
should; the axes move exactly as it does. Checked and not the cause: the swing amplitude (the axes' tips travel 78 and
101 cm in the chest frame against the sword's 96.5, their arms 28-35 deg against 38); the wrist doing the work instead
of the arm (the right axe swings 38 deg on a 28 deg arm swing, but its relative angle trails the arm's velocity
slightly, -0.22, and is not in phase with the swing, so it is not a wrist flick that a heavy weapon would forbid; the
left axe swings less than its arm). The body's reaction to the weapons' mass was not measured here.

## 2. The design (Scripts/mocap_retarget.py, follow_plan in finish_held_props)

A heavy weapon in a hand is a mass on a spring (the grip): it is turned late and carries on after the arm turns back.
Per held prop with `heft_follow_hz` in carry.json ({prop bone: Hz}, the weapon's natural frequency on the grip: the
lower, the heavier; only beside a `heft_hz`), the heft's accepted result goes through a causal second-order low-pass
w^2 / (s^2 + 2 zeta w s + w^2) (bilinear, prewarped; zeta `HEFT_FOLLOW_ZETA` 0.5: a step overshoots 16 % and comes
back under 3 %, no ringing), in the heft's frame (component for both heroes). The hand turns about itself to carry
it, as the heft does, so the grip never leaves the palm.

- A layer ON the heft, not inside it: a low-pass of the heft's result (its own fades back to the arm included), held
  back locally to the HEFT'S RESULT (never the raw arm) where it would cross a guard, then scaled (1, 0.75, 0.5,
  0.25), then left. So the heft's own record is as before, bit for bit, and a prop without the key is untouched
  (Aurora's sword).
- Guards, as the heft's against the arm without the finish: the jerk band (the steadied reading and allowance the heft
  set), the clearances, the whip run, the lift (no higher than the arm without the finish), the hand's whole turn off
  its own under 20 deg (the follow's share eased so the heft's turn plus the follow's stays under it), and the tip's
  chest-relative range kept 0.9, read inside the take less 0.15 s at each end. One more, the heft's own reason: the
  tip's motion in space above 5 Hz no higher than with the heft alone (0.02 cm of rounding beside it).
- The follow's own share (its wrist bound, its hold) eases over 0.12 s, not the heft's 0.04: switching a ~10 deg layer
  in and out over 0.04 s is itself a 5-10 Hz twitch. The first version did exactly that on the dance (left axe capped
  on 401 of 442 keys): its tip above 5 Hz in space went 1.62 (the heft alone) to 2.35 cm rms, past the arm without
  any finish (2.04). Two intermediate versions also cut the follow to the heft's own share key by key: re-eased over
  0.12 s it widened the fade around the heft's held keys at the walk's end and cost the right axe its range (0.88); at
  the heft's own 0.04 s it re-made the heft's fast fade on top (right axe tip above 5 Hz 0.45 -> 0.51 cm). The follow
  low-passes the heft's result, which already fades smoothly, so it takes no such cut.
- Why the range is read inside the take: on the 07_01 bake the right axe's whole range at 2 Hz is 0.85 of the arm's,
  but inside the take the follow keeps the heft's swing (42.3 against the heft's 41.9 deg): the shortfall is the
  take's last extreme, which the hand reaches in its last frames and a causal lag cannot reach before the take stops.
  The guard is unchanged in what it protects (a swing flattened), measured where a causal response can show it.
- The warm-up: a past of `heft_follow_pad` keys (the discrete pole's own decay to 1e-4): the take repeating when it
  loops (`heft_loops`: the seam continues the motion in place and direction within half the largest step near the
  seam; a closing key equal to the first is an engine loop's and is set back to the first), else the first key
  travelling back at its first step's speed. Neither bake loops: the 07_01 weapons turn 41-56 deg from the last key
  to the first, so the playback already pops there; the follow changes that seam only by its offset at the last key.

Taken over the alternatives:
- the low-pass (damping on absolute angular velocity) over the spring with damping on the RELATIVE velocity, (2 zeta w
  s + w^2) / (...): at the walk's 0.9 Hz swing and fn 2 Hz the relative form lags about 3 deg of phase, the low-pass
  33 (about 100 ms): the lag is what the frames lack. The low-pass also drags behind a steady turn (2 zeta / w x the
  turn rate, 9 deg at 113 deg/s): accepted, within the 20 deg bound, and a heavy weapon lagging a fast turn is the
  intent.
- the component frame (the heft's) over the chest frame: the chest frame keeps a little more range (43.5 against 42.3
  deg on the right axe) but filters the weapon against a torso that is itself turning; the inertia is in space.
- zeta 0.5 over 0.7: at 2 Hz and 0.7 the right axe's swing inside the take keeps 0.92 of the heft's (38.4 against
  41.9 deg), at 0.5 all of it (42.3) with 95-103 ms of lag; 0.4 swings wider still (44.2) but its step comes back
  past the target by 6 %: a wobble.

Offline sweep (the heft's input from the walk's record, 120 Hz, no guards; lag of the weapon's swing behind the
arm's own weapon, ms):

| fn Hz | zeta 0.5 left / right | zeta 0.6 | zeta 0.7 |
|---|---|---|---|
| 1.5 | 136 / 144 | 149 / 150 | 161 / 155 |
| 2.0 | 95 / 103 | 113 / 113 | 119 / 118 |
| 2.5 | 73 / 78 | 84 / 86 | 94 / 96 |
| 3.0 | 64 / 64 | 70 / 70 | 78 / 76 |

## 3. A second opinion (an independent model asked to attack the measurement and the design)

Taken:
- the local hold restored the RAW arm, removing the approved heft with the follow (its replay of the first version:
  the dance's left axe held back on 421 of 442 frames): the follow is now a layer on the heft, held back to the heft;
- the score's follow row guessed the weapon's sign from a zero-lag correlation (a 400 ms delay read as a lead) and did
  not unwrap the angle (a rigid haft 180 deg off the arm read as 150 ms late, 22 deg past): both read in the arm's
  plane with one sense of turning, unwrapped; a still or ill-conditioned track is reported as not read; unmatched
  reversals are counted (tests);
- the warm-up's odd reflection mirrored later events into the past (a step 120 keys in moved the start by 9.5 %) and
  its length came from the continuous decay time (wrong near Nyquist): the first key travelling back at its first
  step's speed, the length from the discrete pole;
- the loop test: an engine loop's closing key (equal to the first) failed it, and the tolerance came from the whole
  take's fastest step: the closing key handled, the tolerance from the seam's neighbourhood (tests);
- 'past' is how far the weapon carries on after the arm turned back (a pure delay reads as carry too): named so, with
  the weapon's swing beside the arm's to say whether it also swings wider.
Noted, not acted on:
- the shoulder-to-hand reference is the arm, not the orientation the filter drives (an elbow can make a phase on its
  own): the bake's proof below reads the final weapon against the arm without the finish as well;
- quaternion components filtered and renormalised: 0.04 deg off filtering the angle at 20 deg of swing, 0.2 at 35
  (its synthetic check);
- the component frame lags baked body turns, which actor rotation outside the animation would not: none in these
  takes; the 20 deg bound limits it;
- the re-time and the floor clearance run after the follow and are bounded by their own turns, not re-checked against
  20 deg in total (as with the heft, round 26); no floor clearance is configured for Grux;
- no translational inertia (an accelerating grip at a fixed orientation turns nothing), no body reaction, roll and
  swing filtered alike, and axe-against-axe clearance measured but not gated;
- the intake's resume digest does not include carry.json or the retarget module: run the retarget stage explicitly.

## 4. On the host (arm_swing_replay's inputs, the four round-2 arm records, carry.json as committed)

Measured on the 120 Hz arm the replay makes (weapon_swing_score's follow, jitter and range on the final frames; "heft"
is the arm as the last bake shipped it, the record replayed with no follow). The 93_03 records were written before
round 26's last heft change: the base commit itself replays them as DIFFERS FROM their record, so the dance is
compared with the base commit's replay (620c906), not the record.

| record | weapon | unchanged? | behind the arm (ms) | turns back after the arm (ms) | carries on (deg, max) | tip above 5 Hz in space (cm rms / max) | tip range kept | hand off its own (deg) |
|---|---|---|---|---|---|---|---|---|
| cmu07 Aurora | sword | finish record identical to the bake's | 5 | 25 | 0.2 / 0.6 | 0.64 / 5.2 | 0.93 | 5.3 |
| cmu93 Aurora | sword | finish identical to the base commit's | -5 | -16 | 0.5 / 1.2 | 1.87 / 7.7 | 0.91 | 16.8 |
| cmu07 Grux | left axe | heft as before; follow at scale 1, held on 29 keys | 1 -> 50 | -6 -> 92 | 0.01 -> 1.7 (3.1) | 0.44 / 1.83 -> 0.46 / 1.82 | 0.95 -> 1.02 | 3.0 -> 15.1 |
| cmu07 Grux | right axe | heft as before; follow at scale 1 | 11 -> 110 | 23 -> 132 | 0.25 -> 5.1 (6.1) | 0.79 / 6.12 -> 0.49 / 2.19 | 0.96 -> 0.87 (0.93 inside the take) | 2.9 -> 15.6 |
| cmu93 Grux | left axe | heft as base; follow at scale 1, held on 121 keys | -9 -> -6 | -10 -> -9 | 0.17 -> 0.15 (0.5) | 1.62 / 3.40 -> 1.63 / 3.40 | 0.937 -> 0.933 | 9.9 -> 13.0 |
| cmu93 Grux | right axe | heft as base; follow at scale 1, held on 38 keys | -11 -> -1 | -14 -> 10 | 0.25 -> 0.72 (3.0) | 2.20 / 5.78 -> 2.16 / 5.78 | 0.973 -> 0.971 | 11.8 -> 20.0 |

The arm without any finish, for scale: cmu07 Grux left / right 1 / 17 ms behind, tips 0.78 / 1.16 cm above 5 Hz.
Every guard of the follow clears at scale 1 on all four Grux arms: no new jerk band frame, no deeper clearance, no
longer whip run, no higher lift, the range inside the take 0.93-0.99, the hand within 20 deg, the tip in space above
5 Hz within 0.02 cm of the heft's. On the walk the re-time then takes one half swing of the right axe (keys 71-152)
on top of the follow. The dance gets little follow (its axes are held to the heft on 38-121 keys and capped near the
wrist bound): no worse, not visibly heavier.

## 5. Open

- The right axe on the walk misses the take's last extreme: over the whole take its range is 0.87 of the arm's (0.93
  inside it). The last 0.15 s of the render is where to look.
- The lag is read against the shoulder-to-hand direction, not the hand: an elbow can add phase of its own.
- The walk does not loop (41-56 deg from the last key to the first); played as a loop it pops at the seam as before.
- One walk, one dance: heft_follow_hz is a judgement per weapon, stated with its why in carry.json.

Score the next render: `python Scripts/weapon_swing_score.py <before capture> <after capture>`: its follow row.
