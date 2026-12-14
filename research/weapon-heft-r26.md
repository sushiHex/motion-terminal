# The held weapons' heft: the 93_03 sword "too light", the 07_01 axes "jitter" (round 26)

Notes from the round-15 review, verbatim: Aurora, Charleston (cmu93 93_03): "her sword is moving as though its way too
light, especially the tip of the sword it jittering around in places, when it should feel heavier and more spatially
dampened." Grux, walk (cmu07 07_01): "the weapon movement should be smoother through space. there is still some
jitter coming through." Aurora's walk passed.

Data: the round-15 review captures (`captures/mocap/cmu93_r2_93_03_review_r34`, `cmu07_r2_07_01_review_r34`, 30 fps,
render frame k = bake frame 4k; their samples.json records every frame's hands, forearms, chest and held prop bones),
the round-14 ones (`_r28`), the source takes' canonical files and the round-15 retarget records. The TIP is the
held_props capsule's far end. Every number in section 1 is `Scripts/weapon_swing_score.py` on the r34 captures (the
first and last 3 frames left out); "above 5 Hz" is the tip less its zero-phase 2nd-order Butterworth low-pass at 5 Hz.

## 1. The notes in their own terms (measured, r34)

| weapon, take | tip above 5 Hz, world rms / max (frame) cm | chest rms / max | velocity power above 5 Hz (world) | frames over 3 cm | turn about the grip / grip travel above 5 Hz (cm rms) | turn accel p95 (deg/s2) |
|---|---|---|---|---|---|---|
| Aurora sword, 93_03 | 4.00 / 18.55 (27) | 4.13 / 18.20 | 6.4 % | 36 (worst 24-30, 94-96) | 3.59 / 1.18 | 6232 |
| Grux right axe, 93_03 | 3.73 / 12.15 (15) | 3.59 / 11.57 | 3.4 % | 44 (worst 11-16, 94-97) | 3.10 / 1.67 | 5612 |
| Grux left axe, 93_03 | 1.95 / 5.11 (25) | 1.50 / 5.22 | 1.5 % | 12 (24-28) | 1.64 / 1.41 | 3623 |
| Grux right axe, 07_01 | 0.88 / 2.02 (41) | 0.78 / 1.73 | 0.9 % | 0 | 0.76 / 0.24 | 1454 |
| Grux left axe, 07_01 | 0.55 / 1.39 (70) | 0.40 / 0.89 | 0.4 % | 0 | 0.40 / 0.26 | 1311 |
| Aurora sword, 07_01 (passed) | 0.81 / 1.76 (70) | 0.79 / 1.80 | 1.1 % | 0 | 0.68 / 0.22 | 1631 |

- "Jittering in places": the Charleston sword's tip speed at frames 23-30 runs 449, 703, 1342, 1495, 720, 480, 694,
  388 cm/s (chest frame): a flick, a stop and a second kick. In the frames (contact sheet of 20-31, looked at) the
  blade goes from pointing back and up to level in two frames (25 -> 27), holds level at 28, then drops at 29-30; at
  94-97 it sweeps and stops dead.
- "Too light": everywhere the tip's fast motion is the weapon TURNING about its grip, 1.7-3x the grip's own travel
  (walk 2.8-3.2x): the wrist and forearm turn the weapon faster than a heavy one can be turned.
- Grux's walk is subtle (no frame over 3 cm; the right axe's tip 0.88 cm rms in space, 2.02 at most, about the passing
  sword's 0.81 / 1.76 and on a 141 cm haft). His right wrist (hand against forearm) carries 10.8 % of its turn above
  5 Hz against the sword's 3.2 % and his left's 0.8 %: the forearm and the hand twitch against each other.
- Round 15's re-time did not touch the Charleston (r28 and r34 are identical there) and moved the walk's jitter
  little (Grux right chest 0.85 -> 0.78 cm).

## 2. Where it enters (measured)

The hand's chest-relative turn on the capture against the source's (CMU `rclavicle` .. `rhand` local rotations, the
same frames, sampled every 4th of 120 Hz), share of the angular velocity's power above 5 Hz:

| | source raw | source low-passed 6 Hz (the shipped fix's wrist cutoff) | capture |
|---|---|---|---|
| Aurora right, 93_03 | 4.4 % | 1.4 % | 11.0 % |
| Grux right, 93_03 | 4.4 % | 1.4 % | 4.4 % |
| Grux right, 07_01 | 17.5 % | 1.2 % | 1.1 % |

On the Charleston the bake carries more fast turning than the cleaned source (Aurora 8x), as much as the raw source
at frames 23-25 (124 against 122 deg/s above 5 Hz at 24) and more at 26-28 (248 against 184 at 26). The worst frames
sit at the ends of damp_whip's spans: Aurora's runs bake 104-367 (review 26-92) with an 18-frame raised-cosine fade
in and out; Grux's right starts at 56 (review 14), his left at 95 (review 24). Frames 24-25 are the undamped flick the
span keeps (its first reversal), 26-30 the fade that hands the arm over to the damped one (the damped wrist's tip is
up to 77 cm off the undamped's over the span). On the walk (no whip span) the hand's chest-relative turn is no
noisier than the cleaned source: what remains is a 1-2 cm residue spread over the take.

## 3. The design (Scripts/mocap_retarget.py, heft_plan in finish_held_props)

A held weapon has mass: its orientation cannot change faster than the hand can torque it. Per armed arm whose held
prop has a heft (carry.json `heft_hz` {prop bone: Hz}), first in the finish, on the arm as it ships:

- the prop's orientation, in its arm's chest frame or the component frame (`heft_frame`), is low-passed by a critically
  damped filter (two equal first-order poles: a mass on a critically damped spring, never overshooting, so no wobble
  of its own), run forward and back (zero phase: no lag, timing kept; its impulse response is symmetric and positive,
  so the tip never rings past where the hand took it). `heft_hz` is the whole filter's half-power frequency, solved
  exactly for the discrete section (`heft_pole`);
- the hand turns about itself to carry the filtered orientation: the weapon stays rigid in the palm, the wrist takes
  the difference; that difference stays under HEFT_MAX_DEG (20, damp_whip's wrist bound) on every frame, by blending
  back toward the hand's own turn over a smoothed envelope where the filter would want more;
- guarded like the re-time: no new weapon jerk band frame, no clearance deeper past its allowance, no longer whip run,
  no higher lift, and the tip's chest-relative range keeps HEFT_RANGE_KEEP (0.9) of itself (a filter that never
  overshoots rounds the extremes); else the arm's heft is scaled (1, 0.75, 0.5, 0.25), then left, recorded;
- the re-time and the floor clearance then run on the hefted arm; an arm without a heft is bit for bit as before.

It composes with damp_whip (the arm's high band inside fast runs) rather than replacing its wrist share: the heft
smooths the orientation whatever the stages before it did, the fades included; the grip's own travel (1.1-1.7 cm above
5 Hz on the Charleston) is the arm's and stays.

Why the component frame for the configured rungs: "smoother through space" is the tip in space; filtering against the
chest leaves the chest's own bob and twist on the weapon (offline, Grux's walk axe 0.60 cm in space at 2.5 Hz chest
against 0.44 component).

## 4. Offline (the heft on the r34 capture's own transforms, 30 fps; the guards not run)

| rung | Aurora 93_03 world rms / max, frames over 3 cm | Grux right 93_03 | Grux left 93_03 | Aurora walk | Grux right walk | Grux left walk | wrist max (deg) |
|---|---|---|---|---|---|---|---|
| r34 | 4.00 / 18.55, 36 | 3.73 / 12.15, 44 | 1.95 / 5.11, 12 | 0.81 / 1.76 | 0.88 / 2.02 | 0.55 / 1.39 | |
| 1: Aurora 2.5, Grux 2.0, component | 1.89 / 7.21, 5 | 1.99 / 4.81, 14 | 1.45 / 3.09, 1 | 0.36 / 0.73 | 0.40 / 0.98 | 0.34 / 0.98 | 16.5 |
| 2: all 2.0, component | 1.65 / 6.05, 5 | as 1 | as 1 | 0.30 / 0.66 | as 1 | as 1 | 20 (17 frames held) |
| 3: as 1, chest frame | 2.02 / 7.12, 10 | 1.96 / 4.45, 15 | 1.78 / 4.77, 8 | 0.50 / 1.22 | 0.58 / 1.24 | 0.50 / 1.21 | 16.7 |
| (all 3.0, chest) | 2.24 / 8.62, 14 | 2.32 / 6.14, 18 | 1.77 / 4.19, 7 | 0.53 / 1.27 | 0.63 / 1.26 | 0.50 / 1.18 | 13.6 |

Rung 2 changes the frequency only and rung 3 the frame only, each against rung 1, so a preference reads as one factor.

Turn above 5 Hz (Aurora 93_03): 3.59 -> 1.73 (rung 1). Walk back-swing dips (screen): Aurora 0.18 -> 0.01, Grux right
0.17 -> 0.08 (rung 1). Tip range kept: 0.87-0.98 (Grux's left Charleston axe 0.874 at 2.0: the range guard scales
it). Aurora's walk tip lowest 11.4 -> 12.3 cm, the floor clearance runs after. These are the capture's 30 fps
transforms, not the 120 Hz bake: the bake will differ, and its guards may scale a rung back (the record says).

Score a render: `python Scripts/weapon_swing_score.py <before capture> <after capture>`: the jitter and heft rows.

## 5. A second opinion (an independent model asked to attack the measurement and the design)

Taken: (1) the re-time's 5 deg bound counted the heft's own turn (its candidate is absolute from the arm's hand), so a
heft over 5 deg blocked every re-time: the bound now measures the re-time's turn on top of the heft's (test); (2) the
composition test now sets a floor and checks the floor is met on top of the heft; (3) a heft configured for a second
prop on the same hand is recorded as not used instead of silently ignored; (4) the rungs now change one factor each.
Noted, not acted on: the 20 deg bound is the heft's own turn, and the floor clearance (at most 10 deg) can add to it,
so the final hand turn is recorded (`finish.hand_turn_max_deg`), not bounded as one; the heft's guards can improve a
scored bound (jerk, whip) and so change which own-axis run ships (accepted: it can only score better); the
component-frame track excludes the actor's own yaw (none in these takes); quaternion-component filtering is a local
approximation (the filter window is ~0.1 s, where the turn spreads a few tens of degrees at most); the share figures
in section 2 are fractions, so the absolute ones are quoted beside them (248 against 184 deg/s above 5 Hz at frame 26);
frames 24-25 precede the span, so they are the input's flick, not the fade.
Not taken: the stage-by-stage controlled experiment (whip off, longer fades) before acting: it needs the editor, and
the heft acts on the final orientation whatever the stage that made it.

## 6. Open

- The grip's own travel on the Charleston (the arm's, damp_whip's fades included) is untouched: it sets a floor of
  about 1 cm above 5 Hz.
- A component-frame heft lags the body's own fast turns: the wrist bound and the range guard catch the large cases.
- One take of each; heft_hz is a judgement per weapon, stated with its why in carry.json.

## 7. The first bake (r35a) and what refused the heft

Applied: Aurora's Charleston sword at scale 1 (hand up to 16.8 deg): world tip above 5 Hz 4.00 / 18.55 -> 1.84 / 6.83
cm, frames over 3 cm 36 -> 5, as predicted. Refused or cut: Grux's right Charleston axe at scale 0.5 (a clearance at
1 and 0.75: 14 and 5 keys deeper past their allowance), his left left (a clearance: 69, 32, 6, 4 keys at the four
scales), and all three walk arms left (the jerk band at every scale).

The walk: every arm of both heroes was refused at the same bake frames (12-15, 99, 113-115, 171-178, 241-243,
280-314), the scale cutting the count but never to none. The source thorax on 07_01 carries 42 % of its angular
velocity's power above 10 Hz (93_03: 4 %), marker noise the source fix (arms only) leaves; on those frames it turns
at 7000-49000 deg/s^2 against a median of 3220. The jerk band reads the weapon relative to the chest: a weapon riding
the arm copies that noise and cancels it there; a weapon held steady in space (the heft in the component frame) no
longer does, and its chest-relative reading picks the noise up, inverted. Offline at 30 fps (where the noise is
mostly gone) the heft lowers the chest-relative acceleration on every arm (p95 1290-1630 -> 1095-1205 deg/s^2). So the
row was reading the chest's noise as the weapon's: a wrong measure for that heft, not a defect of the weapon.

The Charleston: a real conflict. The axes swing close to the body; holding one back up to 28 cm at the tip puts its
surface deeper into a capsule on a few keys. Scaling the whole take for a few keys threw away the heft everywhere.

Fixed (round 26, second pass):
- JERK_STEADY_HZ (8): an arm hefted in the component frame has its weapon read, by its heft's guard, by the arm
  stage's own jerk score and by the run's weapon jerk row, against its chest low-passed at 8 Hz: the chest's swing and
  lean stay in the reading, its noise does not. Its source hand keeps the raw chest (its turn against its own chest is
  the cleaned arm's; against a steadied chest it would carry the source chest's noise into the band and widen it).
  Under that reading every frame over the band counts, not only a new one. Every other arm keeps the raw chest.
- The re-time on such an arm works against the same steadied chest: against the raw one it would play the chest's
  noise back onto the weapon at the shifted times (a test: on a 2 deg / 25 Hz chest the re-timed weapon turns no
  harder than on a still one).
- heft_hold: a key where the heft deepens a clearance or crosses the band keeps the arm's own turn, the heft easing
  back in around it (sigma 0.04 s), checked again up to 6 times; the whole-arm scale is left for what remains, and a
  heft held back on every key is not applied.

A second opinion on this pass found: the source hand read against its steadied chest widened the band (a 30 Hz
weapon twitch passed on a 25 Hz chest wobble: now caught, test); the steadied sides were taken from the frame alone,
not from how the heft was guarded (now from the record); the re-time put the chest's noise back (fixed above); a heft
held back on every key was recorded as applied (fixed). Not acted on: the hold stops when a round finds no new key,
so a key the hold cannot fix is left to the scale ladder, which refuses it (recorded, never shipped worse).

## 8. The second bake (r36): the walk, in the note's own terms

- Grux's left axe (hefted at scale 1) did not get jitterier: the score's before/after line printed the CHEST-relative
  reading, which a weapon held steadier in space reads worse (it no longer copies the chest). In the world its tip
  above 5 Hz went 0.55 / 1.39 -> 0.34 / 0.97 cm. The summary now prints the screen and world readings.
- Grux's right axe and Aurora's sword were refused at scale 1 by the LIFT guard alone (0.29 and 0.36 deg higher take
  maximum; their jerk rows clear at scale 1), and at lower scales by the steadied band (the unhefted share of the arm
  still carries the chest's noise). The lift is now held back locally, on the frames that would raise it.
- What the note most plausibly is: below 5 Hz. On screen (the camera's travel out) the walk's tips move 2.5-3.6 cm in
  2-5 Hz (sharp band) against 0.45-0.65 above 5 Hz, and their speed runs unevenly about its smooth path (rms 36-48
  cm/s, 0.17-0.23 of it). Grux's right axe is the worst on every reading (3.62 / 7.02 cm, 48.3 cm/s, 0.230; Aurora's
  passing sword 2.52 / 5.55, 35.8, 0.170), and his right hand itself sways 1.28 cm in 2-5 Hz against her 0.85,
  mostly sideways; the peaks sit near the pelvis's footfall accelerations (frames 15, 32-34, 50-51, 64-65).
- The orientation heft already answers it where it applies: the real r36 left axe went 3.07 / 7.58 cm, 36.5 cm/s ->
  2.07 / 4.00, 23.0, as the offline replay of the r34 capture predicted (2.05 / 3.94, 23.1). On the right axe the same
  replay gives 2.62 / 5.22 cm, 33.1 cm/s: Aurora's passing level.
- heft_aim 'tip' (aim the haft at the head's own low-passed path) goes a little further (right axe 2.59 / 4.98, 30.5 at
  2 Hz; 2.20 / 4.34, 25.6 at 1.5 Hz) but cannot move the head along the haft, and where it counter-turns the wrist
  against the body's bob it may read as a head floating over a moving hand: a rung, not the default.
