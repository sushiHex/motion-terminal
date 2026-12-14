# The right weapon on the 07_01 walk: the back-swing hitch and the sword tip's clearance (round 25)

Notes from the round-14 review, verbatim: Aurora "I would like the tip of the sword to have a smoother resulting
swing. I can still feel a slight double-bump in the motion." Grux, quarter speed, frames 18-70: "around frame 30 and
frame 60, it slows down and accelerates. this should be a smoother overall motion on the weapon." Aurora, same frames:
"the sword tip is also too close to the ground, it should have a little more clearance."

Data: the round-14 capture (`captures/mocap/cmu07_r2_07_01_review_r28`, 30 fps, render frame k = bake frame 4k) and
the round-14 retarget records. Everything measures the TIP: the held_props capsule's far end (`b_local`), not the
weapon bone's origin (the grip), which the older render diagnostics used. "Screen" is the review camera's view: the
Y-Z plane less the camera's constant travel along Y. "Measured" below is read off the capture or the records;
"rebuilt" means the offline 120 Hz rebuild of the arm stage (the source take with the shipped source fix, the
ONE_TO_ONE bake of its arm deltas around the carry, ArmSwing with the record's rules and alpha): it matches Grux's
right and left weapons on the capture to 0.005 deg; Aurora's misses the push-out (4.4 deg mean, 4.7 max off); the
Charleston's cannot be rebuilt (whip damping, push-out: 13-20 deg mean off).

## 1. What the eye sees (measured, 30 fps)

Tip speed on screen (cm/s). A half swing runs between two reversals of the tip (path turns 140-180 deg there).

| body | back swing | dips inside it (frame, depth = 1 - min / lower neighbouring peak, half-depth width, path turn) |
|---|---|---|
| Grux | 15-34 | f24: 126 between 255 and 169, 0.25, 2.7 fr, 0.4 deg; f29: 119 between 169 and 188, 0.30, 2.5 fr, 3.6 deg |
| Grux | 48-65 | f58: 160 between 321 and 257, 0.38, 5.0 fr, 0.8 deg |
| Aurora | 15-33 | f23: 155 between 313 and 257, 0.40, 2.6 fr, 9.7 deg |
| Aurora | 48-65 | f56-59: a plateau at 246 then 255, chest-relative 0.12 |

The path does not turn at any of them (under 10 deg over +-2 frames): timing, not shape. Swing 1 has two events on
Grux (24 and 29, "around 30"), one on Aurora (23); swing 2 has one (58, "around 60"). The forward swings dip too
(f42, 0.17-0.18 on both), and were not named.

Where in the motion: the hand's own travel relative to the chest slows evenly through each dip (Grux swing 2: 81 83
88 91 96 97 92 83 cm/s; swing 1: 70 69 65 63 64 64 57 44). The weapon's chest-relative turn carries it (Grux w 132
122 97 71 61 64 65 65 75 93 98 75 deg/s over 53-64). Split about the blade's own axis, it is the blade's SWING
square to the blade that dips (Grux 127 118 96 71 60 63 64 65 75 92 98 at 53-63), while its roll stays under 13 deg/s
there. Round 24's "it is the hand's roll" used the forearm's axis, 84-88 deg off the handle: that roll was the
blade's swing. On Aurora's first back swing, part of it is roll (39-48 deg/s at 21-23 while the swing falls to 31).

Aurora's back extreme (frames 31-35) also stops twice (tip chest speed 25, 72, 65, 30): a path reversal, not a
timing dip (the path turns 159-171 deg). Retiming cannot remove it, and this round leaves it (section 6).

Scripts (scratch, not tracked): `wmeasure.py` (the table), `rollswing.py` (roll and swing), `sheet.py` (contact
sheets of frames 18-37 and 50-67, looked at: Grux's axe head drops, holds level 57-61, then drops again 62-65).

## 2. Where the dip enters (measured)

The source hand's chest-relative turn speed (CMU `rhand` against `thorax`), sampled as the review samples the bake:

- raw, despiked, low-passed (the shipped fix: the arm at 8.42 Hz, the wrist and hand at 6 Hz), and the hand at the
  arm's 8.42 Hz instead: every stage has the swing-1 dip at frame 24 (raw 10, despiked 10, shipped 44, arm-cutoff 21
  deg/s) and the swing-2 plateau. At 120 Hz the 8.42 Hz version dips DEEPER than the shipped 6 Hz one (13 against 38
  at frame 24, 34 against 82 at frame 36). The cleanup filters do not make the dip; they soften it.
- Grux's weapon turn speed on the capture against the shipped source hand's: correlation 1.000 (alpha-scaled, 0.68).
  Aurora's: 0.937 (her joint rules).
- The weapon attachment adds nothing: the weapon is rigid on the hand (the run's grip check).

So the dip is the performer's wrist as captured, carried unchanged through the retarget and the arm stage. Whether
the performer moved so or the hand markers say so cannot be told apart below 6 Hz. Round 24's two source-side
attempts (re-timing the source arm, a roll flick fix) were refused by their own guards or changed 2.6 deg with no
visible effect. This round corrects the final arm.

## 3. Aurora's sword tip height (measured; decomposition rebuilt)

Walk: lowest 6.37 cm at frame 66 (tip point; surface 4.41), frames 62-68 under 12.3; first back swing 12.4 at 32-33.
Charleston: lowest 15.81 at frame 14 (surface 13.43 by the clearance's station radii), 18-19 over frames 1-8.

At frame 66, on the capture's own chest: the carry (alpha 0) holds the tip at 22.0 cm, the blade 35 deg below
horizontal; the full swing (alpha 1) at 1.2 cm, 57 deg; the record's alpha without the push-out at 2.5 cm; the
capture (push-out included) 6.4 cm, 53 deg. With the performer's proportions (the hand at the source's chest-relative
place times the pelvis ratio 1.233) the tip would be at -9.6 cm: her arm holds the hand 12 cm higher than the scaled
performer's. So the tip is low because the back swing tilts a 104 cm blade 18-22 deg further down than the carry
does; not her proportions, and the grip pose (the carry) alone holds it 22 cm up.

Proposed and configured: carry.json `floor_clear_cm` 9 for Aurora (the prop's surface; about 11 cm at the tip
point): +4.6 cm at frame 66, her first back swing (10.4 surface) untouched, under the Charleston's 13.4.

## 4. The design (Scripts/mocap_retarget.py, finish_held_props)

After the push-out, on the arm as it ships, a hand-only turn per frame (`ArmSwing.finish`, outermost, a rule the
motion check takes back out; cleared for the full-swing and pre-push records so its lift counts with the push's):

- Re-time: half swings of the tip's travel on the hand's turn (4 Hz band), whole, >= 0.5 s, >= 20 cm, dip >= 0.1. The
  tip's whole chest-relative speed is made one hump (unimodal regression, eased 40 ms on the stretch it changes); the
  hand plays the same turns at the new times (slerp between keys). Bounds 0.05 s, 5 deg. Kept only if the forward-
  evaluated tip dip falls and the weapon jerk band, the push-out's allowances and the whip run read as before, else
  scaled back (0.75, 0.5, 0.25), else left.
- Floor: carry.json floor_clear_cm; per short frame the least hand turn in the prop's vertical plane that clears the
  stations' surfaces (swing_clearance's floor rows); raised-cosine envelope over 0.25 s each way, eased, checked
  forward and scaled until every short frame clears; at most 10 deg; same guards. The run reads the bake back.

Why the duration: the walk's back swings last 0.58-0.67 s and dip 0.13-0.39; every 93_03 half swing that dips
(0.11-0.50) lasts at most 0.43 s (lead-ins to flicks); Grux's left axe dips at most 0.056 in a whole half swing on the
walk (0.33 in the two half swings cut by the take's ends, which are never judged: their humps are unknown). One take
of each: provisional.

### A second opinion (an independent model asked to attack the design)

Taken: (1) the target arithmetic `turn target = turn + (whole target - whole)` is only a guide: the tip is now
evaluated forward and a re-time is kept only when its dip falls; (2) the own-axis comparison in `arm_swing` picks
between runs by `arm_score`, so a finish that moved any scored bound could change which run (and the left arm) ships:
the guards now hold every scored input as it was (no new jerk frame and no worse worst share where frames were
over, no clearance deeper past its allowance at all, no longer whip run; lift and travel cannot move), so the choice
is the same with or without it; (3) the floor margin is read back on the bake, and an unmet margin is recorded and
logged; (4) the floor solve uses the clearance's own station surfaces, refuses an upright prop (lever under 2 cm),
and is rechecked forward after its easing; (5) the combined re-time and lift are checked together.
Not taken: scoping the finish to this take and side (it would not be general; the switches give the A/B, and the
record says what fired); a full time-map optimiser (the forward check and bounds carry the same guarantees here, at a
fraction of the code). Noted, not acted on: the jerk row bounds angular acceleration, not jerk or wrist strain.

## 5. Offline before and after (the committed code)

Run on the capture's own transforms (30 fps, the arm exactly as shipped, the floor at z 0; an ArmSwing at alpha 1
with an identity carry, so untouched frames are the capture's) and on the 120 Hz rebuild (Grux exact):

| | before | after (capture, 30 fps) | after (rebuild, 120 Hz) |
|---|---|---|---|
| Grux screen dips f24 / f29 / f58 | 0.254 / 0.296 / 0.378 | 0.113 / 0.089 / 0.064 | 0.111 / 0.084 / 0.067 |
| Grux chest dips f24 / f29 / f57 | 0.597 / 0.354 / 0.480 | 0.170 / 0.052 / none | |
| Aurora screen dip f23 | 0.397 | none | none |
| Aurora chest dips f23 / f56 | 0.427 / 0.122 | none / none | |
| Aurora tip lowest | 6.37 cm (surface 4.41) | 11.44 cm (surface 9.48), f32 stays 12.4 | (rebuild has no push-out) |
| re-time shift, hand turn | | Grux 0.035 / 0.032 s, 1.7 / 2.3 deg; Aurora 0.030 / 0.009 s, 1.8 / 0.9 deg | Grux 0.036 / 0.033 s |
| floor lift | | 4.8 deg max, 27 frames (0.9 s) | |
| weapon jerk worst share of band | Grux 0.26, Aurora 0.36 | no new frame over | Grux 0.95, Aurora 0.76 |
| Grux left weapon | | 0.0000 cm | 0.0000 cm |
| 93_03 Charleston, every weapon | | 0.0000 cm, nothing qualifies | nothing qualifies (rebuild approximate) |

Cost noticed: the lift's ramp-out over frames 67-72 slows Aurora's forward swing there (screen dip at 71: 0.20 to
0.25).

## 6. Open

- Aurora's back extreme stops twice (31-35): a path reversal, round 24's hinge finding; untouched here.
- Grux's re-timed weapon reaches 0.95 of the jerk band at 120 Hz (rebuild): within it, close.
- The duration threshold rests on one walk and one Charleston; a slower dance or a faster walk can cross it.
- The Charleston's inertness is shown on its 30 fps capture (exact) and an approximate 120 Hz rebuild, not on its
  120 Hz bake; the run's record (`arm_swing.finish`) shows what fired.

Score a render: `python Scripts/weapon_swing_score.py <before capture> <after capture>`.
