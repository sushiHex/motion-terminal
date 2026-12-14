import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import mocap_pivot as mp  # noqa: E402
from acclaim import mat_mul, mat_vec, matrix_from_quat, transpose  # noqa: E402

BONES = {'parent': 'pelvis', 'thigh': 'thigh', 'calf': 'calf', 'foot': 'foot'}
LM = {'heel': [-5.0, 0.0, -8.0], 'ball': [15.0, 0.0, -8.0]}
HIP = [0.0, 0.0, 90.0]
L1, L2 = 45.0, 40.0


def rot_y(t):
    c, s = math.cos(t), math.sin(t)
    return ((c, 0.0, s), (0.0, 1.0, 0.0), (-s, 0.0, c))


def rot_z(t):
    c, s = math.cos(t), math.sin(t)
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))


IDENT = rot_z(0.0)


def knee_for(ankle):
    d = math.dist(HIP, ankle)
    a = (L1 * L1 - L2 * L2 + d * d) / (2 * d)
    h = math.sqrt(L1 * L1 - a * a)
    u = [(ankle[i] - HIP[i]) / d for i in range(3)]
    p = [0.0, 0.0, 0.0]
    perp = [1.0, 0.0, 0.0]
    perp = [perp[i] - u[i] * sum(perp[j] * u[j] for j in range(3)) for i in range(3)]
    n = math.sqrt(sum(c * c for c in perp))
    p = [c / n for c in perp]
    return [HIP[i] + u[i] * a + p[i] * h for i in range(3)]


def make_frames(pitches, ankle=(0.0, 0.0, 8.0)):
    """Baked defect: the foot pitches about a fixed ankle."""
    knee = knee_for(list(ankle))
    parent = rot_z(0.2)
    frames = {}
    for f, t in enumerate(pitches):
        frames[f] = {'pelvis': ([0.0, 0.0, 100.0], parent), 'thigh': (list(HIP), rot_z(0.1)),
                     'calf': (list(knee), rot_z(-0.1)), 'foot': (list(ankle), rot_y(t))}
    return frames


def world(fr, name):
    pos, rot = fr['foot']
    return [pos[i] + mat_vec(rot, LM[name])[i] for i in range(3)]


class PivotTests(unittest.TestCase):
    def test_ball_phase_holds_anchor(self):
        frames = make_frames([0.0, 0.1, 0.2, 0.3, 0.4])
        new, rep = mp.pivot_leg(frames, BONES, LM, [{'landmark': 'ball', 'frames': [0, 4]}])
        anchor = world(frames[0], 'ball')
        self.assertLess(world(frames[4], 'ball')[2], -1.0)  # the defect really sinks
        for f in range(5):
            w = world(new[f], 'ball')
            self.assertAlmostEqual(w[0], anchor[0], delta=1e-6)
            self.assertAlmostEqual(w[1], anchor[1], delta=1e-6)
            self.assertAlmostEqual(w[2], 0.0, delta=1e-6)
            self.assertEqual(new[f]['foot'][1], frames[f]['foot'][1])
            self.assertEqual(new[f]['thigh'][0], frames[f]['thigh'][0])
            self.assertAlmostEqual(math.dist(new[f]['thigh'][0], new[f]['calf'][0]), L1, delta=1e-9)
            self.assertAlmostEqual(math.dist(new[f]['calf'][0], new[f]['foot'][0]), L2, delta=1e-9)
        self.assertEqual(rep['unreachable'], [])
        self.assertEqual(rep['frames_changed'], [0, 1, 2, 3, 4])
        self.assertGreater(rep['max_ankle_move_cm'], 1.0)

    def test_heel_phase_and_blended_switch(self):
        frames = make_frames([-0.2, -0.1, 0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6])
        phases = [{'landmark': 'heel', 'frames': [0, 3]}, {'landmark': 'ball', 'frames': [4, 8]}]
        new, rep = mp.pivot_leg(frames, BONES, LM, phases, blend_frames=4)
        heel = world(frames[0], 'heel')
        for f in range(4):
            w = world(new[f], 'heel')
            self.assertAlmostEqual(w[0], heel[0], delta=1e-6)
            self.assertAlmostEqual(w[2], 0.0, delta=1e-6)
        sharp, _ = mp.pivot_leg(frames, BONES, LM, phases, blend_frames=0)
        step = lambda nf, f: math.dist(nf[f]['foot'][0], nf[f - 1]['foot'][0])
        self.assertLess(step(new, 4), step(sharp, 4))
        self.assertLess(step(new, 4), 0.5 * step(sharp, 4) + 1e-9)
        # settled: the ball holds its own anchor once the blend is over
        ball = rep['anchors'][1]['anchor']
        w = world(new[8], 'ball')
        self.assertAlmostEqual(w[0], ball[0], delta=1e-6)
        self.assertAlmostEqual(w[2], 0.0, delta=1e-6)

    def test_unreachable_is_reported_and_clamped(self):
        frames = make_frames([0.0, 0.0, 0.0])
        # put the wanted ankle out of reach: the foot turned about, so the ankle is wanted 15 cm past the ball, and
        # the nearly straight leg cannot get there (the sole stays level, so no floor fix enters)
        frames[1]['foot'] = ([0.0, 0.0, 8.0], rot_z(math.pi))
        new, rep = mp.pivot_leg(frames, BONES, LM, [{'landmark': 'ball', 'frames': [0, 2]}])
        self.assertIn(1, rep['unreachable'])
        # the written bake's miss on the clamped frame is measured, and it is the shortfall (the clamp lies on the
        # line from the hip to the wanted ankle)
        plan = {'legs': {'r': rep}}
        lms = {'r': {'foot_bone': 'foot', 'heel': LM['heel'], 'ball': LM['ball']}}
        hold = mp.pivot_hold(new, plan, lms, frames)['r']
        self.assertAlmostEqual(hold['clamped_miss_worst_cm'], rep['reach_shortfall_cm'], delta=1e-6)
        self.assertEqual(sorted(rep['shortfall_cm_by_frame']), rep['unreachable'])
        self.assertEqual(rep['shortfall_cm_by_frame'][1], rep['reach_shortfall_cm'])
        self.assertGreater(rep['reach_shortfall_cm'], 0.0)
        d = math.dist(new[1]['thigh'][0], new[1]['foot'][0])
        self.assertAlmostEqual(d, L1 + L2, delta=1e-9)
        for f in new:
            for b in ('thigh', 'calf', 'foot'):
                self.assertTrue(all(math.isfinite(c) for c in new[f][b][0]))
                self.assertTrue(all(math.isfinite(c) for r in new[f][b][1] for c in r))

    def test_local_rotations_round_trip(self):
        frames = make_frames([0.0, 0.2, 0.4])
        new, _ = mp.pivot_leg(frames, BONES, LM, [{'landmark': 'both', 'frames': [0, 2]}])
        loc = mp.local_rotations(new, frames, BONES)
        for f in new:
            th = mat_mul(frames[f]['pelvis'][1], loc['thigh'][f])
            ca = mat_mul(th, loc['calf'][f])
            ft = mat_mul(ca, loc['foot'][f])
            for got, want in ((th, new[f]['thigh'][1]), (ca, new[f]['calf'][1]), (ft, new[f]['foot'][1])):
                for i in range(3):
                    for j in range(3):
                        self.assertAlmostEqual(got[i][j], want[i][j], delta=1e-9)
        # the both landmark holds the midpoint
        mid = [(LM['heel'][i] + LM['ball'][i]) / 2 for i in range(3)]
        pos, rot = new[2]['foot']
        w = [pos[i] + mat_vec(rot, mid)[i] for i in range(3)]
        self.assertAlmostEqual(w[2], 0.0, delta=1e-6)

    def test_outside_phase_unchanged(self):
        frames = make_frames([0.0, 0.1, 0.2, 0.3, 0.4])
        new, rep = mp.pivot_leg(frames, BONES, LM, [{'landmark': 'ball', 'frames': [1, 2]}], blend_frames=0)
        for f in (0, 3, 4):
            for b in ('thigh', 'calf', 'foot'):
                self.assertEqual(new[f][b], frames[f][b])
        self.assertEqual(rep['frames_changed'], [1, 2])

    def test_varying_bone_length_rejected(self):
        frames = make_frames([0.0, 0.1])
        frames[1]['calf'] = ([frames[1]['calf'][0][0] + 25.0, 0.0, frames[1]['calf'][0][2]], IDENT)
        with self.assertRaises(ValueError):
            mp.pivot_leg(frames, BONES, LM, [{'landmark': 'ball', 'frames': [0, 1]}])

    @staticmethod
    def stretched(pitches, per_frame):
        """make_frames with the leg's lengths drifting: knee and ankle scaled about the hip by 1 + per_frame * f."""
        frames = make_frames(pitches)
        for f, fr in frames.items():
            s = 1.0 + per_frame * f
            for b in ('calf', 'foot'):
                pos, rot = fr[b]
                fr[b] = ([HIP[i] + s * (pos[i] - HIP[i]) for i in range(3)], rot)
        return frames

    def test_drifting_bone_lengths_solve_with_each_frames_own(self):
        # Aurora's 07_01 bake drifts ~0.05 cm frame to frame (45.2614 -> 45.3123); here 0.054 cm a frame, 0.16 cm
        # over the take: the solve uses each frame's own lengths, so the pivot keeps them and holds the anchor
        frames = self.stretched([0.0, 0.1, 0.2, 0.3], 0.0012)
        new, rep = mp.pivot_leg(frames, BONES, LM, [{'landmark': 'ball', 'frames': [0, 3]}])
        anchor = rep['anchors'][0]['anchor']
        for f in range(4):
            l1 = math.dist(frames[f]['thigh'][0], frames[f]['calf'][0])
            l2 = math.dist(frames[f]['calf'][0], frames[f]['foot'][0])
            self.assertAlmostEqual(math.dist(new[f]['thigh'][0], new[f]['calf'][0]), l1, delta=1e-9)
            self.assertAlmostEqual(math.dist(new[f]['calf'][0], new[f]['foot'][0]), l2, delta=1e-9)
            w = world(new[f], 'ball')
            for i in range(3):
                self.assertAlmostEqual(w[i], anchor[i], delta=1e-6)
        self.assertEqual(rep['held_frames'], [0, 1, 2, 3])
        self.assertAlmostEqual(rep['bone_length_spread_cm'][0], 3 * 0.0012 * L1, delta=1e-9)
        self.assertAlmostEqual(rep['bone_length_spread_cm'][1], 3 * 0.0012 * L2, delta=1e-9)

    def test_a_bone_length_past_the_sanity_bound_is_refused(self):
        def frames_with(extra):
            frames = make_frames([0.0, 0.1, 0.2, 0.3, 0.4])
            pos, rot = frames[2]['calf']
            u = [(pos[i] - HIP[i]) / L1 for i in range(3)]       # lengthen the thigh along itself at one frame
            frames[2]['calf'] = ([pos[i] + extra * u[i] for i in range(3)], rot)
            return frames
        mp.pivot_leg(frames_with(0.9 * mp.LENGTH_SANITY_CM), BONES, LM, [{'landmark': 'ball', 'frames': [0, 4]}])
        with self.assertRaisesRegex(ValueError, 'off its median.*frame 2'):
            mp.pivot_leg(frames_with(1.1 * mp.LENGTH_SANITY_CM), BONES, LM, [{'landmark': 'ball', 'frames': [0, 4]}])

    def test_chained_switch_anchors_where_the_pivot_holds_the_foot(self):
        # heel held through 0-3, then the ball: its anchor is where the HEEL-held foot puts the ball at frame 4, not
        # where the bake puts it, so the ball does not slide across the switch. The heel-held foot at frame 4 pitches
        # its ball 20 sin(0.2) cm below the floor, so the floor fix lays it flat: the ball lies 20 cm ahead of the heel
        frames = make_frames([-0.2, -0.1, 0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6])
        phases = [{'landmark': 'heel', 'frames': [0, 3]}, {'landmark': 'ball', 'frames': [4, 8]}]
        new, rep = mp.pivot_leg(frames, BONES, LM, phases, blend_frames=0)
        heel_anchor, ball_anchor = rep['anchors'][0]['anchor'], rep['anchors'][1]['anchor']
        expect = [heel_anchor[0] + 20.0, heel_anchor[1], 0.0]
        self.assertAlmostEqual(ball_anchor[0], expect[0], delta=1e-9)
        self.assertAlmostEqual(ball_anchor[1], expect[1], delta=1e-9)
        self.assertTrue(rep['anchors'][1]['chained'])
        baked_ball = world(frames[4], 'ball')
        self.assertGreater(abs(baked_ball[0] - ball_anchor[0]), 1.0)      # the old (baked) anchor really differs
        for f in range(4, 9):
            w = world(new[f], 'ball')
            self.assertAlmostEqual(w[0], ball_anchor[0], delta=1e-6)

    def test_contact_entry_and_exit_ramp(self):
        # the baked ball off the floor when it plants: no one-frame jump at entry or exit
        frames = make_frames([0.3] * 5 + [0.35] + [0.4] * 6)
        for f in frames:
            pos, rot = frames[f]['foot']
            frames[f]['foot'] = ([pos[0], pos[1], pos[2] + 2.0], rot)
        knee = knee_for([0.0, 0.0, 10.0])
        for f in frames:
            frames[f]['calf'] = (list(knee), frames[f]['calf'][1])
        ph = [{'landmark': 'ball', 'frames': [4, 6]}]
        new, rep = mp.pivot_leg(frames, BONES, LM, ph, blend_frames=3)
        sharp, _ = mp.pivot_leg(frames, BONES, LM, ph, blend_frames=0)
        self.assertEqual(rep['frames_changed'], [1, 2, 3, 4, 5, 6, 7, 8, 9])
        self.assertEqual(rep['held_frames'], [4, 5, 6])
        step = lambda nf, f: math.dist(nf[f]['foot'][0], nf[f - 1]['foot'][0])
        self.assertGreater(abs(rep['anchors'][0]['entry_height_cm']), 1.0)
        worst = lambda nf: max(step(nf, f) for f in range(1, 12))
        self.assertLess(worst(new), 0.5 * worst(sharp))
        for f in (0, 10, 11):
            self.assertEqual(new[f]['calf'], frames[f]['calf'])
        for f in frames:
            self.assertEqual(new[f]['foot'][1], frames[f]['foot'][1])
        self.assertAlmostEqual(rep['anchors'][0]['entry_height_cm'], world(frames[4], 'ball')[2], delta=1e-9)

    def test_ramps_split_a_short_gap(self):
        frames = make_frames([0.1] * 11)
        ph = [{'landmark': 'ball', 'frames': [1, 3]}, {'landmark': 'ball', 'frames': [7, 9]}]
        _, rep = mp.pivot_leg(frames, BONES, LM, ph, blend_frames=4)
        # gap 4-6: one ramp frame each side, frame 5 left to the bake
        self.assertEqual(rep['frames_changed'], [0, 1, 2, 3, 4, 6, 7, 8, 9, 10])

    def test_overlapping_phases_rejected(self):
        frames = make_frames([0.0] * 5)
        with self.assertRaises(ValueError):
            mp.pivot_leg(frames, BONES, LM, [{'landmark': 'ball', 'frames': [0, 2]},
                                             {'landmark': 'heel', 'frames': [2, 4]}])

    def test_per_frame_landmark_is_held(self):
        frames = make_frames([0.0, 0.1, 0.2, 0.3])
        ball = {f: [15.0 + f, 0.0, -8.0 + 0.5 * f] for f in frames}
        lm = {'heel': LM['heel'], 'ball': ball}
        new, rep = mp.pivot_leg(frames, BONES, lm, [{'landmark': 'ball', 'frames': [0, 3]}], blend_frames=0)
        anchor = rep['anchors'][0]['anchor']
        for f in frames:
            pos, rot = new[f]['foot']
            w = [pos[i] + mat_vec(rot, ball[f])[i] for i in range(3)]
            for i in range(3):
                self.assertAlmostEqual(w[i], anchor[i], delta=1e-6)


def rot_x(t):
    c, s = math.cos(t), math.sin(t)
    return ((1.0, 0.0, 0.0), (0.0, c, -s), (0.0, s, c))


def angle_deg(a, b):
    r = mat_mul(a, transpose(b))
    return math.degrees(math.acos(max(-1.0, min(1.0, (r[0][0] + r[1][1] + r[2][2] - 1.0) / 2.0))))


def no_floor_fix(want, rot, q, ends, floor_z):
    return want, rot


class FloorTests(unittest.TestCase):
    """The floor fix (#60): the end of the sole that is not pinned no longer sinks below the floor."""

    def without_fix(self, *args, **kw):
        orig = mp._floor_fix
        mp._floor_fix = no_floor_fix
        try:
            return mp.pivot_leg(*args, **kw)
        finally:
            mp._floor_fix = orig

    def pitched(self, pitches, yaw=0.7, roll=0.1):
        frames = make_frames(pitches)
        for f, fr in frames.items():
            pos, rot = fr['foot']
            fr['foot'] = (pos, mat_mul(rot_z(yaw), mat_mul(rot_x(roll), rot)))
        return frames

    def check_lift(self, pinned, other, pitches):
        frames = self.pitched(pitches)
        ph = [{'landmark': pinned, 'frames': [0, len(pitches) - 1]}]
        new, rep = mp.pivot_leg(frames, BONES, LM, ph, blend_frames=0)
        old, _ = self.without_fix(frames, BONES, LM, ph, blend_frames=0)
        self.assertLess(min(world(old[f], other)[2] for f in frames), -2.0)    # the defect: the other end sinks
        anchor = rep['anchors'][0]['anchor']
        for f in frames:
            for i in range(3):
                self.assertAlmostEqual(world(new[f], pinned)[i], anchor[i], delta=1e-9)
            for lm in ('heel', 'ball'):
                self.assertGreaterEqual(world(new[f], lm)[2], -1e-9)
            # the minimum turn: a rotation by phi moves a direction's elevation by at most phi, so lifting the
            # pinned->other line from elevation e (< the floor's 0) needs at least -e; the fix turns by exactly that
            v = [world(old[f], other)[i] - world(old[f], pinned)[i] for i in range(3)]
            need = max(0.0, -math.degrees(math.asin(v[2] / math.hypot(*v))))
            self.assertAlmostEqual(angle_deg(new[f]['foot'][1], frames[f]['foot'][1]), need, delta=1e-6)
            if need > 0:
                self.assertAlmostEqual(world(new[f], other)[2], 0.0, delta=1e-9)    # lifted to the floor, no higher
                vn = [world(new[f], other)[i] - world(new[f], pinned)[i] for i in range(3)]
                self.assertAlmostEqual(math.atan2(vn[1], vn[0]), math.atan2(v[1], v[0]), delta=1e-9)   # same heading
                self.assertIn(f, rep['floor_fix_by_frame'])
            else:
                self.assertEqual(new[f]['foot'][1], frames[f]['foot'][1])
        self.assertEqual(rep['held_frames'], sorted(frames))
        self.assertGreaterEqual(rep['contact_low_cm'], -1e-9)
        c = rep['floor_contacts'][0]
        self.assertEqual(c['floor_fix_frames'], len(rep['floor_fix_by_frame']))
        self.assertGreater(c['floor_fix_max_deg'], 5.0)
        return rep

    def test_ball_phase_lifts_a_sunken_heel(self):
        self.check_lift('ball', 'heel', [0.1, 0.0, -0.1, -0.2, -0.3, -0.2])

    def test_heel_phase_lifts_a_sunken_ball(self):
        self.check_lift('heel', 'ball', [-0.1, 0.0, 0.1, 0.2, 0.3, 0.2])

    def test_both_phase_lays_the_foot_flat(self):
        frames = self.pitched([0.0, 0.15, -0.15])
        new, rep = mp.pivot_leg(frames, BONES, LM, [{'landmark': 'both', 'frames': [0, 2]}], blend_frames=0)
        mid = [(LM['heel'][i] + LM['ball'][i]) / 2 for i in range(3)]
        anchor = rep['anchors'][0]['anchor']
        for f in frames:
            pos, rot = new[f]['foot']
            w = [pos[i] + mat_vec(rot, mid)[i] for i in range(3)]
            for i in range(3):
                self.assertAlmostEqual(w[i], anchor[i], delta=1e-9)
            for lm in ('heel', 'ball'):
                self.assertAlmostEqual(world(new[f], lm)[2], 0.0, delta=1e-9)
        self.assertEqual(sorted(rep['floor_fix_by_frame']), [1, 2])

    def test_clear_frames_are_bit_identical(self):
        # heel clear (ball pinned, foot toes-down or flat) at 0-2 and 6-7, sunken at 3-5; ramps 0-1 and 6-7
        frames = make_frames([0.2, 0.1, 0.0, -0.1, -0.2, -0.1, 0.1, 0.2])
        ph = [{'landmark': 'ball', 'frames': [2, 5]}]
        new, rep = mp.pivot_leg(frames, BONES, LM, ph, blend_frames=2)
        old, old_rep = self.without_fix(frames, BONES, LM, ph, blend_frames=2)
        self.assertEqual(sorted(rep['floor_fix_by_frame']), [3, 4, 5])
        for f in (0, 1, 2, 6, 7):
            self.assertEqual(new[f], old[f])
        self.assertEqual(rep['anchors'], old_rep['anchors'])
        # and a take with nothing below the floor is the pivot without the fix, everywhere
        frames = make_frames([0.0, 0.1, 0.2, 0.3, 0.4])
        ph = [{'landmark': 'ball', 'frames': [1, 3]}]
        self.assertEqual(mp.pivot_leg(frames, BONES, LM, ph)[0], self.without_fix(frames, BONES, LM, ph)[0])

    def test_switch_and_ramps_stay_continuous(self):
        # heel planted with the ball dipping, a chained switch to the ball with the heel dipping, ramps either side
        pitches = [0.0, 0.05, 0.1, 0.15, 0.2, 0.2, 0.15, 0.1, 0.0, -0.1, -0.15, -0.2, -0.2, -0.15, -0.1, -0.05, 0.0,
                   0.0, 0.0, 0.0]
        frames = self.pitched(pitches)
        ph = [{'landmark': 'heel', 'frames': [4, 9]}, {'landmark': 'ball', 'frames': [10, 15]}]
        blend = 4
        new, rep = mp.pivot_leg(frames, BONES, LM, ph, blend_frames=blend)
        old, _ = self.without_fix(frames, BONES, LM, ph, blend_frames=blend)
        self.assertEqual(rep['unreachable'], [])
        for f in range(4, 16):                    # every contact frame, the switch blend included
            for lm in ('heel', 'ball'):
                self.assertGreaterEqual(world(new[f], lm)[2], -1e-9, (f, lm))
        self.assertLess(min(world(old[f], lm)[2] for f in range(4, 16) for lm in ('heel', 'ball')), -2.0)
        # no pop: each frame-to-frame step of the foot rotation is at most the bake's largest step plus the fix's
        # largest angle spread over a ramp (blend + 1 steps), and the ankle's step is bounded the same way
        rot_step = lambda nf, f: angle_deg(nf[f]['foot'][1], nf[f - 1]['foot'][1])
        pos_step = lambda nf, f: math.dist(nf[f]['foot'][0], nf[f - 1]['foot'][0])
        fix_max = max(c['floor_fix_max_deg'] for c in rep['floor_contacts'])
        self.assertGreater(fix_max, 5.0)
        bake_rot = max(rot_step(frames, f) for f in range(1, len(pitches)))
        lever = 20.0 + 9.0                         # the ankle's farthest distance from a pinned sole point
        for f in range(1, len(pitches)):
            self.assertLessEqual(rot_step(new, f), bake_rot + fix_max / (blend + 1) + 1e-9, f)
            bound = max(pos_step(old, g) for g in range(1, len(pitches))) + lever * math.radians(
                bake_rot + fix_max / (blend + 1))
            self.assertLessEqual(pos_step(new, f), bound, f)
        self.assertGreater(max(c['floor_lift_max_cm'] for c in rep['floor_contacts']), 0.0)    # the guard ran
        self.assertLess(max(c['floor_lift_max_cm'] for c in rep['floor_contacts']), 0.2)       # second order
        # and the ramps carry it: no fix at all would be a full-angle jump at the contact's edge
        sharp, srep = mp.pivot_leg(frames, BONES, LM, ph, blend_frames=0)
        self.assertGreater(max(rot_step(sharp, f) for f in range(1, len(pitches))),
                           max(rot_step(new, f) for f in range(1, len(pitches))))

    def test_switch_from_a_tilted_heel_turns_over_the_blend(self):
        # toes up 17 deg throughout: the heel phase leaves the ball in the air (no fix), the ball phase lays the
        # foot flat. The switch turns the foot over its blend, not on its first frame (a pinned point strictly
        # between heel and ball on the floor would force the foot flat at once)
        frames = self.pitched([-0.3] * 20)
        ph = [{'landmark': 'heel', 'frames': [2, 7]}, {'landmark': 'ball', 'frames': [8, 19]}]
        new, rep = mp.pivot_leg(frames, BONES, LM, ph, blend_frames=4)
        self.assertEqual(rep['unreachable'], [])
        turn = rep['floor_contacts'][0]['floor_fix_max_deg']
        self.assertGreater(turn, 15.0)
        for f in range(1, 20):
            step = angle_deg(new[f]['foot'][1], new[f - 1]['foot'][1])
            self.assertLessEqual(step, turn / 5 + 1e-6, f)
            if f >= 2:
                for lm in ('heel', 'ball'):
                    self.assertGreaterEqual(world(new[f], lm)[2], -1e-9, (f, lm))


# --- the run's host side ---------------------------------------------------------------------------------------

ROLES = {'thigh_l': 'thigh_l', 'calf_l': 'calf_l', 'foot_l': 'foot_l',
         'thigh_r': 'thigh_r', 'calf_r': 'calf_r', 'foot_r': 'foot_r', 'ball_r': 'ball_r'}
PARENTS = {'thigh_l': 'pelvis', 'thigh_r': 'pelvis', 'calf_l': 'thigh_l', 'calf_r': 'thigh_r',
           'foot_l': 'calf_l', 'foot_r': 'calf_r', 'ball_r': 'foot_r'}
TOE_T = [12.0, 0.0, -6.0]            # the toe bone in the foot's frame
BALL_LOCAL = [3.0, 0.0, -2.0]        # the ball landmark in the toe bone's frame


def body_frames(pitches, bends):
    """Both legs, the right one with a toe bone bending by `bends`; string frame keys, as the sampler returns."""
    base = make_frames(pitches)
    out = {}
    for f, fr in base.items():
        tf, rf = fr['foot']
        row = {'pelvis': fr['pelvis']}
        for s in 'lr':
            row['thigh_' + s], row['calf_' + s], row['foot_' + s] = fr['thigh'], fr['calf'], fr['foot']
        row['ball_r'] = ([tf[i] + mat_vec(rf, TOE_T)[i] for i in range(3)], mat_mul(rf, rot_y(bends[f])))
        out[str(f)] = row
    return out


LANDMARKS = {'l': {'foot_bone': 'foot_l', 'ball_bone': None, 'heel': LM['heel'], 'ball': LM['ball']},
             'r': {'foot_bone': 'foot_r', 'ball_bone': 'ball_r', 'heel': LM['heel'], 'ball': BALL_LOCAL}}


def apply(samples, plan):
    """The bake after the write: each written leg's thigh/calf/foot from pivot_leg's own FK, the toe riding the
    foot with its local transform kept (what set_rotations leaves the sequence with)."""
    out = {int(f): dict(fr) for f, fr in samples.items()}
    for s, rep in plan['legs'].items():
        if 'skipped' in rep:
            continue
        bones = mp.leg_bones(ROLES, PARENTS, s)
        for f in rep['frames_changed']:
            fr = out[f]
            par = fr[bones['parent']][1]
            th = mat_mul(par, matrix_from_quat(plan['rotations'][bones['thigh']][f]))
            ca = mat_mul(th, matrix_from_quat(plan['rotations'][bones['calf']][f]))
            ft = mat_mul(ca, matrix_from_quat(plan['rotations'][bones['foot']][f]))
            hip = fr[bones['thigh']][0]
            old_th, old_ca = samples[str(f)][bones['thigh']], samples[str(f)][bones['calf']]
            knee_off = mat_vec(transpose(old_th[1]), [old_ca[0][i] - old_th[0][i] for i in range(3)])
            knee = [hip[i] + mat_vec(th, knee_off)[i] for i in range(3)]
            old_ft = samples[str(f)][bones['foot']]
            ankle_off = mat_vec(transpose(old_ca[1]), [old_ft[0][i] - old_ca[0][i] for i in range(3)])
            ankle = [knee[i] + mat_vec(ca, ankle_off)[i] for i in range(3)]
            fr[bones['thigh']], fr[bones['calf']], fr[bones['foot']] = (hip, th), (knee, ca), (ankle, ft)
            if ROLES.get('ball_' + s):
                old_b = samples[str(f)]['ball_' + s]
                t_off = mat_vec(transpose(old_ft[1]), [old_b[0][i] - old_ft[0][i] for i in range(3)])
                r_loc = mat_mul(transpose(old_ft[1]), old_b[1])
                fr['ball_' + s] = ([ankle[i] + mat_vec(ft, t_off)[i] for i in range(3)], mat_mul(ft, r_loc))
    return out


class PlanTests(unittest.TestCase):
    def labels(self, phases_r, phases_l=None):
        contacts = [{'foot': 'r', 'landmark': 'both', 'source_frames': [phases_r[0]['source_frames'][0],
                                                                         phases_r[-1]['source_frames'][1]],
                     'phases': phases_r}]
        if phases_l is not None:
            contacts.append({'foot': 'l', 'landmark': 'both', 'source_frames': [0, 1], **(
                {'phases': phases_l} if phases_l else {})})
        return {'contacts': contacts}

    def test_source_frames_map_to_target_frames(self):
        sf = list(range(10, 20))           # the take starts at source frame 10: target k is source 10 + k
        self.assertEqual(mp.target_window(sf, [12, 15]), [2, 5])
        self.assertEqual(mp.target_window(sf, [5, 11]), [0, 1])       # clamped to the take
        self.assertIsNone(mp.target_window(sf, [30, 40]))
        with self.assertRaises(ValueError):
            mp.target_window([3, 2, 4], [2, 3])
        plan, bare = mp.phase_plan({'contacts': [
            {'foot': 'r', 'source_frames': [8, 30], 'phases': [
                {'landmark': 'both', 'source_frames': [8, 13]}, {'landmark': 'ball', 'source_frames': [14, 19]},
                {'landmark': 'ball', 'source_frames': [20, 30]}]},
            {'foot': 'l', 'source_frames': [12, 14]}]}, sf)
        self.assertEqual(bare, 1)
        self.assertEqual([(p['frames'], p['clamped']) for p in plan['r']['phases']],
                         [([0, 3], True), ([4, 9], False)])
        self.assertEqual(plan['r']['dropped'][0]['source_frames'], [20, 30])
        self.assertEqual(plan['l'], {'phases': [], 'dropped': []})

    def test_dropped_phase_and_no_phases_leave_the_bake_alone(self):
        samples = body_frames([0.0, 0.1, 0.2], [0.0] * 3)
        plan = mp.pivot_plan(self.labels([{'landmark': 'ball', 'source_frames': [50, 60]}], phases_l=[]),
                             [0, 1, 2], samples, LANDMARKS, ROLES, PARENTS)
        self.assertFalse(plan['applied'])
        self.assertEqual(plan['rotations'], {})
        self.assertEqual(plan['legs']['r']['dropped'][0]['source_frames'], [50, 60])
        self.assertIn('skipped', plan['legs']['l'])
        self.assertEqual(plan['contacts_without_phases'], 1)
        none = mp.pivot_plan(None, [0, 1, 2], samples, LANDMARKS, ROLES, PARENTS)
        self.assertFalse(none['applied'])

    def test_ball_bone_landmark_rides_the_toe(self):
        bends = [0.0, 0.1, 0.25, 0.4, 0.5, 0.6]
        samples = body_frames([0.0, 0.1, 0.2, 0.3, 0.4, 0.5], bends)
        frames = {int(f): fr for f, fr in samples.items()}
        lm = mp.foot_local_landmarks(frames, LANDMARKS['r'])
        for f, b in enumerate(bends):
            want = [TOE_T[i] + mat_vec(rot_y(b), BALL_LOCAL)[i] for i in range(3)]
            for i in range(3):
                self.assertAlmostEqual(lm['ball'][f][i], want[i], delta=1e-9)
        self.assertEqual(mp.foot_local_landmarks(frames, LANDMARKS['l'])['ball'], LM['ball'])
        plan = mp.pivot_plan(self.labels([{'landmark': 'ball', 'source_frames': [0, 5]}]), list(range(6)), samples,
                             LANDMARKS, ROLES, PARENTS, blend_frames=0)
        after = apply(samples, plan)
        hold = mp.pivot_hold(after, plan, LANDMARKS, samples)
        self.assertLess(hold['r']['held_worst_cm'], 1e-6)
        self.assertEqual(hold['r']['held_frames'], 6)
        self.assertLess(hold['r']['foot_rotation_worst_deg'], 1e-6)
        # a constant ball (the first frame's) would pin the wrong point as the toes bend
        const = dict(LANDMARKS, r=dict(LANDMARKS['r'], ball_bone=None, ball=lm['ball'][0]))
        plan_c = mp.pivot_plan(self.labels([{'landmark': 'ball', 'source_frames': [0, 5]}]), list(range(6)),
                               samples, const, ROLES, PARENTS, blend_frames=0)
        self.assertGreater(mp.pivot_hold(apply(samples, plan_c), plan_c, LANDMARKS, samples)['r']['held_worst_cm'],
                           0.5)

    def test_only_changed_frames_are_written(self):
        samples = body_frames([0.0] * 3 + [0.1, 0.2, 0.3] + [0.3] * 6, [0.0] * 12)
        plan = mp.pivot_plan(self.labels([{'landmark': 'ball', 'source_frames': [3, 5]}]), list(range(12)), samples,
                             LANDMARKS, ROLES, PARENTS, blend_frames=2)
        rep = plan['legs']['r']
        self.assertEqual(rep['frames_changed'], [1, 2, 3, 4, 5, 6, 7])
        self.assertEqual(set(plan['rotations']), {'thigh_r', 'calf_r', 'foot_r'})
        for b, by in plan['rotations'].items():
            self.assertEqual(sorted(by), rep['frames_changed'])
            for f, q in by.items():   # each key on the bake's own hemisphere
                up = PARENTS[b]
                old = mp.quat_from_matrix([list(r) for r in mat_mul(transpose(samples[str(f)][up][1]),
                                                                    samples[str(f)][b][1])])
                self.assertGreaterEqual(sum(x * y for x, y in zip(q, old)), 0.0)
        self.assertIn('skipped', plan['legs']['l'])
        hold = mp.pivot_hold(apply(samples, plan), plan, LANDMARKS, samples)
        self.assertLess(hold['r']['held_worst_cm'], 1e-6)

    def test_hold_sees_a_bad_write(self):
        samples = body_frames([0.0, 0.1, 0.2, 0.3], [0.0] * 4)
        plan = mp.pivot_plan(self.labels([{'landmark': 'ball', 'source_frames': [0, 3]}]), list(range(4)), samples,
                             LANDMARKS, ROLES, PARENTS, blend_frames=0)
        after = apply(samples, plan)
        pos, rot = after[2]['foot_r']
        after[2]['foot_r'] = (pos, mat_mul(rot, rot_y(0.05)))
        hold = mp.pivot_hold(after, plan, LANDMARKS, samples)
        self.assertGreater(hold['r']['foot_rotation_worst_deg'], 2.0)


class FakeOps:
    """The editor as mocap_retarget_run.pivot_write sees it: 'sample' serves the bake, 'set_rotations' records."""

    def __init__(self, samples, readback=1e-5):
        self.samples, self.readback, self.calls = samples, readback, []

    def run_file(self, path, timeout=None, **cfg):
        import unreal_mcp
        unreal_mcp.editor_script(path, cfg)        # every config must be a Python literal, as the editor gets it
        self.calls.append(cfg)
        if cfg['MOCAP_RETARGET_ACTION'] == 'sample':
            return {'samples': {f: {b: {'t': list(fr[b][0]), 'q': mp.quat_from_matrix([list(r) for r in fr[b][1]])}
                                    for b in cfg['BONES']} for f, fr in self.samples.items()}}
        if cfg['MOCAP_RETARGET_ACTION'] == 'set_rotations':
            return {'readback_worst_deg': self.readback}
        raise AssertionError(cfg['MOCAP_RETARGET_ACTION'])


class RunTests(unittest.TestCase):
    def setUp(self):
        import mocap_retarget_run as run
        self.run = run
        self.samples = body_frames([0.0, 0.1, 0.2, 0.3, 0.4], [0.0, 0.1, 0.2, 0.3, 0.4])
        self.canon = {'frames': {'source_frame': [100, 101, 102, 103, 104]}}
        self.labels = {'contacts': [{'foot': 'r', 'landmark': 'both', 'source_frames': [101, 104],
                                     'phases': [{'landmark': 'ball', 'source_frames': [101, 104]}]}]}

    def write(self, labels, readback=1e-5):
        ops = FakeOps(self.samples, readback)
        rec, plan, before = self.run.pivot_write(ops, labels, self.canon, '/Game/X', ROLES, PARENTS, LANDMARKS, 5)
        return ops, rec, plan, before

    def test_writes_the_changed_keys_and_passes_a_held_bake(self):
        ops, rec, plan, before = self.write(self.labels)
        rot = [c for c in ops.calls if c['MOCAP_RETARGET_ACTION'] == 'set_rotations'][0]['ROTATIONS']
        self.assertEqual(set(rot), {'thigh_r', 'calf_r', 'foot_r'})
        self.assertEqual(sorted(rot['calf_r']), plan['legs']['r']['frames_changed'])
        self.assertEqual(plan['legs']['r']['phases'][0]['frames'], [1, 4])      # source 101-104 is target 1-4
        after = {str(f): fr for f, fr in apply(self.samples, plan).items()}
        out = self.run.pivot_check(rec, plan, LANDMARKS, before, after)
        self.assertTrue(out['passed'], out['problems'])
        self.assertTrue(out['applied'])

    def test_a_floor_fix_is_written_recorded_and_checked(self):
        # the heel pitched down while the ball (riding its toe bone) is pinned: the written foot turns, the hold
        # measures the turn against its plan, and the row records the fix per contact
        self.samples = body_frames([0.0, -0.1, -0.2, -0.3, -0.2], [0.0, 0.1, 0.25, 0.4, 0.3])   # the toes bend too
        ops, rec, plan, before = self.write(self.labels)
        after = {str(f): fr for f, fr in apply(self.samples, plan).items()}
        out = self.run.pivot_check(rec, plan, LANDMARKS, before, after)
        self.assertTrue(out['passed'], out['problems'])
        self.assertGreaterEqual(out['hold']['r']['floor_low_cm'], -1e-6)
        self.assertLess(out['hold']['r']['foot_rotation_worst_deg'], 1e-6)
        fix = out['floor']['r']['contacts'][0]
        self.assertEqual(fix['floor_fix_frames'], len(plan['legs']['r']['floor_fix_by_frame']))
        self.assertGreater(fix['floor_fix_max_deg'], 10.0)
        # a bake whose foot was NOT turned (the fix lost on the way) fails twice: rotation off plan, heel underground
        lost = {int(f): dict(fr) for f, fr in after.items()}
        for f in range(1, 5):
            lost[f]['foot_r'] = (lost[f]['foot_r'][0], before[str(f)]['foot_r'][1])
        out = self.run.pivot_check(rec, plan, LANDMARKS, before, lost)
        self.assertFalse(out['passed'])
        self.assertTrue(any('foot rotation moved' in p for p in out['problems']))
        self.assertTrue(any('below the floor' in p for p in out['problems']))

    def test_a_shortfall_is_recorded_for_the_evaluation_and_only_a_broken_plan_fails(self):
        # Grux 07_01 (round 3): 1.45 / 2.81 cm beyond reach at the ends of each stance. The clamp is the honest
        # result, judged by the evaluation's slide and ground bands; only a miss past the sanity bound fails here
        ops, rec, plan, before = self.write(self.labels)
        after = {str(f): fr for f, fr in apply(self.samples, plan).items()}
        for worst, ok in ((2.8145, True), (self.run.PIVOT_REACH_SANITY_CM, True),
                          (self.run.PIVOT_REACH_SANITY_CM + 0.01, False)):
            legs = dict(rec['legs'], r=dict(rec['legs']['r'], reach_shortfall_cm=worst, unreachable=[1, 2]))
            out = self.run.pivot_check(dict(rec, legs=legs), plan, LANDMARKS, before, after)
            self.assertIs(out['passed'], ok, out['problems'])
            self.assertEqual(out['reach']['r']['shortfall_max_cm'], worst)
            self.assertEqual(out['reach']['r']['frames'], 2)
            self.assertNotIn('l', out['reach'])          # a foot with no phase is skipped, not reported
            if not ok:
                self.assertTrue(any('sanity bound' in p for p in out['problems']))

    def test_a_bad_readback_or_an_unmoved_bake_fails(self):
        ops, rec, plan, before = self.write(self.labels, readback=0.5)
        self.assertFalse(self.run.pivot_check(rec, plan, LANDMARKS, before, self.samples)['passed'])
        _, rec, plan, before = self.write(self.labels)
        out = self.run.pivot_check(rec, plan, LANDMARKS, before, self.samples)   # the write did not land
        self.assertFalse(out['passed'])
        self.assertTrue(any('off its anchor' in p for p in out['problems']))

    def test_no_labels_or_no_phases_is_no_pivot_and_passes(self):
        for labels in (None, {'contacts': [{'foot': 'r', 'landmark': 'both', 'source_frames': [101, 104]}]}):
            ops, rec, plan, before = self.write(labels)
            self.assertFalse(rec['applied'])
            self.assertIsNone(plan)
            self.assertFalse(any(c['MOCAP_RETARGET_ACTION'] == 'set_rotations' for c in ops.calls))
            self.assertTrue(self.run.pivot_check(rec, plan, LANDMARKS, before, self.samples)['passed'])

    def test_a_refused_plan_fails_and_writes_nothing(self):
        bad = {'contacts': [{'foot': 'r', 'landmark': 'both', 'source_frames': [100, 104], 'phases': [
            {'landmark': 'ball', 'source_frames': [100, 102]}]},
            {'foot': 'r', 'landmark': 'both', 'source_frames': [102, 104], 'phases': [
                {'landmark': 'heel', 'source_frames': [102, 104]}]}]}          # one foot planted twice at once
        ops, rec, plan, _ = self.write(bad)
        self.assertFalse(any(c['MOCAP_RETARGET_ACTION'] == 'set_rotations' for c in ops.calls))
        self.assertFalse(self.run.pivot_check(rec, plan, LANDMARKS, None, self.samples)['passed'])

    def test_load_labels(self):
        import tempfile
        self.assertIsNone(self.run.load_labels(None))
        self.assertIsNone(self.run.load_labels(os.path.join(tempfile.gettempdir(), 'no-such-labels.json')))
        path = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'Plugins', 'MotionTerminal', 'Tests',
                            'Mocap', 'labels', 'cmu07', '07_01.json')
        self.assertTrue(any(c.get('phases') for c in self.run.load_labels(path)['contacts']))

    def test_cli_has_the_pivot_flags(self):
        seen = []
        orig = self.run.run
        self.run.run = lambda args: seen.append(args) or True
        try:
            self.run.main(['--fbx', 'f', '--canon', 'c', '--record', 'r'])
            self.run.main(['--fbx', 'f', '--canon', 'c', '--record', 'r', '--labels', 'l.json', '--no-pivot'])
        finally:
            self.run.run = orig
        self.assertEqual((seen[0].labels, seen[0].no_pivot), (None, False))
        self.assertEqual((seen[1].labels, seen[1].no_pivot), ('l.json', True))


if __name__ == '__main__':
    unittest.main()
