"""Host tests for Scripts/mocap_stance.py (stance width from the body's own legs)."""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import mocap_pivot as mp  # noqa: E402
import mocap_stance as ms  # noqa: E402
from acclaim import mat_mul, matrix_from_quat, transpose  # noqa: E402

# x is the body's left, y its front, z up (the Paragon component space the profiles are measured in)
ROLES = {'pelvis': 'pelvis', 'thigh_l': 'thigh_l', 'thigh_r': 'thigh_r', 'calf_l': 'calf_l', 'calf_r': 'calf_r',
         'foot_l': 'foot_l', 'foot_r': 'foot_r', 'ball_l': None, 'ball_r': None}
PARENTS = {'pelvis': None, 'thigh_l': 'pelvis', 'calf_l': 'thigh_l', 'foot_l': 'calf_l',
           'thigh_r': 'pelvis', 'calf_r': 'thigh_r', 'foot_r': 'calf_r'}
LANDMARKS = {s: {'foot_bone': 'foot_' + s, 'ball_bone': None, 'heel': [0.0, -5.0, -5.0], 'ball': [0.0, 12.0, -5.0]}
             for s in 'lr'}
PROFILE = {'colliders': {'fitted': {'calf_l': {'radius_p50_cm': 5.5, 'skin': {'radius_cm': [9.0, 8.0]}},
                                    'calf_r': {'radius_p50_cm': 5.5, 'skin': {'radius_cm': [9.0, 8.0]}}}}}
L1, L2 = 45.0, 42.0
HIP_X = 10.0
IDENT = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
N = 20
SOURCE = list(range(100, 100 + N))


def _knee(hip, ankle):
    """The knee of a two-bone leg hip -> ankle bent forward (+y)."""
    d = math.dist(hip, ankle)
    a = (L1 * L1 - L2 * L2 + d * d) / (2 * d)
    h = math.sqrt(L1 * L1 - a * a)
    u = [(ankle[i] - hip[i]) / d for i in range(3)]
    p = [0.0, 1.0, 0.0]
    p = [p[i] - u[i] * sum(p[j] * u[j] for j in range(3)) for i in range(3)]
    n = math.sqrt(sum(c * c for c in p))
    return [hip[i] + u[i] * a + p[i] / n * h for i in range(3)]


def _rot_to(d):
    """A rotation whose x axis is unit d (any roll): a bone's frame pointing down its segment."""
    x = [c / math.sqrt(sum(v * v for v in d)) for c in d]
    ref = [0.0, 0.0, 1.0] if abs(x[2]) < 0.9 else [0.0, 1.0, 0.0]
    y = [ref[1] * x[2] - ref[2] * x[1], ref[2] * x[0] - ref[0] * x[2], ref[0] * x[1] - ref[1] * x[0]]
    n = math.sqrt(sum(c * c for c in y))
    y = [c / n for c in y]
    z = [x[1] * y[2] - x[2] * y[1], x[2] * y[0] - x[0] * y[2], x[0] * y[1] - x[1] * y[0]]
    return tuple((x[i], y[i], z[i]) for i in range(3))


def legs(ankle_l, ankle_r, n=N):
    """Frames of a standing body whose ankles are at ankle_l(f) / ankle_r(f); the hips 2 * HIP_X apart at 90 cm."""
    frames = {}
    for f in range(n):
        fr = {'pelvis': ([0.0, 0.0, 95.0], IDENT)}
        for s, sign, ankle in (('l', 1.0, ankle_l(f)), ('r', -1.0, ankle_r(f))):
            hip = [sign * HIP_X, 0.0, 90.0]
            knee = _knee(hip, ankle)
            fr['thigh_' + s] = (hip, _rot_to([knee[i] - hip[i] for i in range(3)]))
            fr['calf_' + s] = (knee, _rot_to([ankle[i] - knee[i] for i in range(3)]))
            fr['foot_' + s] = (list(ankle), IDENT)
        frames[f] = fr
    return frames


def labels(spans):
    """Labels with one 'both' phase per contact: spans = [(foot, first target frame, last)]."""
    return {'contacts': [{'foot': s, 'landmark': 'both', 'source_frames': [SOURCE[a], SOURCE[b]],
                          'phases': [{'landmark': 'both', 'source_frames': [SOURCE[a], SOURCE[b]]}]}
                         for s, a, b in spans]}


R_DOWN, R_UP = 4, 15      # the right foot's contacts end and start again: frames 5-14 swing (9 and 10 past the ramps)
WALK = labels([('l', 0, N - 1), ('r', 0, R_DOWN), ('r', R_UP, N - 1)])


def swing_r(x):
    """The right ankle at x, lifted and carried forward between its two contacts."""
    def at(f):
        if f <= R_DOWN:
            return [x, -10.0, 5.0]
        if f >= R_UP:
            return [x, 10.0, 5.0]
        w = (f - R_DOWN) / float(R_UP - R_DOWN)
        return [x, -10.0 + 20.0 * w, 5.0 + 8.0 * math.sin(math.pi * w)]
    return at


def widen(frames, lab=WALK, profile=PROFILE):
    return ms.stance_widen(frames, lab, SOURCE, LANDMARKS, ROLES, PARENTS, profile)


def worst(frames):
    lms = {s: mp.foot_local_landmarks(frames, LANDMARKS[s]) for s in 'lr'}
    radii = ms.leg_radii(PROFILE)
    return min(ms.clearance(frames[f], ROLES, lms, f, radii)[0] for f in frames)


class StanceTests(unittest.TestCase):
    def test_the_profile_gives_each_lower_leg_its_median_skin_radius(self):
        # the median radius about the bone, not the covering capsule's (which is the oval's long axis, raised)
        self.assertEqual(ms.leg_radii(PROFILE), {'l': (5.5, 5.5), 'r': (5.5, 5.5)})
        self.assertIsNone(ms.leg_radii({'colliders': {'fitted': {'calf_l': {'radius_p50_cm': 4.0}}}}))
        self.assertIsNone(ms.leg_radii({'colliders': {'fitted': {s: {'radius_p50_cm': 0.0} for s in
                                                                ('calf_l', 'calf_r')}}}))
        self.assertIsNone(ms.leg_radii({}))

    def test_a_straight_leg_bends_its_knee_forward_not_sideways(self):
        # straight legs whose ankles sit inside the hips: set apart, each foot comes in under its hip and the leg
        # must bend. A straight leg has no bend of its own; the knee goes where the bent frames' hinge puts it
        reach = L1 + L2

        def straight(sign):
            def at(f):
                if f >= 15:                                 # the last frames bend the knee: the hinge's evidence
                    return [sign * 3.0, 15.0, 30.0]
                return [sign * 3.0, 0.0, 90.0 - math.sqrt(reach * reach - 49.0) + 1e-9]
            return at
        frames = legs(straight(1.0), straight(-1.0))
        both = labels([('l', 0, N - 1), ('r', 0, N - 1)])
        new, rec = widen(frames, both)
        self.assertTrue(rec['applied'])
        for f in range(15):
            for s in 'lr':
                ahead = new[f]['calf_' + s][0][1]
                self.assertGreater(ahead, 1.0)                                         # bent forward
                self.assertLess(abs(_knee_out(new[f], s)), 0.2 * ahead)                # not sideways

    def test_overlapping_lower_legs_are_set_apart(self):
        frames = legs(lambda f: [3.0, 0.0, 5.0], swing_r(-3.0))
        self.assertLess(worst(frames), -3.0)                      # the baked calves are inside each other
        new, rec = widen(frames)
        self.assertTrue(rec['applied'])
        self.assertGreaterEqual(worst(new), -ms.TOL_CM)
        self.assertLess(rec['before']['min_cm'], -3.0)
        self.assertGreaterEqual(rec['after']['min_cm'], -ms.TOL_CM)
        self.assertEqual(rec['after']['overlap_frames'], 0)
        # each foot went out on its own side: left to +x, right to -x
        self.assertGreater(new[0]['foot_l'][0][0], 3.0)
        self.assertLess(new[0]['foot_r'][0][0], -3.0)

    def test_a_planted_foot_holds_one_offset_over_its_contact(self):
        frames = legs(lambda f: [3.0, 0.0, 5.0], swing_r(-3.0))
        new, rec = widen(frames)
        for s, a, b in (('l', 0, N - 1), ('r', 0, R_DOWN), ('r', R_UP, N - 1)):
            moves = [[new[f]['foot_' + s][0][i] - frames[f]['foot_' + s][0][i] for i in range(3)]
                     for f in range(a, b + 1)]
            for m in moves:
                self.assertLess(math.dist(m, moves[0]), 1e-6)    # no slide: the same world offset every frame
            self.assertAlmostEqual(moves[0][2], 0.0, delta=1e-9)  # sideways only, never off the floor

    def test_the_leg_swings_out_whole_and_keeps_its_lengths_and_foot(self):
        frames = legs(lambda f: [3.0, 0.0, 5.0], swing_r(-3.0))
        new, _ = widen(frames)
        for f in frames:
            for s in 'lr':
                hip, knee, ankle = (new[f][b + '_' + s][0] for b in ('thigh', 'calf', 'foot'))
                self.assertEqual(hip, frames[f]['thigh_' + s][0])          # the pelvis and hips are the bake's
                self.assertAlmostEqual(math.dist(hip, knee), L1, delta=1e-6)
                self.assertAlmostEqual(math.dist(knee, ankle), L2, delta=1e-6)
                self.assertEqual(new[f]['foot_' + s][1], frames[f]['foot_' + s][1])
                # no knock-knee or bow-leg: the knee's sideways offset from the hip -> ankle line is unchanged
                self.assertAlmostEqual(_knee_out(new[f], s), _knee_out(frames[f], s), delta=0.05)

    def test_a_take_that_never_bends_bends_along_the_foot(self):
        # no bent frame anywhere: no hinge to read, the bend goes the way the foot points (+y), not sideways
        reach = L1 + L2

        def straight(sign):
            return lambda f: [sign * 3.0, 0.0, 90.0 - math.sqrt(reach * reach - 49.0) + 1e-9]
        frames = legs(straight(1.0), straight(-1.0))
        new, rec = widen(frames, labels([('l', 0, N - 1), ('r', 0, N - 1)]))
        self.assertTrue(rec['applied'])
        for f in new:
            for s in 'lr':
                self.assertGreater(new[f]['calf_' + s][0][1], 1.0)
                self.assertLess(abs(_knee_out(new[f], s)), 0.2 * new[f]['calf_' + s][0][1])

    def test_an_over_straight_knee_moves_continuously_with_the_offset(self):
        # a knee bent backward (the bake's own) stays on its side: a vanishing offset moves it a vanishing amount
        frames = legs(lambda f: [3.0, 0.0, 5.0], swing_r(-3.0))
        bones = {s: mp.leg_bones(ROLES, PARENTS, s) for s in 'lr'}
        hinge = {s: ms.knee_hinge(frames, bones[s]) for s in 'lr'}
        fr = frames[0]
        hip, knee, ankle = fr['thigh_l'][0], fr['calf_l'][0], fr['foot_l'][0]
        # the knee mirrored behind the hip -> ankle line (front to back at its own height)
        line_y = hip[1] + (ankle[1] - hip[1]) * (knee[2] - hip[2]) / (ankle[2] - hip[2])
        back = [knee[0], 2.0 * line_y - knee[1], knee[2]]
        self.assertLess(back[1], line_y - 1.0)
        bent = {0: dict(fr, calf_l=(back, fr['calf_l'][1]))}
        lengths = {s: {0: (math.dist(hip, back), math.dist(back, ankle))} for s in 'lr'}
        total = {'l': {0: [1e-9, 0.0]}, 'r': {0: [0.0, 0.0]}}
        out, _ = ms._apply(bent, total, bones, lengths, [0], ROLES, hinge)
        self.assertLess(math.dist(out[0]['calf_l'][0], back), 1e-6)

    def test_legs_already_clear_are_left_exactly_as_baked(self):
        frames = legs(lambda f: [14.0, 0.0, 5.0], swing_r(-14.0))
        self.assertGreater(worst(frames), 0.0)
        new, rec = widen(frames)
        self.assertFalse(rec['applied'])
        self.assertEqual(rec['frames_changed'], [])
        self.assertEqual(rec['rotations'], {})
        for f in frames:
            self.assertEqual(new[f], frames[f])

    def test_a_crossed_foot_stays_crossed(self):
        # the left foot crossed over to the right of the right one, side by side: set apart, still crossed
        frames = legs(lambda f: [-3.0, 0.0, 5.0], lambda f: [3.0, 0.0, 5.0])
        both = labels([('l', 0, N - 1), ('r', 0, N - 1)])
        new, rec = widen(frames, both)
        self.assertTrue(rec['applied'])
        self.assertGreaterEqual(worst(new), -ms.TOL_CM)
        for f in new:
            self.assertLess(new[f]['foot_l'][0][0], -3.0)
            self.assertGreater(new[f]['foot_r'][0][0], 3.0)

    def test_the_rotation_keys_rebuild_the_widened_legs(self):
        frames = legs(lambda f: [3.0, 0.0, 5.0], swing_r(-3.0))
        new, rec = widen(frames)
        rot = rec['rotations']
        self.assertEqual(set(rot), {'thigh_l', 'calf_l', 'foot_l', 'thigh_r', 'calf_r', 'foot_r'})
        for f in rec['frames_changed']:
            for s in 'lr':
                parent = frames[f]['pelvis'][1]
                for b in ('thigh_' + s, 'calf_' + s, 'foot_' + s):
                    if f not in rot[b]:
                        continue
                    parent_new = parent if b.startswith('thigh') else new[f][PARENTS[b]][1]
                    got = mat_mul(parent_new, matrix_from_quat(rot[b][f]))
                    off = mat_mul(got, transpose(new[f][b][1]))
                    self.assertAlmostEqual(off[0][0] + off[1][1] + off[2][2], 3.0, delta=1e-9)

    def test_no_fitted_legs_or_no_contacts_is_no_stance(self):
        frames = legs(lambda f: [3.0, 0.0, 5.0], swing_r(-3.0))
        for lab, prof, why in ((WALK, {}, 'calf'), ({'contacts': []}, PROFILE, 'contact')):
            new, rec = widen(frames, lab, prof)
            self.assertFalse(rec['applied'])
            self.assertIn(why, rec['reason'])
            self.assertEqual(new, frames)

    def test_the_hold_measures_the_written_ankles_off_the_pivots_frames(self):
        frames = legs(lambda f: [3.0, 0.0, 5.0], swing_r(-3.0))
        new, rec = widen(frames)
        self.assertLess(ms.stance_hold(new, rec)['worst_cm'], 1e-9)
        self.assertGreater(ms.stance_hold(frames, rec)['worst_cm'], 0.5)          # the write did not land
        skip = {s: list(range(N)) for s in 'lr'}
        self.assertEqual(ms.stance_hold(frames, rec, skip)['frames'], 0)           # the pivot re-solved them all

    def test_the_pivots_keys_win_where_both_write(self):
        stance = {'a': {1: [1.0, 0.0, 0.0, 0.0], 2: [1.0, 0.0, 0.0, 0.0]}, 'b': {1: [1.0, 0.0, 0.0, 0.0]}}
        pivot = {'a': {2: [0.0, 1.0, 0.0, 0.0]}, 'c': {5: [0.0, 0.0, 1.0, 0.0]}}
        self.assertEqual(ms.merge_keys(stance, pivot), {'a': {1: [1.0, 0.0, 0.0, 0.0], 2: [0.0, 1.0, 0.0, 0.0]},
                                                        'b': {1: [1.0, 0.0, 0.0, 0.0]},
                                                        'c': {5: [0.0, 0.0, 1.0, 0.0]}})


def _knee_out(fr, s):
    """The knee's offset from the hip -> ankle line along the hips' left-right axis (+: outward)."""
    hip, knee, ankle = fr['thigh_' + s][0], fr['calf_' + s][0], fr['foot_' + s][0]
    u = [ankle[i] - hip[i] for i in range(3)]
    n = math.sqrt(sum(c * c for c in u))
    u = [c / n for c in u]
    k = [knee[i] - hip[i] for i in range(3)]
    perp = [k[i] - u[i] * sum(k[j] * u[j] for j in range(3)) for i in range(3)]
    return perp[0] * (1.0 if s == 'l' else -1.0)


class RunTests(unittest.TestCase):
    """pivot_write with a profile: the stance keys go out with the pivot's, and pivot_check holds them."""

    def test_the_stance_is_written_with_the_pivot_and_checked(self):
        import mocap_retarget_run as run
        from test_mocap_pivot import FakeOps
        frames = legs(lambda f: [3.0, 0.0, 5.0], swing_r(-3.0))
        canon = {'frames': {'source_frame': SOURCE}}
        ops = FakeOps(frames)
        # this take's ten-frame swing would be all ramp at the run's RAMP_FRAMES; the stance-only keys need a frame
        # no ramp claims, so the pivot's ramps keep their pre-round-19 length here
        ramp = mp.RAMP_FRAMES
        mp.RAMP_FRAMES = mp.BLEND_FRAMES
        try:
            rec, plan, before = run.pivot_write(ops, WALK, canon, '/Game/X', ROLES, PARENTS, LANDMARKS, N,
                                                profile=PROFILE)
        finally:
            mp.RAMP_FRAMES = ramp
        self.assertTrue(rec['stance']['applied'])
        rot = [c for c in ops.calls if c['MOCAP_RETARGET_ACTION'] == 'set_rotations'][0]['ROTATIONS']
        self.assertEqual(sorted(rot['calf_r']), list(range(N)))
        # the swing past the pivot's ramps is written too: those keys are the stance's alone
        swing = [f for f in range(N) if f not in plan['legs']['r']['frames_changed']]
        self.assertTrue(swing)
        self.assertEqual(rot['calf_r'][swing[0]], plan['stance']['rotations']['calf_r'][swing[0]])
        # the bake the keys make: the pivot's frames from its plan, the rest from the stance
        after = {}
        for f in range(N):
            fr = dict(before[f])
            for s in 'lr':
                leg = mp.leg_bones(ROLES, PARENTS, s)
                g = fr[leg['parent']][1]
                for b in (leg['thigh'], leg['calf'], leg['foot']):
                    g = mat_mul(g, matrix_from_quat(rot[b][f]))
                    fr[b] = (fr[b][0], g)
                hip = fr[leg['thigh']][0]
                knee = [hip[i] + (fr[leg['thigh']][1][i][0]) * L1 for i in range(3)]
                ankle = [knee[i] + (fr[leg['calf']][1][i][0]) * L2 for i in range(3)]
                fr[leg['calf']] = (knee, fr[leg['calf']][1])
                fr[leg['foot']] = (ankle, fr[leg['foot']][1])
            after[str(f)] = fr
        out = run.pivot_check(rec, plan, LANDMARKS, before, after)
        self.assertTrue(out['passed'], out['problems'])
        self.assertLess(out['stance']['hold']['worst_cm'], run.PIVOT_HOLD_TOL_CM)
        self.assertGreaterEqual(out['stance']['bake']['min_cm'], -ms.TOL_CM)        # shipped clear, pivot included
        out = run.pivot_check(rec, plan, LANDMARKS, before, {str(f): fr for f, fr in frames.items()})
        self.assertFalse(out['passed'])
        self.assertTrue(any('stance' in p for p in out['problems']))

    def test_a_broken_bake_is_refused_not_raised(self):
        import mocap_retarget_run as run
        from test_mocap_pivot import FakeOps
        frames = legs(lambda f: [3.0, 0.0, 5.0], swing_r(-3.0))
        frames[7]['calf_l'] = ([frames[7]['calf_l'][0][0], frames[7]['calf_l'][0][1], 20.0],
                               frames[7]['calf_l'][1])          # a calf 20 cm too long: a broken bake
        ops = FakeOps(frames)
        rec, plan, _ = run.pivot_write(ops, WALK, {'frames': {'source_frame': SOURCE}}, '/Game/X', ROLES, PARENTS,
                                       LANDMARKS, N, profile=PROFILE)
        self.assertIsNone(plan)
        self.assertFalse(rec['passed'])
        self.assertTrue(any('refused' in p for p in rec['problems']))
        self.assertFalse(any(c['MOCAP_RETARGET_ACTION'] == 'set_rotations' for c in ops.calls))

    def test_no_profile_is_the_pivot_alone(self):
        import mocap_retarget_run as run
        from test_mocap_pivot import FakeOps
        frames = legs(lambda f: [3.0, 0.0, 5.0], swing_r(-3.0))
        ops = FakeOps(frames)
        rec, plan, before = run.pivot_write(ops, WALK, {'frames': {'source_frame': SOURCE}}, '/Game/X', ROLES,
                                            PARENTS, LANDMARKS, N)
        self.assertFalse(rec['stance']['applied'])
        self.assertIsNone(plan.get('stance'))
        for f, fr in before.items():
            for b, (pos, _) in fr.items():
                self.assertLess(math.dist(pos, frames[int(f)][b][0]), 1e-9)

    def test_cli_has_the_stance_flag(self):
        import mocap_retarget_run as run
        seen = []
        orig = run.run
        run.run = lambda args: seen.append(args) or True
        try:
            run.main(['--fbx', 'f', '--canon', 'c', '--record', 'r'])
            run.main(['--fbx', 'f', '--canon', 'c', '--record', 'r', '--no-stance'])
        finally:
            run.run = orig
        self.assertEqual((seen[0].no_stance, seen[1].no_stance), (False, True))


if __name__ == '__main__':
    unittest.main()
