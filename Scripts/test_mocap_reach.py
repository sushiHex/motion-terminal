"""The pelvis reach (mocap_reach) and the leg stages around it (mocap_retarget_run.leg_plan, pivot_write's write,
leg_replay.py): a planted foot the hip walks away from no longer locks its knee straight."""
import json
import math
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import knee_hitch  # noqa: E402
import mocap_pivot as mp  # noqa: E402
import mocap_reach as mreach  # noqa: E402
from acclaim import mat_vec, quat_from_matrix  # noqa: E402

L1, L2 = 45.0, 40.0
IDENT = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
LM = {'heel': [-5.0, 0.0, -8.0], 'ball': [15.0, 0.0, -8.0]}
ROLES = {'pelvis': 'pelvis', 'thigh_l': 'thigh_l', 'calf_l': 'calf_l', 'foot_l': 'foot_l',
         'thigh_r': 'thigh_r', 'calf_r': 'calf_r', 'foot_r': 'foot_r'}
PARENTS = {'root': None, 'pelvis': 'root', 'thigh_l': 'pelvis', 'thigh_r': 'pelvis', 'calf_l': 'thigh_l',
           'calf_r': 'thigh_r', 'foot_l': 'calf_l', 'foot_r': 'calf_r'}
LANDMARKS = {s: {'foot_bone': 'foot_' + s, 'ball_bone': None, 'heel': LM['heel'], 'ball': LM['ball']} for s in 'lr'}


def leg(hip, ankle, forward=(1.0, 0.0, 0.0)):
    """(knee, thigh rot, calf rot): the two-bone leg from hip to ankle bending toward `forward`, clamped straight
    past reach (as a limb solver leaves it); each bone's +X along it."""
    u = mp._unit(mp._sub(ankle, hip))
    d = min(mp._norm(mp._sub(ankle, hip)), L1 + L2)
    a = (L1 * L1 - L2 * L2 + d * d) / (2.0 * d)
    h = math.sqrt(max(0.0, L1 * L1 - a * a))
    p = mp._sub(list(forward), mp._scale(u, mp._dot(list(forward), u)))
    p = mp._unit(p)
    knee = mp._add(hip, mp._add(mp._scale(u, a), mp._scale(p, h)))
    end = mp._add(hip, mp._scale(u, d))
    return knee, mp._min_rotation([1.0, 0.0, 0.0], mp._unit(mp._sub(knee, hip))), \
        mp._min_rotation([1.0, 0.0, 0.0], mp._unit(mp._sub(end, knee))), end


def walk(n=21, hip_z=92.0, reach_x=24.0, swing_bend=True):
    """The right foot planted flat at the origin (ankle 8 cm up) while the hips walk from -reach_x to +reach_x in x:
    the leg is bent mid-stance and past its reach at both ends; the left leg hangs bent under its hip."""
    frames = {}
    for f in range(n):
        x = -reach_x + 2.0 * reach_x * f / (n - 1)
        row = {'root': ([0.0, 0.0, 0.0], IDENT), 'pelvis': ([x, 0.0, hip_z + 5.0], IDENT)}
        for s, y, ankle in (('r', -10.0, [0.0, -10.0, 8.0]),
                            ('l', 10.0, [x + 10.0, 10.0, hip_z - (70.0 if swing_bend else 84.0)])):
            hip = [x, y, hip_z]
            knee, tr, cr, end = leg(hip, ankle)
            row['thigh_' + s], row['calf_' + s], row['foot_' + s] = (hip, tr), (knee, cr), (end, IDENT)
        frames[f] = row
    return frames


def sampled(frames):
    return {'samples': {str(f): {b: {'t': list(p), 'q': quat_from_matrix([list(r) for r in rot])}
                                 for b, (p, rot) in fr.items()} for f, fr in frames.items()}}


def labels(n):
    return {'contacts': [{'foot': 'r', 'landmark': 'both', 'source_frames': [0, n - 1],
                          'phases': [{'landmark': 'both', 'source_frames': [0, n - 1]}]}]}


def inputs(frames, reach=True, source_flex=None):
    n = len(frames)
    return {'sampled': sampled(frames), 'labels': labels(n), 'source_frames': list(range(n)),
            'landmarks': LANDMARKS, 'roles': ROLES, 'parents': PARENTS, 'profile': None,
            'source_flex': source_flex, 'dt': 1.0 / 120.0, 'reach': reach}


def flex(fr, s):
    return mreach.flexion_deg(fr['thigh_' + s][0], fr['calf_' + s][0], fr['foot_' + s][0])


class MathTests(unittest.TestCase):
    def test_reach_and_window(self):
        self.assertAlmostEqual(mreach.reach_cm(L1, L2, 0.0), L1 + L2)
        r10 = mreach.reach_cm(L1, L2, 10.0)
        self.assertLess(r10, L1 + L2)
        lo, hi = mreach.leg_window([0.0, 0.0, 100.0], [0.0, 0.0, 100.0 - (L1 + L2)], L1, L2, 10.0)
        # straight down at full reach: drop the hip until it is r10 above the ankle
        self.assertAlmostEqual(lo, L1 + L2 - r10, places=9)
        self.assertGreater(hi, lo)
        self.assertIsNone(mreach.leg_window([0.0, 0.0, 100.0], [r10 + 1.0, 0.0, 100.0], L1, L2, 10.0))
        # a swing ankle folded up near the hip: no drop may bring the hip nearer than the folded leg reaches
        lo, hi = mreach.leg_window([0.0, 0.0, 100.0], [0.0, 0.0, 94.0], L1, L2, 10.0)
        self.assertAlmostEqual(hi, 6.0 - abs(L1 - L2) - mreach.REACH_EPS_CM, places=9)

    def test_a_drop_never_folds_the_other_leg_past_its_reach(self):
        frames = walk()
        for f in frames:                                 # the left ankle tucked up 6 cm under its hip
            hip = frames[f]['thigh_l'][0]
            ankle = [hip[0] + 0.5, hip[1], hip[2] - 6.0]
            knee, tr, cr, end = leg(hip, ankle)
            frames[f]['calf_l'], frames[f]['foot_l'] = (knee, cr), (end, IDENT)
            frames[f]['thigh_l'] = (hip, tr)
        n = len(frames)
        pivot = mp.pivot_plan(labels(n), list(range(n)), frames, LANDMARKS, ROLES, PARENTS)
        reach = mreach.plan_drop(frames, pivot, ROLES, PARENTS)
        self.assertTrue(reach['conflict_frames'])
        for f in reach['conflict_frames']:          # held to what the folded leg allows
            self.assertLessEqual(reach['drop'].get(f, 0.0), 6.0 - math.sqrt(25.0 - 0.25) + 1e-9)
        self.assertTrue(set(reach['unmet']['r']) & set(reach['conflict_frames']))
        _, low = mreach.lower_legs(frames, reach['drop'], ROLES, PARENTS, mreach.hinges(frames, ROLES, PARENTS))
        self.assertEqual(low['unreachable']['l'], {})        # the folded leg keeps its ankle

    def test_a_leg_already_at_its_floor_asks_for_nothing(self):
        frames = walk(hip_z=80.0, reach_x=10.0)
        n = len(frames)
        flex_r = [flex(frames[f], 'r') for f in sorted(frames)]
        reach = mreach.plan_drop(frames, None, ROLES, PARENTS, {'l': [0.0] * n, 'r': flex_r})
        self.assertFalse(reach['applied'])

    def test_envelope_covers_the_need_without_a_kink(self):
        keys = list(range(60))
        need = {30: 1.0, 31: 1.2, 32: 0.4}
        env = mreach.envelope(need, keys, 6)
        for f, z in need.items():
            self.assertGreaterEqual(env[f] + 1e-12, z)
        self.assertEqual(env[0], 0.0)
        self.assertEqual(env[59], 0.0)
        second = [abs(env[k + 1] - 2 * env[k] + env[k - 1]) for k in keys[1:-1]]
        self.assertLess(max(second), 0.5 * max(need.values()))
        self.assertEqual(mreach.envelope({}, keys, 6), {k: 0.0 for k in keys})

    def test_knee_floor_follows_the_source_down_to_min_flex(self):
        src = {'l': [3.0, 30.0], 'r': None}
        self.assertEqual(mreach.knee_floor_deg(src, 'l', 0), 3.0)
        self.assertEqual(mreach.knee_floor_deg(src, 'l', 1), mreach.MIN_FLEX_DEG)
        self.assertEqual(mreach.knee_floor_deg(src, 'r', 0), mreach.MIN_FLEX_DEG)
        self.assertEqual(mreach.knee_floor_deg(None, 'l', 0), mreach.MIN_FLEX_DEG)


class LegPlanTests(unittest.TestCase):
    def setUp(self):
        import mocap_retarget_run as run
        self.run = run

    def test_without_the_reach_the_planted_leg_locks_straight(self):
        frames = walk()
        legs = self.run.leg_plan(inputs(frames, reach=False))
        r = legs['knee']['final']['r']
        self.assertTrue(any(v < knee_hitch.STRAIGHT_DEG for v in r))     # the defect: locked on its line
        self.assertTrue(legs['plan']['legs']['r']['unreachable'])
        self.assertEqual(legs['translations'], {})

    def test_the_reach_keeps_the_knee_bent_and_the_foot_planted(self):
        frames = walk()
        legs = self.run.leg_plan(inputs(frames))
        reach = legs['reach']
        self.assertTrue(reach['applied'])
        self.assertLessEqual(reach['max_cm'], mreach.CAP_CM)
        # every planted frame is now reached: no clamp, the knee kept at least MIN_FLEX_DEG
        rep = legs['plan']['legs']['r']
        self.assertEqual(rep['unreachable'], [])
        self.assertEqual(rep['hip_drop_frames'], sorted(reach['drop']))
        r = legs['knee']['final']['r']
        self.assertGreaterEqual(min(r), mreach.MIN_FLEX_DEG - 1e-6)
        # the planted sole on its anchor (the ball and heel on the floor where they were), every held frame
        anchor = rep['anchors'][0]['anchor']
        for f in rep['held_frames']:
            ankle, rot = legs['plan']['solved']['r'][f]['foot_r']
            mid = [(LM['heel'][i] + LM['ball'][i]) / 2.0 for i in range(3)]
            p = mp._add(ankle, mat_vec(rot, mid))
            self.assertLess(math.dist(p, anchor), 1e-6)
            self.assertEqual(rot, frames[f]['foot_r'][1])
        # the thigh solved from the lowered hip, the bones keep their lengths
        for f, z in reach['drop'].items():
            th = legs['plan']['solved']['r'][f]['thigh_r'][0]
            self.assertAlmostEqual(th[2], frames[f]['thigh_r'][0][2] - z, places=9)
            sol = legs['plan']['solved']['r'][f]
            self.assertAlmostEqual(math.dist(sol['thigh_r'][0], sol['calf_r'][0]), L1, places=6)
            self.assertAlmostEqual(math.dist(sol['calf_r'][0], sol['foot_r'][0]), L2, places=6)
        # the hitch measure moves: no straight frame, no lock-and-release
        before = knee_hitch.measure(legs['knee']['bake']['r'])
        after = knee_hitch.measure(r)
        self.assertGreater(before['straight_frames'], 0)
        self.assertEqual(after['straight_frames'], 0)
        self.assertLess(after['hitch_deg'], before['hitch_deg'])
        # the pelvis's move is the drop, down
        moves = legs['translations']['pelvis']
        self.assertEqual(sorted(moves), sorted(reach['drop']))
        for f, v in moves.items():
            self.assertEqual(v[:2], [0.0, 0.0])
            self.assertAlmostEqual(v[2], -reach['drop'][f])

    def test_the_other_leg_keeps_its_ankle_and_bends_on_its_own_side(self):
        frames = walk()
        legs = self.run.leg_plan(inputs(frames))
        changed = legs['lowered']['frames_changed']['l']
        self.assertTrue(changed)
        self.assertEqual(legs['lowered']['unreachable']['l'], {})
        # the pivot solves its own frames: the lowering leaves them to it
        self.assertFalse(set(legs['lowered']['frames_changed'].get('r', []))
                         & set(legs['plan']['legs']['r']['frames_changed']))
        for f in changed:
            self.assertGreater(legs['knee']['final']['l'][f], legs['knee']['bake']['l'][f])
        self.assertTrue(set(legs['keys']['thigh_l']) >= set(changed))
        low, _ = mreach.lower_legs(frames, legs['reach']['drop'], ROLES, PARENTS, mreach.hinges(frames, ROLES, PARENTS))
        for f in changed:
            self.assertLess(math.dist(low[f]['foot_l'][0], frames[f]['foot_l'][0]), 1e-9)
            self.assertEqual(low[f]['foot_l'][1], frames[f]['foot_l'][1])
            self.assertAlmostEqual(low[f]['calf_l'][0][1], 10.0, places=6)     # its own plane: no sideways kick

    def test_a_body_with_slack_is_left_exactly_as_it_was(self):
        frames = walk(hip_z=80.0, reach_x=10.0)          # the knee bent past MIN_FLEX_DEG on every frame
        on = self.run.leg_plan(inputs(frames))
        off = self.run.leg_plan(inputs(frames, reach=False))
        self.assertFalse(on['reach']['applied'])
        self.assertEqual(on['keys'], off['keys'])
        self.assertEqual(on['translations'], {})
        self.assertGreater(min(on['knee']['final']['r']), mreach.MIN_FLEX_DEG)

    def test_a_source_that_holds_its_knee_straight_keeps_it_so(self):
        frames = walk()
        n = len(frames)
        straight = self.run.leg_plan(inputs(frames, source_flex={'l': [60.0] * n, 'r': [0.0] * n}))
        bent = self.run.leg_plan(inputs(frames))
        # still lowered (a planted foot past the straight leg cannot be held without it), but only to reach it
        self.assertTrue(straight['reach']['applied'])
        self.assertLess(straight['reach']['max_cm'], bent['reach']['max_cm'])
        self.assertEqual(straight['plan']['legs']['r']['unreachable'], [])
        self.assertLess(min(straight['knee']['final']['r']), mreach.MIN_FLEX_DEG)

    def test_a_straight_knee_bends_on_its_hinge_not_sideways(self):
        frames = walk()
        hinge = mreach.hinges(frames, ROLES, PARENTS)['r']
        f = 0                                           # baked straight, past reach
        self.assertLess(flex(frames[f], 'r'), 1e-6)
        hip, th_rot = frames[f]['thigh_r']
        ankle = frames[f]['foot_r'][0]
        low = mp._add(hip, [0.0, 0.0, -3.0])
        side = mp.bend_side(hip, frames[f]['calf_r'][0], low, ankle, th_rot, hinge)
        self.assertIsNotNone(side)
        self.assertGreater(side[0], 0.5)                # forward, as the take's knee bends
        self.assertLess(abs(side[1]), 1e-6)             # in the leg's own plane
        self.assertLess(abs(mp._dot(side, mp._unit(mp._sub(ankle, low)))), 1e-9)
        # without a hinge a straight knee has no side of its own
        self.assertIsNone(mp.bend_side(hip, frames[f]['calf_r'][0], low, ankle, th_rot, None))
        # a bent knee keeps its own side, whatever the hinge says, and with no move it is the side _solve takes
        g = 10
        hip_g, knee_g, ankle_g = frames[g]['thigh_r'][0], frames[g]['calf_r'][0], frames[g]['foot_r'][0]
        bent = mp.bend_side(hip_g, knee_g, mp._add(hip_g, [0.0, 0.0, -1.0]), ankle_g, frames[g]['thigh_r'][1],
                            [0.0, 0.0, 1.0])
        self.assertGreater(bent[0], 0.5)
        same = mp.bend_side(hip_g, knee_g, hip_g, ankle_g, frames[g]['thigh_r'][1], [0.0, 0.0, 1.0])
        a = mp._solve(hip_g, knee_g, ankle_g, ankle_g, L1, L2, same)[0]
        b = mp._solve(hip_g, knee_g, ankle_g, ankle_g, L1, L2)[0]
        self.assertLess(math.dist(a, b), 1e-9)


def landing(n=40, c=30, drop_z=2.0, pitch_deg=12.0):
    """A right foot swinging forward into a plant at frame c: the ankle decelerates to rest over the frames before c,
    the sole arriving drop_z cm above the floor and pitched toes-up by pitch_deg (both the bake's error the pivot's
    floor anchor and floor turn correct). The left leg hangs under its hip."""
    frames = {}
    for f in range(n):
        x = -10.0
        t = min(1.0, f / float(c))
        ax = -30.0 + 30.0 * (1.0 - (1.0 - t) ** 2)          # forward, decelerating to rest at c
        az = 8.0 + drop_z + 6.0 * (1.0 - t) ** 2
        pitch = math.radians(pitch_deg + 20.0 * (1.0 - t))
        rot = ((math.cos(pitch), 0.0, -math.sin(pitch)), (0.0, 1.0, 0.0), (math.sin(pitch), 0.0, math.cos(pitch)))
        row = {'root': ([0.0, 0.0, 0.0], IDENT), 'pelvis': ([x, 0.0, 85.0], IDENT)}
        for s, y, ankle, frot in (('r', -10.0, [ax, -10.0, az], rot), ('l', 10.0, [x, 10.0, 18.0], IDENT)):
            hip = [x, y, 80.0]
            knee, tr, cr, end = leg(hip, ankle)
            row['thigh_' + s], row['calf_' + s], row['foot_' + s] = (hip, tr), (knee, cr), (end, frot)
        frames[f] = row
    return frames


class RampTests(unittest.TestCase):
    """Round 19 walk note on both bodies, "legs still have a jutter just before the heel plant": the run's ramp eases
    the contact's own correction onto the swing (mocap_pivot RAMP_FRAMES)."""

    def plans(self, frames, c=30):
        labels_c = {'contacts': [{'foot': 'r', 'landmark': 'both', 'source_frames': [c, len(frames) - 1],
                                  'phases': [{'landmark': 'both', 'source_frames': [c, len(frames) - 1]}]}]}
        sf = list(range(len(frames)))
        old = mp.pivot_plan(labels_c, sf, frames, LANDMARKS, ROLES, PARENTS)
        new = mp.pivot_plan(labels_c, sf, frames, LANDMARKS, ROLES, PARENTS, ramp_frames=mp.RAMP_FRAMES)
        return old, new

    def ankles(self, frames, plan):
        out = {f: list(fr['foot_r'][0]) for f, fr in frames.items()}
        for f, b in plan['solved']['r'].items():
            out[f] = list(b['foot_r'][0])
        return [out[f] for f in sorted(out)]

    def test_the_ease_has_no_slope_at_either_end(self):
        self.assertEqual(mp.ease(0.0), 0.0)
        self.assertEqual(mp.ease(1.0), 1.0)
        self.assertEqual(mp.ease(-1.0), 0.0)
        self.assertEqual(mp.ease(2.0), 1.0)
        self.assertAlmostEqual(mp.ease(0.5), 0.5)
        h = 1e-6
        self.assertLess(mp.ease(h) / h, 1e-5)
        self.assertLess((1.0 - mp.ease(1.0 - h)) / h, 1e-5)

    def test_the_plant_arrives_without_a_jolt_and_holds_as_before(self):
        frames = landing()
        old, new = self.plans(frames)
        a_old, a_new = self.ankles(frames, old), self.ankles(frames, new)
        fwd = [1.0, 0.0, 0.0]
        m_old = knee_hitch.pre_plant(a_old, [30], 120.0, fwd)
        m_new = knee_hitch.pre_plant(a_new, [30], 120.0, fwd)
        self.assertLess(m_new['accel_max_cm_s2'], 0.5 * m_old['accel_max_cm_s2'])
        # the plant itself is the same: held frames on their anchor, the same solve
        self.assertEqual(new['legs']['r']['held_frames'], old['legs']['r']['held_frames'])
        for f in new['legs']['r']['held_frames']:
            for b in ('thigh_r', 'calf_r', 'foot_r'):
                self.assertLess(math.dist(new['solved']['r'][f][b][0], old['solved']['r'][f][b][0]), 1e-9)
        # entering: the first ramp frame moves with the bake (no step), the frame before contact barely moves
        c, room = 30, mp.RAMP_FRAMES
        first = c - room
        step = lambda a, f: math.dist(a[f], a[f - 1])
        self.assertAlmostEqual(step(a_new, first), math.dist(frames[first]['foot_r'][0], frames[first - 1]['foot_r'][0]),
                               delta=0.05)
        self.assertLess(step(a_new, c), 0.25 * step(a_old, c - room + 11))

    def test_the_ramp_eases_only_the_contacts_correction(self):
        frames = landing()
        _, new = self.plans(frames)
        c = 30
        want_c = new['legs']['r']['want_by_frame'][c]
        move = mp._sub(want_c, frames[c]['foot_r'][0])
        for f in range(c - mp.RAMP_FRAMES, c):
            w = mp.ease((mp.RAMP_FRAMES + 1.0 - (c - f)) / (mp.RAMP_FRAMES + 1.0))
            got = new['legs']['r']['want_by_frame'][f]
            want = mp._add(frames[f]['foot_r'][0], mp._scale(move, w))
            # exactly that, or that raised straight up by the floor guard (a sole that would dip under the floor)
            self.assertLess(math.hypot(got[0] - want[0], got[1] - want[1]), 1e-9)
            self.assertGreaterEqual(got[2] - want[2], -1e-9)

    def test_a_short_last_phase_exits_from_where_it_is_planned(self):
        # a one-frame last phase is still mid-switch on its frame: the exit ramp starts from that, not from the
        # fully planted pose (which would step the foot by the switch's remaining blend)
        frames = landing(n=60)
        sf = list(range(len(frames)))
        lab = {'contacts': [{'foot': 'r', 'landmark': 'both', 'source_frames': [30, 40], 'phases': [
            {'landmark': 'both', 'source_frames': [30, 39]}, {'landmark': 'ball', 'source_frames': [40, 40]}]}]}
        plan = mp.pivot_plan(lab, sf, frames, LANDMARKS, ROLES, PARENTS, ramp_frames=mp.RAMP_FRAMES)
        w = plan['legs']['r']['want_by_frame']
        self.assertLess(math.dist(w[41], w[40]), 0.2)

    def test_the_heel_arrives_along_the_source_heels_path(self):
        # round 19: the bake's swing heel stepped back before contact; the approach brings it in along the source's
        frames = landing()
        c, n = 30, len(frames)
        src = {f: [-40.0 * (1.0 - min(1.0, f / float(c))) ** 2, -10.0, 4.0 * (1.0 - min(1.0, f / float(c))) ** 2]
               for f in range(n)}
        appr = {'r': {'both': src, 'scale': 1.25}}            # the contact plants its sole's midpoint
        lab = {'contacts': [{'foot': 'r', 'landmark': 'both', 'source_frames': [c, n - 1],
                             'phases': [{'landmark': 'both', 'source_frames': [c, n - 1]}]}]}
        plan = mp.pivot_plan(lab, list(range(n)), frames, LANDMARKS, ROLES, PARENTS, ramp_frames=mp.RAMP_FRAMES,
                             approach=appr, approach_frames=mp.APPROACH_FRAMES)
        rep = plan['legs']['r']
        self.assertEqual(rep['unreachable'], [])
        solved = plan['solved']['r']
        mid = [(LM['heel'][i] + LM['ball'][i]) / 2.0 for i in range(3)]
        sole = lambda f: mp._add(solved[f]['foot_r'][0], mat_vec(solved[f]['foot_r'][1], mid))
        full = int(mp.APPROACH_FRAMES * (1.0 - mp.APPROACH_FULL))     # the frames that follow the source whole
        for f in range(c - full + 1, c):
            want = mp._add(sole(c), mp._scale(mp._sub(src[f], src[c]), 1.25))
            got = sole(f)
            # on the path, or raised straight up from it by the floor guard (this foot lands toes-up, its heel low)
            self.assertLess(math.hypot(got[0] - want[0], got[1] - want[1]), 1e-6)
            self.assertGreaterEqual(got[2] - want[2], -1e-6)
        fwd = [1.0, 0.0, 0.0]
        m = knee_hitch.pre_plant([sole(f) if f in solved else mp._add(frames[f]['foot_r'][0], mat_vec(
            frames[f]['foot_r'][1], mid)) for f in range(n)], [c], 120.0, fwd)
        self.assertEqual(m['reversals_fwd'], 0)
        # and the plant holds where and when it did
        old = mp.pivot_plan(lab, list(range(n)), frames, LANDMARKS, ROLES, PARENTS, ramp_frames=mp.RAMP_FRAMES)
        self.assertEqual(rep['held_frames'], old['legs']['r']['held_frames'])
        for f in rep['held_frames']:
            self.assertLess(math.dist(solved[f]['foot_r'][0], old['solved']['r'][f]['foot_r'][0]), 1e-9)

    def test_a_ramp_keeps_the_sole_above_the_floor(self):
        frames = landing(drop_z=-1.5, pitch_deg=-8.0)        # a bake whose sole sinks into the floor before contact
        c, n = 30, len(frames)
        lab = {'contacts': [{'foot': 'r', 'landmark': 'both', 'source_frames': [c, n - 1],
                             'phases': [{'landmark': 'both', 'source_frames': [c, n - 1]}]}]}
        plan = mp.pivot_plan(lab, list(range(n)), frames, LANDMARKS, ROLES, PARENTS, ramp_frames=mp.RAMP_FRAMES)
        solved = plan['solved']['r']
        ramp = [f for f in solved if f < c]
        self.assertTrue(ramp)
        for f in ramp:
            a, r = solved[f]['foot_r']
            for name in ('heel', 'ball'):
                self.assertGreaterEqual(mp._add(a, mat_vec(r, LM[name]))[2], -1e-6)

    def test_without_ramp_frames_the_pivot_is_as_before(self):
        frames = landing()
        sf = list(range(len(frames)))
        lab = {'contacts': [{'foot': 'r', 'landmark': 'both', 'source_frames': [30, 39],
                             'phases': [{'landmark': 'both', 'source_frames': [30, 39]}]}]}
        a = mp.pivot_plan(lab, sf, frames, LANDMARKS, ROLES, PARENTS)
        self.assertEqual(sorted(a['legs']['r']['frames_changed'])[0], 30 - mp.BLEND_FRAMES)


def turns(series, eps=0.5):
    """Direction reversals of a series, a turn counted once it has moved eps back from its last extreme."""
    n, d, ext = 0, 0, series[0]
    for x in series[1:]:
        if d == 0:
            if abs(x - ext) > eps:
                d, ext = (1 if x > ext else -1), x
        elif (x - ext) * d > 0:
            ext = x
        elif abs(x - ext) > eps:
            n, d, ext = n + 1, -d, x
    return n


def rot_z(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))


def heading(v):
    return math.degrees(math.atan2(v[1], v[0]))


def sole_heading(rot):
    return heading(mat_vec(rot, mp._sub(LM['ball'], LM['heel'])))


class ApproachTests(unittest.TestCase):
    """#102 / #103: the approach into a plant keeps the bake's own foot turn (the source's, which the bake follows),
    taking on only the contact's floor turn as it eases in; the old approach slerped the bake's foot onto the
    contact frame's, putting the turn still to come into the window early (a foot turned beyond the source and back,
    the knee carried by it bending, straightening, bending; a pop where the foot turns fast into the plant)."""

    def turning(self, yaw_deg=24.0, n=40, c=30):
        """landing(), the right foot also turning about the vertical as it comes in (yaw_deg (1 - t)^2, t = f / c),
        as a source's foot does: the bake follows it."""
        frames = landing(n=n, c=c)
        for f in frames:
            t = min(1.0, f / float(c))
            pos, rot = frames[f]['foot_r']
            frames[f]['foot_r'] = (pos, mp.mat_mul(rot_z(yaw_deg * (1.0 - t) ** 2), rot))
        return frames

    def plan(self, frames, c=30):
        n = len(frames)
        mid = [(LM['heel'][i] + LM['ball'][i]) / 2.0 for i in range(3)]
        # the source's sole: the bake's own (this bake follows its source exactly), so any knee or foot motion the
        # plan adds over the bake's is the approach's own
        src = {f: mp._add(frames[f]['foot_r'][0], mat_vec(frames[f]['foot_r'][1], mid)) for f in range(n)}
        lab = {'contacts': [{'foot': 'r', 'landmark': 'both', 'source_frames': [c, n - 1],
                             'phases': [{'landmark': 'both', 'source_frames': [c, n - 1]}]}]}
        return mp.pivot_plan(lab, list(range(n)), frames, LANDMARKS, ROLES, PARENTS, ramp_frames=mp.RAMP_FRAMES,
                             approach={'r': {'both': src, 'scale': 1.0}}, approach_frames=mp.APPROACH_FRAMES)

    def test_the_foot_keeps_its_own_turn_into_the_plant(self):
        frames, c = self.turning(), 30
        plan = self.plan(frames, c)
        rep, solved = plan['legs']['r'], plan['solved']['r']
        self.assertEqual(rep['unreachable'], [])
        fix = rep['floor_contacts'][0]['floor_fix_max_deg']
        self.assertGreater(fix, 5.0)                     # the contact lays a toes-up foot flat
        turn = mp.mat_mul(solved[c]['foot_r'][1], mp.transpose(frames[c]['foot_r'][1]))
        approach = [f for f in sorted(solved) if f < c]
        self.assertEqual(len(approach), min(c, mp.APPROACH_FRAMES))
        room = mp.APPROACH_FRAMES                        # the window reaches back past the take's first frame
        for f in approach:
            w = mp.ease((room + 1.0 - (c - f)) / (room + 1.0))
            want = mp.mat_mul(mp._slerp_rot(mp._IDENTITY, turn, w), frames[f]['foot_r'][1])
            self.assertLess(mp._angle_deg(solved[f]['foot_r'][1], want), 1e-4, f)      # (acos near 1)
            # the sole's heading is the bake's (the source's) within 2 deg: the floor turn tips the foot, it does not
            # steer it
            d = (sole_heading(solved[f]['foot_r'][1]) - sole_heading(frames[f]['foot_r'][1]) + 180.0) % 360.0 - 180.0
            self.assertLess(abs(d), 2.0, f)

    def test_a_bake_that_lands_as_planted_is_left_alone(self):
        # the foot swings in toes-down and turning, and arrives flat on the floor where the plant holds it: the plan
        # has nothing to correct, so the approach must not move the leg (the old slerp onto the contact frame's foot
        # turned it early, and the ankle, carried about the sole's path, bent and straightened the knee)
        frames, c = landing(drop_z=0.0, pitch_deg=0.0), 30
        for f in frames:
            t = min(1.0, f / float(c))
            pitch = math.radians(25.0 * (1.0 - t))                       # toes down, levelling out
            down = ((math.cos(pitch), 0.0, math.sin(pitch)), (0.0, 1.0, 0.0), (-math.sin(pitch), 0.0, math.cos(pitch)))
            hip = frames[f]['thigh_r'][0]
            ankle = mp._add(frames[f]['foot_r'][0], [0.0, 0.0, 12.0 * (1.0 - t)])     # the toes clear the floor
            knee, tr, cr, end = leg(hip, ankle)
            frames[f]['thigh_r'], frames[f]['calf_r'] = (hip, tr), (knee, cr)
            frames[f]['foot_r'] = (end, mp.mat_mul(rot_z(30.0 * (1.0 - t) ** 2), down))
        for f in range(c + 1):                                           # the bake's sole never under the floor
            a, r = frames[f]['foot_r']
            for name in ('heel', 'ball'):
                self.assertGreaterEqual(mp._add(a, mat_vec(r, LM[name]))[2], 0.0, (f, name))
        plan = self.plan(frames, c)
        rep, solved = plan['legs']['r'], plan['solved']['r']
        self.assertEqual(rep['floor_fix_by_frame'], {})
        approach = [f for f in sorted(solved) if f < c]
        self.assertEqual(len(approach), c)
        bake = [flex(frames[f], 'r') for f in range(c + 1)]
        got = [mreach.flexion_deg(solved[f]['thigh_r'][0], solved[f]['calf_r'][0], solved[f]['foot_r'][0])
               for f in range(c + 1)]
        for f in approach:
            self.assertIs(solved[f]['foot_r'][1], frames[f]['foot_r'][1])
            self.assertLess(math.dist(solved[f]['foot_r'][0], frames[f]['foot_r'][0]), 1e-6, f)
            self.assertAlmostEqual(got[f], bake[f], delta=1e-4)
        self.assertEqual(turns(got), turns(bake))

    def test_a_fast_turning_foot_does_not_pop_into_the_plant(self):
        # the Charleston's swivel: the foot turns 60 deg about the vertical over the last 0.35 s before it plants
        frames, c = self.turning(yaw_deg=60.0), 30
        plan = self.plan(frames, c)
        rep, solved = plan['legs']['r'], plan['solved']['r']
        fix = rep['floor_contacts'][0]['floor_fix_max_deg']
        room = mp.APPROACH_FRAMES
        step = lambda a, b: mp._angle_deg(a, b)
        for f in range(1, c + 1):
            bake = step(frames[f]['foot_r'][1], frames[f - 1]['foot_r'][1])
            # no faster than the bake's own turn plus the floor turn's share of the ramp (the ease's steepest slope
            # is 1.5 over its whole run)
            self.assertLessEqual(step(solved[f]['foot_r'][1], solved[f - 1]['foot_r'][1]),
                                 bake + 1.5 * fix / (room + 1.0) + 1e-6, f)


class ArrivalTests(unittest.TestCase):
    """#102, Phase 07_01 right at 271: the approach followed the source's sole path whole over its last frames, and
    the source's ankle twitches there (a 1.1 cm rise, a forward stall and re-acceleration): the heel reached the
    floor, lifted 2.1 cm, landed again, its forward speed falling to 20 cm/s and rising to 68. The planting landmark
    now arrives: once it has reached the floor (within the source's own band of where it plants) it does not rise
    again, and its forward distance to where it plants shrinks every frame, by no more than the frame before."""

    N, C = 60, 50

    def frames(self):
        return landing(n=self.N, c=self.C, drop_z=0.0, pitch_deg=0.0)

    def source(self, frames, twitch):
        """The bake's own sole midpoint (this bake follows its source), with the source's twitch over 5..15 frames
        before contact when asked: a step back of 2 cm and up of 1.5 cm, and back."""
        mid = [(LM['heel'][i] + LM['ball'][i]) / 2.0 for i in range(3)]
        out = {}
        for f in range(self.N):
            p = mp._add(frames[f]['foot_r'][0], mat_vec(frames[f]['foot_r'][1], mid))
            t = self.C - f
            if twitch and 4 < t < 16:
                s = math.sin(math.pi * (t - 4) / 12.0)
                p = mp._add(p, [-2.0 * s, 0.0, 1.5 * s])
            out[f] = p
        return out

    def plan(self, frames, src, landmark='both'):
        lab = {'contacts': [{'foot': 'r', 'landmark': landmark, 'source_frames': [self.C, self.N - 1],
                             'phases': [{'landmark': landmark, 'source_frames': [self.C, self.N - 1]}]}]}
        return mp.pivot_plan(lab, list(range(self.N)), frames, LANDMARKS, ROLES, PARENTS, ramp_frames=mp.RAMP_FRAMES,
                             approach={'r': {landmark: src, 'scale': 1.0}}, approach_frames=mp.APPROACH_FRAMES)

    def points(self, plan, name):
        solved = plan['solved']['r']
        return {f: mp._add(b['foot_r'][0], mat_vec(b['foot_r'][1], LM[name])) for f, b in solved.items()}

    def assert_slows(self, steps, what, seq):
        """steps never negative (no turning back) and never growing (no speeding up again)."""
        for k, s in enumerate(steps):
            self.assertGreaterEqual(s, -1e-4, (what, 'turns back', k, seq))
            if k:
                self.assertLessEqual(s, steps[k - 1] + 1e-4, (what, 'speeds up again', k, seq))

    def assert_arrives(self, pts, c, early=True):
        # from the frame the landmark has reached the floor (within the source's own band of where it plants)
        f0 = min(f for f in range(c - mp.APPROACH_FRAMES, c + 1) if pts[f][2] - pts[c][2] <= mp.ARRIVAL_TOL_CM)
        if early:
            self.assertLess(f0, c - 5)
        z = [pts[f][2] for f in range(f0, c + 1)]
        x = [pts[f][0] for f in range(f0, c + 1)]
        for k in range(1, len(z)):
            self.assertLessEqual(z[k], z[k - 1] + 1e-9, ('rises', f0 + k, z))
        # and it comes down and in slowing from the step it came in with (the frame before f0): no seam where the
        # arrival takes over, no hover then drop
        z = [pts[f][2] for f in range(f0 - 1, c + 1)]
        x = [pts[f][0] for f in range(f0 - 1, c + 1)]
        self.assert_slows([z[k - 1] - z[k] for k in range(1, len(z))], 'down', z)
        self.assert_slows([x[k] - x[k - 1] for k in range(1, len(x))], 'forward', x)
        landed = [k for k in range(len(z)) if z[k] - z[-1] <= 1e-6]
        for k in range(landed[0], len(z)):
            self.assertLessEqual(z[k] - z[-1], 1e-6, ('leaves the floor', f0 + k, z))

    def test_the_floor_band_is_the_sources_own(self):
        import mocap_phases
        self.assertEqual(mp.ARRIVAL_TOL_CM, mocap_phases.HEIGHT_TOL_CM)

    def test_the_heel_does_not_copy_the_sources_twitch_into_the_plant(self):
        frames, c = self.frames(), self.C
        plan = self.plan(frames, self.source(frames, True))
        rep = plan['legs']['r']
        self.assertEqual(rep['unreachable'], [])
        self.assert_arrives(self.points(plan, 'heel'), c)
        # the plant holds where and when it did: the held frames are those of the source without the twitch
        clean = self.plan(frames, self.source(frames, False))
        self.assertEqual(rep['held_frames'], clean['legs']['r']['held_frames'])
        for f in rep['held_frames']:
            for b in ('thigh_r', 'calf_r', 'foot_r'):
                self.assertLess(math.dist(plan['solved']['r'][f][b][0], clean['solved']['r'][f][b][0]), 1e-9)
        # and the foot keeps the bake's own turn (the arrival moves the foot, it does not turn it)
        for f in range(c - mp.APPROACH_FRAMES, c):
            self.assertLess(mp._angle_deg(plan['solved']['r'][f]['foot_r'][1],
                                          clean['solved']['r'][f]['foot_r'][1]), 1e-9)

    def test_a_ball_plant_arrives_on_its_ball(self):
        # the rule is the planted landmark's: a 'ball' contact brings its ball in monotonically
        frames, c = self.frames(), self.C
        src = self.source(frames, True)
        ball = {f: mp._add(p, [5.0, 0.0, 0.0]) for f, p in src.items()}      # the sole's front half
        plan = self.plan(frames, ball, landmark='ball')
        self.assertEqual([a['landmark'] for a in plan['legs']['r']['arrivals']], ['ball'])
        self.assert_arrives(self.points(plan, 'ball'), c, early=False)

    def test_the_arrival_is_the_nearest_slowing_one(self):
        # an arrival that only slows is kept exactly; a bounce is pooled with its neighbours, total kept
        self.assertEqual(mp.arrival([3.0, 2.0, 2.0, 1.0], 8.0), [3.0, 2.0, 2.0, 1.0])
        got = mp.arrival([3.0, 1.0, -1.0, 2.0, 0.5], 5.5)
        self.assertAlmostEqual(sum(got), 5.5, places=9)
        self.assert_slows(got, 'steps', got)
        self.assertGreater(got[0], 2.0)                      # the fast frames stay fast; the bounce is what goes
        self.assertIsNone(mp.arrival([1.0, -2.0], -1.0))     # nothing to arrive (it ends farther than it starts)
        # capped by the step it came in with: a hover-then-drop becomes a slowing descent from that step, no seam
        got = mp.arrival([0.0, 0.0, 0.0, 0.6, 0.3, 0.0], 0.9, cap=0.25)
        self.assertAlmostEqual(sum(got), 0.9, places=9)
        self.assert_slows(got, 'steps', got)
        self.assertLessEqual(got[0], 0.25 + 1e-9)
        self.assertGreater(got[0], 0.0)                      # it keeps coming down: no hover

    def test_a_clean_arrival_is_left_alone(self):
        # a landmark that already comes down and in, slowing, is not moved
        pts = [[-20.0 + 20.0 * (1.0 - (1.0 - k / 20.0) ** 2), 3.0, 4.0 * (1.0 - k / 20.0) ** 2] for k in range(21)]
        self.assertEqual(mp._arrive(pts), [[0.0, 0.0, 0.0]] * 21)
        # the clean source's plan moves only by the approach's own overshoot (the heel passes its plant by 0.06 cm
        # two frames before it and comes back), which the arrival takes out
        frames = self.frames()
        plan = self.plan(frames, self.source(frames, False))
        self.assertLess(plan['legs']['r']['arrivals'][0]['moved_cm'], 0.1)
        self.assert_arrives(self.points(plan, 'heel'), self.C)


class TwistTests(unittest.TestCase):
    """#102, Grux 07_01 right: "a fast inward twist in the most forward position before planting". The pivot added no
    foot yaw (the bake's foot turned only by the floor turn, about a horizontal axis); the re-solved leg turned in:
    the knee was solved in the plane of the hip, the bake's knee and the wanted ankle, so an ankle moved sideways off
    the bake's swung the knee's side about the leg, 10-13 deg in against the bake's and the source's, over 0.1 s. The
    re-solved leg now keeps the bake's twist: its bend side is the bake's, carried by the smallest turn of the leg's
    hip -> ankle line."""

    def twist_deg(self, hip0, knee0, ankle0, hip, knee, ankle):
        """The angle between the solved knee's side and the bake's side carried onto the solved leg's line."""
        u0, u = mp._unit(mp._sub(ankle0, hip0)), mp._unit(mp._sub(ankle, hip))
        p0 = mp._sub(mp._sub(knee0, hip0), mp._scale(u0, mp._dot(mp._sub(knee0, hip0), u0)))
        p = mp._sub(mp._sub(knee, hip), mp._scale(u, mp._dot(mp._sub(knee, hip), u)))
        carried = mp._unit(mat_vec(mp._min_rotation(u0, u), p0))
        p = mp._unit(p)
        return math.degrees(math.atan2(mp._norm(mp._cross(carried, p)), mp._dot(carried, p)))

    def sideways(self):
        """landing(), the source's sole coming in 6 cm to the body's left of the bake's (the plan moves the ankle
        sideways off the bake's leg, as Grux's approach did following a source heel under the ankle)."""
        frames, c = landing(n=60, c=50), 50
        mid = [(LM['heel'][i] + LM['ball'][i]) / 2.0 for i in range(3)]
        src = {f: mp._add(mp._add(frames[f]['foot_r'][0], mat_vec(frames[f]['foot_r'][1], mid)),
                          [0.0, 6.0 * mp.ease(min(1.0, f / float(c))), 0.0]) for f in range(60)}
        lab = {'contacts': [{'foot': 'r', 'landmark': 'both', 'source_frames': [c, 59],
                             'phases': [{'landmark': 'both', 'source_frames': [c, 59]}]}]}
        return frames, src, lab, c

    def test_the_approach_keeps_the_bakes_leg_twist(self):
        frames, src, lab, c = self.sideways()
        plan = mp.pivot_plan(lab, list(range(60)), frames, LANDMARKS, ROLES, PARENTS, ramp_frames=mp.RAMP_FRAMES,
                             approach={'r': {'both': src, 'scale': 1.0}}, approach_frames=mp.APPROACH_FRAMES)
        solved = plan['solved']['r']
        moved = 0.0
        for f, b in solved.items():
            moved = max(moved, math.dist(b['foot_r'][0], frames[f]['foot_r'][0]))
            self.assertLess(self.twist_deg(frames[f]['thigh_r'][0], frames[f]['calf_r'][0], frames[f]['foot_r'][0],
                                           b['thigh_r'][0], b['calf_r'][0], b['foot_r'][0]), 1e-6, f)
        self.assertGreater(moved, 3.0)                   # the plan did move the ankle well off the bake's

    def test_a_nearly_straight_knee_does_not_jump_across_the_bend_cut(self):
        # no hinge: a baked knee just under BEND_MIN_CM off its line and one just over it solve to neighbouring knees
        hip, ankle0, want = [0.0, 0.0, 80.0], [0.0, 0.0, 0.0], [0.0, 2.0, 2.0]
        knees = []
        for off in (mp.BEND_MIN_CM - 0.001, mp.BEND_MIN_CM + 0.001):
            knee0 = [off, 0.0, 40.0]
            l1, l2 = math.dist(hip, knee0), math.dist(knee0, ankle0)
            side = mp.bend_side(hip, knee0, hip, want, None, None, ankle0)
            knees.append(mp._solve(hip, knee0, ankle0, want, l1, l2, side)[0])
        self.assertLess(math.dist(*knees), 0.05)

    def test_a_lowered_hip_keeps_the_bakes_leg_twist_too(self):
        # the pelvis reach's frames take their side from bend_side (the hinge given): the same carried twist
        frames, src, lab, c = self.sideways()
        drop = {f: 2.0 for f in range(60)}
        hinge = mreach.hinges(frames, ROLES, PARENTS)
        plan = mp.pivot_plan(lab, list(range(60)), frames, LANDMARKS, ROLES, PARENTS, ramp_frames=mp.RAMP_FRAMES,
                             approach={'r': {'both': src, 'scale': 1.0}}, approach_frames=mp.APPROACH_FRAMES,
                             hip_drop=drop, hinge=hinge)
        for f, b in plan['solved']['r'].items():
            self.assertLess(self.twist_deg(frames[f]['thigh_r'][0], frames[f]['calf_r'][0], frames[f]['foot_r'][0],
                                           b['thigh_r'][0], b['calf_r'][0], b['foot_r'][0]), 1e-6, f)


def release(n=40, c=20, sink=0.6, slide=0.05):
    """A right foot planted flat at frames 0..c while the hips walk forward past it, the bake's sole sunk `sink` cm
    under the floor and sliding forward `slide` cm a frame (both the bake's error the plant corrects); then it lifts
    and swings forward. The leg comes near straight by the plant's end: a correction eased as a position moves the
    ankle across the hip's line."""
    frames = {}
    for f in range(n):
        hip = [-10.0 + 1.2 * f, -10.0, 90.0]
        g = max(0, f - c)
        ankle = [slide * f + 0.02 * g * g, -10.0, 8.0 - sink + 0.05 * g * g]
        knee, tr, cr, end = leg(hip, ankle)
        row = {'root': ([0.0, 0.0, 0.0], IDENT), 'pelvis': ([hip[0], 0.0, 95.0], IDENT),
               'thigh_r': (hip, tr), 'calf_r': (knee, cr), 'foot_r': (end, IDENT)}
        lhip = [hip[0], 10.0, 90.0]
        knee_l, tr_l, cr_l, end_l = leg(lhip, [hip[0], 10.0, 20.0])
        row.update(thigh_l=(lhip, tr_l), calf_l=(knee_l, cr_l), foot_l=(end_l, IDENT))
        frames[f] = row
    return frames


def gap(n=40, float_cm=0.4, hip_z=92.94):
    """The hip standing still, the bake's right foot floating float_cm above the floor (its knee about 12 deg); a
    plant pulls it down to the floor (the knee about 4 deg)."""
    frames = {}
    for f in range(n):
        hip = [0.0, -10.0, hip_z]
        knee, tr, cr, end = leg(hip, [0.0, -10.0, 8.0 + float_cm])
        row = {'root': ([0.0, 0.0, 0.0], IDENT), 'pelvis': ([0.0, 0.0, hip_z + 5.0], IDENT),
               'thigh_r': (hip, tr), 'calf_r': (knee, cr), 'foot_r': (end, IDENT)}
        lhip = [0.0, 10.0, hip_z]
        knee_l, tr_l, cr_l, end_l = leg(lhip, [0.0, 10.0, 20.0])
        row.update(thigh_l=(lhip, tr_l), calf_l=(knee_l, cr_l), foot_l=(end_l, IDENT))
        frames[f] = row
    return frames


class ReleaseTests(unittest.TestCase):
    """#103: the release eases the plant's knee onto the bake's; it adds the plant's own difference from the bake,
    shrinking, and no straightening and bending back of its own. w21: the knee moves only the way the bake's and the
    source's do, and the exit runs on until it has joined the bake's."""

    def plan(self, frames, c=20, source_flex=None):
        lab = {'contacts': [{'foot': 'r', 'landmark': 'both', 'source_frames': [0, c],
                             'phases': [{'landmark': 'both', 'source_frames': [0, c]}]}]}
        return mp.pivot_plan(lab, list(range(len(frames))), frames, LANDMARKS, ROLES, PARENTS,
                             ramp_frames=mp.RAMP_FRAMES, source_flex=source_flex)

    def knees(self, frames, plan):
        solved = plan['solved']['r']
        knee = lambda f: (mreach.flexion_deg(solved[f]['thigh_r'][0], solved[f]['calf_r'][0], solved[f]['foot_r'][0])
                          if f in solved else flex(frames[f], 'r'))
        return knee, (lambda f: flex(frames[f], 'r'))

    def assert_holds_its_anchor(self, plan):
        rep, solved = plan['legs']['r'], plan['solved']['r']
        mid = [(LM['heel'][i] + LM['ball'][i]) / 2.0 for i in range(3)]
        for f in rep['held_frames']:
            a, r = solved[f]['foot_r']
            self.assertLess(math.dist(mp._add(a, mat_vec(r, mid)), rep['anchors'][0]['anchor']), 1e-6)

    def test_the_release_eases_the_knee_onto_the_bakes(self):
        frames, c = release(), 20
        plan = self.plan(frames, c)
        self.assertEqual(plan['legs']['r']['unreachable'], [])
        knee, bake = self.knees(frames, plan)
        diff0 = knee(c) - bake(c)
        self.assertGreater(abs(diff0), 1.0)                  # the plant holds the knee off the bake's
        exits = [f for f in sorted(plan['solved']['r']) if f > c]
        self.assertEqual(exits, list(range(c + 1, exits[-1] + 1)))
        self.assertGreaterEqual(len(exits), mp.RAMP_FRAMES)
        prev = abs(diff0)
        for f in exits:
            d = knee(f) - bake(f)
            self.assertLessEqual(abs(d), prev + 1e-9, f)       # never further off the bake: no bend-back
            prev = abs(d)
            # the knee steps only the way the bake's does (or holds): no reversal of its own (an eased offset
            # shrinking faster than the bake bends straightened the knee while the bake's bent)
            self.assertGreaterEqual((knee(f) - knee(f - 1)) * (bake(f) - bake(f - 1)), -1e-9, f)
        ex = plan['legs']['r']['exits']
        self.assertEqual(len(ex), 1)
        self.assertEqual(ex[0]['frames'], [c + 1, exits[-1]])
        # the exit ends on the bake's knee, joined early or closed on the last frame it owns; the rest is the bake's
        self.assertLess(abs(knee(exits[-1]) - bake(exits[-1])), 0.02)
        self.assertNotIn(exits[-1] + 1, plan['solved']['r'])
        self.assert_holds_its_anchor(plan)

    def test_the_exit_ends_on_the_bakes_knee_in_a_short_gap(self):
        # the plant pulls a floating foot down (its knee 4.3 deg, the bake's 12), the bake stands still through a
        # 9-frame gap to the next contact: no bake step lets the direction rule move the knee, and the gap's middle
        # frame is the bake's. The exit must still end on the bake's knee by its last frame, eased, not in a step.
        frames, (c, a2) = gap(), (15, 25)
        lab = {'contacts': [{'foot': 'r', 'landmark': 'both', 'source_frames': [0, c],
                             'phases': [{'landmark': 'both', 'source_frames': [0, c]}]},
                            {'foot': 'r', 'landmark': 'both', 'source_frames': [a2, len(frames) - 1],
                             'phases': [{'landmark': 'both', 'source_frames': [a2, len(frames) - 1]}]}]}
        plan = mp.pivot_plan(lab, list(range(len(frames))), frames, LANDMARKS, ROLES, PARENTS,
                             ramp_frames=mp.RAMP_FRAMES)
        knee, bake = self.knees(frames, plan)
        diff0 = bake(c) - knee(c)
        self.assertGreater(diff0, 6.0)
        ex = plan['legs']['r']['exits']
        last = c + (a2 - c - 1) // 2
        self.assertEqual(ex[0]['frames'], [c + 1, last])
        self.assertLess(abs(knee(last) - bake(last)), 1e-6)
        steps = [abs(knee(f) - knee(f - 1)) for f in range(1, len(frames))]
        self.assertLess(max(steps), 0.4 * diff0)            # the old exit: one step of the whole 7.6 deg
        self.assert_holds_its_anchor(plan)

    def test_a_source_track_with_a_gap_takes_no_rule_there(self):
        # a source knee sample missing inside the release: the pivot reads the frames around it as no source step
        # (the bake's direction alone), as the release rate does (no window touching it)
        frames, c = release(), 20
        n = len(frames)
        src = [flex(frames[f], 'r') for f in range(n)]
        src[c + 3] = None
        plan = self.plan(frames, c, source_flex={'r': src, 'l': [60.0] * n})
        knee, bake = self.knees(frames, plan)
        exits = [f for f in sorted(plan['solved']['r']) if f > c]
        for f in exits:
            self.assertGreaterEqual((knee(f) - knee(f - 1)) * (bake(f) - bake(f - 1)), -1e-9, f)
        self.assertLess(abs(knee(exits[-1]) - bake(exits[-1])), 0.02)

    def test_a_monotone_bake_gets_a_monotone_knee(self):
        # the bake's knee bends steadily through the release while the plant's offset eases away: the knee may only
        # bend (or hold), never straighten on the way
        frames, c = release(sink=1.2, slide=0.0), 20
        plan = self.plan(frames, c)
        knee, bake = self.knees(frames, plan)
        exits = [f for f in sorted(plan['solved']['r']) if f > c]
        rising = [f for f in exits if bake(f) - bake(f - 1) > 1e-6]
        self.assertTrue(rising)
        for f in rising:
            self.assertGreaterEqual(knee(f) - knee(f - 1), -1e-9, f)
        self.assert_holds_its_anchor(plan)

    def test_the_knee_holds_while_the_source_holds_its(self):
        # the source's knee stands still through the release (float noise only): the plant's knee holds where the
        # contact left it, whatever the bake does, and bends no further than the source does
        frames, c = release(), 20
        n = len(frames)
        still = [12.0 + (1e-8 if f % 2 else 0.0) for f in range(n)]
        plan = self.plan(frames, c, source_flex={'r': still, 'l': [60.0] * n})
        knee, bake = self.knees(frames, plan)
        exits = [f for f in sorted(plan['solved']['r']) if f > c]
        self.assertTrue(exits)
        self.assertEqual(exits[-1], n - 1)          # run to the take's end: no bake frame after it to close onto
        for f in exits:
            self.assertAlmostEqual(knee(f), knee(c), delta=1e-6, msg=f)
        self.assert_holds_its_anchor(plan)
        # with a frame after the exit (a next contact), the same exit closes onto the bake's knee by its last frame
        lab = {'contacts': [{'foot': 'r', 'landmark': 'both', 'source_frames': [0, c],
                             'phases': [{'landmark': 'both', 'source_frames': [0, c]}]},
                            {'foot': 'r', 'landmark': 'both', 'source_frames': [n - 3, n - 1],
                             'phases': [{'landmark': 'both', 'source_frames': [n - 3, n - 1]}]}]}
        closed = mp.pivot_plan(lab, list(range(n)), frames, LANDMARKS, ROLES, PARENTS, ramp_frames=mp.RAMP_FRAMES,
                               source_flex={'r': still, 'l': [60.0] * n})
        last = closed['legs']['r']['exits'][0]['frames'][1]
        self.assertEqual(last, c + (n - 3 - c - 1) // 2)
        k2, _ = self.knees(frames, closed)
        self.assertLess(abs(k2(last) - bake(last)), 1e-6)
        # with the source's knee moving as the bake's does, the release is as without a source
        moving = [flex(frames[f], 'r') for f in range(n)]
        knee2, bake2 = self.knees(frames, self.plan(frames, c, source_flex={'r': moving, 'l': [60.0] * n}))
        knee0, _ = self.knees(frames, self.plan(frames, c))
        for f in exits:
            self.assertAlmostEqual(knee2(f), knee0(f), delta=1e-6, msg=f)

    def test_the_release_rate_is_slowed_to_the_sources(self):
        # a planted foot the hip walks past: the planned knee straightens fast at the contact's end, the bake's (its
        # ankle travelling with the hip) does not, and the source's straightens 2 deg a window at most
        n, a, e, dt = 60, 5, 40, 1.0 / 120.0
        frames, ankles = {}, {'r': {}}
        for f in range(n):
            hip = [-24.0 + 0.8 * f, -10.0, 92.5]
            frames[f] = {'thigh_r': (hip, IDENT), 'foot_r': ([hip[0] + 8.0, -10.0, 15.0], IDENT)}
            ankles['r'][f] = [0.0, -10.0, 8.0] if f <= e else [hip[0] + 8.0, -10.0, 15.0]
        lengths = {'r': {f: (L1, L2) for f in range(n)}}
        bones = {'r': {'thigh': 'thigh_r', 'foot': 'foot_r'}}
        pivot = {'legs': {'r': {'floor_contacts': [{'frames': [a, e]}]}}}
        src = {'r': [20.0 - 0.5 * max(0, f - a) for f in range(n)]}
        keys = list(range(n))
        self.assertIsNone(mreach.release_rate_need(frames, pivot, bones, lengths, ankles, None, keys, dt))
        need = mreach.release_rate_need(frames, pivot, bones, lengths, ankles, src, keys, dt)
        self.assertIsNotNone(need)
        win = int(round(mreach.RATE_WINDOW_S / dt))
        knee = lambda f, drop: mreach._bend_deg(mp._add(frames[f]['thigh_r'][0], [0.0, 0.0, -drop.get(f, 0.0)]),
                                                ankles['r'][f], L1, L2)
        first = need({})
        self.assertTrue(first)
        for g in first:
            self.assertGreaterEqual(g, e - int(round(mreach.RATE_RELEASE_S / dt)))
            self.assertLessEqual(first[g], mreach.RATE_CAP_CM)
            self.assertGreater(knee(g - win, {}) - knee(g, {}), 2.0 + mreach.RATE_TOL_DEG)
        # the drop it asks meets the rate where the cap allows it (the frame before held undropped)
        for g, z in first.items():
            if z < mreach.RATE_CAP_CM:
                self.assertLessEqual(knee(g - win, {}) - knee(g, {g: z}), 2.0 + mreach.RATE_TOL_DEG)
        # a knee bent past min_flex through the release asks nothing (a drop hardly answers it)
        self.assertIsNone(mreach.release_rate_need(frames, pivot, bones, lengths, ankles, src, keys, dt, min_flex=0.0))
        # a source sample missing inside the release: no error, and no rule on a window touching it
        gappy = {'r': list(src['r'])}
        hole = e - 2
        gappy['r'][hole] = None
        need2 = mreach.release_rate_need(frames, pivot, bones, lengths, ankles, gappy, keys, dt)
        got = need2({})
        self.assertTrue(got)
        for g in got:
            self.assertNotIn(hole, (g, g - win))
        # the source's peak is taken inside the contact: a fast swing after toe-off excuses nothing
        swing = {'r': [v if f <= e else v - 10.0 * (f - e) for f, v in enumerate(src['r'])]}
        need3 = mreach.release_rate_need(frames, pivot, bones, lengths, ankles, swing, keys, dt)
        self.assertEqual(need3({}), first)

    def test_the_drop_stays_smooth_under_a_tight_limit(self):
        # an eased 1 cm need over a frame whose limit is 0.1 cm (the other leg's): the old clip after easing made the
        # drop 1, 0.1, 1 cm on consecutive frames
        keys, ease = list(range(40)), 12
        need = {19: 1.0, 20: 1.0, 21: 1.0}
        limit = {f: 1.0 for f in keys}
        limit[20] = 0.1
        drop = mreach.smooth_drop(need, limit, keys, ease)
        for f in keys:
            self.assertLessEqual(drop.get(f, 0.0), limit[f] + 1e-12, f)
        steps = [abs(drop.get(f, 0.0) - drop.get(f - 1, 0.0)) for f in keys[1:]]
        self.assertLess(max(steps), 0.1)
        # with no tight limit it is the envelope, as before
        loose = mreach.smooth_drop(need, {f: 5.0 for f in keys}, keys, ease)
        env = mreach.envelope(need, keys, ease)
        for f in keys:
            self.assertAlmostEqual(loose.get(f, 0.0), env[f] if env[f] > 1e-9 else 0.0, places=12)

    def test_a_leg_out_of_reach_still_bounds_the_drop(self):
        # a near-horizontal leg: no drop gives it a 10 deg bend (leg_window None), but a drop past its straight reach
        # would pull the hip away from its ankle
        hip, ankle = [0.0, 0.0, 90.0], [84.9, 0.0, 90.0]
        self.assertIsNone(mreach.leg_window(hip, ankle, L1, L2, 10.0))
        lo, hi = mreach.drop_bounds(hip, ankle, L1, L2, 10.0)
        self.assertIsNone(lo)
        self.assertLessEqual(math.dist([hip[0], hip[1], hip[2] - hi], ankle), L1 + L2)
        self.assertGreater(math.dist([hip[0], hip[1], hip[2] - hi - 0.5], ankle), L1 + L2)
        # an ankle out sideways past even the straight reach: the hip may come down to its height, no further
        self.assertEqual(mreach.drop_bounds(hip, [90.0, 0.0, 80.0], L1, L2, 10.0), (None, 10.0))

    def test_the_release_sole_stays_on_or_above_the_floor(self):
        frames, c = release(sink=1.5), 20
        solved = self.plan(frames, c)['solved']['r']
        for f in solved:
            a, r = solved[f]['foot_r']
            for name in ('heel', 'ball'):
                self.assertGreaterEqual(mp._add(a, mat_vec(r, LM[name]))[2], -1e-6, (f, name))


class FakeOps:
    def __init__(self, frames):
        self.samples, self.calls = sampled(frames)['samples'], []

    def run_file(self, path, timeout=None, **cfg):
        import unreal_mcp
        unreal_mcp.editor_script(path, cfg)
        self.calls.append(cfg)
        if cfg['MOCAP_RETARGET_ACTION'] == 'sample':
            return {'samples': {f: {b: fr[b] for b in cfg['BONES']} for f, fr in self.samples.items()}}
        if cfg['MOCAP_RETARGET_ACTION'] == 'set_rotations':
            return {'readback_worst_deg': 1e-5, 'translate_readback_worst_cm': 1e-4 if cfg.get('TRANSLATE') else None}
        raise AssertionError(cfg['MOCAP_RETARGET_ACTION'])


class WriteAndReplayTests(unittest.TestCase):
    def test_pivot_write_moves_the_pelvis_records_and_replays(self):
        import leg_replay
        import mocap_retarget_run as run
        frames = walk()
        n = len(frames)
        ops = FakeOps(frames)
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, 'legs', 'cmu07_r2_X_legs.json')
            rec, plan, before = run.pivot_write(ops, labels(n), {'frames': {'source_frame': list(range(n))}},
                                                '/Game/X', ROLES, PARENTS, LANDMARKS, n, dt=1.0 / 120.0, record=path)
            write = [c for c in ops.calls if c['MOCAP_RETARGET_ACTION'] == 'set_rotations'][0]
            move = write['TRANSLATE']['pelvis']
            self.assertEqual(move['parent'], 'root')
            self.assertEqual(sorted(int(f) for f in move['frames']), sorted(rec['pelvis_reach']['drop_cm']))
            self.assertTrue(rec['pelvis_reach']['applied'])
            self.assertEqual(rec['knee']['final']['r']['straight_frames'], 0)
            self.assertGreater(rec['knee']['bake']['r']['straight_frames'], 0)
            self.assertEqual(rec['pelvis_reach']['readback_worst_cm'], 1e-4)
            json.dumps(rec)                                  # the row is written as json
            out = run.pivot_check(rec, plan, LANDMARKS, before, before)
            self.assertFalse(any('pelvis reach' in p for p in out['problems']))
            bad = dict(rec, pelvis_reach=dict(rec['pelvis_reach'], readback_worst_cm=0.5))
            self.assertTrue(any('pelvis reach' in p for p in run.pivot_check(bad, plan, LANDMARKS, before,
                                                                               before)['problems']))
            # the recording replays on the host to the same plan
            again = run.leg_plan(leg_replay.load(path)['inputs'])
            self.assertEqual(again['reach']['drop'] and {int(f): round(z, 4) for f, z in again['reach']['drop'].items()},
                             rec['pelvis_reach']['drop_cm'])
            self.assertEqual(leg_replay.main([path, '--frames', '0-3', '--json', os.path.join(tmp, 'o.json')]), 0)
            self.assertEqual(leg_replay.main([path, '--no-reach']), 0)

    def test_the_record_is_refused_on_a_schema_mismatch(self):
        import leg_replay
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, 'x_legs.json')
            with open(path, 'w', encoding='utf-8') as fh:
                json.dump({'schema': 99, 'inputs': {}}, fh)
            with self.assertRaises(SystemExit):
                leg_replay.load(path)


if __name__ == '__main__':
    unittest.main()
