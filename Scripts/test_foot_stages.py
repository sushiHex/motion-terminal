"""The feet's stage channels: recorded by the retarget run (mocap_retarget_run.foot_stages, bake_feet), set on every
rendered frame by the review (mocap_review.feet_at), read as headings by Scripts/foot_stages.py."""
import json
import math
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import acclaim  # noqa: E402
import foot_stages as fs  # noqa: E402
import mocap_retarget_run as run  # noqa: E402
import mocap_review as review  # noqa: E402

ROLES = {'foot_l': 'foot_l', 'foot_r': 'foot_r'}
SRC_ROLES = {'foot_l': 'lfoot', 'foot_r': 'rfoot'}


def yaw(deg):
    """3x3 rotation about component Z."""
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))


def q_wxyz(m):
    return list(acclaim.quat_from_matrix(m))


def xyzw_yaw(deg):
    h = math.radians(deg) / 2.0
    return [0.0, 0.0, math.sin(h), math.cos(h)]


class RecordTests(unittest.TestCase):
    def test_the_run_records_source_and_bake_per_frame_per_foot(self):
        n = 3
        ident = yaw(0)
        # the source foot turns 0 / 10 / 20 deg since its retarget pose; the target's retarget pose is turned 30 deg
        source = {str(k): {'lfoot': ([0, 0, 0], yaw(10 * k)), 'rfoot': ([0, 0, 0], yaw(10 * k))} for k in range(n)}
        source_pose = {'lfoot': ([0, 0, 0], ident), 'rfoot': ([0, 0, 0], ident)}
        target_pose = {'foot_l': ([0, 0, 0], yaw(30)), 'foot_r': ([0, 0, 0], yaw(30))}
        sampled = {'samples': {str(k): {'foot_l': {'t': [0, 0, 0], 'q': q_wxyz(yaw(5 * k))},
                                        'foot_r': {'t': [0, 0, 0], 'q': q_wxyz(yaw(-5 * k))}} for k in range(n)}}
        bake = run.bake_feet(sampled, ROLES)
        self.assertEqual(sorted(bake), ['l', 'r'])
        self.assertEqual(len(bake['r']), n)
        got = run.foot_stages(source, source_pose, target_pose, SRC_ROLES, ROLES, bake, n, 120.0)
        self.assertEqual((got['fps'], got['frames'], got['quat']), (120.0, n, 'xyzw'))
        for s in 'lr':
            self.assertEqual(sorted(got[s]), ['ankle', 'ankle_local', 'bake', 'goal', 'source'])
            self.assertEqual(len(got[s]['source']), n)
            for k in range(n):
                self.assertEqual(len(got[s]['source'][k]), 4)
                want = xyzw_yaw(30 + 10 * k)                      # R_s R_s0^-1 R_t0
                self.assertTrue(all(abs(a - b) < 1e-5 for a, b in zip(got[s]['source'][k], want)), got[s]['source'][k])
                # the retargeter's own goal (mocap_retarget.ik_goal_rotation) is that product
                self.assertTrue(all(abs(a - b) < 1e-5 for a, b in zip(got[s]['goal'][k], want)), got[s]['goal'][k])
        self.assertTrue(all(abs(a - b) < 1e-5 for a, b in zip(got['r']['bake'][2], xyzw_yaw(-10))))
        self.assertIsNone(got['r']['ankle'])                       # no solved ankle passed: said absent
        # no pivot sampled the bake: the source and goal stages alone, the bake stage said absent
        self.assertIsNone(run.foot_stages(source, source_pose, target_pose, SRC_ROLES, ROLES, None, n, 120.0)['r']['bake'])

    def test_the_run_records_the_solved_ankle_in_its_calfs_frame(self):
        roles = dict(ROLES, calf_l='calf_l', calf_r='calf_r')
        sampled = {'samples': {str(k): {'foot_r': {'t': [0, 0, 8 + k], 'q': q_wxyz(yaw(20))},
                                        'calf_r': {'t': [0, 0, 50], 'q': q_wxyz(yaw(5))},
                                        'foot_l': {'t': [0, 0, 8], 'q': q_wxyz(yaw(0))}} for k in range(2)}}
        ank = run.solved_ankles(sampled, roles)
        self.assertEqual(sorted(ank), ['r'])                       # no left calf sampled: that side left out
        self.assertEqual(ank['r']['ankle'], [[0, 0, 8], [0, 0, 9]])
        self.assertTrue(all(abs(a - b) < 1e-5 for a, b in zip(ank['r']['ankle_local'][1], xyzw_yaw(15))))
        src = {str(k): {'rfoot': ([0, 0, 0], yaw(0)), 'lfoot': ([0, 0, 0], yaw(0))} for k in range(2)}
        pose = {'rfoot': ([0, 0, 0], yaw(0)), 'lfoot': ([0, 0, 0], yaw(0))}
        tpose = {'foot_r': ([0, 0, 0], yaw(0)), 'foot_l': ([0, 0, 0], yaw(0))}
        got = run.foot_stages(src, pose, tpose, SRC_ROLES, ROLES, None, 2, 120.0, ank)
        self.assertEqual(got['r']['ankle'], ank['r']['ankle'])
        self.assertIsNone(got['l']['ankle_local'])
        stages = dict(got, fps=30.0)
        at = review.feet_at(1, stages, 30)
        self.assertEqual(at['ankle_r'], [0, 0, 9])
        self.assertIn('goal_r', at)
        self.assertIn('ankle_local_r', at)
        self.assertNotIn('ankle_l', at)

    def test_the_review_sets_each_rendered_frame_from_its_bake_frame(self):
        stages = {'fps': 120.0, 'frames': 9, 'quat': 'xyzw',
                  'r': {'source': [[0, 0, 0, i] for i in range(9)], 'bake': [[1, 0, 0, i] for i in range(9)]},
                  'l': {'source': [[0, 0, 0, -i] for i in range(9)], 'bake': None}}
        got = review.feet_at(2, stages, 30)                       # rendered frame 2 is bake frame 8
        self.assertEqual(got, {'source_r': [0, 0, 0, 8], 'bake_r': [1, 0, 0, 8], 'source_l': [0, 0, 0, -8]})
        self.assertEqual(review.feet_at(3, stages, 30), {})       # past the take
        self.assertEqual(review.feet_at(-1, stages, 30), {})      # the pre-roll
        self.assertEqual(review.feet_at(0, None, 30), {})

    def test_the_review_reads_the_record_from_the_retarget_row(self):
        with tempfile.TemporaryDirectory() as root:
            d = os.path.join(root, 'cmu07', 'r2', 'retarget')
            os.makedirs(d)
            with open(os.path.join(d, 'cmu07_r2_ParagonGrux.json'), 'w') as fh:
                json.dump({'foot_stages': {'fps': 120.0}}, fh)
            self.assertEqual(review.retarget_foot_stages('cmu07', 2, 'ParagonGrux', root), {'fps': 120.0})
            self.assertIsNone(review.retarget_foot_stages('cmu07', 2, 'ParagonAurora', root))


class HeadingTests(unittest.TestCase):
    def rows(self, feet):
        out = []
        for k in range(3):
            tm = {'thigh_l': [10, 50 * k, 90, 0, 0, 0, 1], 'thigh_r': [-10, 50 * k, 90, 0, 0, 0, 1],
                  'foot_r': [-10, 50 * k, 8, 0, 0, 0, 1]}
            row = {'k': k, 'tm': tm, 'soles': {'heel_r': [-10, 50 * k - 5, 0], 'ball_r': [-10, 50 * k + 15, 0]}}
            if feet:
                row['feet'] = {'source_r': xyzw_yaw(0), 'goal_r': xyzw_yaw(-3),
                               'bake_r': xyzw_yaw(-8)}                           # -Z yaw: toward +X, her left
            out.append(row)
        return out

    def test_headings_per_stage_signed_toward_the_characters_left(self):
        got = dict(fs.report(self.rows(True), 'r', 0, 2))
        self.assertAlmostEqual(got[1]['final'], 0.0, places=6)
        self.assertAlmostEqual(got[1]['source'], 0.0, places=6)
        self.assertAlmostEqual(got[1]['goal'], 3.0, places=6)
        self.assertAlmostEqual(got[1]['bake'], 8.0, places=6)

    def test_a_render_without_the_channel_reads_missing_not_zero(self):
        got = dict(fs.report(self.rows(False), 'r', 0, 2))
        self.assertIsNone(got[1]['source'])
        self.assertIsNone(got[1]['goal'])
        self.assertIsNone(got[1]['bake'])
        self.assertAlmostEqual(got[1]['final'], 0.0, places=6)


if __name__ == '__main__':
    unittest.main()
