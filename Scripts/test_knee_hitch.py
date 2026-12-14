"""The knee hitch measure (Scripts/knee_hitch.py)."""
import json
import math
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import knee_hitch as kh  # noqa: E402


def quat_x(deg):
    """[x, y, z, w] of a turn about X."""
    h = math.radians(deg) / 2.0
    return [math.sin(h), 0.0, 0.0, math.cos(h)]


class MeasureTests(unittest.TestCase):
    def test_a_lock_and_its_release(self):
        # Grux's right knee on the r43d review, frames 10-15: 22.2 17.8 0 0 14.3 13.4
        flex = [22.2, 17.8, 0.0, 0.0, 14.3, 13.4]
        m = kh.measure(flex, keys=range(10, 16))
        self.assertEqual(m['straight_frames'], 2)
        self.assertEqual(m['longest_straight'], 2)
        self.assertAlmostEqual(m['max_step_deg'], 17.8)
        self.assertEqual(m['max_step_frame'], 12)
        self.assertAlmostEqual(m['hitch_deg'], 17.8)           # 17.8 -> 0 -> 0
        self.assertNotIn('locked_vs_source', m)

    def test_a_smooth_extension_has_no_hitch(self):
        flex = [40.0 - 30.0 * math.sin(math.pi * k / 40.0) for k in range(21)]
        m = kh.measure(flex)
        self.assertEqual(m['straight_frames'], 0)
        self.assertLess(m['hitch_deg'], 0.5)

    def test_against_the_source(self):
        flex = [12.0, 0.0, 0.0, 11.0]
        src = [25.0, 24.0, 4.0, 20.0]                           # the source bends but at frame 2
        m = kh.measure(flex, source=src)
        self.assertEqual(m['locked_frames'], [1])
        self.assertEqual(m['locked_vs_source'], 1)
        self.assertAlmostEqual(m['excess_straight_deg'], kh.FLOOR_DEG)
        self.assertEqual(m['excess_frame'], 1)
        kept = kh.measure([12.0, 10.5, 4.0, 11.0], source=src)
        self.assertEqual(kept['locked_vs_source'], 0)
        self.assertLessEqual(kept['excess_straight_deg'], 0.0)

    def test_series_from_positions_and_from_a_review(self):
        frames = {0: {'t': ([0.0, 0.0, 90.0],), 'c': ([0.0, 0.0, 45.0],), 'f': ([0.0, 0.0, 0.0],)},
                  1: {'t': ([0.0, 0.0, 90.0],), 'c': ([10.0, 0.0, 45.0],), 'f': ([0.0, 0.0, 0.0],)}}
        s = kh.series_from_positions(frames, [0, 1], 't', 'c', 'f')
        self.assertAlmostEqual(s[0], 0.0)
        self.assertAlmostEqual(s[1], 2.0 * math.degrees(math.atan2(10.0, 45.0)), places=6)
        # review rows: identity thigh, its local -Z pointing at the knee straight below; the calf turned about X
        rows = []
        for bend in (0.0, 30.0):
            thigh = [0.0, 0.0, 90.0, 0.0, 0.0, 0.0, 1.0]
            knee = [0.0, 0.0, 45.0] + quat_x(bend)
            rows.append({'tm': {'thigh_l': thigh, 'calf_l': knee}})
        got = kh.series_from_review(rows, 'thigh_l', 'calf_l')
        self.assertAlmostEqual(got[0], 0.0, places=6)
        self.assertAlmostEqual(got[1], 30.0, places=6)

    def test_canon_series_and_resample(self):
        canon = {'fps': 120, 'frames': {'local_q': {'ltibia': [[1.0, 0.0, 0.0, 0.0],
                                                               [math.cos(math.radians(15)), math.sin(math.radians(15)),
                                                                0.0, 0.0]], 'rtibia': [[1.0, 0.0, 0.0, 0.0]] * 2}}}
        s = kh.canon_series(canon, 'l')
        self.assertAlmostEqual(s[1], 30.0, places=6)
        self.assertEqual(kh.resample(list(range(10)), 3, 4), [0, 4, 8])
        self.assertEqual(kh.resample(list(range(10)), 4, 4), [0, 4, 8, None])
        self.assertEqual(kh.resample(list(range(130)), 3, 2.4), [0, 2, 5])            # 120 fps against 50
        self.assertEqual(kh.resample(list(range(10)), 3, 4, offset=-4), [None, 0, 4])
        # an uncovered frame is left out of the source comparison, not shifted
        m = kh.measure([0.0, 0.0, 12.0], source=[None, 30.0, 30.0])
        self.assertEqual(m['locked_frames'], [1])

    def test_pre_plant_sees_a_reversal_and_a_jolt(self):
        fwd = [1.0, 0.0, 0.0]
        smooth = [[30.0 * (1.0 - (1.0 - k / 20.0) ** 2), 0.0, 5.0 * (1.0 - k / 20.0) ** 2] for k in range(21)]
        m = kh.pre_plant(smooth, [20], 120.0, fwd)
        self.assertEqual(m['reversals_fwd'], 0)
        self.assertEqual(m['reversals_up'], 0)
        jutter = [list(p) for p in smooth]
        for k in (14, 15):                     # the foot steps back for two frames and on again
            jutter[k][0] -= 1.5
        j = kh.pre_plant(jutter, [20], 120.0, fwd)
        self.assertGreaterEqual(j['reversals_fwd'], 2)
        self.assertGreater(j['accel_max_cm_s2'], 3.0 * m['accel_max_cm_s2'])
        self.assertIn(j['contacts'][0]['accel_frame'], (14, 15, 16))
        # only the window before the contact counts
        self.assertEqual(kh.pre_plant(jutter, [5], 120.0, fwd)['reversals_fwd'], 0)
        self.assertEqual(kh.pre_plant(jutter, [99], 120.0, fwd)['contacts'], [])

    def test_contact_starts(self):
        labels = {'contacts': [{'foot': 'r', 'source_frames': [5, 50]}, {'foot': 'l', 'source_frames': [70, 118]},
                               {'foot': 'r', 'source_frames': [140, 180]}]}
        self.assertEqual(kh.contact_starts(labels, 'r'), [5, 140])
        sf = list(range(1, 400))                # source frame 1 is target frame 0
        self.assertEqual(kh.contact_starts(labels, 'r', sf), [4, 139])
        self.assertEqual(kh.contact_starts(labels, 'l', sf, 4.0), [17])

    def test_review_pre_plant(self):
        rows = [{'k': k, 'tm': {'thigh_l': [float(k), 0.0, 90.0, 0, 0, 0, 1],
                                'foot_r': [min(k, 10) * 3.0, 0.0, max(0, 10 - k) * 0.5, 0, 0, 0, 1]}}
                for k in range(-2, 20)]           # pre-roll rows are left out
        labels = {'contacts': [{'foot': 'r', 'source_frames': [41, 70]}]}
        got = kh.review_pre_plant(rows, labels, list(range(1, 200)), 4.0, 30.0)
        self.assertEqual(sorted(got), ['r'])
        self.assertEqual(got['r']['contacts'][0]['c'], 10)
        self.assertEqual(got['r']['reversals'], 0)
        self.assertEqual(got['r']['point'], 'ankle')

    def test_review_pre_plant_reads_the_recorded_heel(self):
        """The review's heel point (mocap_review.soles) is measured when recorded: here the ankle glides in while
        the heel steps back two frames before the plant, and only the heel shows it."""
        import mocap_review
        lms = {'r': {'foot_bone': 'foot_r', 'ball_bone': None, 'heel': [-10.0, 0.0, -5.0], 'ball': [10.0, 0.0, -5.0]}}
        rows = []
        for k in range(20):
            tm = {'thigh_l': [float(k), 0.0, 90.0, 0, 0, 0, 1],
                  'foot_r': [min(k, 10) * 3.0, 0.0, 5.0 + max(0, 10 - k) * 0.5, 0, 0, 0, 1]}
            row = {'k': k, 'tm': tm, 'soles': mocap_review.soles(tm, lms)}
            if k in (8, 9):
                row['soles']['heel_r'][0] -= 4.0 * (k - 7)
            rows.append(row)
        self.assertEqual(rows[0]['soles']['heel_r'], [-10.0, 0.0, 5.0])
        self.assertEqual(rows[0]['soles']['ball_r'], [10.0, 0.0, 5.0])
        labels = {'contacts': [{'foot': 'r', 'source_frames': [41, 70]}]}
        got = kh.review_pre_plant(rows, labels, list(range(1, 200)), 4.0, 30.0)
        self.assertEqual(got['r']['point'], 'heel')
        self.assertGreater(got['r']['reversals_fwd'], 0)

    def test_cli_on_a_review(self):
        rows = []
        for k, bend in enumerate((20.0, 0.0, 0.0, 15.0)):
            rows.append({'k': k, 'tm': {'thigh_r': [0.0, 0.0, 90.0, 0.0, 0.0, 0.0, 1.0],
                                        'calf_r': [0.0, 0.0, 45.0] + quat_x(bend),
                                        'thigh_l': [0.0, 20.0, 90.0, 0.0, 0.0, 0.0, 1.0],
                                        'calf_l': [0.0, 20.0, 45.0] + quat_x(30.0)}})
        with tempfile.TemporaryDirectory() as tmp:
            with open(os.path.join(tmp, 'samples.json'), 'w', encoding='utf-8') as fh:
                json.dump({'_run': {'fps': 30}, 'Body': rows, 'Other': [{'k': 0, 'tm': {'head': [0] * 7}}]}, fh)
            out = os.path.join(tmp, 'o.json')
            self.assertEqual(kh.main([tmp, '--json', out]), 0)
            with open(out, encoding='utf-8') as fh:
                got = json.load(fh)
            self.assertEqual(sorted(got), ['Body'])
            self.assertEqual(got['Body']['r']['straight_frames'], 2)
            self.assertEqual(got['Body']['l']['straight_frames'], 0)
            self.assertEqual(kh.main([tmp, '--body', 'Nobody']), 1)


if __name__ == '__main__':
    unittest.main()
