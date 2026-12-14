"""The angle between rotations stays accurate near 0: acos of a trace reads float32 rounding as ~0.01 deg, so the
landed / held checks (bands of 2e-3 deg) measure with atan2 of the skew part (acclaim.rot_angle_deg) instead."""
import math
import struct

import acclaim as ac
import mocap_import as mi
import mocap_pivot as mp
import mocap_retarget as mr
import twist_helpers as th


def f32(m):
    return tuple(tuple(struct.unpack('f', struct.pack('f', float(x)))[0] for x in row) for row in m)


def old_angle(r):
    c = (r[0][0] + r[1][1] + r[2][2] - 1.0) / 2.0
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def pairs(delta_deg):
    for i, base in enumerate((10.0, 37.0, 91.0, 143.0, 170.0)):
        axis = [1.0 + i, -2.0 + 0.5 * i, 3.0 - i]
        yield (f32(th._axis_angle(axis, math.radians(base + delta_deg))), f32(th._axis_angle(axis, math.radians(base))))


def test_small_angle_reads_small_where_acos_does_not():
    worst_old, worst_new = 0.0, 0.0
    for a, b in pairs(1e-5):
        rel = ac.mat_mul(a, ac.transpose(b))
        worst_old = max(worst_old, old_angle(rel))
        new = ac.rot_angle_deg(rel)
        worst_new = max(worst_new, abs(new - 1e-5))
        assert abs(th._angle_deg(rel) - new) < 1e-12 and abs(mr._rot_angle(rel) - new) < 1e-12
        assert abs(mp._angle_deg(a, b) - new) < 1e-12
        assert abs(mi._angle_deg([list(r) for r in a], [list(r) for r in b]) - new) < 1e-9
    assert worst_old > 1e-3          # the acos reading this replaces: float32 rounding as hundredths of a degree
    assert worst_new < 1e-5          # float32 rounding of the matrices themselves, 1e-6 deg


def test_large_angles_unchanged():
    for deg in (0.0, 0.5, 5.0, 45.0, 90.0, 135.0, 179.0):
        r = th._axis_angle([1.0, 2.0, 3.0], math.radians(deg))
        assert abs(ac.rot_angle_deg(r) - deg) < 1e-9
        assert abs(ac.rot_angle_deg(r) - old_angle(r)) < (1e-9 if deg > 1.0 else 1e-3)


def test_quaternion_angle_near_zero_and_large():
    def q(axis, deg):
        n = math.sqrt(sum(c * c for c in axis))
        s = math.sin(math.radians(deg) / 2.0) / n
        return [math.cos(math.radians(deg) / 2.0)] + [c * s for c in axis]
    for deg in (1e-5, 3e-4, 0.3, 25.0, 120.0, 179.0):
        a, b = q([1, 2, 3], 40.0 + deg), q([1, 2, 3], 40.0)
        assert abs(ac.quat_between_deg(a, b) - deg) < 1e-9 * max(1.0, deg)
        assert abs(ac.quat_between_deg(a, [-c for c in b]) - ac.quat_between_deg(a, b)) < 1e-12     # sign-free
        assert abs(mr._angle_deg(a, [2.0 * c for c in b]) - deg) < 1e-9 * max(1.0, deg)             # any length
    assert abs(mr.readback_deg([2.0, 0, 0, 0], [1.0, 0, 0, 0])) < 1e-12
