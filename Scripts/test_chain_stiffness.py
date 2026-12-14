"""chain_stiffness: a strip that moves as a rod and copies the bake reads so; bend, lag, stops, folds, the pose against
the built limit and contact are counted as stated."""
import math

import pytest

import chain_stiffness as cs

IDENT = [0.0, 0.0, 0.0, 1.0]
PATH = ['s_01', 's_02', 's_03']
SEG = 40.0
DT = 1.0 / 30.0


def _frame(k, angles, top=(0.0, 0.0, 100.0), side=None):
    """One sample: the strip hangs from `top`, each segment swung forward (toward -Y, the body's facing with lateral
    +X) by its angle in deg from straight down (or sideways toward +X by `side` deg); the tail end hangs 10 cm
    straight down from the leaf."""
    tm = {'thigh_l': [-15.0, 0.0, 95.0] + IDENT, 'thigh_r': [15.0, 0.0, 95.0] + IDENT,
          'pelvis': [0.0, 0.0, 110.0] + IDENT}
    p = list(top)
    for i, (bone, a) in enumerate(zip(PATH, angles)):
        tm[bone] = p + IDENT
        r = math.radians(a)
        if side and i == 2:
            s = math.radians(side[k] if callable(side) else side)
            p = [p[0] + SEG * math.sin(s), p[1], p[2] - SEG * math.cos(s)]
        else:
            p = [p[0], p[1] - SEG * math.sin(r), p[2] - SEG * math.cos(r)]
    return {'k': k, 'dt': DT, 'tm': tm}


def _take(fn, n=60, frames=None):
    return [_frame(k, fn(k)) for k in (frames if frames is not None else range(n))]


def _profile(shapes=(), collides=()):
    return {'colliders': {'shapes': list(shapes), 'chains': {'belt': {
        'behaviour': 'heavy_strap', 'particle_radius_cm': 5.0, 'collides_with': list(collides),
        'tails': [{'bone': 's_03', 'local': [0.0, 0.0, -10.0]}]}}}}


def _rig(limit=40.0, strength=4.0):
    return {'belt': {'behaviour': 'heavy_strap', 'native': {'AngleLimit': limit, 'AngleLimitStrength': strength}}}


def _swing(k, lag=0):
    return 20.0 * math.sin(2.0 * math.pi * 0.8 * (k - lag) * DT)


def _one(on, off, profile=None, rig=None):
    return cs.report(on, off, profile or _profile(), {'s_03': PATH}, rig if rig is not None else _rig())['s_03']


def test_a_strip_that_copies_the_bake_reads_as_a_rod():
    off = _take(lambda k: [_swing(k)] * 3)
    r = _one(off, off)
    assert [b['mean'] for b in r['bend_deg']] == [0.0, 0.0]
    assert r['lag']['frames'] == 0 and r['lag']['match_at_0'] == pytest.approx(1.0, abs=1e-6)
    assert r['end_speed_ratio'] == pytest.approx(1.0) and r['hard_stops'] == 0 and r['above_attachment'] == 0
    assert r['swing_deg']['fore_sd'] == r['swing_deg']['bake_fore_sd'] > 10.0
    assert r['off_bake_deg']['near_limit'] == [0, 0, 0] and r['off_bake_deg']['limit'] == 40.0


def test_a_strip_that_bends_and_lags_behind_the_bake():
    off = _take(lambda k: [_swing(k)] * 3)
    on = _take(lambda k: [_swing(k, 4), _swing(k, 4) + 30.0, _swing(k, 4) + 30.0])
    r = _one(on, off)
    assert r['bend_deg'][0]['mean'] == pytest.approx(30.0, abs=0.5)
    assert r['lag']['frames'] == 4 and r['lag']['ms'] == 133 and r['lag']['match'] > 0.95


def test_a_bend_reversed_through_the_joint_reads_its_full_change():
    # the bake bends 30 deg forward at the first joint, the simulation 30 deg back: 60, not 0
    off = _take(lambda k: [0.0, 30.0, 0.0], n=6)
    on = _take(lambda k: [0.0, -30.0, 0.0], n=6)
    assert [b['mean'] for b in _one(on, off)['bend_deg']] == [pytest.approx(60.0, abs=0.01)] * 2


def test_lag_pairs_frames_by_index_when_frames_are_missing():
    frames = [k for k in range(60) if k % 7 != 3]                # a dropped frame every 7: never compressed
    off = _take(lambda k: [_swing(k)] * 3, frames=frames)
    on = _take(lambda k: [_swing(k, 4)] * 3, frames=frames)
    assert _one(on, off)['lag']['frames'] == 4


def test_the_pose_against_the_built_limit_is_counted_per_segment_and_needs_the_record():
    off = _take(lambda k: [0.0, 0.0, 0.0], n=10)
    on = _take(lambda k: [0.0, 39.0 if k < 5 else 45.0, 0.0], n=10)
    ob = _one(on, off)['off_bake_deg']
    assert ob['near_limit'] == [0, 10, 0] and ob['past_limit'] == [0, 5, 0]
    for rig in (_rig(40.0, 0.0), {}):                            # no limit built, or no record: nothing compared
        ob = _one(on, off, rig=rig)['off_bake_deg']
        assert ob['limit'] is None and ob['near_limit'] is None


def test_a_swing_caught_dead_is_a_hard_stop_and_a_turn_at_speed_is_not():
    off = _take(lambda k: [0.0] * 3, n=12)
    on = _take(lambda k: [min(k, 6) * 8.0] * 3, n=12)            # swings forward at speed, then stops in one frame
    assert _one(on, off)['hard_stops'] == 1
    # the end circling the attachment at constant speed: a large centripetal acceleration, no stop
    circle = [_frame(k, [20.0, 20.0, 20.0]) for k in range(30)]
    for k, f in enumerate(circle):
        a = 2.0 * math.pi * k / 10.0
        for bone in PATH[1:]:
            x, y, z = f['tm'][bone][:3]
            r = math.hypot(x, y)
            f['tm'][bone][:2] = [r * math.cos(a), r * math.sin(a)]
    assert _one(circle, _take(lambda k: [0.0] * 3, n=30))['hard_stops'] == 0


def test_a_strip_folded_up_over_its_attachment_is_counted():
    off = _take(lambda k: [0.0] * 3, n=8)
    on = _take(lambda k: [0.0, 120.0 if k >= 6 else 0.0, 0.0], n=8)   # folded at a joint, still below the attachment
    assert _one(on, off)['above_attachment'] == 0
    on = _take(lambda k: [100.0 if k >= 6 else 0.0] * 3, n=8)
    r = _one(on, off)
    assert r['above_attachment'] == 2 and r['swing_deg']['max_from_down'] == pytest.approx(100.0, abs=0.01)


def test_contact_is_counted_per_collider_and_an_unsampled_owner_is_unchecked():
    calf = {'name': 'calf', 'owner': 'pelvis', 'type': 'capsule',
            'local': {'translation': [0.0, -35.0, -70.0], 'rotation_xyzw': IDENT, 'radius_cm': 10.0, 'length_cm': 0.0}}
    arm = dict(calf, name='arm', owner='lowerarm_l')
    off = _take(lambda k: [0.0] * 3, n=10)
    on = _take(lambda k: [0.0, 60.0 if k % 2 else 0.0, 60.0 if k % 2 else 0.0], n=10)
    c = _one(on, off, _profile([calf, arm], ['calf', 'arm']))['contact']
    assert c == {'frames': 5, 'by_collider': {'calf': 5}, 'unchecked': ['arm']}
    assert _one(on, off, _profile([calf]))['contact']['frames'] == 0          # not a collider this chain respects


def test_nothing_to_report_without_the_bake_or_a_strip():
    on = _take(lambda k: [0.0] * 3, n=10)
    assert cs.report(on, [], _profile(), {'s_03': PATH}, _rig()) == {}
    assert cs.report(on, on, _profile(), {}, _rig()) == {}
    assert cs.report(on, on, _profile(), {'s_03': ['s_03']}, _rig()) == {}     # a pack on the belt: no strip
    assert cs.format_report('Grux', {}) == []
    line = cs.format_report('Grux', cs.report(on, on, _profile(), {'s_03': PATH}, _rig()))
    assert len(line) == 1 and line[0].startswith('Grux strip s_03: bend vs bake') and 'as built' in line[0]


def test_dominant_finds_the_rate_of_a_sine_and_does_not_double_the_nyquist_bin():
    xs = [3.0 * math.sin(2.0 * math.pi * 1.5 * i * DT) for i in range(60)]
    hz, amp = cs.dominant(xs, DT)
    assert hz == pytest.approx(1.5) and amp == pytest.approx(3.0, abs=0.05)
    hz, amp = cs.dominant([2.0 if i % 2 else -2.0 for i in range(60)], DT)   # an alternating series: the Nyquist bin
    assert hz == pytest.approx(15.0) and amp == pytest.approx(2.0)


def test_longest_run_takes_consecutive_frames_only():
    assert cs.longest_run({0: 1, 1: 2, 3: 3, 4: 4, 5: 5, 9: 6}) == [3, 4, 5]
