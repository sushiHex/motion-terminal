"""Host tests for Scripts/mocap_pose_checks.py, on synthetic limbs with known faults."""
import json
import math

import numpy as np
import pytest

import mocap_pose_checks as pc

FS = 120.0
N = 240
T = np.arange(N) / FS
BONES = ('up', 'lo', 'en')


def _quat_axis(axis, deg):
    a = np.radians(deg) / 2.0
    ax = np.asarray(axis, dtype=float)
    ax = ax / np.linalg.norm(ax)
    return np.concatenate([ax * np.sin(a)[:, None], np.cos(a)[:, None]], axis=1)


def limb_tracks(flex_deg, side=1.0, world_rot=None, length=27.0):
    """Planar limb hanging down the -Z axis, bending in the XZ plane by flex_deg per frame.
    side=-1 mirrors the bend. world_rot=(axis, deg) rotates the whole limb, upper bone frame included."""
    f = np.radians(np.asarray(flex_deg, dtype=float))
    n = len(f)
    up = np.zeros((n, 3))
    lo = up + np.array([0.0, 0.0, -length])
    en = lo + length * np.stack([side * np.sin(f), np.zeros(n), -np.cos(f)], axis=1)
    q_up = np.tile([0.0, 0.0, 0.0, 1.0], (n, 1))
    tr = {'up': {'p': up, 'q': q_up}, 'lo': {'p': lo, 'q': q_up.copy()}, 'en': {'p': en, 'q': q_up.copy()}}
    if world_rot is not None:
        q = _quat_axis(world_rot[0], np.full(n, world_rot[1]))
        for b in tr.values():
            b['p'] = pc._rotate(q, b['p'])
            b['q'] = pc._norm(pc._mul(q, b['q']))
    return tr


def swing_flex(dip_to=None, dip_at=1.0, dip_w=0.1):
    """A walk-like elbow: 40 +- 25 degrees, optionally dipping to dip_to degrees near time dip_at."""
    f = 40.0 + 25.0 * np.sin(2 * np.pi * T / 1.0)
    if dip_to is not None:
        w = np.exp(-((T - dip_at) / dip_w) ** 2)
        f = f * (1 - w) + dip_to * w
    return f


def hinge(tracks, label='knee'):
    return pc.check_hinge(tracks, BONES, FS, label=label)


# --- hinge ------------------------------------------------------------------
def test_a_clean_swing_passes_and_reports_its_flexion_range():
    r = hinge(limb_tracks(swing_flex()))
    assert r['status'] == 'PASS'
    assert r['events'] == []
    assert r['min_deg'] == pytest.approx(15.0, abs=0.2)
    assert r['max_deg'] == pytest.approx(65.0, abs=0.2)


def test_a_hinge_passing_straight_by_a_known_angle_is_flagged_with_its_degrees_and_frames():
    flex = swing_flex(dip_to=-18.0, dip_at=1.0)
    r = hinge(limb_tracks(flex))
    assert r['status'] == 'FLAG'
    assert len(r['events']) == 1
    ev = r['events'][0]
    assert ev['kind'] == 'past_straight'
    assert ev['peak_deg'] == pytest.approx(flex.min(), abs=0.3)
    assert ev['peak_deg'] < -15.0
    # the event frames bracket the dip centre (time 1.0 s = frame 120)
    assert ev['first'] < 120 < ev['last']
    assert ev['peak_frame'] == int(np.argmin(flex))
    assert r['min_deg'] == pytest.approx(flex.min(), abs=0.3)


def test_the_mirrored_limb_is_judged_by_its_own_bend_side():
    clean = hinge(limb_tracks(swing_flex(), side=-1.0))
    bad = hinge(limb_tracks(swing_flex(dip_to=-18.0), side=-1.0))
    assert clean['status'] == 'PASS'
    assert bad['status'] == 'FLAG' and bad['events'][0]['peak_deg'] < -15.0


def test_the_result_does_not_depend_on_how_the_whole_limb_is_oriented():
    flex = swing_flex(dip_to=-18.0)
    plain = hinge(limb_tracks(flex))
    turned = hinge(limb_tracks(flex, world_rot=([0.3, 0.8, 0.5], 137.0)))
    assert turned['events'][0]['peak_deg'] == pytest.approx(plain['events'][0]['peak_deg'], abs=0.05)
    assert (turned['events'][0]['first'], turned['events'][0]['last']) == (plain['events'][0]['first'], plain['events'][0]['last'])


def test_a_dip_inside_the_tolerance_is_not_a_fault():
    r = hinge(limb_tracks(swing_flex(dip_to=-3.0)), label='knee')
    assert r['status'] == 'PASS'
    assert r['min_deg'] < 0.0


def test_a_single_frame_blip_is_not_an_event():
    flex = swing_flex()
    flex[100] = -30.0
    assert hinge(limb_tracks(flex))['status'] == 'PASS'


def test_an_elbow_resting_at_the_hinge_limit_passes():
    # the arm stage's hinge rule floors flexion at straight: that output is not a fault
    tol = pc.ELBOW_STRAIGHT_TOL_DEG
    for dip in (0.5, 0.0, -0.9 * tol):
        r = hinge(limb_tracks(swing_flex(dip_to=dip, dip_w=0.1)), label='elbow')
        assert r['status'] == 'PASS', dip


def test_an_elbow_past_straight_by_more_than_the_tolerance_is_flagged_but_a_knee_is_not():
    flex = swing_flex(dip_to=-(pc.ELBOW_STRAIGHT_TOL_DEG + 1.5), dip_w=0.1)
    elbow = hinge(limb_tracks(flex), label='elbow')
    knee = hinge(limb_tracks(flex), label='knee')
    assert elbow['status'] == 'FLAG' and elbow['events'][0]['kind'] == 'at_straight'
    assert knee['status'] == 'PASS'


def test_the_elbow_tolerance_is_the_hinge_rules_own_constant():
    import mocap_retarget
    assert pc.ELBOW_STRAIGHT_TOL_DEG == mocap_retarget.ELBOW_HINGE_MIN_DEG


def test_a_limb_that_never_bends_cannot_define_a_side_and_is_not_applicable():
    r = hinge(limb_tracks(np.full(N, 3.0)))
    assert r['status'] == 'NA'


def test_a_supplied_reference_normal_overrides_the_majority():
    # a limb that is mostly bent the 'wrong' way relative to the supplied reference is flagged as a whole
    tr = limb_tracks(np.full(N, 40.0))
    n_ok = np.array([0.0, -1.0, 0.0])
    assert pc.check_hinge(tr, BONES, FS, ref_normal=n_ok, label='knee')['status'] == 'PASS'
    assert pc.check_hinge(tr, BONES, FS, ref_normal=-n_ok, label='knee')['status'] == 'FLAG'


# --- shoulder ---------------------------------------------------------------
def joint_tracks(theta_deg):
    """Chest fixed; one upper-arm bone rotating about Y by theta_deg per frame."""
    n = len(theta_deg)
    ident = np.tile([0.0, 0.0, 0.0, 1.0], (n, 1))
    pos = np.zeros((n, 3))
    tr = {'chest': {'p': pos, 'q': ident}, 'arm': {'p': pos, 'q': _quat_axis([0, 1, 0], np.asarray(theta_deg))}}
    # a straight three-bone limb so the driver can run both checks
    limb = limb_tracks(np.full(n, 30.0))
    limb['arm'] = tr['arm']
    limb['chest'] = tr['chest']
    return limb


def run_joint(theta, src=None):
    tr = joint_tracks(theta)
    return pc.check_pose(
        tr, FS, limbs={'a': {'bones': BONES, 'hinge': 'knee'}}, shoulders={'a': ('arm',)}, chest='chest',
        sources=None if src is None else {'arm': src})


def swing_theta(burst=False):
    th = 30.0 * np.sin(2 * np.pi * T / 1.0)
    if burst:
        th = th + 25.0 * np.exp(-((T - 0.62) / 0.02) ** 2)
    return th


def test_a_smooth_swing_has_no_speed_or_range_outliers():
    r = run_joint(swing_theta())
    assert r['limbs']['a']['status'] == 'PASS'
    j = r['limbs']['a']['joints']['arm']
    assert j['findings'] == []
    assert j['peak_speed_deg_s'] == pytest.approx(30.0 * 2 * math.pi, rel=0.03)
    assert j['peak_speed_deg_s'] / j['p95_speed_deg_s'] < pc.BURST_SPEED_FACTOR


def test_an_injected_short_burst_is_found_with_its_frames_and_speed():
    r = run_joint(swing_theta(burst=True))
    assert r['limbs']['a']['status'] == 'FLAG'
    f = r['limbs']['a']['joints']['arm']['findings']
    bursts = [x for x in f if x['kind'] == 'speed_burst']
    assert len(bursts) >= 1
    centre = int(round(0.62 * FS))
    assert any(b['first'] - 2 <= centre <= b['last'] + 2 for b in bursts)
    assert max(b['peak_deg_s'] for b in bursts) > 600.0
    assert any(x['kind'] == 'accel_spike' for x in f)
    assert any('arm' in line and 'burst' in line for line in r['limbs']['a']['findings'])


def test_a_sustained_fast_swing_is_not_a_burst():
    # a swing that is simply faster all through is long, not a short run above its own p95
    th = 60.0 * np.sin(2 * np.pi * T / 0.5)
    r = run_joint(th)
    assert not [x for x in r['limbs']['a']['joints']['arm']['findings'] if x['kind'] == 'speed_burst']


def test_source_ratio_flags_a_bake_that_exaggerates_the_source():
    th = swing_theta()
    src = {'q': _quat_axis([0, 1, 0], th / 3.0), 'fs': FS}
    r = run_joint(th, src)
    j = r['limbs']['a']['joints']['arm']
    assert j['source_ratio']['peak_speed'] == pytest.approx(3.0, rel=0.05)
    assert j['source_ratio']['range'] == pytest.approx(3.0, rel=0.05)
    assert {x['kind'] for x in j['findings']} >= {'source_speed_ratio', 'source_range_ratio'}
    same = run_joint(th, {'q': _quat_axis([0, 1, 0], th), 'fs': FS})
    assert same['limbs']['a']['status'] == 'PASS'


# --- the swing's reversals (report) -----------------------------------------
RT = np.arange(int(2.25 * FS)) / FS           # 2.25 s: the hand swings back and forth at 1 Hz, reversals at 0.25 s steps


def _quat_x(deg):
    return _quat_axis([1.0, 0.0, 0.0], np.asarray(deg, dtype=float))


def swing_arm(theta, flex, spin=None):
    """A chest at the origin; an arm hanging down -Z from it swinging about X by theta (deg per frame), its elbow bent
    by flex in the same plane; a prop on bone 'prop' at the hand, turned about Y by spin (deg per frame)."""
    n = len(theta)
    ident = np.tile([0.0, 0.0, 0.0, 1.0], (n, 1))
    q_up = _quat_x(theta)
    q_lo = pc._norm(pc._mul(q_up, _quat_x(flex)))
    up = np.zeros((n, 3))
    lo = up + pc._rotate(q_up, np.tile([0.0, 0.0, -30.0], (n, 1)))
    en = lo + pc._rotate(q_lo, np.tile([0.0, 0.0, -27.0], (n, 1)))
    q_prop = q_lo if spin is None else pc._norm(pc._mul(q_lo, _quat_axis([0.0, 1.0, 0.0], np.asarray(spin, float))))
    return {'chest': {'p': np.zeros((n, 3)), 'q': ident}, 'up': {'p': up, 'q': q_up}, 'lo': {'p': lo, 'q': q_lo},
            'en': {'p': en, 'q': q_lo}, 'prop': {'p': en, 'q': q_prop}}


def reversals(tr, tip=('prop', [0.0, 0.0, -80.0]), label='elbow'):
    r = pc.check_pose(tr, FS, limbs={'arm': {'bones': BONES, 'hinge': label}}, shoulders={}, chest='chest',
                      tips={'arm': tip})
    return r, r['limbs']['arm'].get('reversals')


THETA = 30.0 * np.sin(2 * np.pi * RT)
FLEX = np.full(len(RT), 30.0)


def test_a_clean_swing_turns_once_at_every_reversal():
    r, rev = reversals(swing_arm(THETA, FLEX))
    assert [x['frame'] for x in rev] == [30, 90, 150, 210]          # 0.25, 0.75, 1.25, 1.75 s
    assert all(len(x['pitch_crossings']) == 1 and abs(x['pitch_crossings'][0] - x['frame']) <= 1 for x in rev)
    assert all(x['dwell_ms'] == 0.0 for x in rev)
    assert all(x['tip']['stall'] is None or x['tip']['stall']['prominence_cms'] < 1.0 for x in rev)
    assert r['limbs']['arm']['status'] == 'PASS'


def test_a_stall_before_the_reversal_is_counted_as_extra_turns_and_never_changes_the_status():
    theta = THETA - 6.0 * np.exp(-((RT - 0.2) / 0.03) ** 2)       # the swing stops and backs up before 0.25 s
    r, rev = reversals(swing_arm(theta, FLEX))
    first = rev[0]
    assert len(first['pitch_crossings']) == 3
    assert all(len(x['pitch_crossings']) == 1 for x in rev[1:])
    assert first['tip']['stall'] is not None and first['tip']['stall']['prominence_cms'] > 10.0
    assert r['limbs']['arm']['status'] == 'PASS'                   # a report, not a gate
    lines = pc.format_report(r, 'clip').splitlines()
    assert any('REPORT' in ln and 'turns 3 time(s)' in ln for ln in lines)


def test_an_elbow_parked_at_straight_through_the_reversal_reports_its_dwell():
    box = np.clip((0.15 - np.abs(RT - 0.75)) / 0.05, 0.0, 1.0)     # straight for 0.2 s around the 0.75 s reversal
    flex = 30.0 * (1.0 - box)
    _, rev = reversals(swing_arm(THETA, flex))
    at = {x['frame']: x for x in rev}
    held = int(np.sum(np.abs(flex) < pc.ELBOW_STRAIGHT_TOL_DEG))
    assert at[90]['dwell_ms'] == pytest.approx(1000.0 * held / FS, abs=0.05)
    assert 190.0 <= at[90]['dwell_ms'] <= 215.0
    assert at[30]['dwell_ms'] == 0.0 and at[150]['dwell_ms'] == 0.0


def test_a_prop_that_surges_into_the_reversal_and_stops_dead_shows_it():
    spin = 90.0 / (1.0 + np.exp(-(RT - 1.215) / 0.008))             # a quarter turn in the 70 ms before 1.25 s
    _, clean = reversals(swing_arm(THETA, FLEX))
    _, surge = reversals(swing_arm(THETA, FLEX, spin))
    a, b = clean[2]['tip'], surge[2]['tip']
    assert b['fast_cms'] > 2.0 * a['fast_cms']
    assert b['ms'] < a['ms'] and b['decel_cms2'] > 3.0 * a['decel_cms2']
    assert surge[0]['tip'] == clean[0]['tip']                        # the other reversals are the clean swing's


def test_a_knee_and_a_missing_tip_bone_get_no_prop_row():
    r, rev = reversals(swing_arm(THETA, FLEX), tip=('nope', [0.0, 0.0, 1.0]))
    assert all('tip' not in x for x in rev)
    r, rev = reversals(swing_arm(THETA, FLEX), label='knee')
    assert rev is None and 'reports' not in r['limbs']['arm']


# --- the hand's sideways excursion at each swing extreme (report) -----------
def two_arms(bump_r=None, bump_l=None, lateral=None):
    """swing_arm's arm twice, shoulders 20 cm either side of the chest on X (right at +X), swinging in step; each hand
    moved along X by bump (cm per frame, + toward +X), and both by lateral (an elliptical path)."""
    tr = {'chest': swing_arm(THETA, FLEX)['chest']}
    for s, x0, bump in (('r', 20.0, bump_r), ('l', -20.0, bump_l)):
        arm = swing_arm(THETA, FLEX)
        for b in ('up', 'lo', 'en'):
            p = arm[b]['p'] + np.array([x0, 0.0, 0.0])
            if b == 'en':
                p = p + np.outer((0.0 if bump is None else bump) + (0.0 if lateral is None else lateral), [1.0, 0, 0])
            tr['%s_%s' % (b, s)] = {'p': p, 'q': arm[b]['q']}
    return tr


ARMS = {'arm_%s' % s: {'bones': ('up_%s' % s, 'lo_%s' % s, 'en_%s' % s), 'hinge': 'elbow'} for s in 'lr'}


def excursions(tr, limbs=ARMS):
    r = pc.check_pose(tr, FS, limbs=limbs, shoulders={}, chest='chest')
    return r, {name: v.get('excursions') for name, v in r['limbs'].items()}


BUMP = 10.0 * np.exp(-((RT - 0.75) / 0.04) ** 2)          # 10 cm, out and back in ~0.2 s, at the 0.75 s extreme


def test_a_clean_swing_has_no_sideways_excursion_at_any_extreme():
    r, exc = excursions(two_arms())
    for name, rows in exc.items():
        assert [x['frame'] for x in rows] == [30, 90, 150, 210]
        assert all(x['cm'] < 0.05 for x in rows), rows
        # ~+-30 deg of phase about each extreme (the bent elbow makes the fore-aft swing a little uneven: 18-24 frames)
        assert all(16 <= x['phase'][1] - x['phase'][0] <= 26 and abs(sum(x['phase']) / 2 - x['frame']) <= 1 for x in rows)
    assert r['status'] == 'PASS'


def test_a_hand_ticking_toward_the_spine_at_one_extreme_reads_its_size_duration_and_speed():
    r, exc = excursions(two_arms(bump_r=-BUMP))
    at = {x['frame']: x for x in exc['arm_r']}
    edge = BUMP[at[90]['phase'][0]]                                 # the chord's ends sit a little way up the bump
    assert edge < 0.35 and at[90]['cm'] == pytest.approx(10.0 - edge, abs=0.05) and at[90]['direction'] == 'inward'
    assert at[90]['at'] == 90
    # the bump's fastest sideways speed: 10 sqrt(2/e) / 0.04 cm/s (central differences read it 4% low at 120 Hz)
    assert at[90]['peak_cms'] == pytest.approx(10.0 * math.sqrt(2.0 / math.e) / 0.04, rel=0.06)
    assert all(at[f]['cm'] < 0.05 for f in (30, 150, 210))
    assert all(x['cm'] < 0.05 for x in exc['arm_l'])
    assert r['status'] == 'PASS'                                       # a report, not a gate
    lines = pc.format_report(r, 'clip').splitlines()
    assert any('arm_r REPORT' in ln and 'cm inward at 90' in ln for ln in lines)


def test_inward_is_toward_the_middle_for_either_arm():
    _, exc = excursions(two_arms(bump_l=BUMP, bump_r=BUMP))            # both hands move toward +X
    left = {x['frame']: x for x in exc['arm_l']}[90]
    right = {x['frame']: x for x in exc['arm_r']}[90]
    assert left['direction'] == 'inward' and right['direction'] == 'outward'
    assert left['cm'] == pytest.approx(right['cm'], abs=1e-6)


def test_an_elliptical_path_crossing_at_the_extreme_is_no_excursion():
    lat = 6.0 * np.cos(2 * np.pi * RT)                   # sideways 0 at every extreme, crossing it at full speed
    _, exc = excursions(two_arms(lateral=lat))
    # what remains is a sine against its chord over the turning phase (18-24 frames here, +-27..36 deg), either side of
    # it: 0.08-0.19 cm peak to peak
    assert all(x['cm'] < 0.25 for rows in exc.values() for x in rows)
    _, hook = excursions(two_arms(lateral=lat, bump_r=-BUMP))
    assert {x['frame']: x for x in hook['arm_r']}[90]['cm'] > 9.0


def test_one_tracked_arm_measures_across_the_swing_without_a_direction():
    _, clean = excursions(two_arms(), {'arm_r': ARMS['arm_r']})
    _, exc = excursions(two_arms(bump_r=-BUMP), {'arm_r': ARMS['arm_r']})
    row, sag = ({x['frame']: x for x in e['arm_r']}[90] for e in (exc, clean))
    assert 'direction' not in row
    assert sag['cm'] < 2.5             # the arc's own sag across the swing over the turning phase (about 1.8 cm)
    assert 10.0 - BUMP[row['phase'][0]] - 0.05 <= row['cm'] <= math.hypot(10.0, sag['cm'])


def test_a_large_sideways_excursion_does_not_move_the_swing_it_is_measured_against():
    _, clean = excursions(two_arms())
    big = 30.0 * np.exp(-((RT - 0.75) / 0.04) ** 2)
    _, hook = excursions(two_arms(bump_r=-big))
    a, b = ({x['frame']: x for x in e['arm_r']} for e in (clean, hook))
    assert sorted(a) == sorted(b) == [30, 90, 150, 210]
    assert all(a[f]['phase'] == b[f]['phase'] for f in a)                 # the reference is the body's fore-aft
    assert b[90]['cm'] == pytest.approx(30.0 - big[b[90]['phase'][0]], abs=0.05)


def test_an_extreme_just_after_the_take_starts_is_read_and_marked_clipped():
    theta = 30.0 * np.sin(2 * np.pi * (RT + 0.2))          # the take starts 0.05 s before a back extreme
    tr = {'chest': swing_arm(theta, FLEX)['chest']}
    for s, x0 in (('r', 20.0), ('l', -20.0)):
        arm = swing_arm(theta, FLEX)
        bump = -10.0 * np.exp(-((RT - 0.05) / 0.03) ** 2) if s == 'r' else 0.0
        for bn in ('up', 'lo', 'en'):
            p = arm[bn]['p'] + np.array([x0, 0.0, 0.0])
            if bn == 'en':
                p = p + np.outer(bump + 0.0 * RT, [1.0, 0, 0])
            tr['%s_%s' % (bn, s)] = {'p': p, 'q': arm[bn]['q']}
    r, exc = excursions(tr)
    first = exc['arm_r'][0]
    assert first['frame'] == 6 and first['clipped'] and first['phase'][0] == 0
    assert first['cm'] > 5.0 and first['direction'] == 'inward'
    assert not any(x['clipped'] for x in exc['arm_r'][1:-1])
    rev = pc.swing_reversals(tr, FS, 'en_r', 'chest')
    assert rev[0]['frame'] > 30                             # the reversal rows keep their guard
    assert any('cuts its turning phase' in ln for ln in pc.format_report(r, 'clip').splitlines())


# --- driver and report ------------------------------------------------------
def test_missing_bones_are_reported_not_guessed():
    tr = limb_tracks(swing_flex())
    r = pc.check_pose(tr, FS, limbs={'a': {'bones': BONES, 'hinge': 'knee'},
                                     'b': {'bones': ('x', 'y', 'z'), 'hinge': 'knee'}}, shoulders={})
    assert list(r['limbs']) == ['a']
    assert r['skipped'] == [{'limb': 'b', 'missing': ['x', 'y', 'z']}]


def test_the_report_has_one_line_per_finding_and_one_status_line_per_limb():
    tr = limb_tracks(swing_flex(dip_to=-18.0))
    r = pc.check_pose(tr, FS, limbs={'knee_x': {'bones': BONES, 'hinge': 'knee'}}, shoulders={})
    lines = pc.format_report(r, 'clip').splitlines()
    assert len(lines) == 2
    assert 'FLAG' in lines[0] and 'past straight' in lines[0] and 'deg' in lines[0]
    assert lines[1].startswith('clip knee_x FLAG')
    assert json.loads(pc.to_json(r))['limbs']['knee_x']['status'] == 'FLAG'
    assert r['status'] == 'FLAG'


def test_load_dump_reads_world_positions_and_quaternions(tmp_path):
    n = 5
    samples = []
    for i in range(n):
        samples.append({'a': [i, 0, 0, 0, 0, 0, 1, 0, 0, 0, 1], 'b': [0, i, 0, 0, 0, 1, 0, 0, 0, 0, 1]})
    p = tmp_path / 'd.json'
    p.write_text(json.dumps({'bones': ['a', 'b'], 'frames': n, 'play_length': 4 / 120.0, 'samples': samples}))
    tr, fs = pc.load_dump(str(p))
    assert fs == pytest.approx(120.0)
    assert tr['a']['p'][:, 0].tolist() == [0, 1, 2, 3, 4]
    assert tr['b']['q'][0].tolist() == [0, 0, 1, 0]


# --- a held prop's turning per swing (report) --------------------------------
def test_a_clean_swing_turns_its_prop_in_one_hump_per_swing():
    r, _ = reversals(swing_arm(THETA, FLEX))
    turns = r['limbs']['arm']['turns']
    assert len(turns) >= 4 and all(t['dip'] < 0.02 for t in turns)
    # the swings are the prop's own: cut where its turn reverses (THETA's extremes at 0.25 s steps)
    assert [t['from'] for t in turns[1:]] == pytest.approx([30, 90, 150, 210], abs=1)
    assert any('world turning per swing: one hump in every swing' in ln for ln in pc.format_report(r).splitlines())


def test_a_wrist_rolling_back_mid_swing_shows_as_a_dip_between_two_humps():
    """Grux's left axe on the 07_01 walk (round 19): the hand turned back against the swing for a few frames"""
    roll = np.cumsum(150.0 * np.exp(-((RT - 0.5) / 0.03) ** 2)) / FS      # against the swing at 0.5 s, its fastest
    tr = swing_arm(THETA, FLEX)
    tr['prop'] = {'p': tr['en']['p'], 'q': swing_arm(THETA + roll, FLEX)['lo']['q']}
    r, _ = reversals(tr)
    turns = r['limbs']['arm']['turns']
    worst = max(turns, key=lambda t: t['dip'])
    assert worst['dip'] > 0.4 and abs(worst['dip_frame'] - 60) <= 2
    assert sum(1 for t in turns if t['dip'] > 0.05) == 1                 # the other swings: one hump each
    assert r['limbs']['arm']['status'] == 'PASS'                         # a report, not a gate


def test_a_review_samples_file_reads_per_body_with_each_weapon_on_its_nearest_hand(tmp_path):
    def tm(p, q=(0.0, 0.0, 0.0, 1.0)):
        return list(p) + list(q)
    samples = [{'k': i, 'tm': {'hand_l': tm((10, 0, -i)), 'hand_r': tm((-10, 0, i)), 'weapon_l': tm((10, 1, -i)),
                               'weapon': tm((-10, 1, i))}} for i in range(6)]
    p = tmp_path / 'samples.json'
    p.write_text(json.dumps({'_run': {'fps': 30}, 'Hero': samples}))
    got = pc.load_samples(str(p))
    tracks, fs = got['Hero']
    assert fs == 30.0 and tracks['hand_r']['p'][:, 2].tolist() == [0, 1, 2, 3, 4, 5]
    assert pc.held_tips(tracks) == {'arm_l': ('weapon_l', [0.0, 0.0, 0.0]), 'arm_r': ('weapon', [0.0, 0.0, 0.0])}
