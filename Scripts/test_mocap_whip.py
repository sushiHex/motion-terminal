"""The held prop's whip (round 4, Charleston: "the weapons are being flung around as though completely weightless"):
the run of fast reversals (mocap_retarget.prop_whip, report-only), the prop's pendulum rate, and the damp_whip stage
of the arm swing (off unless switched on)."""
import math

import pytest

import acclaim as ac
import mocap_retarget as mr

FS = 120.0
DT = 1.0 / FS
_I3 = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
# a chest 230 cm up, two arms hanging from it, the left holding a 100 cm haft pointing down from its grip
PARENTS = {'root': None, 'pelvis': 'root', 'spine_03': 'pelvis'}
T = {'root': [0.0, 0.0, 0.0], 'pelvis': [0.0, 0.0, 200.0], 'spine_03': [0.0, 0.0, 30.0]}
for _s, _x in (('l', 10.0), ('r', -10.0)):
    PARENTS.update({'clavicle_' + _s: 'spine_03', 'upperarm_' + _s: 'clavicle_' + _s,
                    'lowerarm_' + _s: 'upperarm_' + _s, 'hand_' + _s: 'lowerarm_' + _s})
    T.update({'clavicle_' + _s: [_x, 0.0, 0.0], 'upperarm_' + _s: [_x, 0.0, 0.0],
              'lowerarm_' + _s: [0.0, 0.0, -30.0], 'hand_' + _s: [0.0, 0.0, -25.0]})
PARENTS['weapon_l'] = 'hand_l'
T['weapon_l'] = [0.0, 0.0, -5.0]
ORDER = list(PARENTS)
ROLES = {'pelvis': 'pelvis', 'spine': ['spine_03']}
ROLES.update({'%s_%s' % (k, s): '%s_%s' % (k, s) for k in ('clavicle', 'upperarm', 'lowerarm', 'hand') for s in 'lr'})
ARM = [b for b in ORDER if b.split('_')[0] in ('clavicle', 'upperarm', 'lowerarm', 'hand')]
HAFT = {'a_local': [0.0, 0.0, 0.0], 'b_local': [0.0, 0.0, -100.0], 'radius_cm': 2.0, 'radii_cm': [2.0] * 5,
        'radius_max_cm': 2.0, 'length_cm': 100.0, 'samples': 500}
PROFILE = {'colliders': {'margin_cm': 1.0, 'shapes': []},
           'held_props': [{'bone': 'weapon_l', 'hand': 'hand_l', 'verts': 500, 'capsule': HAFT}]}
PROPS = mr.swing_props(PROFILE, ROLES)


def _wn_haft():
    """The haft's pendulum rate, closed form: a solid cylinder swinging about one end."""
    L, r = 100.0, 2.0
    return math.sqrt(mr.GRAVITY_CM_S2 * (L / 2.0) / (L * L / 3.0 + r * r / 4.0))


def back_and_forth(amp_deg=40.0, hz=2.0, half_cycles=8, rest_s=1.0):
    """The upper arm's swing (deg, per frame): at rest at -amp, then half_cycles half-cycles of -amp cos(2 pi hz t)
    (each a swing-speed peak, the next one the other way), then at rest where the last one ends."""
    n_burst = int(round(half_cycles / (2.0 * hz) * FS))
    rest = int(round(rest_s * FS))
    burst = [-amp_deg * math.cos(2 * math.pi * hz * i / FS) for i in range(n_burst + 1)]
    return [burst[0]] * rest + burst + [burst[-1]] * rest


def swing_and_stop(deg=90.0, secs=0.2):
    n, rest = int(round(secs * FS)), int(FS)
    ramp = [deg * (3 * (i / n) ** 2 - 2 * (i / n) ** 3) for i in range(n + 1)]
    return [0.0] * rest + ramp + [deg] * rest


def slow(amp_deg=40.0, hz=0.3, secs=4.0):
    return [amp_deg * math.sin(2 * math.pi * hz * i / FS) for i in range(int(secs * FS))]


def bake(left, right=None):
    """{frame: {bone: (pos, rot)}}: each upper arm turned about X by its swing (deg per frame)."""
    right = right or [0.0] * len(left)
    out = {}
    for f, (a, b) in enumerate(zip(left, right)):
        loc = {'upperarm_l': ac.axis_rotation('x', a), 'upperarm_r': ac.axis_rotation('x', b)}
        out[str(f)] = mr.pose_globals({x: (T[x], loc.get(x, _I3)) for x in ORDER}, PARENTS, ORDER)
    return out


def _model(frames):
    return mr.ArmSwing(frames, PARENTS, ROLES, {b: _I3 for b in ARM})


def _same(a, b):
    return all(a[k][x] == b[k][x] for k in a for x in a[k])


# --- the measure --------------------------------------------------------------------------------------------------

def test_the_pendulum_rate_of_a_cylinder_is_the_closed_form():
    assert mr.pendulum_rate(PROPS[0]) == pytest.approx(_wn_haft(), rel=1e-9)
    # a shorter, thicker prop swings faster; its stations' radii are its mass
    stub = dict(PROPS[0], b=[0.0, 0.0, -40.0], radii=[4.0] * 3)
    L, r = 40.0, 4.0
    assert mr.pendulum_rate(stub) == pytest.approx(
        math.sqrt(mr.GRAVITY_CM_S2 * (L / 2.0) / (L * L / 3.0 + r * r / 4.0)), rel=1e-9)
    with pytest.raises(ValueError):           # only its grip point: nothing to swing
        mr.pendulum_rate(dict(PROPS[0], b=[0.0, 0.0, 0.0]))


def test_the_peaks_are_scipys_height_distance_and_prominence():
    x = [0, 1, 0, 5, 4, 5.5, 0, 0, 3, 3, 3, 0, 2, 1.8, 2.1, 0]
    assert mr.find_peaks(x, 0.5, 1, 0.0) == [1, 3, 5, 9, 12, 14]          # a plateau's middle sample
    assert mr.find_peaks(x, 2.5, 1, 0.0) == [3, 5, 9]
    assert mr.find_peaks(x, 0.5, 3, 0.0) == [1, 5, 9, 14]                  # the higher one wins within distance
    assert mr.find_peaks(x, 0.5, 1, 1.0) == [1, 3, 5, 9, 14]               # 12 rises 0.2 over its saddle at 13
    assert mr.find_peaks([0, 1, 0, 1, 0], 0.0, 3, 0.0) == [3]              # a tie: the later one, as scipy keeps it


def test_a_body_turning_under_the_arm_does_not_change_the_run():
    swing = back_and_forth()
    still = bake(swing)
    turned = {}
    for k, fr in still.items():                                  # the whole body yawing at 240 deg/s
        r = ac.axis_rotation('z', 240.0 * int(k) / FS)
        turned[k] = {b: (list(ac.mat_vec(r, p)), ac.mat_mul(r, q)) for b, (p, q) in fr.items()}
    got = [mr.prop_whip(f, PROPS, ROLES, PARENTS, DT)['props']['weapon_l']['run'] for f in (still, turned)]
    assert got == [7, 7]


def test_a_back_and_forth_counts_every_fast_reversal_in_a_row():
    row = mr.prop_whip(bake(back_and_forth()), PROPS, ROLES, PARENTS, DT)
    p = row['props']['weapon_l']
    assert p['pendulum_rate_rad_s'] == pytest.approx(_wn_haft(), rel=1e-9)
    assert p['run'] == 7 and p['window'] == 7                # 8 peaks a quarter second apart, each the other way
    assert not p['within_limit'] and row['limit'] == mr.PROP_WHIP_LIMIT and row['report_only'] is True
    assert 'passed' not in row and 'passed' not in p             # report-only: nothing to fail the retarget on
    short = mr.prop_whip(bake(back_and_forth(half_cycles=3)), PROPS, ROLES, PARENTS, DT)['props']['weapon_l']
    assert short['run'] == 2 and short['within_limit']


@pytest.mark.parametrize('swing', [swing_and_stop(), slow()], ids=['swing-and-stop', 'slow'])
def test_a_single_swing_and_a_slow_swing_have_no_fast_reversal(swing):
    p = mr.prop_whip(bake(swing), PROPS, ROLES, PARENTS, DT)['props']['weapon_l']
    assert p['run'] == 0 and p['window'] == 0 and p['within_limit']


def test_a_slower_back_and_forth_than_its_pendulum_allows_is_not_fast():
    # the same reversals at a peak speed of 1.2 w_n: under the 1.5 w_n bar
    amp = math.degrees(1.2 * _wn_haft() / (2 * math.pi * 2.0))
    assert mr.prop_whip(bake(back_and_forth(amp_deg=amp)), PROPS, ROLES, PARENTS, DT)['props']['weapon_l']['run'] == 0


# --- the stage ----------------------------------------------------------------------------------------------------

def test_a_whipping_arm_ends_within_the_limit_and_frames_outside_its_span_are_the_input():
    frames = bake(back_and_forth(), back_and_forth())        # the free right arm whips too: it holds nothing
    model = _model(frames)
    before = model.frames_at(1.0)
    rec = mr.damp_whip(model, {'l': 1.0, 'r': 1.0}, PROPS, DT)
    arm = rec['arms']['l']
    assert arm['run_before'] == 7 and arm['damped'] and not arm['whip_unmet']
    assert arm['run_after'] <= mr.WHIP_DAMP_RUN
    assert arm['beta'] >= mr.WHIP_BETA_FLOOR and arm['wrist_dev_p95_deg'] <= mr.WHIP_WRIST_P95_DEG
    assert arm['beta'] < 1.0 and arm['g'] < 1.0                  # the cut is split between the arm and the wrist
    assert 0.3 < arm['hand_travel_kept'] < 1.0 and arm['tip_disp_max_cm'] > 1.0
    after = model.frames_at(1.0)
    got = mr.prop_whip(after, PROPS, ROLES, PARENTS, DT)['props']['weapon_l']
    assert got['run'] == arm['run_after']
    span = arm['spans'][0]
    damped = {str(k) for k in arm['damped_frames']}
    assert int(span['from_frame']) == min(arm['damped_frames']) - 1 and span['kept_first_reversal']
    outside = [k for k in frames if k not in damped]
    assert len(outside) > len(frames) // 2
    for k in outside:                                          # bit for bit, every bone
        assert after[k] == before[k], k
    for k in frames:                                           # the free arm is untouched everywhere
        for b in ('clavicle_r', 'upperarm_r', 'lowerarm_r', 'hand_r'):
            assert after[k][b] == before[k][b]
    assert set(model.rotations(1.0)) == {'clavicle_l', 'upperarm_l', 'lowerarm_l', 'hand_l'}
    # the first reversal's two peaks are the input's own: the damping fades in after the second
    first = mr.whip_measure(before, model.keys, PROPS[0], 'spine_03', DT)['runs'][0]
    assert first['from_frame'] not in arm['damped_frames'] and span['from_frame'] == first['peaks'][1]


def test_a_span_keeps_its_first_reversal_and_carries_on_over_a_run_it_would_join():
    def run(*peaks):
        return list(zip(peaks, peaks[1:]))
    long_, near, far = run(10, 40, 70, 100, 130), run(160, 190), run(400, 430)
    measures = [{'_runs': [long_, near, far]}, {'_runs': [run(500, 530, 560, 590), run(580, 600)]}]
    # 160 is 30 frames (0.25 s) after 130: carried on to 190; 400 is far: left alone; overlapping spans are one
    assert mr.whip_spans(measures, 2, FS) == [(40, 190), (530, 600)]
    assert mr.whip_spans([{'_runs': [near, far]}], 2, FS) == []


def test_a_damped_arm_keeps_its_carry_attitude_turn_inside_its_spans_and_out_without_a_jump():
    frames = bake(back_and_forth())
    turn = ac.quat_from_matrix(ac.mat_mul(ac.axis_rotation('y', 20.0), ac.axis_rotation('x', -15.0)))
    plain, turned = _model(frames), _model(frames)
    turned.set_attitude({'l': turn})
    rec0 = mr.damp_whip(plain, 1.0, PROPS, DT)
    rec1 = mr.damp_whip(turned, 1.0, PROPS, DT)
    a0, a1 = rec0['arms']['l'], rec1['arms']['l']
    assert a1['damped'] and a1['run_after'] <= mr.WHIP_DAMP_RUN and (a0['beta'], a0['g']) == (a1['beta'], a1['g'])
    assert a1['damped_frames'] == a0['damped_frames']           # the turn is constant: the swing's run is the same
    P = ac.matrix_from_quat(turn)
    f0, f1 = plain.frames_at(1.0), turned.frames_at(1.0)
    damped = {str(k) for k in a1['damped_frames']}
    steps = []
    prev = None
    for k in sorted(frames, key=int):
        # the clavicle's local, damped or not, is the turn on top of the unturned arm's (damping commutes with it)
        loc = lambda fr: ac.mat_mul(ac.transpose(fr['spine_03'][1]), fr['clavicle_l'][1])   # noqa: E731
        want = ac.mat_mul(P, loc(f0[k]))
        assert max(abs(x - y) for r, s in zip(loc(f1[k]), want) for x, y in zip(r, s)) < 1e-9, k
        q =ac.quat_from_matrix(f1[k]['weapon_l'][1])
        if prev is not None:
            steps.append((mr._angle_q_deg(q, prev) if sum(a * b for a, b in zip(q, prev)) >= 0 else
                          mr._angle_q_deg([-c for c in q], prev), k))
        prev = q
    # no jump at a span's edges: the turned, damped prop never steps further in a frame than its swing does
    edges = {str(min(a1['damped_frames']) - 1), str(max(a1['damped_frames']) + 1)}
    worst = max(steps)
    assert worst[0] < 6.0, worst                                 # 8.8 rad/s at 120 fps: 4.2 deg a frame at most
    assert all(s < 6.0 for s, k in steps if k in edges)
    saved, turned.whip = turned.whip, None                       # outside the spans: the turned, undamped arm
    undamped = turned.frames_at(1.0)
    turned.whip = saved
    for k in frames:
        if k not in damped:
            assert f1[k] == undamped[k], k


def test_an_arm_within_the_limit_and_a_free_arm_are_bit_identical():
    frames = bake(slow(), back_and_forth())
    model = _model(frames)
    before = model.frames_at(1.0)
    rec = mr.damp_whip(model, {'l': 1.0, 'r': 1.0}, PROPS, DT)
    assert rec['arms']['l']['run_before'] == 0 and not rec['arms']['l']['damped']
    assert 'r' not in rec['arms'] or not rec['arms']['r'].get('damped')
    assert not model.whip.get('l') and not model.whip.get('r')
    assert _same(model.frames_at(1.0), before) and model.rotations(1.0) == {}


def test_the_floor_case_keeps_the_floor_and_is_recorded_unmet():
    frames = bake(back_and_forth(amp_deg=90.0, hz=2.5, half_cycles=10))
    model = _model(frames)
    rec = mr.damp_whip(model, 1.0, PROPS, DT)
    arm = rec['arms']['l']
    assert arm['whip_unmet'] and arm['residual_run'] == arm['run_after'] > mr.WHIP_DAMP_RUN
    assert arm['beta'] == mr.WHIP_BETA_FLOOR and arm['wrist_dev_p95_deg'] <= mr.WHIP_WRIST_P95_DEG
    assert arm['damped'] and model.whip['l']                  # the floor's damping is kept, never the bake frozen
    assert arm['hand_travel_kept'] > 0.3


def _swing(frames, whip):
    return mr.arm_swing(frames, PARENTS, ROLES, {b: _I3 for b in ARM}, PROFILE, PROPS, {'l': 1e3, 'r': 1e3}, 1.0,
                        window_s=0.0, whip=whip)


def test_the_switch_off_is_bit_identical_and_on_it_damps_before_the_push_out():
    frames = bake(back_and_forth())
    # arm_swing's own default is on (round 5), as the run's and the intake's are
    rec0, m0 = mr.arm_swing(frames, PARENTS, ROLES, {b: _I3 for b in ARM}, PROFILE, PROPS, {'l': 1e3, 'r': 1e3},
                            1.0, window_s=0.0)
    rec1, m1 = _swing(frames, False)
    assert rec1['whip'] == {'enabled': False, 'reason': 'off (--no-damp-whip)'}
    assert m1.rotations(rec1['alpha'], m1.corr) == {}           # off: the bake, nothing written
    rec2, m2 = _swing(frames, True)
    assert rec0 == rec2 and m0.rotations(rec0['alpha'], m0.corr) == m2.rotations(rec2['alpha'], m2.corr)
    rec0 = rec1
    arm = rec2['whip']['arms']['l']
    assert rec2['whip']['enabled'] and arm['damped'] and arm['run_after'] <= mr.WHIP_DAMP_RUN
    assert arm['after_push']['run'] <= mr.WHIP_DAMP_RUN       # re-measured on the final arm
    assert set(m2.rotations(rec2['alpha'], m2.corr)) == {'clavicle_l', 'upperarm_l', 'lowerarm_l', 'hand_l'}
    # the record's full swing is the bake's, not the damped arm
    assert rec2['arms']['l']['travel']['before_cm'] == rec0['arms']['l']['travel']['before_cm']
    assert rec2['arms']['l']['travel']['after_cm'] < rec0['arms']['l']['travel']['after_cm']


def test_the_run_writes_the_damped_arm_and_checks_its_landed_keys(monkeypatch):
    import mocap_retarget_run as run
    from test_mocap_retarget import _SwingOps
    frames = bake(back_and_forth())
    # the fake editor stores every key as given (no engine identity snap, mr.engine_keys), so the model's frames are
    # the bake that lands
    monkeypatch.setattr(mr, 'ENGINE_IDENTITY_TOL', 0.0)
    plan = {'carry_local_q': {b: [1.0, 0.0, 0.0, 0.0] for b in ARM}}
    args = (PROFILE, ROLES, PARENTS, plan, PROPS, {'l': 1e3, 'r': 1e3}, 1.0, None)
    ops = _SwingOps(frames)
    rec, model = run.arm_swing_write(ops, '/Game/X', len(frames), *args, whip=False)
    assert not rec['applied'] and rec['whip']['enabled'] is False       # switched off: nothing written
    ops = _SwingOps(frames)
    rec, model = run.arm_swing_write(ops, '/Game/X', len(frames), *args)     # on by default (round 5)
    assert rec['applied'] and rec['whip']['arms']['l']['damped']
    rot = [c for c in ops.calls if c['MOCAP_RETARGET_ACTION'] == 'set_rotations'][0]['ROTATIONS']
    assert set(rot) == {'clavicle_l', 'upperarm_l', 'lowerarm_l', 'hand_l'}
    written = model.frames_at(rec['alpha'], None, model.corr)
    assert run.arm_swing_check(rec, model, PROFILE, ROLES, PARENTS, PROPS, written)['passed']
    assert not run.arm_swing_check(rec, model, PROFILE, ROLES, PARENTS, PROPS, frames)['passed']
    assert run.whip_frames(rec) == {'l': rec['whip']['arms']['l']['damped_frames']}
    seen = []                                                    # the switch is on the command line, on by default
    monkeypatch.setattr(run, 'run', lambda a: seen.append(a) or True)
    run.main(['--fbx', 'f', '--canon', 'c', '--record', 'r'])
    run.main(['--fbx', 'f', '--canon', 'c', '--record', 'r', '--no-damp-whip'])
    assert seen[0].damp_whip is True and seen[1].damp_whip is False


def test_the_motion_check_reports_the_damped_frames_of_the_arm_from_the_clavicle():
    src = bake(back_and_forth())
    pose = mr.pose_globals({x: (T[x], _I3) for x in ORDER}, PARENTS, ORDER)
    model = _model(src)
    mr.damp_whip(model, 1.0, PROPS, DT)
    tgt = model.frames_at(1.0)
    damped = sorted(model.whip['l'], key=int)
    common = (src, tgt, pose, pose, ROLES, ROLES, 5.0)
    arms = tuple('%s->%s' % s for s in mr.SEGMENTS if s[0].startswith(('clavicle', 'upperarm', 'lowerarm')))
    kw = {'reported': arms, 'delta_roles': ['clavicle_l', 'upperarm_l', 'lowerarm_l']}
    assert not mr.motion_check(*common, **kw)['passed']          # the damped frames are off the source on purpose
    out = mr.motion_check(*common, reshaped={'l': damped}, **kw)
    assert out['end_effectors']['upperarm_l']['corrected_max_deg'] > 5.0
    assert all(r['passed'] for r in out['end_effectors'].values())


def test_the_intake_records_the_switch_in_the_retarget_inputs(tmp_path, monkeypatch):
    import mocap_intake as mi
    seen = []
    monkeypatch.setattr(mi, '_editor', lambda: None)
    monkeypatch.setattr(mi, '_retarget', lambda args: seen.append(args) or True)
    ctx = {'batch': 'B1', 'revision': 1, 'bodies': ['A'], 'out_root': str(tmp_path), 'tests_root': str(tmp_path)}
    convert = {'convert': {'paths': {'canon': 'c', 'fbx': 'f', 'record': 'r'}, 'clip': 'walk'}}
    mi.retarget(ctx, convert)                                    # a context without the key: on (round 5)
    on = mi._retarget_inputs(ctx)
    mi.retarget(dict(ctx, damp_whip=False), convert)
    off = mi._retarget_inputs(dict(ctx, damp_whip=False))
    assert seen[0].damp_whip is True and seen[1].damp_whip is False
    assert off['damp_whip'] is False and on['damp_whip'] is True and off != on
    cfg = {'manifest': 'm.json', 'bodies': ['A']}
    assert mi.context('B1', 1, str(tmp_path), str(tmp_path), config=cfg)['damp_whip'] is True
    assert mi.context('B1', 1, str(tmp_path), str(tmp_path), config=cfg,
                      damp_whip=False)['damp_whip'] is False
    monkeypatch.setattr(mi, 'operate', lambda *a, **k: seen.append(k) or (0, []))
    mi.main(['B1', '1'])
    mi.main(['B1', '1', '--no-damp-whip'])
    assert seen[2]['damp_whip'] is True and seen[3]['damp_whip'] is False


def test_the_stage_damps_to_the_authored_typical_run_and_the_row_reports_against_the_authored_maximum():
    """Round 5 (\"could use a little more damping even\"): the stage damps every run over WHIP_DAMP_RUN (1: the run of
    nearly every authored prop track that reverses fast at all); the report row keeps PROP_WHIP_LIMIT (3, the authored
    maximum)."""
    import inspect
    assert mr.WHIP_DAMP_RUN == 1 < mr.PROP_WHIP_LIMIT == 3
    assert inspect.signature(mr.damp_whip).parameters['limit'].default == mr.WHIP_DAMP_RUN
    assert inspect.signature(mr.prop_whip).parameters['limit'].default == mr.PROP_WHIP_LIMIT
    runs = [{'_runs': [[(0, 10), (10, 20)]]}]                     # one run of 2 reversals: over the stage's limit
    assert mr.whip_spans(runs, mr.WHIP_DAMP_RUN, 120.0) == [(10, 20)]
    assert mr.whip_spans(runs, mr.PROP_WHIP_LIMIT, 120.0) == []
