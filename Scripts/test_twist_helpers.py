"""Twist helpers (twist_helpers.py): discovery, the intake fit and what it declines, the rule on a take, the run's
stage (write, check, take-back, report-only cap row) through the paths the run itself calls, and the intake's guard."""
import json
import math
from types import SimpleNamespace

import pytest

import acclaim as ac
import twist_helpers as th

PARENTS = {'root': None, 'spine': 'root', 'clav_r': 'spine', 'ua_r': 'clav_r', 'la_r': 'ua_r', 'hand_r': 'la_r',
           'tw_r': 'ua_r', 'tw2_r': 'tw_r', 'pouch_r': 'ua_r', 'ftw_r': 'la_r', 'strap_r': 'tw_r', 'far_r': 'ua_r'}
ROLES = {'clavicle_r': 'clav_r', 'upperarm_r': 'ua_r', 'lowerarm_r': 'la_r', 'hand_r': 'hand_r'}
I3 = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
ORDER = ['root', 'spine', 'clav_r', 'ua_r', 'la_r', 'hand_r', 'tw_r', 'tw2_r', 'pouch_r', 'ftw_r', 'strap_r', 'far_r']


def rot(axis, deg):
    return th._axis_angle(axis, math.radians(deg))


LA_T = [3.0, 4.0, 24.0]                 # the upper arm's long axis is not one of its frame's axes
A = th._unit(LA_T)
BIND = rot([1.0, 2.0, 3.0], 40.0)       # nor is the helper's basis the parent's
BIND2 = rot([-2.0, 1.0, 0.5], 25.0)
PERP = th._unit([A[1], -A[0], 0.0])


def ref_local():
    t_tw = [0.3 * c for c in LA_T]
    t_tw2 = ac.mat_vec(ac.transpose(BIND), [0.3 * c for c in LA_T])       # along the axis, in tw's frame
    return {'root': ([0.0, 0.0, 0.0], I3), 'spine': ([0.0, 0.0, 100.0], I3),
            'clav_r': ([0.0, 5.0, 20.0], rot([0, 0, 1], 10.0)), 'ua_r': ([0.0, 12.0, 0.0], rot([0, 1, 0], 17.0)),
            'la_r': (LA_T, rot([1, 0, 0], 15.0)), 'hand_r': ([0.0, 0.0, 20.0], I3),
            'tw_r': (t_tw, BIND), 'tw2_r': (t_tw2, BIND2), 'pouch_r': ([6.0, 0.0, 2.0], I3),
            'ftw_r': ([0.0, 0.0, 10.0], rot([0, 0, 1], 5.0)),
            'strap_r': (ac.mat_vec(ac.transpose(BIND), [8.0 * c for c in PERP]), I3),       # off the axis
            'far_r': ([1.03 * c for c in LA_T], I3)}                                         # past the elbow


def ua_local(t, swing=0.0, k=0):
    return ac.mat_mul(ref_local()['ua_r'][1], ac.mat_mul(rot(PERP, swing * math.sin(k)), rot(A, t)))


def parent_locals(thetas, swing=0.2):
    return {str(k): ua_local(t, swing, k) for k, t in enumerate(thetas)}


def _twist_deg(r):
    return math.degrees(th.twist_rad(r, A))


def _same_angle(a, b, tol=1e-6):
    return abs(((a - b + 180.0) % 360.0) - 180.0) < tol


ENTRIES = [{'bone': 'tw_r', 'parent': 'ua_r', 'axis_bone': 'la_r', 'path': ['tw_r'], 'retain': 0.35},
           {'bone': 'tw2_r', 'parent': 'ua_r', 'axis_bone': 'la_r', 'path': ['tw_r', 'tw2_r'], 'retain': 0.7}]


def _played(thetas, tw_by_frame=None):
    """locals_ for helper_plan: the parent as played, and the intermediate tw_r as played (its reference by default)."""
    loc = parent_locals(thetas)
    tw = {k: (tw_by_frame or {}).get(k, BIND) for k in loc}
    return {'ua_r': loc, 'tw_r': tw}


# --- the rule ---------------------------------------------------------------------------------------------------------

def test_a_helper_keeps_its_share_of_the_parents_roll_past_half_a_turn_and_in_series():
    """Twist since the reference about the parent's axis is retain x theta on every frame, theta unwrapped past 180;
    a helper hanging from a keyed helper is solved against the corrected one; neither basis is the parent's."""
    thetas = [20.0 * k for k in range(14)]                  # 0 .. 260 deg: through half a turn
    loc = _played(thetas)
    plan, targets, rec = th.helper_plan([dict(e) for e in ENTRIES[::-1]], PARENTS, ref_local(), loc)
    rest = ref_local()['ua_r'][1]
    for k, t in enumerate(thetas):
        L = loc['ua_r'][str(k)]
        h1 = ac.matrix_from_quat(plan['tw_r'][str(k)])
        h2 = ac.matrix_from_quat(plan['tw2_r'][str(k)])
        since1 = ac.mat_mul(ac.transpose(rest), ac.mat_mul(L, ac.mat_mul(h1, ac.transpose(BIND))))
        bind2 = ac.mat_mul(BIND, BIND2)
        since2 = ac.mat_mul(ac.transpose(rest), ac.mat_mul(L, ac.mat_mul(ac.mat_mul(h1, h2), ac.transpose(bind2))))
        assert _same_angle(_twist_deg(since1), 0.35 * t), (k, _twist_deg(since1), 0.35 * t)
        assert _same_angle(_twist_deg(since2), 0.7 * t), (k, _twist_deg(since2), 0.7 * t)
        assert th.swing_deg(ac.mat_mul(h1, ac.transpose(BIND)), A) < 1e-6
        assert th._angle_deg(ac.mat_mul(ac.mat_mul(h1, h2), ac.transpose(targets['tw2_r'][str(k)]))) < 1e-6
    assert rec['tw_r']['retain'] == 0.35 and abs(rec['tw_r']['roll_range_deg'] - 260.0) < 1e-6
    assert abs(rec['tw_r']['max_step_deg'] - 0.65 * 20.0) < 1e-4


def test_an_animated_unkeyed_intermediate_is_read_off_the_bake_and_the_check_sees_a_wrong_one():
    """tw2_r keyed, tw_r between it and the upper arm NOT keyed but animated by the bake: the plan composes through
    tw_r as played, so tw2_r lands on its target in the upper arm's frame. Planned as if tw_r sat at its reference
    (the old assumption), tw2_r's own local reads back exactly yet the composed rotation misses: the parent-frame
    check fails it."""
    thetas = [-40.0 + 8.0 * k for k in range(11)]
    moving = {str(k): ac.mat_mul(rot(A, 3.0 * k), BIND) for k in range(11)}
    entry = [ENTRIES[1]]
    good, targets, _ = th.helper_plan(entry, PARENTS, ref_local(), _played(thetas, moving))
    stale, _, _ = th.helper_plan(entry, PARENTS, ref_local(), _played(thetas))      # tw_r assumed at reference

    def after(plan):
        out = {}
        for k in plan['tw2_r']:
            P = ac.mat_mul(parent_locals(thetas)[k], I3)        # the parent's frame as component (enough here)
            H = ac.mat_mul(P, ac.mat_mul(moving[k], ac.matrix_from_quat(plan['tw2_r'][k])))
            out[k] = {'ua_r': ([0, 0, 0], P), 'tw2_r': ([0, 0, 0], H)}
        return out
    assert th.landed_worst(targets, after(good), entry)[0] < 1e-4
    assert th.landed_worst(targets, after(stale), entry)[0] > 5.0


def test_a_near_identity_key_is_planned_as_the_engine_stores_it_and_lands_within_the_band():
    """Frame 0 plans a local whose half-angle sine is 9.34e-5 (0.0107 deg, under the engine's 1e-4 identity snap): the
    plan holds the identity, the target is rebuilt from it, so the re-sampled bake lands within the band. Unsnapped
    the target sits 0.0107 deg from what plays (the failure). Every other key is bit for bit the unsnapped one."""
    import mocap_retarget as mr
    d = 2.0 * math.asin(9.34e-5)
    ref = ref_local()
    ref['tw_r'] = ([0.3 * c for c in LA_T], rot(A, math.degrees(d)))
    thetas = [0.0, 20.0, 40.0]
    entry = [ENTRIES[0]]
    plan, targets, rec = th.helper_plan(entry, PARENTS, ref, _played(thetas))
    assert plan['tw_r']['0'] == [1.0, 0.0, 0.0, 0.0] and mr.engine_keys(plan) == plan
    assert abs(rec['tw_r']['max_snap_deg'] - math.degrees(d)) < 1e-6
    raw = ac.quat_from_matrix(ref['tw_r'][1])
    assert th._angle_deg(ac.mat_mul(ac.matrix_from_quat(raw), ac.transpose(ac.matrix_from_quat(plan['tw_r']['0'])))) > 0.01
    played = {k: {'ua_r': ([0, 0, 0], I3), 'tw_r': ([0, 0, 0], ac.matrix_from_quat(q))} for k, q in plan['tw_r'].items()}
    assert th.landed_worst(targets, played, entry)[0] < 1e-6
    for k in ('1', '2'):
        assert plan['tw_r'][k] == ac.quat_from_matrix(ac.mat_mul(ac.transpose(I3), targets['tw_r'][k]))
        assert rec['tw_r']['max_snap_deg'] > 0


def test_retain_one_rides_and_retain_zero_holds_against_the_parents_parent():
    thetas = [-60.0 + 7.0 * k for k in range(18)]
    loc = _played(thetas)
    loc['ua_r'] = parent_locals(thetas, swing=0.0)
    plan, _, _ = th.helper_plan([dict(ENTRIES[0], retain=1.0)], PARENTS, ref_local(), loc)
    for k in plan['tw_r']:
        assert th._angle_deg(ac.mat_mul(ac.matrix_from_quat(plan['tw_r'][k]), ac.transpose(BIND))) < 1e-6
    plan, _, _ = th.helper_plan([dict(ENTRIES[0], retain=0.0)], PARENTS, ref_local(), loc)
    rest = ref_local()['ua_r'][1]
    for k in plan['tw_r']:
        comp = ac.mat_mul(loc['ua_r'][k], ac.matrix_from_quat(plan['tw_r'][k]))
        assert th._angle_deg(ac.mat_mul(comp, ac.transpose(ac.mat_mul(rest, BIND)))) < 1e-6


@pytest.mark.parametrize('thetas,word', [
    ([30.0 * k for k in range(13)], 'rolls over'),                         # 0 .. 360: a full turn
    ([170.0 + 2.0 * k for k in range(6)], 'near the half-turn cut'),        # winding ambiguous from the first frame
])
def test_a_take_whose_roll_cannot_be_trusted_is_not_keyed(thetas, word):
    plan, _, rec = th.helper_plan([ENTRIES[0]], PARENTS, ref_local(), _played(thetas))
    assert plan == {} and word in rec['tw_r']['refused'], rec


def test_a_loop_that_comes_home_with_a_net_half_turn_is_refused():
    th_ = [0.0, -60.0, -120.0, -180.0, -240.0, -200.0, -180.0]     # ends 180 from where it started, same pose? no
    assert th.winding_problem([math.radians(v) for v in th_], ua_local(0.0), ua_local(-180.0)) is None
    loop = [math.radians(v) for v in (0.0, 70.0, 140.0, 200.0, 260.0)]
    why = th.winding_problem(loop + [math.radians(360.0)], ua_local(0.0), ua_local(360.0))
    assert why and ('loop' in why or 'rolls over' in why)
    half = [math.radians(v) for v in (0.0, 50.0, 100.0, 150.0, 200.0)]
    assert 'loop' in th.winding_problem(half, I3, I3)              # same pose, net 200: the seam a helper would show


def test_the_swing_conditioning_refuses_a_parent_turned_end_over_end():
    thetas = [0.0, 5.0, 10.0]
    loc = _played(thetas)
    loc['ua_r']['1'] = ac.mat_mul(ref_local()['ua_r'][1], rot(PERP, 170.0))
    _, _, rec = th.helper_plan([ENTRIES[0]], PARENTS, ref_local(), loc)
    assert 'ill-conditioned' in rec['tw_r']['refused']


def test_only_fitted_upper_arm_helpers_are_keyed():
    assert th.keyed_entries({}, ROLES) == []
    prof = {'twist_helpers': [dict(ENTRIES[0]), dict(ENTRIES[1], retain=None, declined='weak: r 0.2'),
                              {'bone': 'ftw_r', 'parent': 'la_r', 'axis_bone': 'hand_r', 'retain': 0.5}]}
    assert [e['bone'] for e in th.keyed_entries(prof, ROLES)] == ['tw_r']
    assert th.sample_bones([ENTRIES[1]], PARENTS) == ['clav_r', 'tw2_r', 'tw_r', 'ua_r']     # the intermediate too
    assert th.check_bones(ENTRIES, PARENTS) == ['tw2_r', 'tw_r', 'ua_r']


# --- discovery ----------------------------------------------------------------------------------------------------------

def test_candidates_lie_along_their_arm_bone_off_the_chain_through_every_bone_between():
    got = th.candidates(ROLES, PARENTS, ref_local())
    assert [(c['bone'], c['parent'], c['path']) for c in got] == [
        ('tw2_r', 'ua_r', ['tw_r', 'tw2_r']), ('tw_r', 'ua_r', ['tw_r']), ('ftw_r', 'la_r', ['ftw_r'])]
    # not: the pouch (off the axis), the strap under the helper (off the axis), a bone past the elbow
    assert th.pool(ROLES, PARENTS)['ua_r'] == ['far_r', 'pouch_r', 'strap_r', 'tw2_r', 'tw_r']
    assert th.skipped_arms(ROLES, PARENTS) == []
    assert th.skipped_arms(ROLES, dict(PARENTS, la_r='tw_r')) == [('ua_r', 'la_r')]


def test_a_helper_hosting_a_part_is_declined():
    doc = {'chains': [{'root': 'strap_r', 'bones': ['strap_r']}]}
    assert th.hosted('tw_r', PARENTS, doc) == ['strap_r'] and th.hosted('tw2_r', PARENTS, doc) == []
    sampled = _sampled([_clip(-0.5, phase=s) for s in range(4)])
    got = {e['bone']: e for e in th.fit_all(sampled, ROLES, PARENTS, doc)}
    assert got['tw_r']['retain'] is None and got['tw_r']['declined'].startswith(th.DECLINE_HOSTS)


# --- the fit ------------------------------------------------------------------------------------------------------------

def _clip(slope, n=24, amp=40.0, phase=0, noise=0.0, swing=0.0, intercept=0.0, static=None, tracks=None,
          forearm=None, seed=3, path=None, additive='AdditiveAnimationType.AAT_NONE', skeleton='S'):
    """One clip as the sampler records it: the upper arm rolling by amp (or held at `static`), the helper twisting
    slope x roll (+ intercept, noise, swing), the forearm and hand still unless `forearm` (deg per sample index)."""
    import random
    rnd = random.Random(seed + phase)
    frames = []
    for i in range(n + 1):
        t = static if static is not None else amp * math.sin(2 * math.pi * i / n + phase)
        y = slope * t + intercept + rnd.gauss(0.0, noise)
        fa = forearm(i, t) if forearm else 0.0
        if forearm:
            y = slope * fa + intercept
        H = ac.mat_mul(rot(PERP, swing * math.sin(3 * i + phase)), ac.mat_mul(rot(A, y), BIND))
        LA = ac.mat_mul(ref_local()['la_r'][1], rot([0, 0, 1], fa))
        frames.append({'ua_r': ac.quat_from_matrix(ua_local(t)), 'tw_r': ac.quat_from_matrix(H),
                       'clav_r': ac.quat_from_matrix(ref_local()['clav_r'][1]), 'la_r': ac.quat_from_matrix(LA),
                       'hand_r': ac.quat_from_matrix(I3)})
    bones = ['ua_r', 'tw_r', 'clav_r', 'la_r', 'hand_r']
    tr = {b: True for b in bones}
    tr.update(tracks or {})
    return {'path': path or '/Game/S%d' % phase, 'skeleton': skeleton, 'additive': additive, 'tracks': tr,
            'in_pose': {b: True for b in bones}, 'frames': frames, 'retarget_source': 'None'}


def _sampled(clips):
    return {'skeleton': 'S', 'parents': PARENTS, 'roles': ROLES, 'sequences': clips,
            'ref_local': {b: {'t': list(t), 'q': ac.quat_from_matrix(r)} for b, (t, r) in ref_local().items()}}


CAND = {'bone': 'tw_r', 'parent': 'ua_r', 'axis_bone': 'la_r', 'path': ['tw_r'], 'side': 'r'}


def _fit(clips):
    ref = {b: (t, r) for b, (t, r) in ref_local().items()}
    return th.fit_helper(CAND, _sampled(clips), PARENTS, ref, ROLES)


def test_the_fit_reads_the_share_off_the_characters_own_clips():
    got = _fit([_clip(-0.55, noise=0.3, phase=s) for s in range(4)])
    assert got['retain'] is not None and abs(got['retain'] - 0.45) < 0.02, got
    f = got['fit']
    assert f['method'] == 'within_clip_line' and f['r'] < -0.99 and f['driver'] == 'parent'
    assert f['clips_with_tracks'] == 4 and f['clips_excited'] == 4 and None not in f['fold_slopes']
    # outliers (a few frames of a clip doing something else) do not move it
    clips = [_clip(-0.55, phase=s) for s in range(4)]
    for fr in clips[0]['frames'][:3]:
        fr['tw_r'] = ac.quat_from_matrix(ac.mat_mul(rot(A, 30.0), ac.matrix_from_quat(fr['tw_r'])))
    assert abs(_fit(clips)['retain'] - 0.45) < 0.01


def test_a_helper_track_missing_from_the_clips_is_no_evidence_even_with_the_arm_rolling():
    """The engine evaluates a missing track at the reference pose: 25 'stationary' samples per clip. That is not a
    share of 1; it is no entry."""
    clips = [_clip(0.0, phase=s, tracks={'tw_r': False}) for s in range(5)]
    got = _fit(clips)
    assert got['retain'] is None and got['declined'].startswith(th.DECLINE_EVIDENCE)
    assert got['fit']['clips_skipped'] == {'no_helper_track': 5}


def test_a_helper_keyed_still_at_its_bind_rides_without_a_key_and_one_held_off_its_bind_is_an_offset():
    rides = _fit([_clip(0.0, phase=s) for s in range(4)])
    assert rides['retain'] is None and rides['declined'].startswith(th.DECLINE_RIDES)
    off = _fit([_clip(0.0, intercept=30.0, phase=s) for s in range(4)])
    assert off['retain'] is None and off['declined'].startswith(th.DECLINE_INTERCEPT)


def test_two_still_clips_at_different_poses_do_not_make_a_line():
    clips = [_clip(-0.5, static=0.0, path='/Game/A'), _clip(-0.5, static=40.0, path='/Game/B'),
             _clip(-0.5, static=20.0, path='/Game/C')]
    got = _fit(clips)
    assert got['retain'] is None and got['declined'].startswith(th.DECLINE_ROLL), got


def test_a_helper_the_forearm_drives_is_undetermined_not_fitted_to_the_upper_arm():
    """The helper follows the forearm's twist; in these clips the upper arm's roll moves with it, but not as
    closely: the parent's roll does not clearly win, so no entry is keyed."""
    def forearm(i, t):
        return 0.9 * t + 6.0 * math.sin(7.3 * i)
    got = _fit([_clip(-0.5, phase=s, forearm=forearm) for s in range(4)])
    assert got['retain'] is None and got['declined'].startswith(th.DECLINE_DRIVER), got
    assert got['fit']['driver'] == 'undetermined' and abs(got['fit']['driver_r']['forearm']) > 0.99


def test_clips_that_disagree_are_unstable():
    clips = [_clip(-0.15 if s % 2 == 0 else -0.85, amp=50.0 - 2.0 * s, phase=s) for s in range(6)]
    got = _fit(clips)
    assert got['retain'] is None and got['declined'].startswith(th.DECLINE_UNSTABLE), got
    assert got['fit']['fold_slopes'] == [-0.15, -0.85]


@pytest.mark.parametrize('kw,word', [
    ({'amp': 5.0}, th.DECLINE_ROLL),
    ({'noise': 15.0}, th.DECLINE_WEAK),
    ({'swing': 12.0}, th.DECLINE_SWING),
    ({'intercept': 12.0}, th.DECLINE_INTERCEPT),
    ({'slope': -1.6}, th.DECLINE_RANGE),
])
def test_the_fit_declines_what_the_clips_cannot_say(kw, word):
    kw = dict({'slope': -0.5}, **kw)
    got = _fit([_clip(phase=s, **kw) for s in range(4)])
    assert got['retain'] is None and got['declined'].startswith(word), got


def test_additive_foreign_and_ambiguous_clips_are_set_aside_and_recorded():
    clips = [_clip(-0.5, phase=s) for s in range(4)]
    clips.append(dict(_clip(-0.9, phase=9), additive='AdditiveAnimationType.AAT_LOCAL_SPACE_BASE',
                      ref_pose_seq='/Game/Base'))
    clips.append(_clip(-0.9, phase=10, skeleton='Other'))
    clips.append(_clip(-0.5, amp=3.0, phase=11, path='/Game/Wound'))
    for fr in clips[-1]['frames']:            # start the roll near the half-turn cut
        fr['ua_r'] = ac.quat_from_matrix(ac.mat_mul(ac.matrix_from_quat(fr['ua_r']), rot(A, 175.0)))
    got = _fit(clips)
    assert abs(got['retain'] - 0.5) < 0.01, got
    f = got['fit']
    assert f['clips_skipped'] == {'additive': 1, 'skeleton': 1}
    assert f['additive_bases'][0][2] == '/Game/Base' and f['ambiguous_clips'][0][0] == '/Game/Wound'


def test_fit_all_takes_the_samplers_output():
    got = th.fit_all(_sampled([_clip(-0.5, phase=s) for s in range(4)]), ROLES, PARENTS, {})
    by = {e['bone']: e for e in got}
    assert sorted(by) == ['ftw_r', 'tw2_r', 'tw_r']
    assert abs(by['tw_r']['retain'] - 0.5) < 0.01 and by['tw_r']['path'] == ['tw_r']
    assert by['ftw_r']['retain'] is None and by['tw2_r']['retain'] is None       # their tracks are not in the clips


def test_a_fitted_relation_that_changes_is_named():
    old = {'twist_helpers': [dict(ENTRIES[0]), dict(ENTRIES[1], retain=None)]}
    assert th.helper_changes(old, old) == []
    assert th.helper_changes(old, {'twist_helpers': [dict(ENTRIES[0], retain=0.37)]}) == []       # within tolerance
    for new in ({}, {'twist_helpers': [dict(ENTRIES[0], retain=None, declined='weak')]},
                {'twist_helpers': [dict(ENTRIES[0], retain=1.0)]},
                {'twist_helpers': [dict(ENTRIES[0], parent='clav_r')]},
                {'twist_helpers': [dict(ENTRIES[0], axis_bone='hand_r')]}):
        assert [c['bone'] for c in th.helper_changes(old, new)] == ['tw_r'], new
    assert th.lost_helpers(None, old) == [] and th.lost_helpers({}, old) == []


# --- the intake ---------------------------------------------------------------------------------------------------------

def _intake(tmp_path, monkeypatch, new_entries):
    import hero_intake
    doc = {'status': 'rejected', 'reasons': [], 'secondary': {'parts': []}, 'chains': []}
    monkeypatch.setattr(hero_intake, 'PROFILES', str(tmp_path))
    monkeypatch.setattr(hero_intake, 'FACTS', str(tmp_path / 'facts'))
    monkeypatch.setattr(hero_intake.core, 'profile', lambda rig, facts, graphs, overrides: dict(
        doc, rig=rig, overrides=overrides, override_count=len(overrides),
        **({'twist_helpers': [dict(e) for e in new_entries]} if new_entries is not None else {})))
    monkeypatch.setattr(hero_intake.core, 'parts_change', lambda old, new: {'added': [], 'removed': []})

    class Client:
        def run_file(self, path, **env):
            with open(env['HIG_OUT'], 'w') as f:
                json.dump({'skeletal_meshes': [], 'anim_blueprints': []}, f)
    return hero_intake, Client(), dict(doc, rig='Pack', overrides={}, override_count=0)


def test_re_intake_refuses_a_changed_twist_relation_unless_accepted_and_records_the_decision(tmp_path, monkeypatch,
                                                                                             capsys):
    path = tmp_path / 'Pack.json'
    hi, client, base = _intake(tmp_path, monkeypatch, [dict(ENTRIES[0], retain=1.0)])
    path.write_text(json.dumps(dict(base, twist_helpers=[dict(ENTRIES[0])])))
    before = path.read_text()
    assert hi.intake('/Game/Pack', client)[1] == 'refused'
    assert path.read_text() == before
    out = capsys.readouterr().out
    assert 'HERO_INTAKE_TWIST_CHANGE' in out and '--accept-twist' in out
    assert hi.intake('/Game/Pack', client, accept_twist=True)[1] == 'changed'
    got = json.loads(path.read_text())['twist_helpers'][0]
    assert got['retain'] == 1.0 and got['accepted_change'] == {
        'was': {'parent': 'ua_r', 'axis_bone': 'la_r', 'path': ['tw_r'], 'retain': 0.35}, 'flag': '--accept-twist'}
    # the decision stays while the relation holds, and the next re-intake is not refused
    assert hi.intake('/Game/Pack', client)[1] == 'unchanged'
    # a dropped helper, accepted, stays recorded
    hi, client, _ = _intake(tmp_path, monkeypatch, [])
    assert hi.intake('/Game/Pack', client)[1] == 'refused'
    assert hi.intake('/Game/Pack', client, accept_twist=True)[1] == 'changed'
    kept = json.loads(path.read_text())['twist_helpers']
    assert kept[0]['bone'] == 'tw_r' and kept[0]['retain'] is None and kept[0]['accepted_change']['was']['retain'] == 1.0
    assert hi.intake('/Game/Pack', client)[1] == 'unchanged'
    # nothing fitted to lose: no question asked
    path.write_text(json.dumps(dict(base, twist_helpers=[dict(ENTRIES[0], retain=None)])))
    assert hi.intake('/Game/Pack', client)[1] == 'changed'


def test_intake_samples_with_the_mesh_and_roles_and_fits(tmp_path, monkeypatch):
    import hero_intake
    calls = []

    class Client:
        def run_file(self, path, **env):
            calls.append(env)
            with open(env['HIT_OUT'], 'w') as f:
                json.dump(_sampled([_clip(-0.5, phase=s) for s in range(4)]), f)
    monkeypatch.setattr(hero_intake, 'FACTS', str(tmp_path))
    doc = {'roles': ROLES}
    mesh = {'path': '/Game/P/SK', 'skeleton': '/Game/P/S', 'hierarchy': {'parents': PARENTS}}
    hero_intake.twist_fit('/Game/P', Client(), doc, mesh, 'P')
    assert calls[0]['HIT_ROOT'] == '/Game/P' and calls[0]['HIT_MESH'] == '/Game/P/SK'
    assert calls[0]['HIT_ROLES'] == ROLES
    assert abs({e['bone']: e for e in doc['twist_helpers']}['tw_r']['retain'] - 0.5) < 0.01
    calls.clear()
    bare = {'roles': {'upperarm_r': 'ua', 'lowerarm_r': 'la'}}
    hero_intake.twist_fit('/Game/P', Client(), bare, {'path': 'M', 'skeleton': 'S', 'hierarchy': {'parents': {
        'ua': None, 'la': 'ua'}}}, 'P')
    assert calls == [] and 'twist_helpers' not in bare                             # no helper: no call, no entry


# --- the run's stage ----------------------------------------------------------------------------------------------------

class _Bake:
    """A bake in the editor, as the run's ops see it: bones with tracks play their keys (or the reference), a bone
    with no track plays its reference and takes keys only when the write asks to add its track (ADD_TRACKS), exactly
    like editor_set_rotations; read-back compares what plays with what was asked."""

    def __init__(self, thetas, tracked=('root', 'spine', 'clav_r', 'ua_r', 'la_r', 'hand_r'), tw_play=None,
                 mangle=None):
        self.n = len(thetas)
        self.tracks = set(tracked)
        self.keys = {'ua_r': {k: ac.quat_from_matrix(ua_local(t, 0.2, k)) for k, t in enumerate(thetas)}}
        if tw_play:
            self.tracks.add('tw_r')
            self.keys['tw_r'] = {k: ac.quat_from_matrix(tw_play(k)) for k in range(self.n)}
        self.calls, self.mangle = [], mangle

    def local(self, b, k):
        if b in self.tracks and k in self.keys.get(b, {}):
            return ac.matrix_from_quat(self.keys[b][k])
        return ref_local()[b][1]

    def pose(self, k):
        out = {}
        for b in ORDER:
            t, _ = ref_local()[b]
            r = self.local(b, k)
            p = PARENTS[b]
            out[b] = (list(t), r) if p is None else (
                [out[p][0][i] + v for i, v in enumerate(ac.mat_vec(out[p][1], t))], ac.mat_mul(out[p][1], r))
        return out

    def run_file(self, path, timeout=None, **cfg):
        self.calls.append(cfg)
        act = cfg['MOCAP_RETARGET_ACTION']
        if act == 'sample':
            return {'frames': self.n - 1, 'length_s': 1.0,
                    'samples': {str(k): {b: {'t': self.pose(k)[b][0], 'q': ac.quat_from_matrix(self.pose(k)[b][1])}
                                         for b in cfg['BONES']} for k in cfg['FRAMES']}}
        if act == 'set_rotations':
            self.tracks |= set(cfg.get('ADD_TRACKS') or ())
            keys = cfg['ROTATIONS'] if self.mangle is None else self.mangle(cfg['ROTATIONS'])
            for b, by in keys.items():
                if b in self.tracks:
                    self.keys.setdefault(b, {}).update({int(k): q for k, q in by.items()})
            worst = 0.0
            for b, by in cfg['ROTATIONS'].items():
                for k, q in by.items():
                    got = ac.quat_from_matrix(self.local(b, int(k)))
                    worst = max(worst, 2 * math.degrees(math.acos(min(1.0, abs(sum(x * y for x, y in zip(got, q)))))))
            return {'readback_worst_deg': worst}
        raise AssertionError(cfg)


def _stage(bake, profile, monkeypatch, mesh_path=None):
    import mocap_retarget_run as run
    monkeypatch.setattr(run, 'intake_mesh_path', lambda body: mesh_path or '/no/such/mesh.json')
    return run.twist_helper_stage(bake, '/Game/X', bake.n, 'P', profile, ROLES, PARENTS, ref_local(), 1.0 / 30)


THETAS = [-50.0 + 9.0 * k for k in range(12)]


def test_the_stage_keys_only_fitted_upper_arm_helpers_adding_their_tracks_and_checks_them(monkeypatch):
    prof = {'twist_helpers': ENTRIES + [{'bone': 'ftw_r', 'parent': 'la_r', 'axis_bone': 'hand_r', 'retain': 0.5}]}
    bake = _Bake(THETAS)
    rec = _stage(bake, prof, monkeypatch)
    assert rec['passed'] and rec['applied'], rec
    writes = [c for c in bake.calls if c['MOCAP_RETARGET_ACTION'] == 'set_rotations']
    assert len(writes) == 1 and set(writes[0]['ROTATIONS']) == {'tw_r', 'tw2_r'}           # the forearm's not keyed
    assert writes[0]['ADD_TRACKS'] == ['tw2_r', 'tw_r'] and rec['keys_written']['tw_r'] == 12
    assert rec['helpers']['tw_r']['retain'] == 0.35 and rec['landed_worst']['deg'] < 1e-4
    assert rec['cap'] == {'reason': 'no intake mesh dump at /no/such/mesh.json'}


def test_without_the_track_request_the_keys_do_not_land_and_are_taken_back(monkeypatch):
    """The fake bake keys a bone only when it has a track: drop ADD_TRACKS and the helper keys silently do nothing;
    the read-back sees it, the run fails, and the helpers' pre-write locals are written back."""
    bake = _Bake(THETAS)
    orig = bake.run_file

    def no_add(path, timeout=None, **cfg):
        cfg.pop('ADD_TRACKS', None)
        return orig(path, timeout, **cfg)
    bake.run_file = no_add
    rec = _stage(bake, {'twist_helpers': [ENTRIES[0]]}, monkeypatch)
    assert not rec['passed'] and 'read back' in rec['problems'][0] and 'restored' in rec


@pytest.mark.parametrize('mangle', [
    lambda p: {b: {str(11 - int(k)): q for k, q in by.items()} for b, by in p.items()},           # reversed frames
    lambda p: dict(p, tw_r=p['tw2_r'], tw2_r=p['tw_r']),                                         # swapped bones
])
def test_a_write_that_lands_wrong_fails_and_is_taken_back(monkeypatch, mangle):
    bake = _Bake(THETAS)
    first = {'n': 0}

    def once(p):
        first['n'] += 1
        return mangle(p) if first['n'] == 1 else p
    bake.mangle = once
    before = {k: ac.quat_from_matrix(bake.local('tw_r', k)) for k in range(bake.n)}
    rec = _stage(bake, {'twist_helpers': ENTRIES}, monkeypatch)
    assert not rec['passed'] and rec['restored']['error'] is None, rec
    for k in range(bake.n):          # the saved bake plays the helper as before the write
        assert th._angle_deg(ac.mat_mul(bake.local('tw_r', k), ac.transpose(ac.matrix_from_quat(before[k])))) < 1e-6


def test_an_animated_unfitted_intermediate_passes_on_the_real_stage(monkeypatch):
    bake = _Bake(THETAS, tw_play=lambda k: ac.mat_mul(rot(A, 4.0 * k), BIND))
    rec = _stage(bake, {'twist_helpers': [ENTRIES[1]]}, monkeypatch)
    assert rec['passed'], rec
    assert 'tw_r' not in [b for c in bake.calls if c['MOCAP_RETARGET_ACTION'] == 'set_rotations'
                          for b in c['ROTATIONS']]


def test_a_legacy_profile_makes_no_editor_call_and_reads_no_mesh(monkeypatch):
    import mocap_retarget_run as run

    def boom(body):
        raise AssertionError('the mesh dump is read for a body with no fitted entry')
    monkeypatch.setattr(run, 'intake_mesh_path', boom)
    for prof in ({}, {'twist_helpers': []}, {'twist_helpers': [dict(ENTRIES[0], retain=None, declined='thin')]},
                 {'twist_helpers': [{'bone': 'ftw_r', 'parent': 'la_r', 'axis_bone': 'hand_r', 'retain': 0.5}]}):
        bake = _Bake(THETAS)
        rec = run.twist_helper_stage(bake, '/Game/X', bake.n, 'P', prof, ROLES, PARENTS, ref_local(), 1.0 / 30)
        assert bake.calls == [] and not rec['applied'] and rec['passed'] and run.twist_report_lines('P', rec) == []


def test_set_rotations_enumerates_or_adds_tracks_only_when_asked():
    import mocap_retarget as mr
    added, keyed, listed = [], [], []
    ident = SimpleNamespace(w=1.0, x=0.0, y=0.0, z=0.0)
    xf = SimpleNamespace(translation=SimpleNamespace(x=0.0, y=0.0, z=0.0), rotation=ident, scale3d=1.0)
    ctrl = SimpleNamespace(open_bracket=lambda *a: None, close_bracket=lambda *a: None,
                           add_bone_curve=lambda name, flag: added.append(str(name)),
                           set_bone_track_keys=lambda name, t, r, s, flag: keyed.append(str(name)) or True)
    seq = SimpleNamespace(controller=ctrl, get_path_name=lambda: '/Game/X.X')
    fake = SimpleNamespace(
        load_asset=lambda p: seq, Text=str, Name=str, AnimPoseEvaluationOptions=lambda: None,
        Quat=lambda x, y, z, w: SimpleNamespace(x=x, y=y, z=z, w=w),
        AnimPoseExtensions=SimpleNamespace(get_anim_pose_at_frame=lambda *a: None, get_bone_pose=lambda *a: xf),
        AnimPoseSpaces=SimpleNamespace(LOCAL='local', WORLD='world'),
        AnimationLibrary=SimpleNamespace(get_num_frames=lambda s: 1,
                                         get_animation_track_names=lambda s: listed.append(1) or ['ua_r']),
        EditorAssetLibrary=SimpleNamespace(save_asset=lambda p, only_if_is_dirty=False: True))
    keys = {'ua_r': {'0': [1.0, 0.0, 0.0, 0.0]}, 'tw_r': {'0': [1.0, 0.0, 0.0, 0.0]}}
    out = mr.editor_set_rotations(fake, '/Game/X', keys)
    assert 'error' not in out and added == [] and listed == []           # an ordinary write: track set untouched
    out = mr.editor_set_rotations(fake, '/Game/X', keys, add_tracks=['tw_r'])
    assert 'error' not in out and added == ['tw_r'] and listed == [1]
    assert 'error' in mr.editor_set_rotations(fake, '/Game/X', keys, add_tracks=['nope'])


# --- the report-only cap row ------------------------------------------------------------------------------------------

def _ring_mesh():
    """A ring of vertices round the upper arm just below the shoulder, all on the helper."""
    ref = ref_local()
    g = {}
    for b in ORDER:
        t, r = ref[b]
        p = PARENTS[b]
        g[b] = (list(t), r) if p is None else (
            [g[p][0][i] + v for i, v in enumerate(ac.mat_vec(g[p][1], t))], ac.mat_mul(g[p][1], r))
    sh = g['ua_r'][0]
    ax = th._unit(ac.mat_vec(g['ua_r'][1], LA_T))
    u = th._unit([ax[1], -ax[0], 0.0])
    v = [ax[1] * u[2] - ax[2] * u[1], ax[2] * u[0] - ax[0] * u[2], ax[0] * u[1] - ax[1] * u[0]]
    pos = [[sh[i] + 2.0 * ax[i] + 4.0 * (math.cos(a) * u[i] + math.sin(a) * v[i]) for i in range(3)]
           for a in [2 * math.pi * j / 12 for j in range(12)]]

    def row(b, use):
        q = ac.quat_from_matrix(g[b][1] if use == 'cs' else ref[b][1])
        t = g[b][0] if use == 'cs' else list(ref[b][0])
        return list(t) + [q[1], q[2], q[3], q[0]]
    return {'bones': ORDER, 'parents': [ORDER.index(PARENTS[b]) if PARENTS[b] else -1 for b in ORDER],
            'ref_cs': [row(b, 'cs') for b in ORDER], 'ref_local': [row(b, 'local') for b in ORDER],
            'sections': [{'pos': pos, 'w': [{'tw_r': 1.0}] * len(pos)}]}


def test_the_cap_row_reads_real_before_and_after_samples_and_cannot_fail_the_run(tmp_path, monkeypatch):
    path = tmp_path / 'P_mesh.json'
    path.write_text(json.dumps(_ring_mesh()))
    thetas = [3.0 * k for k in range(10)]                   # 3 deg per frame
    bake = _Bake(thetas)
    bake.keys['ua_r'] = {k: ac.quat_from_matrix(ua_local(t)) for k, t in enumerate(thetas)}
    rec = _stage(bake, {'twist_helpers': [dict(ENTRIES[0], retain=0.0)]}, monkeypatch, str(path))
    assert rec['passed'], rec
    cap = rec['cap']['r']
    assert cap['before']['vertices'] == 12 and abs(abs(cap['before']['peak_deg_per_s']) - 90.0) < 1e-3, cap
    assert abs(cap['after']['peak_deg_per_s']) < 1e-3 and rec['cap']['resumable'] is False
    assert len(rec['cap']['mesh_sha256']) == 64
    path.write_text('{not json')
    rec = _stage(_Bake(thetas), {'twist_helpers': [ENTRIES[0]]}, monkeypatch, str(path))
    assert rec['passed'] and 'error' in rec['cap']
    import mocap_retarget_run as run
    assert any('not measured' in x for x in run.twist_report_lines('P', rec))


def test_the_review_records_keyed_helpers_for_the_render_measure():
    import mocap_review as mv
    prof = {'roles': dict(ROLES), 'twist_helpers': [ENTRIES[1]]}
    got = mv.sampled_bones(prof)
    assert {'tw_r', 'tw2_r', 'ua_r', 'clav_r', 'la_r'} <= set(got)
    assert not {'tw_r', 'tw2_r'} & set(mv.sampled_bones({'roles': dict(ROLES)}))
