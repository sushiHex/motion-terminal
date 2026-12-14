"""The leg scale (round 19): goals and pelvis travel scaled by the legs' ratio k, the pelvis heights' ratio r kept for
what it measures (mocap_retarget.leg_scale, pelvis_motion_settings, pelvis_motion_mismatch;
mocap_retarget_run.source_heels, approach_of)."""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import acclaim  # noqa: E402
import mocap_retarget as mr  # noqa: E402
import mocap_retarget_run as run  # noqa: E402

I = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
ROLES = {'pelvis': 'pelvis', 'thigh_l': 'thigh_l', 'calf_l': 'calf_l', 'foot_l': 'foot_l',
         'thigh_r': 'thigh_r', 'calf_r': 'calf_r', 'foot_r': 'foot_r'}


def standing(hip_z, thigh, calf, ankle_z, pelvis_up=5.0, x=0.0):
    """A pose standing straight: hips at hip_z, a leg of thigh + calf (so the ankle is at hip_z - thigh - calf, which
    must be ankle_z) and the pelvis pelvis_up above the hips."""
    assert abs(hip_z - thigh - calf - ankle_z) < 1e-9
    pose = {'pelvis': ([x, 0.0, hip_z + pelvis_up], I)}
    for s, y in (('l', 10.0), ('r', -10.0)):
        pose['thigh_' + s] = ([x, y, hip_z], I)
        pose['calf_' + s] = ([x, y, hip_z - thigh], I)
        pose['foot_' + s] = ([x, y, ankle_z], I)
    return pose


# the source: an 81 cm leg on a 6 cm ankle; the body: a 92 cm leg on a 26 cm ankle (Grux-like)
SOURCE = standing(87.0, 39.0, 42.0, 6.0)
TARGET = standing(118.0, 46.0, 46.0, 26.0, x=3.0)


def test_leg_scale_reads_both_ratios_from_the_poses():
    s = mr.leg_scale(SOURCE, ROLES, TARGET, ROLES)
    assert abs(s['k'] - 92.0 / 81.0) < 1e-12
    assert abs(s['r'] - 123.0 / 92.0) < 1e-12
    assert s['r'] > s['k']                       # the high ankles inflate the pelvis ratio
    assert s['ankle_target_cm'] == 26.0 and s['ankle_source_cm'] == 6.0
    assert s['pelvis_target_xy'] == [3.0, 0.0]


def ue_pelvis(settings, r, source, t0, rotation=I):
    """UE 5.9 PelvisMotionOp's target pelvis with the other settings at their defaults (PelvisMotionOp.cpp ~323-385):
    x, y = T0 + scale_horizontal (r S - T0) + g; z = scale_vertical r S.z + g.z; plus the local offset turned by the
    pelvis's rotation that frame (`rotation`: the source pelvis's turn from its retarget pose x the target pelvis's
    retarget-pose rotation)."""
    g = settings['translation_offset_global']
    sh, sv = settings['scale_horizontal'], settings['scale_vertical']
    loc = acclaim.mat_vec([list(x) for x in rotation], settings.get('translation_offset_local') or [0.0, 0.0, 0.0])
    return [t0[0] + sh * (r * source[0] - t0[0]) + g[0] + loc[0], t0[1] + sh * (r * source[1] - t0[1]) + g[1] + loc[1],
            sv * r * source[2] + g[2] + loc[2]]


def _rot_z(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))


def _rot_x(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return ((1.0, 0.0, 0.0), (0.0, c, -s), (0.0, s, c))


def _mm(a, b):
    return acclaim.mat_mul([list(x) for x in a], [list(x) for x in b])


def test_the_hips_not_the_pelvis_bone_land_at_k_times_the_source_hips():
    """Round 19 plant3: the pelvis bones sit differently over each body's hips (the target's hips 6 cm behind its
    pelvis bone, the source's 2 cm ahead of its own), so the pelvis bone at k S left the hips off k x the source's;
    the local offset puts the hips' midpoint at k x the source's, in x, y and z, however the pelvis turns."""
    src = standing(87.0, 39.0, 42.0, 6.0)
    for b in [x for x in src if x != 'pelvis']:
        src[b] = ([src[b][0][0] + 2.0, src[b][0][1], src[b][0][2]], I)
    tgt = standing(118.0, 46.0, 46.0, 26.0)
    tilt = _rot_z(90.0)                       # the target pelvis bone's own frame in its retarget pose
    tgt['pelvis'] = (tgt['pelvis'][0], tilt)
    for b in [x for x in tgt if x != 'pelvis']:
        tgt[b] = ([tgt[b][0][0] - 6.0, tgt[b][0][1], tgt[b][0][2]], I)
    s = mr.leg_scale(src, ROLES, tgt, ROLES)
    st = mr.pelvis_motion_settings(s)
    assert 'translation_offset_local' in st
    hip_mid = lambda pose: [sum(pose['thigh_' + x][0][i] for x in 'lr') / 2.0 for i in range(3)]
    o_t = [a - b for a, b in zip(hip_mid(tgt), tgt['pelvis'][0])]
    o_s = [a - b for a, b in zip(hip_mid(src), src['pelvis'][0])]
    for turn in (I, _rot_z(30.0), _mm(_rot_z(-20.0), _rot_x(15.0))):
        for S in ([0.0, 0.0, 92.0], [50.0, -3.0, 90.5]):
            pel = ue_pelvis(st, s['r'], S, tgt['pelvis'][0], _mm(turn, tilt))
            hips_t = [pel[i] + acclaim.mat_vec([list(x) for x in turn], o_t)[i] for i in range(3)]
            hips_s = [S[i] + acclaim.mat_vec([list(x) for x in turn], o_s)[i] for i in range(3)]
            assert abs(hips_t[0] - s['k'] * hips_s[0]) < 1e-9
            assert abs(hips_t[1] - s['k'] * hips_s[1]) < 1e-9
            assert abs(hips_t[2] - (s['ankle_target_cm'] + s['k'] * (hips_s[2] - s['ankle_source_cm']))) < 1e-9


def test_the_pelvis_rides_at_the_leg_scale():
    s = mr.leg_scale(SOURCE, ROLES, TARGET, ROLES)
    st = mr.pelvis_motion_settings(s)
    assert st['affect_ik_vertical'] == 1.0        # the leg goals' height follows the pelvis (RunIKRigOp)
    t0 = TARGET['pelvis'][0]
    pt, ps = s['pelvis_over_hips_target_cm'], s['pelvis_over_hips_source_cm']
    assert pt == 5.0 and ps == 5.0
    for src in ([0.0, 0.0, 92.0], [50.0, -3.0, 90.5], [130.0, 2.0, 93.4]):
        got = ue_pelvis(st, s['r'], src, t0)
        # travel and stride at k; the hips at the target's ankle plus k x the source hips' height above its ankle
        assert abs(got[0] - s['k'] * src[0]) < 1e-9
        assert abs(got[1] - s['k'] * src[1]) < 1e-9
        hips_src = src[2] - ps
        assert abs((got[2] - pt) - (s['ankle_target_cm'] + s['k'] * (hips_src - s['ankle_source_cm']))) < 1e-9
    # the source standing straight stands the target straight: its hips exactly a leg above its ankle
    stand = ue_pelvis(st, s['r'], SOURCE['pelvis'][0], t0)
    assert abs((stand[2] - pt) - (26.0 + 92.0)) < 1e-9


def test_a_body_whose_legs_scale_like_its_pelvis_is_unchanged():
    t = standing(87.0 * 1.2, 39.0 * 1.2, 42.0 * 1.2, 6.0 * 1.2)
    t['pelvis'] = ([0.0, 0.0, 92.0 * 1.2], I)
    s = mr.leg_scale(SOURCE, ROLES, t, ROLES)
    st = mr.pelvis_motion_settings(s)
    assert abs(s['k'] - 1.2) < 1e-12 and abs(s['r'] - 1.2) < 1e-12
    assert abs(st['scale_horizontal'] - 1.0) < 1e-12 and abs(st['scale_vertical'] - 1.0) < 1e-12
    assert max(abs(c) for c in st['translation_offset_global']) < 1e-9


def test_the_readback_must_hold_what_was_asked():
    st = mr.pelvis_motion_settings(mr.leg_scale(SOURCE, ROLES, TARGET, ROLES))
    assert mr.pelvis_motion_mismatch(st, {'settings': dict(st)}) == []
    off = dict(st, scale_vertical=1.0)
    assert any('scale_vertical' in p for p in mr.pelvis_motion_mismatch(st, {'settings': off}))
    nan = dict(st, scale_horizontal=float('nan'))
    assert any('scale_horizontal' in p for p in mr.pelvis_motion_mismatch(st, {'settings': nan}))
    gone = {k: v for k, v in st.items() if k != 'translation_offset_global'}
    assert any('not read back' in p for p in mr.pelvis_motion_mismatch(st, {'settings': gone}))
    assert mr.pelvis_motion_mismatch(st, {'error': 'Pelvis Motion settings have no scale_vertical'})
    assert mr.pelvis_motion_mismatch(st, None)


def test_source_soles_ride_their_bones():
    ref = {'hips': ([0.0, 0.0, 90.0], I), 'lfoot': ([10.0, 0.0, 6.0], I), 'ltoes': ([20.0, 0.0, 2.0], I),
           'lowest': ([0.0, 0.0, 0.0], I)}
    roles = {'foot_l': 'lfoot', 'ball_l': 'ltoes'}
    turn = ((1.0, 0.0, 0.0), (0.0, 0.0, -1.0), (0.0, 1.0, 0.0))        # 90 deg about x
    samples = {'0': {'lfoot': ([10.0, 0.0, 6.0], I), 'ltoes': ([20.0, 0.0, 2.0], I)},
               '1': {'lfoot': ([30.0, 0.0, 8.0], turn), 'ltoes': ([40.0, 0.0, 4.0], I)}}
    got = run.source_soles(samples, ref, 2, roles)
    assert list(got) == ['l']
    assert got['l']['heel']['0'] == [10.0, 0.0, 0.0]                 # below the ankle on the ground
    assert got['l']['ball']['0'] == [20.0, 0.0, 0.0]                 # below the toes joint
    assert got['l']['both']['0'] == [15.0, 0.0, 0.0]
    h = got['l']['heel']['1']
    assert abs(h[0] - 30.0) < 1e-9 and abs(h[1] - 6.0) < 1e-9 and abs(h[2] - 8.0) < 1e-9   # turned with the foot


def test_approach_of_reads_a_recording():
    got = run.approach_of({'l': {'heel': {'3': [1, 2, 3]}, 'both': {'3': [0, 0, 0]}, 'scale': '1.1'}, 'r': None})
    assert got == {'l': {'heel': {3: [1, 2, 3]}, 'both': {3: [0, 0, 0]}, 'scale': 1.1}}
    assert run.approach_of(None) is None
