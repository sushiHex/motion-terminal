"""The arm stage's recording and its host replay (mocap_retarget_run --record-arms, Scripts/arm_swing_replay.py):
a recorded run replays to the same finish, through JSON, and the per-frame jerk table reads it."""
import json

import acclaim as ac
import arm_swing_replay as replay
import mocap_retarget as mr
import mocap_retarget_run as run
from test_mocap_whip import ARM, PARENTS, PROFILE, PROPS, ROLES, bake, slow, DT


def _inputs():
    frames = bake([a + 3.0 * ((i % 7) - 3) / 3.0 for i, a in enumerate(slow(secs=2.0))])
    sampled = {'samples': {k: {b: {'t': list(p), 'q': ac.quat_from_matrix(r)} for b, (p, r) in fr.items()}
                           for k, fr in frames.items()}}
    keys = sorted(frames, key=int)
    return {'sampled': sampled, 'parents': PARENTS, 'roles': ROLES,
            'arm_plan': {'carry_local_q': {b: [1.0, 0.0, 0.0, 0.0] for b in ARM}}, 'profile': PROFILE,
            'props': PROPS, 'source_hand_travel': {'l': 1e3, 'r': 1e3}, 'ratio': 1.0, 'override': None, 'dt': DT,
            'source_accel': mr.source_hand_accel(frames, ROLES, PARENTS, DT, keys), 'source_hand_lift': None,
            'whip': True, 'source_elbow_flex': None, 'carry_aim_deg': None, 'source_axis': None, 'retime': True,
            'floor_clear': None, 'heft': {'weapon_l': 3.0}, 'heft_frame': 'component', 'heft_aim': 'turn'}


def test_a_recorded_arm_stage_replays_to_the_same_finish_through_json(tmp_path, capsys):
    inputs = _inputs()
    rec, model = run.arm_swing_inputs(inputs)
    assert (rec.get('finish') or {}).get('heft', {}).get('l') is not None
    path = tmp_path / 'cmu07_r2_X_arms.json'
    path.write_text(json.dumps({'schema': run.ARMS_RECORD_SCHEMA, 'baked': '/Game/X', 'inputs': inputs,
                                'finish': rec.get('finish'), 'alpha': rec.get('alpha')}, default=list))
    assert replay.main([str(path), '--frames', '100-104']) == 0
    out = capsys.readouterr().out
    assert 'MATCHES' in out and 'arm l heft' in out and 'bare raw / steady' in out
    # a changed input is said, not passed off as the record
    assert replay.main([str(path), '--heft-hz', '1.5']) == 0
    assert 'inputs changed' in capsys.readouterr().out


def test_the_jerk_table_reads_the_bare_and_the_final_arm_beside_the_band():
    inputs = _inputs()
    rec, model = run.arm_swing_inputs(inputs)
    table = replay.jerk_table(model, rec, inputs, {model.keys[50]})
    row = table['l']['weapon_l'][int(model.keys[50])]
    assert set(row) == {'bare_raw', 'bare_steady', 'final_raw', 'final_steady', 'band'}
    assert row['band'] >= mr.JERK_FLOOR_DPS2
