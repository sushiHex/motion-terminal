"""mocap_fbx: canonical tracks -> FBX through headless Blender, with a Blender-side readback.

Design: docs/specs/2026-11-16-mocap-intake-design.md, sections 5 (the Blender hop), 6 and 10. Host-only tests run
everywhere. Blender tests are SKIPPED when no Blender is found (MT_BLENDER, else `blender` on PATH): a skip is "not
run", never green. The real-take test is local-only and skipped when the raw CMU files are absent; it writes only
under pytest's tmp_path, so no motion enters the tree.
"""
import copy
import json
import math
import os
import sys

import pytest

import acclaim as ac
import mocap_fbx as mf
from quiet_subprocess import CompletedProcess

B = [[0, 0, 1], [-1, 0, 0], [0, 1, 0]]      # source +X left, +Y up, +Z forward -> UE (test_acclaim.py)
REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RAW = os.path.join(REPO, 'Saved', 'MocapRaw', 'cmu', 'subject07')
BLENDER = mf.find_blender()
needs_blender = pytest.mark.skipif(BLENDER is None, reason='not run: no Blender (set MT_BLENDER or put blender on '
                                                           'PATH); a skip is not a pass')


def _close(a, b, tol=1e-12):
    if isinstance(a, (int, float)):
        return abs(a - b) <= tol
    return len(a) == len(b) and all(_close(x, y, tol) for x, y in zip(a, b))


def _cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


# ------------------------------------------------------------------------------------------- a hand-made small take
ASF = """:version 1.10
:name fixture
:units
  mass 1.0
  length 0.45
  angle deg
:documentation
  hand-written fixture, no captured motion
:root
   order TX TY TZ RX RY RZ
   axis XYZ
   position 0 0 0
   orientation 0 0 0
:bonedata
  begin
     id 1
     name lhip
     direction 0.707107 -0.707107 0
     length 1
     axis 0 0 0 XYZ
  end
  begin
     id 2
     name lfemur
     direction 0 -1 0
     length 7
     axis 0 0 20 XYZ
     dof rx ry rz
  end
  begin
     id 3
     name ltibia
     direction 0 -1 0
     length 7
     axis 0 0 20 XYZ
     dof rx
  end
  begin
     id 4
     name lfoot
     direction 0 0 1
     length 2
     axis -90 0 20 XYZ
     dof rx rz
  end
  begin
     id 5
     name rhip
     direction -0.707107 -0.707107 0
     length 1
     axis 0 0 0 XYZ
  end
  begin
     id 6
     name rfemur
     direction 0 -1 0
     length 7
     axis 0 0 -20 XYZ
  end
  begin
     id 7
     name spine
     direction 0 1 0
     length 5
     axis 0 0 0 XYZ
     dof rx ry rz
  end
:hierarchy
  begin
    root lhip rhip spine
    lhip lfemur
    lfemur ltibia
    ltibia lfoot
    rhip rfemur
  end
"""


def _amc(frames=6, wobble=0.0):
    text = '# hand-written fixture\n:FULLY-SPECIFIED\n:DEGREES\n'
    for i in range(frames):
        text += '%d\n' % (i + 1)
        text += 'root %g %g %g %g %g %g\n' % (2 * i, 17 + 0.1 * i, i, 3 * i, 10 * i + wobble, -2 * i)
        text += 'lfemur %g %g %g\n' % (10 * i, -5 * i, 3)
        text += 'ltibia %g\n' % (15 * i)
        text += 'lfoot %g %g\n' % (-4 * i, 2 * i)
        text += 'spine %g %g %g\n' % (i, -i, 2 * i)
    return text


def _take(frames=6, wobble=0.0, fps=120):
    skel = ac.parse_asf(ASF)
    return ac.to_canonical(skel, ac.parse_amc(_amc(frames, wobble), skel), B, fps=fps)


def _refused(reason, fn, *args, state='refused', **kw):
    with pytest.raises(mf.FbxError) as info:
        fn(*args, **kw)
    assert info.value.reason == reason, (info.value.reason, str(info.value))
    assert info.value.state == state
    return info.value


# ---------------------------------------------------------------------------------------------------- the mapping
def test_mapping_is_a_reflection_with_blender_in_centimetres():
    m, s = mf.MAPPING['matrix'], mf.MAPPING['sign']
    assert m == [[float(c) for c in row] for row in s] and mf.MAPPING['scale'] == 1.0
    # one Blender unit is 1 cm, so the exporter's unit factor (100 * scale_length) is 1 and no FBX node is scaled
    assert mf.MAPPING['blender_scene'] == {'system': 'METRIC', 'scale_length': 0.01}
    assert 100 * mf.MAPPING['blender_scene']['scale_length'] == 1.0
    assert mf.matrix_det(s) == -1
    assert mf.matrix_det(m) == pytest.approx(mf.MAPPING['det'], rel=1e-12, abs=0)
    assert mf.MAPPING['det'] < 0                                          # the handedness change
    assert [[sum(s[k][i] * s[k][j] for k in range(3)) for j in range(3)] for i in range(3)] == \
        [[1, 0, 0], [0, 1, 0], [0, 0, 1]]                                 # orthogonal


def test_canonical_right_lands_on_blender_right():
    fwd, right, up = mf.map_position([1, 0, 0]), mf.map_position([0, 1, 0]), mf.map_position([0, 0, 1])
    assert _close(fwd, [1, 0, 0]) and _close(up, [0, 0, 1])
    assert _close(right, [0, -1, 0])                                      # 1 cm right is 1 cm along Blender -Y
    # canonical is left-handed: right = up x forward; Blender is right-handed: right = forward x up
    assert _cross([0, 0, 1], [1, 0, 0]) == [0, 1, 0]
    assert _close(_cross(fwd, up), right)
    # a mapping without the flip would put the right side on Blender's left: the check above tells them apart
    unflipped = {'matrix': [[1, 0, 0], [0, 1, 0], [0, 0, 1]]}
    assert not _close(mf.map_position([0, 1, 0], unflipped), _cross(fwd, up))


def test_rotations_map_by_conjugation_and_the_quaternion_formula_agrees():
    for q in ([1, 0, 0, 0], [math.cos(0.3), math.sin(0.3), 0, 0], [0.5, 0.5, 0.5, -0.5],
              ac._normalise([0.9, -0.2, 0.3, 0.25])):
        r = ac.matrix_from_quat(q)
        rb = mf.map_rotation(r)
        assert _close(ac.matrix_from_quat(mf.map_quaternion(q)), rb, 1e-12)
        assert ac._det(rb) == pytest.approx(1.0, abs=1e-12)               # still a proper rotation
        v = [3.0, -7.0, 11.0]
        assert _close(mf.map_position(ac.mat_vec(r, v)), ac.mat_vec(rb, mf.map_position(v)), 1e-12)


def test_a_turn_toward_the_right_stays_a_turn_toward_the_right():
    # canonical +90 about +Z takes +X (forward) to +Y (right); in Blender it must take +X to -Y (right)
    yaw = ac.matrix_from_quat([math.sqrt(0.5), 0, 0, math.sqrt(0.5)])
    assert _close(ac.mat_vec(yaw, [1, 0, 0]), [0, 1, 0], 1e-12)
    assert _close(ac.mat_vec(mf.map_rotation(yaw), [1, 0, 0]), [0, -1, 0], 1e-12)


# ------------------------------------------------------------------------------------------------------- refusals
def test_non_finite_take_is_refused():
    canon = _take()
    canon['frames']['pelvis_t'][2][1] = float('nan')
    _refused('non_finite', mf.export_fbx, canon, 'x.fbx', blender='unused')


def test_fractional_fps_and_off_grid_samples_are_unsupported():
    canon = _take()
    canon['fps'] = 29.97
    canon['frames']['t_s'] = [k / 29.97 for k in range(len(canon['frames']['t_s']))]
    _refused('fps', mf.validate_canonical, canon, state='unsupported')
    resampled = ac.resample(_take(frames=4), 50)                          # 3/120 s is not a multiple of 1/50
    assert resampled['frames']['end_sample'][-1] is True
    _refused('off_grid', mf.validate_canonical, resampled, state='unsupported')


@pytest.mark.parametrize('mutate', [
    lambda c: c['bones'].reverse(),
    lambda c: c['frames']['local_q'].pop('spine'),
    lambda c: c['frames']['pelvis_t'].pop(),
    lambda c: c.update(units='m'),
    lambda c: c.update(schema=1),
    lambda c: c['frames'].pop('source_frame'),
    lambda c: c.update(bones='root'),
    lambda c: c['frames'].update(local_q=[]),
])
def test_malformed_take_is_refused(mutate):
    canon = _take()
    mutate(canon)
    _refused('canonical', mf.validate_canonical, canon)


@pytest.mark.parametrize('frames', [[], [6], [-1], [1.5], [True]])
def test_bad_readback_frames_are_refused(frames):
    _refused('readback_frames', mf._frames, frames, 6)


def test_find_blender_takes_the_env_var_and_never_falls_back(monkeypatch, tmp_path):
    exe = tmp_path / 'blender.exe'
    exe.write_bytes(b'')
    monkeypatch.setattr(mf.shutil, 'which', lambda name: 'on-path-blender')
    monkeypatch.setenv(mf.ENV, str(exe))
    assert mf.find_blender() == str(exe)
    monkeypatch.setenv(mf.ENV, str(tmp_path / 'missing.exe'))
    assert mf.find_blender() is None                                       # a wrong MT_BLENDER is absent
    monkeypatch.delenv(mf.ENV)
    assert mf.find_blender() == 'on-path-blender'


def test_missing_blender_is_not_run(monkeypatch, tmp_path):
    monkeypatch.setattr(mf, 'find_blender', lambda: None)
    error = _refused('blender_missing', mf.export_fbx, _take(), str(tmp_path / 'a.fbx'), state='not_run')
    assert mf.ENV in str(error)


def test_blender_version_parsing():
    text = ('Blender 5.2.4 LTS\n\tbuild date: 2026-11-10\n\tbuild hash: cd5dc428cce1\n\tbuild branch: x\n')
    assert mf.parse_blender_version(text) == {'version': '5.2.4', 'label': '5.2.4 LTS', 'build_hash': 'cd5dc428cce1'}
    assert mf.parse_blender_version('Blender 5.2.0\n')['label'] == '5.2.0'
    _refused('blender_version', mf.parse_blender_version, 'Python 3.12.4\n')
    _refused('blender_version', mf.parse_blender_version, '')


def _fake_version(version='5.2.4'):
    return lambda exe: {'version': version, 'label': version + ' LTS', 'build_hash': 'f' * 12}


def test_an_unpinned_blender_is_refused(monkeypatch, tmp_path):
    monkeypatch.setattr(mf, 'blender_version', _fake_version('4.5.0'))
    _refused('blender_version', mf.export_fbx, _take(), str(tmp_path / 'a.fbx'), blender='x')


def test_a_blender_that_exits_non_zero_is_refused(monkeypatch, tmp_path):
    # the Python interpreter stands in for Blender: it rejects --background and exits non-zero
    monkeypatch.setattr(mf, 'blender_version', _fake_version())
    _refused('blender_failed', mf.export_fbx, _take(), str(tmp_path / 'a.fbx'), blender=sys.executable)
    assert not (tmp_path / 'a.fbx').exists() and not (tmp_path / 'a.partial.fbx').exists()


def _fake_blender(result_patch=None):
    """A _run_blender that writes what the Blender script writes: the partial FBX and a result."""
    def run(exe, job_path, result_path):
        with open(job_path, encoding='utf-8') as fh:
            job = json.load(fh)
        with open(job['fbx_path'], 'wb') as fh:
            fh.write(b'Kaydara FBX Binary  stand-in')
        m = {'position_cm': 1e-5, 'local_translation_cm': 1e-5, 'angle_deg': 1e-5, 'local_angle_deg': 1e-5,
             'scale_deviation': 0.0}
        kind = {'max': m, 'worst': {}, 'passed': True, 'non_finite': []}
        part = {'rest': copy.deepcopy(kind), 'pose': copy.deepcopy(kind), 'max': m, 'worst': {}, 'passed': True}
        result = {'blender': {'version': '5.2.4 LTS'}, 'passed': True, 'tolerances': job['tolerances'],
                  'readback': copy.deepcopy(part), 'scene_check': copy.deepcopy(part), 'header': {'UpAxis': 2},
                  'timing': {'scene_fps': 120.0}, 'header_problems': [], 'structure_problems': []}
        if result_patch:
            result_patch(result)
        with open(result_path, 'w', encoding='utf-8') as fh:
            json.dump(result, fh)
        return CompletedProcess([exe], 0, '', '')
    return run


def test_a_readback_over_tolerance_is_refused_and_leaves_no_fbx(monkeypatch, tmp_path):
    def fail(result):
        result['passed'] = False
        result['readback']['passed'] = result['readback']['pose']['passed'] = False
        result['readback']['pose']['max']['position_cm'] = 0.5
    monkeypatch.setattr(mf, 'blender_version', _fake_version())
    monkeypatch.setattr(mf, '_run_blender', _fake_blender(fail))
    (tmp_path / 'a.fbx').write_bytes(b'an earlier run')                     # an earlier result does not survive
    error = _refused('readback', mf.export_fbx, _take(), str(tmp_path / 'a.fbx'), blender='x')
    assert error.readback['readback']['pose']['max']['position_cm'] == 0.5 and 'readback pose' in str(error)
    assert not (tmp_path / 'a.fbx').exists() and not (tmp_path / 'a.partial.fbx').exists()
    assert (tmp_path / 'a.readback.json').exists()                         # the evidence is kept


@pytest.mark.parametrize('patch', [
    lambda r: r['readback']['pose'].update(passed=False),                   # a part failed under a green flag
    lambda r: r['readback']['rest']['non_finite'].append({'metric': 'position_cm'}),
    lambda r: r['scene_check'].pop('rest'),
    lambda r: r.update(structure_problems=['bones differ']),
    lambda r: r['readback']['pose']['max'].update(position_cm=0.5),        # over tolerance, every flag still green
    lambda r: r['scene_check']['rest']['max'].pop('scale_deviation'),       # a measurement missing
], ids=['part_failed', 'non_finite', 'part_missing', 'structure', 'over_tolerance', 'max_missing'])
def test_the_host_does_not_trust_the_top_level_flag(monkeypatch, tmp_path, patch):
    monkeypatch.setattr(mf, 'blender_version', _fake_version())
    monkeypatch.setattr(mf, '_run_blender', _fake_blender(patch))
    _refused('readback', mf.export_fbx, _take(), str(tmp_path / 'a.fbx'), blender='x')
    assert not (tmp_path / 'a.fbx').exists()


def test_a_refusal_before_blender_runs_also_leaves_no_fbx(monkeypatch, tmp_path):
    monkeypatch.setattr(mf, 'find_blender', lambda: None)
    (tmp_path / 'a.fbx').write_bytes(b'an earlier run')
    _refused('blender_missing', mf.export_fbx, _take(), str(tmp_path / 'a.fbx'), state='not_run')
    assert not (tmp_path / 'a.fbx').exists()


@pytest.mark.parametrize('where', ['sample', 'rest'])
def test_a_quaternion_that_is_not_unit_is_refused_on_the_host(monkeypatch, tmp_path, where):
    ran = []
    monkeypatch.setattr(mf, '_run_blender', lambda *a: ran.append(a))
    take = _take()
    if where == 'sample':
        take['frames']['local_q']['spine'][2] = [0.0, 0.0, 0.0, 0.0]          # would divide by zero in Blender
    else:
        take['bones'][3]['rest_rotation'] = [2.0, 0.0, 0.0, 0.0]
    _refused('canonical', mf.export_fbx, take, str(tmp_path / 'a.fbx'), blender='x')
    assert not ran


def _blender_script_module(monkeypatch):
    """The Blender script's pure helpers, imported on the host with a stand-in bpy (none of them touch it)."""
    import importlib.util
    import types
    monkeypatch.setitem(sys.modules, 'bpy', types.ModuleType('bpy'))
    spec = importlib.util.spec_from_file_location('mocap_fbx_blender_under_test', mf.SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_the_checker_sees_a_reflected_or_sheared_frame(monkeypatch):
    bl = _blender_script_module(monkeypatch)
    identity = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    assert bl.orthonormalise(identity)[1] == pytest.approx(0.0, abs=1e-12)
    assert bl.orthonormalise([[2.0, 0.0, 0.0], [0.0, 2.0, 0.0], [0.0, 0.0, 2.0]])[1] == pytest.approx(1.0)
    reflected = [[-1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]          # unit columns, det -1
    assert bl.orthonormalise(reflected)[1] > mf.TOLERANCES['scale']
    sheared = [[1.0, 0.1, 0.0], [0.0, 0.99498744, 0.0], [0.0, 0.0, 1.0]]      # unit columns, not orthogonal
    assert bl.orthonormalise(sheared)[1] > mf.TOLERANCES['scale']


def test_a_non_json_readback_is_refused(monkeypatch, tmp_path):
    def run(exe, job_path, result_path):
        with open(json.load(open(job_path, encoding='utf-8'))['fbx_path'], 'wb') as fh:
            fh.write(b'x')
        with open(result_path, 'w', encoding='utf-8') as fh:
            fh.write('{"passed": NaN}')
        return CompletedProcess([exe], 0, '', '')
    monkeypatch.setattr(mf, 'blender_version', _fake_version())
    monkeypatch.setattr(mf, '_run_blender', run)
    _refused('blender_failed', mf.export_fbx, _take(), str(tmp_path / 'a.fbx'), blender='x')
    assert not (tmp_path / 'a.fbx').exists()


def test_a_fault_that_is_not_caught_is_refused(monkeypatch, tmp_path):
    monkeypatch.setattr(mf, 'blender_version', _fake_version())
    monkeypatch.setattr(mf, '_run_blender', _fake_blender())
    _refused('fault_undetected', mf.export_fbx, _take(), str(tmp_path / 'a.fbx'), blender='x',
             fault={'keyframe': {'bone': 'spine', 'sample': 1, 'degrees': 0.0}})
    assert not (tmp_path / 'a.fbx').exists()


# --------------------------------------------------------------------------------------------- record and hashes
def test_record_shape(monkeypatch, tmp_path):
    monkeypatch.setattr(mf, 'blender_version', _fake_version())
    monkeypatch.setattr(mf, '_run_blender', _fake_blender())
    canon = _take()
    record = mf.export_fbx(canon, str(tmp_path / 'out' / 'walk.fbx'), blender='x', readback_frames=[0, 5])
    assert set(record) == {'schema', 'stage', 'step', 'blender', 'mapping', 'fbx_export_settings',
                           'readback_import_settings', 'creation_time', 'sha256', 'files', 'take', 'readback',
                           'unreal_expectation'}
    assert record['blender'] == {'version': '5.2.4', 'label': '5.2.4 LTS', 'build_hash': 'f' * 12}
    assert record['mapping'] == mf.MAPPING and record['fbx_export_settings'] == mf.FBX_EXPORT_SETTINGS
    assert record['fbx_export_settings']['add_leaf_bones'] is False and record['fbx_export_settings']['bake_anim']
    assert record['unreal_expectation']['status'] == 'unverified'
    sha = record['sha256']
    assert sha['canonical'] == mf.sha256_bytes(ac.dumps(canon).encode())
    assert sha['fbx'] == mf.sha256_file(str(tmp_path / 'out' / 'walk.fbx'))
    assert sha['blender_script'] == mf.sha256_file(mf.SCRIPT) and len(sha['host_module']) == 64
    assert record['files'] == {'fbx': 'walk.fbx', 'job': 'walk.job.json', 'readback': 'walk.readback.json'}
    assert record['readback']['frames'] == 2 and record['readback']['passed'] is True
    assert record['take']['samples'] == 6 and record['take']['source_frames'] == [1, 6]
    with open(str(tmp_path / 'out' / 'walk.job.json'), encoding='utf-8') as fh:
        job = json.load(fh)
    assert job['readback_frames'] == [0, 5] and job['mapping_matrix'] == mf.MAPPING['matrix']
    assert job['canonical'] == json.loads(ac.dumps(canon))
    assert json.dumps(record, sort_keys=True, allow_nan=False)


def test_hashes_are_deterministic_and_follow_the_take():
    a, b = _take(), _take()
    assert mf.sha256_bytes(mf.canonical_bytes(a)) == mf.sha256_bytes(mf.canonical_bytes(b))
    info = {'version': '5.2.4', 'label': '5.2.4 LTS', 'build_hash': 'x'}
    assert mf.key_inputs(a, info) == mf.key_inputs(b, info)
    changed = _take(wobble=0.5)
    assert mf.key_inputs(changed, info)['canonical'] != mf.key_inputs(a, info)['canonical']
    assert mf.key_inputs(a, dict(info, version='5.2.5'))['blender'] != mf.key_inputs(a, info)['blender']
    assert mf.key_inputs(a, info, [0, 5])['readback_frames'] != mf.key_inputs(a, info)['readback_frames']
    assert mf.script_digest() == mf.sha256_file(mf.SCRIPT)
    assert mf.key_inputs(a, info)['acclaim'] == mf.sha256_file(ac.__file__)    # the checker's FK is keyed too


# --------------------------------------------------------------------------------------------- Blender (local only)
def _assert_within(record):
    m, tol = record['readback']['max'], mf.TOLERANCES
    assert m['position_cm'] <= tol['position_cm'] and m['local_translation_cm'] <= tol['position_cm']
    assert m['angle_deg'] <= tol['angle_deg'] and m['local_angle_deg'] <= tol['angle_deg']
    assert m['scale_deviation'] <= tol['scale']
    r = record['readback']['rest_max']
    assert r['position_cm'] <= tol['position_cm'] and r['angle_deg'] <= tol['angle_deg']


@needs_blender
def test_blender_round_trip_of_a_small_take(tmp_path):
    record = mf.export_fbx(_take(), str(tmp_path / 'take.fbx'), blender=BLENDER)
    _assert_within(record)
    assert record['readback']['frames'] == 6
    header = record['readback']['header']
    assert all(header[k] == v for k, v in mf.EXPECTED_HEADER.items())
    assert record['readback']['timing'] == {'scene_fps': 120.0, 'action_frame_range': [0.0, 5.0]}
    assert (tmp_path / 'take.fbx').exists() and not (tmp_path / 'take.partial.fbx').exists()


@needs_blender
def test_blender_fbx_bytes_are_reproducible(tmp_path):
    a = mf.export_fbx(_take(), str(tmp_path / 'a' / 'take.fbx'), blender=BLENDER, readback_frames=[0])
    b = mf.export_fbx(_take(), str(tmp_path / 'b' / 'take.fbx'), blender=BLENDER, readback_frames=[0])
    assert a['sha256'] == b['sha256']


@needs_blender
@pytest.mark.parametrize('fault', [
    {'keyframe': {'bone': 'ltibia', 'sample': 3, 'degrees': 1.0}},          # one corrupted key
    {'writer_matrix': [[1, 0, 0], [0, 1, 0], [0, 0, 1]]},                    # the scene built without the flip
    {'fbx_axes': ['-Z', 'Y']},                                              # Blender's default (Y up) FBX axes
    {'rest': {'bone': 'lfoot', 'degrees': 1.0}},                            # a wrong leaf rest the keys compensate
], ids=['corrupted_keyframe', 'wrong_matrix', 'wrong_fbx_axes', 'wrong_rest'])
def test_blender_readback_catches_a_fault(tmp_path, fault):
    error = _refused('readback', mf.export_fbx, _take(), str(tmp_path / 'take.fbx'), blender=BLENDER, fault=fault)
    result = error.readback
    assert result['passed'] is False and result['fault'] == fault
    assert not (tmp_path / 'take.fbx').exists()
    pose, rest = result['readback']['pose'], result['readback']['rest']
    if 'keyframe' in fault:
        assert pose['max']['local_angle_deg'] > 0.5 and pose['worst']['local_angle_deg']['bone'] == 'ltibia'
        assert pose['worst']['local_angle_deg']['frame'] == 3
    if 'writer_matrix' in fault:
        # the reimported file itself is wrong, not only the scene the writer built: the readback pose fails on
        # position (the unflipped Y puts the off-axis bones on the wrong side)
        assert pose['passed'] is False and pose['max']['position_cm'] > 0.1
    if 'fbx_axes' in fault:
        assert result['header_problems']
    if 'rest' in fault:
        # a leaf's turned rest is compensated in its keys and moves no child, so the animated pose still matches
        # and only the rest check can refuse it (on an inner bone the unkeyed child translation shows it too)
        assert pose['passed'] is True and rest['passed'] is False
        assert rest['worst']['angle_deg']['bone'] == 'lfoot'
        assert rest['max']['angle_deg'] == pytest.approx(1.0, abs=1e-3)


@needs_blender
@pytest.mark.skipif(not (os.path.isfile(os.path.join(RAW, '07.asf')) and os.path.isfile(os.path.join(RAW, '07_01.amc'))),
                    reason='not run: the raw CMU take Saved/MocapRaw/cmu/subject07/07.asf + 07_01.amc is local-only')
def test_blender_round_trip_of_the_real_cmu_take(tmp_path):
    with open(os.path.join(RAW, '07.asf'), encoding='utf-8') as fh:
        skel = ac.parse_asf(fh.read())
    with open(os.path.join(RAW, '07_01.amc'), encoding='utf-8') as fh:
        motion = ac.parse_amc(fh.read(), skel)
    canon = ac.to_canonical(skel, motion, B, fps=120)
    record = mf.export_fbx(canon, str(tmp_path / '07_01.fbx'), blender=BLENDER)
    m = record['readback']['max']
    print('\nREAL TAKE readback over %d samples x %d bones: position %.3g cm, local translation %.3g cm, angle '
          '%.3g deg, local angle %.3g deg, scale deviation %.3g (rest %s; scene check %s)'
          % (record['take']['samples'], record['take']['bones'], m['position_cm'], m['local_translation_cm'],
             m['angle_deg'], m['local_angle_deg'], m['scale_deviation'], record['readback']['rest_max'],
             record['readback']['scene_check_max']))
    _assert_within(record)
    assert record['readback']['frames'] == len(motion['frames'])
