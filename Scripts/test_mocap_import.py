"""Host tests for Scripts/mocap_import.py: the comparison that decides whether Unreal's import of the FBX equals the
canonical take, and the record it writes. The editor read-back itself runs only in Unreal (measured on CMU 07_01,
recorded in Plugins/MotionTerminal/Tests/Mocap/import_evidence_07_01.json)."""
import copy
import json
import math
import os

import pytest

import acclaim as ac
import fbx_units
import mocap_import as mi

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
EVIDENCE = os.path.join(REPO, 'Plugins', 'MotionTerminal', 'Tests', 'Mocap', 'import_evidence_07_01.json')
CANON_SHA, FBX_SHA = 'c' * 64, 'f' * 64


def _canon():
    """root -> spine -> head, plus root -> leg: a turned root, a bent spine, three samples."""
    turn = ac._normalise([math.cos(0.2), 0.0, 0.0, math.sin(0.2)])
    bend = ac._normalise([math.cos(0.3), math.sin(0.3), 0.0, 0.0])
    bones = [{'name': 'root', 'parent': None, 'rest_offset': [0.0, 0.0, 90.0], 'rest_rotation': [1.0, 0, 0, 0]},
             {'name': 'spine', 'parent': 'root', 'rest_offset': [0.0, 0.0, 20.0], 'rest_rotation': [1.0, 0, 0, 0]},
             {'name': 'head', 'parent': 'spine', 'rest_offset': [5.0, 0.0, 30.0], 'rest_rotation': [1.0, 0, 0, 0]},
             {'name': 'leg', 'parent': 'root', 'rest_offset': [0.0, 10.0, -5.0], 'rest_rotation': [1.0, 0, 0, 0]}]
    q = {'root': [[1.0, 0, 0, 0], turn, turn], 'spine': [[1.0, 0, 0, 0], bend, [1.0, 0, 0, 0]],
         'head': [[1.0, 0, 0, 0]] * 3, 'leg': [bend, bend, [1.0, 0, 0, 0]]}
    return {'fps': 120, 'bones': bones,
            'frames': {'t_s': [0.0, 1 / 120, 2 / 120], 'pelvis_t': [[0, 0, 90], [3, 1, 91], [6, 2, 90]], 'local_q': q}}


def _quat(rot):
    return ac.quat_from_matrix([list(r) for r in rot])


def _measured(canon):
    """What a faithful import reads back: canonical's own FK, in the editor action's shape."""
    exp = mi.expected_pose(canon)
    parents = {b['name']: b['parent'] for b in canon['bones']}
    rest_local = mi._local(exp['rest'], parents)
    bones = [{'name': b['name'], 'parent': b['parent'], 'local_t': list(b['rest_offset']),
              'local_q': _quat(rest_local[b['name']][1]), 'local_s': [1.0, 1.0, 1.0],
              'rest_t': list(exp['rest'][b['name']][0]), 'rest_q': _quat(exp['rest'][b['name']][1])}
             for b in canon['bones']]
    samples = {}
    for i, frame in enumerate(exp['samples']):
        local = mi._local(frame, parents)
        samples[str(i)] = {name: {'t': list(p), 'q': _quat(r), 'lt': list(local[name][0]),
                                  'lq': _quat(local[name][1]), 'ls': [1.0, 1.0, 1.0]}
                           for name, (p, r) in frame.items()}
    joints = [list(p) for p, _ in exp['rest'].values()]
    lo = [min(j[k] for j in joints) - 2.0 for k in range(3)]               # a proxy 2 cm past every joint
    hi = [max(j[k] for j in joints) + 2.0 for k in range(3)]
    n = len(canon['frames']['t_s'])
    return {'fbx_sha256': FBX_SHA, 'parser_setting': 'fbx_sdk', 'import_offset_rotation': [0.0, 0.0, 0.0],
            'mesh': '/Game/MT/Mocap/t/r1/M',
            'sequence': '/Game/MT/Mocap/t/r1/S', 'skeleton': '/Game/MT/Mocap/t/r1/K',
            'frames': n - 1, 'frame_s': 1 / canon['fps'], 'length_s': (n - 1) / canon['fps'],
            'bounds': {'origin': [(lo[k] + hi[k]) / 2 for k in range(3)], 'extent': [(hi[k] - lo[k]) / 2 for k in range(3)]},
            'bones': bones, 'samples': samples}


def _cmp(canon, m):
    return mi.compare(canon, m, CANON_SHA)


def test_a_faithful_import_passes():
    canon = _canon()
    r = _cmp(canon, _measured(canon))
    assert r['passed'] is True, r
    assert r['coverage'] == {'expected': 3, 'read': 3, 'missing': [], 'extra': [], 'passed': True}
    assert r['pose']['position_cm']['max'] < 1e-9 and r['pose']['local_angle_deg']['max'] < 1e-5


def test_a_scaled_root_fails_on_scale_even_with_exact_positions():
    """The v1 export as Unreal read it: the FBX Null's 100 on bone 0, every bone below it in metres."""
    canon = _canon()
    m = _measured(canon)
    m['bones'][0]['local_s'] = [100.0, 100.0, 100.0]
    for b in m['bones'][1:]:
        b['local_t'] = [c / 100 for c in b['local_t']]
    r = _cmp(canon, m)
    assert r['passed'] is False
    assert r['scale']['local_scale']['worst'] == 'root' and r['scale']['local_scale']['max'] == pytest.approx(99.0)
    assert r['scale']['bone_length_cm']['passed'] is False
    assert r['rest']['position_cm']['passed'] and r['pose']['position_cm']['passed']   # positions alone miss it


def test_a_file_that_declares_metres_fails_on_positions_where_bone_lengths_pass():
    """The mis-unit fixture as Unreal read it: local lengths unchanged, a 100x root, component positions 100x."""
    canon = _canon()
    m = _measured(canon)
    m['bones'][0]['local_s'] = [100.0, 100.0, 100.0]
    for b in m['bones']:
        b['rest_t'] = [100 * c for c in b['rest_t']]
    for sample in m['samples'].values():
        for bone in sample.values():
            bone['t'] = [100 * c for c in bone['t']]
    r = _cmp(canon, m)
    assert r['passed'] is False and r['scale']['bone_length_cm']['passed'] is True
    assert not r['rest']['position_cm']['passed'] and not r['pose']['position_cm']['passed']


@pytest.mark.parametrize('break_it, field', [
    (lambda m: m['bones'].insert(0, {'name': 'Armature', 'parent': None}), 'extra'),
    (lambda m: m['bones'].pop(), 'missing'),
    (lambda m: m['bones'][3].update(parent='spine'), 'reparented'),
])
def test_a_different_skeleton_is_refused_before_any_measurement(break_it, field):
    canon = _canon()
    m = _measured(canon)
    break_it(m)
    r = _cmp(canon, m)
    assert r['passed'] is False and r['skeleton']['passed'] is False and r['skeleton'][field]
    assert 'pose' not in r


def test_a_turned_bone_fails_on_angle():
    canon = _canon()
    m = _measured(canon)
    a = math.radians(0.05)
    off = [math.cos(a / 2), 0.0, 0.0, math.sin(a / 2)]
    head = m['samples']['1']['head']
    head['q'] = ac.quat_from_matrix(ac.mat_mul(ac.matrix_from_quat(head['q']), ac.matrix_from_quat(off)))
    r = _cmp(canon, m)
    assert r['passed'] is False and r['pose']['angle_deg']['worst'] == 'head @ 1'
    assert r['pose']['angle_deg']['max'] == pytest.approx(0.05, abs=1e-6)


@pytest.mark.parametrize('cut', [
    lambda m: m['samples'].clear(),                          # no samples at all: once a pass at max 0
    lambda m: m['samples'].pop('1'),                         # one interior sample missing
    lambda m: m['samples'].update({'3': m['samples']['2']}), # a sample the take does not have
])
def test_coverage_is_the_whole_take_not_the_callers_choice(cut):
    canon = _canon()
    m = _measured(canon)
    cut(m)
    r = _cmp(canon, m)
    assert r['passed'] is False and r['coverage']['passed'] is False


def test_a_wrong_root_translation_on_any_frame_fails():
    """Once only 8 of 316 samples were read; a bad frame 1 passed."""
    canon = _canon()
    m = _measured(canon)
    m['samples']['1']['root']['t'][0] += 1.0
    r = _cmp(canon, m)
    assert r['passed'] is False and r['pose']['position_cm']['worst'] == 'root @ 1'


@pytest.mark.parametrize('poison', [
    lambda m: m['bones'][0].update(local_s=[1.0, float('nan'), 1.0]),   # once dropped by max() before the check
    lambda m: m['bones'][1].update(local_t=[]),                          # once a zero residual through zip()
    lambda m: m['samples']['0']['leg'].update(t=[0.0, float('nan'), 0.0]),
    lambda m: m['samples']['2']['head'].update(q=[1.0, 0.0, 0.0]),
    lambda m: m['samples']['2']['head'].update(ls=['1', 1.0, 1.0]),
])
def test_a_malformed_or_non_finite_measurement_fails(poison):
    canon = _canon()
    m = _measured(canon)
    poison(m)
    r = _cmp(canon, m)
    assert r['passed'] is False and r['non_finite']


def test_a_reference_rotation_that_moves_no_joint_fails():
    """A leaf's rest orientation turned 180 deg moves no measured joint; the rest rotations see it."""
    canon = _canon()
    m = _measured(canon)
    flipped = copy.deepcopy(canon)
    flipped['bones'][2]['rest_rotation'] = [0.0, 0.0, 0.0, 1.0]
    r = _cmp(flipped, m)
    assert r['passed'] is False and r['rest']['angle_deg']['worst'] == 'head'
    assert r['rest']['position_cm']['passed']


def test_animated_scale_on_a_leaf_fails():
    canon = _canon()
    m = _measured(canon)
    m['samples']['2']['head']['ls'] = [1.5, 1.5, 1.5]
    r = _cmp(canon, m)
    assert r['passed'] is False and r['pose']['local_scale_deviation']['worst'] == 'head @ 2'
    assert r['pose']['position_cm']['passed']


def test_a_local_rotation_drift_shared_by_parent_and_child_fails_locally():
    """Component rotations of a child can match while its local rotation does not: checked separately."""
    canon = _canon()
    m = _measured(canon)
    lq = m['samples']['1']['spine']['lq']
    a = math.radians(0.05)
    m['samples']['1']['spine']['lq'] = ac.quat_from_matrix(ac.mat_mul(ac.matrix_from_quat(lq), ac.matrix_from_quat(
        [math.cos(a / 2), math.sin(a / 2), 0.0, 0.0])))
    r = _cmp(canon, m)
    assert r['passed'] is False and r['pose']['local_angle_deg']['worst'] == 'spine @ 1'


@pytest.mark.parametrize('retime', [
    lambda c, m: m.update(frame_s=2 / c['fps'], length_s=2 * m['length_s']),   # the same keys at half speed
    lambda c, m: c.update(fps=60),                                             # the take claims another rate
    lambda c, m: m.update(frames=len(c['frames']['t_s'])),                     # a key count, not intervals
])
def test_timing_is_read_back_not_inferred_from_frame_indices(retime):
    canon = _canon()
    m = _measured(canon)
    retime(canon, m)
    r = _cmp(canon, m)
    assert r['passed'] is False and r['timing']['passed'] is False


@pytest.mark.parametrize('k, grow', [(2, 10.0), (0, -3.0)])
def test_bounds_must_hug_the_joints(k, grow):
    """An oversized proxy (would seed a wrong ScaleBaselines height) or one that misses a joint fails."""
    canon = _canon()
    m = _measured(canon)
    m['bounds']['extent'][k] += grow
    r = _cmp(canon, m)
    assert r['passed'] is False and r['bounds']['passed'] is False
    assert r['pose']['passed'] and r['rest']['passed']


def test_an_editor_refusal_is_not_a_pass():
    r = _cmp(_canon(), {'error': 'import produced []'})
    assert r == {'schema': mi.SCHEMA, 'passed': False, 'refused': 'import produced []'}
    assert mi.expectation(r)['status'] == 'refuted'


def _record(samples=3):
    return {'sha256': {'fbx': FBX_SHA, 'canonical': CANON_SHA}, 'take': {'samples': samples},
            'unreal_expectation': {'status': 'unverified', 'assumes': ['x']}}


def test_the_record_flips_only_on_a_pass():
    canon = _canon()
    good = mi.with_import(_record(), _cmp(canon, _measured(canon)))
    assert good['unreal_expectation']['status'] == 'verified' and good['unreal_expectation']['assumes'] == ['x']
    assert good['unreal_expectation']['scope'] == mi.SCOPE
    bad = _measured(canon)
    bad['frames'] = 0
    assert mi.with_import(_record(), _cmp(canon, bad))['unreal_expectation']['status'] == 'refuted'


@pytest.mark.parametrize('swap', [
    lambda r: r.update(fbx_sha256='a' * 64),                 # another take's import
    lambda r: r.update(canon_sha256='a' * 64),               # compared against another canonical take
    lambda r: r.update(schema=1),                            # an old result shape
    lambda r: r.clear() or r.update(passed=True),            # a bare {'passed': True}
    lambda r: r.update(import_offset_rotation=[0.0, 0.0, 90.0]),   # the turned retarget source, not the take
    lambda r: r.pop('import_offset_rotation'),               # a result that cannot say it was not turned
])
def test_a_result_for_another_file_is_refused(swap):
    canon = _canon()
    r = _cmp(canon, _measured(canon))
    swap(r)
    with pytest.raises(ValueError):
        mi.with_import(_record(), r)


def test_a_pass_over_fewer_samples_than_the_record_is_refused():
    canon = _canon()
    with pytest.raises(ValueError):
        mi.with_import(_record(samples=316), _cmp(canon, _measured(canon)))


class _Lib:
    def __init__(self):
        self.deleted = []

    def does_directory_exist(self, d):
        return True

    def delete_directory(self, d):
        self.deleted.append(d)


@pytest.mark.parametrize('dest', ['/Game/MT/Mocap', '/Game/MT/Mocap/cmu07', '/Game/MT', '/Game/MT/Mocap/cmu07/r1/x',
                                  '/Game/MT/Mocap/../Hero/r1', ''])
def test_the_editor_refuses_a_destination_outside_a_revision_folder(dest):
    lib = _Lib()
    unreal = type('U', (), {'EditorAssetLibrary': lib})
    assert 'error' in mi.editor_clear(unreal, dest) and not lib.deleted
    assert 'error' in mi.editor_import(unreal, 'x.fbx', dest)


def test_the_editor_clears_a_revision_folder():
    lib = _Lib()
    assert mi.editor_clear(type('U', (), {'EditorAssetLibrary': lib}), '/Game/MT/Mocap/cmu07/r1')['existed']
    assert lib.deleted == ['/Game/MT/Mocap/cmu07/r1']


def test_misunit_rewrites_only_the_declared_unit(tmp_path):
    def prop(name, value):
        enc = name.encode()
        return (b'\x00' + len(enc).to_bytes(4, 'little') + enc + b'S\x06\x00\x00\x00doubleS\x06\x00\x00\x00Number'
                b'S\x00\x00\x00\x00D' + __import__('struct').pack('<d', value))
    body = b'HEAD' + prop('UnitScaleFactor', 1.0) + b'MID' + prop('OriginalUnitScaleFactor', 1.0) + b'TAIL'
    src, dst = tmp_path / 'a.fbx', tmp_path / 'b.fbx'
    src.write_bytes(body)
    assert fbx_units.misunit_binary_fbx(str(src), str(dst), 100.0) == [
        ('UnitScaleFactor', 1.0, 100.0), ('OriginalUnitScaleFactor', 1.0, 100.0)]
    out = dst.read_bytes()
    assert len(out) == len(body) and out.startswith(b'HEAD') and out.endswith(b'TAIL')
    assert sum(a != b for a, b in zip(out, body)) <= 4                           # two doubles, nothing else
    with pytest.raises(RuntimeError):
        (tmp_path / 'c.fbx').write_bytes(b'no units here')
        fbx_units.misunit_binary_fbx(str(tmp_path / 'c.fbx'), str(dst), 100.0)


def test_the_recorded_evidence_is_green_for_the_take_and_red_for_the_misunit():
    with open(EVIDENCE, encoding='utf-8') as fh:
        ev = json.load(fh)
    take, mis = ev['take'], ev['declared_metres']
    assert take['schema'] == mi.SCHEMA and take['passed'] is True
    assert take['coverage']['read'] == take['coverage']['expected'] == 316
    assert take['timing']['passed'] and take['bounds']['passed']
    assert mis['passed'] is False
    assert mis['scale']['bone_length_cm']['passed'] is True                       # lengths alone would pass it
    assert mis['rest']['position_cm']['max'] > 100
    assert take['fbx_sha256'] != mis['fbx_sha256'] and take['canon_sha256'] == mis['canon_sha256']
    assert ev['assert_import_scale']['take'].startswith('OK')
    assert not ev['assert_import_scale']['declared_metres'].startswith('OK')
