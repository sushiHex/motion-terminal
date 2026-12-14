"""Host tests for Scripts/mocap_correct.py: the floor drift fitted from the labelled plants and removed as revision 2.

The synthetic take: root -> lfoot, rfoot (ankle at the root, the foot segment 10 ASF units down), toes at its end. At
rest the toes joint is the lowest joint, so the source's heel and ball points sit at the root height minus 10 units;
with the root at TY = 10 units every planted point is at clearance 0, and a root TY of 10 + d units reads d * s cm.
"""
import json
import os

import pytest

import acclaim as ac
import mocap_correct as mc
import mocap_receive as mr

S = ac.CM_PER_UNIT
N = 61
SLOPE_CM = 6.0 / (N - 1)                       # the planted feet rise 6 cm over the take
LABELS = {'clip': 'c', 'contacts': [{'foot': 'r', 'landmark': 'both', 'source_frames': [1, 15]},
                                    {'foot': 'l', 'landmark': 'both', 'source_frames': [20, 40]},
                                    {'foot': 'r', 'landmark': 'both', 'source_frames': [45, 61]}]}
UNITS = ':version 1.10\n:name fixture\n:units\n  mass 1.0\n  length 0.45\n  angle deg\n:documentation\n  fixture\n'


def _asf(order):
    text = UNITS + ':root\n   order %s\n   axis XYZ\n   position 0 0 0\n   orientation 0 0 0\n' % ' '.join(order)
    text += ':bonedata\n'
    for i, (name, direction, length) in enumerate((('lfoot', '0 -1 0', 10), ('ltoes', '0 0 1', 1),
                                                   ('rfoot', '0 -1 0', 10), ('rtoes', '0 0 1', 1)), 1):
        text += '  begin\n     id %d\n     name %s\n     direction %s\n     length %s\n     axis 0 0 0 XYZ\n  end\n' % (
            i, name, direction, length)
    text += ':hierarchy\n  begin\n    root lfoot rfoot\n    lfoot ltoes\n    rfoot rtoes\n  end\n'
    return text


def _amc(order, ty_of):
    text = '#!OML:ASF fixture\n:FULLY-SPECIFIED\n:DEGREES\n'
    for f in range(1, N + 1):
        values = {'tx': '1.5', 'ty': '%.6f' % ty_of(f), 'tz': '-2.25', 'rx': '0', 'ry': '0', 'rz': '0'}
        text += '%d\nroot %s\n' % (f, ' '.join(values[c.lower()] for c in order))
    return text


def _take(order=('TX', 'TY', 'TZ', 'RX', 'RY', 'RZ'), rise_cm=SLOPE_CM):
    asf = _asf(order)
    amc = _amc(order, lambda f: 10.0 + rise_cm * (f - 1) / S)
    skel = ac.parse_asf(asf)
    return asf, amc, skel


def _canon(asf, amc):
    skel = ac.parse_asf(asf)
    return ac.to_canonical(skel, ac.parse_amc(amc, skel), [[0, 0, 1], [-1, 0, 0], [0, 1, 0]], fps=120)


def test_the_planted_clearance_after_correction_is_zero_in_every_window():
    asf, amc, skel = _take()
    canon = _canon(asf, amc)
    knots = mc.floor_drift(canon, LABELS)
    assert [k[0] for k in knots] == sorted(set(k[0] for k in knots)) and len(knots) == 3
    assert [k[1] for k in knots] == sorted(k[1] for k in knots) and knots[-1][1] > knots[0][1] + 2
    after = mc.window_heights(_canon(asf, mc.correct_amc(amc, skel, knots, S)), LABELS)
    assert len(after) == 3
    for w in after:
        assert abs(w['height_cm']) < 0.1


def test_only_the_root_vertical_channel_changes_by_exactly_the_drift():
    asf, amc, skel = _take()
    knots = [(10.0, 1.0), (50.0, 5.0)]
    out = mc.correct_amc(amc, skel, knots, S)
    a, b = amc.splitlines(), out.splitlines()
    assert len(a) == len(b)
    frame = 0
    for x, y in zip(a, b):
        if x.isdigit():
            frame = int(x)
        if x.startswith('root'):
            tx, ty = x.split(), y.split()
            assert [t for i, t in enumerate(tx) if i != 2] == [t for i, t in enumerate(ty) if i != 2]
            assert float(tx[2]) - float(ty[2]) == pytest.approx(mc.drift_at(knots, frame) / S, abs=1e-6)
        else:
            assert x == y


def test_drift_at_is_piecewise_linear_and_held_flat():
    knots = [(10.0, 1.0), (30.0, 5.0)]
    assert mc.drift_at(knots, 0) == 1.0 and mc.drift_at(knots, 99) == 5.0
    assert mc.drift_at(knots, 20) == pytest.approx(3.0)


def test_zero_drift_returns_identical_text():
    asf, amc, skel = _take()
    assert mc.correct_amc(amc, skel, [(1.0, 0.0), (61.0, 0.0)], S) == amc


def test_fewer_than_two_windows_refuses():
    asf, amc, _ = _take()
    one = dict(LABELS, contacts=LABELS['contacts'][:1])
    with pytest.raises(ValueError):
        mc.floor_drift(_canon(asf, amc), one)


def test_a_channel_order_with_ty_not_first_still_corrects_the_right_column():
    order = ('RX', 'RY', 'RZ', 'TZ', 'TX', 'TY')
    asf, amc, skel = _take(order)
    canon = _canon(asf, amc)
    knots = mc.floor_drift(canon, LABELS)
    out = mc.correct_amc(amc, skel, knots, S)
    first_a = [l for l in amc.splitlines() if l.startswith('root')][-1].split()
    first_b = [l for l in out.splitlines() if l.startswith('root')][-1].split()
    assert first_a[1:6] == first_b[1:6] and first_a[6] != first_b[6]
    for w in mc.window_heights(_canon(asf, out), LABELS):
        assert abs(w['height_cm']) < 0.1


def _delivery(tmp_path):
    asf, amc, _ = _take()
    d = tmp_path / 'r1'
    (d / 'take').mkdir(parents=True)
    (d / 'take' / 'x.asf').write_bytes(asf.encode())
    (d / 'take' / 'x.amc').write_bytes(amc.encode())
    manifest = {'batch': 'b', 'revision': 1, 'supersedes': None, 'exchange': 'simulated',
                'source': {'kind': 'library', 'library': 'cmu', 'subject': '0'},
                'intended_use': ['derivatives'], 'skeleton_map': 'maps/cmu.json',
                'clips': [{'id': 'c', 'format': 'asf_amc', 'files': {'asf': 'take/x.asf', 'amc': 'take/x.amc'},
                           'sha256': {'asf': mr.sha256_bytes(asf.encode()), 'amc': mr.sha256_bytes(amc.encode())},
                           'fps_source': 120, 'source_frames': [1, N], 'brief': 'a fixture take'}],
                'disclosed_defects': []}
    (d / 'manifest.json').write_text(json.dumps(manifest))
    labels = tmp_path / 'labels.json'
    labels.write_text(json.dumps(LABELS))
    return d / 'manifest.json', labels, manifest


def test_make_revision_writes_revision_2_superseding_1_and_refuses_a_non_empty_dir(tmp_path):
    manifest, labels, m1 = _delivery(tmp_path)
    out = tmp_path / 'r2'
    record = mc.make_revision(str(manifest), str(labels), str(out))
    m2 = mr.load_manifest(str(out / 'manifest.json'))
    assert m2['revision'] == 2 and m2['supersedes'] == 1
    assert mc.LABEL in m2['clips'][0]['brief']
    assert m2['clips'][0]['sha256']['asf'] == m1['clips'][0]['sha256']['asf']
    assert m2['clips'][0]['sha256']['amc'] != m1['clips'][0]['sha256']['amc']
    for kind in ('asf', 'amc'):
        data = (out / m2['clips'][0]['files'][kind]).read_bytes()
        assert mr.sha256_bytes(data) == m2['clips'][0]['sha256'][kind]
    on_disk = json.loads((out / 'correction.json').read_text())
    assert on_disk['r1_sha256'] == m1['clips'][0]['sha256'] and on_disk == json.loads(json.dumps(record))
    assert all(abs(w['after_cm']) < 0.1 and w['before_cm'] > w['after_cm'] for w in on_disk['windows'])
    with pytest.raises(FileExistsError):
        mc.make_revision(str(manifest), str(labels), str(out))
