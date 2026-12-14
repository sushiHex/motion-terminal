"""bvh: the BVH reader and its conversion to the canonical take, pinned by hand-worked fixtures (synthetic text only).

Notation (column vectors, right-handed BVH source, degrees):
    Rx(90): y -> z,  z -> -y      Ry(90): z -> x,  x -> -z      Rz(90): x -> y,  y -> -x
    B = [[0,0,1],[-1,0,0],[0,1,0]]   the Kimodo basis: BVH y-up, +z forward (so +X is left) -> UE +X fwd, +Y right,
                                     +Z up, det -1.  B p = (p.z, -p.x, p.y).
BVH channels are intrinsic in the listed order: `Xrotation Yrotation` is M = Rx . Ry.
"""
import math

import pytest

import acclaim as ac
import bvh

B = [[0, 0, 1], [-1, 0, 0], [0, 1, 0]]
TOL = 1e-9


def _close(a, b, tol=TOL):
    if isinstance(a, (int, float)):
        return abs(a - b) <= tol
    return len(a) == len(b) and all(_close(x, y, tol) for x, y in zip(a, b))


def make(spine_channels='Xrotation Yrotation Zrotation', frames=('0 0 0  0 0 0  0 0 0',), frame_time='0.0333333',
         count=None):
    """Hips (root, 6 channels: pos + Z X Y), Spine (child), Arm (grandchild, End Site), Leg (no channels)."""
    n = len(spine_channels.split())
    body = '\n'.join(frames)
    return """HIERARCHY
ROOT Hips
{
  OFFSET 0 100 0
  CHANNELS 6 Xposition Yposition Zposition Zrotation Xrotation Yrotation
  JOINT Spine
  {
    OFFSET 0 10 0
    CHANNELS %d %s
    JOINT Arm
    {
      OFFSET 0 0 10
      CHANNELS 0
      End Site
      {
        OFFSET 0 0 5
      }
    }
  }
  JOINT Leg
  {
    OFFSET 3 -4 0
    CHANNELS 0
    End Site
    {
      OFFSET 0 -1 0
    }
  }
}
MOTION
Frames: %d
Frame Time: %s
%s
""" % (n, spine_channels, len(frames) if count is None else count, frame_time, body)


def canon(text=None, **kw):
    kw.setdefault('units_cm_per_unit', 1.0)
    return bvh.to_canonical(bvh.parse_bvh(text or make()), B, **kw)


def pos_of(c, name, i=0):
    return ac.forward_kinematics(c, i)[name][0]


def test_parse_structure():
    p = bvh.parse_bvh(make())
    assert [j['name'] for j in p['joints']] == ['Hips', 'Spine', 'Arm', 'Leg']        # End Sites are not bones
    assert [j['parent'] for j in p['joints']] == [None, 'Hips', 'Spine', 'Hips']
    assert p['joints'][0]['channels'] == ['Xposition', 'Yposition', 'Zposition', 'Zrotation', 'Xrotation', 'Yrotation']
    assert p['joints'][1]['channels'] == ['Xrotation', 'Yrotation', 'Zrotation']
    assert p['joints'][2]['channels'] == [] and p['joints'][3]['offset'] == [3.0, -4.0, 0.0]
    assert p['frame_time'] == 0.0333333 and p['frames'] == [[0.0] * 9]


def test_zero_rotations_give_the_rest_pose():
    c = canon()
    # Hips (0,100,0) -> B (0,0,100); Spine +(0,10,0) -> +(0,0,10); Arm +(0,0,10) -> +(10,0,0);
    # Leg +(3,-4,0) -> +(0,-3,-4).
    assert _close(pos_of(c, 'Hips'), [0, 0, 100])
    assert _close(pos_of(c, 'Spine'), [0, 0, 110])
    assert _close(pos_of(c, 'Arm'), [10, 0, 110])
    assert _close(pos_of(c, 'Leg'), [0, -3, 96])
    for bone in c['bones']:
        assert _close(bone['rest_rotation'], [1, 0, 0, 0])
        assert _close(c['frames']['local_q'][bone['name']][0], [1, 0, 0, 0])


def test_ninety_about_bvh_y_on_the_child_moves_the_grandchild():
    # Spine Yrotation 90: Ry(90) maps the Arm offset (0,0,10) to (10,0,0); Arm at BVH (10,110,0); B -> (0,-10,110).
    c = canon(make('Xrotation Yrotation Zrotation', ['0 0 0  0 0 0  0 90 0']))
    assert _close(pos_of(c, 'Spine'), [0, 0, 110])
    assert _close(pos_of(c, 'Arm'), [0, -10, 110])


def test_channel_order_is_honoured():
    # Arm offset (0,0,10). Spine X then Y (M = Rx Ry): Ry z -> x, Rx x -> x  => BVH (10,0,0) -> B (0,-10,0).
    xy = canon(make('Xrotation Yrotation', ['0 0 0  0 0 0  90 90']))
    assert _close(pos_of(xy, 'Arm'), [0, -10, 110])
    # Y then X (M = Ry Rx): Rx z -> -y, Ry y -> y  => BVH (0,-10,0) -> B (0,0,-10).
    yx = canon(make('Yrotation Xrotation', ['0 0 0  0 0 0  90 90']))
    assert _close(pos_of(yx, 'Arm'), [0, 0, 100])


def test_root_channel_order_and_translation():
    # Root Zrotation 90 (Z X Y order, only Z set) with translation (5,6,7). Rz(90): Spine offset (0,10,0) -> (-10,0,0).
    # Hips BVH (5,106,7) -> B (7,-5,106). Spine BVH (5-10,106,7) = (-5,106,7) -> B (7,5,106).
    c = canon(make(frames=['5 6 7  90 0 0  0 0 0']))
    assert _close(pos_of(c, 'Hips'), [7, -5, 106])
    assert _close(pos_of(c, 'Spine'), [7, 5, 106])
    assert _close(c['frames']['pelvis_t'][0], [7, -5, 106])


def test_units_scale_offsets_and_root_translation():
    text = make(frames=['5 6 7  0 0 0  0 0 0'])
    one, big = canon(text), canon(text, units_cm_per_unit=2.54)
    for a, b in zip(one['bones'], big['bones']):
        assert _close(b['rest_offset'], [2.54 * x for x in a['rest_offset']])
    assert _close(big['frames']['pelvis_t'][0], [2.54 * x for x in one['frames']['pelvis_t'][0]])
    assert big['basis']['scale_cm_per_unit'] == 2.54
    assert _close(big['frames']['local_q']['Spine'][0], one['frames']['local_q']['Spine'][0])    # never scaled


def test_output_has_every_key_acclaim_emits():
    asf = """:version 1.10
:name x
:units
  mass 1.0
  length 0.45
  angle deg
:root
  order TX TY TZ RX RY RZ
  axis XYZ
  position 0 0 0
  orientation 0 0 0
:bonedata
  begin
    id 1
    name a
    direction 0 1 0
    length 1
    axis 0 0 0 XYZ
    dof rx
  end
:hierarchy
  begin
    root a
  end
"""
    amc = ":FULLY-SPECIFIED\n:DEGREES\n1\nroot 0 0 0 0 0 0\na 0\n"
    skel = ac.parse_asf(asf)
    ref = ac.to_canonical(skel, ac.parse_amc(amc, skel), B, fps=30)
    got = canon()
    assert set(got) == set(ref)
    assert set(got['frames']) == set(ref['frames'])
    assert set(got['basis']) == set(ref['basis']) and got['space'] == ref['space']
    assert got['schema'] == ref['schema'] and got['units'] == 'cm'
    assert set(got['bones'][0]) == set(ref['bones'][0])
    assert set(got['provenance']) - {'bvh_frame_time'} == set(ref['provenance']) - {'asf_units'}
    ac._check_finite(got, 'canon')
    assert ac.loads(ac.dumps(got)) == got


def test_time_fps_and_trim():
    c = canon(make(frames=['0 0 0  0 0 0  0 0 0', '0 0 0  0 0 0  0 0 0', '0 0 0  0 0 0  0 0 0'], frame_time='0.04'))
    assert _close(c['fps'], 25.0) and c['fps_provenance'] == 'unverified'
    assert c['frames']['source_frame'] == [0, 1, 2] and _close(c['frames']['t_s'], [0, 0.04, 0.08])
    assert ac.duration_s(c) == pytest.approx(0.08)
    assert canon(make(frames=['0 0 0  0 0 0  0 0 0'] * 3), fps=30)['fps'] == 30
    t = bvh.to_canonical(bvh.parse_bvh(make(frames=['0 0 0  0 0 0  0 0 0'] * 3)), B, units_cm_per_unit=1.0,
                         source_frames=[1, 2])
    assert t['frames']['source_frame'] == [1, 2] and t['frames']['t_s'][0] == 0
    with pytest.raises(bvh.BvhError):
        bvh.to_canonical(bvh.parse_bvh(make()), B, units_cm_per_unit=1.0, source_frames=[0, 5])


def test_local_q_is_sign_continuous():
    # Spine X 170 then 190: the second quaternion's raw sign flips; sign continuity keeps the dot product positive.
    c = canon(make(frames=['0 0 0  0 0 0  170 0 0', '0 0 0  0 0 0  190 0 0']))
    a, b = c['frames']['local_q']['Spine']
    assert sum(x * y for x, y in zip(a, b)) > 0


def test_basis_is_checked_as_acclaim_does():
    p = bvh.parse_bvh(make())
    with pytest.raises(ac.AcclaimError):                                  # det +1 (a mirror) refused
        bvh.to_canonical(p, [[0, 0, 1], [1, 0, 0], [0, 1, 0]], units_cm_per_unit=1.0)
    with pytest.raises(ac.AcclaimError):
        bvh.to_canonical(p, [[1, 1, 0], [0, 1, 0], [0, 0, 1]], units_cm_per_unit=1.0)
    assert bvh.to_canonical(p, [[0, 0, 1], [1, 0, 0], [0, 1, 0]], units_cm_per_unit=1.0,
                            allow_any_handedness=True)['basis']['det'] == 1
    for bad in (0, -1.0, float('nan')):
        with pytest.raises(bvh.BvhError):
            bvh.to_canonical(p, B, units_cm_per_unit=bad)
    with pytest.raises(ac.AcclaimError):
        bvh.to_canonical(p, B, units_cm_per_unit=1.0, fps=0)


def test_wrong_value_count_per_frame_raises():
    with pytest.raises(bvh.BvhError) as e:
        bvh.parse_bvh(make(frames=['0 0 0  0 0 0  0 0']))
    assert e.value.reason == 'channel_count' and e.value.state == 'unsupported'


@pytest.mark.parametrize('edit', [
    lambda t: t.replace('Frames: 1', 'Frames: 2'),                                       # frame count mismatch
    lambda t: t.replace('0 0 0  0 0 0  0 0 0', '0 0 0  0 0 0  0 nan 0'),
    lambda t: t.replace('0 0 0  0 0 0  0 0 0', '0 0 0  0 0 0  0 inf 0'),
    lambda t: t.replace('JOINT Arm', 'JOINT Spine'),                                      # duplicate joint name
    lambda t: t.replace('Xrotation Yrotation Zrotation', 'Xrotation Yrotation Wrotation'),
    lambda t: t.replace('Xrotation Yrotation Zrotation', 'Xrotation Xrotation Zrotation'),
    lambda t: t.replace('CHANNELS 3', 'CHANNELS 4'),
    lambda t: t.replace('Frame Time: 0.0333333', 'Frame Time: 0'),
    lambda t: t.replace('Frame Time: 0.0333333', 'Frame Time: abc'),
    lambda t: t.replace('MOTION', ''),
    lambda t: t.replace('HIERARCHY', 'SKELETON'),
    lambda t: t.replace('  OFFSET 3 -4 0\n', ''),                                          # joint without OFFSET
    lambda t: t.replace('OFFSET 0 100 0', 'OFFSET 0 100'),
    lambda t: t.replace('Frames: 1', 'Frames: 0').replace('0 0 0  0 0 0  0 0 0\n', ''),
])
def test_malformed_input_is_refused(edit):
    with pytest.raises(bvh.BvhError):
        bvh.parse_bvh(edit(make()))


def test_unbalanced_and_second_root_refused():
    text = make()
    with pytest.raises(bvh.BvhError):
        bvh.parse_bvh(text.replace('\nMOTION', '\n}\nMOTION'))
    with pytest.raises(bvh.BvhError):
        bvh.parse_bvh(text.replace('\nMOTION', 'ROOT Two\n{\nOFFSET 0 0 0\nCHANNELS 0\n}\nMOTION'))
    with pytest.raises(bvh.BvhError):
        bvh.parse_bvh(text.replace('  JOINT Leg\n  {', '  JOINT Leg\n'))                   # missing {
