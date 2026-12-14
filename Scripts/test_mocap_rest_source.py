"""editor_ref_pose reads the skeletal mesh's own reference pose, the one the IK retargeter starts from
(IKRetargetProcessor.cpp:43), not the shared USkeleton's, and reports how far the skeleton's sits from it."""
from types import SimpleNamespace

import mocap_retarget as mr


def _xf(t, q=(1.0, 0.0, 0.0, 0.0)):
    return SimpleNamespace(translation=SimpleNamespace(x=t[0], y=t[1], z=t[2]),
                           rotation=SimpleNamespace(w=q[0], x=q[1], y=q[2], z=q[3]),
                           scale3d=SimpleNamespace(x=1.0, y=1.0, z=1.0))


MESH = [('root', None, (0.0, 0.0, 0.0)), ('pelvis', 'root', (0.0, 0.0, 100.0)),
        ('upperarm_l', 'pelvis', (10.0, 0.0, 40.0))]
# the shared skeleton keeps another mesh's arm 3 cm higher and has a bone this mesh lacks
SKELETON = {'root': (0.0, 0.0, 0.0), 'pelvis': (0.0, 0.0, 100.0), 'upperarm_l': (10.0, 0.0, 43.0),
            'weapon': (0.0, 0.0, 0.0)}


class _Comp:
    def set_skinned_asset_and_update(self, mesh, reinit):
        self.mesh = mesh

    def get_num_bones(self):
        return len(MESH)

    def get_bone_name(self, i):
        return MESH[i][0]

    def get_parent_bone(self, name):
        return next(p for n, p, _ in MESH if n == name) or 'None'

    def get_ref_pose_transform(self, i):
        return _xf(MESH[i][2])


def _unreal():
    mesh = SimpleNamespace(get_editor_property=lambda k: 'skel', get_path_name=lambda: '/Game/H/SK_H')

    def compose(a, b):              # translation-only stand-in for A then B
        t = (a.translation.x + b.translation.x, a.translation.y + b.translation.y, a.translation.z + b.translation.z)
        return _xf(t)
    return SimpleNamespace(
        load_asset=lambda p: mesh, new_object=lambda cls: _Comp(), SkeletalMeshComponent=object,
        MathLibrary=SimpleNamespace(compose_transforms=compose),
        AnimPoseSpaces=SimpleNamespace(LOCAL='local', WORLD='world'),
        AnimPoseExtensions=SimpleNamespace(
            get_reference_pose=lambda sk: 'ref', get_bone_names=lambda ref: list(SKELETON),
            get_ref_bone_pose=lambda ref, name, space: _xf(SKELETON[name])))


def test_the_rest_comes_from_the_mesh_not_the_shared_skeleton():
    got = mr.editor_ref_pose(_unreal(), '/Game/H/SK_H')
    by = {b['name']: b for b in got['bones']}
    assert [b['name'] for b in got['bones']] == ['root', 'pelvis', 'upperarm_l']      # the mesh's bones only
    assert by['upperarm_l']['local_t'] == [10.0, 0.0, 40.0]                             # the mesh's, not 43
    assert by['upperarm_l']['t'] == [10.0, 0.0, 140.0]                                  # down the mesh's hierarchy
    assert by['root']['parent'] is None and by['upperarm_l']['parent'] == 'pelvis'
    assert got['skeleton_delta'] == {'t_cm': 3.0, 'r_deg': 0.0, 'missing': []}


def test_a_mesh_with_no_bones_refuses():
    u = _unreal()

    class Empty(_Comp):
        def get_num_bones(self):
            return 0
    u.new_object = lambda cls: Empty()
    assert 'error' in mr.editor_ref_pose(u, '/Game/H/SK_H')
