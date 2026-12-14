"""The standalone twist sampler (hero_intake_twist.py in the editor, twist_sample.py on the host): what it records per
clip, and that it writes nothing but the file it is given."""
import importlib
import json
import os
import sys
from types import SimpleNamespace

import pytest

PARENTS = {'root': None, 'spine_03': 'root', 'clavicle_r': 'spine_03', 'upperarm_r': 'clavicle_r',
           'lowerarm_r': 'upperarm_r', 'hand_r': 'lowerarm_r', 'index_01_r': 'hand_r',
           'upperarm_twist_01_r': 'upperarm_r', 'lowerarm_twist_01_r': 'lowerarm_r', 'head': 'spine_03'}
ROLES = {'clavicle_r': 'clavicle_r', 'upperarm_r': 'upperarm_r', 'lowerarm_r': 'lowerarm_r', 'hand_r': 'hand_r'}


def _v(x, y, z):
    return SimpleNamespace(x=x, y=y, z=z)


def _xf(w=1.0):
    return SimpleNamespace(translation=_v(1.0, 2.0, 3.0), rotation=SimpleNamespace(w=w, x=0.0, y=0.0, z=0.0))


class _Seq:
    def __init__(self, path, tracks, additive='AdditiveAnimationType.AAT_NONE', missing=()):
        self.path, self.tracks, self.additive, self.missing = path, tracks, additive, missing

    def get_play_length(self):
        return 1.0

    def get_editor_property(self, name):
        if name == 'skeleton':
            return SimpleNamespace(get_path_name=lambda: '/Game/P/S.S')
        if name == 'additive_anim_type':
            return self.additive
        if name == 'retarget_source':
            raise AttributeError('no such property')
        return None


def _stub(seqs):
    mesh = SimpleNamespace(skeleton=SimpleNamespace(get_path_name=lambda: '/Game/P/S.S'),
                           get_bone_parent=lambda n: PARENTS[n] or 'None')
    assets = {'/Game/P/SK': mesh}
    assets.update({s.path: s for s in seqs})
    ads = [SimpleNamespace(package_name=s.path, asset_class_path=SimpleNamespace(asset_name='AnimSequence'),
                           get_tag_value=lambda k: "Skeleton'/Game/P/S.S'") for s in seqs]

    class Pose:
        def __init__(self, seq=None):
            self.seq = seq

    def names(pose):
        miss = pose.seq.missing if pose.seq else ()
        return [b for b in PARENTS if b not in miss]
    logs = []
    unreal = SimpleNamespace(
        load_asset=assets.get, log=logs.append,
        SkinWeightModifier=lambda: SimpleNamespace(set_skeletal_mesh=lambda m: True,
                                                   get_all_bone_names=lambda: list(PARENTS)),
        AnimPoseExtensions=SimpleNamespace(get_reference_pose=lambda sk: Pose(), get_bone_names=names,
                                           get_bone_pose=lambda pose, b, space: _xf(),
                                           get_anim_pose_at_time=lambda seq, t, o: Pose(seq)),
        AnimPoseSpaces=SimpleNamespace(LOCAL='local'), AnimPoseEvaluationOptions=lambda: None,
        AssetRegistryHelpers=SimpleNamespace(get_asset_registry=lambda: SimpleNamespace(
            get_assets_by_path=lambda root, recursive=True: ads)),
        AnimationLibrary=SimpleNamespace(get_animation_track_names=lambda s: list(s.tracks),
                                         get_num_frames=lambda s: 30))
    return unreal, logs


def _sampler(monkeypatch, seqs):
    unreal, logs = _stub(seqs)
    monkeypatch.setitem(sys.modules, 'unreal', unreal)
    import hero_intake_twist
    return importlib.reload(hero_intake_twist), logs


def test_the_sampler_records_track_presence_pose_membership_and_clip_context(tmp_path, monkeypatch):
    seqs = [_Seq('/Game/P/A', ['upperarm_r', 'upperarm_twist_01_r']),
            _Seq('/Game/P/B', ['upperarm_r'], additive='AdditiveAnimationType.AAT_LOCAL_SPACE_BASE',
                 missing=('upperarm_twist_01_r',))]
    mod, logs = _sampler(monkeypatch, seqs)
    out = tmp_path / 's.json'
    mod.sample('/Game/P', '/Game/P/SK', ROLES, str(out), samples=4)
    got = json.loads(out.read_text())
    assert os.listdir(tmp_path) == ['s.json']                       # nothing else written
    assert got['bones'] == sorted(['spine_03', 'clavicle_r', 'upperarm_r', 'lowerarm_r', 'hand_r',
                                   'upperarm_twist_01_r', 'lowerarm_twist_01_r'])     # no fingers, no head
    assert got['parents'] == PARENTS and got['skeleton'] == '/Game/P/S'
    a, b = got['sequences']
    assert a['tracks']['upperarm_twist_01_r'] is True and b['tracks']['upperarm_twist_01_r'] is False
    assert a['in_pose']['upperarm_twist_01_r'] is True and b['in_pose']['upperarm_twist_01_r'] is False
    assert 'upperarm_twist_01_r' not in b['frames'][0] and len(a['frames']) == 5 and a['times'][-1] == 1.0
    assert 'LOCAL_SPACE_BASE' in b['additive'] and a['skeleton'] == '/Game/P/S'
    assert 'error' in a['retarget_source']                          # not exposed: recorded, not guessed
    assert a['frames'][0]['upperarm_r'] == [1.0, 0.0, 0.0, 0.0]
    assert 'HERO_INTAKE_TWIST' in logs[-1]


def test_the_host_driver_reads_the_profile_and_writes_only_the_named_file(tmp_path, monkeypatch, capsys):
    import twist_sample
    calls = []

    class Client:
        def run_file(self, path, timeout=None, **cfg):
            calls.append((path, cfg))
            with open(cfg['HIT_OUT'], 'w') as f:
                json.dump({'mesh': cfg['HIT_MESH'], 'skeleton': 'S', 'roles': cfg['HIT_ROLES'], 'parents': PARENTS,
                           'bones': ['upperarm_twist_01_r'], 'ref_local': {}, 'not_sampled': [], 'errors': [],
                           'sequences': [{'additive': 'AdditiveAnimationType.AAT_NONE',
                                          'tracks': {'upperarm_twist_01_r': True}}]}, f)
    out = tmp_path / 'phase.json'
    twist_sample.sample('/Game/ParagonPhase', str(out), client=Client())
    path, cfg = calls[0]
    assert path.endswith('/Scripts/hero_intake_twist.py')
    assert cfg['HIT_ROOT'] == '/Game/ParagonPhase' and cfg['HIT_MESH'].startswith('/Game/ParagonPhase/')
    assert cfg['HIT_ROLES']['upperarm_r'] == 'upperarm_r' and cfg['HIT_OUT'] == str(out).replace('\\', '/')
    assert os.listdir(tmp_path) == ['phase.json']
    line = capsys.readouterr().out
    assert 'TWIST_SAMPLE' in line and '"upperarm_twist_01_r": 1' in line
    with pytest.raises(SystemExit):
        twist_sample.main(['ParagonPhase', str(out)])                # a mangled /Game path is refused
