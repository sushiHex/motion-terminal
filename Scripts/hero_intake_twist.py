# Twist helper sampling: runs INSIDE the editor (unreal_mcp run_file). Read-only: loads assets, never saves or edits
# one, and writes nothing but the JSON at HIT_OUT. Self-contained (imports nothing from Scripts/), so it runs the same
# from any checkout. Decides nothing: twist_helpers.fit_all reads its output.
#
#     client.run_file('.../Scripts/hero_intake_twist.py', HIT_ROOT='/Game/<Pack>', HIT_MESH='/Game/.../SK_X',
#                     HIT_ROLES={'clavicle_r': ..., 'upperarm_r': ..., 'lowerarm_r': ..., 'hand_r': ..., ...},
#                     HIT_OUT='<abs path>.json')
#
# Samples, per side, the clavicle's parent and every bone from the clavicle down to the hand (the hand included, the
# fingers not): the arm bones, their twist helpers and anything else hanging off the arm, i.e. the helpers and every
# competing driver (clavicle, upper arm, forearm, hand). Every AnimSequence under HIT_ROOT tagged with the mesh's
# skeleton (sorted by path, at most HIT_MAX_SEQUENCES; the rest listed), HIT_SAMPLES + 1 evenly spaced samples each.
# Output:
#   {'mesh', 'skeleton', 'roles', 'parents': {bone: parent} (the mesh's whole hierarchy), 'bones': [sampled],
#    'ref_local': {bone: {'t': [x, y, z], 'q': [w, x, y, z]}},
#    'sequences': [{'path', 'skeleton' (as loaded), 'additive' (its additive type), 'ref_pose_type', 'ref_pose_seq',
#                   'retarget_source', 'retarget_source_asset', 'num_frames', 'length_s',
#                   'tracks': {bone: bool} (an authored track in the clip), 'in_pose': {bone: bool} (the evaluated pose
#                   has the bone), 'times': [s], 'frames': [{bone: [w, x, y, z] local}]}],
#    'not_sampled': [path], 'errors': [str]}
# A property the editor does not expose is recorded as {'error': <text>}, never guessed.
import json

import unreal

MAX_SEQUENCES = 1000
SAMPLES = 32


def _tag(ad, key):
    v = ad.get_tag_value(key)
    return str(v).split("'")[1].split('.')[0] if v and "'" in str(v) else (str(v).split('.')[0] if v else None)


def _path(obj):
    return obj.get_path_name().split('.')[0] if obj else None


def _prop(obj, name):
    try:
        v = obj.get_editor_property(name)
    except Exception as e:      # recorded, not hidden: the key says what this editor build did not expose
        return {'error': '%s: %s' % (type(e).__name__, e)}
    if v is None:
        return None
    if hasattr(v, 'get_path_name'):
        return _path(v)
    return str(v)


def _arm_bones(parents, roles):
    """Per side: the clavicle's parent, and the clavicle's subtree down to the hand (hand kept, below it not)."""
    kids = {}
    for b, p in parents.items():
        kids.setdefault(p, []).append(b)
    out = []
    for s in 'lr':
        top = roles.get('clavicle_' + s) or roles.get('upperarm_' + s)
        hand = roles.get('hand_' + s)
        if not top or top not in parents:
            continue
        if parents.get(top):
            out.append(parents[top])
        stack = [top]
        while stack:
            b = stack.pop()
            out.append(b)
            if b != hand:
                stack.extend(kids.get(b, []))
    return sorted(set(out))


def sample(root, mesh_path, roles, out_path, max_sequences=MAX_SEQUENCES, samples=SAMPLES):
    errors = []
    mesh = unreal.load_asset(mesh_path)
    if mesh is None or mesh.skeleton is None:
        raise RuntimeError('no skeletal mesh with a skeleton at %s' % mesh_path)
    skeleton = _path(mesh.skeleton)
    swm = unreal.SkinWeightModifier()
    if not swm.set_skeletal_mesh(mesh):
        raise RuntimeError('SkinWeightModifier refused %s' % mesh_path)
    parents = {}
    for n in [str(x) for x in swm.get_all_bone_names()]:
        p = str(mesh.get_bone_parent(n))
        parents[n] = None if p in ('None', '') else p
    bones = _arm_bones(parents, roles)
    ape, space = unreal.AnimPoseExtensions, unreal.AnimPoseSpaces
    ref = ape.get_reference_pose(mesh.skeleton)
    ref_names = {str(n) for n in ape.get_bone_names(ref)}
    ref_local = {}
    for b in bones:
        if b not in ref_names:
            errors.append('reference pose has no %s' % b)
            continue
        x = ape.get_bone_pose(ref, b, space.LOCAL)
        t, r = x.translation, x.rotation
        ref_local[b] = {'t': [t.x, t.y, t.z], 'q': [r.w, r.x, r.y, r.z]}   # copied out at once
    reg = unreal.AssetRegistryHelpers.get_asset_registry()
    paths = sorted(str(ad.package_name) for ad in reg.get_assets_by_path(root, recursive=True)
                   if str(ad.asset_class_path.asset_name) == 'AnimSequence' and _tag(ad, 'Skeleton') == skeleton)
    opts = unreal.AnimPoseEvaluationOptions()
    out = {'mesh': mesh_path, 'skeleton': skeleton, 'roles': roles, 'parents': parents, 'bones': bones,
           'ref_local': ref_local, 'sequences': [], 'not_sampled': paths[max_sequences:], 'errors': errors}
    for p in paths[:max_sequences]:
        seq = unreal.load_asset(p)
        if seq is None:
            errors.append('could not load %s' % p)
            continue
        tracks = {str(t) for t in unreal.AnimationLibrary.get_animation_track_names(seq)}
        length = seq.get_play_length()
        rec = {'path': p, 'skeleton': _prop(seq, 'skeleton'), 'additive': _prop(seq, 'additive_anim_type'),
               'ref_pose_type': _prop(seq, 'ref_pose_type'), 'ref_pose_seq': _prop(seq, 'ref_pose_seq'),
               'retarget_source': _prop(seq, 'retarget_source'),
               'retarget_source_asset': _prop(seq, 'retarget_source_asset'),
               'num_frames': unreal.AnimationLibrary.get_num_frames(seq), 'length_s': length,
               'tracks': {b: b in tracks for b in bones}, 'in_pose': None, 'times': [], 'frames': []}
        for i in range(samples + 1):
            t = length * i / samples
            pose = ape.get_anim_pose_at_time(seq, t, opts)
            names = {str(n) for n in ape.get_bone_names(pose)}
            have = {b: b in names for b in bones}
            rec['in_pose'] = have if rec['in_pose'] is None else {b: rec['in_pose'][b] and have[b] for b in bones}
            fr = {}
            for b in bones:
                if have[b]:
                    r = ape.get_bone_pose(pose, b, space.LOCAL).rotation
                    fr[b] = [r.w, r.x, r.y, r.z]
            rec['times'].append(t)
            rec['frames'].append(fr)
        out['sequences'].append(rec)
    with open(out_path, 'w') as f:
        json.dump(out, f, indent=1, sort_keys=True)
    unreal.log('HERO_INTAKE_TWIST ' + json.dumps({'root': root, 'mesh': mesh_path, 'out': out_path,
                                                  'sequences': len(out['sequences']), 'bones': len(bones),
                                                  'not_sampled': len(out['not_sampled']), 'errors': len(errors)}))


_root = globals().pop('HIT_ROOT', None)
_mesh = globals().pop('HIT_MESH', None)
_roles = globals().pop('HIT_ROLES', None)
_out = globals().pop('HIT_OUT', None)
_max = globals().pop('HIT_MAX_SEQUENCES', None)
_n = globals().pop('HIT_SAMPLES', None)
if _root and _mesh and _roles and _out:
    sample(_root, _mesh, dict(_roles), _out, int(_max or MAX_SEQUENCES), int(_n or SAMPLES))
