"""Refit a hero's cloth collision bodies so the garment has room where it hangs from the body, and add the bodies its
hem meets that the roles have none for (the feet). With the editor up, from PowerShell:

    python Scripts/cloth_room.py --hero ParagonGrux <review dir> [<review dir> ...]            # the plan
    python Scripts/cloth_room.py --hero ParagonGrux <review dir> ... --apply                    # record it

The review dirs are renders made with mocap_review.py --cloth-particles (their samples carry the cloth's particles).

Why: one tapered capsule per limb (collider_autofit.skin_capsule, the intake fit) has one circle per cross-section
and one straight taper, so where a thigh's weights take in the glute its hip end is the oval's long half-axis, lifted
to cover the widest band: Grux's is 24.48 cm where his thigh's median radius is 14.73 cm. The front loincloth piece
hangs from a pinned row at the hip, and in round 12 the thigh and waist bodies held its second to fourth rows 7-18 cm
up and out from where they hang, from the first frame (front piece 7.15 / 14.03 cm mean over a straight hang, walk /
Charleston; 2.79 cm into the belly where the strip between the pinned row and the lifted one buckled in).

The refit (collider_autofit.skin_bodies) covers each body's skin with several tapered capsules (BODY_PIECES along it,
two across an oval), each giving way to the garment's movable rest particles and to the rows hung from its pinned
rows as that body's bone sees them over the recorded takes (cloth_attach.attach_path): a point inside the skin itself
constrains nothing (the leg is there; no collider can make room). Each body's uncovered skin is reported: that is
where the cloth can now sink in. Chaos takes spheres, capsules and tapered capsules, any number per body, from an
added collision source (SkeletalMeshComponentPhysics.cpp, the source's cache), so the bodies stay tapered capsules.

The feet: the roles give the cloth no foot body (hit_reaction_core.CLOTH_ROLES), and the hem's deepest vertex was in a
foot on the recorded takes (foot_l to 10.1 cm, foot_r to 7.7 cm over rounds 9-12). A foot has no aim bone on every
rig (Grux has no ball), so its body runs along its own skin's long axis (collider_autofit.principal_segment).
Hands and arms: no recorded frame put the cloth's deepest vertex in one, so none is added (FOOT_ROLES says which).

--apply writes the result into the hero profile (secondary.cloth_room, a counted override with the runs it came from),
which hit_reaction_core.cloth_collision_spec then builds: rebuild the asset with hero_onboard --stage physics --only,
then the dynamics ABP the physics stage removes with dynamics_graph.py --hero <Rig>. The
skin points read are dumped to Saved/MotionTerminalTests/cloth_room_<Rig>.json.
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

FOOT_ROLES = ('foot_l', 'foot_r')
DOMINANT = 0.5          # hero_intake_fit.DOMINANT: a vertex belongs to a region its bones carry this much of


def parts(profile):
    """[(role, bone, aim bone or None, segment name)]: the cloth roles (hit_reaction_core.CLOTH_ROLES), then the feet."""
    import hit_reaction_core as core
    roles = profile['roles']
    out = []
    for role, aim_role, seg in core.CLOTH_ROLES:
        aim = roles.get(aim_role)
        aim = aim[0] if isinstance(aim, list) and aim else aim
        if roles.get(role) and aim:
            out.append((role, roles[role], aim, seg))
    out += [(r, roles[r], None, 'foot') for r in FOOT_ROLES if roles.get(r)]
    return out


def fit(profile, hierarchy, skin_of, ref_tms, garment, paths):
    """{role: {'bone', 'segment': [a, b], 'fit': skin_bodies' result, 'elements': [explicit tapered elements],
    'old': {'uncovered', 'path_depth_cm'} for a body the roles already had}} over parts(profile). skin_of(bones): the
    body's own surface points of a region (reference pose, component space); garment: [(xyz, thickness)] the movable
    rest particles; paths: {bone: [(xyz, thickness)]} the rows hung from the pinned ones as each bone sees them."""
    import collider_autofit as af
    import hit_reaction_core as core
    chains = [{'bones': p.get('bones') or []} for p in (profile.get('secondary') or {}).get('parts') or []]
    old = {b['role']: b for b in core.cloth_collision_spec(dict(profile, secondary=dict(
        profile.get('secondary') or {}, cloth_room=None)), ref_tms)['bodies']}
    out = {}
    for role, bone, aim, seg in parts(profile):
        pts = skin_of(af.segment_region(profile['roles'], hierarchy, chains, bone))
        if len(pts) < 20:
            continue
        a, b = (ref_tms[bone][:3], ref_tms[aim][:3]) if aim else af.principal_segment(pts)
        g = garment + paths.get(bone, [])
        got = af.skin_bodies(pts, a, b, garment=g or None)
        if got is None:
            continue
        elems = [dict(core.skin_element(c, ref_tms[bone]), **{'from': 'room:%s' % seg}) for c in got['capsules']]
        row = {'bone': bone, 'segment': [[round(x, 3) for x in a], [round(x, 3) for x in b]], 'fit': got,
               'elements': elems}
        if role in old:
            caps = _capsules(old[role], ref_tms[bone])
            # only the path points clear of the skin: one inside it (or within its thickness) is the leg itself, which no body makes room in
            # (round 13 printed 12.07 cm here over every point, the leg's own included, beside 0.99 for the fit's)
            outs = af._band_outlines(pts, a, b, af.SKIN_BANDS, af.SKIN_SECTORS)
            pth = [p for p, t in paths.get(bone, []) if af.skin_depth(p, outs, a, b) <= -t]
            row['old'] = {'uncovered': af.coverage(_outline_points(pts, a, b), caps),
                          'path_depth_cm': round(max((-min(af._tapered_out(p, c['near'], c['far'], *c['radius_cm'])
                                                          for c in caps) for p in pth), default=0.0), 2)}
            row['path_depth_cm'] = round(max((-min(af._tapered_out(p, c['near'], c['far'], *c['radius_cm'])
                                                   for c in got['capsules']) for p in pth), default=0.0), 2)
        out[role] = row
    return out


def _outline_points(pts, a, b):
    """The band outline points skin_bodies measures coverage on, for comparing the old body on the same points."""
    import collider_autofit as af
    out = []
    for o in af._band_outlines(pts, a, b, af.SKIN_BANDS, af.SKIN_SECTORS):
        out += [af.add(o['q'], af.add(af.scale(o['u'], x), af.scale(o['v'], y))) for x, y in o['outline']]
    return out


def _capsules(body, bone_tm):
    """A spec body's tapered elements as component-space capsules ({'near', 'far', 'radius_cm'})."""
    import collider_autofit as af
    out = []
    for e in body['elements']:
        if 'center' not in e:
            continue
        c = af.add(bone_tm[:3], af.qrot(bone_tm[3:], e['center']))
        ax = af.qrot(af.qmul(bone_tm[3:], e['rotation_xyzw']), [0.0, 0.0, 1.0])
        h = e['length_cm'] / 2.0
        out.append({'near': af.sub(c, af.scale(ax, h)), 'far': af.add(c, af.scale(ax, h)),
                    'radius_cm': [e['radius_cm'], e.get('radius_end_cm', e['radius_cm'])]})
    return out


def lines(rig, result):
    """The plan as CLOTH_ROOM text lines."""
    out = []
    for role, r in sorted(result.items()):
        f = r['fit']
        caps = ', '.join('piece %d lobe %+d %.2f / %.2f cm' % (c['piece'], c['lobe'], c['radius_cm'][0],
                                                              c['radius_cm'][1]) for c in f['capsules'])
        g = [c.get('garment') or {} for c in f['capsules']]
        ins = f.get('in_skin') or {}
        out.append('CLOTH_ROOM %s %s (%s): %d capsules [%s]; oval %.2f; skin uncovered max %.2f cm, %.1f%% of outline '
                   'points over 1 cm; garment points constraining %d (deepest left in a capsule %.2f cm); inside the '
                   'skin itself %d, up to %.2f cm deep (the leg is there: the art\'s limit, no body is cut for them)' % (
                       rig, role, r['bone'], len(f['capsules']), caps, f['oval'], f['uncovered']['max_cm'],
                       100 * f['uncovered']['share_over_1cm'], sum(x.get('points', 0) for x in g),
                       max([x.get('inside_cm', 0.0) for x in g] or [0.0]), ins.get('points', 0), ins.get('max_cm', 0.0)))
        if 'old' in r:
            out.append('CLOTH_ROOM %s %s: the hung rows\' path outside the skin at most %.2f cm inside the bodies now '
                       '(was %.2f); skin uncovered max %.2f cm now (was %.2f)' % (
                           rig, role, r['path_depth_cm'], r['old']['path_depth_cm'], f['uncovered']['max_cm'],
                           r['old']['uncovered']['max_cm']))
    return out


def profile_entry(result, runs, band_cm):
    """The profile's record (secondary.cloth_room)."""
    return {'bodies': {role: {'bone': r['bone'], 'elements': r['elements'], 'uncovered': r['fit']['uncovered'],
                              'path_depth_cm': r.get('path_depth_cm')} for role, r in sorted(result.items())},
            'from': sorted(runs), 'band_cm': band_cm,
            'why': 'room for the garment where it hangs: each body several tapered capsules following its skin '
                   '(collider_autofit.skin_bodies), clear of the rows hung from the pinned ones over the recorded '
                   'takes, plus the feet the hem reached (cloth_room)'}


def main(argv):
    import cloth_attach
    import dyn_hero
    import hero_onboard
    import hero_onboard_core
    import mocap_review as mv
    apply = '--apply' in argv
    argv = [x for x in argv if x != '--apply']
    rig, dirs = dyn_hero.hero_arg(argv)
    h = dyn_hero.resolve(rig)
    prof = h['profile']
    ops = hero_onboard._ops()
    parents = hero_onboard_core.skeleton_parents(hero_onboard.describe_skeleton(h['skeleton']))
    hierarchy = {'parents': parents, 'bones': list(parents)}
    ref = hero_onboard._ref_tms(h)
    dump = {'skin': {}}

    def skin_of(bones):
        # the intake's own call (hero_intake_fit.skin_points): the region's bones as names, the same dominance; no
        # comprehension in an editor script (hero_onboard._ref_tms: it may not see the script's names)
        got = ops.py("unreal.HeroDynamicsTools.skin_points(unreal.load_asset(%r), list(map(unreal.Name, %r)), %r)\n"
                     % (h['mesh'], [str(b) for b in bones], DOMINANT), timeout=600)
        got = json.loads(got) if isinstance(got, str) else got
        if not isinstance(got, dict) or not got.get('ok'):
            raise SystemExit('CLOTH_ROOM skin points %s: %s' % (bones, str(got)[:300]))
        xyz = got['xyz']
        dump['skin'][bones[0]] = xyz
        return [xyz[i:i + 3] for i in range(0, len(xyz), 3)]

    pts = ops.py("unreal.HeroDynamicsTools.garment_points(unreal.load_asset(%r))\n" % h['mesh'], timeout=600)
    pts = json.loads(pts) if isinstance(pts, str) else pts
    garment = [(a['xyz'][3 * i:3 * i + 3], a['thickness_cm']) for a in pts['assets']
               for i, m in enumerate(a['max_distance']) if m > 0.0]
    runs = []
    for d in dirs:
        with open(os.path.join(d, 'samples.json')) as f:
            runs.append((os.path.basename(d.rstrip('/\\')), mv.last_per_frame(json.load(f).get(h['short']) or [])))
    if not any(s.get('cloth_state', {}).get('assets') for _n, ss in runs for s in ss):
        raise SystemExit('no particles recorded: render the takes with mocap_review.py --cloth-particles')
    paths = {}
    thick = {a['name']: a['thickness_cm'] for a in pts['assets']}
    for _role, bone, _aim, _seg in parts(prof):
        for _n, ss in runs:
            for name, th in thick.items():
                paths.setdefault(bone, []).extend((p, th) for p in cloth_attach.attach_path(ss, name, prof, bone,
                                                                                             ref[bone]))
    result = fit(prof, hierarchy, skin_of, ref, garment, paths)
    for line in lines(rig, result):
        print(line)
    dump['result'] = result
    out = os.path.join(dyn_hero.RECORDS, 'cloth_room_%s.json' % rig)
    with open(out, 'w', encoding='utf-8') as f:
        json.dump(dump, f)
    print('CLOTH_ROOM wrote %s' % out)
    if not apply:
        return 0
    path = os.path.join(os.path.dirname(HERE), 'HeroProfiles', '%s.json' % rig)
    with open(path, encoding='utf-8') as f:
        doc = json.load(f)
    entry = profile_entry(result, [n for n, _s in runs], cloth_attach.ROOM_BAND_CM)
    doc['secondary']['cloth_room'] = entry
    doc.setdefault('overrides', {})['secondary.cloth_room'] = {'by': 'tuning', 'value': entry, 'why': entry['why']}
    doc['override_count'] = len(doc['overrides'])
    with open(path, 'w', encoding='utf-8') as f:
        json.dump(doc, f, indent=1, sort_keys=True)
        f.write('\n')
    print('CLOTH_ROOM recorded in %s: now hero_onboard.py --hero %s --stage physics --only, then dynamics_graph.py '
          '--hero %s' % (path, rig, rig))
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
