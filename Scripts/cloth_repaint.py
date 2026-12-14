"""Free the garment particles a leg walks through: from review renders made with --cloth-particles, the particles
whose animated position goes inside a LEG cloth collision body (the waist body is where a belt row rests) deeper than
their painted max distance leaves room for, and the max distance each needs to be pushed clear.

    python Scripts/cloth_repaint.py --hero ParagonGrux <review dir> [<review dir> ...]           # the plan
    python Scripts/cloth_repaint.py --hero ParagonGrux <review dir> ... --apply                  # paint and save

Why: a particle with max distance m is held within m of its animated (skinned) position, so where a thigh passes
through that position by more than m - thickness, collision and max distance cannot both hold and the skin wins
(mocap_review.feasibility). Grux's Grux_APEX pins or holds to 1 cm sixteen particles 10-42 cm below his pelvis that his
thighs pass through by up to 16.9 cm on the CMU takes: the flap sits in his thighs there whatever the collision
settings (round 9, #90). The plan gives each such particle the deepest it went plus the thickness and MARGIN_CM, so the
collision bodies can push it out; the belt row and every particle a leg never reaches keep their paint.

The attach line is never freed (cloth_attach: each panel's top edge of particles the art holds within 1 cm) and is
painted kinematic. Round 9 freed every held particle of Grux's front panel, its top row among them: that piece had no
kinematic particle left, so no tethers (Grux_APEX 244 -> 67), and its top slid over his thigh and waist colliders
(review round 11: "attachment points ... sliding around on the outside of the belt", "too light and loose").

--apply runs UHeroDynamicsTools.SetClothMaxDistances in the editor (the paint tool's own path: the painting mask when
there is one, the render vertices' contributions, the inverse masses and tethers rebuilt), saves the skeletal mesh
package and writes the change into the hero profile (secondary.cloth_paint, a counted override with each particle's
value before and after), so it can be re-applied or undone.
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

MARGIN_CM = 2.0          # beyond the deepest seen: a take's frames sample the motion, the next take goes deeper
KINEMATIC_CM = 0.1       # the engine's kinematic threshold (HeroDynamics::PinnedReachCm)


def plan(runs, bodies, thickness_cm=1.0, margin_cm=MARGIN_CM, asset=None, keep=None):
    """{asset: {particle: {'before', 'after', 'deepest_cm', 'where': [run, frame], 'body'}}} over runs ([(name,
    samples)], each sample with 'tm' and a 'cloth_state' carrying particles) against bodies (the cloth collision bodies;
    the pelvis-role one left out). A particle is planned when depth + thickness > its max distance, unless keep
    ({asset: particles}) holds it: the attach line (cloth_attach), which is never freed."""
    import cloth_rest
    import hit_reaction_core as core
    legs = [b for b in bodies if b.get('role') != 'pelvis']
    deep = {}
    md = {}
    for name, samples in runs:
        for s in samples:
            shapes = [(b['bone'], sh) for b in legs for sh in core.body_tapered(b, s['tm'])]
            for a in (s.get('cloth_state') or {}).get('assets') or []:
                if asset and a['name'] != asset or not a.get('xyz'):
                    continue
                md[a['name']] = a['max_distance']
                for i, m in enumerate(a['max_distance']):
                    p = a['xyz'][3 * i:3 * i + 3]
                    d, bone = max(((cloth_rest.depth(p, sh), b) for b, sh in shapes), default=(-math.inf, None))
                    key = (a['name'], i)
                    if d > deep.get(key, (-math.inf,))[0]:
                        deep[key] = (d, bone, name, s['k'])
    out = {}
    for (name, i), (d, bone, run, k) in sorted(deep.items()):
        before = md[name][i]
        if d + thickness_cm <= before or i in set((keep or {}).get(name) or ()):
            continue
        out.setdefault(name, {})[i] = {'before': before, 'after': float(math.ceil(d + thickness_cm + margin_cm)),
                                       'deepest_cm': round(d, 2), 'body': bone, 'where': [run, k]}
    return out


def profile_entry(planned, runs, why):
    """The profile's record of a repaint (secondary.cloth_paint): {asset: {'particles': {i: [before, after]}}, 'from':
    the runs, 'why'}."""
    return {'assets': {a: {'particles': {str(i): [p['before'], p['after']] for i, p in sorted(ps.items())}}
                       for a, ps in sorted(planned.items())},
            'from': sorted(runs), 'margin_cm': MARGIN_CM, 'why': why}


def attach_plan(runs, profile):
    """({asset: attach-line particles}, {asset: {particle: {'before', 'after': 0.0, 'attach': True}}}): the attach
    line of each recorded asset (cloth_attach.layout, from the first run carrying its particles, the art's paint read
    through the profile's repaint record) and the pins that make each of its particles kinematic again, judged on the
    paint as it is now (cloth_attach.current_paint: a run older than the last repaint does not show it)."""
    import cloth_attach
    keep, pins = {}, {}
    names = sorted({a['name'] for _n, ss in runs for s in ss for a in (s.get('cloth_state') or {}).get('assets') or []
                    if a.get('xyz')})
    for name in names:
        for _n, ss in runs:
            lay = cloth_attach.layout(ss, name, profile)
            if lay is None:
                continue
            md = cloth_attach.current_paint(name, next(
                a['max_distance'] for s in ss for a in (s.get('cloth_state') or {}).get('assets') or []
                if a['name'] == name and a.get('max_distance')), profile)
            keep[name] = lay['attach']
            got = cloth_attach.plan_attach(lay, md)
            if got:
                pins[name] = {i: dict(p, attach=True, deepest_cm=None, body=None, where=None) for i, p in got.items()}
            break
    return keep, pins


def merge_entry(old, planned, runs, why):
    """The profile's repaint record (profile_entry's shape) with `planned` applied over the `old` one: each particle
    keeps the art's value as its 'before' (the oldest record's), takes the new 'after', and leaves the record when it is
    painted back to the art's value."""
    assets = {a: dict(v.get('particles') or {}) for a, v in ((old or {}).get('assets') or {}).items()}
    for a, ps in planned.items():
        rec = assets.setdefault(a, {})
        for i, p in ps.items():
            art = rec[str(i)][0] if str(i) in rec else p['before']
            if p['after'] == art:
                rec.pop(str(i), None)
            else:
                rec[str(i)] = [art, p['after']]
    return {'assets': {a: {'particles': dict(sorted(ps.items(), key=lambda kv: int(kv[0])))}
                       for a, ps in sorted(assets.items()) if ps},
            'from': sorted(set((old or {}).get('from') or []) | set(runs)), 'margin_cm': MARGIN_CM, 'why': why}


def _load(d, short):
    """(run name, the body's samples, last per frame) of one review directory."""
    import mocap_review as mv
    with open(os.path.join(d, 'samples.json')) as f:
        return os.path.basename(d.rstrip('/\\')), mv.last_per_frame(json.load(f).get(short) or [])


def main(argv):
    import dyn_hero
    import mocap_review as mv
    apply = '--apply' in argv
    argv = [a for a in argv if a != '--apply']
    rig, dirs = dyn_hero.hero_arg(argv)
    h = dyn_hero.resolve(rig)
    runs = [_load(d, h['short']) for d in dirs]
    if not any(s.get('cloth_state', {}).get('assets') for _n, ss in runs for s in ss):
        raise SystemExit('no particles recorded: render the takes with mocap_review.py --cloth-particles')
    keep, pins = attach_plan(runs, h['profile'])
    planned = plan(runs, mv.cloth_bodies(h), keep=keep)
    for a, ps in pins.items():
        planned.setdefault(a, {}).update(ps)
    for a, line in sorted(keep.items()):
        print('CLOTH_REPAINT %s attach line (never freed, painted kinematic): %s' % (a, line))
    for a, ps in sorted(planned.items()):
        print('CLOTH_REPAINT %s: %d particles' % (a, len(ps)))
        for i, p in sorted(ps.items(), key=lambda kv: -(kv[1]['deepest_cm'] if kv[1]['deepest_cm'] is not None
                                                         else math.inf)):
            if p.get('attach'):
                print('  particle %3d max distance %5.2f -> %5.1f cm (attach line)' % (i, p['before'], p['after']))
                continue
            print('  particle %3d max distance %5.2f -> %5.1f cm (deepest %.2f cm in %s, %s frame %s)' % (
                i, p['before'], p['after'], p['deepest_cm'], p['body'], p['where'][0], p['where'][1]))
    if not apply or not planned:
        return 0
    import hero_onboard
    ops = hero_onboard._ops()
    for a, ps in sorted(planned.items()):
        idx = sorted(ps)
        got = ops.py("unreal.HeroDynamicsTools.set_cloth_max_distances(unreal.load_asset(%r), %r, %r, %r)\n"
                     % (h['mesh'], a, idx, [ps[i]['after'] for i in idx]), timeout=600)
        got = json.loads(got) if isinstance(got, str) else got
        if not isinstance(got, dict) or not got.get('ok'):
            raise SystemExit('CLOTH_REPAINT %s failed: %s' % (a, got))
        print('CLOTH_REPAINT %s via %s: kinematic %s -> %s, tethers geodesic %s euclidean %s' % (
            a, got['via'], got['kinematic_before'], got['kinematic_after'], got['tethers_geodesic'],
            got['tethers_euclidean']))
    saved = ops.py("unreal.EditorAssetLibrary.save_asset(%r, only_if_is_dirty=False)\n" % h['mesh'], timeout=600)
    print('CLOTH_REPAINT saved %s: %s' % (h['mesh'], saved))
    path = os.path.join(os.path.dirname(HERE), 'HeroProfiles', '%s.json' % rig)
    with open(path, encoding='utf-8') as f:
        prof = json.load(f)
    entry = merge_entry(prof['secondary'].get('cloth_paint'), planned, [n for n, _s in runs],
                        'particles a leg walks through deeper than their max distance leaves room for: collision '
                        'and max distance cannot both hold there, and the skin wins; the attach line (each panel\'s '
                        'top edge of held particles, cloth_attach) is never freed and is painted kinematic, so its '
                        'tethers hold the cloth below it (cloth_repaint)')
    prof['secondary']['cloth_paint'] = entry
    prof.setdefault('overrides', {})['secondary.cloth_paint'] = {'by': 'tuning', 'value': entry, 'why': entry['why']}
    prof['override_count'] = len(prof['overrides'])
    with open(path, 'w', encoding='utf-8') as f:
        json.dump(prof, f, indent=1, sort_keys=True)
        f.write('\n')
    print('CLOTH_REPAINT recorded in %s' % path)
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
