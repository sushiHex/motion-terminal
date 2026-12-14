"""A dense chain's link radii measured offline from a mesh dump, by the rule hero_intake_fit applies in the editor
(collider_autofit.link_radius on each bone's dominated vertices, bind pose), for a profile whose cached intake fit
predates the measurement. It prints the fit's 'links' entries; regenerating the profile from a fit that carries them
writes colliders.chains.<root>.link_radius_cm (collider_autofit.build). A re-intake measures the same in the editor.

    python Scripts/dense_link_radii.py <mesh dump .json> <intake fit .json> <profile .json>

The mesh dump: {'bones': [...], 'ref_cs': [[tx, ty, tz, qx, qy, qz, qw] per bone, component space, bind pose],
'sections': [{'pos': [[x, y, z] per vertex, bind pose], 'w': [{bone: weight} per vertex]}]}. Every section counts,
as in the editor's fit. Chains measured: the profile's chains that carry link_radius_cm, or every chain when none does.
"""
import json
import sys

import collider_autofit as _af


def measure(mesh, fit, bones):
    """[{'bone', 'radius_cm', 'samples'}] for one chain (bones in order): each bone's link to the next bone, the last
    to its kept tail's end (the fit's chain tails), against the vertices whose largest weight is that bone."""
    ref = {b: v[:3] for b, v in zip(mesh['bones'], mesh['ref_cs'])}
    own = {}
    for s in mesh['sections']:
        for p, w in zip(s['pos'], s['w']):
            if w:
                own.setdefault(max(w, key=w.get), []).append(p)
    tails = (fit.get('chains', {}).get(bones[0]) or {}).get('tails') or []
    ends = [ref[b] for b in bones[1:]] + [t['end_cs'] for t in tails[:1]]
    return [dict(_af.link_radius(ref[b], e, own.get(b, [])), bone=b) for b, e in zip(bones, ends)]


def main(argv):
    with open(argv[0]) as f:
        mesh = json.load(f)
    with open(argv[1]) as f:
        fit = json.load(f)
    with open(argv[2]) as f:
        prof = json.load(f)
    specs = prof['colliders']['chains']
    roots = [r for r, s in specs.items() if s.get('link_radius_cm')] or \
        [r for r, s in specs.items() if s.get('kind') != 'flap']
    bones = {c['root']: c['bones'] for c in prof['chains']}
    out = {r: measure(mesh, fit, bones[r]) for r in sorted(roots) if r in bones}
    for r, links in out.items():
        print('%s link radii %s cm (samples %s); profile %s' % (
            r, [l['radius_cm'] for l in links], [l['samples'] for l in links], specs[r].get('link_radius_cm')))
    print(json.dumps(out))
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
