"""Twist helper evidence, standalone and side-effect free: sample a pack's own clips in the running editor into ONE
JSON file you name, and/or fit that file offline. Writes no profile, saves no asset, keys nothing.

    python Scripts/twist_sample.py /Game/<Pack> <out.json> [--mesh /Game/.../SK_X] [--max N] [--samples N]
    python Scripts/twist_sample.py --fit <out.json> [--profile HeroProfiles/<Pack>.json]

The first form reads HeroProfiles/<Pack>.json (read-only) for the arm roles and the primary mesh (--mesh overrides
the mesh), runs hero_intake_twist.py in the editor over every AnimSequence on that mesh's skeleton under the root and
writes only <out.json>. Run it from PowerShell: Git Bash rewrites /Game/... arguments.
The second form prints, per candidate helper, what twist_helpers.fit_all would record (retain or the reason it
declines, with the fit's numbers), from the file alone; nothing is written. --profile is read for the roles and for
the parts that hang off a helper (a helper hosting one is refused).
"""
import argparse
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__))).replace('\\', '/')
SAMPLER = REPO + '/Scripts/hero_intake_twist.py'
TIMEOUT_S = 1800


def _profile(path):
    with open(path, 'rb') as f:
        return json.loads(f.read().decode('utf-8-sig'))


def sample(root, out, mesh=None, max_sequences=None, samples=None, client=None):
    rig = root.rstrip('/').rsplit('/', 1)[-1]
    doc = _profile(os.path.join(REPO, 'HeroProfiles', rig + '.json'))
    mesh = mesh or (doc.get('primary') or {}).get('mesh')
    if not mesh:
        raise SystemExit('no primary mesh in HeroProfiles/%s.json: pass --mesh' % rig)
    out = os.path.abspath(out).replace('\\', '/')
    cfg = dict(HIT_ROOT=root, HIT_MESH=mesh, HIT_ROLES=doc['roles'], HIT_OUT=out)
    if max_sequences:
        cfg['HIT_MAX_SEQUENCES'] = int(max_sequences)
    if samples:
        cfg['HIT_SAMPLES'] = int(samples)
    if client is None:
        import unreal_mcp
        with unreal_mcp.Client(timeout=TIMEOUT_S) as c:
            c.run_file(SAMPLER, timeout=TIMEOUT_S, **cfg)
    else:
        client.run_file(SAMPLER, timeout=TIMEOUT_S, **cfg)
    with open(out) as f:
        got = json.load(f)
    seqs = got['sequences']
    summary = {'out': out, 'mesh': got['mesh'], 'skeleton': got['skeleton'], 'sequences': len(seqs),
               'not_sampled': len(got['not_sampled']), 'errors': got['errors'][:10],
               'additive': sum(1 for s in seqs if 'AAT_NONE' not in str(s.get('additive'))),
               'tracks': {b: sum(1 for s in seqs if s['tracks'].get(b)) for b in got['bones']}}
    print('TWIST_SAMPLE ' + json.dumps(summary, sort_keys=True))
    return got


def fit(path, profile=None):
    import twist_helpers
    with open(path) as f:
        sampled = json.load(f)
    doc = _profile(profile) if profile else {}
    roles = doc.get('roles') or sampled['roles']
    entries = twist_helpers.fit_all(sampled, roles, sampled['parents'], doc)
    for e in entries:
        print('TWIST_FIT ' + json.dumps(e, sort_keys=True))
    return entries


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('args', nargs='*')
    ap.add_argument('--mesh')
    ap.add_argument('--max', type=int)
    ap.add_argument('--samples', type=int)
    ap.add_argument('--fit')
    ap.add_argument('--profile')
    a = ap.parse_args(argv)
    if a.fit:
        fit(a.fit, a.profile)
        return 0
    if len(a.args) != 2 or not a.args[0].startswith('/Game/'):
        raise SystemExit('usage: python Scripts/twist_sample.py /Game/<Pack> <out.json> [--mesh ...] | --fit <json>')
    sample(a.args[0], a.args[1], a.mesh, a.max, a.samples)
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
