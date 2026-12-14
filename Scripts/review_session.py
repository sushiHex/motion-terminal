"""The review render of one or more takes, in the one order that works: one command.

    python Scripts/mt.py review <tag> <batch> <revision> <clip> [<batch> <revision> <clip> ...] [--dry-run]

The steps, for the takes given (the editor must be up, `mt.py editor start`):

    bake       mocap_intake.py <batch> <rev> --resume              once per batch revision, FIRST: the strap build
                                                                    rewrites the hero profile, and the retarget stage's
                                                                    key includes the profile
    strap      strap_cloth.py --hero <Rig> --build                 each body whose profile has strap cloth; a rebuild
                                                                    drops the paint of its clothing assets (keeping the
                                                                    asked falloff), so a re-run always starts clean
    rebuild    dynamics_graph.py --hero <Rig>                      each body whose built dynamics rig is out of date
                                                                    (what `mt.py build <Rig>` runs; the final render
                                                                    refuses such a rig); after the strap build, which
                                                                    rewrites the profile the rig is checked against,
                                                                    and before any render, so a failure costs none
    hair      hair_cloth.py --hero <Rig> --build                  each body whose profile enables secondary.hair_cloth
                                                                    and whose build is stale (hair_cloth.stale, offline:
                                                                    its record's request digest and both assets on
                                                                    disk); before the reference renders, which render
                                                                    the duplicate too
    hem       garment_hem.py --hero <Rig> --build                 each body whose profile has secondary.garment_hem:
                                                                    probe the mesh (read-only) and plan the corrective
                                                                    both renders draw
    reference  mocap_review.py <batch> <rev> <clip> --no-dynamics  each take; refuses a mesh with the falloff painted
    paint      cloth_falloff.py --hero <Rig> --paint               each body with a recorded falloff, AFTER every
                                                                    reference render (they refuse a painted mesh)
    final      mocap_review.py <batch> <rev> <clip> --cloth-particles --tag <tag>   each take

Which bodies need the strap build and the paint comes from the batch cast (mocap_cast) and each body's profile
(secondary.strap_cloth enabled, secondary.cloth_falloff asked), never from a name. A body without either is only baked
and rendered. The first failing step stops the run and is named with its exit code; nothing is left that a re-run
cannot start from (a half-done strap build is retried enabled, a painted mesh is rebuilt before the references). The
reference renders carry no tag: the final render reads them by their fixed directory.

`plan` is the whole sequencing logic, pure; `run` only starts the processes. --dry-run prints the plan.
"""
import json
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

TAG = re.compile(r'[A-Za-z0-9][A-Za-z0-9_-]{0,40}')     # as mocap_review's --tag


def wants_strap_build(profile):
    """True when the profile has strap cloth the review renders: enabled, or enabled before a build that did not
    finish (a retry of the build restores it)."""
    import strap_cloth
    rec = strap_cloth.setting(profile)
    return bool(rec and (rec.get('enabled') or rec.get(strap_cloth.BUILDING)))


def wants_paint(profile):
    """True when the profile asks for a cloth falloff (secondary.cloth_falloff.assets) on the strap cloth it builds."""
    import cloth_falloff
    return wants_strap_build(profile) and bool(cloth_falloff.check_spec(cloth_falloff.spec_of(profile)))


def wants_hem(profile):
    """True when the profile asks for the garment hem corrective (secondary.garment_hem)."""
    return bool(((profile or {}).get('secondary') or {}).get('garment_hem'))


def stale_rigs(bodies):
    """The bodies whose built dynamics rig the final render would refuse as out of date (mocap_review.built_hub): the
    same dyn_gate.build_problems on the build manifest on disk, so offline. A body without a dynamics ABP is not
    rendered with dynamics and is left out. (The spawn-roots comparison in built_hub needs the skeleton, so only the
    final render sees that one.)"""
    import dyn_gate
    import dyn_hero
    out = []
    for b in bodies:
        h = dyn_hero.resolve(b)
        if not h.get('abp_class'):
            continue
        build = None
        if os.path.isfile(h['manifest']):
            with open(h['manifest']) as f:
                build = json.load(f)
        if dyn_gate.build_problems(build, h['rig'], h['abp_class'], h['profile']):
            out.append(b)
    return out


def stale_hair(bodies):
    """The bodies whose enabled hair cloth (secondary.hair_cloth) must be built before the renders: hair_cloth.stale,
    offline. A profile whose entry is refused raises (ValueError), naming it, before anything runs."""
    import dyn_hero
    import hair_cloth
    out = []
    for b in bodies:
        h = dyn_hero.resolve(b)
        entry = hair_cloth.entry_of(h['profile'])
        if entry and entry.get('enabled') and hair_cloth.stale(h):
            out.append(b)
    return out


def plan(takes, casts, profiles, tag, stale=(), hair=()):
    """[(name, label, argv)] in the order that works. takes: [(batch, revision, clip)]; casts: {batch: [body]} (each
    batch's bodies, mocap_cast); profiles: {body: hero profile}; stale: the bodies whose dynamics rig must be rebuilt
    first (stale_rigs); hair: the bodies whose hair cloth must be built (stale_hair); argv: the script name and its
    arguments (run with python, from this directory). ValueError for takes it cannot place."""
    if not takes:
        raise ValueError('no takes: python Scripts/mt.py review <tag> <batch> <revision> <clip> [...]')
    if not TAG.fullmatch(tag or ''):
        raise ValueError('a tag is letters, digits, _ or -, at most 41: %r' % (tag,))
    if len(set(takes)) != len(takes):
        raise ValueError('a take is named twice: %s' % (takes,))
    bodies = []
    for batch, _rev, _clip in takes:
        if batch not in casts:
            raise ValueError('no cast for batch %s' % batch)
        bodies += [b for b in casts[batch] if b not in bodies]
    missing = [b for b in bodies if b not in profiles]
    if missing:
        raise ValueError('no profile for %s' % ', '.join(missing))
    rendered = [b for b in bodies if wants_strap_build(profiles[b])]
    painted = [b for b in rendered if wants_paint(profiles[b])]
    steps = []
    for batch, rev in dict.fromkeys((b, r) for b, r, _c in takes):
        steps.append(('bake', '%s r%d' % (batch, rev), ['mocap_intake.py', batch, str(rev), '--resume']))
    for b in rendered:
        steps.append(('strap', b, ['strap_cloth.py', '--hero', b, '--build']))
    for b in bodies:
        if b in stale:
            steps.append(('rebuild', b, ['dynamics_graph.py', '--hero', b]))
    for b in bodies:
        if b in hair:
            steps.append(('hair', b, ['hair_cloth.py', '--hero', b, '--build']))
    for b in bodies:
        if wants_hem(profiles[b]):
            steps.append(('hem', b, ['garment_hem.py', '--hero', b, '--build']))
    for batch, rev, clip in takes:
        steps.append(('reference', '%s r%d %s' % (batch, rev, clip),
                      ['mocap_review.py', batch, str(rev), clip, '--no-dynamics']))
    for b in painted:
        steps.append(('paint', b, ['cloth_falloff.py', '--hero', b, '--paint']))
    for batch, rev, clip in takes:
        steps.append(('final', '%s r%d %s' % (batch, rev, clip),
                      ['mocap_review.py', batch, str(rev), clip, '--cloth-particles', '--tag', tag]))
    return steps


def parse(argv):
    """(tag, takes, dry_run) from `<tag> <batch> <rev> <clip> [...] [--dry-run]`; ValueError on anything else."""
    dry = '--dry-run' in argv
    rest = [a for a in argv if a != '--dry-run']
    if len(rest) < 4 or (len(rest) - 1) % 3:
        raise ValueError('usage: python Scripts/mt.py review <tag> <batch> <revision> <clip> '
                         '[<batch> <revision> <clip> ...] [--dry-run]')
    takes = []
    for i in range(1, len(rest), 3):
        batch, rev, clip = rest[i:i + 3]
        if not rev.isdigit():
            raise ValueError('revision must be a number, got %r' % rev)
        takes.append((batch, int(rev), clip))
    return rest[0], takes, dry


def run(steps, call, out=print):
    """Run each step through `call(argv list) -> exit code`; stop at the first failure. Returns the exit code."""
    total = len(steps)
    for n, (name, label, argv) in enumerate(steps, 1):
        out('review %d/%d %s %s: python Scripts/%s' % (n, total, name, label, ' '.join(argv)))
        code = call([sys.executable, os.path.join(HERE, argv[0])] + argv[1:])
        if code:
            out('review: step %d/%d FAILED: %s %s (exit code %s). Fix it and run the same command again: every step '
                'before it is safe to repeat.' % (n, total, name, label, code))
            return code
    out('review: %d steps done' % total)
    return 0


def main(argv):
    import dyn_hero
    import mocap_cast
    import quiet_subprocess
    try:
        tag, takes, dry = parse(argv)
        casts = {b: mocap_cast.batch_bodies(b) for b in dict.fromkeys(t[0] for t in takes)}
        profiles = {n: dyn_hero.resolve(n)['profile'] for n in dict.fromkeys(n for c in casts.values() for n in c)}
        steps = plan(takes, casts, profiles, tag, stale_rigs(profiles), stale_hair(profiles))
    except ValueError as e:
        print(e)
        return 2
    if dry:
        for n, (name, label, argv) in enumerate(steps, 1):
            print('%d. %s %s: python Scripts/%s' % (n, name, label, ' '.join(argv)))
        return 0
    return run(steps, quiet_subprocess.call)


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
