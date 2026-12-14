"""Hero intake, the run: from a normal shell with the editor up, profile each content root into HeroProfiles/<rig>.json.

    python Scripts/hero_intake.py [--accept-parts] /Game/<PackA> [/Game/<PackB> ...]

Per root, over one session on the editor's MCP server (unreal_mcp): hero_intake_gather.py collects facts in the editor
(run_file; read-only); every AnimBlueprint on the primary skeleton is read with this project's own
MotionTerminal.AnimGraphTools.ReadAnimGraph for the stock audit; hero_intake_core.profile decides. Overrides already in a
profile (counted, hand-made decisions) are carried into the regenerated one. Profiles carry no timestamps, so a re-run with nothing changed
rewrites identical bytes; the script reports whether each file changed.
A re-intake never silently changes WHICH parts a body simulates (#116: a rule change could start simulating parts of a
body whose motion was already accepted): when the regenerated profile adds or removes a simulated part
(hero_intake_core.parts_change), a HERO_INTAKE_PARTS line names each with its reason, the profile on disk is left as it
was (file: refused) and the run exits 1. --accept-parts writes it anyway. A first intake (no profile yet) is not checked.
The same holds for the fitted twist helpers (twist_helpers.helper_changes): a HERO_INTAKE_TWIST_CHANGE line, refused
unless --accept-twist, which records the decision on the entry.
What other tools wrote under secondary (hero_intake_core.carry_tool_blocks: strap cloth, cloth falloff, belt plates,
cloth paint and room) is carried into the regenerated profile as it was (HERO_INTAKE_CARRIED).
The rig id is the root's last path segment: no rig name lives in this code (test_hero_intake_core.py greps).
"""
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import collider_autofit  # noqa: E402
import hero_intake_core as core  # noqa: E402
import twist_helpers  # noqa: E402
import unreal_mcp  # noqa: E402

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__))).replace('\\', '/')
PROFILES = os.path.join(REPO, 'HeroProfiles')
FACTS = os.path.join(REPO, 'Saved', 'MotionTerminalTests', 'intake')
GATHER = REPO + '/Scripts/hero_intake_gather.py'
FIT = REPO + '/Scripts/hero_intake_fit.py'
TWIST = REPO + '/Scripts/hero_intake_twist.py'
TIMEOUT_S = 1800                # a large pack's gather is one synchronous editor call


def _dump(doc):
    return json.dumps(doc, indent=1, sort_keys=True) + '\n'


ACCEPT_PARTS = '--accept-parts'
ACCEPT_TWIST = '--accept-twist'


def arguments(argv):
    """(roots, accept_parts, accept_twist) from the command line; SystemExit on an unknown flag or no root."""
    flags = [a for a in argv if a.startswith('--')]
    roots = [a for a in argv if not a.startswith('--')]
    if set(flags) - {ACCEPT_PARTS, ACCEPT_TWIST} or not roots:
        raise SystemExit('usage: python Scripts/hero_intake.py [%s] [%s] /Game/<Pack> [/Game/<Pack> ...]'
                         % (ACCEPT_PARTS, ACCEPT_TWIST))
    return roots, ACCEPT_PARTS in flags, ACCEPT_TWIST in flags


def intake(root, client, accept_parts=False, accept_twist=False):
    rig = root.rstrip('/').rsplit('/', 1)[-1]
    facts_path = os.path.join(FACTS, rig + '_facts.json').replace('\\', '/')
    os.makedirs(FACTS, exist_ok=True)
    client.run_file(GATHER, HIG_ROOT=root, HIG_OUT=facts_path)
    with open(facts_path) as f:
        facts = json.load(f)
    mesh, _ = core.primary(facts)
    graphs = {}
    for a in facts['anim_blueprints']:
        if mesh and a['target_skeleton'] == mesh['skeleton']:
            text = client.call('MotionTerminal.AnimGraphTools', 'ReadAnimGraph', AnimBlueprintPath=a['path']).text
            graphs[a['path']] = json.loads(text).get('returnValue', '') if text.startswith('{') else text
    out_path = os.path.join(PROFILES, rig + '.json')
    old = open(out_path).read() if os.path.exists(out_path) else None
    overrides = json.loads(old).get('overrides', {}) if old else {}
    doc = core.profile(rig, facts, graphs, overrides)
    if doc['status'] == 'ok':   # collider fit (the dynamics build's input): measured on the profile's own mesh, roles and chains
        mesh = next(m for m in facts['skeletal_meshes'] if m['path'] == doc['primary']['mesh'])
        fit_path = os.path.join(FACTS, rig + '_fit.json').replace('\\', '/')
        client.run_file(FIT, HIF_MESH=mesh['path'], HIF_SPECS=collider_autofit.fit_specs(doc, mesh), HIF_OUT=fit_path)
        with open(fit_path) as f:
            fit = json.load(f)
        collider_autofit.build(doc, fit)
        core.attach_prop_capsules(doc, fit)          # each held prop's own extent (#65)
        twist_fit(root, client, doc, mesh, rig)
    # what other tools wrote under secondary (strap cloth, falloff, belt plates...) is theirs: carried, said
    carried = core.carry_tool_blocks(json.loads(old), doc) if old and doc['status'] == 'ok' else []
    if carried:
        print('HERO_INTAKE_CARRIED %s: %s (written by other tools, kept as they were)' % (rig, ', '.join(carried)))
    new = _dump(doc)
    # A chain with measured link radii runs on the dense solver (dyn_dense); an intake that drops them would move it
    # back to the main solver's passes and limits without a word, so it is refused whatever the flags
    lost = collider_autofit.lost_link_radii(json.loads(old), doc) if old else []
    if lost:
        print('HERO_INTAKE_REFUSED %s: the profile carries measured link radii for %s and this intake does not (no '
              'links measured, or the chain no longer gets a helper chain); %s left as it was'
              % (rig, ', '.join(lost), out_path.replace('\\', '/')))
        return doc, 'refused'
    # Links between dense chains (colliders.chain_links: contact and weak springs) keep strands from crossing; an
    # intake whose geometry no longer links two chains that are still dense, or links them without the contact, would
    # drop that without a word, so it is refused the same way
    unlinked = collider_autofit.lost_chain_links(json.loads(old), doc) if old else []
    if unlinked:
        print('HERO_INTAKE_REFUSED %s: the profile links %s and this intake does not (their reference pose no longer '
              'touches, or the link lost its contact); %s left as it was'
              % (rig, ', '.join(unlinked), out_path.replace('\\', '/')))
        return doc, 'refused'
    # The body a free arm clears (colliders.body_shapes, #120), per anatomical segment: an intake that no longer places
    # one the profile had (no measurement, no reference position, no owner transform) would leave the arm clearing a
    # smaller body without a word, so it is refused the same way
    bodiless = collider_autofit.lost_arm_body(json.loads(old), doc) if old else []
    if bodiless:
        print('HERO_INTAKE_REFUSED %s: the profile gives a free arm a body shape on %s and this intake does not (%s); '
              '%s left as it was' % (rig, ', '.join(bodiless), '; '.join(
                  '%s: %s' % (n, ((doc.get('colliders') or {}).get('body_missing') or {}).get(n, 'not made'))
                  for n in bodiless), out_path.replace('\\', '/')))
        return doc, 'refused'
    # A fitted twist helper (twist_helpers: a retain read off the character's own clips) is keyed on every mocap bake;
    # an intake that no longer fits the same relation (none now, another parent, axis or path, or a retain moved by
    # more than RELATION_RETAIN_TOL) would change every bake of the body without a word: each change is printed
    # (HERO_INTAKE_TWIST_CHANGE) and the profile is left as it was, unless --accept-twist, which writes it and records
    # the decision on the entry ('accepted_change': what it replaced)
    changes = twist_helpers.helper_changes(json.loads(old), doc) if old else []
    if old:
        carry_twist_decisions(json.loads(old), doc)
    if changes:
        print('HERO_INTAKE_TWIST_CHANGE ' + json.dumps({'rig': rig, 'changes': changes, 'written': accept_twist},
                                                       sort_keys=True))
        if not accept_twist:
            print('HERO_INTAKE_REFUSED %s: the fitted twist helpers would change (%s); %s left as it was (pass %s to '
                  'write it)' % (rig, ', '.join(c['bone'] for c in changes), out_path.replace('\\', '/'),
                                 ACCEPT_TWIST))
            return doc, 'refused'
        by = {e['bone']: e for e in doc.get('twist_helpers') or []}
        for c in changes:
            if c['bone'] not in by:      # no longer a candidate: kept as a declined entry carrying the decision
                by[c['bone']] = {'bone': c['bone'], 'parent': c['was']['parent'], 'retain': None,
                                 'declined': 'not found by this intake'}
                doc.setdefault('twist_helpers', []).append(by[c['bone']])
            by[c['bone']]['accepted_change'] = {'was': c['was'], 'flag': ACCEPT_TWIST}
        doc['twist_helpers'] = sorted(doc['twist_helpers'], key=lambda e: e['bone'])
    new = _dump(doc)
    change = core.parts_change(json.loads(old), doc) if old else {'added': [], 'removed': []}
    if change['added'] or change['removed']:
        print('HERO_INTAKE_PARTS ' + json.dumps(dict(change, rig=rig, written=accept_parts)))
        if not accept_parts:
            print('HERO_INTAKE_REFUSED %s: the simulated parts would change; %s left as it was (pass %s to write it)'
                  % (rig, out_path.replace('\\', '/'), ACCEPT_PARTS))
            return doc, 'refused'
    if new != old:   # write beside, then replace: an interrupted run leaves the previous profile intact
        with open(out_path + '.tmp', 'w', newline='\n') as f:
            f.write(new)
        os.replace(out_path + '.tmp', out_path)
    return doc, ('unchanged' if new == old else 'new' if old is None else 'changed')


def carry_twist_decisions(old, doc):
    """An accepted change (--accept-twist) recorded on an old entry stays on the new one while its relation holds."""
    prev = {e['bone']: e for e in (old or {}).get('twist_helpers') or [] if e.get('accepted_change')}
    for e in doc.get('twist_helpers') or []:
        o = prev.get(e['bone'])
        if o is None:
            continue
        same = twist_helpers.relation(o) == twist_helpers.relation(e) and (
            (o.get('retain') is None and e.get('retain') is None) or
            (o.get('retain') is not None and e.get('retain') is not None and
             abs(o['retain'] - e['retain']) <= twist_helpers.RELATION_RETAIN_TOL))
        if same:
            e['accepted_change'] = o['accepted_change']
    if 'twist_helpers' in doc:
        have = {e['bone'] for e in doc['twist_helpers']}
        for b, o in prev.items():       # an accepted drop stays recorded while the helper stays gone
            if b not in have and o.get('retain') is None:
                doc['twist_helpers'].append(o)
        doc['twist_helpers'] = sorted(doc['twist_helpers'], key=lambda e: e['bone'])


def twist_fit(root, client, doc, mesh, rig):
    """doc['twist_helpers'] (twist_helpers.fit_all): every bone hanging from an upper arm or forearm along it, off the
    arm chain, with the share of its parent's roll the character's own clips give it, or why not. Sampled in the
    editor (hero_intake_twist.py) over the root's sequences on the mesh's skeleton; a body with no such bone gets no
    entry and no editor call."""
    parents = mesh['hierarchy']['parents']
    roles = doc.get('roles') or {}
    if not twist_helpers.pool(roles, parents):
        return
    path = os.path.join(FACTS, rig + '_twist.json').replace('\\', '/')
    client.run_file(TWIST, timeout=TIMEOUT_S, HIT_ROOT=root, HIT_MESH=mesh['path'], HIT_ROLES=roles, HIT_OUT=path)
    with open(path) as f:
        sampled = json.load(f)
    doc['twist_helpers'] = twist_helpers.fit_all(sampled, roles, parents, doc)
    for p, nxt in twist_helpers.skipped_arms(roles, parents):
        print('HERO_INTAKE_TWIST ' + json.dumps({'rig': rig, 'parent': p, 'not_searched': '%s does not hang directly '
                                                 'from %s' % (nxt, p)}, sort_keys=True))
    for e in doc['twist_helpers']:
        print('HERO_INTAKE_TWIST ' + json.dumps({'rig': rig, 'bone': e['bone'], 'parent': e['parent'],
                                                 'retain': e['retain'], 'declined': e.get('declined'),
                                                 'fit': e['fit']}, sort_keys=True))


def main(argv):
    roots, accept_parts, accept_twist = arguments(argv)
    os.makedirs(PROFILES, exist_ok=True)
    with unreal_mcp.Client(timeout=TIMEOUT_S) as client:
        rows = [_row(*intake(root, client, accept_parts, accept_twist)) for root in roots]
    refused = [r['rig'] for r in rows if r['file'] == 'refused']
    print('HERO_INTAKE_SUMMARY %d rigs: %d ok, %d rejected, %d overrides, %d refused%s'
          % (len(rows), sum(r['status'] == 'ok' for r in rows), sum(r['status'] == 'rejected' for r in rows),
             sum(r['overrides'] for r in rows), len(refused), (' (%s)' % ', '.join(refused)) if refused else ''))
    return 1 if refused else 0


def _row(doc, change):
    """One rig's report line, printed as soon as that rig is done."""
    row = {'rig': doc['rig'], 'status': doc['status'], 'file': change,
           'height_cm': doc.get('scale', {}).get('height_cm'),
           'unresolved': doc.get('roles_unresolved', []),
           'chains': [c['root'] + ':' + c['preset'] + ('(baked)' if c['baked'] else '') for c in doc.get('chains', [])],
           'unclassified': [c['root'] for c in doc.get('chains_unclassified', [])],
           'physics_asset': bool(doc.get('stock', {}).get('physics_asset')),
           'features': sorted(k for k, v in doc.get('stock', {}).get('features', {}).items() if v),
           'overrides': doc['override_count'], 'reasons': doc['reasons']}
    print('HERO_INTAKE ' + json.dumps(row))
    return row


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
