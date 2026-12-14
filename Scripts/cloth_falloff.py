"""A cloth hold that is strongest at the attachment and falls off smoothly to free: the engine's anim drive (each free
particle pulled toward, and damped toward the velocity of, its animated target, PBDAnimDriveConstraint.cpp 128-145),
weighted per particle by the clothing asset's AnimDriveStiffness / AnimDriveDamping maps. Off by default.

Profile key `secondary.cloth_falloff`:
    {"assets": {asset name: {"end": 0..1, "stiffness": 0..1, "damping": 0..1}}, "painted": {...}}
  end        where the hold reaches zero, as a share of the piece's length from its attachment (s, below)
  stiffness  the anim drive stiffness at the attachment (the config's high end; the low end is 0)
  damping    the anim drive damping at the attachment (likewise)
  painted    written by --paint: what is painted on the mesh (the review refuses a spec that differs from it)

s: per connected piece of the asset (cloth_attach.panels), each particle's distance from the nearest kinematic one on
the reference pose over the largest such distance in the piece (0 at the attachment, 1 at the farthest free particle).

What the solver does with a weight (PBDStiffness.h 115-151): the value v = low + w (high - low) is turned into a per-
substep pull by fit(v) = (1000^v - 1) / 999, a steep curve (v 0.5 -> 0.031, v 1 -> 1). Painting w = smoothstep would
put almost all of the hold in the first few rows. So the painter inverts it: w(s) is chosen so the pull fit(w * high)
falls as fit(high) * (1 - smoothstep(s / end)), a smooth falloff of the hold itself. The table the weights index has 16
levels (PBDStiffness.h DefaultTableSize, PBDWeightMap.h 168-181: index = floor(w * 15)), so each particle takes the
least level at or above its hold, painted a quarter level above that floor; a free particle past `end` stays exactly 0.
--paint prints the levels painted and the per-substep pull of each (the effective table), not only the inputs.

Runtime: the review sets each asset's anim drive range to [0, stiffness] and [0, damping] through its clothing
interactor (SetAnimDrive) and reads the running cloth back (UHeroDynamicsTools.ClothRuntimeState: the config's range and
the running asset's weight maps): a range asked of an asset whose map is not painted, and a painted map with no range
asked (the authored [0, 1] would drive it at full), fail the render.

    python Scripts/cloth_falloff.py --hero ParagonGrux --paint '{"assets": {...}}'   # paint + record (editor up)
    python Scripts/cloth_falloff.py --hero ParagonGrux --paint '{}'                  # empty what it painted, drop the key
    python Scripts/cloth_falloff.py --hero ParagonGrux --paint                       # paint the recorded falloff again

A strap rebuild (strap_cloth.py --build) makes new clothing assets with no map: it keeps the asked assets and drops the
'painted' record, so the review asks for a plain --paint before it renders.

Only the project-owned strap cloth duplicate is painted, and only maps this tool painted are replaced or emptied: a
converted asset's own painted anim drive map is refused, never overwritten.
"""
import hashlib
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

FIT_BASE = 1000.0          # FPBDStiffness::DefaultParameterFitBase (PBDStiffness.h 25)
TABLE_LEVELS = 16          # FPBDStiffness::DefaultTableSize (PBDStiffness.h 26)
KINEMATIC_CM = 0.1         # HeroDynamics::PinnedReachCm: a max distance under it is held kinematic
KEYS = ('end', 'stiffness', 'damping')
TARGETS = (('stiffness', 'AnimDriveStiffness', 'anim_drive_stiffness'),
           ('damping', 'AnimDriveDamping', 'anim_drive_damping'))


def fit(v):
    """The solver's stiffness parameter fit (PBDStiffness.h 115-122): 0 -> 0, 1 -> 1."""
    return (FIT_BASE ** v - 1.0) / (FIT_BASE - 1.0)


def inv_fit(f):
    return math.log(1.0 + (FIT_BASE - 1.0) * f) / math.log(FIT_BASE)


def smoothstep(x):
    x = min(1.0, max(0.0, x))
    return x * x * (3.0 - 2.0 * x)


def hold(s, end):
    """The share of the attachment's hold at s: 1 at the attachment, 0 from `end` on, smooth (zero slope) at both."""
    return 1.0 - smoothstep(s / end) if end > 0 else 0.0


def level(s, end, high):
    """The table level (0..15) whose pull fit(high * level / 15) is the least at or above fit(high) * hold(s, end)."""
    h = hold(s, end)
    if high <= 0 or h <= 0:
        return 0
    w = min(1.0, inv_fit(fit(high) * h) / high)
    return min(TABLE_LEVELS - 1, int(math.ceil(w * (TABLE_LEVELS - 1) - 1e-9)))


def painted(lvl):
    """The weight painted for a table level: the solver indexes floor(w * 15) (PBDWeightMap.h 168-181), so a level is
    painted a quarter level above its floor (a float just under the level would land one below); 0 and 15 exact."""
    if lvl <= 0:
        return 0.0
    if lvl >= TABLE_LEVELS - 1:
        return 1.0
    return (lvl + 0.25) / (TABLE_LEVELS - 1)


def weight(s, end, high):
    """The painted weight at s (painted(level(...)))."""
    return painted(level(s, end, high))


def table(high, substeps, iterations, fps=30.0):
    """[(level, input value, per-substep pull fit, per-iteration correction)] as the solver applies a [0, high] range
    (PBDStiffness.h 124-151: exponent = substep dt x 120 / iterations): what the painted levels do."""
    dt = 1.0 / (fps * substeps)
    out = []
    for lvl in range(TABLE_LEVELS):
        v = high * lvl / (TABLE_LEVELS - 1.0)
        f = fit(v)
        per_it = 1.0 if f >= 1.0 else 1.0 - (1.0 - f) ** (dt * 120.0 / iterations)
        out.append((lvl, v, f, per_it))
    return out


def distances(points, max_distance, pieces):
    """s per particle (see the module doc). pieces: connected index lists. A piece with a kinematic particle is
    measured from its own. The pieces with none, when the asset holds particles elsewhere, are measured from the
    asset's kinematic particles, together over the largest such distance among them: a nearest-neighbour split
    (cloth_attach.panels) cuts a strap into its rows (rows farther apart than the vertices across one), and a row is
    not an attachment of its own (round 15 painted the drive in every row that way). Only when the asset holds no
    particle at all does a piece take its top tenth by height as the attachment."""
    s = [0.0] * len(points)
    every_held = [i for comp in pieces for i in comp if max_distance[i] < KINEMATIC_CM]
    loose = [i for comp in pieces if not any(max_distance[i] < KINEMATIC_CM for i in comp) for i in comp]
    if every_held and loose:
        d = {i: min(math.dist(points[i], points[j]) for j in every_held) for i in loose}
        top = max(d.values()) or 1.0
        for i in loose:
            s[i] = d[i] / top
    for comp in pieces:
        held = [i for i in comp if max_distance[i] < KINEMATIC_CM]
        if not held and every_held:
            continue
        if not held:
            held = sorted(comp, key=lambda i: -points[i][2])[:max(1, len(comp) // 10)]
        hs = set(held)
        d = {i: (0.0 if i in hs else min(math.dist(points[i], points[j]) for j in held)) for i in comp}
        top = max(d.values()) or 1.0
        for i in comp:
            s[i] = d[i] / top
    return s


def weights(points, max_distance, pieces, end, high):
    """The painted weights of one asset for one target (held particles 1: kinematic, the drive skips them)."""
    s = distances(points, max_distance, pieces)
    return [1.0 if max_distance[i] < KINEMATIC_CM else weight(s[i], end, high) for i in range(len(points))]


def spec_of(profile):
    """The profile's secondary.cloth_falloff, or None."""
    return ((profile or {}).get('secondary') or {}).get('cloth_falloff')


def check_spec(spec):
    """{asset: {'end', 'stiffness', 'damping'}} from a cloth_falloff value; ValueError on anything else."""
    if spec is None:
        return {}
    if not isinstance(spec, dict):
        raise ValueError('cloth_falloff is not an object: %r' % (spec,))
    bad = sorted(set(spec) - {'assets', 'painted'})
    if bad:
        raise ValueError('cloth_falloff: unknown keys %s (assets, painted)' % bad)
    assets = spec.get('assets') or {}
    if not isinstance(assets, dict):
        raise ValueError('cloth_falloff.assets is not an object: %r' % (assets,))
    out = {}
    for a, c in sorted(assets.items()):
        if not isinstance(c, dict) or sorted(c) != sorted(KEYS):
            raise ValueError('cloth_falloff %s: needs exactly %s, got %r' % (a, ', '.join(KEYS), c))
        for k in KEYS:
            v = c[k]
            if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
                raise ValueError('cloth_falloff %s: %s is not a finite number: %r' % (a, k, v))
        if not 0.0 < c['end'] <= 1.0:
            raise ValueError('cloth_falloff %s: end %r is not in (0, 1]' % (a, c['end']))
        for k in ('stiffness', 'damping'):
            if not 0.0 <= c[k] <= 1.0:       # UChaosClothConfig's anim drive range (ChaosClothConfig.h)
                raise ValueError('cloth_falloff %s: %s %r is outside 0..1' % (a, k, c[k]))
        out[a] = {k: float(c[k]) for k in KEYS}
    return out


# the paint rule's revision: part of the digest, so a map painted by an older rule is refused by the review until it is
# painted again (2: a piece cut off without a kinematic particle is measured from the asset's, and the strap assets
# are one piece; before, every strap row was painted as its own attachment)
PAINT_RULE = 2


def digest(assets):
    """What the painted weights depend on (the shape and the high ends: the painter inverts the fit at the high end;
    and the paint rule's revision)."""
    return hashlib.sha256(json.dumps({'assets': assets, 'rule': PAINT_RULE}, sort_keys=True).encode('utf-8')
                          ).hexdigest()[:16]


def runtime(spec):
    """{asset: {'anim_drive_stiffness': [0, k], 'anim_drive_damping': [0, d]}} for the review, from the profile's
    cloth_falloff; None for none. A spec that is not the one painted is refused (the weights were inverted for the
    painted high ends)."""
    assets = check_spec(spec)
    if not assets:
        return None
    painted = (spec or {}).get('painted') or {}
    if painted.get('digest') != digest(assets):
        raise ValueError('cloth_falloff: the assets asked (digest %s) are not the ones painted (%s): run '
                         'cloth_falloff.py --paint with them' % (digest(assets), painted.get('digest')))
    return {a: {'anim_drive_stiffness': [0.0, c['stiffness']], 'anim_drive_damping': [0.0, c['damping']]}
            for a, c in assets.items()}


def _range_eq(got, want, tol=1e-4):
    return isinstance(got, list) and len(got) == 2 and all(abs(float(g) - w) <= tol for g, w in zip(got, want))


def check_lines(short, want, state):
    """(ok, [CLOTH_FALLOFF line per running cloth]). want: runtime()'s value or None; state: ClothRuntimeState (its
    solver's cloths, each with 'weight_maps'). An asked asset not running, an asked range not in force, an asked asset
    whose map is not painted over every particle; and an unasked asset whose map is painted while its stiffness range
    reaches above 0: all fail. A binary without the weight-map readback fails when anything is asked."""
    want = want or {}
    cloths = {c.get('asset'): c for c in ((state or {}).get('solver') or {}).get('cloths') or [] if c.get('asset')}
    ok, lines = True, []
    for a in sorted(want):
        c = cloths.get(a)
        if c is None:
            ok = False
            lines.append('CLOTH_FALLOFF %s %s FAIL: not in the solver' % (short, a))
            continue
        bad = []
        maps = c.get('weight_maps')
        for _key, _target, field in TARGETS:
            if not _range_eq(c.get(field), want[a][field]):
                bad.append('%s asked %s, in force %s' % (field, want[a][field], c.get(field)))
            m = (maps or {}).get(field)
            if maps is None:
                bad.append('no weight-map readback (rebuild the plugin)')
                break
            # a range of [0, 0] asks for no drive: its map is painted all 0 (or empty), both inert
            if max(want[a][field]) > 0 and (not m or m.get('values') != m.get('particles') or not m.get('nonzero')):
                bad.append('%s map not painted (%s)' % (field, m))
        ok = ok and not bad
        lines.append('CLOTH_FALLOFF %s %s stiffness=%s damping=%s maps=%s%s' % (
            short, a, c.get('anim_drive_stiffness'), c.get('anim_drive_damping'),
            json.dumps({k: (v or {}).get('nonzero') for k, v in (maps or {}).items()}, sort_keys=True),
            ': FAIL ' + '; '.join(bad) if bad else ': as asked'))
    for a, c in sorted(cloths.items()):
        if a in want:
            continue
        m = ((c.get('weight_maps') or {}).get('anim_drive_stiffness') or {})
        rng = c.get('anim_drive_stiffness') or [0.0, 0.0]
        live = m.get('values') == m.get('particles') and m.get('nonzero') and max(float(x) for x in rng) > 0
        if live:
            ok = False
            lines.append('CLOTH_FALLOFF %s %s FAIL: its anim drive map is painted (%s particles) and its range %s '
                         'drives it, with no falloff asked' % (short, a, m.get('nonzero'), rng))
    return ok, lines


def reach(points, max_distance, values):
    """The farthest a painted (nonzero) free particle lies from the asset's kinematic particles, as a share of the
    farthest free particle's distance from them (0..1; None when nothing is held or nothing free is painted): where the
    hold really ends, to read against the spec's `end`."""
    held = [i for i, m in enumerate(max_distance) if m < KINEMATIC_CM]
    free = [i for i, m in enumerate(max_distance) if m >= KINEMATIC_CM]
    if not held or not free:
        return None
    d = {i: min(math.dist(points[i], points[j]) for j in held) for i in free}
    top = max(d.values()) or 1.0
    painted_d = [d[i] for i in free if values[i] > 0]
    return round(max(painted_d) / top, 3) if painted_d else None


def reach_lines(rig, garment, assets, plan):
    """[CLOTH_FALLOFF line per asset]: how far down each asset the planned drive reaches. A plan painted past its
    spec's `end` (a piece measured from an attachment of its own that is not one) is refused before anything is
    painted: such a drive holds the cloth along its whole length."""
    have = {a['name']: a for a in garment['assets']}
    out, past = [], []
    for name, c in sorted(assets.items()):
        pts = [have[name]['xyz'][i:i + 3] for i in range(0, len(have[name]['xyz']), 3)]
        r = reach(pts, have[name]['max_distance'], plan[name]['AnimDriveStiffness'])
        if r is not None and r > c['end'] + REACH_TOL:
            past.append(name)
        out.append('CLOTH_FALLOFF %s %s: the painted drive reaches %s of the length from the held particles (end %.2f)'
                   % (rig, name, r, c['end']))
    if past:
        raise SystemExit('\n'.join(out + ['CLOTH_FALLOFF %s: the drive would be painted past its end on %s; nothing '
                                          'painted' % (rig, ', '.join(past))]))
    return out


REACH_TOL = 0.02


def paint_plan(garment, assets, ours=(), whole=()):
    """{asset: {target: values or []}}: the spec's assets painted, and the assets this tool painted before (`ours`, the
    profile's painted record) that the spec leaves out emptied (the factory's state). Any other asset is not touched:
    a converted asset's own maps are kept. An asset of the spec not on the mesh is an error. whole: assets that are one
    piece by construction (the strap cloth assets, strap_cloth.record_assets), measured as one piece."""
    import cloth_attach
    have = {a['name']: a for a in garment['assets']}
    lost = sorted(set(assets) - set(have))
    if lost:
        raise ValueError('cloth_falloff names %s, not clothing assets of the mesh (%s)' % (lost, ', '.join(sorted(have))))
    out = {}
    for name, a in sorted(have.items()):
        pts = [a['xyz'][i:i + 3] for i in range(0, len(a['xyz']), 3)]
        c = assets.get(name)
        if c is None:
            if name in ours:
                out[name] = {t: [] for _k, t, _f in TARGETS}
            continue
        pieces = [list(range(len(pts)))] if name in set(whole) else cloth_attach.panels(pts)
        out[name] = {t: weights(pts, a['max_distance'], pieces, c['end'], c[k]) for k, t, _f in TARGETS}
    return out


def paint_main(rig, text):
    import dyn_hero
    import hero_onboard
    import strap_cloth
    h = dyn_hero.resolve(rig)
    rec = strap_cloth.setting(h['profile'])
    if not rec or not rec.get('mesh'):
        raise SystemExit('CLOTH_FALLOFF %s: the falloff is painted on the project-owned strap cloth duplicate; none is '
                         'built (strap_cloth.py --build)' % rig)
    mesh = rec['mesh']
    spec = json.loads(text)
    try:
        assets = check_spec(spec)
    except ValueError as e:
        raise SystemExit('CLOTH_FALLOFF %s: %s' % (rig, e))
    before = (spec_of(h['profile']) or {}).get('painted') or {}
    ours = set(before.get('assets') or []) if before.get('mesh') == mesh else set()
    ops = hero_onboard._ops()
    garment = strap_cloth._garment(ops, mesh)
    try:
        plan = paint_plan(garment, assets, ours, strap_cloth.record_assets(rec))
    except ValueError as e:
        raise SystemExit('CLOTH_FALLOFF %s: %s' % (rig, e))
    for line in reach_lines(rig, garment, assets, plan):
        print(line)
    for name, targets in sorted(plan.items()):
        for target, values in sorted(targets.items()):
            # replace only a map this tool painted: a converted asset's own painted map is refused, not overwritten
            got = strap_cloth._tool(ops, "unreal.HeroDynamicsTools.set_cloth_weight_map(unreal.load_asset(%r), %r, %r, "
                                         "%r, %r)\n" % (mesh, name, target, values, name in ours))
            print('CLOTH_FALLOFF %s %s %s: nonzero %s -> %s (mask %s)' % (
                rig, name, target, got['before'].get('nonzero'), got['after'].get('nonzero'), got['mask']))
    sub = int(((h['profile'].get('secondary') or {}).get('cloth_collision') or {}).get('substeps') or 1)
    for name, c in sorted(assets.items()):
        for key, target, _f in TARGETS:
            levels = sorted({level(x / 100.0, c['end'], c[key]) for x in range(101)})
            print('CLOTH_FALLOFF %s %s %s high %.3f: levels painted %s; per-substep pull by level %s (%d substeps)' % (
                rig, name, target, c[key], levels, ' '.join('%d:%.4f' % (l, f) for l, _v, f, _p in
                                                             table(c[key], sub, 8) if l in levels), sub))
    if not strap_cloth._true(ops.py("bool(unreal.EditorAssetLibrary.save_asset(%r, only_if_is_dirty=False))\n" % mesh,
                                    timeout=900)):
        raise SystemExit('CLOTH_FALLOFF %s: save_asset %s did not reach disk' % (rig, mesh))

    def put(p):
        sec = p.setdefault('secondary', {})
        if assets:
            sec['cloth_falloff'] = {'assets': assets, 'painted': {'mesh': mesh, 'digest': digest(assets),
                                                                  'assets': sorted(assets)}}
        else:
            sec.pop('cloth_falloff', None)
    print('CLOTH_FALLOFF %s: profile %s' % (rig, strap_cloth._write_profile(rig, put)))
    return 0


def paint_text(rest, profile):
    """The cloth_falloff JSON a --paint paints: the one given after it, else the profile's own recorded assets
    (secondary.cloth_falloff.assets: a plain --paint paints the recorded falloff again, as after a strap rebuild)."""
    i = rest.index('--paint')
    if i + 1 < len(rest) and not rest[i + 1].startswith('--'):
        return rest[i + 1]
    assets = check_spec(spec_of(profile))
    if not assets:
        raise SystemExit('--paint without JSON paints the profile\'s secondary.cloth_falloff, and it records none: give '
                         'the cloth_falloff JSON')
    return json.dumps({'assets': assets}, sort_keys=True)


def falloff_painted(profile):
    """The mesh the profile records a falloff painted on (secondary.cloth_falloff.painted.mesh), or None: what a run
    without the drive's cloth set-up must refuse (the painted maps under the authored [0, 1] range would drive at
    full). Asked assets with nothing painted (after a strap rebuild) paint nothing."""
    spec = spec_of(profile)
    return ((spec or {}).get('painted') or {}).get('mesh') if check_spec(spec) else None


def main(argv):
    import dyn_hero
    rig, rest = dyn_hero.hero_arg(argv)
    if '--paint' in rest:
        return paint_main(rig, paint_text(rest, dyn_hero.resolve(rig)['profile']))
    raise SystemExit(__doc__)


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
