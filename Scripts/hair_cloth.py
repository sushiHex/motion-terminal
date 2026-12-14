"""Hair cards drawn as Chaos Cloth on top of their Control Rig Dynamics chains: only the sheets' outer edges move.

    python Scripts/hair_cloth.py --hero <Rig> --status        # no editor: is the build missing or stale, and why
    python Scripts/hair_cloth.py --hero <Rig> --build         # editor up (PowerShell): the collision bodies and the
                                                              # cloth duplicate, both derived; a build record written
    python Scripts/hair_cloth.py --hero <Rig> --measure <review dir> [...]   # no editor: a render's edge depth in the
                                                              # arms, hand in hair, the first frames, particles dragged
                                                              # past their max distance, tip independence

Why. A hair sheet skinned to a dense Dynamics chain collides only where the chain's particles are, on its centre line;
the sheet is wider than that, so its outer edge can pass into a sleeve the chain stays clear of (ParagonPhase's
Charleston: 47 frames past 2 cm, up to ~6 cm). A particle has no orientation, so the chain cannot carry edge probes.
Cloth can: the sheet's own vertices become the particles. The chain keeps everything that was approved (its soft
cross-links, the strand contact, the hands pushing the hair): the sheet stays skinned to it, every particle follows its
skinned position through the anim drive (set per asset at run time, UChaosClothingInteractor::SetAnimDrive), and only a
band along each sheet's side edges and its hem is free to move at all (max distance); the root is held. That band
collides with the arms, continuously off for this asset alone (CCD below), through the clothing asset's own physics
asset (bone-mapped bodies move with their bone between substeps; a collision source's bodies land whole at the first
substep and launch particles, research/cloth-physics-mesh-edit-vs-runtime-targets.md 173-204).

Stock engine pieces only: a project-owned duplicate of the mesh (the licensed one is never edited), the hair polygons
moved to a section of their own when the section holds anything else (UHeroDynamicsTools.SplitSection with no rebind:
the vertices keep their skin on the chain, which is what the cloth follows), one clothing asset from that section for
every sheet (separate clothing assets never collide with each other, and one asset binds one section), made with the
engine's default Chaos config when the mesh has no clothing asset to copy one from (CreateSectionCloth with no source),
painted (max distances; the anim drive map at 1, so a run that sets no drive follows the skin), and given the arm
bodies as its physics asset. Self collision stays off (CreateSectionCloth turns it off): the two sheets are kept apart
by the chains' own strand contact, which their skinned targets already carry, and card hair has coincident layers that
a self-collision pass would push apart.

The profile opts a hero in (secondary.hair_cloth; absent: nothing is built, nothing changes):
    {"chains": [chain roots], "enabled": true, "config": {per-asset cloth settings, strap_cloth.STRAP_CONFIG_KEYS},
     and any of BUILD_DEFAULTS to change them, "why": "..."}
The chains are dense hair chains of the profile's parts (their root ids). `enabled` says whether reviews render the
duplicate. `config` is applied at run time after the garment (mt_drive.apply_cloth_spec); without an anim drive in it,
DRIVE_DEFAULTS' stiffness (drive_stiffness: the model below) and damping are used, and without "ccd" CCD's.

Staleness. The build record (Saved/MotionTerminalTests/hair_cloth_<Rig>.json) carries the digest of what the build
read (request: the source mesh, the chains and their bones, the build keys, the bodies spec from the profile's
colliders, BUILDER); `stale` compares it, offline, and checks both assets are on disk. Run-time settings (`config`,
`enabled`) are not in it: changing them rebuilds nothing. The profile is never written by the build (the retarget
stage's key reads the profile sections its code names; this module is not on its path, test_hair_cloth checks both).
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

ENTRY = 'hair_cloth'
BUILDER = 2                 # bump when the build makes something else from the same request (2: the hem, the floor)
ASSET = 'MT_Hair'           # the one clothing asset every sheet of the hero simulates in
SLOT = 'MT_HairCloth'       # the material slot of the hair's own section after a split
RECORD_KEYS = ('chains', 'enabled', 'config', 'why')
# what the build makes from (cm unless said): dominance, a vertex is the hair's when this share of its weight is on
# the chains' bones; root_pin_cm, held within this arc length of the chain's root; root_ramp_cm, then eased in over
# this; band_cm, the free band's width in from the sheet's side edges (the edge's own particles fully free); hem_cm,
# the free band's width up from the sheet's tip end (its hem); reach_cm, the farthest a free particle may leave its
# skinned position (an edge ~6 cm deep in a sleeve must get out, plus the thickness); thickness_cm, the asset's
# collision thickness. Phase's Charleston (w30, side band 4 cm, no hem): every particle deep in an arm was held, on
# the hem (74-79 cm down a 78.7 cm sheet) or 3.8-6.0 cm in from a side edge
BUILD_DEFAULTS = {'dominance': 0.5, 'root_pin_cm': 12.0, 'root_ramp_cm': 8.0, 'band_cm': 7.0, 'hem_cm': 7.0,
                  'reach_cm': 8.0, 'thickness_cm': 1.0}
BUILD_KEYS = tuple(sorted(BUILD_DEFAULTS))
BODY_ROLES = ('upperarm_l', 'lowerarm_l', 'hand_l', 'upperarm_r', 'lowerarm_r', 'hand_r')
MIN_FREE_CM = 0.5           # the least reach painted: a particle in the free region gets at least this (a smaller
                            # one could barely move and would only fight collision), outside it 0
OVER_CM = 0.5               # the measure: a particle this far past its painted max distance is dragged off it
BIN_CM = 2.0                # the sheet's half-width read per arc-length bin of this size
TIP_CM = 3.0                # a strand's tip: its particles within this of the chain's far end
SKIP = 10                   # frames left out of the independence measure, as the hair renders were measured
DEEP_CM = 2.0               # an edge this far inside a body counts as a frame in it


def _af():
    import collider_autofit as af
    return af


# ---- the profile entry ---------------------------------------------------------------------------------------------

def entry_of(profile):
    """secondary.hair_cloth with the build defaults filled, checked; None without one."""
    got = ((profile or {}).get('secondary') or {}).get(ENTRY)
    if not got:
        return None
    if not isinstance(got, dict):
        raise ValueError('secondary.%s must be an object, got %r' % (ENTRY, got))
    unknown = sorted(set(got) - set(RECORD_KEYS) - set(BUILD_KEYS))
    if unknown:
        raise ValueError('secondary.%s has unknown keys %s (known: %s)' % (ENTRY, unknown,
                                                                          sorted(RECORD_KEYS + BUILD_KEYS)))
    e = dict(BUILD_DEFAULTS, **got)
    for k in BUILD_KEYS:
        v = e[k]
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or v < 0:
            raise ValueError('secondary.%s.%s must be a finite number >= 0, got %r' % (ENTRY, k, v))
    if not 0.0 < e['dominance'] <= 1.0 or e['band_cm'] <= 0 or e['reach_cm'] < MIN_FREE_CM:
        raise ValueError('secondary.%s: want 0 < dominance <= 1, band_cm > 0, reach_cm >= %s: %r'
                         % (ENTRY, MIN_FREE_CM, got))
    # hem_cm 0 holds the hem (only the side band free)
    chains = e.get('chains')
    if not chains or not isinstance(chains, list) or not all(isinstance(c, str) and c for c in chains) \
            or len(set(chains)) != len(chains):
        raise ValueError('secondary.%s.chains must be a list of distinct chain roots, got %r' % (ENTRY, chains))
    if not isinstance(e.get('enabled', False), bool):
        raise ValueError('secondary.%s.enabled must be true or false' % ENTRY)
    import strap_cloth
    if e.get('enabled') and strap_cloth.enabled_setting(profile):
        # one duplicate is rendered per body: the strap cloth and the hair cloth would each need the other's
        raise ValueError('secondary.%s and secondary.strap_cloth are both enabled: a review renders one duplicate; '
                         'build the hair into the strap duplicate first (not supported yet) or disable one' % ENTRY)
    config(e)                      # refused here, before anything is built or rendered
    return e


def chains_of(profile, entry):
    """{root: [bones root to tip]} of the entry's chains, from the profile's simulated parts (kind chain)."""
    parts = {p.get('id'): p for p in ((profile.get('secondary') or {}).get('parts') or [])}
    out = {}
    for root in entry['chains']:
        p = parts.get(root)
        if not p or p.get('kind') != 'chain' or not p.get('bones'):
            raise ValueError('secondary.%s.chains: %s is not a simulated chain of the profile (parts: %s)'
                             % (ENTRY, root, sorted(k for k, v in parts.items() if v.get('kind') == 'chain')))
        out[root] = list(p['bones'])
    return out


def tails_of(profile, chains):
    """{root: [tip bone, local offset]}: the chain's end past its last bone (the dynamics colliders' tail)."""
    col = ((profile.get('colliders') or {}).get('chains')) or {}
    out = {}
    for root, bones in chains.items():
        t = next((t for t in (col.get(root) or {}).get('tails') or [] if t.get('bone') == bones[-1]), None)
        out[root] = [bones[-1], list(t['local'])] if t else [bones[-1], [0.0, 0.0, 0.0]]
    return out


# ---- the run-time settings and the anim drive --------------------------------------------------------------------

DRIVE_DAMPING = 0.5     # damping toward the target's own velocity: what is left of an edge's swing after a contact
DRIVE_TOL_CM = 0.25     # the free band may follow the chain no worse than this (rms + sag) at the chain's frequency
DRIVE_HZ = 1.4          # the chains' approved cross-link frequency (dyn_dense.LINK_STRENGTH_HZ)
DRIVE_FPS, DRIVE_SUBSTEPS = 30.0, 2     # the review's frame rate and cloth substeps (dyn_contact.SUBSTEPS)


def drive_per_step(stiffness, dt):
    """The share of a particle's distance to its target the anim drive removes in one step of dt seconds, as Chaos
    maps the 0..1 value (PBDStiffness.h 114-151: fit = (1000^s - 1) / 999, per step 1 - (1 - fit)^(120 dt); the
    iterations cancel, PBDAnimDriveConstraint.cpp 128-145 applies it as p -= k (p - target))."""
    if stiffness <= 1e-12:
        return 0.0
    if stiffness >= 1.0 - 1e-12:
        return 1.0
    fit = (1000.0 ** stiffness - 1.0) / 999.0
    return 1.0 - (1.0 - fit) ** (dt * 120.0)


def drive_response(stiffness, damping=DRIVE_DAMPING, hz=DRIVE_HZ, amp_cm=10.0, fps=DRIVE_FPS,
                   substeps=DRIVE_SUBSTEPS, gravity=981.0, seconds=6.0):
    """A free particle driven by the drive alone toward a target swinging amp_cm at hz, gravity along the swing (the
    worst case), PBD as Chaos steps it (predict, drive, damping toward the target's velocity): {'rms_cm' (its
    oscillation about the target, the sag removed), 'sag_cm' (its mean offset), 'per_step'}, over the second half."""
    dt = 1.0 / fps / substeps
    k, kd = drive_per_step(stiffness, dt), drive_per_step(damping, dt)
    w = 2.0 * math.pi * hz
    x, v, t = 0.0, amp_cm * w, 0.0
    errs = []
    for _ in range(int(seconds / dt)):
        t1 = t + dt
        a1, va = amp_cm * math.sin(w * t1), amp_cm * w * math.cos(w * t1)
        p = x + v * dt - gravity * dt * dt
        p -= k * (p - a1)
        p -= kd * ((p - x) - va * dt)
        v, x, t = (p - x) / dt, p, t1
        if t > seconds / 2.0:
            errs.append(x - a1)
    sag = sum(errs) / len(errs)
    rms = math.sqrt(sum((e - sag) ** 2 for e in errs) / len(errs))
    return {'rms_cm': round(rms, 3), 'sag_cm': round(sag, 3), 'per_step': round(k, 4)}


def drive_stiffness(tol_cm=DRIVE_TOL_CM, damping=DRIVE_DAMPING):
    """The lowest anim drive stiffness (0.80..1.00 by 0.01) whose free particle follows the chain's 1.4 Hz swing within
    tol_cm (rms + |sag|): close enough that the free band looks like the chain, and no stiffer, so an edge a contact
    pushed out returns at the gentlest pace that still keeps the feel (1.0 would put it back in one step)."""
    for i in range(80, 101):
        s = i / 100.0
        r = drive_response(s, damping)
        if r['rms_cm'] + abs(r['sag_cm']) <= tol_cm:
            return s
    return 1.0


# Continuous collision off for the hair asset alone (its own cloth's SetCollision, after the mesh-wide one,
# mt_drive.apply_garment). Chaos CCD sweeps each particle from where it started the step to where the constraints put
# it, against the collider's last-substep and current transforms, and puts it back at the first contact
# (PerParticlePBDCCDCollisionConstraint.h 87-111). The collision runs after the max distance and the anim drive in
# every iteration (PBDEvolution.cpp 615-646; both are plain constraint rules, ChaosClothConstraints.cpp 1819-1848), so
# a free particle whose skinned target an arm passes through can never cross the arm to it: it rides the arm's surface
# however far its max distance is (Phase's Charleston, w30: 20-34 cm past it, then a 34 cm snap in one frame when the
# arm let go). The discrete collision (PerParticlePBDCollisionConstraint.cpp 184-192) pushes a particle out only when
# it ends inside a body, so the max distance takes it across. What CCD is for, a fast limb crossing the cloth between
# steps (dyn_behaviours.cloth_ccd), the measure's depth counts would show. Set "ccd" in the entry's config to override.
CCD = False


def config(entry):
    """{key: value} the hair asset runs with (strap_cloth's per-asset keys, checked by its rules): the entry's config,
    with the anim drive from drive_stiffness / DRIVE_DAMPING when it sets none, and continuous collision CCD when it
    says nothing of it."""
    import strap_cloth
    cfg = dict(entry.get('config') or {})
    if 'anim_drive_stiffness' not in cfg and 'anim_drive_damping' not in cfg:
        cfg.update(anim_drive_stiffness=drive_stiffness(), anim_drive_damping=DRIVE_DAMPING)
    cfg.setdefault('ccd', CCD)
    got = strap_cloth.strap_config(cfg, [ASSET])
    return (got or {}).get(ASSET) or {}


# ---- the collision bodies ------------------------------------------------------------------------------------------

def box_capsules(loc, name):
    """A box collider ({'translation', 'rotation_xyzw', 'extents_cm': full lengths along its own X, Y, Z}, bone
    space) as capsules the physics builder makes (it has no box element): side by side across the box's width, each
    the box's thickness across and its full length along, their surfaces on the box's faces (the corners rounded)."""
    import hit_reaction_core as core
    af = _af()
    e = [float(x) for x in loc['extents_cm']]
    order = sorted(range(3), key=lambda i: e[i])
    it, iw, il = order
    axes = [af.qrot(loc['rotation_xyzw'], [1.0 if k == i else 0.0 for k in range(3)]) for i in range(3)]
    r = e[it] / 2.0
    n = max(1, int(math.ceil(e[iw] / e[it] - 1e-9)))
    span = e[iw] / 2.0 - r
    offs = [0.0] if n == 1 else [-span + 2.0 * span * j / (n - 1) for j in range(n)]
    rot = core.capsule_rotation(axes[il])
    return [{'type': 'capsule', 'center': [round(v, 4) for v in af.add(loc['translation'], af.scale(axes[iw], o))],
             'rotation_xyzw': rot, 'radius_cm': round(r, 4), 'length_cm': round(max(0.0, e[il] - 2.0 * r), 4),
             'from': 'box:%s/%d' % (name, j)} for j, o in enumerate(offs)]


def bodies_spec(profile, roles=BODY_ROLES):
    """The hair asset's physics asset (hit_reaction_core's spec, built by hero_kinds.physics): per role, the body the
    dynamics colliders give that bone (collider_autofit's shapes: an arm capsule, the fitted hand box as box_capsules),
    kinematic, no joints. A role or shape the profile lacks is refused: an arm left out is an arm the hair passes."""
    import hit_reaction_core as core
    rl = profile.get('roles') or {}
    shapes = [s for s in ((profile.get('colliders') or {}).get('shapes') or []) if 'local' in s]
    bodies = []
    for role in roles:
        bone = rl.get(role)
        if not bone:
            raise ValueError('%s: the hair cloth bodies need the role %s' % (profile.get('rig'), role))
        want = 'hand' if role.startswith('hand') else 'body'
        mine = [s for s in shapes if s.get('owner') == bone and s.get('role') == want and s.get('name') == bone]
        mine = mine or [s for s in shapes if s.get('owner') == bone and s.get('role') == want]
        if not mine:
            raise ValueError('%s: no %s collider on %s (role %s) in colliders.shapes' % (profile.get('rig'), want,
                                                                                         bone, role))
        s = mine[0]
        els = box_capsules(s['local'], s['name']) if s['type'] == 'box' else [core._element(s)]
        bodies.append({'bone': bone, 'role': role, 'physics_type': 'kinematic', 'elements': els})
    return {'bodies': bodies, 'constraints': [], 'simulated': [], 'kinematic': [b['bone'] for b in bodies],
            'fixed_step_s': 1.0 / 60.0}


# ---- which section, and the paint -------------------------------------------------------------------------------

def hair_section(skin, dominance):
    """The one LOD 0 section of a SectionSkin read (on every chain bone) that holds the hair: {'section', 'slot',
    'split' (whether the hair must be moved to a section of its own: the section holds other vertices), 'vertices',
    'picked', 'degenerate', 'cloth_asset'}. Every sheet in one section (one clothing asset binds one section); refused
    otherwise, when the section already carries a clothing asset, and when it holds degenerate triangles."""
    found = [s for s in skin.get('sections') or [] if s.get('picked')]
    if len(found) != 1:
        raise ValueError('the hair vertices sit in %d sections %s: one clothing asset binds one section'
                         % (len(found), [(s['section'], s.get('material_slot')) for s in found]))
    s = found[0]
    if s.get('cloth_asset'):
        raise ValueError('section %s (%s) already carries the clothing asset %s' % (s['section'], s.get('material_slot'),
                                                                                    s['cloth_asset']))
    picked = s['picked'] if isinstance(s['picked'], int) else sum(1 for x in s.get('share') or [] if x >= dominance)
    deg = int(s.get('degenerate_triangles') or 0)
    if deg:
        # SplitSection moves every polygon whose vertices are all the hair's, a degenerate one too, so a split would
        # hand the clothing factory the same triangles it refuses (HeroStrapCloth.cpp SplitSection)
        raise ValueError('section %s (%s) holds %d degenerate welded triangles: the clothing factory refuses them and '
                         'a split carries them along' % (s['section'], s.get('material_slot'), deg))
    return {'section': s['section'], 'slot': s.get('material_slot'), 'vertices': s.get('vertices'), 'picked': picked,
            'degenerate': deg, 'cloth_asset': s.get('cloth_asset') or '', 'split': picked != s.get('vertices')}


def chain_lines(chains, tails, ref_tms):
    """{root: [points]}: each chain's centre line at the reference pose, its bones then its tail (component space)."""
    af = _af()
    out = {}
    for root, bones in chains.items():
        pts = [list(ref_tms[b][:3]) for b in bones]
        tb, local = tails[root]
        tm = ref_tms[tb]
        end = af.add(tm[:3], af.qrot(tm[3:], local))
        if math.dist(end, pts[-1]) > 1e-6:
            pts.append(end)
        out[root] = pts
    return out


def on_line(p, pts):
    """(arc length from the line's start at p's closest point, distance from it)."""
    af = _af()
    best, s0 = None, 0.0
    for a, b in zip(pts, pts[1:]):
        t, q = af.seg_closest(p, a, b)
        d = math.dist(p, q)
        if best is None or d < best[1]:
            best = (s0 + t * math.dist(a, b), d)
        s0 += math.dist(a, b)
    return best


def paint_of(where, entry):
    """Max distance per particle from where each sits ([(chain index, arc length s, distance d from the line)]): per
    arc-length bin (BIN_CM) of a chain the sheet's half-width is its farthest particle, and the sheet's tip end is its
    chain's farthest s. Free weight across: the larger of the side band's (0 band_cm in from the side edge, rising to 1
    at it) and the hem's (0 hem_cm up from the tip end, rising to 1 at it; none with hem_cm 0). Along: 0 within
    root_pin_cm of the root, rising to 1 over root_ramp_cm. Max distance reach_cm times both; a particle with any free
    weight gets at least MIN_FREE_CM, one with none 0 (kinematic: it keeps its skin and is skipped by collision)."""
    width, far = {}, {}
    for i, s, d in where:
        key = (i, int(math.floor(s / BIN_CM)))
        width[key] = max(width.get(key, 0.0), d)
        far[i] = max(far.get(i, s), s)
    band, hem, reach = float(entry['band_cm']), float(entry.get('hem_cm', 0.0)), float(entry['reach_cm'])
    pin, ramp = float(entry['root_pin_cm']), float(entry['root_ramp_cm'])
    md = []
    for i, s, d in where:
        w = width[(i, int(math.floor(s / BIN_CM)))]
        side = min(1.0, max(0.0, (d - (w - band)) / band))
        tip = min(1.0, max(0.0, (s - (far[i] - hem)) / hem)) if hem > 0 else 0.0
        along = 0.0 if s <= pin else 1.0 if s >= pin + ramp else (s - pin) / ramp
        m = reach * max(side, tip) * along
        md.append(round(max(m, MIN_FREE_CM), 2) if m > 0 else 0.0)
    return md, width


def plan_paint(particles, lines, entry):
    """Max distance per particle (reference pose, component space) and where each sits: ([cm], {'chain': [index into
    sorted roots], 's': [arc length], 'd': [distance from the line], 'free', 'kinematic', 'max_cm', 'half_width_cm':
    {root: widest}}). A particle belongs to the nearest chain line; the paint is paint_of."""
    roots = sorted(lines)
    where = []
    for p in particles:
        best = None
        for i, r in enumerate(roots):
            s, d = on_line(p, lines[r])
            if best is None or d < best[2]:
                best = (i, s, d)
        where.append(best)
    md, width = paint_of(where, entry)
    free = sum(1 for m in md if m > 0)
    return md, {'chain': [w[0] for w in where], 's': [round(w[1], 2) for w in where],
                'd': [round(w[2], 2) for w in where], 'roots': roots, 'free': free, 'kinematic': len(md) - free,
                'max_cm': max(md, default=0.0),
                'half_width_cm': {r: round(max((v for (i, _b), v in width.items() if i == k), default=0.0), 2)
                                  for k, r in enumerate(roots)}}


def paint_gaps(md, particles, lines, entry):
    """[what is wrong] with a painted asset, read back (GarmentPoints' particles and max distances), checked by its
    own rules rather than by re-running the paint: on every chain's sheet something held and something free; no free
    particle within root_pin_cm of a chain's root; none beyond reach_cm; the sheet wider than the band."""
    gaps = []
    if len(md) != len(particles):
        return ['%d max distances for %d particles' % (len(md), len(particles))]
    if not any(m > 0 for m in md) or all(m > 0 for m in md):
        gaps.append('%d of %d particles free: the band is either missing or the whole sheet' %
                    (sum(1 for m in md if m > 0), len(md)))
    near, owner = [], []
    for p in particles:
        r, sd = min(((r, on_line(p, pts)) for r, pts in lines.items()), key=lambda x: x[1][1])
        near.append(sd)
        owner.append(r)
    for r in sorted(lines):
        mine = [m for m, o in zip(md, owner) if o == r]
        if mine and (not any(m > 0 for m in mine) or all(m > 0 for m in mine)):
            gaps.append('the %s sheet has %d of %d particles free: its band is missing or the whole sheet'
                        % (r, sum(1 for m in mine if m > 0), len(mine)))
    widest = max((d for _s, d in near), default=0.0)
    for k, (m, (s, d)) in enumerate(zip(md, near)):
        if m <= 0:
            continue
        if s < float(entry['root_pin_cm']) - 1e-6:
            gaps.append('particle %d is free %.2f cm from its root (held within %s)' % (k, s, entry['root_pin_cm']))
        if m > float(entry['reach_cm']) + 1e-6:
            gaps.append('particle %d reaches %.2f cm (at most %s)' % (k, m, entry['reach_cm']))
        if d < 0.0:
            gaps.append('particle %d has a negative distance' % k)
        if len(gaps) > 8:
            break
    if widest <= float(entry['band_cm']):
        gaps.append('the sheet is %.2f cm wide either side of its line, no wider than the band' % widest)
    return gaps


# ---- the request, the record, staleness ----------------------------------------------------------------------------

def duplicate_path(short):
    return '/Game/MT/%s/SK_MT_%s_HairCloth' % (short, short)


def bodies_path(short):
    return '/Game/MT/%s/PA_MT_%s_HairCollision' % (short, short)


def record_path(rig):
    import dyn_hero
    return os.path.join(dyn_hero.RECORDS, 'hair_cloth_%s.json' % rig)


def file_digest(path):
    """sha256[:16] of a file's bytes, or None when it is not on disk."""
    import hashlib
    if not path or not os.path.isfile(path):
        return None
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for block in iter(lambda: f.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()[:16]


def request(hero, entry):
    """What the build makes from, all of it offline: its digest is the build's staleness key. The source mesh by path
    and by its package's bytes (the section, the skin and the reference pose the paint reads: a reimport at the same
    path changes them), and the skeleton the reference pose is read on."""
    import asset_pipeline
    chains = chains_of(hero['profile'], entry)
    return {'builder': BUILDER, 'source': hero['mesh'],
            'source_file': file_digest(asset_pipeline.content_file(hero['mesh'])),
            'skeleton': (hero['profile'].get('primary') or {}).get('skeleton'), 'chains': chains,
            'tails': tails_of(hero['profile'], chains), 'params': {k: entry[k] for k in BUILD_KEYS},
            'bodies': bodies_spec(hero['profile']), 'asset': ASSET,
            'mesh': duplicate_path(hero['short']), 'bodies_path': bodies_path(hero['short'])}


def request_digest(hero, entry):
    import asset_pipeline
    return asset_pipeline.digest(request(hero, entry))


def load_record(rig):
    path = record_path(rig)
    if not os.path.isfile(path):
        return None
    with open(path, encoding='utf-8') as f:
        return json.load(f)


def stale(hero, exists=None):
    """Why the hero's hair cloth must be (re)built, or None when it need not be: no entry, or one whose record is of
    this very request with both assets on disk. exists(path): whether a /Game asset's file is there (default: its
    content file)."""
    entry = entry_of(hero['profile'])
    if entry is None:
        return None
    if exists is None:
        import asset_pipeline
        exists = lambda p: os.path.isfile(asset_pipeline.content_file(p))     # noqa: E731
    rec = load_record(hero['rig'])
    if rec is None:
        return 'no build record (%s)' % record_path(hero['rig'])
    if rec.get('request_digest') != request_digest(hero, entry):
        return 'the request changed since the build (record %s, now %s)' % (rec.get('request_digest'),
                                                                             request_digest(hero, entry))
    lost = [p for p in (rec.get('mesh'), rec.get('bodies_path')) if not p or not exists(p)]
    if lost:
        return 'built assets missing: %s' % lost
    return None


def rendered(hero, mesh=None):
    """The build record when the review renders the hair cloth duplicate (enabled, built, not stale), else None.
    mesh: only when it is the record's mesh. Raises, with the command, when enabled but missing or stale."""
    entry = entry_of(hero['profile'])
    if not entry or not entry.get('enabled'):
        return None
    why = stale(hero)
    if why:
        raise ValueError('%s: secondary.%s is enabled but its build is stale: %s. Run python Scripts/hair_cloth.py '
                         '--hero %s --build (editor up, PowerShell), or the whole sequence: python Scripts/mt.py '
                         'review ...' % (hero['rig'], ENTRY, why, hero['rig']))
    rec = load_record(hero['rig'])
    if mesh is not None and str(mesh).split('.')[0] != rec['mesh']:
        return None
    return dict(rec, config=config(entry))


def review_mesh(hero):
    """The mesh a review renders for the hero's hair: the duplicate when enabled (rendered raises when stale), else
    None."""
    rec = rendered(hero)
    return rec['mesh'] if rec else None


def sampled_bones(rec):
    """The bones a render must record for the measure: the bodies', each chain's, and their tail bone's."""
    if not rec:
        return []
    out = {b['bone'] for b in rec['bodies']['bodies']} | ({rec['head']} if rec.get('head') else set())
    for bones in rec['chains'].values():
        out |= set(bones)
    return sorted(out)


def collision_gaps(readback, rec):
    """[what is wrong] with the hair asset's collision on the mesh about to render (a ClothCollisionBodies readback):
    its physics asset is the built bodies, every body and shape mapped to the mesh's bones."""
    a = next((x for x in (readback or {}).get('assets') or [] if x.get('name') == rec['asset']), None)
    if a is None:
        return ['the mesh has no clothing asset %s' % rec['asset']]
    if str(a.get('physics_asset') or '').split('.')[0] != rec['bodies_path']:
        return ['%s collides with %r, not %s' % (rec['asset'], a.get('physics_asset'), rec['bodies_path'])]
    if not a.get('bodies') or a.get('mapped_bodies') != a.get('bodies') or not a.get('shapes') \
            or a.get('mapped_shapes') != a.get('shapes'):
        return ['%s: %s/%s bodies and %s/%s shapes mapped' % (rec['asset'], a.get('mapped_bodies'), a.get('bodies'),
                                                              a.get('mapped_shapes'), a.get('shapes'))]
    return []


# ---- the build (editor) ------------------------------------------------------------------------------------------

def kind(log):
    """The asset_pipeline kind of the hair cloth duplicate. log: filled with what each tool said."""
    import asset_pipeline
    import strap_cloth as sc

    def build(ops, path, spec):
        if not sc._true(ops.py("bool(unreal.EditorAssetLibrary.duplicate_asset(%r, %r))\n" % (spec['source'], path),
                               timeout=900)):
            raise RuntimeError('duplicate_asset %s -> %s failed' % (spec['source'], path))
        bones = sorted({b for bs in spec['chains'].values() for b in bs})
        section = spec['section']
        if spec['split']:
            got = sc._tool(ops, "unreal.HeroDynamicsTools.split_section(unreal.load_asset(%r), %d, "
                                "list(map(unreal.Name, %r)), %r, %r, unreal.Name('None'))\n"
                           % (path, section, bones, spec['params']['dominance'], SLOT))
            log['split'] = got
            section = got['new_section']
        got = sc._tool(ops, "unreal.HeroDynamicsTools.create_section_cloth(unreal.load_asset(%r), %d, %r, '', %r)\n"
                       % (path, section, ASSET, float(spec['params']['thickness_cm'])))
        log['cloth'] = got
        asset = next(a for a in sc._garment(ops, path)['assets'] if a['name'] == ASSET)
        particles = [asset['xyz'][i:i + 3] for i in range(0, len(asset['xyz']), 3)]
        md, where = plan_paint(particles, spec['lines'], spec['params'])
        log['paint'] = {k: where[k] for k in ('free', 'kinematic', 'max_cm', 'half_width_cm')}
        log['where'] = where
        sc._tool(ops, "unreal.HeroDynamicsTools.set_cloth_max_distances(unreal.load_asset(%r), %r, %r, %r)\n"
                 % (path, ASSET, list(range(len(md))), md))
        # the drive's map at 1: a run that sets no drive (a bake-only reference) follows the skin; a run's
        # SetAnimDrive sets both ends of the range, so the map then changes nothing
        log['drive_map'] = sc._tool(ops, "unreal.HeroDynamicsTools.set_cloth_weight_map(unreal.load_asset(%r), %r, "
                                         "'AnimDriveStiffness', %r, True)\n" % (path, ASSET, [1.0] * len(md)))
        log['collision'] = sc._tool(ops, "unreal.HeroDynamicsTools.set_clothing_physics_asset(unreal.load_asset(%r), "
                                         "%r, unreal.load_asset(%r), False)\n" % (path, [ASSET], spec['bodies_path']))

    def describe(ops, path, spec):
        bones = sorted({b for bs in spec['chains'].values() for b in bs})
        return {'skin': sc._skin(ops, path, bones, spec['params']['dominance']), 'garment': sc._garment(ops, path),
                'collision': sc._tool(ops, "unreal.HeroDynamicsTools.cloth_collision_bodies(unreal.load_asset(%r))\n"
                                      % path),
                'configs': sc._tool(ops, "unreal.HeroDynamicsTools.cloth_configs(unreal.load_asset(%r))\n" % path)}

    def save(ops, path):
        if not sc._true(ops.py("bool(unreal.EditorAssetLibrary.save_asset(%r, only_if_is_dirty=False))\n" % path,
                               timeout=900)):
            raise RuntimeError('save_asset %s did not reach disk' % path)

    return asset_pipeline.Kind('hair_cloth', build, describe, mismatch, save)


def mismatch(spec, d):
    """[difference] between the build spec and the duplicate read back (no code shared with the build's steps): the
    hair's section carries the asset; the asset's paint holds by its rules (paint_gaps); its physics asset is the
    bodies, every body and shape mapped, as many bodies as the spec; self collision off."""
    gaps = []
    secs = [s for s in (d.get('skin') or {}).get('sections') or [] if s.get('cloth_asset') == ASSET]
    if len(secs) != 1:
        gaps.append('%d sections carry %s' % (len(secs), ASSET))
    elif spec['split'] and secs[0].get('material_slot') != SLOT:
        gaps.append('%s is bound to slot %s, not the split hair %s' % (ASSET, secs[0].get('material_slot'), SLOT))
    a = next((x for x in (d.get('garment') or {}).get('assets') or [] if x.get('name') == ASSET), None)
    if a is None:
        return gaps + ['no clothing asset %s' % ASSET]
    pts = [a['xyz'][i:i + 3] for i in range(0, len(a['xyz']), 3)]
    gaps += paint_gaps(a.get('max_distance') or [], pts, spec['lines'], spec['params'])
    c = next((x for x in (d.get('collision') or {}).get('assets') or [] if x.get('name') == ASSET), None)
    want = spec['bodies_path'].split('.')[0]
    if c is None or str(c.get('physics_asset') or '').split('.')[0] != want:
        gaps.append('%s collides with %s, not %s' % (ASSET, (c or {}).get('physics_asset'), want))
    elif c.get('bodies') != len(spec['bodies']['bodies']) or c.get('mapped_bodies') != c.get('bodies') \
            or not c.get('shapes') or c.get('mapped_shapes') != c.get('shapes'):
        gaps.append('%s: %s/%s bodies, %s/%s shapes mapped (want %d bodies)' % (
            ASSET, c.get('mapped_bodies'), c.get('bodies'), c.get('mapped_shapes'), c.get('shapes'),
            len(spec['bodies']['bodies'])))
    cfg = ((d.get('configs') or {}).get('assets') or {}).get(ASSET) or {}
    chaos = next((v for k, v in cfg.items() if 'ChaosClothConfig' in k), None)
    if chaos is None:
        gaps.append('%s has no Chaos cloth config' % ASSET)
    elif str(chaos.get('bUseSelfCollisions', 'False')) != 'False':
        gaps.append('%s self collision is %s' % (ASSET, chaos.get('bUseSelfCollisions')))
    return gaps


def build_main(rig):
    import asset_pipeline
    import dyn_hero
    import hero_kinds
    import hero_onboard
    import strap_cloth as sc
    h = dyn_hero.resolve(rig)
    entry = entry_of(h['profile'])
    if entry is None:
        raise SystemExit('HAIR_CLOTH %s: no secondary.%s in the profile: nothing to build' % (rig, ENTRY))
    req = request(h, entry)
    ops = hero_onboard._ops()
    editor = ops.py("unreal.Paths.convert_relative_path_to_full(unreal.Paths.project_dir())", timeout=120)
    if not sc.same_project(editor, os.path.dirname(HERE)):
        raise SystemExit('HAIR_CLOTH the editor answering runs %s, not this checkout' % editor)
    bones = sorted({b for bs in req['chains'].values() for b in bs})
    hair = hair_section(sc._skin(ops, h['mesh'], bones, entry['dominance']), entry['dominance'])
    print('HAIR_CLOTH %s: section %s (%s), %s vertices, %s on the hair chains, %s degenerate triangles: %s'
          % (rig, hair['section'], hair['slot'], hair['vertices'], hair['picked'], hair['degenerate'],
             'split into %s first' % SLOT if hair['split'] else 'the whole section is the hair'))
    ref = hero_onboard._ref_tms(h)
    spec = dict(req, section=hair['section'], split=hair['split'],
                lines=chain_lines(req['chains'], req['tails'], ref))
    built_pa = {}
    pa = asset_pipeline.realize(ops, hero_kinds.physics(h['mesh'], built_pa), req['bodies_path'], req['bodies'])
    print('HAIR_CLOTH %s: bodies %s (%s)' % (rig, req['bodies_path'], ', '.join(
        '%s %d shapes' % (b['bone'], len(b['elements'])) for b in req['bodies']['bodies'])))
    log = {}
    built = asset_pipeline.realize(ops, kind(log), req['mesh'], spec)
    for k in ('split', 'cloth', 'paint'):
        print('HAIR_CLOTH %s %s %s' % (rig, k, json.dumps(log.get(k), sort_keys=True)))
    drive = config(entry)
    model = drive_response(drive.get('anim_drive_stiffness', 0.0), drive.get('anim_drive_damping', 0.0))
    rec = {'rig': rig, 'request_digest': asset_pipeline.digest(req), 'mesh': req['mesh'],
           'bodies_path': req['bodies_path'], 'asset': ASSET, 'chains': req['chains'], 'tails': req['tails'],
           'head': (h['profile'].get('roles') or {}).get('head'),     # the measure's frame, not a build input
           'bodies': req['bodies'], 'section': hair, 'spec_digest': built['spec_digest'],
           'bodies_digest': pa['spec_digest'], 'paint': log.get('paint'), 'where': log.get('where'),
           'configs_from': (log.get('cloth') or {}).get('configs_from'), 'drive_model': model}
    with open(record_path(rig), 'w', encoding='utf-8') as f:
        json.dump(rec, f, sort_keys=True)
    print('HAIR_CLOTH %s: built %s (%s, configs %s); run-time anim drive %s / damping %s (model at %.1f Hz: rms %.3f '
          'cm, sag %.3f cm); record %s' % (rig, req['mesh'], built['spec_digest'], rec['configs_from'],
                                           drive.get('anim_drive_stiffness'), drive.get('anim_drive_damping'),
                                           DRIVE_HZ, model['rms_cm'], model['sag_cm'], record_path(rig)))
    return 0


# ---- the measure (offline, from a review's samples) ----------------------------------------------------------------

def _pts(flat):
    return [flat[i:i + 3] for i in range(0, len(flat or ()), 3)]


def _state(sample, asset=ASSET):
    return next((a for a in ((sample.get('cloth_state') or {}).get('assets') or []) if a.get('name') == asset), None)


def depths(points, bodies, tm, keep):
    """{role group: (deepest cm, particle)} of points[keep] inside the bodies posed by tm ('arm' the upper and lower
    arms, 'hand' the hands); a body whose bone tm lacks is left out."""
    import cloth_rest
    import hit_reaction_core as core
    out = {}
    for b in bodies:
        if b['bone'] not in tm:
            continue
        group = 'hand' if b['role'].startswith('hand') else 'arm'
        for sh in core.body_tapered(b, tm):
            for i in keep:
                dd = cloth_rest.depth(points[i], sh)
                if group not in out or dd > out[group][0]:
                    out[group] = (dd, i)
    return out


def _local(head, p):
    af = _af()
    return af.qrot(af.qconj(head[3:]), af.sub(p, head[:3]))


def _corr(a, b):
    fa = [x for v in a for x in v]
    fb = [x for v in b for x in v]
    ma, mb = sum(fa) / len(fa), sum(fb) / len(fb)
    num = sum((x - ma) * (y - mb) for x, y in zip(fa, fb))
    den = math.sqrt(sum((x - ma) ** 2 for x in fa) * sum((y - mb) ** 2 for y in fb))
    return num / den if den > 0 else None


def independence(t1, t2, heads, skip=SKIP):
    """The two strands' tips as the hair renders were judged (dense-hair-chain.md, 'independence scorecard'): the
    correlation of their frame-to-frame velocities (world, every component pooled) and the spread (standard deviation)
    of their separation in the head's frame, the first `skip` frames left out. {'corr', 'spread_cm', 'mean_cm'}."""
    af = _af()
    v1 = [af.sub(b, a) for a, b in zip(t1, t1[1:])][skip:]
    v2 = [af.sub(b, a) for a, b in zip(t2, t2[1:])][skip:]
    sep = [math.dist(_local(h, a), _local(h, b)) for a, b, h in zip(t1, t2, heads)][skip:]
    if len(v1) < 2 or not sep:
        return {'corr': None, 'spread_cm': None, 'mean_cm': None}
    m = sum(sep) / len(sep)
    return {'corr': None if _corr(v1, v2) is None else round(_corr(v1, v2), 3),
            'spread_cm': round(math.sqrt(sum((s - m) ** 2 for s in sep) / len(sep)), 2), 'mean_cm': round(m, 2)}


def measure(samples, rec, fps=30.0):
    """A render's hair cloth, from its samples (the driver's, last per frame, with ClothRuntimeState particles):
    per frame the particles' depth in the arm and hand bodies, simulated ('cloth') and as skinned ('chain', what
    the sheet drew before: the chain alone), the first frames' jump from target and speed against the rest ('first'),
    the whole clip's largest jump ('clip'), the particles more than OVER_CM past their painted max distance ('over':
    frames, the worst and its frame and particle, how many at the last frame), and the tips' independence for the
    bones, the skinned tips and the simulated tips. None without particle data."""
    af = _af()
    head = rec.get('head') or 'head'
    where = rec.get('where') or {}
    rows = [s for s in samples if (_state(s) or {}).get('sim_xyz')]
    if not rows:
        return None
    bodies = rec['bodies']['bodies']
    out = {'frames': len(rows), 'cloth': {}, 'chain': {}, 'first': [], 'tips': {},
           'over': {'frames': 0, 'max_cm': 0.0, 'max_k': None, 'particle': None, 'max_distance_cm': None,
                    'last_count': 0}}
    prev = None
    speeds, jumps, ks = [], [], []
    tip_idx = {}
    roots = where.get('roots') or sorted(rec['chains'])
    for k, r in enumerate(roots):
        far = max((s for c, s in zip(where.get('chain') or [], where.get('s') or []) if c == k), default=None)
        tip_idx[r] = [i for i, (c, s) in enumerate(zip(where.get('chain') or [], where.get('s') or []))
                      if c == k and far is not None and s >= far - TIP_CM]
    series = {'bone': {r: [] for r in roots}, 'chain': {r: [] for r in roots}, 'cloth': {r: [] for r in roots}}
    heads = []
    for s in rows:
        st = _state(s)
        sim, anim, md = _pts(st['sim_xyz']), _pts(st.get('xyz')), st.get('max_distance') or []
        if where.get('s') and len(where['s']) != len(sim):
            raise ValueError('frame %s has %d hair particles, the build record %d: the render is of another build'
                             % (s.get('k'), len(sim), len(where['s'])))
        free = [i for i, m in enumerate(md) if m >= 0.1]
        # every particle is scored, held ones too: a pinned edge in a sleeve is in both scores, never out of them
        for key, pts in (('cloth', sim), ('chain', anim)):
            if not pts:
                continue
            for group, (dd, _i) in depths(pts, bodies, s['tm'], range(len(pts))).items():
                g = out[key].setdefault(group, {'deep_frames': 0, 'max_cm': -1e9, 'max_k': None})
                g['deep_frames'] += 1 if dd > DEEP_CM else 0
                if dd > g['max_cm']:
                    g['max_cm'], g['max_k'] = round(dd, 2), s['k']
        jump = max((math.dist(sim[i], anim[i]) for i in free), default=0.0) if anim else 0.0
        speed = (max((math.dist(sim[i], prev[i]) for i in free), default=0.0) * fps
                 if prev is not None and len(prev) == len(sim) else None)
        prev = sim
        jumps.append(jump)
        speeds.append(speed)
        ks.append(s['k'])
        if anim and md:
            # dragged: a particle held off its skinned position by more than its painted max distance allows (the
            # max distance is the solver's own bound; only a contact that wins over it can do this)
            past = [(math.dist(sim[i], anim[i]) - m, i) for i, m in enumerate(md)
                    if math.dist(sim[i], anim[i]) > m + OVER_CM]
            o = out['over']
            o['last_count'] = len(past)
            if past:
                o['frames'] += 1
                worst = max(past)
                if worst[0] > o['max_cm']:
                    o.update(max_cm=round(worst[0], 2), max_k=s['k'], particle=worst[1],
                             max_distance_cm=round(md[worst[1]], 2))
        if head in s['tm']:
            heads.append(s['tm'][head])
            for r in roots:
                tb, local = rec['tails'][r]
                tm = s['tm'].get(tb)
                series['bone'][r].append(af.add(tm[:3], af.qrot(tm[3:], local)) if tm else None)
                for key, pts in (('chain', anim), ('cloth', sim)):
                    idx = tip_idx[r]
                    series[key][r].append([sum(pts[i][c] for i in idx) / len(idx) for c in range(3)]
                                          if idx and pts else None)
    rest = sorted(x for x in speeds[4:] if x is not None)
    out['first'] = {'jump_cm': [round(j, 2) for j in jumps[:4]], 'speed_cm_s': [None if v is None else round(v, 1)
                                                                                  for v in speeds[:4]],
                    'rest_speed_p50': round(rest[len(rest) // 2], 1) if rest else None,
                    'rest_speed_max': round(rest[-1], 1) if rest else None,
                    'rest_jump_max': round(max(jumps[4:], default=0.0), 2)}
    top = max(range(len(jumps)), key=lambda j: jumps[j]) if jumps else None
    out['clip'] = {'jump_max_cm': round(jumps[top], 2) if top is not None else None,
                   'jump_max_k': ks[top] if top is not None else None}
    if len(roots) == 2:
        a, b = roots
        for key in ('bone', 'chain', 'cloth'):
            s1, s2 = series[key][a], series[key][b]
            ok = [i for i in range(len(heads)) if s1[i] is not None and s2[i] is not None]
            out['tips'][key] = independence([s1[i] for i in ok], [s2[i] for i in ok], [heads[i] for i in ok])
    return out


def measure_lines(rig, name, rep):
    if rep is None:
        return ['HAIR_CLOTH %s %s: no cloth particles in the samples (render with --cloth-particles)' % (rig, name)]
    out = []
    for group in ('arm', 'hand'):
        c, b = rep['cloth'].get(group), rep['chain'].get(group)
        if c or b:
            out.append('HAIR_CLOTH %s %s edge in %s: cloth %s frames > %.0f cm, deepest %s cm (k=%s); as skinned '
                       '(chain alone) %s frames, deepest %s cm (k=%s)' % (
                           rig, name, group, (c or {}).get('deep_frames'), DEEP_CM, (c or {}).get('max_cm'),
                           (c or {}).get('max_k'), (b or {}).get('deep_frames'), (b or {}).get('max_cm'),
                           (b or {}).get('max_k')))
    f, c = rep['first'], rep.get('clip') or {}
    out.append('HAIR_CLOTH %s %s first frames (%d): jump from target %s cm, speed %s cm/s' % (
        rig, name, len(f['jump_cm']), f['jump_cm'], f['speed_cm_s']))
    out.append('HAIR_CLOTH %s %s after the first frames: speed p50 %s, max %s cm/s, jump from target max %s cm; whole '
               'clip jump from target max %s cm (k=%s)' % (rig, name, f['rest_speed_p50'], f['rest_speed_max'],
                                                          f['rest_jump_max'], c.get('jump_max_cm'),
                                                          c.get('jump_max_k')))
    o = rep.get('over')
    if o is not None:
        out.append('HAIR_CLOTH %s %s past max distance (> %.1f cm beyond the paint): %s frames%s' % (
            rig, name, OVER_CM, o['frames'],
            ', worst %.2f cm past (k=%s, particle %s, painted %s cm), %d particles at the last frame'
            % (o['max_cm'], o['max_k'], o['particle'], o['max_distance_cm'], o['last_count'])
            if o['frames'] else ''))
    for key in ('bone', 'chain', 'cloth'):
        t = rep['tips'].get(key)
        if t:
            out.append('HAIR_CLOTH %s %s tips (%s): velocity correlation %s, separation spread %s cm (mean %s)'
                       % (rig, name, key, t['corr'], t['spread_cm'], t['mean_cm']))
    return out


def measure_cli(rig, dirs):
    import dyn_hero
    import mocap_review as mv
    h = dyn_hero.resolve(rig)
    rec = load_record(rig)
    if rec is None:
        raise SystemExit('HAIR_CLOTH %s: no build record' % rig)
    for d in dirs:
        with open(os.path.join(d, 'samples.json')) as f:
            doc = json.load(f)
        rows = mv.last_per_frame(doc.get(h['short']) or [])
        fps = float((doc.get('_run') or {}).get('fps') or 30.0)     # the capture's own rate (run_settings)
        try:
            rep = measure(rows, rec, fps)
        except ValueError as e:
            raise SystemExit('HAIR_CLOTH %s %s: %s' % (rig, d, e))
        for line in measure_lines(rig, os.path.basename(d.rstrip('/\\')), rep):
            print(line)
    return 0


def main(argv):
    import dyn_hero
    rig, rest = dyn_hero.hero_arg(argv)
    if rest[:1] == ['--build']:
        return build_main(rig)
    if rest[:1] == ['--measure'] and rest[1:]:
        return measure_cli(rig, rest[1:])
    if rest[:1] == ['--status']:
        h = dyn_hero.resolve(rig)
        entry = entry_of(h['profile'])
        why = stale(h) if entry else None
        print('HAIR_CLOTH %s: %s' % (rig, 'no secondary.%s' % ENTRY if entry is None else
                                     ('STALE: ' + why) if why else 'built and current, %s'
                                     % ('rendered by reviews' if entry.get('enabled') else 'not enabled')))
        return 0
    raise SystemExit(__doc__)


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
