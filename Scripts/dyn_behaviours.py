"""Reusable secondary-motion behaviours: load Scripts/dynamics_behaviours.json and resolve a part to one.

Pure Python (no editor). The intake resolves every part once (collider_autofit.build) and writes the result into the
profile, so the collision groups, the rig's spawners and the gate's identity all see the same assignment.
Spec: docs/specs/2026-10-28-dynamics-behaviours-design.md.

    lib = load()                                   # the library, every field and 'assign' target checked
    lib = load({'pendant': {'native': {'Strength': 0.5}}})   # an experiment override of VALUES, merged field by field
    name = resolve(part, lib, chosen)              # part: {'id', 'preset', 'kind'}; chosen: profile overrides by id
"""
import json
import math
import os

PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'dynamics_behaviours.json')
ENTRIES = {'native', 'flutter', 'twist', 'deforms_host', 'particle_radius_cm', 'chain_curves', 'tuned', 'confine',
           'rigid_hub', 'hangs_free', 'reference_cm'}
# reference_cm (number > 0, with a native AngleLimit): the part length the behaviour's cone was set for. A flap shorter
# than that simulates with the cone scaled by its length over reference_cm (part_angle_limit). A host's acceleration a
# swings a part of length L through about a / (L w^2), so on the same host a short part is thrown further in angle, and
# at the solver's 60 Hz step no spring holds it (#108: Phase's 2.9 cm boot zippers ran to 80-89 deg, 25-87 deg in one
# 30 fps frame; a 13 Hz spring still moves one only 42% of its error per step). In proportion, the widest swing a short
# part can make, edge to edge of its cone, is no more than a reference-length part's.
# hangs_free (bool): the part must hang free to be simulated: a piece of its own that hangs below its pivot at the
# reference pose (collider_autofit.hangs_free, measured by the intake fit); one that does not keeps its animated pose and
# the profile says why. For parts no name classifies (the small accessories, #108): a box mounted on a belt and the same
# box dangling from it differ only in where their mesh lies.
# rigid_hub (bool): a chain whose root is a hub (two or more of its bones hang directly from the root) carries its parts
# on a rigid band, the way a belt bone at the pelvis carries strips and packs fixed along the belt: the root's direct
# children are the attachment points and ride the animation with the root, so each part swings from where it is fixed
# (spawn_roots). As one branching chain, every attachment pivoted about the hub at the pelvis: Grux's strip attachments
# left the belt by 21-26 cm on average and the front strips' fell from 17 cm to their side to 1-2 cm, hanging from the
# middle, between the legs (round 6 review, both takes). A chain that is not a hub is unchanged.
# confine: {"strength_hz": Hz[, "at": "mid" | "rest"]}: a particle of the chain that rests on one side of the legs'
# mid-plane is held on that side by a soft plane confiner (dyn_confine), on the mid-plane or ("rest") no nearer the
# middle than the side's innermost particle rests; side to side only, the fore-and-aft swing is free.
# native Damping is the particle's WHOLE air drag: the rig's default is AIR_DAMPING_HZ and the solver adds none
# (dynamics_rig), so a behaviour states its total (soft_tissue 0: the breasts are specified to have zero
# drag).
# chain_curves: {'<Multiplier>': [[position, value], ...]}: FParticleChainCurves (RigDynamicsExecutionHelpers.h:38),
# multipliers on the particle properties along each chain, position 0 at the root to 1 at the leaf. Hair lying on a
# scalp needs a tight, stiff root and a free tip, or the clump lifts off and shows the scalp (Aurora, 2026-10-29).
CHAIN_CURVES = ('RadiusMultiplier', 'MassMultiplier', 'GravityMultiplier', 'StrengthMultiplier',
                'DampingRatioMultiplier', 'ExtraDampingMultiplier', 'DampingMultiplier', 'TargetModeMultiplier',
                'AngleLimitMultiplier', 'AngleLimitStrengthMultiplier')
# particle_radius_cm (number, (0, 5]): a CHAIN's collision particle radius when the 5 cm cloth default is too fat for the
# part (hair clumps lie on the scalp: a 5 cm particle starts inside the head, collider_autofit cannot shrink a rest copy
# that far, and the head pushes the hair out on the first frame). Flaps keep their tip-measured radius.
# deforms_host (bool): the part is skinned INTO its host surface by design (soft tissue), so the collider build keeps it
# even when almost none of its vertices are its own (collider_autofit PAINTED_SHARE drops such flaps otherwise).
# FRigDynamicsParticleProperties fields a behaviour may set (RigDynamicsData.h:560-650). Radius is the collision fit's
# (collider_autofit sizes particles from the mesh, and the clearance analysis reads the profile's radius); the collider
# lists are the profile's.
NATIVE = {'Mass': float, 'MovementType': str, 'GravityMultiplier': float, 'Strength': float, 'DampingRatio': float,
          'ExtraDamping': float, 'bAccelerationMode': bool, 'TargetVelocityInfluence': float, 'TargetMode': float,
          'AngleLimit': float, 'AngleLimitStrength': float, 'Damping': float, 'bScaleDampingByInverseMass': bool,
          'bCollideWithColliders': bool}
FLUTTER = ('FlutterRate', 'FlutterAmbient', 'FlutterSpeedGain')
# Strip twist (dynamics_rig twist modifier): roll = clamp(TwistGain x in-plane bend, +/-TwistMax deg).
TWIST = ('TwistGain', 'TwistMax')


def _check(name, spec):
    unknown = sorted(set(spec) - ENTRIES)
    if unknown:
        raise ValueError('behaviour %s has unknown entries %s (known: %s)' % (name, unknown, sorted(ENTRIES)))
    for field, value in (spec.get('native') or {}).items():
        want = NATIVE.get(field)
        if want is None:
            raise ValueError('behaviour %s sets %s, not a settable particle field (%s)' % (name, field, sorted(NATIVE)))
        ok = isinstance(value, bool) if want is bool else (
            isinstance(value, (int, float)) and not isinstance(value, bool) if want is float else isinstance(value, str))
        if not ok:
            raise ValueError('behaviour %s field %s = %r is not a %s' % (name, field, value, want.__name__))
    for flag in ('deforms_host', 'rigid_hub', 'hangs_free'):
        if flag in spec and not isinstance(spec[flag], bool):
            raise ValueError('behaviour %s %s = %r is not a bool' % (name, flag, spec[flag]))
    for curve, keys in (spec.get('chain_curves') or {}).items():
        if curve not in CHAIN_CURVES:
            raise ValueError('behaviour %s chain_curves has %s, not one of %s' % (name, curve, CHAIN_CURVES))
        pos = [k[0] for k in keys] if isinstance(keys, list) else []
        ok = (len(keys) >= 2 and all(isinstance(k, list) and len(k) == 2 and all(
            isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in k) for k in keys)
            and pos == sorted(pos) and pos[0] >= 0.0 and pos[-1] <= 1.0 and all(k[1] >= 0.0 for k in keys))
        if not ok:
            raise ValueError('behaviour %s chain_curves %s needs >= 2 [position 0..1 ascending, value >= 0] keys: %r'
                             % (name, curve, keys))
    if 'confine' in spec:
        import dyn_confine
        try:
            dyn_confine.check(spec['confine'] if isinstance(spec['confine'], dict) else {})
        except ValueError as exc:
            raise ValueError('behaviour %s %s' % (name, exc))
    r = spec.get('particle_radius_cm')
    if r is not None and (isinstance(r, bool) or not isinstance(r, (int, float)) or not 0.0 < r <= 5.0):
        raise ValueError('behaviour %s particle_radius_cm = %r is not in (0, 5]' % (name, r))
    if 'reference_cm' in spec:
        ref = spec['reference_cm']
        if isinstance(ref, bool) or not isinstance(ref, (int, float)) or not math.isfinite(ref) or ref <= 0.0:
            raise ValueError('behaviour %s reference_cm = %r is not a length > 0' % (name, ref))
        if not (spec.get('native') or {}).get('AngleLimit'):
            raise ValueError('behaviour %s reference_cm needs a native AngleLimit to scale' % name)
    for entry, keys in (('flutter', FLUTTER), ('twist', TWIST)):
        mod = spec.get(entry)
        if mod is None:
            continue
        if set(mod) != set(keys):
            raise ValueError('behaviour %s %s needs exactly %s, has %s' % (name, entry, keys, sorted(mod)))
        bad = sorted(k for k, v in mod.items()
                     if not isinstance(v, (int, float)) or isinstance(v, bool) or not math.isfinite(v))
        if bad:
            raise ValueError('behaviour %s %s values %s are not finite numbers' % (name, entry, bad))
        # A gain may be negative or over-cranked; a limit is a magnitude (a negative one inverts the clamp: at gain 0
        # the roll would be the limit, review).
        if entry == 'twist' and mod['TwistMax'] < 0.0:
            raise ValueError('behaviour %s twist TwistMax %r is negative' % (name, mod['TwistMax']))


def part_angle_limit(behaviour, chain):
    """The cone (native AngleLimit, deg) one part simulates with: its behaviour's, or for a flap shorter than the
    behaviour's reference_cm, that scaled by the flap's length (its tail, the one moving segment) over reference_cm, to
    0.1 deg. None when the behaviour sets no cone. A chain keeps the behaviour's: each of its segments has its own
    lever. behaviour: the behaviour's spec; chain: the part's profile entry (colliders.chains)."""
    behaviour = behaviour or {}
    cone = (behaviour.get('native') or {}).get('AngleLimit')
    ref = behaviour.get('reference_cm')
    tails = (chain or {}).get('tails') or []
    if cone is None or ref is None or (chain or {}).get('kind') != 'flap' or not tails:
        return cone
    length = tails[0]['length_cm']
    return cone if length >= ref else round(cone * length / ref, 1)


def spawn_roots(behaviour, root, bones, parent_of):
    """The bones a chain is spawned from (each a kinematic particle that rides the animation): the chain's root, or,
    for a behaviour with rigid_hub whose root has two or more children among `bones`, those children in `bones` order.
    behaviour: the behaviour's spec; parent_of: {bone: parent bone}."""
    if not (behaviour or {}).get('rigid_hub'):
        return [root]
    kids = [b for b in bones if b != root and parent_of.get(b) == root]
    return kids if len(kids) >= 2 else [root]


# Attachment behaviours: a rigid hub carries parts of different weight on one band (a belt's long strips and its short
# pouches), and one ParticleProperties per chain gave them all the strips' setting. A profile pick
# 'secondary.behaviours.<part id>/<attachment bone>' gives one attachment (a bone hanging directly from the hub's root,
# a spawn root) its own behaviour; the rig spawns that hub's attachments in groups, one SpawnDynamicsChains per
# behaviour (dynamics_rig). Only the particle properties differ: what the chain shares (its particle radius and
# colliders, confiner, flutter, twist, chain curves, the hub rule itself) stays the chain's, so an attachment
# behaviour holds 'native' (and its 'tuned' note) only, and no collision switch.
ATTACHMENT_SEP = '/'
ATTACHMENT_ENTRIES = {'native', 'tuned'}


def attachment_key(key):
    """(part id, attachment bone) for a 'secondary.behaviours' key naming one attachment, else None (a part pick)."""
    if not isinstance(key, str) or ATTACHMENT_SEP not in key:
        return None
    part, bone = key.split(ATTACHMENT_SEP, 1)
    if not part or not bone or ATTACHMENT_SEP in bone:
        raise ValueError('secondary.behaviours key %r: an attachment pick is <part id>/<attachment bone>' % key)
    return part, bone


def check_attachment_behaviour(name, lib):
    """An attachment's behaviour must exist and differ from its chain's in particle properties only. Raises."""
    spec = lib['behaviours'].get(name)
    if spec is None:
        raise ValueError('an attachment picks unknown behaviour %s' % name)
    extra = sorted(set(spec) - ATTACHMENT_ENTRIES)
    if extra:
        raise ValueError('behaviour %s has %s, which a chain shares across its attachments: an attachment behaviour '
                         'sets native particle properties only' % (name, extra))
    if 'bCollideWithColliders' in (spec.get('native') or {}):
        raise ValueError('behaviour %s sets bCollideWithColliders: what an attachment collides with is its chain\'s'
                         % name)


def attachment_picks(chosen, lib, parts, behaviour_of):
    """The profile's attachment picks (secondary.behaviours '<part id>/<bone>' keys) by chain root:
    {root: {bone: behaviour}}. parts: the simulated parts (each {'id', 'root', 'bones'}); behaviour_of: {root: the
    chain's resolved behaviour}. Refused (ValueError): a part the intake did not find, a bone that is not one of the
    part's own below its root, a part whose behaviour is no rigid hub (its attachments are not spawned apart), a
    behaviour with more than particle properties (check_attachment_behaviour). Whether the bone hangs directly from
    the root (a spawn root) needs the skeleton's parents: the rig build checks it (attachment_groups)."""
    by_id = {p.get('id', p['root']): p for p in parts}
    out = {}
    for key, name in sorted((chosen or {}).items()):
        got = attachment_key(key)
        if got is None:
            continue
        pid, bone = got
        part = by_id.get(pid)
        if part is None:
            raise ValueError('secondary.behaviours %s names a part the intake did not find: %s' % (key, pid))
        if bone == part['root'] or bone not in part.get('bones', []):
            raise ValueError('secondary.behaviours %s: %s is not one of part %s\'s bones below its root'
                             % (key, bone, pid))
        if not (lib['behaviours'].get(behaviour_of.get(part['root'])) or {}).get('rigid_hub'):
            raise ValueError('secondary.behaviours %s: part %s (%s) is not a rigid hub, its attachments are not spawned '
                             'apart' % (key, pid, behaviour_of.get(part['root'])))
        check_attachment_behaviour(name, lib)
        out.setdefault(part['root'], {})[bone] = name
    return out


def attachment_groups(behaviour, roots, attachments=None):
    """A chain's spawn roots grouped by behaviour, one spawner each: [(behaviour, [roots])], the chain's own behaviour
    first (left out when every root has a pick), then each picked behaviour by name, roots in their `roots` order.
    Raises when a pick names a bone that is not a spawn root (the hub's attachments, spawn_roots)."""
    picks = dict(attachments or {})
    stray = sorted(set(picks) - set(roots))
    if stray:
        raise ValueError('attachment picks %s are not attachments of the hub (spawn roots %s)' % (stray, roots))
    own = [r for r in roots if picks.get(r, behaviour) == behaviour]
    out = [(behaviour, own)] if own else []
    for name in sorted({b for b in picks.values() if b != behaviour}):
        out.append((name, [r for r in roots if picks.get(r) == name]))
    return out


def fold_spawn_roots(spawners, chains, order, sep):
    """{chain root: [spawn roots]} from a built rig's chain spawners {spawner key (its node name less 'Chain_'):
    [root bones]}: '<root>' and every '<root><sep><behaviour>' (an attachment group's spawner, attachment_groups) of
    the same chain folded into one entry, in the chain's bone order (`order`: {root: bones}, the order spawn_roots
    gives). A key naming no chain of `chains` stays as it is."""
    out = {}
    for key, roots in sorted(spawners.items()):
        if key not in chains:
            key = next((r for r in sorted(chains, key=len, reverse=True) if key.startswith(r + sep)), key)
        out.setdefault(key, []).extend(roots)
    for key, roots in out.items():
        bones = order.get(key) or []
        out[key] = sorted(roots, key=lambda b: (bones.index(b) if b in bones else len(bones), b))
    return out


def hub_attachments(profile, parents, lib=None):
    """What a rigid hub's chains hold still and swing from, by the rule the rig builder uses (spawn_roots over each
    profile chain's bones and the skeleton's parents): {'kinematic': [the attachment bones, which ride the animation],
    'spawn_roots': {chain root: [what it is spawned from]}, 'pivot': {tail leaf bone: the attachment it hangs from},
    'paths': {tail leaf bone: [its attachment, ..., the leaf]} (the bones that swing, top down)}."""
    lib = lib or load()
    bones = {c['root']: c['bones'] for c in profile.get('chains', [])}
    kinematic, spawn, pivot, paths = [], {}, {}, {}
    for root, spec in sorted(((profile.get('colliders') or {}).get('chains') or {}).items()):
        if spec.get('kind') == 'flap':
            continue
        roots = spawn_roots(lib['behaviours'].get(spec.get('behaviour')), root, bones.get(root, []), parents)
        spawn[root] = roots
        if roots == [root]:
            continue
        kinematic += roots
        for t in spec.get('tails', []):
            b, seen = t['bone'], []
            while b is not None and b not in roots and b not in seen:
                seen.append(b)
                b = parents.get(b)
            if b in roots:
                pivot[t['bone']] = b
                paths[t['bone']] = [b] + seen[::-1]
    return {'kinematic': kinematic, 'spawn_roots': spawn, 'pivot': pivot, 'paths': paths}


def kinematic_from_build(build):
    """The attachment bones a built rig holds still: every chain the build manifest records as spawned from other
    bones than its root (dynamics_graph.write_manifest 'spawn_roots', read back from the rig). None when the manifest
    has no record of it (a rig built before it was recorded)."""
    spawn = (build or {}).get('spawn_roots')
    if not isinstance(spawn, dict):
        return None
    return sorted(b for root, roots in spawn.items() if roots != [root] for b in roots)


def load(override=None, path=PATH):
    with open(path) as f:
        lib = json.load(f)
    for name, spec in (override or {}).items():
        cur = lib['behaviours'].setdefault(name, {'native': {}})
        for key, value in spec.items():
            cur[key] = dict(cur.get(key) or {}, **value) if isinstance(value, dict) else value
    for name, spec in lib['behaviours'].items():
        _check(name, spec)
    bad = sorted(b for b in lib['assign'].values() if b not in lib['behaviours'])
    if bad:
        raise ValueError('assign names unknown behaviours: %s' % bad)
    if '*' not in lib['assign']:
        raise ValueError("the behaviour library needs a '*' assignment")
    return lib


# A hero's Chaos garments (its stock clothing assets): what the drive sets on every one through the clothing interactors
# (UChaosClothingInteractor / UChaosClothingSimulationInteractor), over each asset's own config (UHeroDynamicsTools.
# ClothConfigs reports it). The library's "garment", then the hero profile's secondary.garment, key by key; a key absent
# from both keeps the asset's own value.
GARMENT = {'iterations': int, 'max_iterations': int, 'damping': float, 'local_damping': float,
           # scales every painted max distance of the mesh cloth (SkeletalMeshComponent.SetClothMaxDistanceScale): below 1
           # the cloth stays closer to its skinned pose, so a leg that would push it past its tether is not fought
           'max_distance_scale': float,           # how much of the reference bone's linear and angular velocity the cloth inherits (SetVelocityScale); the
           # interactor sets both, with the fictitious angular scale, in one call
           'linear_velocity_scale': float, 'angular_velocity_scale': float, 'fictitious_angular_scale': float,
           # the cloth's material on the linear scale UChaosClothingInteractor::SetMaterialLinear takes: 1 is full
           # stiffness (what Aurora's dress authors), lower maps onto the config's 0..1 on a log scale (0.01 about 1/3)
           'edge_stiffness': float, 'bending_stiffness': float, 'area_stiffness': float,
           # the same material on the config's own 0..1 scale (UChaosClothingInteractor::SetMaterial, the same value at
           # both ends of any weight map; the config's BendingStiffnessWeighted is this scale): 1 is full, 0 none. The
           # linear keys above send (mapped, 1): with a painted map its High end stays at 1. Not both groups at once
           'stiffness_edge': float, 'stiffness_bending': float, 'stiffness_area': float,
           # the gravity scale (UChaosClothingInteractor::SetGravity, no override): with the point-based wind model no
           # mass enters a force, so this is the one setting that makes the cloth fall back faster (sqrt of it)
           'gravity_scale': float,
           # the collision friction (UChaosClothingInteractor::SetCollision, with the asset's own thickness, self
           # thickness and the continuous collision as set): a contact drags the cloth along the moving collider by up
           # to friction x the push each step (PerParticlePBDCCDCollisionConstraint.h:113-123)
           'friction': float,
           # the collision thickness (the same SetCollision call): how far the particles are held off a collider. The
           # render vertices are rebuilt from the few simulated particles (Grux_APEX: 150 drive 4140), so between
           # particles the surface can sag into a leg by more than the 1 cm authored
           'thickness': float,
           # the long-range attachment (SetLongRangeAttachment, the same value at both ends of the weight map; not the
           # deprecated ...Linear, which maps its stiffness through a log): how hard each particle is held within scale x
           # its rest distance from its kinematic anchor (1 / 1: a hard tether at the rest length). It acts only where
           # tethers were generated, from kinematic particles, and only on an asset that authors a nonzero tether
           # stiffness: the interactor's property set skips a property the config does not have (SafeSet), silently
           'tether_stiffness': float, 'tether_scale': float}
# the engine's own ranges (ChaosClothConfig.h ClampMin / ClampMax: FrictionCoefficient 0..10, TetherStiffness 0..1,
# TetherScale 0.01..10)
GARMENT_RANGE = {'friction': (0.0, 10.0), 'thickness': (0.0, 1000.0), 'tether_stiffness': (0.0, 1.0),
                 'tether_scale': (0.01, 10.0), 'stiffness_edge': (0.0, 1.0), 'stiffness_bending': (0.0, 1.0),
                 'stiffness_area': (0.0, 1.0), 'gravity_scale': (0.0, 10.0)}
# keys one interactor call sets together: one left out would take the engine's default, not the asset's
GARMENT_TOGETHER = (('damping', 'local_damping'),
                    ('linear_velocity_scale', 'angular_velocity_scale', 'fictitious_angular_scale'),
                    ('edge_stiffness', 'bending_stiffness', 'area_stiffness'),
                    ('stiffness_edge', 'stiffness_bending', 'stiffness_area'),
                    ('tether_stiffness', 'tether_scale'))
# groups that set the same thing two ways: never both
GARMENT_EXCLUSIVE = (('edge_stiffness', 'stiffness_edge'),)


def cloth_source(profile):
    """Whether the hero's cloth collision bodies (PA_MT_<hero>_ClothCollision) are added to its mesh cloth as a
    collision source: yes unless the profile's secondary.cloth_collision says "source": false (a counted override,
    with the measurement that removed it)."""
    return _cloth_flag(profile, 'source')


def cloth_ccd(profile):
    """Whether the hero's mesh cloth collides continuously (UChaosClothingInteractor::SetCollision bUseCCD): yes
    unless the profile's secondary.cloth_collision says "ccd": false. Continuous collision stops a fast limb crossing
    the cloth between steps (Aurora's dress at a run), but a particle that starts a step inside a collider is placed
    on the surface at its previous position carried with the collider (ImplicitObject.cpp FindClosestIntersectionImp:
    a start inside skips the march and returns the start pushed out), so a garment whose skinned pose lies inside a
    limb rides that limb."""
    return _cloth_flag(profile, 'ccd')


# secondary.cloth_collision: source and ccd bools, substeps a whole number >= 1 (the cloth solver's substeps per frame,
# dyn_contact.SUBSTEPS when absent) and assets {clothing asset name: bool} (cloth_own_bodies); any other key refused
CLOTH_COLLISION = ('source', 'ccd', 'substeps', 'assets')


def cloth_substeps(profile):
    """The cloth solver's substeps per frame for the hero (secondary.cloth_collision.substeps, else
    dyn_contact.SUBSTEPS)."""
    import dyn_contact
    got = _cloth_entry(profile).get('substeps', dyn_contact.SUBSTEPS)
    if isinstance(got, bool) or not isinstance(got, int) or got < 1:
        raise ValueError('secondary.cloth_collision.substeps must be a whole number >= 1, got %r' % (got,))
    return got


def _cloth_entry(profile):
    """secondary.cloth_collision, checked: an object of CLOTH_COLLISION keys. A typo ('ccdd') would otherwise leave
    the default on unnoticed, and `false` for the whole entry is no choice of any."""
    col = ((profile or {}).get('secondary') or {}).get('cloth_collision', {})
    if not isinstance(col, dict):
        raise ValueError('secondary.cloth_collision must be an object of %s, got %r' % (CLOTH_COLLISION, col))
    unknown = sorted(set(col) - set(CLOTH_COLLISION))
    if unknown:
        raise ValueError('secondary.cloth_collision has unknown keys %s (known: %s)' % (unknown, CLOTH_COLLISION))
    return col


def _cloth_flag(profile, key):
    """secondary.cloth_collision[key] (a bool), True when absent."""
    got = _cloth_entry(profile).get(key, True)
    if not isinstance(got, bool):
        raise ValueError('secondary.cloth_collision.%s must be true or false, got %r' % (key, got))
    return got


# --- which bodies a clothing asset collides through (UE 5.9 source) ---
# A collision source (USkeletalMeshComponent::AddClothCollisionSource) reaches the solver baked into component space:
# FClothCollisionSource::ExtractCollisions drops each body's bone (SkeletalMeshComponentPhysics.cpp 274-282), the
# collider builds each capsule's geometry from those component-space points with an identity base transform
# (ChaosClothingSimulationCollider.cpp 162-200) and re-adds it every frame (919-931), and the collision particle's
# transform is that base times component-to-solver (455-458). The per-substep interpolation between the last frame's and
# this frame's transforms (ChaosClothingSimulationSolver.cpp 253-286, legacy 339-357) therefore carries the component
# only: a limb's whole frame of motion lands in the geometry at the first substep. A clothing asset's own PhysicsAsset
# becomes bone-mapped colliders (ChaosClothingSimulation.cpp 395-402; the bodies in bone space with their mesh bone
# index, ChaosClothingSimulationCollider.cpp 594-600) whose transforms are bone x component-to-solver: they move with
# their bone across the substeps.
# The external source applies to every cloth of the component (one ExternalCollisionData per simulation, given to every
# cloth's collider, ChaosClothingSimulation.cpp 402; CopyClothCollisionSources, SkeletalMeshComponentPhysics.cpp
# 3286-3298), so it cannot be left out for some assets only.
OWN_PATHS = ('asset', 'source')    # a review's --cloth-collision: every asset through its own bodies, or the source
PROJECT_PREFIX = '/Game/MT/'       # only a project-owned mesh's clothing assets are edited (UHeroDynamicsTools)


def cloth_own_bodies(profile):
    """The clothing assets that collide through their own bone-mapped physics asset (the hero's cloth collision bodies
    set as the clothing asset's PhysicsAsset, UHeroDynamicsTools.SetClothingPhysicsAsset) instead of the collision
    source, sorted: secondary.cloth_collision.assets ({name: true|false}, none when absent). Applies to a
    project-owned mesh only (cloth_collision_plan). Refused with "source": false: the own bodies are the same bodies."""
    col = _cloth_entry(profile)
    got = col.get('assets')
    if got is None:
        return []
    if not isinstance(got, dict):
        raise ValueError('secondary.cloth_collision.assets must be {name: true|false}, got %r' % (got,))
    bad = sorted(str(k) for k, v in got.items() if not isinstance(v, bool) or not k or k == RIDE_ALL)
    if bad:
        raise ValueError('secondary.cloth_collision.assets: %s must be asset names set to true or false' % bad)
    own = sorted(k for k, v in got.items() if v)
    if own and col.get('source') is False:
        raise ValueError('secondary.cloth_collision: assets %s collide through the hero\'s cloth collision bodies, '
                         'which "source": false leaves out' % own)
    return own


def cloth_collision_plan(own, mesh_assets, mesh_path, source=True, override=None):
    """How a body's mesh cloth meets the hero's cloth collision bodies for one run: {'path', 'own', 'others',
    'add_source', 'project_owned', 'warning'}. own: cloth_own_bodies; mesh_assets: the mesh's clothing asset names;
    source: whether the bodies are wanted at all (False: an experiment without them, path 'off', no asset keeps them);
    override: a review's --cloth-collision, 'asset' (every asset of a project-owned mesh through its own bodies) or
    'source' (none). path 'asset': every asset through its own bodies, the source not added (no duplicate colliders);
    'source': the source alone, as before; 'mixed': some through their own bodies, all through the source (the source
    reaches every cloth of the component), with a warning; 'none': the mesh has no clothing asset. A mesh outside
    /Game/MT/ (a licensed one) always takes the source. An own asset the mesh lacks is refused."""
    if override is not None and override not in OWN_PATHS:
        raise ValueError('--cloth-collision is one of %s, got %r' % (OWN_PATHS, override))
    have = sorted(set(mesh_assets or ()))
    owned = str(mesh_path or '').startswith(PROJECT_PREFIX)
    if not source:
        mine = []
    elif not owned or override == 'source':
        mine = []
    elif override == 'asset':
        mine = list(have)
    else:
        lost = sorted(set(own or ()) - set(have))
        if lost:
            raise ValueError('cloth collision: %s has no clothing asset %s (it has %s)' % (mesh_path, lost, have))
        mine = sorted(set(own or ()))
    others = [a for a in have if a not in mine]
    if not have:
        path = 'none'
    elif not source:
        path = 'off'
    elif not mine:
        path = 'source'
    elif not others:
        path = 'asset'
    else:
        path = 'mixed'
    warning = None
    if path == 'mixed':
        warning = ('%s collide through their own bodies AND the collision source (it reaches every cloth of the '
                   'component: the same bodies twice, one copy following its bone between substeps, one landing at '
                   'the first); %s through the source only' % (', '.join(mine), ', '.join(others)))
    return {'path': path, 'own': mine, 'others': others, 'add_source': bool(source) and path in ('source', 'mixed'),
            'project_owned': owned, 'warning': warning}


def physics_asset_changes(plan, current, bodies, before=None):
    """{asset: physics asset path or None} to set on the mesh for the plan, given each asset's PhysicsAsset now
    (`current`, {name: path or None}): an own asset gets `bodies`; any other asset that has `bodies` now (a build left
    it there) goes back to what it had before that build (`before`, {name: path or None}; None when unknown). Assets
    already as wanted are left out. A change on a mesh that is not project-owned is refused (licensed assets stay as
    shipped)."""
    out = {}
    bodies = package_path(bodies)
    for name in sorted(current or {}):
        now = package_path(current[name])
        if name in plan['own']:
            want = bodies
        elif now == bodies:
            want = package_path((before or {}).get(name))
        else:
            want = now
        if want != now:
            out[name] = want
    if out and not plan['project_owned']:
        raise ValueError('cloth collision: the plan would change %s on a mesh that is not project-owned' % sorted(out))
    return out


def own_bodies_mismatch(plan, readback, bodies):
    """[difference] between a plan and a ClothCollisionBodies readback ({'assets': [{'name', 'physics_asset',
    'bodies', 'mapped_bodies', 'shapes', 'mapped_shapes'}]}): each own asset must use `bodies` with every body and
    every shape mapped to a bone of the mesh (an unmapped one stays fixed in component space); no other asset may use
    `bodies` (it would collide with them twice). Empty accepts."""
    got = {a['name']: a for a in (readback or {}).get('assets') or []}
    bodies = package_path(bodies)
    gaps = []
    for name in plan['own']:
        a = got.get(name)
        if a is None:
            gaps.append('%s: no readback' % name)
            continue
        if package_path(a.get('physics_asset')) != bodies:
            gaps.append('%s uses %r, not %s' % (name, package_path(a.get('physics_asset')), bodies))
        elif not a.get('bodies') or a.get('mapped_bodies') != a.get('bodies') \
                or not (a.get('shapes') or a.get('level_sets')) or a.get('mapped_shapes') != a.get('shapes'):
            gaps.append('%s: %s of %s bodies, %s of %s shapes mapped to its mesh\'s bones (unmapped %s)' % (
                name, a.get('mapped_bodies'), a.get('bodies'), a.get('mapped_shapes'), a.get('shapes'),
                a.get('unmapped')))
    for name in plan['others']:
        a = got.get(name) or {}
        if bodies and package_path(a.get('physics_asset')) == bodies:
            gaps.append('%s uses %s although it does not collide through its own bodies this run' % (name, bodies))
    return gaps


def package_path(path):
    """An asset's package path ('/Game/X/PA' for '/Game/X/PA.PA'), None for none or ''."""
    return str(path).split('.')[0] if path else None


def cloth_collision_lines(short, plan, readback=None, source_added=None):
    """CLOTH_COLLISION lines: the path one body's cloth takes to the collision bodies, whether the source was added
    (source_added: what the driver did; the plan's when None), each asset's own physics asset with its mapped bodies
    and shapes (a ClothCollisionBodies readback), and the mixed case's warning."""
    added = plan['add_source'] if source_added is None else source_added
    out = ['CLOTH_COLLISION %s: path %s, source %s, own bodies %s' % (
        short, plan['path'], 'added' if added else 'not added', ', '.join(plan['own']) or 'none')]
    for a in sorted((readback or {}).get('assets') or [], key=lambda x: x.get('name')):
        out.append('CLOTH_COLLISION %s %s: %s, %s/%s bodies and %s/%s shapes mapped%s' % (
            short, a.get('name'), a.get('physics_asset') or 'no physics asset', a.get('mapped_bodies'),
            a.get('bodies'), a.get('mapped_shapes'), a.get('shapes'),
            ' (own)' if a.get('name') in plan['own'] else ''))
    if plan.get('warning'):
        out.append('CLOTH_COLLISION %s WARNING mixed: %s' % (short, plan['warning']))
    return out


RIDE_ALL = '*'


def cloth_ride(profile, override=None):
    """The clothing assets whose animation targets ride the collision bodies' surface (UHeroDynamicsTools.
    SetClothSurfaceRide: held rows and the free band next to them kept out of a lifted limb beyond the overlap the art
    has at the reference pose), sorted; [RIDE_ALL] for every asset on the mesh; [] for none. From the profile's
    secondary.cloth_ride ({"assets": {name: bool}}, off for every asset when absent; {"assets": {"*": true}} alone is
    every asset of the mesh rendered, as --cloth-ride all: a hero whose review renders a duplicate with more clothing
    assets than its own mesh rides them all on either) unless `override` (a review's --cloth-ride: 'all', 'none' or
    comma-separated asset names) replaces it for one run."""
    if override is not None:
        text = str(override).strip()
        if text == 'all':
            return [RIDE_ALL]
        if text in ('none', ''):
            return []
        names = [n.strip() for n in text.split(',')]
        if any(not n or n == RIDE_ALL for n in names):
            raise ValueError("--cloth-ride takes 'all', 'none' or asset names separated by commas, got %r" % override)
        return sorted(set(names))
    ride = ((profile or {}).get('secondary') or {}).get('cloth_ride')
    if ride is None:
        return []
    if (not isinstance(ride, dict) or set(ride) - {'assets', 'why', 'held_limit', 'push_free'}
            or not isinstance(ride.get('assets'), dict)):
        raise ValueError('secondary.cloth_ride must be {"assets": {name: true|false}, "held_limit"?: {...}}, got %r'
                         % (ride,))
    if RIDE_ALL in ride['assets']:
        if ride['assets'] != {RIDE_ALL: True}:
            raise ValueError('secondary.cloth_ride.assets: "%s" (every asset) stands alone and is true, got %r'
                             % (RIDE_ALL, ride['assets']))
        return [RIDE_ALL]
    bad = sorted(k for k, v in ride['assets'].items() if not isinstance(v, bool) or not k)
    if bad:
        raise ValueError('secondary.cloth_ride.assets: %s must be asset names set to true or false' % bad)
    return sorted(k for k, v in ride['assets'].items() if v)


def ride_free(profile, override=None):
    """Whether the cloth ride pushes the free particles' targets too (UHeroDynamicsTools.SetClothSurfaceRideFree): True
    (the default, as the ride always did) or False (the held rows only: a free target stays on the skin). From the
    profile's secondary.cloth_ride.push_free unless `override` (a review's --ride-free: 'on' or 'off') replaces it for
    one run."""
    if override is not None:
        text = str(override).strip()
        if text not in ('on', 'off'):
            raise ValueError("--ride-free takes 'on' or 'off', got %r" % override)
        return text == 'on'
    ride = ((profile or {}).get('secondary') or {}).get('cloth_ride') or {}
    value = ride.get('push_free', True) if isinstance(ride, dict) else True
    if not isinstance(value, bool):
        raise ValueError('secondary.cloth_ride.push_free must be true or false, got %r' % (value,))
    return value


RIDE_LIMIT_KEYS = ('speed_cm_s', 'accel_cm_s2', 'floor_cm', 'anticipate')


def check_ride_limit(value, where):
    """A held-row limit {speed_cm_s > 0, accel_cm_s2 > 0, floor_cm >= 0, anticipate: bool}; ValueError otherwise."""
    if not isinstance(value, dict) or sorted(value) != sorted(RIDE_LIMIT_KEYS):
        raise ValueError('%s must be {%s}, got %r' % (where, ', '.join(RIDE_LIMIT_KEYS), value))
    if not isinstance(value['anticipate'], bool):
        raise ValueError('%s.anticipate must be true or false, got %r' % (where, value['anticipate']))
    for k, lo, strict in (('speed_cm_s', 0.0, True), ('accel_cm_s2', 0.0, True), ('floor_cm', 0.0, False)):
        v = value[k]
        if (isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
                or (v <= lo if strict else v < lo)):
            raise ValueError('%s.%s must be a finite number %s %s, got %r' % (where, k, '>' if strict else '>=', lo, v))
    return {k: (bool(value[k]) if k == 'anticipate' else float(value[k])) for k in RIDE_LIMIT_KEYS}


def ride_limit(profile, override=None):
    """The held-row limit of the cloth ride (UHeroDynamicsTools.SetClothSurfaceRideLimit: each held target's offset
    moves at a bounded speed and acceleration toward the ride's push, never more than floor_cm past its allowance), or
    None (off). From the profile's secondary.cloth_ride.held_limit unless `override` (a review's --ride-limit: its JSON,
    or 'none' to run without it) replaces it for one run."""
    if override is not None:
        text = str(override).strip()
        if text == 'none':
            return None
        try:
            value = json.loads(text)
        except ValueError:
            raise ValueError("--ride-limit takes 'none' or a JSON object, got %r" % override)
        return check_ride_limit(value, '--ride-limit')
    ride = ((profile or {}).get('secondary') or {}).get('cloth_ride') or {}
    if not isinstance(ride, dict) or ride.get('held_limit') is None:
        return None
    return check_ride_limit(ride['held_limit'], 'secondary.cloth_ride.held_limit')


def ride_targets(ride, assets):
    """The asset names a ride list reaches on a mesh whose clothing assets are `assets`; a named asset the mesh does
    not have is refused (a ride that reaches nothing must not be recorded as run)."""
    have = sorted(assets or ())
    if list(ride or ()) == [RIDE_ALL]:
        return have
    lost = sorted(set(ride or ()) - set(have))
    if lost:
        raise ValueError('cloth ride: the mesh has no clothing asset %s (it has %s)' % (lost, have))
    return sorted(ride or ())


def garment(profile=None, override=None, path=PATH):
    """The garment settings a hero's cloth runs with: {key: value} over GARMENT, plus 'tuned' (where they came from)."""
    with open(path) as f:
        lib = json.load(f).get('garment') or {}
    out = dict(lib, **((profile or {}).get('secondary', {}).get('garment') or {}))
    out.update(override or {})
    unknown = sorted(set(out) - set(GARMENT) - {'tuned'})
    if unknown:
        raise ValueError('garment has unknown keys %s (known: %s)' % (unknown, sorted(GARMENT)))
    for k, kind in GARMENT.items():
        if k in out and (isinstance(out[k], bool) or not isinstance(out[k], (int, float))
                         or not math.isfinite(out[k]) or out[k] < 0 or (kind is int and out[k] != int(out[k]))):
            raise ValueError('garment %s must be a finite non-negative %s, got %r' % (k, kind.__name__, out[k]))
        lo, hi = GARMENT_RANGE.get(k, (None, None))
        if k in out and ((lo is not None and out[k] < lo) or (hi is not None and out[k] > hi)):
            # refused, never clamped: the engine would clamp it silently and the record would say the asked value
            raise ValueError('garment %s = %r is outside the engine\'s range [%s, %s]' % (k, out[k], lo, hi))
    for group in GARMENT_TOGETHER:
        if 0 < sum(k in out for k in group) < len(group):
            raise ValueError('garment %s are set together, got %s' % (', '.join(group), sorted(out)))
    for a, b in GARMENT_EXCLUSIVE:
        if a in out and b in out:
            raise ValueError('garment %s and %s set the same material two ways: give one group' % (a, b))
    return out


def belt_flare(profile):
    """The belt's flare a drive sets on the hero's component (secondary.belt_flare, cloth_belt.py --plan --apply):
    {'set', 'match_cm', 'positions', 'offsets', 'angles'}, or None without one. Checked: as many offsets as positions,
    each three numbers, so a hand edit that breaks it fails here and not in the editor."""
    got = ((profile or {}).get('secondary') or {}).get('belt_flare')
    if not got:
        return None
    pos, off = got.get('positions') or [], got.get('offsets') or []
    if len(pos) != len(off) or not pos or any(len(p) != 3 for p in pos + off) or \
            any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) for p in pos + off
                for x in p):
        raise ValueError('secondary.belt_flare needs as many offsets as positions, each three finite numbers')
    return {'set': int(got.get('set', 0x4D54)), 'match_cm': float(got.get('match_cm', 0.01)), 'positions': pos,
            'offsets': off, 'angles': dict(got.get('angles') or {})}


def applied_cloth(report, g, ccd, substeps, source):
    """What the drive actually sent to a mesh cloth, for the record: SetClothCollision's per-asset report (`report`,
    {asset: {'thickness', 'friction', 'self_thickness', 'ccd', ...}}, read from the asset BEFORE the garment) with
    every value the garment `g` then set on top, each asset's 'set_by' naming which keys came from the garment, plus
    the garment itself, the CCD and substeps asked for and the collision source. The values are what was sent; the
    running solver offers no readback (UHeroDynamicsTools.ClothRuntimeState)."""
    per = {'friction': 'friction', 'thickness': 'thickness', 'tether_stiffness': 'tether_stiffness',
           'tether_scale': 'tether_scale'}
    assets = {}
    for name, a in sorted((report or {}).items()):
        row = dict(a, asset_friction=a.get('friction'))
        row['set_by'] = {'ccd': 'drive'}
        row['ccd'] = bool(ccd)
        for k, field in per.items():
            if k in g:
                row[field] = g[k]
                row['set_by'][field] = 'garment'
        assets[name] = row
    return {'source': source, 'ccd': bool(ccd), 'substeps': substeps,
            'garment': {k: v for k, v in g.items() if k != 'tuned'}, 'assets': assets}


def resolve(part, lib, chosen=None):
    """A part's behaviour: the profile's pick for its id (`chosen`, secondary.behaviours), else the most specific
    'assign' key: '<preset>.<kind>', '<preset>', '*'."""
    pick = (chosen or {}).get(part.get('id'))
    if pick:
        if pick not in lib['behaviours']:
            raise ValueError('profile picks unknown behaviour %s for %s' % (pick, part.get('id')))
        return pick
    for key in ('%s.%s' % (part.get('preset'), part.get('kind', 'chain')), str(part.get('preset')), '*'):
        if key in lib['assign']:
            return lib['assign'][key]
