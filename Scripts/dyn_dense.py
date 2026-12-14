"""Dense helper chains: a limb must not pass between two particles of a chain.

The solver collides particles with capsules, never the links between them (RigParticleSimulation.cpp
SolveColliderContacts): a capsule of radius R slips between two particles of radius r without touching either when
they are more than 2(R + r) apart, and the bone drawn between them cuts through it (seen as hair strands through the
forearm). A chain whose links are longer than that against a limb it collides with is simulated on a helper chain of
Nulls instead of its bones:

  joints   one Null on each of the chain's joints (its bones, then its tail), parented in a line under the chain's
           root bone; the root joint has no particle parent, so it is kinematic, as the root bone's particle was;
  probes   n - 1 Nulls evenly along each link of n, children of the link's first joint (the joint's only particle
           child stays the next joint, so the line of joints is today's chain);
  cones    each probe held on the line of its link (Spawn Dynamics Cone Limit, Angle 0), so a probe pushed out of a
           limb carries its link with it.

A joint sits at the same chain position (depth / (depth + longest path down to a leaf),
RigDynamicsExecutionHelpers.cpp:92-119) as the bone it replaces, so it gets the same behaviour curve values. A probe
is a leaf, which the engine reads at the tip of every curve, so the rig sets its curve-driven properties itself, at its
link's end joint (probe_properties). Probes are lighter (PROBE_MASS) and collide with the limbs and hands only
(probe_bones): the animation lays the chain inside the head and torso, where a probe would only push the link away from
the pose.

The rig (dynamics_rig) sets every helper to the animated pose before the step, saves the joint helpers right after it,
and turns each bone to the saved next joint (aim_chain). Pure: unit-tested in Scripts/test_dyn_dense.py.

A chain whose profile entry carries the mesh's link radii (colliders.chains.<root>.link_radius_cm, collider_autofit)
runs on a solver of its own (SOLVER_COMPONENT, SOLVER_SETTINGS), so the passes it needs leave every other part as it
was. There its probes take their link's mesh radius against the limbs, and every particle's angle-limit strength is
converted to the solver's iterations (limit_strength_hz). A chain without them is built as before, on the main solver.

Neighbouring dense chains (their link volumes touch in the reference pose) are kept from passing through each other by
contact, and drawn back to the animated arrangement by weak springs (neighbour_links; profile colliders.chain_links):
  contact  small contact helpers along every link of both chains (Nulls like probes, held on their link by a cone,
           no collider contact), each made to collide with every contact helper of the other chain (Enable Dynamics
           Collision With Particle). Particle contact only pushes apart, never pulls (RigParticleSimulation.cpp
           SolveParticleToParticleContact 921-950), so the strands move independently until they meet;
  springs  one soft distance constraint (Spawn Dynamics Constraint, Soft) per joint pair whose volumes touch, so weak
           that they only pull a pair contact has pushed apart back to the animation's spacing.
"""
import itertools
import math
import re

import collider_autofit as _af

MAX_LINKS = 4          # the most links a segment is cut into; the measured chains need 3 at most
# Probe mass, the joints keep 1. Swept offline on the Charleston and walk takes (research/dense-hair-chain.md):
# 0.25 kept every segment's mean swing within 7 percent of the chain without probes, 0.5 within 11.
PROBE_MASS = 0.25
CONE_STRENGTH_HZ = 600.0   # far above any behaviour's spring: the link stays straight
CONE_DAMPING_RATIO = 1.0
MODIFIERS = ('twist', 'flutter', 'confine', 'rigid_hub')   # behaviours that rely on particles on the bones
SEP = _SEP = '_MTd'
_NAME = re.compile(r'^(.+)%s(?:j\d+|p\d+_\d+|c\d+_\d+)$' % _SEP)
# What a built rig records per dense chain (dynamics_rig.report, read off the asset): counts, and its solver
RECORD_KEYS = ('helpers', 'probes', 'probe_setters', 'joint_setters', 'cones', 'saved', 'aims', 'contact_helpers',
               'contact_setters')

# The dense chains' own solver. On the main solver (round 23) the passes the helper chains need (16) ran for every part
# of the body, and the angle limit, solved once a step before the contact passes (RigParticleSimulation.cpp
# UpdateDynamicsStep: targets in the NumIterations loop 1132-1156, contacts in the NumConstraintSubIterations loop
# inside it 1158-1243), could not hold a strand the contacts dragged along a forearm: it folded 103 deg in one joint
# (research/dense-hair-chain.md, 'Round 23 on screen'). Four outer iterations of four passes put the limit in the
# loop with the contacts at the same sixteen contact passes (offline model, Charleston, probes of 10 cm, share of the
# hair mesh under the sleeve: 1 x 16 0.32 percent with folds of 99-135 deg; 16 x 1 and 4 x 4 0.20, no fold past 60;
# 2 x 8 0.21). The other solver settings are the main solver's (dynamics_rig.SOLVER_SETTINGS).
SOLVER_COMPONENT = 'MT_DenseSolver'
SOLVER_SETTINGS = {'Settings.NumIterations': 4, 'Settings.NumConstraintSubIterations': 4}
COLLIDER_SUFFIX = '_Dn'    # a component name is unique per element: the dense solver's copy of a collider is renamed


# Soft links between neighbouring dense chains (research/dense-hair-chain.md, 'Round 25'). The engine's soft distance
# constraint is XPBD with a lambda carried over every pass of a step (RigParticleSimulation.cpp SolveSoftDistanceConstraint
# 396-444, reset each step 1089-1092, solved first in each pass 1161-1173); in acceleration mode its compliance is
# (w_a + w_b) / W^2 (RigParticleSimulation.h:552-558), so Strength is a mass-free frequency of the pair's separation. Its
# target is the particles' animated distance times LengthMultiplier plus ExtraLength (h:545), refreshed every update
# (RigDynamicsSolver.cpp:715-727), so LINK_LENGTH keeps the animated arrangement. Both particles must be on the solver the
# constraint is added to: the keys are looked up among its own particles, and a pair that misses is skipped without a
# word (RigDynamicsSolver.cpp:61-71, 486-492). Hence links join dense chains only, all on SOLVER_COMPONENT.
# The engine has no one-sided or slack spring: Hard and Soft are the only types (RigParticleSimulation.h:35-42), and
# both pull toward the target distance from either side (SolveHardDistanceConstraint cpp:347-393,
# SolveSoftDistanceConstraint 396-444); LengthMultiplier and ExtraLength only move the target. A spring strong enough
# to stop the strands crossing therefore also ties them together everywhere else.
# Values chosen by independence, not only by crossings (research/dense-hair-chain.md, 'Round 26'). The offline model
# of the dense solver with both strands (1.5 s pre-roll, as the review renders) reproduces all three Charleston renders:
# tip velocity correlation 0.57 / 0.82 / 0.80 against the renders' 0.59 / 0.82 / 0.80 (no links / 9 links / 14 links
# at 3 Hz), tip separation spread 13.6 / 3.9 / 3.3 cm against 12.9 / 4.2 / 3.3, strand2 start offset 1.8 / 5.1 / 6.3
# against 1.8 / 5.1 / 6.2. The 14 springs at 3 Hz took the swap frames from 28 to 4 but raised the correlation to 0.80
# and cut the spread to a quarter: the strands moved as one piece. Every spring-only setting that stops the crossing
# does the same (lower strength or fewer springs keep the strands apart only as far as they tie them). Contact stops
# them crossing without tying them: with these springs the correlation is 0.63 (0.57 free), the spread 12.5 cm (13.6
# free), strand2's start offset 2.0 cm (1.8 free), no frame with the centre lines within 3 cm (17 free), 15 swap frames
# (28 free; the strands now pass round each other). Contact alone leaves a strand trapped on the far side of the other
# for the last 15 frames (tip spacing 28-47 cm against 7-17 free) and bends strand1 to 103 deg: the springs, at
# 0.6 Hz, are only there to draw it back. Neighbours (0.45-0.75 Hz, damping ratio 1-2, contact radius 3-4 cm, spacing 5-9 cm, helper mass 0.15-0.35)
# all keep 0 such frames and a correlation of 0.60-0.64.
# The 0.6 Hz render read too loose (the hair fanned out into separate clumps), so the springs went stronger, with
# contact, on the Charleston (model re-run on the w26 bake; the 0.6 Hz row reads 0.59 / 11.5 cm against the render's
# 0.59 / 12.5). Per setting (Hz / damping ratio): correlation, tip separation spread, through frames, swap frames,
# strand2 start offset, strand2 bend, tip spacing over the last 15 frames, mean clump spacing over the lower half:
#   0.6/1.5  0.59  11.5 cm  0 thru  19 swap  2.0 cm  57 deg  14-41 cm  30 cm   (the render that read too loose)
#   0.8/1.5  0.60  10.4     0       18        2.3     58     14-42      29
#   1.0/1.5  0.61   9.4     0       18        2.5     61     13-41      28
#   1.2/1.5  0.63   8.5     0       17        2.8     63     12-41      26
#   1.0/1.0  0.66  10.0     0       21        2.6     51     13-43      28   (edge of the target on both counts)
#   1.2/1.0  0.65   8.9     0       20        2.9     50     13-44      27
#   1.3/1.5  0.64   8.2     0       16        2.9     71     10-41      26
#   1.4/1.0  0.67   7.4     0       14        3.2     48     12-38      25   <- chosen
#   1.4/1.5  0.70   6.8     0       12        3.1     48      6-25      24   (trapped less, but 3.7 cm closest centre lines)
#   1.5/1.5  0.71   6.6     1       10        3.2     47      6-25      24   (a frame within 3 cm: out)
#   2.0/1.5  0.76   5.3     1        6        4.0     51      5-20      22
#   3.0/1.0, no contact (the render that was too stiff)  0.78  3.5 cm  2 thru  6 swap  5.7 cm  48 deg  19-25 cm  21 cm
# The step from 0.6 Hz is a clear move toward the stiff look (a third to a half of the distance in correlation and
# spread, 5 of 9 cm of clump spacing), no frame has its centre lines within 3 cm (closest 5.5 cm), the last-15-frame
# tip spacing is no wider than at 0.6 Hz, and the spread stays 7.4 cm (the stiff look is 3.5). Damping ratio 1.0 against
# 1.5 at 1.4 Hz gives 0.67 / 7.4 cm against 0.70 / 6.8 and the closest centre lines 5.5 cm against 3.7.
LINK_STRENGTH_HZ = 1.4
LINK_DAMPING_RATIO = 1.0
# Contact helpers: radius against the other chain's helpers (the engine's one Radius per particle, cpp:926, which is
# why they are particles of their own: a probe's radius is its link's mesh radius against the limbs), one per
# CONTACT_SPACING_CM of link at most, so two helpers of one chain never leave a gap the other chain's line can slip
# through without coming within 2 radii of a helper
CONTACT_RADIUS_CM = 3.5
CONTACT_SPACING_CM = 2.0 * CONTACT_RADIUS_CM
CONTACT_NODE = 'DnTouch_'      # an Enable Dynamics Collision With Particle node: DnTouch_<helper>__<other helper>
CONTACT_SETTER = 'DnCProp'     # a contact helper's property setter: DnCProp<property>_<helper>
LINK_GAP_CM = 0.0          # neighbours: link volumes (centre line + link radius) within this of each other, reference pose
LINK_COMPONENT = 'MT_DenseLink'
LINK_TYPE = 'Soft'         # ERigParticleSimulationConstraintType (RigParticleSimulation.h:35-42)
# The pins every link is authored with besides its keys, strength and damping ratio: no extra damping, a mass-free
# frequency, the animated distance as its length
LINK_FIXED = {'ExtraDamping': 0.0, 'bAccelerationMode': True, 'LengthMultiplier': 1.0, 'ExtraLength': 0.0}


def _closest(p, q):
    """Closest distance between the segments p = (p0, p1) and q = (q0, q1)."""
    d1 = [b - a for a, b in zip(*p)]
    d2 = [b - a for a, b in zip(*q)]
    r = [a - b for a, b in zip(p[0], q[0])]
    dot = lambda u, v: sum(x * y for x, y in zip(u, v))  # noqa: E731
    a, e, f, c, b = dot(d1, d1), dot(d2, d2), dot(d2, r), dot(d1, r), dot(d1, d2)
    clamp = lambda x: min(1.0, max(0.0, x))  # noqa: E731
    if a < 1e-12 and e < 1e-12:
        s = t = 0.0
    elif a < 1e-12:
        s, t = 0.0, clamp(f / e)
    elif e < 1e-12:
        s, t = clamp(-c / a), 0.0
    else:
        den = a * e - b * b
        s = clamp((b * f - c * e) / den) if den > 1e-12 else 0.0
        t = (b * s + f) / e
        if t < 0.0:
            s, t = clamp(-c / a), 0.0
        elif t > 1.0:
            s, t = clamp((b - c) / a), 1.0
    return math.dist([x + y * s for x, y in zip(p[0], d1)], [x + y * t for x, y in zip(q[0], d2)])


def link_clearance(points_a, radii_a, points_b, radii_b, segs_a=None, segs_b=None):
    """How far apart two chains' link volumes are (cm, negative when they overlap): the least over their segments
    (segs_a x segs_b, default all) of the centre lines' distance less both link radii. points: joints (bones, then the
    tail's end); radii: per segment, segment i running from joint i to joint i + 1."""
    segs_a = range(len(radii_a)) if segs_a is None else segs_a
    segs_b = range(len(radii_b)) if segs_b is None else segs_b
    return min(_closest((points_a[i], points_a[i + 1]), (points_b[j], points_b[j + 1])) - radii_a[i] - radii_b[j]
               for i in segs_a for j in segs_b)


def joint_segments(j, n):
    """The segments meeting at joint j of a chain of n segments: the one ending there and the one starting there."""
    return [s for s in (j - 1, j) if 0 <= s < n]


def link_pairs(points_a, radii_a, points_b, radii_b, gap_cm=LINK_GAP_CM):
    """[[joint of a, joint of b]] the rule links: every pair of simulated joints (1..), one of each chain, whose own
    volumes touch. A joint's volume is the link volumes of the segments meeting at it (joint_segments); a pair is linked
    when its two volumes lie within gap_cm of each other in the reference pose (link_clearance). So two chains that
    touch only near their roots are linked only there, never tip to tip across open space, and two that lie against
    each other all along are braced every way they touch: each joint to the other chain's joints beside it, above and
    below, so the pair cannot turn about itself without stretching or crushing some link (research/dense-hair-chain.md,
    'Round 25, second pass': rungs and one diagonal per quad left 23 of the Charleston's frames with the strands swapped
    on the arm motion it now has). Joint 0, the root, is kinematic: a link to it would only pull the other chain's
    joint, so the roots are left out."""
    na, nb = len(radii_a), len(radii_b)
    return [[ja, jb] for ja in range(1, na + 1) for jb in range(1, nb + 1)
            if link_clearance(points_a, radii_a, points_b, radii_b, joint_segments(ja, na), joint_segments(jb, nb))
            <= gap_cm]


def contact_counts(points, spacing_cm=CONTACT_SPACING_CM):
    """Contact helpers per segment of a chain (points: its joints, bones then the tail's end): one per spacing_cm of
    the segment's length, at least one."""
    return [max(1, int(math.ceil(math.dist(a, b) / spacing_cm - 1e-9))) for a, b in zip(points, points[1:])]


def neighbour_links(chains, points, strength_hz=LINK_STRENGTH_HZ, damping_ratio=LINK_DAMPING_RATIO,
                    gap_cm=LINK_GAP_CM, contact_radius_cm=CONTACT_RADIUS_CM):
    """The profile's colliders.chain_links: [{'chains': [a, b], 'pairs': [[joint of a, joint of b]], 'strength_hz',
    'damping_ratio', 'clearance_cm' (the chains' closest approach, for information), 'contact': {'radius_cm', 'helpers':
    {root: contact helpers per segment (contact_counts at twice the radius)}}}] for every two dense chains (mesh link
    radii, so both on SOLVER_COMPONENT) with at least one joint pair link_pairs keeps. chains: the profile's
    colliders.chains; points: {root: reference positions of its joints, bones then the tail's end}. [] when no two
    dense chains touch."""
    dense = sorted(r for r, s in (chains or {}).items()
                   if s.get('kind') != 'flap' and s.get('link_radius_cm') and r in points
                   and len(points[r]) == len(s['link_radius_cm']) + 1)
    out = []
    for a, b in itertools.combinations(dense, 2):
        ra, rb = chains[a]['link_radius_cm'], chains[b]['link_radius_cm']
        pairs = link_pairs(points[a], ra, points[b], rb, gap_cm)
        if pairs:
            space = 2.0 * contact_radius_cm
            out.append({'chains': [a, b], 'pairs': pairs, 'strength_hz': strength_hz, 'damping_ratio': damping_ratio,
                        'clearance_cm': round(link_clearance(points[a], ra, points[b], rb), 2),
                        'contact': {'radius_cm': contact_radius_cm,
                                    'helpers': {r: contact_counts(points[r], space) for r in (a, b)}}})
    return out


def contact_name(root, j, k):
    """Contact helper k (1..n) on segment j of a chain."""
    return '%s%sc%d_%d' % (root, _SEP, j, k)


def contact_share(k, n):
    """Where contact helper k of n sits along its segment: the middle of its n-th of it, so the helpers of two
    segments meeting at a joint are as far apart as two on one segment."""
    return (k - 0.5) / float(n)


def contact_plan(colliders, root):
    """The contact helpers per segment the profile gives chain `root` (colliders.chain_links contact), None when it
    has none. A chain in several entries must be given the same helpers in each (they are one set of Nulls)."""
    got = None
    for entry in (colliders or {}).get('chain_links') or []:
        helpers = (entry.get('contact') or {}).get('helpers') or {}
        if root in helpers:
            if got is not None and list(helpers[root]) != got:
                raise ValueError('chain_links give %s contact helpers %s and %s' % (root, got, helpers[root]))
            got = list(helpers[root])
    return got


def contact_helpers(root, counts):
    """The contact helper Nulls of a chain, segment by segment."""
    return [contact_name(root, j, k) for j, n in enumerate(counts or []) for k in range(1, n + 1)]


def contact_pins(particle, other, component=None):
    """[(pin, text)] the rig sets on one Enable Dynamics Collision With Particle node: contact helper `particle`
    collides with `other`."""
    component = component or PARTICLE_COMPONENT
    pins = []
    for pin, elem in (('DynamicsParticleComponentKey', particle), ('OtherDynamicsParticleComponentKey', other)):
        pins += [(pin + '.ElementKey.Type', 'Null'), (pin + '.ElementKey.Name', elem), (pin + '.Name', component)]
    return pins


def contact_node(particle, other):
    return '%s%s__%s' % (CONTACT_NODE, particle, other)


def expected_contacts(colliders):
    """Every contact pair the profile asks for: sorted [{'particle', 'other'}], each contact helper of the first chain
    of an entry with every contact helper of the second, once (the solver keeps each pair once either way round,
    RigDynamicsSolver.cpp:427-443)."""
    out = []
    for entry in (colliders or {}).get('chain_links') or []:
        c = entry.get('contact')
        if not c:
            continue
        a, b = entry['chains']
        out += [{'particle': ha, 'other': hb} for ha in contact_helpers(a, c['helpers'][a])
                for hb in contact_helpers(b, c['helpers'][b])]
    return sorted(out, key=lambda x: (x['particle'], x['other']))


def expected_contact_props(colliders):
    """{contact helper: {'Radius', 'CollideWithColliders'}} the profile asks for: its contact radius, and no collider
    contact (the probes keep the strand off the limbs; a helper against them would only push the link away)."""
    out = {}
    for entry in (colliders or {}).get('chain_links') or []:
        c = entry.get('contact')
        for root in entry['chains'] if c else []:
            for h in contact_helpers(root, c['helpers'][root]):
                out[h] = {'Radius': float(c['radius_cm']), 'CollideWithColliders': False}
    return out


def link_name(a, ja, b, jb):
    """The graph node of the soft link between joint ja of chain a and joint jb of chain b."""
    return 'DnLink_%s__%s' % (joint_name(a, ja), joint_name(b, jb))


PARTICLE_COMPONENT = 'DynamicsParticle'   # FRigDynamicsParticleComponent::GetDefaultName (dynamics_rig's)


def key_text(element, component=PARTICLE_COMPONENT):
    """A particle component key on a Null as the graph prints it (the whole key pin's default value)."""
    return '(ElementKey=(Type=Null,Name="%s"),Name="%s")' % (element, component)


def link_pins(a, ja, b, jb, strength_hz, damping_ratio, component=PARTICLE_COMPONENT):
    """[(pin, text)] the rig sets on the Spawn Dynamics Constraint node of one link (besides its solver key, linked
    from the dense solver's spawn): owned by the parent joint helper, under a component name of its own (a joint may
    own several links, and a repeated name is uniquified, RigDynamicsConstraintExecution.h:37-39), joint ja of a to
    joint jb of b, soft, and LINK_FIXED."""
    pa, pb = joint_name(a, ja), joint_name(b, jb)
    pins = [('Owner.Type', 'Null'), ('Owner.Name', pa), ('ConstraintComponentName', '%s_%s' % (LINK_COMPONENT, pb))]
    for pin, elem in (('ParentComponentKey', pa), ('ChildComponentKey', pb)):
        pins += [(pin + '.ElementKey.Type', 'Null'), (pin + '.ElementKey.Name', elem), (pin + '.Name', component)]
    pins.append(('ConstraintType', LINK_TYPE))
    for pin, v in [('Strength', strength_hz), ('DampingRatio', damping_ratio)] + list(LINK_FIXED.items()):
        pins.append((pin, ('True' if v else 'False') if isinstance(v, bool) else repr(float(v))))
    return pins


# The dense solver's spawn node (dynamics_rig.DENSE_SPAWN): every link's solver key is linked from its key output
SPAWN_NODE = 'SpawnDense'
LINK_SOLVER_KEY = SPAWN_NODE + '.DynamicsSolverComponentKey'
EVENT_STRUCT = 'RigUnit_PrepareForExecution'      # the Construction event: the only one the node runs in (cpp:48-52)


def exec_upstream(node, pairs):
    """The nodes that run before `node` on its exec chain, nearest first: follow the one link into each node's
    ExecutePin back until a node has none (the event) or several. pairs: the graph's links, (source pin path,
    target pin path)."""
    out, cur = [], node
    while True:
        srcs = [s for s, d in pairs if d == cur + '.ExecutePin']
        if len(srcs) != 1:
            return out
        cur = srcs[0].split('.')[0]
        if cur in out or cur == node:
            return out
        out.append(cur)


def link_record(node, text, component=PARTICLE_COMPONENT, graph=None):
    """One soft link as built, in expected_links' form, from text(pin) -> the node's pin default value (None when the
    pin is missing). A key reads as its joint helper's name only when it is that Null's particle component; otherwise
    its raw text is kept, so a wrong key cannot read as right.
    graph (the build's report has it; author()'s read-back has not): {'pairs': [(source pin, target pin)], 'structs':
    {node: struct path}, 'spawned': {chain spawner node: [chain roots]}, 'nulls': names of the hierarchy's Nulls}. With
    it the record also says whether the engine will register the link at all: AddComponent must return a valid key on
    a real owner, and only then is the key added to the solver its solver key resolves to, in Construction only
    (RigDynamicsConstraintExecution.cpp:48-52, 58-79). 'after': the nodes that run before it on its exec chain;
    'construction': that chain starts at the Construction event; 'spawned_before': the chain roots spawned on it before
    the link; 'solver_key': the pins linked into its solver key; 'driven': any other of its pins a link drives, which
    would override what is recorded here; 'owner_present': its owner is a Null in the hierarchy."""
    def key(pin):
        t = text(pin) or ''
        m = re.match(r'^\(ElementKey=\(Type=Null,Name="([^"]+)"\),Name="%s"\)$' % re.escape(component), t)
        return m.group(1) if m else t

    def num(pin):
        t = text(pin)
        try:
            return float(t) if t not in (None, '') else None
        except ValueError:
            return t
    rec = {'node': node, 'parent': key('ParentComponentKey'), 'child': key('ChildComponentKey'),
           'type': (text('ConstraintType') or '').split('::')[-1], 'strength_hz': num('Strength'),
           'damping_ratio': num('DampingRatio'), 'ExtraDamping': num('ExtraDamping'),
           'bAccelerationMode': (text('bAccelerationMode') or '').lower() == 'true',
           'LengthMultiplier': num('LengthMultiplier'), 'ExtraLength': num('ExtraLength'),
           'owner_type': (text('Owner.Type') or '').split('::')[-1], 'owner_name': text('Owner.Name'),
           'component': text('ConstraintComponentName')}
    if graph is not None:
        pairs = graph.get('pairs') or []
        after = exec_upstream(node, pairs)
        rec.update({
            'after': after,
            'construction': bool(after) and (graph.get('structs') or {}).get(after[-1], '').endswith(EVENT_STRUCT),
            'spawned_before': sorted({r for n in after for r in (graph.get('spawned') or {}).get(n, [])}),
            'solver_key': sorted(s for s, d in pairs if d == node + '.DynamicsSolverComponentKey'),
            'driven': sorted(d for s, d in pairs if d.split('.')[0] == node
                             and d not in (node + '.ExecutePin', node + '.DynamicsSolverComponentKey')),
            'owner_present': rec['owner_name'] in set(graph.get('nulls') or [])})
    return rec


def expected_links(colliders):
    """Every soft link the profile asks for, as the build records it (dynamics_rig.report, the dense solver's
    'links'): sorted [{'parent', 'child' (joint helper Nulls), 'type', 'strength_hz', 'damping_ratio', LINK_FIXED,
    'owner_type', 'owner_name' (the parent helper owns it), 'component' (its own name on that owner)}]."""
    out = []
    for entry in (colliders or {}).get('chain_links') or []:
        a, b = entry['chains']
        for ja, jb in entry['pairs']:
            pa, pb = joint_name(a, ja), joint_name(b, jb)
            out.append(dict({'parent': pa, 'child': pb, 'type': LINK_TYPE,
                             'strength_hz': float(entry['strength_hz']), 'damping_ratio': float(entry['damping_ratio']),
                             'owner_type': 'Null', 'owner_name': pa, 'component': '%s_%s' % (LINK_COMPONENT, pb)},
                            **LINK_FIXED))
    return sorted(out, key=lambda l: (l['parent'], l['child']))


def _pair(l):
    """A link's physical pair: its two particles, either way round (the engine applies a reversed duplicate too)."""
    return tuple(sorted((str(l.get('parent')), str(l.get('child')))))


def _same(g, v):
    if isinstance(v, float) and isinstance(g, (int, float)) and not isinstance(g, bool):
        return abs(float(g) - v) < 1e-3
    return g == v


def _graph_problems(g):
    """Why a recorded link (link_record with graph) would not be registered as recorded, as strings."""
    out = []
    if not g.get('construction'):
        out.append('not on the Construction exec chain (runs after %s)' % (g.get('after'),))
    if SPAWN_NODE not in (g.get('after') or []):
        out.append('runs before the dense solver is spawned (%s not before it)' % SPAWN_NODE)
    missing = sorted({chain_of(str(g.get('parent'))) or g.get('parent'), chain_of(str(g.get('child'))) or g.get('child')}
                     - set(g.get('spawned_before') or []))
    if missing:
        out.append('runs before the chains %s are spawned' % missing)
    if g.get('solver_key') != [LINK_SOLVER_KEY]:
        out.append('solver key from %s, not %s' % (g.get('solver_key'), LINK_SOLVER_KEY))
    if g.get('driven'):
        out.append('pins driven by links: %s' % g['driven'])
    if not g.get('owner_present'):
        out.append('owner %s is not a Null in the hierarchy (no component, nothing registered)' % g.get('owner_name'))
    return out


def link_problems(built, expected, graph=True):
    """Why the recorded links (built) are not the profile's (expected, expected_links), as strings: one per link the
    profile asks for and the build lacks, per link built and not asked for, per physical pair built more than once
    (either way round: the engine applies every copy), and per copy set otherwise than asked, each copy compared.
    graph: also require what the engine needs to register each link (_graph_problems; the report's record has it,
    author()'s pin read-back has not)."""
    want, got = {}, {}
    for l in expected or []:
        want.setdefault(_pair(l), []).append(l)
    for l in built or []:
        got.setdefault(_pair(l), []).append(l)
    def name(k):   # as the profile (else the build) has it, parent -> child
        first = (want.get(k) or got[k])[0]
        return '%s -> %s' % (first.get('parent'), first.get('child'))
    out = ['soft link %s: the profile asks for it %d times' % (name(k), len(v)) for k, v in sorted(want.items())
           if len(v) > 1]
    out += ['soft link %s: the profile asks for it, the build has none' % name(k) for k in sorted(set(want) - set(got))]
    out += ['soft link %s: built %d times, but the profile has no such link' % (name(k), len(got[k]))
            for k in sorted(set(got) - set(want))]
    for k in sorted(set(got) & set(want)):
        w = want[k][0]
        if len(got[k]) > 1:
            out.append('soft link %s: built %d times (%s); the engine applies every copy'
                       % (name(k), len(got[k]), ', '.join(str(g.get('node')) for g in got[k])))
        for g in got[k]:
            bad = sorted(f for f, v in w.items() if not _same(g.get(f), v))
            why = ['%s %s, not %s' % (f, g.get(f), w[f]) for f in bad] + (_graph_problems(g) if graph else [])
            if why:
                out.append('soft link %s (%s): %s' % (name(k), g.get('node'), '; '.join(why)))
    return out


def contact_record(node, text, component=PARTICLE_COMPONENT, graph=None):
    """One contact pair as built ({'node', 'particle', 'other'}, expected_contacts' form) from text(pin) -> the node's
    pin default value; a key reads as its helper's name only when it is that Null's particle component. graph (as for
    link_record): also 'after', 'construction', 'spawned_before', 'driven' and 'present' (both helpers are Nulls in
    the hierarchy). The node only runs in Construction and only on a particle already spawned
    (RigDynamicsParticleExecution.cpp:174-195); the solver resolves the pair among its own particles when it
    instantiates them, and drops one it cannot find without a word (RigDynamicsSolver.cpp:427-443)."""
    def key(pin):
        t = text(pin) or ''
        m = re.match(r'^\(ElementKey=\(Type=Null,Name="([^"]+)"\),Name="%s"\)$' % re.escape(component), t)
        return m.group(1) if m else t
    rec = {'node': node, 'particle': key('DynamicsParticleComponentKey'), 'other': key('OtherDynamicsParticleComponentKey')}
    if graph is not None:
        pairs = graph.get('pairs') or []
        after = exec_upstream(node, pairs)
        nulls = set(graph.get('nulls') or [])
        rec.update({
            'after': after,
            'construction': bool(after) and (graph.get('structs') or {}).get(after[-1], '').endswith(EVENT_STRUCT),
            'spawned_before': sorted({r for n in after for r in (graph.get('spawned') or {}).get(n, [])}),
            'driven': sorted(d for s, d in pairs if d.split('.')[0] == node and d != node + '.ExecutePin'),
            'present': rec['particle'] in nulls and rec['other'] in nulls})
    return rec


def contact_problems(built, expected, props=None, want_props=None, graph=True):
    """Why the recorded contact pairs (built, contact_record) and contact helper properties (props: {helper: {property:
    value}} as the setters read back) are not the profile's (expected_contacts, expected_contact_props), as strings: a
    pair asked for and not built, built and not asked for, built more than once either way round, or one the engine
    would not register (graph: not in Construction, before either chain is spawned, a pin driven, a helper missing);
    a helper whose radius or collider contact is not the profile's."""
    def pair(c):
        return tuple(sorted((str(c.get('particle')), str(c.get('other')))))
    want, got = {}, {}
    for c in expected or []:
        want.setdefault(pair(c), []).append(c)
    for c in built or []:
        got.setdefault(pair(c), []).append(c)
    out = ['contact %s <-> %s: the profile asks for it, the build has none' % k for k in sorted(set(want) - set(got))]
    out += ['contact %s <-> %s: built, but the profile has no such pair' % k for k in sorted(set(got) - set(want))]
    for k in sorted(set(got) & set(want)):
        if len(got[k]) > 1:
            out.append('contact %s <-> %s: built %d times (%s)' % (k + (len(got[k]), ', '.join(
                str(c.get('node')) for c in got[k]))))
        if not graph:
            continue
        for c in got[k]:
            why = []
            if not c.get('construction'):
                why.append('not on the Construction exec chain (runs after %s)' % (c.get('after'),))
            missing = sorted({chain_of(str(c.get('particle'))), chain_of(str(c.get('other')))}
                             - set(c.get('spawned_before') or []))
            if missing:
                why.append('runs before the chains %s are spawned' % missing)
            if c.get('driven'):
                why.append('pins driven by links: %s' % c['driven'])
            if not c.get('present'):
                why.append('a helper is not a Null in the hierarchy')
            if why:
                out.append('contact %s <-> %s (%s): %s' % (k + (c.get('node'), '; '.join(why))))
    for h, w in sorted((want_props or {}).items()):
        g = (props or {}).get(h) or {}
        bad = ['%s %s, not %s' % (p, g.get(p), v) for p, v in sorted(w.items()) if not _same(g.get(p), v)]
        if bad:
            out.append('contact helper %s: %s' % (h, '; '.join(bad)))
    # a contact setter keyed to anything else (a probe: its limb radius changed; no key at all)
    for h in sorted(set(props or {}) - set(want_props or {})):
        out.append('contact setters keyed to %s, which is no contact helper the profile asks for' % h)
    return out


# What the dense solver's one step must be wired to (dynamics_rig._author_dense_step): run right after the main
# solver's step, before the first saved joint, on the rig's alpha
STEP_AFTER, STEP_BEFORE, STEP_ALPHA = 'StepSolver', 'DnSaveSet_', 'AlphaGet'
# The solver's event flags (GetDynamicsSolverData) the rig's witness curves read: the dense solver's must feed them too
WITNESS_FLAGS = ('bTeleportDetected', 'bPositionResetTriggered', 'bKinematicSpeedResetTriggered')


def expected_record(colliders, lib):
    """What a build of this profile must record for the dense solver, from the profile alone (its colliders block)
    and the behaviour library: {'chains': {root: simulated joints with a limit (each gets a converted limit setter)},
    'colliders': sorted shape names the dense solver spawns again, 'links': its soft links (expected_links)}. A chain
    is on the dense solver exactly when its profile entry carries mesh link radii (collider_autofit writes them only
    for a chain select() makes dense)."""
    chains, shapes = {}, set()
    for root, spec in sorted((colliders or {}).get('chains', {}).items()):
        if spec.get('kind') == 'flap' or not spec.get('link_radius_cm'):
            continue
        beh = (lib or {}).get('behaviours', {}).get(spec.get('behaviour')) or {}
        n = len(spec['link_radius_cm'])
        chains[root] = sum(1 for j in range(1, n + 1)
                           if joint_limit_hz(beh.get('native') or {}, beh.get('chain_curves'), j / float(n)) > 0.0)
        shapes |= set(spec.get('collides_with') or [])
    built = {s['name'] for s in (colliders or {}).get('shapes', [])}
    return {'chains': chains, 'colliders': sorted(shapes & built), 'links': expected_links(colliders),
            'contacts': expected_contacts(colliders), 'contact_props': expected_contact_props(colliders),
            'contact_helpers': {r: len(contact_helpers(r, contact_plan(colliders, r))) for r in chains}}


def _solver_problems(s, expected, want):
    """Why the dense solver's record (dynamics_rig.report 'solvers' entry) is not the solver `expected` asks for."""
    out = []
    if any(s.get(k) != v for k, v in want.items()):
        out.append('iterations %s, not %s' % ({k: s.get(k) for k in want}, want))
    cols = s.get('colliders')
    if not isinstance(cols, list) or not cols:
        out.append('colliders %s' % (cols,))
    elif expected is not None and sorted(cols) != expected['colliders']:
        out.append('colliders %s, not %s' % (sorted(cols), expected['colliders']))
    steps = s.get('steps')
    if not isinstance(steps, list) or len(steps) != 1:
        out.append('steps %s, not one' % (steps,))
    else:
        st = steps[0]
        if st.get('name') != SOLVER_COMPONENT or st.get('owner') != s.get('owner'):
            out.append('step keyed to %s/%s, not %s/%s' % (st.get('owner'), st.get('name'), s.get('owner'),
                                                           SOLVER_COMPONENT))
        if st.get('exec_in') != [STEP_AFTER] or len(st.get('exec_out') or []) != 1 \
                or not st['exec_out'][0].startswith(STEP_BEFORE) or st.get('alpha') != [STEP_ALPHA]:
            out.append('step runs after %s, before %s, on alpha %s; not after %s, before %s*, on %s'
                       % (st.get('exec_in'), st.get('exec_out'), st.get('alpha'), STEP_AFTER, STEP_BEFORE,
                          STEP_ALPHA))
    if sorted(s.get('witness') or []) != sorted(WITNESS_FLAGS):
        out.append('reset flags read into the witnesses %s, not %s' % (s.get('witness'), list(WITNESS_FLAGS)))
    if expected is not None:
        # a build from before links were recorded has no 'links': right for a profile that asks for none
        out += link_problems(s.get('links') or [], expected.get('links') or [])
        out += contact_problems(s.get('contacts') or [], expected.get('contacts') or [], s.get('contact_props') or {},
                                expected.get('contact_props') or {})
    if s.get('constraint_setters'):
        out.append('constraint setters %s would change the links after they are spawned' % s['constraint_setters'])
    return out


def record_problems(dense, solvers=None, expected=None):
    """Why a build's per-chain dense record (dynamics_rig.report 'dense') and its solver record ('solvers': {component
    name: {'NumIterations', 'NumConstraintSubIterations', 'owner', 'colliders' (shape names), 'steps' ([{'owner',
    'name', 'exec_in', 'exec_out', 'alpha'}]), 'witness' (its flags read into the witness curves), 'links' (its soft
    links, link_record's form with its graph facts; absent when it has none), 'constraint_setters' (constraint setter
    nodes keyed to it)}}) are not whole helper chains, each on the solver it must be on, as strings; [] when every
    chain is. `expected` (expected_record of the profile) names the chains the dense
    solver must carry, their limit setters, its colliders and its soft links: a chain lost to the main solver, a
    missing chain, a missing collider, a step that is not wired, or a soft link lost, added or set otherwise fails.
    None (a build from before the record) is a problem: it cannot show it is dense."""
    if not isinstance(dense, dict):
        return ['no dense helper record (built before it was recorded)']
    out = []
    want = {k.split('.', 1)[1]: v for k, v in SOLVER_SETTINGS.items()}
    want_chains = (expected or {}).get('chains', {})
    for root in sorted(set(want_chains) - set(dense)):
        out.append('dense chain %s: the profile puts it on %s, but the build has no helper chain for it'
                   % (root, SOLVER_COMPONENT))
    on_dense = False
    for root, d in sorted(dense.items()):
        c = dict.fromkeys(RECORD_KEYS, 0)
        c.update(d or {})
        joints = c['helpers'] - c['probes'] - c['contact_helpers']
        if not (c['probes'] > 0 and c['cones'] == c['probes'] + c['contact_helpers']
                and c['probe_setters'] >= c['probes'] and c['contact_setters'] >= c['contact_helpers']
                and c['aims'] == c['saved'] == joints - 1 and joints >= 2):
            out.append('dense chain %s is incomplete: %s' % (root, c))
        want_contact = ((expected or {}).get('contact_helpers') or {}).get(root, 0)
        if expected is not None and c['contact_helpers'] != want_contact:
            out.append('dense chain %s: %d contact helpers, the profile asks for %d'
                       % (root, c['contact_helpers'], want_contact))
        if not c.get('solver'):
            out.append('dense chain %s: no solver recorded (built before it was)' % root)
            continue
        if expected is not None and (c['solver'] == SOLVER_COMPONENT) != (root in want_chains):
            out.append('dense chain %s is on %s; the profile puts it on %s' % (
                root, c['solver'], SOLVER_COMPONENT if root in want_chains else 'the main solver'))
        if c['solver'] == SOLVER_COMPONENT:
            on_dense = True
            # one converted limit setter per simulated joint with a limit (a behaviour without a limit has none)
            if root in want_chains and c['joint_setters'] != want_chains[root]:
                out.append('dense chain %s: %d converted limit setters, not %d'
                           % (root, c['joint_setters'], want_chains[root]))
    if on_dense or want_chains:
        s = (solvers or {}).get(SOLVER_COMPONENT)
        why = ['not built'] if not s else _solver_problems(s, expected, want)
        out += ['dense solver %s: %s' % (SOLVER_COMPONENT, w) for w in why]
    # links and constraint setters belong to the dense solver alone: on any other they join nothing the profile asks
    for name, s in sorted((solvers or {}).items()):
        if name != SOLVER_COMPONENT and (s.get('links') or s.get('constraint_setters') or s.get('contacts')):
            out.append('solver %s carries soft links %s / constraint setters %s / contacts %s; they go on %s only' % (
                name, [l.get('node') for l in s.get('links') or []], s.get('constraint_setters') or [],
                [c.get('node') for c in s.get('contacts') or []], SOLVER_COMPONENT))
    return out


def limit_strength_hz(hz, iterations, dt):
    """The angle-limit strength that, solved `iterations` times a step of `dt`, holds an isolated particle as the
    authored `hz` held it solved once (the behaviours are authored for one iteration): a SMALL-ANGLE CALIBRATION.
    The limit has no lambda. Each pass rotates the link by the excess and moves the particle Alpha = q / (q + 1) of
    the way along the chord to that point, q = (2 pi f dt)^2 with a kinematic parent (SolveTargetAngleConstraint,
    RigParticleSimulation.cpp:321-345; compliance (w_c + w_p) / W^2, 1022-1027). For a small excess the chord is the
    arc, so k passes leave (1 + q)^-k of it: q_k = (1 + q)^(1/k) - 1, exact. For a large one the chord cuts inside the
    arc and the k passes leave more (tested on a transcription of the vector update, test_dyn_dense: at dt 1/60 and
    9-15 Hz within 0.4 deg up to 35 deg of excess, the most Phase's strands meet on the Charleston; 100 deg leaves
    62.2 deg against 54.0). It is exact only at the `dt` it is computed for: the rig gives MaxTimeStep, which is the
    solver's step at 60, 30, 20 and 15 fps (RigParticleSimulation.cpp:1286-1292: a frame splits into
    ceil(frame / MaxTimeStep) equal steps), the review's 30 fps included; at 120 fps (a 1/120 step) the converted
    limit leaves 3 to 15 percent more of the excess than the authored one (9 to 15 Hz). The spring needs none: its XPBD
    lambda carries over the iterations (239-251), so an isolated particle's later iterations find nothing to do."""
    if hz <= 0.0:
        return 0.0
    q = (2.0 * math.pi * hz * dt) ** 2
    return math.sqrt((1.0 + q) ** (1.0 / iterations) - 1.0) / (2.0 * math.pi * dt)


def link_radii(spec, num_segments):
    """The chain's mesh link radii (profile colliders.chains.<root>.link_radius_cm: per segment, how far the mesh it
    moves lies from the link, collider_autofit.link_radius), or None when the intake measured none: then the chain is
    built as before. Refused when they do not match its segments or are not positive."""
    radii = spec.get('link_radius_cm')
    if radii is None:
        return None
    if len(radii) != num_segments or not all(isinstance(r, (int, float)) and r > 0.0 for r in radii):
        raise ValueError('link_radius_cm %s does not give a positive radius to each of %d segments'
                         % (radii, num_segments))
    return [float(r) for r in radii]


def solver_shapes(specs, built):
    """The collider shapes (names, in `built`'s order) the dense solver spawns again: every built shape one of its
    chains collides with. A collider belongs to one solver (RigDynamicsColliderExecution.cpp:42-44)."""
    want = {n for spec in specs for n in spec['collides_with']}
    return [s['name'] for s in built if s['name'] in want]


def collider_name(name):
    """The dense solver's copy of the collider component `name` (on the same bone, so it needs its own name)."""
    return name + COLLIDER_SUFFIX


def straddle_cm(limb_radius_cm, particle_radius_cm, margin_cm=_af.MARGIN_CM):
    """The longest link a limb of this radius cannot pass through without touching a particle, less the margin."""
    return 2.0 * (limb_radius_cm + particle_radius_cm) - margin_cm


def links(lengths_cm, limb_radius_cm, particle_radius_cm, cap=MAX_LINKS):
    gap = straddle_cm(limb_radius_cm, particle_radius_cm)
    return [min(cap, max(1, int(math.ceil(L / gap - 1e-9)))) for L in lengths_cm]


def shortfall(lengths_cm, ns, gap_cm):
    """[(segment, link length)] for every segment whose links are still longer than the gap (the cap was reached)."""
    return [(j, L / float(n)) for j, (L, n) in enumerate(zip(lengths_cm, ns)) if L / float(n) > gap_cm + 1e-9]


def _thin(shape):
    loc = shape['local']
    return loc['radius_cm'] if 'radius_cm' in loc else min(loc['extents_cm'])


def limb_bones(roles):
    """The bones of the profile's limb roles (upper arms, forearms, thighs, calves): a shape is a limb by the bone
    that owns it, so a chain's rest copy of a forearm (rest_<root>_lowerarm_l) is a forearm too."""
    return {b for role, b in (roles or {}).items() if role.startswith(_af.LIMBS) and isinstance(b, str)}


def probe_bones(roles):
    """The bones whose colliders a probe meets: the limbs (limb_bones) and the hands. A hand is not a limb: it sets no
    link gap (select, gap_cm keep limb_bones), but a hand pressed into a strand must meet the probes, which carry the
    link's mesh radius, not only the joints (round 28: Phase's left hand ~4 cm into her hair)."""
    return limb_bones(roles) | {b for s in _af.HAND_SIDES for b in [(roles or {}).get('hand_' + s)]
                                if isinstance(b, str)}


def _limbs(spec, shapes, limb_bones_):
    return [s for s in shapes if s['name'] in spec['collides_with'] and s.get('owner') in limb_bones_]


def gap_cm(spec, shapes, limb_bones_):
    """The chain's gap: the longest link its thinnest limb collider cannot pass, else None (no limb)."""
    limbs = _limbs(spec, shapes, limb_bones_)
    return straddle_cm(min(_thin(s) for s in limbs), spec['particle_radius_cm']) if limbs else None


# A behaviour curve multiplies a particle property along the chain (RigDynamicsExecutionHelpers.cpp:229-240). A
# probe's property is set by the plain per-particle setter of the same name (RigDynamicsParticleExecution.cpp
# 272-380, IMPLEMENT_SET_DYNAMICS_PARTICLE). Damping has no plain setter (its setter also switches the damping mode,
# :334), so a behaviour with a Damping curve keeps its chain as it is.
CURVE_PROPS = {'RadiusMultiplier': 'Radius', 'MassMultiplier': 'Mass', 'GravityMultiplier': 'GravityMultiplier',
               'StrengthMultiplier': 'Strength', 'DampingRatioMultiplier': 'DampingRatio',
               'ExtraDampingMultiplier': 'ExtraDamping', 'TargetModeMultiplier': 'TargetMode',
               'AngleLimitMultiplier': 'AngleLimit', 'AngleLimitStrengthMultiplier': 'AngleLimitStrength'}


def select(spec, behaviour, bones, parent_of, shapes, lengths_cm, limb_bones_):
    """(links per segment, None) for a chain that gets a helper chain, else (None, why).
    spec: the profile's colliders.chains entry; behaviour: its library entry; bones: the chain's bones in order;
    parent_of: {bone: parent}; shapes: the collider shapes; lengths_cm: each segment's length (bones, then the tail);
    limb_bones_: limb_bones(profile roles)."""
    if spec.get('kind') == 'flap':
        return None, 'a flap'
    mods = [m for m in MODIFIERS if (behaviour or {}).get(m)]
    if mods:
        return None, 'behaviour has %s' % ', '.join(mods)
    bad = sorted(c for c in ((behaviour or {}).get('chain_curves') or {}) if c not in CURVE_PROPS)
    if bad:
        return None, 'behaviour curves %s have no plain per-particle setter' % bad
    if any(parent_of.get(b) != a for a, b in zip(bones, bones[1:])) or len(spec.get('tails', [])) > 1 \
            or any(t['bone'] != bones[-1] for t in spec.get('tails', [])):
        return None, 'not a linear chain'
    limbs = _limbs(spec, shapes, limb_bones_)
    if not limbs:
        return None, 'collides with no limb'
    ns = links(lengths_cm, min(_thin(s) for s in limbs), spec['particle_radius_cm'])
    if max(ns) == 1:
        return None, 'every link short enough'
    return ns, None


def curve_value(keys, t):
    """A behaviour curve at chain position t as the engine's rich curve evaluates it: linear between keys (keys read
    from text are linear), flat past either end, 1 with no keys."""
    if not keys:
        return 1.0
    keys = sorted(keys)
    if t <= keys[0][0]:
        return float(keys[0][1])
    for (t0, v0), (t1, v1) in zip(keys, keys[1:]):
        if t <= t1:
            return float(v0) + (float(v1) - float(v0)) * (t - t0) / (t1 - t0) if t1 > t0 else float(v1)
    return float(keys[-1][1])


def probe_position(null, num_segments):
    """The chain position a probe's properties are taken at: its link's end joint's. The engine would give it 1
    (a leaf: depth / (depth + 0)), the tip of every curve."""
    return (null['segment'] + 1) / float(num_segments)


def probe_properties(base, chain_curves, position, radius_cm=None, iterations=1, dt=None):
    """{property: value} the rig sets on a probe: every curve-driven property at `position`, from the spawner's
    `base` ParticleProperties, and its mass, PROBE_MASS times the joint's. On the dense solver (radius_cm, its link's
    mesh radius; iterations and dt, that solver's) also its radius, and its limit strength converted."""
    out = {}
    for curve, keys in sorted((chain_curves or {}).items()):
        prop = CURVE_PROPS.get(curve)
        if prop is None or prop not in base:
            raise ValueError('curve %s: no base value for %s' % (curve, prop))
        v = curve_value(keys, position)
        out[prop] = base[prop] * (min(max(v, 0.0), 180.0) if prop == 'AngleLimit' else v)
    out['Mass'] = out.get('Mass', base.get('Mass', 1.0)) * PROBE_MASS
    if radius_cm is not None:
        out['Radius'] = float(radius_cm)
        limit = out.get('AngleLimitStrength', base.get('AngleLimitStrength'))
        if limit:
            out['AngleLimitStrength'] = limit_strength_hz(limit, iterations, dt)
    return out


def contact_properties(base, chain_curves, position, radius_cm, iterations, dt):
    """{property: value} the rig sets on a contact helper: a probe's (probe_properties at its link's end joint, its
    mass PROBE_MASS times the joint's, its limit converted) with the contact radius, and no collider contact
    (CollideWithColliders False: SolveColliderContacts skips it, RigParticleSimulation.cpp:715)."""
    out = probe_properties(base, chain_curves, position, radius_cm, iterations, dt)
    out['CollideWithColliders'] = False
    return out


def joint_limit_hz(base, chain_curves, position):
    """A chain particle's authored angle-limit strength at its chain position: the spawner's value (the engine's
    default is 0, no limit) times the behaviour's curve there."""
    return base.get('AngleLimitStrength', 0.0) * curve_value(
        (chain_curves or {}).get('AngleLimitStrengthMultiplier'), position)


def joint_properties(base, chain_curves, position, iterations, dt):
    """{property: value} the rig sets on a simulated joint of a chain on the dense solver: its limit strength at its
    chain position, converted to the solver's iterations; {} when it has no limit. The spawner gives it every other
    property, as before."""
    limit = joint_limit_hz(base, chain_curves, position)
    return {'AngleLimitStrength': limit_strength_hz(limit, iterations, dt)} if limit > 0.0 else {}


def _rotate(v, axis, angle):
    c, s = math.cos(angle), math.sin(angle)
    d = sum(a * b for a, b in zip(axis, v))
    cr = [axis[1] * v[2] - axis[2] * v[1], axis[2] * v[0] - axis[0] * v[2], axis[0] * v[1] - axis[1] * v[0]]
    return [v[k] * c + cr[k] * s + axis[k] * d * (1 - c) for k in range(3)]


def _between(a, b):
    """(axis, angle) of the shortest arc from a to b (FQuat::FindBetweenVectors)."""
    na, nb = math.sqrt(sum(x * x for x in a)), math.sqrt(sum(x * x for x in b))
    if na < 1e-12 or nb < 1e-12:
        return [1.0, 0.0, 0.0], 0.0
    a, b = [x / na for x in a], [x / nb for x in b]
    cr = [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
    n = math.sqrt(sum(x * x for x in cr))
    ang = math.atan2(n, sum(x * y for x, y in zip(a, b)))
    return ([x / n for x in cr] if n > 1e-12 else [1.0, 0.0, 0.0]), ang


def aim_chain(points, saved, helpers_ride_root=False):
    """The rig's post-step aim on positions: points = the chain's joints now (bones, then tail), saved = the joint
    helpers' positions saved after the step. Root to tip, each bone is turned about itself by the arc from its
    direction to its next joint now, to the saved next joint; the turn carries everything below it.
    helpers_ride_root: the helpers are read live and hang under the root bone, so the root's turn also turns them
    (the defect the saved positions remove). Returns the joints after the aim."""
    P = [list(p) for p in points]
    T = [list(p) for p in saved]
    for j in range(len(P) - 1):
        o = P[j]
        axis, ang = _between([a - b for a, b in zip(P[j + 1], o)], [a - b for a, b in zip(T[j + 1], o)])
        for k in range(j + 1, len(P)):
            P[k] = [a + b for a, b in zip(o, _rotate([x - y for x, y in zip(P[k], o)], axis, ang))]
        if helpers_ride_root and j == 0:
            T = [[a + b for a, b in zip(o, _rotate([x - y for x, y in zip(t, o)], axis, ang))] for t in T]
    return P


def joint_name(root, j):
    return '%s%sj%d' % (root, _SEP, j)


def probe_name(root, j, k):
    return '%s%sp%d_%d' % (root, _SEP, j, k)


def chain_of(name):
    """The chain root a helper Null belongs to, else None."""
    m = _NAME.match(name)
    return m.group(1) if m else None


def plan(root, joints, positions, ns, contact=None):
    """The helper chain of one chain. joints: its bones then its tail (the animated elements the joints follow);
    positions: their reference positions, component space; ns: links per segment; contact: contact helpers per
    segment (contact_plan), or None.
    Returns {'joints': [joint Nulls], 'nulls': [{'name', 'parent' (type, name), 'position', 'probe', 'segment',
    'k', 'n'}, a contact helper also 'contact' True and 't' (its share of the segment, contact_share)] in creation
    order, 'cones': [(grandparent, parent, child)], 'aims': [(bone, next element, joint Null it is turned to)],
    'sources': {joint Null: element it follows}}. A contact helper is a child of its segment's first joint, like a
    probe, held on the segment by a cone of its own (that joint, it, the next joint)."""
    if len(joints) != len(ns) + 1 or len(positions) != len(joints):
        raise ValueError('%s: %d joints, %d positions, %d segments' % (root, len(joints), len(positions), len(ns)))
    if contact is not None and (len(contact) != len(ns) or any(int(c) < 1 for c in contact)):
        raise ValueError('%s: contact helpers %s do not give one or more to each of %d segments'
                         % (root, contact, len(ns)))
    J = [joint_name(root, j) for j in range(len(joints))]
    nulls = [{'name': J[0], 'parent': ('Bone', root), 'position': list(positions[0]), 'probe': False}]
    cones = []
    for j, n in enumerate(ns):
        a, b = positions[j], positions[j + 1]
        nulls.append({'name': J[j + 1], 'parent': ('Null', J[j]), 'position': list(b), 'probe': False})
        line = [J[j]]
        for k in range(1, n):
            t = k / float(n)
            p = probe_name(root, j, k)
            nulls.append({'name': p, 'parent': ('Null', J[j]), 'position': [x + (y - x) * t for x, y in zip(a, b)],
                          'probe': True, 'segment': j, 'k': k, 'n': n})
            line.append(p)
        line.append(J[j + 1])
        cones += [tuple(line[t - 1:t + 2]) for t in range(1, len(line) - 1)]
        m = int(contact[j]) if contact is not None else 0
        for k in range(1, m + 1):
            t = contact_share(k, m)
            c = contact_name(root, j, k)
            nulls.append({'name': c, 'parent': ('Null', J[j]), 'position': [x + (y - x) * t for x, y in zip(a, b)],
                          'probe': False, 'contact': True, 'segment': j, 'k': k, 'n': m, 't': t})
            cones.append((J[j], c, J[j + 1]))
    return {'joints': J, 'nulls': nulls, 'cones': cones,
            'aims': [(joints[j], joints[j + 1], J[j + 1]) for j in range(len(ns))],
            'sources': dict(zip(J, joints))}


def probe_no_collision(collides_with, built, limb_bones_):
    """Every built collider (shape dicts) a probe ignores, by name: all but the limbs its chain collides with.
    limb_bones_: the owners a probe meets (the rig passes probe_bones: the limbs and the hands)."""
    keep = {s['name'] for s in built if s['name'] in collides_with and s.get('owner') in limb_bones_}
    return sorted(s['name'] for s in built if s['name'] not in keep)
