"""What a review reads of a hero's straps once they are cloth (strap_cloth): pure functions over the review driver's
samples (mocap_review, rendered with --cloth-particles for the particle measures).

  - bone_view: the profile the bone-strap reports (clearance, swing, stiffness, chain motion) read, the cloth-driven
    chains left out: their bones still simulate in the rig but no longer draw anything
  - without_assets: the samples the garment-panel analyses (feasibility, cloth_attach) read, the strap assets left out
  - free_end: per frame, each cloth piece's free end against its held part: the angle from vertical and the speed
  - pass_through: per frame, strap particles on the other side of a garment piece than their skinned pose puts them
    (a side-disagreement heuristic: the strap and garment assets do not collide with each other in Chaos)
"""
import copy
import math

HERE_KINEMATIC_CM = 0.1      # the engine's kinematic threshold (HeroDynamics::PinnedReachCm)
FREE_END_SHARE = 0.1         # the free end: the lowest this share of a piece's particles (skinned, first frame)
NORMAL_K = 8                 # a garment particle's normal: from its this-many nearest neighbours in the piece


def _chain_of(bone):
    import re
    return re.sub(r'_\d+$', '', bone or '')


def bone_view(profile, chains):
    """A copy of the profile without the bones and collider tails of `chains` (cloth-driven straps)."""
    chains = set(chains or ())
    if not chains:
        return profile
    out = copy.deepcopy(profile)
    kept = []
    for c in out.get('chains') or []:
        c['bones'] = [b for b in c.get('bones') or [] if _chain_of(b) not in chains]
        if c['bones'] and _chain_of(c.get('root')) not in chains:
            kept.append(c)
    out['chains'] = kept
    roots = {c.get('root') for c in kept}
    col = (out.get('colliders') or {}).get('chains') or {}
    for root in list(col):
        if root not in roots:                     # a chain left with no bones (or without its root) is gone
            del col[root]
            continue
        col[root]['tails'] = [t for t in col[root].get('tails') or [] if _chain_of(t.get('bone')) not in chains]
    return out


def without_assets(samples, names):
    """The samples with these clothing assets taken out of their cloth_state (shallow copies; the rest shared)."""
    names = set(names or ())
    if not names:
        return samples
    out = []
    for s in samples:
        cs = s.get('cloth_state')
        if not cs or not cs.get('assets'):
            out.append(s)
            continue
        out.append(dict(s, cloth_state=dict(cs, assets=[a for a in cs['assets'] if a.get('name') not in names])))
    return out


def _pts(flat):
    return [flat[i:i + 3] for i in range(0, len(flat), 3)]


def _mean(pts):
    n = float(len(pts))
    return [sum(p[k] for p in pts) / n for k in range(3)]


def _sub(a, b):
    return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _asset(sample, name):
    for a in (sample.get('cloth_state') or {}).get('assets') or []:
        if a.get('name') == name and a.get('xyz') and a.get('max_distance'):
            return a
    return None


def pieces(samples, name):
    """The asset's connected pieces (cloth_attach.panels on its first recorded skinned positions); a piece of fewer
    than two particles is left out (no spacing to link by)."""
    import cloth_attach
    first = next((a for a in (_asset(s, name) for s in samples) if a), None)
    if not first or len(first['max_distance']) < 2:
        return []
    return [c for c in cloth_attach.panels(_pts(first['xyz'])) if len(c) >= 2]


def endpoints(xyz, md, comp):
    """(held, end) particle indices of a piece, fixed from one set of skinned positions: held, those under the
    kinematic threshold (else the top tenth by height); the end, the lowest FREE_END_SHARE of the piece. By geometry,
    not by paint: a garment's painted max distances need not grow toward its hem."""
    n = max(1, int(round(FREE_END_SHARE * len(comp))))
    held = [i for i in comp if md[i] < HERE_KINEMATIC_CM]
    if not held:
        held = sorted(comp, key=lambda i: -xyz[i][2])[:n]
    end = sorted((i for i in comp if i not in set(held)), key=lambda i: xyz[i][2])[:n]
    return held, end


def free_end(samples, name, fps=30.0, whole=False):
    """{piece index: [(k, angle from vertical deg, speed cm/s, speed relative to the held part cm/s)]}: per frame the
    mean simulated position of the piece's free end against the mean of its held part (endpoints, fixed on the first
    recorded frame), component space (the component's own travel is not in it). Speeds over the time between the
    retained samples ('t'; else frames / fps); the first frame of a piece, or one after a gap, has none (None).
    whole: the asset is one piece (a strap: a nearest-neighbour split would cut a strap whose rows are farther apart
    than its cross-section's vertices)."""
    first = next((a for a in (_asset(s, name) for s in samples) if a), None)
    if not first:
        return {}
    comps = [list(range(len(first['max_distance'])))] if whole else pieces(samples, name)
    xyz0 = _pts(first['xyz'])
    out = {}
    for p, comp in enumerate(comps):
        held, end = endpoints(xyz0, first['max_distance'], comp)
        if not end:
            continue
        rows, prev = [], None
        for s in samples:
            a = _asset(s, name)
            if not a or not a.get('sim_xyz'):
                prev = None
                continue
            sim = _pts(a['sim_xyz'])
            e, h = _mean([sim[i] for i in end]), _mean([sim[i] for i in held])
            v = _sub(e, h)
            n = math.sqrt(_dot(v, v))
            ang = math.degrees(math.acos(max(-1.0, min(1.0, -v[2] / n)))) if n > 1e-6 else 0.0
            t = s['t'] if s.get('t') is not None else s['k'] / float(fps)
            speed = rel = None
            if prev is not None and t > prev[0]:
                speed = math.dist(e, prev[1]) / (t - prev[0])
                rel = math.dist(v, prev[2]) / (t - prev[0])
            rows.append((s['k'], round(ang, 1), None if speed is None else round(speed, 1),
                         None if rel is None else round(rel, 1)))
            prev = (t, e, v)
        if rows:
            out[p] = rows
    return out


SIDE_CM = 20.0               # a strap particle within this of a garment piece's surface, along its normal, is read
LATERAL_SHARE = 1.5          # ... and within this x the piece's link sideways


def _normals(pts, comp, outward):
    """{particle: unit normal} of a piece from its NORMAL_K nearest neighbours' plane, turned to `outward`."""
    import strap_cloth
    out = {}
    for i in comp:
        nn = sorted(comp, key=lambda j: math.dist(pts[i], pts[j]))[:NORMAL_K + 1]
        if len(nn) < 3:
            continue
        _c, axes = strap_cloth.principal_axes([pts[j] for j in nn])
        n = axes[2]
        if outward is not None and _dot(n, outward) < 0:
            n = [-x for x in n]
        out[i] = n
    return out


def _side(p, pts, comp, normals, reach):
    """(signed distance along the nearest piece particle's normal, whether over the piece within reach sideways and
    SIDE_CM along the normal), or (None, False)."""
    best, bd = None, math.inf
    for j in comp:
        d = math.dist(p, pts[j])
        if d < bd:
            best, bd = j, d
    if best is None or best not in normals:
        return None, False
    d = _sub(p, pts[best])
    dn = _dot(d, normals[best])
    lateral = math.sqrt(max(0.0, _dot(d, d) - dn * dn))
    return dn, abs(dn) <= SIDE_CM and lateral <= reach


def pass_through(samples, strap_assets, garment, pelvis='pelvis'):
    """{strap asset: {piece: {'frames': [k, ...], 'max_particles', 'particles_frames', 'measured_frames',
    'eligible'}}}: per frame, the strap's simulated particles over a garment piece's simulated surface (within its
    link sideways, SIDE_CM along its normal) whose side of it disagrees with the side the same particle's skinned
    (authored) position is of the skinned piece, both normals turned away from the pelvis. A side-disagreement
    heuristic on particles, not a crossing test on surfaces: a piece folded over on itself reads as crossed, a crossing
    between particles is not seen. 'measured_frames': frames with both simulations recorded; 'eligible': strap
    particle-frames over the piece (what the count is out of)."""
    import cloth_attach
    comps = pieces(samples, garment)
    out = {a: {p: {'frames': [], 'max_particles': 0, 'particles_frames': 0, 'measured_frames': 0, 'eligible': 0}
               for p in range(len(comps))} for a in strap_assets}
    if not comps:
        return out
    first = next((a for a in (_asset(s, garment) for s in samples) if a), None)
    links = [cloth_attach.link_cm([_pts(first['xyz'])[i] for i in comp]) * LATERAL_SHARE for comp in comps]
    for s in samples:
        g = _asset(s, garment)
        tm = (s.get('tm') or {}).get(pelvis)
        if not g or not g.get('sim_xyz') or not tm:
            continue
        g_sim, g_sk = _pts(g['sim_xyz']), _pts(g['xyz'])
        for p, comp in enumerate(comps):
            link = links[p]
            m = _mean([g_sk[i] for i in comp])
            o = _sub(m, tm[:3])
            o[2] = 0.0
            no = math.sqrt(_dot(o, o)) or 1.0
            o = [x / no for x in o]
            n_sim, n_sk = _normals(g_sim, comp, o), _normals(g_sk, comp, o)
            lo = [min(g_sim[i][k] for i in comp) - SIDE_CM - link for k in range(3)]
            hi = [max(g_sim[i][k] for i in comp) + SIDE_CM + link for k in range(3)]
            for name in strap_assets:
                a = _asset(s, name)
                if not a or not a.get('sim_xyz'):
                    continue
                r = out[name][p]
                r['measured_frames'] += 1
                sim, sk = _pts(a['sim_xyz']), _pts(a['xyz'])
                crossed = 0
                for i, q in enumerate(sim):
                    if not all(lo[k] <= q[k] <= hi[k] for k in range(3)):
                        continue
                    dn, over = _side(q, g_sim, comp, n_sim, link)
                    if not over:
                        continue
                    r['eligible'] += 1
                    ref, _over = _side(sk[i], g_sk, comp, n_sk, math.inf)
                    if ref is not None and dn * ref < 0:
                        crossed += 1
                if crossed:
                    r['frames'].append(s['k'])
                    r['max_particles'] = max(r['max_particles'], crossed)
                    r['particles_frames'] += crossed
    return out


def _qrot(q, v):
    x, y, z, w = q
    cx, cy, cz = y * v[2] - z * v[1], z * v[0] - x * v[2], x * v[1] - y * v[0]
    return [v[0] + 2 * (w * cx + y * cz - z * cy), v[1] + 2 * (w * cy + z * cx - x * cz),
            v[2] + 2 * (w * cz + x * cy - y * cx)]


def _qmul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return [aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz]


def posed_capsules(bodies, tm):
    """[(role, end A, radius A, end B, radius B)] component space: the cloth collision bodies (a profile's
    secondary.cloth_room bodies: {role: {'bone', 'elements': [tapered: center, rotation_xyzw, length_cm, radius_cm at
    -Z, radius_end_cm at +Z]}}) posed by one sample's bone transforms ([x, y, z, qx, qy, qz, qw]); a body whose bone the
    sample lacks is left out."""
    out = []
    for role, b in sorted((bodies or {}).items()):
        t = (tm or {}).get(b.get('bone'))
        if not t:
            continue
        for e in b.get('elements') or []:
            c = [a + d for a, d in zip(t[:3], _qrot(t[3:], e['center']))]
            axis = _qrot(_qmul(t[3:], e['rotation_xyzw']), [0.0, 0.0, 1.0])
            h = e['length_cm'] / 2.0
            out.append((role, [c[i] + axis[i] * h for i in range(3)], e['radius_end_cm'],
                        [c[i] - axis[i] * h for i in range(3)], e['radius_cm']))
    return out


def capsule_depth(p, cap):
    """Signed depth of p (positive inside) in a tapered capsule as Chaos measures it (FTaperedCapsule::PhiWithNormal,
    TaperedCapsule.h 113-121, the engine's default p.ChaosCloth.UseOptimizedTaperedCapsule): the radius interpolated
    at p's projection on the axis clamped to the segment, minus p's distance from that axis point. The cloth ride's own
    measure (HeroClothSurfaceRide.cpp CapsuleDepth)."""
    _role, a, ra, b, rb = cap
    ab = [b[k] - a[k] for k in range(3)]
    n = math.sqrt(sum(x * x for x in ab))
    if n < 1e-8:
        return max(ra, rb) - math.dist(p, a)
    t = max(0.0, min(n, sum((p[k] - a[k]) * ab[k] for k in range(3)) / n))
    c = [a[k] + ab[k] * t / n for k in range(3)]
    return ra + (rb - ra) * t / n - math.dist(p, c)


def held_in_bodies(samples, name, bodies):
    """[(k, deepest held animation target in the collision bodies cm, its role, held targets inside, deepest held
    simulated position cm)] per recorded frame: what the cloth ride acts on (the collision bodies, not the skin the
    'pen' measure reads). Held: max distance under the kinematic threshold."""
    rows = []
    for s in samples:
        a = _asset(s, name)
        if not a or not a.get('sim_xyz'):
            continue
        held = [i for i, m in enumerate(a['max_distance']) if m < HERE_KINEMATIC_CM]
        caps = posed_capsules(bodies, s.get('tm'))
        if not held or not caps:
            continue
        anim, sim = _pts(a['xyz']), _pts(a['sim_xyz'])
        deep = [max(((capsule_depth(anim[i], c), c[0]) for c in caps)) for i in held]
        worst = max(deep)
        rows.append((s['k'], round(worst[0], 2), worst[1], sum(1 for d in deep if d[0] > 0.0),
                     round(max(max(capsule_depth(sim[i], c) for c in caps) for i in held), 2)))
    return rows


def format_lines(name, motion, through):
    """Print lines: each piece's free end (angle from vertical and speed, max and mean) and the strap-against-garment
    side disagreements, with what they are out of."""
    lines = []
    for asset, by_piece in sorted((motion or {}).items()):
        for p, rows in sorted(by_piece.items()):
            angs = [r[1] for r in rows]
            sp = [r[2] for r in rows if r[2] is not None]
            lines.append('%s cloth %s piece %s free end: angle from vertical max %.1f deg mean %.1f, speed max %.0f cm/s '
                         'mean %.0f over %d frames' % (name, asset, p, max(angs), sum(angs) / len(angs),
                                                       max(sp or [0.0]), sum(sp) / len(sp) if sp else 0.0, len(rows)))
    for asset, by_piece in sorted((through or {}).items()):
        for p, r in sorted(by_piece.items()):
            if not r['measured_frames']:
                lines.append('%s strap %s against garment piece %s: UNMEASURED (no simulated particles recorded)'
                             % (name, asset, p))
                continue
            lines.append('%s strap %s on the wrong side of garment piece %s: %d of %d frames %s, at most %d particles '
                         '(%d particle-frames of %d over the piece)' % (
                             name, asset, p, len(r['frames']), r['measured_frames'], r['frames'][:20],
                             r['max_particles'], r['particles_frames'], r['eligible']))
    return lines
