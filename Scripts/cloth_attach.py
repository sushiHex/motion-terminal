"""Where a mesh garment is attached, and how it hangs from there, as numbers.

Pure Python over the review driver's per-frame samples (mocap_review --cloth-particles): each sample's 'cloth_state'
(UHeroDynamicsTools.ClothRuntimeState) carries per clothing asset every particle's skinned position ('xyz', where its
max distance is centred), its scaled max distance and, from a plugin that records it, where the simulation has it
('sim_xyz'); 'tm' holds the component-space bone transforms.

The attach line. The art pins a garment where it hangs from the body: particles painted kinematic (max distance under
the engine's threshold) or held within HELD_CM. The ones of those with nothing of their own panel above them are the
panel's top edge, the line it hangs from. Chaos makes tethers (the long-range attachments that keep a panel from
stretching past its rest length) only from kinematic particles, and a kinematic particle ignores the colliders, so an
attach line painted kinematic stays on the body however a leg moves under it. A repaint may free a particle a leg walks
through (cloth_repaint), never one on the attach line: round 9 freed every pinned particle of Grux's front panel (24 -> 17
kinematic, 244 -> 67 tethers), and its top then slid over his thigh and waist colliders with nothing holding it.

The measures (a report, not a gate):
- attach: per attach-line particle, how far the simulation has it from its skinned spot (0 when pinned: 'slide_cm') and
  how far its skinned spot is outside the nearest cloth collision body ('clear_cm', < 0 inside: a body there pushes the
  rows hung from it out to the body's surface).
- hang: per panel, the free end (its lowest rows at rest) against a straight pendulum of its own length from its
  attach line: 'lift_cm', how much higher the free end is than a straight hang of that length at the same sideways
  offset. A rigid swing reads 0 (the straight hang is taken at the swing's own offset), so lift is the piece's chord
  shortened: bent or folded. That happens in the air (a whipping, airy sheet) and over a leg (a piece draped on a
  thigh), so it is also given split by contact: 'contact_frames' (frames on which a movable particle of the piece is
  within CONTACT_CM of a cloth body's held-off surface), 'lift_free_cm' (the frames touching nothing: the airy part)
  and 'lift_contact_cm'; and the free end's motion against its skinned spot, 'free_speed_cm_s' (round 13: damping
  0.035 -> 0.01 took the walk's front piece from 91 to 174 cm/s, the Charleston's, which the legs drive, 204 -> 194).
  'lean_deg' the hang's angle from
  vertical (unsigned, sideways included); 'out_deg' the same signed along the piece's outward direction (from the bone
  to the piece: a front panel's forward, a back one's backward; + away from the body) and 'out_rest_deg' its skinned
  pose's. A drag trails both panels one way (front in, back out); a splay turns both out (round 15, Grux on the walk:
  front +22.6, back +18.8 against a skinned -5.6 / +5.6: both away from the body, so not the drag); 'pendulum_deg' the angle a pendulum would hold against the attach line's own acceleration
  (atan(|a_horizontal| / (g - a_vertical)), quasi-static); 'excess_deg' how far the hang is from that pendulum
  direction; 'lag_ms' the delay that best matches the hang's sideways lean to the pendulum's.
"""
import math

HELD_CM = 1.0            # the art holds a particle within this of its skinned spot: an attachment, not a free particle
KINEMATIC_CM = 0.1       # the engine's kinematic threshold (HeroDynamics::PinnedReachCm)
LINK_SHARE = 2.0         # particles nearer than this x the median nearest-neighbour spacing are one panel (a grid's
                         # rows can be twice its columns apart: Grux_APEX 5.7 cm across, 9.5 cm down)
ABOVE_SHARE = 0.25       # a particle of its own piece this x the link higher...
COLUMN_SHARE = 0.5       # ...and within this x the link sideways (its own column) is "above"
FREE_SHARE = 0.2         # a panel's free end: its lowest share of particles at rest
CONTACT_CM = 0.5         # a particle this close to a body's held-off surface (thickness + this) rests on it
GRAVITY_CM_S2 = 980.665
LAG_MAX_FRAMES = 15


def _sub(a, b):
    return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _qrot(q, v):
    x, y, z, w = q
    t = [2.0 * (y * v[2] - z * v[1]), 2.0 * (z * v[0] - x * v[2]), 2.0 * (x * v[1] - y * v[0])]
    return [v[0] + w * t[0] + (y * t[2] - z * t[1]), v[1] + w * t[1] + (z * t[0] - x * t[2]),
            v[2] + w * t[2] + (x * t[1] - y * t[0])]


def _conj(q):
    return [-q[0], -q[1], -q[2], q[3]]


def _points(flat):
    return [flat[i:i + 3] for i in range(0, len(flat), 3)]


def _mean(pts):
    n = float(len(pts))
    return [sum(p[0] for p in pts) / n, sum(p[1] for p in pts) / n, sum(p[2] for p in pts) / n]


def _stats(xs):
    return {'mean': round(sum(xs) / len(xs), 2), 'max': round(max(xs), 2), 'min': round(min(xs), 2)} if xs else None


def art_paint(asset, max_distance, profile):
    """The art's own max distances of one clothing asset: the current ones with every particle a repaint changed
    (the profile's secondary.cloth_paint record) back at its value before."""
    rec = ((((profile or {}).get('secondary') or {}).get('cloth_paint') or {}).get('assets') or {}).get(asset) or {}
    out = list(max_distance)
    for i, (before, _after) in (rec.get('particles') or {}).items():
        if 0 <= int(i) < len(out):
            out[int(i)] = float(before)
    return out


def current_paint(asset, max_distance, profile):
    """The asset's max distances as they are now: a run's recorded ones (`max_distance`, which a run made before the
    last repaint does not show) with every particle the profile's repaint record holds at its value after."""
    rec = ((((profile or {}).get('secondary') or {}).get('cloth_paint') or {}).get('assets') or {}).get(asset) or {}
    out = list(max_distance)
    for i, (_before, after) in (rec.get('particles') or {}).items():
        if 0 <= int(i) < len(out):
            out[int(i)] = float(after)
    return out


def local(points, tm):
    """Points in a bone's frame (tm: [x, y, z, qx, qy, qz, qw])."""
    return [_qrot(_conj(tm[3:]), _sub(p, tm[:3])) for p in points]


def link_cm(pts):
    """LINK_SHARE x the median nearest-neighbour spacing of the points."""
    nn = sorted(min(math.dist(p, q) for j, q in enumerate(pts) if j != i) for i, p in enumerate(pts))
    return LINK_SHARE * nn[len(nn) // 2] if nn else 0.0


def panels(pts, link=None):
    """The points' connected pieces (each a sorted index list), linking points nearer than `link` (link_cm)."""
    link = link_cm(pts) if link is None else link
    seen, out = set(), []
    for s in range(len(pts)):
        if s in seen:
            continue
        stack, comp = [s], []
        seen.add(s)
        while stack:
            i = stack.pop()
            comp.append(i)
            for j in range(len(pts)):
                if j not in seen and math.dist(pts[i], pts[j]) < link:
                    seen.add(j)
                    stack.append(j)
        out.append(sorted(comp))
    return out


def attach_line(pts, art_md, up, link=None):
    """Indices of the attach line: particles the art holds (art max distance <= HELD_CM) with no particle of their own
    panel above them (higher along `up` by more than ABOVE_SHARE x the link, within COLUMN_SHARE x it sideways). pts: rest or
    skinned positions in one bone's frame; up: the world up in that frame."""
    link = link_cm(pts) if link is None else link
    n = math.sqrt(_dot(up, up))
    up = [c / n for c in up]
    out = []
    for comp in panels(pts, link):
        for i in comp:
            if art_md[i] > HELD_CM:
                continue
            above = False
            for j in comp:
                d = _sub(pts[j], pts[i])
                h = _dot(d, up)
                side = math.sqrt(max(0.0, _dot(d, d) - h * h))
                if h > ABOVE_SHARE * link and side < COLUMN_SHARE * link:
                    above = True
                    break
            if not above:
                out.append(i)
    return sorted(out)


def _asset(sample, name=None):
    for a in (sample.get('cloth_state') or {}).get('assets') or []:
        if (name is None or a['name'] == name) and a.get('xyz') and a.get('max_distance'):
            return a
    return None


def layout(samples, asset, profile, bone='pelvis'):
    """(attach line, panels, the art paint, pelvis-frame skinned positions) of one asset, from the samples' skinned
    positions in `bone`'s frame (a garment skinned to that bone keeps them there), or None without particles."""
    rows = [(s, _asset(s, asset)) for s in samples if bone in (s.get('tm') or {})]
    rows = [(s, a) for s, a in rows if a]
    if not rows:
        return None
    s, a = rows[0]
    pts = local(_points(a['xyz']), s['tm'][bone])
    up = _mean([_qrot(_conj(r['tm'][bone][3:]), [0.0, 0.0, 1.0]) for r, _a in rows])
    art = art_paint(asset, a['max_distance'], profile)
    link = link_cm(pts)
    return {'attach': attach_line(pts, art, up, link), 'panels': panels(pts, link), 'art': art, 'local': pts, 'up': up}


ROOM_BAND_CM = 12.0      # the rows hung within this of the attach line (Grux_APEX: its first two rows below it)


def room_particles(lay, max_distance, band_cm=ROOM_BAND_CM):
    """The movable particles within band_cm (at rest) of a pinned one: the rows hung from where the cloth is attached,
    which no collider may hold (the round-12 render: the thigh and waist bodies held the front piece's second to fourth
    rows 7-18 cm up and out from where they hang, from the first frame). A pinned particle ignores colliders and needs
    no room itself."""
    pins = [j for j, m in enumerate(max_distance) if m < KINEMATIC_CM]
    return sorted(i for i, m in enumerate(max_distance) if m >= KINEMATIC_CM and pins
                  and min(math.dist(lay['local'][i], lay['local'][j]) for j in pins) <= band_cm)


def attach_path(samples, asset, profile, bone, ref_tm, pelvis='pelvis', band_cm=ROOM_BAND_CM):
    """The rows hung from the pinned ones (room_particles) as `bone` sees them over a take, in the reference
    pose: each frame's skinned positions moved into the bone's frame, then placed by its reference transform (ref_tm:
    [x, y, z, qx, qy, qz, qw], component space). A collider on that bone must leave these points room
    (collider_autofit.skin_bodies); [] without particles."""
    lay = layout(samples, asset, profile, pelvis)
    if lay is None:
        return []
    first = next(_asset(s, asset) for s in samples if _asset(s, asset))
    ids = room_particles(lay, current_paint(asset, first['max_distance'], profile), band_cm)
    out = []
    for s in samples:
        a = _asset(s, asset)
        tm = (s.get('tm') or {}).get(bone)
        if not a or not tm:
            continue
        pts = _points(a['xyz'])
        for p in local([pts[i] for i in ids], tm):
            r = _qrot(ref_tm[3:], p)
            out.append([r[0] + ref_tm[0], r[1] + ref_tm[1], r[2] + ref_tm[2]])
    return out


def plan_attach(lay, max_distance):
    """{particle: {'before', 'after': 0.0}} for each attach-line particle not kinematic now (painted kinematic, so
    tethers anchor on it and no collider moves it)."""
    return {i: {'before': max_distance[i], 'after': 0.0} for i in lay['attach'] if max_distance[i] >= KINEMATIC_CM}


def _depth(p, shape):
    import cloth_rest
    return cloth_rest.depth(p, shape)


def report(samples, bodies, profile, thickness_cm=1.0, bone='pelvis'):
    """{asset: {'attach': {...}, 'panels': [{...}]}} over samples carrying particles (see the module doc); an asset
    whose samples have no sim_xyz reports its attach clearance only, with 'sim': False."""
    import hit_reaction_core as core
    names = sorted({a['name'] for s in samples for a in (s.get('cloth_state') or {}).get('assets') or []
                    if a.get('xyz')})
    out = {}
    for name in names:
        lay = layout(samples, name, profile, bone)
        if lay is None:
            continue
        att = lay['attach']
        rows = [(s, _asset(s, name)) for s in samples]
        rows = [(s, a) for s, a in rows if a and bone in s['tm']]
        has_sim = any(a.get('sim_xyz') for _s, a in rows)
        slide, clear, inside, bodies_hit, shapes_by_k = [], [], 0, {}, {}
        for s, a in rows:
            sk = _points(a['xyz'])
            shapes = [(b['bone'], sh) for b in bodies for sh in core.body_tapered(b, s['tm'])]
            shapes_by_k[s['k']] = shapes
            for i in att:
                d, who = max(((_depth(sk[i], sh), b) for b, sh in shapes), default=(-math.inf, None))
                if d > -math.inf:
                    clear.append(-d)
                    if d + thickness_cm > 0.0:
                        inside += 1
                        bodies_hit[who] = bodies_hit.get(who, 0) + 1
            if a.get('sim_xyz'):
                sim = _points(a['sim_xyz'])
                slide.append(max((math.dist(sim[i], sk[i]) for i in att), default=0.0))
        row = {'attach': {'particles': att, 'sim': has_sim, 'slide_cm': _stats(slide), 'clear_cm': _stats(clear),
                          'inside_frames': inside, 'inside_by_body': bodies_hit},
               'panels': []}
        if has_sim:
            for comp in lay['panels']:
                got = hang(rows, comp, set(att), lay, shapes_by_k, thickness_cm, bone)
                if got:
                    row['panels'].append(got)
        out[name] = row
    return out


def outward_local(lay, comp):
    """The piece's outward direction in the bone's frame: from the bone to the piece's rest mean, square to `up`
    (away from the body: a front panel's forward, a back panel's backward), or None for a panel hung on the axis."""
    up = lay['up']
    n = math.sqrt(_dot(up, up))
    up = [c / n for c in up]
    m = _mean([lay['local'][i] for i in comp])
    h = _dot(m, up)
    d = [m[k] - h * up[k] for k in range(3)]
    n = math.sqrt(_dot(d, d))
    return [c / n for c in d] if n > 1e-6 else None


def _outward(tm, out_local):
    """A panel's outward direction this frame, horizontal (component space), from its bone's rotation."""
    v = _qrot(tm[3:], out_local)
    n = math.hypot(v[0], v[1])
    return [v[0] / n, v[1] / n, 0.0] if n > 1e-6 else None


ROW_GAP_CM = 1.5         # particles of a piece within this of each other's rest height are one row


def rest_rows(lay, comp):
    """A piece's particles in rows by rest height along `up`, top first ([[index, ...]])."""
    up = lay['up']
    order = sorted(comp, key=lambda i: -_dot(lay['local'][i], up))
    out = []
    for i in order:
        if out and _dot(lay['local'][out[-1][0]], up) - _dot(lay['local'][i], up) <= ROW_GAP_CM:
            out[-1].append(i)
        else:
            out.append([i])
    return out


def hang(rows, comp, att, lay, shapes_by_k=None, thickness_cm=1.0, bone='pelvis'):
    """One panel's hang against a pendulum of its length (see the module doc), or None for a panel with no attach
    particle or too few frames. shapes_by_k: {frame: [(bone, tapered shape)]}, the cloth bodies posed, for contact."""
    top = [i for i in comp if i in att]
    if not top:
        return None
    up = lay['up']
    order = sorted(comp, key=lambda i: _dot(lay['local'][i], up))
    free = order[:max(1, int(math.ceil(FREE_SHARE * len(comp))))]
    length = math.dist(_mean([lay['local'][i] for i in top]), _mean([lay['local'][i] for i in free]))
    out_local = outward_local(lay, comp)
    prows = rest_rows(lay, comp)
    seq, touch, below, bend = [], {}, [], []
    for s, a in rows:
        if not a.get('sim_xyz'):
            continue
        sk, sim = _points(a['xyz']), _points(a['sim_xyz'])
        A = _mean([sk[i] for i in top])
        F = _mean([sim[i] for i in free])
        Fs = _mean([sk[i] for i in free])
        tm = (s.get('tm') or {}).get(bone)
        o = _outward(tm, out_local) if tm and out_local else None
        seq.append((s['k'], s.get('dt') or 1.0 / 30.0, A, _sub(F, A), _sub(Fs, A), o))
        shapes = (shapes_by_k or {}).get(s['k']) or []
        hit = {i for i in comp if a['max_distance'][i] >= KINEMATIC_CM
               and any(_depth(sim[i], sh) > -(thickness_cm + CONTACT_CM) for _b, sh in shapes)}
        touch[s['k']] = sorted({b for i in hit for b, sh in shapes if _depth(sim[i], sh) > -(thickness_cm + CONTACT_CM)})
        # the sheet below the lowest row a body holds: gravity alone hangs it straight down; a plank keeps the angle
        # the support gave it (bend ~ 0), a cloth folds over the support and hangs down from it (bend ~ the angle above)
        low = max((r for r, ids in enumerate(prows) if hit & set(ids)), default=None)
        if o and low is not None and low < len(prows) - 2:
            C = _mean([sim[i] for i in prows[low]])
            dn, upper = _sub(F, C), _sub(C, A)
            b_deg = math.degrees(math.atan2(_dot(dn, o), max(-dn[2], 1e-6)))
            below.append(b_deg)
            bend.append(math.degrees(math.atan2(_dot(upper, o), max(-upper[2], 1e-6))) - b_deg)
    if len(seq) < 3:
        return None
    lift, lean, rest_lean, pend, excess, act_x, exp_x = [], [], [], [], [], [], []
    on, off, speed, by_body, out_lean, out_rest = [], [], [], {}, [], []
    for (k0, d0, a0, h0, r0, _o0), (k1, dt, a1, h, r, o), (k2, dt2, a2, _h2, _r2, _o2) in zip(seq, seq[1:], seq[2:]):
        if k1 - k0 != 1 or k2 - k1 != 1:
            continue
        if o:
            # signed: + away from the body along the piece's own outward (a front panel forward, a back one backward)
            out_lean.append(math.degrees(math.atan2(_dot(h, o), max(-h[2], 1e-6))))
            out_rest.append(math.degrees(math.atan2(_dot(r, o), max(-r[2], 1e-6))))
        acc = [((a2[j] - a1[j]) / dt2 - (a1[j] - a0[j]) / dt) / ((dt + dt2) / 2.0) for j in range(3)]
        horiz = math.hypot(h[0], h[1])
        drop = -h[2]
        lift.append(math.sqrt(max(0.0, length * length - horiz * horiz)) - drop)
        (on if touch.get(k1) else off).append(lift[-1])
        for b in touch.get(k1) or ():
            by_body[b] = by_body.get(b, 0) + 1
        # the free end's own motion: its offset from its skinned spot, frame to frame
        speed.append(math.dist(_sub(h, r), _sub(h0, r0)) / dt)
        lean.append(math.degrees(math.atan2(horiz, max(drop, 1e-6))))
        rest_lean.append(math.degrees(math.atan2(math.hypot(r[0], r[1]), max(-r[2], 1e-6))))
        # the pendulum's quasi-static direction: along gravity less the attach line's acceleration
        gz = GRAVITY_CM_S2 + acc[2]
        e = [-acc[0], -acc[1], -gz]
        pend.append(math.degrees(math.atan2(math.hypot(e[0], e[1]), max(gz, 1e-6))))
        hn, en = math.sqrt(_dot(h, h)), math.sqrt(_dot(e, e))
        if hn > 1e-6 and en > 1e-6:
            c = max(-1.0, min(1.0, _dot(h, e) / (hn * en)))
            excess.append(math.degrees(math.acos(c)))
        act_x.append((h[0] / hn, h[1] / hn) if hn > 1e-6 else (0.0, 0.0))
        exp_x.append((e[0] / en, e[1] / en) if en > 1e-6 else (0.0, 0.0))
    if not lift:
        return None
    dt = sum(row[1] for row in seq) / len(seq)
    return {'particles': len(comp), 'attach': len(top), 'free': len(free), 'length_cm': round(length, 2),
            'lift_cm': _stats(lift), 'lift_free_cm': _stats(off), 'lift_contact_cm': _stats(on),
            'contact_frames': len(on), 'free_frames': len(off), 'contact_by_body': by_body, 'free_speed_cm_s': _stats(speed),
            'lean_deg': _stats(lean), 'rest_lean_deg': _stats(rest_lean),
            'out_deg': _stats(out_lean), 'out_rest_deg': _stats(out_rest),
            'below_deg': _stats(below), 'bend_deg': _stats(bend), 'below_frames': len(below),
            'pendulum_deg': _stats(pend), 'excess_deg': _stats(excess), 'lag_ms': _lag(act_x, exp_x, dt)}


def _lag(act, exp, dt):
    """The delay (ms, >= 0) at which the hang's horizontal lean best follows the pendulum's, or None."""
    best = None
    for s in range(0, min(LAG_MAX_FRAMES, len(act) - 3) + 1):
        pairs = list(zip(exp[:len(exp) - s], act[s:]))
        if len(pairs) < 3:
            break
        score = sum(e[0] * a[0] + e[1] * a[1] for e, a in pairs) / len(pairs)
        if best is None or score > best[0]:
            best = (score, s)
    return round(best[1] * dt * 1000.0) if best else None


def format_report(name, rep):
    """Text lines of report for one body."""
    lines = []
    for asset, r in sorted(rep.items()):
        a = r['attach']
        sl = a['slide_cm']
        cl = a['clear_cm']
        lines.append('%s cloth %s attach line (%d particles): off its skinned spot %s; outside the nearest cloth '
                     'collision body min %s cm (mean %s), inside it plus the thickness on %d particle-frames %s' % (
                         name, asset, len(a['particles']),
                         'max %.2f cm (mean %.2f)' % (sl['max'], sl['mean']) if sl else 'UNMEASURED (no sim_xyz)',
                         cl['min'] if cl else None, cl['mean'] if cl else None, a['inside_frames'],
                         a['inside_by_body']))
        for i, p in enumerate(r['panels']):
            lf, lc, sp = p['lift_free_cm'] or {}, p['lift_contact_cm'] or {}, p['free_speed_cm_s'] or {}
            od, orr = p.get('out_deg') or {}, p.get('out_rest_deg') or {}
            lines.append('%s cloth %s panel %d (%d particles, %d attached, %.1f cm long): free end lift over a straight '
                         'hang (the piece bent or folded) mean %s max %s cm; touching no body on %d frames: mean %s max '
                         '%s cm; on a body on %d frames %s: mean %s cm; free end moving %s cm/s mean against its '
                         'skinned spot; lean %s deg mean (rest %s), away from the body %s deg mean / %s max (skinned '
                         '%s), below its lowest contact %s deg away mean (bent %s deg there, %d frames), pendulum %s '
                         'deg mean, off the pendulum %s deg mean / %s max, lag %s ms' % (
                             name, asset, i, p['particles'], p['attach'], p['length_cm'], p['lift_cm']['mean'],
                             p['lift_cm']['max'], p['free_frames'], lf.get('mean'), lf.get('max'), p['contact_frames'], p['contact_by_body'], lc.get('mean'),
                             sp.get('mean'), p['lean_deg']['mean'], p['rest_lean_deg']['mean'], od.get('mean'),
                             od.get('max'), orr.get('mean'), (p.get('below_deg') or {}).get('mean'),
                             (p.get('bend_deg') or {}).get('mean'), p.get('below_frames', 0),
                             p['pendulum_deg']['mean'], p['excess_deg']['mean'] if p['excess_deg'] else None,
                             p['excess_deg']['max'] if p['excess_deg'] else None, p['lag_ms']))
    return lines
