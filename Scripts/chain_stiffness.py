"""Whether a hanging strip reads as stiff, as numbers: per strip of a rigid hub (dyn_behaviours.hub_attachments 'paths'),
the simulated pose (the review's ON samples) against the bake alone (OFF, the _nodyn samples) at the same frames.

Pure Python over the review driver's per-frame component-space bone transforms (mocap_review_dynamics). A strip is its
path of bones from the attachment it hangs from down to its leaf, plus the leaf's collider tail end. What a viewer
calls stiff is a strip that moves as a rigid rod and stops dead; the swing angle from the bake alone (swing_report)
does not tell that apart, so each strip reports:

- bend_deg: per joint between two segments, how far the simulated bend departs from the bake's (mean, max): the angle
  between the lower segment's directions once the upper segments are aligned, so a bend reversed through the joint
  (+30 to -30 deg) reads 60. A rod reads near 0.
- swing_deg: the attachment -> end direction against straight down, split fore-aft and side to side in the body's
  frame (lateral thigh_l -> thigh_r, as cloth_motion): its spread (sd) simulated and baked; max_from_down: the largest
  angle of any segment from straight down.
- lag: the shift (frames, ms) at which the simulated fore-aft swing best matches the bake's, and the match at no
  shift, over pairs of frames that both exist (never a compressed series). A strip that copies the body reads lag 0
  and a match near 1; one that hangs and follows through lags.
- deviation_hz: the dominant rate and amplitude of the simulated swing less the baked one (a DFT over the longest run
  of consecutive frames).
- end_speed_ratio: the end's speed about its attachment, simulated over baked (follow-through moves the end more).
- hard_stops: frames on which the end, moving about its attachment, loses more than HARD_STOP_G g of speed along its
  own direction of travel in one frame: a swing turned back by a limit or a leg. Turning at speed (centripetal) is
  not a stop.
- above_attachment: frames on which a simulated point of the strip is higher than its attachment (component Z): the
  strip folded up over its belt.
- off_bake_deg: per segment, the recorded pose's angle from the bake's direction (mean) and the frames it is within
  LIMIT_NEAR_DEG of, and beyond, the rig's angle limit, which compares the same two directions
  (RigParticleSimulation.cpp:261-344). This is where the strip WAS on the sampled frames, not how often the solver's
  limit acted. The limit is the one the producing rig was built with (rig settings recorded in the review's
  samples, mocap_review.rig_settings); None when no limit, or no record.
- contact: frames on which a simulated point (not the attachment) is within CONTACT_CM of a collider its chain
  respects, the particle radius included: per collider, and the total; colliders whose owner bone was not sampled
  are listed as unchecked, never counted clear.
"""
import math

HARD_STOP_G = 3.0
LIMIT_NEAR_DEG = 2.0
CONTACT_CM = 1.0
LAGS = range(-3, 13)
WRAP_CM = 50.0           # a pelvis step longer than this between two frames is the clip wrapping (cloth_motion)
G_CM_S2 = 981.0


def _sub(a, b):
    return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def _norm(a):
    return math.sqrt(_dot(a, a))


def _unit(a):
    n = _norm(a)
    return [x / n for x in a] if n > 1e-9 else None


def _angle(a, b):
    na, nb = _norm(a), _norm(b)
    if na < 1e-9 or nb < 1e-9:
        return 0.0
    return math.degrees(math.acos(max(-1.0, min(1.0, _dot(a, b) / (na * nb)))))


def _qrot(q, v):
    u, w = q[:3], q[3]
    c = _cross(u, v)
    c2 = _cross(u, c)
    return [v[i] + 2.0 * (w * c[i] + c2[i]) for i in range(3)]


def _align(v, frm, to):
    """v rotated by the shortest rotation that takes direction frm onto direction to (Rodrigues)."""
    a, b = _unit(frm), _unit(to)
    if a is None or b is None:
        return v
    axis = _cross(a, b)
    s, c = _norm(axis), _dot(a, b)
    if s < 1e-9:
        if c > 0:
            return v
        # half turn about any axis normal to a
        perp = _unit(_cross(a, [1.0, 0.0, 0.0])) or _unit(_cross(a, [0.0, 1.0, 0.0]))
        return [2.0 * _dot(v, perp) * perp[i] - v[i] for i in range(3)]
    k = [x / s for x in axis]
    kv = _cross(k, v)
    kd = _dot(k, v)
    return [v[i] * c + kv[i] * s + k[i] * kd * (1.0 - c) for i in range(3)]


def bend_change(p, q, j):
    """At joint j + 1 of a strip: the angle (deg) between the simulated lower segment and the baked one once the
    simulated upper segment is turned onto the baked upper segment (signed bends compare: +30 against -30 is 60)."""
    up_p, lo_p = _sub(p[j + 1], p[j]), _sub(p[j + 2], p[j + 1])
    up_q, lo_q = _sub(q[j + 1], q[j]), _sub(q[j + 2], q[j + 1])
    return _angle(_align(lo_p, up_p, up_q), lo_q)


def points(tm, path, tail_local):
    """The strip's points in one frame: its path bones, then the leaf's tail end (when it has one). None when a bone
    is not recorded."""
    if any(b not in tm for b in path):
        return None
    out = [tm[b][:3] for b in path]
    if tail_local is not None:
        leaf = tm[path[-1]]
        out.append([leaf[i] + _qrot(leaf[3:], tail_local)[i] for i in range(3)])
    return out


def _axes(tm):
    """(forward, lateral) of the body in one frame, flattened: lateral thigh_l -> thigh_r, forward its facing."""
    l, r = tm.get('thigh_l'), tm.get('thigh_r')
    if not l or not r:
        return None
    lat = [r[0] - l[0], r[1] - l[1], 0.0]
    n = math.hypot(lat[0], lat[1])
    if n < 1e-9:
        return None
    lat = [lat[0] / n, lat[1] / n, 0.0]
    return [lat[1], -lat[0], 0.0], lat


def _swing(v, ax):
    fwd, lat = ax
    return math.degrees(math.atan2(_dot(v, fwd), -v[2])), math.degrees(math.atan2(_dot(v, lat), -v[2]))


def _sd(xs):
    m = sum(xs) / len(xs)
    return math.sqrt(sum((x - m) ** 2 for x in xs) / len(xs))


def correlation(a, b, lag):
    """Pearson correlation of a[k] with b[k - lag] over the frames k where both exist (a, b: {frame: value}; a lags b
    by `lag` when positive); 0 with fewer than 3 pairs or when either side does not vary."""
    pairs = [(a[k], b[k - lag]) for k in sorted(a) if k - lag in b]
    if len(pairs) < 3:
        return 0.0
    xa, xb = [p[0] for p in pairs], [p[1] for p in pairs]
    ma, mb = sum(xa) / len(xa), sum(xb) / len(xb)
    sa = math.sqrt(sum((x - ma) ** 2 for x in xa))
    sb = math.sqrt(sum((x - mb) ** 2 for x in xb))
    if sa < 1e-9 or sb < 1e-9:
        return 0.0
    return sum((x - ma) * (y - mb) for x, y in pairs) / (sa * sb)


def longest_run(series):
    """The values of {frame: value} over its longest run of consecutive frames, in order."""
    best, cur, prev = [], [], None
    for k in sorted(series):
        cur = cur + [series[k]] if prev is not None and k == prev + 1 else [series[k]]
        prev = k
        if len(cur) > len(best):
            best = cur
    return best


def dominant(xs, dt):
    """(Hz, amplitude) of the strongest DFT bin of an evenly sampled series less its mean (the Nyquist bin of an even
    count is not doubled); (None, 0) for too short a series."""
    n = len(xs)
    if n < 4:
        return None, 0.0
    m = sum(xs) / n
    best = (None, 0.0)
    for k in range(1, n // 2 + 1):
        re = sum((xs[i] - m) * math.cos(2 * math.pi * k * i / n) for i in range(n))
        im = sum((xs[i] - m) * math.sin(2 * math.pi * k * i / n) for i in range(n))
        a = (1.0 if 2 * k == n else 2.0) * math.hypot(re, im) / n
        if a > best[1]:
            best = (k / (n * dt), a)
    return best


def strip(on, off_by, path, tail_local, limit, shapes, radius, dt):
    """The measures of one strip (module doc) over the ON frames that have an OFF frame; None with fewer than 4."""
    import collider_autofit as af
    rows = []
    for s in on:
        o = off_by.get(s['k'])
        if o is None:
            continue
        p, q, ax = points(s['tm'], path, tail_local), points(o['tm'], path, tail_local), _axes(s['tm'])
        if p is None or q is None or ax is None:
            continue
        rows.append((s, p, q, ax))
    if len(rows) < 4:
        return None
    n_seg = len(rows[0][1]) - 1
    bend = [[] for _ in range(n_seg - 1)]
    dev = [[] for _ in range(n_seg)]
    fo, fb, so, sb = {}, {}, [], []
    touch, unchecked, contact, above, from_down = {}, set(), 0, 0, 0.0
    for s, p, q, ax in rows:
        for j in range(n_seg - 1):
            bend[j].append(bend_change(p, q, j))
        for j in range(n_seg):
            dev[j].append(_angle(_sub(p[j + 1], p[j]), _sub(q[j + 1], q[j])))
            from_down = max(from_down, _angle(_sub(p[j + 1], p[j]), [0.0, 0.0, -1.0]))
        a, b = _swing(_sub(p[-1], p[0]), ax)
        fo[s['k']] = a
        so.append(b)
        a, b = _swing(_sub(q[-1], q[0]), ax)
        fb[s['k']] = a
        sb.append(b)
        above += any(pt[2] > p[0][2] for pt in p[1:])
        hit = False
        for sh in shapes:
            if sh['owner'] not in s['tm']:
                unchecked.add(sh['name'])
                continue
            if any(af.posed_distance(pt, sh, s['tm'][sh['owner']]) - radius < CONTACT_CM for pt in p[1:]):
                touch[sh['name']] = touch.get(sh['name'], 0) + 1
                hit = True
        contact += hit
    # the end about its attachment, frame to frame (consecutive frames only, never across the clip's wrap)
    v_on, v_off, stops = [], [], 0
    prev = None
    for i in range(1, len(rows)):
        (s0, p0, q0, _a0), (s1, p1, q1, _a1) = rows[i - 1], rows[i]
        pel0, pel1 = s0['tm'].get('pelvis'), s1['tm'].get('pelvis')
        if s1['k'] != s0['k'] + 1 or (pel0 and pel1 and math.hypot(pel1[0] - pel0[0], pel1[1] - pel0[1]) > WRAP_CM):
            prev = None
            continue
        v = [x / dt for x in _sub(_sub(p1[-1], p1[0]), _sub(p0[-1], p0[0]))]
        v_on.append(_norm(v))
        v_off.append(_norm(_sub(_sub(q1[-1], q1[0]), _sub(q0[-1], q0[0]))) / dt)
        if prev is not None:
            d = _unit(prev)
            # speed lost along the previous direction of travel; a turn at constant speed loses little
            if d is not None and (_norm(prev) - _dot(v, d)) / dt > HARD_STOP_G * G_CM_S2:
                stops += 1
        prev = v
    rms = (lambda xs: math.sqrt(sum(x * x for x in xs) / len(xs)) if xs else 0.0)
    lags = {L: correlation(fo, fb, L) for L in LAGS}
    best = max(lags, key=lambda L: (lags[L], -abs(L)))
    hz, amp = dominant(longest_run({k: fo[k] - fb[k] for k in fo}), dt)
    out = {
        'frames': len(rows),
        'bend_deg': [{'mean': round(sum(b) / len(b), 1), 'max': round(max(b), 1)} for b in bend],
        'swing_deg': {'fore_sd': round(_sd(list(fo.values())), 1), 'side_sd': round(_sd(so), 1),
                      'bake_fore_sd': round(_sd(list(fb.values())), 1), 'bake_side_sd': round(_sd(sb), 1),
                      'max_from_down': round(from_down, 1)},
        'lag': {'frames': best, 'ms': round(best * dt * 1000.0), 'match': round(lags[best], 2),
                'match_at_0': round(lags[0], 2)},
        'deviation_hz': {'hz': round(hz, 2) if hz else None, 'amp_deg': round(amp, 1)},
        'end_speed_ratio': round(rms(v_on) / rms(v_off), 2) if rms(v_off) > 1e-6 else None,
        'hard_stops': stops,
        'above_attachment': above,
        'contact': {'frames': contact, 'by_collider': dict(sorted(touch.items())), 'unchecked': sorted(unchecked)},
        'off_bake_deg': {'mean': [round(sum(d) / len(d), 1) for d in dev], 'limit': limit,
                         'near_limit': [sum(1 for x in d if x >= limit - LIMIT_NEAR_DEG) for d in dev] if limit else None,
                         'past_limit': [sum(1 for x in d if x > limit) for d in dev] if limit else None},
    }
    return out


def report(on, off, profile, paths, settings=None, dt=None):
    """{leaf bone: strip measures} for every strip of a rigid hub (paths: dyn_behaviours.hub_attachments 'paths',
    a leaf whose path is a single bone, a pack on the belt, is left out); {} without OFF samples or paths.
    settings: the producing rig's settings per chain root (mocap_review.rig_settings: {'native': {...}}); without
    them no angle limit is compared."""
    if not off or not paths:
        return {}
    off_by = {s['k']: s for s in off}
    if dt is None:
        dts = [s['dt'] for s in on if s.get('dt')]
        dt = sum(dts) / len(dts) if dts else 1.0 / 30.0
    col = (profile.get('colliders') or {})
    shapes = {s['name']: s for s in col.get('shapes', []) if 'local' in s}
    out = {}
    for root, spec in sorted((col.get('chains') or {}).items()):
        native = (((settings or {}).get(root) or {}).get('native')) or {}
        limit = native.get('AngleLimit') if (native.get('AngleLimitStrength') or 0.0) > 0.0 else None
        mine = [shapes[n] for n in spec.get('collides_with', []) if n in shapes]
        for t in spec.get('tails', []):
            path = paths.get(t['bone'])
            if not path or len(path) < 2:
                continue
            r = strip(on, off_by, path, t.get('local'), limit, mine, spec.get('particle_radius_cm', 0.0), dt)
            if r is not None:
                out[t['bone']] = r
    return out


def format_report(name, rep):
    """One line per strip."""
    lines = []
    for leaf, r in sorted(rep.items()):
        ob = r['off_bake_deg']
        lim_text = ('recorded pose off the bake by >= limit - %s deg %s, > limit %s of %d frames per segment (limit %s '
                    'deg, as built)' % (LIMIT_NEAR_DEG, ob['near_limit'], ob['past_limit'], r['frames'], ob['limit'])
                    if ob['limit'] else 'no angle limit recorded')
        sw, lag, dv, c = r['swing_deg'], r['lag'], r['deviation_hz'], r['contact']
        top = sorted(c['by_collider'].items(), key=lambda kv: -kv[1])[:3]
        lines.append(
            '%s strip %s: bend vs bake %s deg; swing sd fore %s / side %s deg (bake %s / %s), max %s deg from down; '
            '%d frames above its attachment; lag %d frames (%d ms, match %.2f, %.2f at 0); deviation %s Hz at %s deg; '
            'end speed x%s of the bake; hard stops %d; contact %d of %d frames (%s)%s; off the bake %s deg mean per '
            'segment; %s' % (
                name, leaf, ', '.join('%s mean / %s max' % (b['mean'], b['max']) for b in r['bend_deg']),
                sw['fore_sd'], sw['side_sd'], sw['bake_fore_sd'], sw['bake_side_sd'], sw['max_from_down'],
                r['above_attachment'], lag['frames'], lag['ms'], lag['match'], lag['match_at_0'], dv['hz'],
                dv['amp_deg'], r['end_speed_ratio'], r['hard_stops'], c['frames'], r['frames'],
                ', '.join('%s %d' % kv for kv in top) or 'none',
                ('; unchecked %s' % ', '.join(c['unchecked'])) if c['unchecked'] else '', ob['mean'], lim_text))
    return lines
