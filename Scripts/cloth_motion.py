"""How a body's garments move on a review take, as numbers: drag lean, garments pulled between the legs, jiggle.

Pure Python over the review driver's per-frame samples (mocap_review_dynamics): each sample carries the component-space
bone transforms ('tm'), the world step ('dt'), and for a body with mesh cloth the hem of each cloth section
('cloth_motion', UHeroDynamicsTools.ClothSectionMotion: the hem's mean final and mean skinned position). A chain
(the Dynamics rig's strips) is read from its tail bones against the same frame of the bake alone (the _nodyn render).

Axes, per frame, from the body itself: forward is the pelvis's travel over the take (component space: the review keeps
the actor still and the clip carries the travel), lateral is thigh_l -> thigh_r flattened, and the mid-plane is the
plane through the thighs' midpoint normal to lateral.

- trail_cm: how far the cloth sits BEHIND where it is skinned (or where the bake holds it), along forward. A drag that
  is too strong reads as a steady positive trail on a slow walk; lean_deg turns it into an angle over the hang (pelvis
  height above the hem).
- inward_cm: how much nearer the mid-plane the cloth is than its reference (crossed: on the other side of it): a garment
  pulled between the legs reads as a large inward on many frames.
- jiggle: the trail/lateral motion less its own 5-frame running mean (what is left is the wobble): RMS (cm) and the
  dominant rate from zero crossings (Hz). Stiff and jiggly reads as a high rate with a small, persistent RMS.
"""
import math

SMOOTH = 5               # frames of the running mean the jiggle is taken against
MIN_SPEED_CM_S = 20.0    # below this the take does not travel, and trail has no direction
CENTRED_SHARE = 4        # a panel whose skinned hem straddles the mid-plane on 1 in 4 frames or more is centred


def _sub(a, b):
    return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _unit_flat(v):
    n = math.hypot(v[0], v[1])
    return [v[0] / n, v[1] / n, 0.0] if n > 1e-9 else None


WRAP_CM = 50.0           # a pelvis step longer than this between two frames is the clip wrapping, not travel


def axes(samples):
    """(forward unit or None, speed cm/s) from the pelvis's component-space travel, summed frame to frame; a step
    longer than WRAP_CM (the clip's wrap back to its start) is left out."""
    rows = [s for s in samples if 'pelvis' in s.get('tm', {})]
    d, span = [0.0, 0.0, 0.0], 0.0
    for a, b in zip(rows, rows[1:]):
        step = _sub(b['tm']['pelvis'][:3], a['tm']['pelvis'][:3])
        if math.hypot(step[0], step[1]) > WRAP_CM:
            continue
        d = [d[i] + step[i] for i in range(3)]
        span += b.get('dt') or 1.0 / 30.0
    if span <= 0:
        return None, 0.0
    speed = math.hypot(d[0], d[1]) / span
    return (_unit_flat(d) if speed >= MIN_SPEED_CM_S else None), speed


def _frame(tm):
    """(mid-plane point, lateral unit) of one frame, or None without both thighs."""
    l, r = tm.get('thigh_l'), tm.get('thigh_r')
    if not l or not r:
        return None
    lat = _unit_flat(_sub(r[:3], l[:3]))
    return ([(l[i] + r[i]) / 2.0 for i in range(3)], lat) if lat else None


def _inward(point, ref, mid, lat):
    """(inward cm, crossed): how much nearer the mid-plane `point` is than `ref`; crossed when on the other side."""
    p, q = _dot(_sub(point, mid), lat), _dot(_sub(ref, mid), lat)
    side = 1.0 if q >= 0 else -1.0
    return abs(q) - p * side, p * side < 0.0


def jiggle(series, dt):
    """{'rms_cm', 'hz'} of a per-frame series less its running mean, or None for too short a series."""
    n = len(series)
    if n < 2 * SMOOTH or dt <= 0:
        return None
    h = SMOOTH // 2
    resid = []
    for i in range(h, n - h):
        resid.append(series[i] - sum(series[i - h:i + h + 1]) / SMOOTH)
    rms = math.sqrt(sum(r * r for r in resid) / len(resid))
    crossings = sum(1 for a, b in zip(resid, resid[1:]) if (a < 0) != (b < 0))
    return {'rms_cm': round(rms, 3), 'hz': round(crossings / (2.0 * len(resid) * dt), 2)}


def _stats(xs):
    return {'mean': round(sum(xs) / len(xs), 2), 'max': round(max(xs), 2), 'min': round(min(xs), 2)} if xs else None


def _summary(trail, lean, inward, crossed, lateral, dt):
    out = {'frames': len(inward), 'trail_cm': _stats(trail), 'lean_deg': _stats(lean), 'inward_cm': _stats(inward),
           'crossed_frames': sum(crossed)}
    out['jiggle'] = {'trail': jiggle(trail, dt) if trail else None, 'lateral': jiggle(lateral, dt)}
    return out


def sections(samples):
    """Per mesh-cloth section (keyed by its render section): the hem's trail, lean, inward and jiggle against its
    skinned pose. {} for samples with no cloth_motion record."""
    fwd, _speed = axes(samples)
    dts = [s['dt'] for s in samples if s.get('dt')]
    dt = sum(dts) / len(dts) if dts else 1.0 / 30.0
    acc = {}
    for s in samples:
        fr = _frame(s.get('tm', {}))
        cm = s.get('cloth_motion') or {}
        if fr is None or not cm.get('ok'):
            continue
        mid, lat = fr
        pelvis = s['tm'].get('pelvis')
        for sec in cm.get('sections') or []:
            if 'hem_final' not in sec:
                continue
            a = acc.setdefault(str(sec['section']), {'asset': sec.get('asset'), 'trail': [], 'lean': [],
                                                     'inward': [], 'crossed': [], 'lateral': [], 'ahead': [],
                                                     'centred': []})
            hf, hs = sec['hem_final'], sec['hem_skinned']
            # a panel hung across the mid-plane (its skinned hem halves on both sides of it) crosses it by design:
            # what the viewer reads for it is whether its hem stays in front of the legs
            halves = [_dot(_sub(h['skinned'], mid), lat) for h in sec.get('hem_sides') or []]
            a['centred'].append(len(halves) == 2 and min(halves) < 0.0 < max(halves))
            # in front along the body's own facing (lateral x up: lateral runs thigh_l -> thigh_r), so a take that does
            # not travel (the Charleston) reads too
            knees = [s['tm'].get('calf_l'), s['tm'].get('calf_r')]
            if all(knees):
                knee_mid = [(knees[0][i] + knees[1][i]) / 2.0 for i in range(3)]
                a['ahead'].append(_dot(_sub(hf, knee_mid), [lat[1], -lat[0], 0.0]))
            d = _sub(hf, hs)
            if fwd:
                t = -_dot(d, fwd)
                a['trail'].append(t)
                hang = (pelvis[2] - hs[2]) if pelvis else 0.0
                a['lean'].append(math.degrees(math.atan2(t, hang)) if hang > 1.0 else 0.0)
            # per half of the hem when recorded (two halves drawn toward each other cancel in the whole hem's mean):
            # the half drawn in furthest, crossed when any half is across
            parts = [_inward(h['final'], h['skinned'], mid, lat) for h in sec.get('hem_sides') or []] \
                or [_inward(hf, hs, mid, lat)]
            a['inward'].append(max(p[0] for p in parts))
            a['crossed'].append(any(p[1] for p in parts))
            a['lateral'].append(_dot(d, lat))
    out = {}
    for k, v in acc.items():
        row = dict(_summary(v['trail'], v['lean'], v['inward'], v['crossed'], v['lateral'], dt), asset=v['asset'])
        # centred: the skinned hem straddles the mid-plane on at least 1 / CENTRED_SHARE of the frames (a dance that
        # crosses the legs moves the mid-plane off the flap on many frames: Grux's Charleston). ahead_cm: the hem's final mean in front of the
        # knees' midpoint along the body's facing (< 0: behind the legs); behind_legs_frames counts those
        row['centred'] = sum(v['centred']) * CENTRED_SHARE >= len(v['centred']) > 0
        row['ahead_cm'] = _stats(v['ahead'])
        row['behind_legs_frames'] = sum(1 for x in v['ahead'] if x < 0.0) if v['ahead'] else None
        out[k] = row
    return out


def chains(on, off, tips):
    """Per tip bone of the Dynamics chains: its trail, lean, inward and jiggle against the same frame of the bake alone
    (`off`, the _nodyn samples), the lean taken over the tip's hang below the pelvis. {} without OFF samples."""
    fwd, _speed = axes(on)
    off_by = {s['k']: s for s in off or []}
    dts = [s['dt'] for s in on if s.get('dt')]
    dt = sum(dts) / len(dts) if dts else 1.0 / 30.0
    out = {}
    for tip in tips:
        trail, lean, inward, crossed, lateral = [], [], [], [], []
        for s in on:
            o = off_by.get(s['k'])
            if o is None or tip not in s['tm'] or tip not in o['tm']:
                continue
            fr = _frame(s['tm'])
            if fr is None:
                continue
            mid, lat = fr
            p, q = s['tm'][tip][:3], o['tm'][tip][:3]
            d = _sub(p, q)
            if fwd:
                t = -_dot(d, fwd)
                trail.append(t)
                hang = s['tm']['pelvis'][2] - q[2] if 'pelvis' in s['tm'] else 0.0
                lean.append(math.degrees(math.atan2(t, hang)) if hang > 1.0 else 0.0)
            # the bake's tip judged against the bake's own mid-plane, the simulated one against this frame's
            ofr = _frame(o['tm']) or fr
            here = _dot(_sub(p, mid), lat)
            there = _dot(_sub(q, ofr[0]), ofr[1])
            side = 1.0 if there >= 0 else -1.0
            inward.append(abs(there) - here * side)
            crossed.append(here * side < 0.0)
            lateral.append(_dot(d, lat))
        if inward:
            out[tip] = _summary(trail, lean, inward, crossed, lateral, dt)
    return out


def chain_tips(profile):
    """The tip bones of a profile's Dynamics chains (their collider tails, else each chain's last bone)."""
    col = (profile.get('colliders') or {}).get('chains') or {}
    out = []
    for c in profile.get('chains', []):
        out += [t['bone'] for t in col.get(c['root'], {}).get('tails', [])] or [c['bones'][-1]]
    return out


def steps(samples):
    """The world steps the take was simulated with: {'frames', 'dt_min', 'dt_max', 'dt_mean', 'moved_cm'} (moved: how
    far the component itself travelled), or None for samples from a driver that did not record them."""
    dts = [s['dt'] for s in samples if s.get('dt') is not None]
    locs = [s['loc'] for s in samples if s.get('loc')]
    if not dts:
        return None
    return {'frames': len(dts), 'dt_min': min(dts), 'dt_max': max(dts), 'dt_mean': round(sum(dts) / len(dts), 6),
            'moved_cm': round(math.dist(locs[0], locs[-1]), 2) if len(locs) > 1 else 0.0}
