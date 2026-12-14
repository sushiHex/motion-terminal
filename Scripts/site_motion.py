"""The contract take's secondary motion, measured: how far the hero's cloth hem and its simulated chains (hair and the
rest of its dynamics parts) sit from where the animation alone puts them, per rendered frame, and the checks a take
must pass for its figure to show that motion. Pure Python (no `unreal`), read by site_contract_capture.py and unit-tested
(test_site_motion.py).

What the driver records per row (pie_site_contract_drive.py `_motion`), under 'dyn':
  'tips'      {part: [x, y, z]}  each dynamics part's tip on the simulated pawn, component space (cm)
  'tips_ref'  {part: [x, y, z]}  the same bone on the reference pawn: the same drive, no dynamics, its cloth blended out
  'ctrl_cm'   the largest distance between the two pawns' body bones (pelvis, spine, head, legs, hands): 0 when the
              comparison is fair (the two run one animation); a larger value means the reference does not stand for
              "the animation alone"
  'hem'       [{'asset', 'final', 'skinned'}]  each garment's hem, simulated and as skinned (HeroDynamicsTools
              ClothSectionMotion), component space
  'curves'    the dynamics rig's witnesses (MT_DynRigTick, MT_DynTeleport, MT_DynFrameSpeed, ...)
and with the heat take, 'heat': UHeroDynamicsTools.ApplyDisplacementHeat's reply ({'max_cm', 'cloth_rms_cm', ...}).

The numbers are displacement, not speed: cloth held off its animation stays measured while still (dyn_heat.py).
"""
import math

# What the heatmap shows, in plain words, for a caption (dyn_heat.py: the ON mesh tinted per vertex by its distance from
# the same animation without simulation).
HEAT_CAPTION = ('Colour shows how far each part of the mesh sits from where the animation alone would put it: the '
                'simulated cloth and hair against the same animation with no simulation. Untinted surfaces follow the '
                'animation; yellow is a few centimetres off it, red %d cm or more.')

# The floors a take's secondary motion must reach, per state; a state without floors is measured and reported only (an
# idle is meant to be quiet). Both how far the parts sit off their animation AND how fast that offset changes: a
# garment held a few centimetres off its skin but not moving would pass a distance floor alone. Set from the mocap
# review of Aurora walking at about 170 cm/s (captures/mocap/cmu07_r2_07_01_review_r34, its samples.json: dress hem
# 11.2 cm from its skinned pose on average, its halves 12.4; the hem offset changing at 50-67 cm/s; hair tips over a
# 6-7 cm range in the head's frame) at roughly a quarter: provisional until the first travelling take is measured. A run
# at 450 cm/s that reads below these is a stiff garment, which the first contract take was.
MOVING = {'hem_mean_cm': 3.0, 'hem_speed_cms': 15.0, 'tip_peak_cm': 2.0, 'tip_speed_cms': 10.0}
FLOORS = {
    'locomotion': MOVING,
    'action': MOVING,
    'airborne': {'hem_peak_cm': 3.0, 'hem_speed_cms': 15.0, 'tip_peak_cm': 2.0, 'tip_speed_cms': 10.0},
}
ISOLATION_CM = 1.0       # the two pawns' body bones may differ by this much at most (pie_dynamics_drive's ON/OFF rule)
ISOLATION_DEG = 1.0      # ... and turn apart by this much (a head turned differently moves the hair's roots)
STEP_SLACK_CM = 5.0      # a one-frame move of the pawn beyond its own speed plus this is a jump (the first take: 69 cm)
SPEED_TOL_CM = 1.0       # a grounded frame's horizontal travel may differ from the written speed's by this much


def _vec_sub(a, b):
    return [x - y for x, y in zip(a, b)]


def hem_offsets(row):
    """{key: [dx, dy, dz]} each garment hem's offset from its skinned pose on this row, or {} without hem data: the
    hem's mean ('<asset>') and each of its two halves ('<asset>#0', '<asset>#1', ClothSectionMotion hem_sides), since
    the halves swinging opposite ways cancel in the mean."""
    out = {}
    for h in (row.get('dyn') or {}).get('hem') or []:
        if h.get('final') and h.get('skinned'):
            out[h['asset']] = _vec_sub(h['final'], h['skinned'])
        for k, s in enumerate(h.get('sides') or []):
            if s.get('final') and s.get('skinned'):
                out['%s#%d' % (h['asset'], k)] = _vec_sub(s['final'], s['skinned'])
    return out


def hem_cm(row):
    """The largest garment hem offset on this row (cm), or None without hem data."""
    off = hem_offsets(row)
    return max(math.sqrt(sum(c * c for c in v)) for v in off.values()) if off else None


def tip_cm(row):
    """{part: cm} each dynamics part's tip distance from the reference pawn's (the animation alone), this row."""
    d = row.get('dyn') or {}
    tips, ref = d.get('tips') or {}, d.get('tips_ref') or {}
    return {k: math.dist(tips[k], ref[k]) for k in sorted(tips) if k in ref}


def _mean(v):
    return sum(v) / len(v) if v else None


def _tip_offsets(row):
    d = row.get('dyn') or {}
    tips, ref = d.get('tips') or {}, d.get('tips_ref') or {}
    return {k: _vec_sub(tips[k], ref[k]) for k in tips if k in ref}


def _rate(rows, fps, offsets):
    """Per consecutive pair of rows, the fastest change of any offset (cm/s): the part moving relative to its
    animation. A constant offset (a garment held off its skin but not moving) reads 0."""
    out = []
    for a, b in zip(rows, rows[1:]):
        oa, ob = offsets(a), offsets(b)
        keys = set(oa) & set(ob)
        if keys and b.get('out') is not None and a.get('out') is not None and b['out'] > a['out']:
            dt = (b['out'] - a['out']) / float(fps)
            out.append(max(math.dist(oa[k], ob[k]) for k in keys) / dt)
    return out


def _finite(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def missing(row, tips=None):
    """What this row lacks for a measurement (a list of reasons, [] when complete): the dyn block, each expected tip on
    both pawns (`tips`: the part ids the take was asked to record; the row's own when None), the body-bone
    comparison, finite values. Missing evidence is never read as zero motion."""
    d = row.get('dyn')
    if not d:
        return ['no dyn block']
    why = []
    want = sorted(tips if tips is not None else (d.get('tips') or {}))
    for side in ('tips', 'tips_ref'):
        got = d.get(side) or {}
        lost = [k for k in want if k not in got or not all(_finite(c) for c in got[k])]
        if lost:
            why.append('%s missing %s' % (side, lost[:3]))
    if not _finite(d.get('ctrl_cm')):
        why.append('no body-bone distance')
    return why


def pose_vector(row):
    """The frame's state as one list of numbers (cm), for choosing a loop on what the hero does rather than on pixels:
    the extent points (head, hands, feet, weapon ends) relative to the mesh's own position, then each hem's and each
    chain tip's offset from its animation. None for a row without extents."""
    ext, mw = row.get('extent'), row.get('mesh_w')
    if not ext or not mw:
        return None
    out = [c - o for k in sorted(ext) for c, o in zip(ext[k], mw)]
    hem, tips = hem_offsets(row), _tip_offsets(row)
    out += [c for k in sorted(hem) for c in hem[k]] + [c for k in sorted(tips) for c in tips[k]]
    return out


def summary(rows, fps, tips=None, hem_expected=False):
    """The motion over a clip's rows (in output order): {'frames', 'hem_mean_cm', 'hem_peak_cm' (the largest offset
    of a hem or a hem half from its skinned pose), 'hem_speed_cms' (how fast those offsets change: the garment moving
    on the body, 0 for a garment merely held off it), 'tip_peak_cm', 'tip_mean_cm', 'tip_part', 'tip_speed_cms' (the
    same for the chain tips against the reference), 'ctrl_peak_cm', 'ctrl_peak_deg' (the body bones of the two pawns
    apart), 'heat_peak_cm', 'heat_rms_mean_cm', 'teleports' (rig teleport flags raised), 'rig_stalled' (frames on
    which the rig's tick counter did not advance), 'pp_instances' (distinct post-process instances seen: more than one
    is a restarted simulation), 'incomplete' (rows lacking evidence, with the first reason)}; a key without data is
    None. tips: the part ids every row must carry; hem_expected: every row must carry hem data."""
    hem = [hem_cm(r) for r in rows]
    hem = [h for h in hem if h is not None]
    tips_cm = [tip_cm(r) for r in rows]
    peak, part = None, None
    for t in tips_cm:
        for k, v in t.items():
            if peak is None or v > peak:
                peak, part = v, k
    per_frame = [max(t.values()) for t in tips_cm if t]
    dyn = [r.get('dyn') or {} for r in rows]
    ctrl = [d['ctrl_cm'] for d in dyn if _finite(d.get('ctrl_cm'))]
    ctrl_deg = [d['ctrl_deg'] for d in dyn if _finite(d.get('ctrl_deg'))]
    heat = [r['heat'] for r in rows if (r.get('heat') or {}).get('ok')]
    rms = [h['cloth_rms_cm'] for h in heat if h.get('cloth_rms_cm') is not None]
    curves = [d.get('curves') or {} for d in dyn]
    tele = sum(1 for c in curves if c.get('MT_DynTeleport', 0.0) >= 1.0)
    ticks = [c.get('MT_DynRigTick') for c in curves]
    stalled = sum(1 for a, b in zip(ticks, ticks[1:]) if a is None or b is None or b < 0 or b <= a)
    insts = sorted({d['pp_instance'] for d in dyn if d.get('pp_instance')})
    incomplete = []
    for r in rows:
        why = missing(r, tips) + (['no hem data'] if hem_expected and hem_cm(r) is None else [])
        if why:
            incomplete.append((r.get('out'), why[0]))
    rnd = lambda v: None if v is None else round(v, 2)      # noqa: E731
    return {'frames': len(rows), 'hem_mean_cm': rnd(_mean(hem)), 'hem_peak_cm': rnd(max(hem) if hem else None),
            'hem_speed_cms': rnd(_mean(_rate(rows, fps, hem_offsets))), 'tip_peak_cm': rnd(peak),
            'tip_mean_cm': rnd(_mean(per_frame)), 'tip_part': part,
            'tip_speed_cms': rnd(_mean(_rate(rows, fps, _tip_offsets))),
            'ctrl_peak_cm': rnd(max(ctrl) if ctrl else None), 'ctrl_peak_deg': rnd(max(ctrl_deg) if ctrl_deg else None),
            'heat_peak_cm': rnd(max(h['max_cm'] for h in heat) if heat else None),
            'heat_rms_mean_cm': rnd(_mean(rms)), 'teleports': tele, 'rig_stalled': stalled,
            'pp_instances': len(insts), 'incomplete': len(incomplete),
            'incomplete_first': list(incomplete[0]) if incomplete else None}


def motion_problem(state, summ, dynamics=True, floors=FLOORS):
    """Why a state's clip does not show the hero's secondary motion (None when it does, or when the subject has no
    dynamics: the Template's own pawn). Fails a clip with no measurement, a reference that does not match the shown
    pawn, a rig teleport, or motion under the state's floor."""
    if not dynamics:
        return None
    if not summ or (summ.get('hem_mean_cm') is None and summ.get('tip_peak_cm') is None):
        return 'no secondary motion was recorded (no hem or chain tip data on the clip\'s rows)'
    if summ.get('incomplete'):
        return ('%d rows lack evidence (first: output %s, %s): missing data is not zero motion'
                % (summ['incomplete'], summ['incomplete_first'][0], summ['incomplete_first'][1]))
    if summ.get('ctrl_peak_cm') is None:
        return 'the reference pawn was not compared (no body-bone distance recorded)'
    if summ['ctrl_peak_cm'] > ISOLATION_CM or (summ.get('ctrl_peak_deg') or 0.0) > ISOLATION_DEG:
        return ('the reference pawn\'s body differs from the shown one by %.2f cm / %.2f deg (more than %.1f / %.1f): '
                'the measurement does not compare against the animation alone'
                % (summ['ctrl_peak_cm'], summ.get('ctrl_peak_deg') or 0.0, ISOLATION_CM, ISOLATION_DEG))
    if summ.get('teleports'):
        return 'the dynamics rig flagged a teleport on %d frames (its simulation restarted)' % summ['teleports']
    if summ.get('rig_stalled'):
        return 'the dynamics rig did not advance on %d frames (its tick counter stood still or was missing)' % (
            summ['rig_stalled'])
    if (summ.get('pp_instances') or 0) > 1:
        return ('the post-process instance was replaced during the clip (%d instances): its simulation restarted at '
                'the ABP\'s defaults' % summ['pp_instances'])
    low = []
    for key, floor in sorted((floors.get(state) or {}).items()):
        got = summ.get(key)
        if got is None or got < floor:
            low.append('%s %s < %.1f' % (key, 'n/a' if got is None else '%.2f' % got, floor))
    if low:
        return 'secondary motion below the floor: ' + ', '.join(low)
    return None


def step_problem(rows, fps, ground_of, launch_cm_s):
    """Why the pawn's travel over these rows is not the written one (None when it is). Per consecutive pair of output
    frames: horizontally it must cover the written ground speed (ground_of(t) cm/s, the frame's own or its neighbour's:
    the write lands one tick later) within SPEED_TOL_CM, so a pawn held back (root motion overriding the velocity, a
    collision) fails as well as one thrown forward; in all it may not move more than the larger of that speed and the
    launch, plus STEP_SLACK_CM (a teleport the simulations see as a jump: the first take's 69 cm at its launch)."""
    for a, b in zip(rows, rows[1:]):
        pa, pb = a.get('xy') and a.get('mesh_w'), b.get('xy') and b.get('mesh_w')
        if not (pa and pb) or a.get('out') is None or b.get('out') != a['out'] + 1:
            continue
        step = math.dist(pa[:3], pb[:3])
        flat = math.dist(pa[:2], pb[:2])
        lo, hi = sorted((ground_of(a.get('t')) / float(fps), ground_of(b.get('t')) / float(fps)))
        allow = max(hi, launch_cm_s / float(fps)) + STEP_SLACK_CM
        if step > allow:
            return 'the pawn moved %.1f cm in one frame at output %d (at most %.1f expected)' % (step, b['out'], allow)
        if not lo - SPEED_TOL_CM <= flat <= hi + SPEED_TOL_CM:
            return ('the pawn travelled %.2f cm in one frame at output %d where the written speed gives %.2f-%.2f: '
                    'something else moves it' % (flat, b['out'], lo, hi))
    return None


# --- the heatmap strip and the page's numbers --------------------------------------------------------------------------

# The heat take is a second render of the same schedule (the overlay changes what the frame shows, and the heat
# read waits for the cloth each frame): its hem and tip distances must match the plain take's frame for frame within
# this, or its overlay is not a picture of the plain clip's motion.
HEAT_AGREE_CM = 2.0


def agreement(plain, heat):
    """How the heat take's frames measure against the plain take's on the same output indices: {'frames' (indices
    both measured), 'worst_cm' (the largest per-frame difference of the hem or the largest tip distance), 'mean_cm'}."""
    by = {r['out']: r for r in plain if r.get('out') is not None}
    diffs = []
    for r in heat:
        p = by.get(r.get('out'))
        if p is None:
            continue
        pairs = [(hem_cm(p), hem_cm(r))]
        tp, th = tip_cm(p), tip_cm(r)
        pairs.append((max(tp.values()) if tp else None, max(th.values()) if th else None))
        pairs = [(a, b) for a, b in pairs if a is not None and b is not None]
        if pairs:
            diffs.append(max(abs(a - b) for a, b in pairs))
    return {'frames': len(diffs), 'worst_cm': round(max(diffs), 3) if diffs else None,
            'mean_cm': round(_mean(diffs), 3) if diffs else None}

STRIP_ROWS = (('hem_cm', 'garment hem'), ('tip_cm', 'chains (tip)'), ('heat_max_cm', 'mesh peak'))


def strip_data(rows, outs, scale_cm):
    """The strip, one entry per shown frame (`outs`: the output indices the web encode keeps, in order): {'out',
    'hem_cm', 'tip_cm', 'heat_max_cm', 'heat_rms_cm'} (None where not measured) and each value over scale_cm, clamped
    to 0..1, under 'level'."""
    by = {r['out']: r for r in rows if r.get('out') is not None}
    out = []
    for n in outs:
        r = by.get(n) or {}
        tips = tip_cm(r)
        h = r.get('heat') or {}
        e = {'out': n, 'hem_cm': hem_cm(r), 'tip_cm': max(tips.values()) if tips else None,
             'heat_max_cm': h.get('max_cm') if h.get('ok') else None,
             'heat_rms_cm': h.get('cloth_rms_cm') if h.get('ok') else None}
        e = {k: (round(v, 2) if isinstance(v, float) else v) for k, v in e.items()}
        e['level'] = {k: (None if e[k] is None else round(min(1.0, max(0.0, e[k] / scale_cm)), 4))
                      for k, _ in STRIP_ROWS}
        out.append(e)
    return out


def strip_image(data, path, colour, width=960, row_h=18, gap=2, missing=(60, 60, 64)):
    """The strip as a PNG: one band per STRIP_ROWS entry, time left to right, each shown frame an equal column coloured
    colour(level) (dyn_heat.over: the overlay's own ramp, so the strip reads like the mesh); a frame not measured is
    `missing` grey. Returns (path, width, height)."""
    from PIL import Image, ImageDraw
    n = max(1, len(data))
    h = len(STRIP_ROWS) * row_h + (len(STRIP_ROWS) - 1) * gap
    img = Image.new('RGB', (width, h), (0, 0, 0))
    d = ImageDraw.Draw(img)
    for bi, (key, _) in enumerate(STRIP_ROWS):
        y0 = bi * (row_h + gap)
        for i, e in enumerate(data):
            x0, x1 = int(round(i * width / n)), int(round((i + 1) * width / n))
            lv = e['level'].get(key)
            d.rectangle([x0, y0, max(x0, x1 - 1), y0 + row_h - 1], fill=missing if lv is None else colour(lv))
    img.save(path)
    return path, width, h


def _num(v, fmt='%.1f'):
    return 'n/a' if v is None else fmt % v


def headline(summ):
    """The figure's few numbers for one clip, as strings with units (site.json carries strings only):
    [{'key', 'label', 'value', 'unit'}]."""
    s = summ or {}
    return [
        {'key': 'hem_mean_cm', 'label': 'dress hem off its animation, mean', 'value': _num(s.get('hem_mean_cm')),
         'unit': 'cm'},
        {'key': 'hem_peak_cm', 'label': 'dress hem off its animation, peak', 'value': _num(s.get('hem_peak_cm')),
         'unit': 'cm'},
        {'key': 'tip_peak_cm', 'label': 'hair and chain tips off their animation, peak', 'value': _num(s.get('tip_peak_cm')),
         'unit': 'cm'},
        {'key': 'hem_speed_cms', 'label': 'dress moving on the body, mean', 'value': _num(s.get('hem_speed_cms'), '%.0f'),
         'unit': 'cm/s'},
    ]


def site_motion(summ, scale_cm, heat=None):
    """The site.json 'motion' block: the headline numbers, what they and the heatmap measure in plain words, and with
    a heat cut the overlay clip, strip image and strip data file names. Strings only."""
    out = {'numbers': headline(summ),
           'measures': ('Distances from the same animation played without simulation (a second, hidden copy of the '
                        'hero), in the hero\'s own space: how far the simulated dress hem and hair hang, trail and swing '
                        'away from where the animation alone puts them.'),
           'heat_caption': HEAT_CAPTION % int(scale_cm), 'heat_scale': '0 to %d cm' % int(scale_cm)}
    if heat:
        out.update({k: str(v) for k, v in heat.items()})
    return out
