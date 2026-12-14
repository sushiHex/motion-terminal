"""Score a review capture's hanging cloth strips the way animation notes read them: is the strip a wire (straight and
moving as one rod), is it jittery (high-frequency shake), and does it move on its own accord (lag and overshoot of
its own, not the body's motion carried along). Read-only; numpy only, from the per-particle samples a review records
with --cloth-particles (cloth_state.assets[*].sim_xyz / xyz / max_distance, and tm.belt).

    python Scripts/cloth_strip_score.py captures/mocap/<review dir>                 # one capture
    python Scripts/cloth_strip_score.py <before dir> <after dir>                    # side by side
    python Scripts/cloth_strip_score.py <dir> --body Grux --assets MT_Strap_a,MT_Strap_b --frames-top 5 --json out.json

Per strip (a clothing asset that is one hanging piece; by default every MT_Strap_* asset of the body):
  - the centreline: its particles in rows across the strip (a ribbon's own rows, a tube's rings: strip_rows), the
    rows below the held band in BINS bins by their arc down the strip on the first frame's skinned pose (whole rows
    to a bin: a split row puts the bin's mean off the strip), top = the end nearer the held particles; per frame the
    mean simulated (and skinned) position of each bin, in the frame of the bone the strip hangs from (--frame-bone,
    default belt)
  - WIRE  straight  chord / arc length of the centreline below the held band, median over frames (1 = a straight
                    rod; the skinned pose's own value beside it: the art's rest curve)
          bend      the summed turning angle between successive centreline segments (deg), median and p90
          kink_sd   sd over time of the angle between the upper free half and the lower half (deg): a rod keeps
                    it constant, a strip that curls changes it
          lag       frames the tip's frame-relative velocity trails the upper free strip's (best correlation in
                    0..LAG_MAX), and that correlation: lag 0 with corr ~1 = the whole strip moves as one rod
  - JITTER  hf      share of the tip's (and mid's) frame-relative acceleration power above HF_HZ
            flips   acceleration reversals per second along the tip's main motion direction, counting only steps
                    above FLIP_CM_S2 (the sign of the acceleration flipping frame to frame is a shake, not a swing)
            worst   the frames with the largest high-frequency acceleration
            src     the same hf share of the held band's frame-relative motion (what the attachment injects) and of
                    the frame bone's own world acceleration (what the bone it hangs from injects)
  - CURVE (on a finer centreline, CURVE_BINS bins; turning = the angle between successive centreline segments)
          rest_corr   median over frames of the correlation of the strip's turning profile with its rest (skinned)
                      profile: ~1 = it keeps its authored bends where they were authored
          bend_x_rest median summed turning over the rest's: ~1 = it keeps its rest curve, above it = curled or
                      crinkled beyond the art, toward free_bend_x = hangs like a free ribbon
          crinkle     mean turning in the lower half, deg per 10 cm (rest's beside it: crinkle_rest)
          arc_x_rest  median centreline arc over the rest's (bin means: a collapsing cross-section also moves them,
                      so a proxy for stretch, not the material strain)
          free_*      the same numbers of a reference: an inextensible chain on the rest centreline, its top two
                      nodes carried rigidly by the frame bone's recorded motion, gravity x FREE_GRAVITY, no bending,
                      no collision (a counterfactual, not a calibrated target: no legs, no tethers, no width)
  - TAIL (the same arc up from the tip, TAIL_CM, whatever the held band or the particle set, so a tube and a ribbon
    of one strap compare like for like; on the rows' centreline, stations TAIL_STEP_CM apart)
          tail_shape_cm  median rms of the stations from the rest's after the best rigid fit: how far the strip's own
                         shape leaves its rest (the swing taken out); free_tail_shape_cm the free chain's
          tail_bend_x    median summed turning over the rest's (free_tail_bend_x the chain's: it straightens)
          tail_crinkle   mean turning on the lower half of the stations, deg per 10 cm (tail_crinkle_rest beside it)
          tail_hook      frames whose last 15 cm turn back more than 120 deg (a curled tip)
  - OWN ACCORD  own   share of the tip's world velocity NOT explained by a zero-lag scale of its skinned target's
                      (1 - R^2 of v_sim ~ k v_target, uncentred: 0 = carried rigidly with the body; a lagged or
                      turned copy of the target's motion also scores high, so read it with lag and overshoot)
                swing p5-95 range of the tip's frame-relative position (cm)
                overshoot   frame-relative tip reversals per second with an excursion of at least OVERSHOOT_CM
"""
import json
import math
import os
import sys

import numpy as np

BINS = 12
HELD_CM = 0.1          # a max distance under this is a held (kinematic) particle
LAG_MAX = 10
HF_HZ = 6.0
FLIP_CM_S2 = 300.0
OVERSHOOT_CM = 3.0
FPS = 30.0
CURVE_BINS = 24
FREE_GRAVITY = 2.0          # the reference chain's gravity scale (the strap config's gravity_scale of the renders)
# the reference chain's solve: at 8 projection iterations its links ran 13-16 % long at the median and up to 86 % on
# the r41-r42 takes (an unconverged chain reads as a straighter strip); 32 holds them within a few %
FREE_SUBSTEPS, FREE_ITERATIONS, FREE_SETTLE = 4, 32, 60
ROW_GAP_CM = 0.5            # a tube's projections more than this apart along its centreline start a new row (ring)
ROW_SEED_BINS = 12          # the first centreline a tube's rows are read on
TAIL_CM, TAIL_STEP_CM = 80.0, 3.0   # the like-for-like shape numbers: this arc up from the tip, stations this apart
# the follow numbers read the body's motion above this: a free ~85 cm strap under gravity x2 swings at about 0.9 Hz,
# so above 1.5 Hz a free end lags and filters the body's motion where a carried one copies it
FOLLOW_HZ = 1.5
FOLLOW_TIP_ROWS = 2         # the tip: the last rows' particles


def q2m(q):
    """Rotation matrix of a quaternion (x, y, z, w)."""
    x, y, z, w = np.asarray(q, dtype=float) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def to_frame(tm7, pts):
    """Points (N, 3) into the frame of a bone transform [x, y, z, qx, qy, qz, qw]."""
    return (np.asarray(pts, float) - np.asarray(tm7[:3], float)) @ q2m(tm7[3:7])


def central(x, fs=FPS):
    x = np.asarray(x, dtype=float)
    v = np.zeros_like(x)
    if len(x) < 2:
        return v
    v[1:-1] = (x[2:] - x[:-2]) * fs / 2.0
    v[0], v[-1] = (x[1] - x[0]) * fs, (x[-1] - x[-2]) * fs
    return v


def second(x, fs=FPS):
    """Second differences (T-2, ...) times fs^2: the acceleration at frames 1..T-2."""
    x = np.asarray(x, dtype=float)
    return (x[2:] - 2 * x[1:-1] + x[:-2]) * fs * fs


def _axis_s(xyz0, held):
    """Each particle's normalised distance down the principal axis (0 = top, the end nearer the held particles)."""
    c = xyz0.mean(0)
    _u, _s, vt = np.linalg.svd(xyz0 - c, full_matrices=False)
    proj = (xyz0 - c) @ vt[0]
    ref = proj[held].mean() if len(held) else proj[np.argmax(xyz0[:, 2])]
    if ref > proj.mean():          # turned so the axis points from the top toward the tip
        proj = -proj
    top, tip = proj.min(), proj.max()
    return (proj - top) / max(tip - top, 1e-9)


def index_rows(xyz0):
    """A ribbon's rows when its particles are stored row by row, c = 2 or 3 to a row (the strap ribbons' order,
    strap_ribbon.derive and CreateRibbonCloth), else None. Accepted only when the groups read as rows: their centres
    step down the strip at a near-even spacing (none under 0.2 cm, none over three times the median), no group is
    wider than four spacings plus 5 cm, and a group lies across the strip (median |cos| of its span with the step to
    the next group at most 0.5)."""
    n = len(xyz0)
    for c in (2, 3):
        if n % c or n // c < 4:
            continue
        g = xyz0.reshape(-1, c, 3)
        step = np.diff(g.mean(1), axis=0)
        steps = np.linalg.norm(step, axis=1)
        across = g[:, -1] - g[:, 0]
        width = np.linalg.norm(across, axis=1)
        med = float(np.median(steps))
        if steps.min() < 0.2 or steps.max() > 3.0 * med or float(np.median(width)) > 4.0 * med + 5.0:
            continue
        # a row lies across the strip: square to the step to the next row (neighbouring vertices of a ring stored
        # ring by ring lie along their step instead)
        cos = np.abs((across[:-1] * step).sum(1)) / np.maximum(width[:-1] * steps, 1e-9)
        if float(np.median(cos)) > 0.5:
            continue
        # and the rows follow one another down the strip at an even spacing: their path is no longer than the strip
        # (a ring walked vertex by vertex goes round it) and no step is over twice another's (p90 / p10)
        s = _axis_s(xyz0, np.zeros(0, int))
        edges = np.linspace(0.0, 1.0 + 1e-9, ROW_SEED_BINS + 1)
        coarse = [xyz0[(s >= a) & (s < b)].mean(0) for a, b in zip(edges[:-1], edges[1:]) if ((s >= a) & (s < b)).any()]
        strip = float(np.linalg.norm(np.diff(np.array(coarse), axis=0), axis=1).sum())
        if steps.sum() > 1.3 * strip + 2.0 * med or np.percentile(steps, 90) > 2.0 * np.percentile(steps, 10):
            continue
        return [np.arange(k * c, (k + 1) * c) for k in range(n // c)]
    return None


def _project_arc(P, poly):
    """Each point's arc length along the polyline poly at its closest point."""
    seg = np.diff(poly, axis=0)
    ll = np.maximum((seg ** 2).sum(1), 1e-12)
    cum = np.concatenate([[0.0], np.cumsum(np.sqrt(ll))])
    out = np.empty(len(P))
    for i, p in enumerate(P):
        t = np.clip(((p - poly[:-1]) * seg).sum(1) / ll, 0.0, 1.0)
        d = ((p - (poly[:-1] + seg * t[:, None])) ** 2).sum(1)
        k = int(np.argmin(d))
        out[i] = cum[k] + t[k] * math.sqrt(ll[k])
    return out


def strip_rows(xyz0, md):
    """(rows, held): the strip's particles in rows across it, top (the held end) first: a ribbon's own rows
    (index_rows), else the particles clustered by their arc along a centreline refined from the strip's own rows (a
    tube's rings: projections more than ROW_GAP_CM apart start a new row). A bin of the centreline must hold whole
    rows: a bin that holds one edge of a ribbon row and not the other, or part of a ring, puts its mean off the strip
    by up to half its width, and on a curved or twisted strip in the same particles every frame, so the rest and the
    frames share a zigzag that reads as curvature kept (rest_corr) and as crinkle."""
    xyz0 = np.asarray(xyz0, float)
    held = np.where(np.asarray(md, float) < HELD_CM)[0]
    top = xyz0[held].mean(0) if len(held) else xyz0[np.argmax(xyz0[:, 2])]
    rows = index_rows(xyz0)
    if rows is None:
        s = _axis_s(xyz0, held)
        edges = np.linspace(0.0, 1.0 + 1e-9, ROW_SEED_BINS + 1)
        seed = [np.where((s >= edges[b]) & (s < edges[b + 1]))[0] for b in range(ROW_SEED_BINS)]
        cen = np.array([xyz0[b].mean(0) for b in seed if len(b)])
        for _ in range(4):
            poly = np.concatenate([[2 * cen[0] - cen[1]], cen, [2 * cen[-1] - cen[-2]]])
            arc = _project_arc(xyz0, poly)
            order = np.argsort(arc)
            rows, cur = [], [order[0]]
            for a, b in zip(order, order[1:]):
                if arc[b] - arc[a] > ROW_GAP_CM:
                    rows.append(np.array(cur))
                    cur = [b]
                else:
                    cur.append(b)
            rows.append(np.array(cur))
            c2 = np.array([xyz0[r].mean(0) for r in rows])
            cen = c2.copy()
            if len(cen) > 2:
                cen[1:-1] = (c2[:-2] + 2 * c2[1:-1] + c2[2:]) / 4.0
    if np.linalg.norm(xyz0[rows[-1]].mean(0) - top) < np.linalg.norm(xyz0[rows[0]].mean(0) - top):
        rows = rows[::-1]
    return list(rows), held


def bins_along(xyz0, md, nbins=BINS):
    """(bins, held, s): the strip's particles in nbins bins down its length below the held band, top first, each bin
    whole rows (strip_rows) placed by the arc of the rows' centres; s: each particle's normalised distance down the
    principal axis (0 = top, the end nearer the held particles; 1 = the tip). The held particles are their own set."""
    xyz0 = np.asarray(xyz0, float)
    md = np.asarray(md, float)
    rows, held = strip_rows(xyz0, md)
    s = _axis_s(xyz0, held)
    free = [np.setdiff1d(r, held) for r in rows]
    free = [r for r in free if len(r)]
    if not free:
        return [], held, s
    cen = np.array([xyz0[r].mean(0) for r in free])
    arc = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(cen, axis=0), axis=1))])
    arc = arc / max(float(arc[-1]), 1e-9)
    edges = np.linspace(0.0, 1.0 + 1e-9, nbins + 1)
    bins = []
    for b in range(nbins):
        members = [r for r, a in zip(free, arc) if edges[b] <= a < edges[b + 1]]
        if members:
            bins.append(np.concatenate(members))
    return bins, held, s


def resample_from_tip(C, d):
    """Points of a centreline C (B, 3, top first) at arc distances d up from its tip."""
    C = np.asarray(C, float)[::-1]
    cum = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(C, axis=0), axis=1))])
    return np.stack([np.interp(d, cum, C[:, k]) for k in range(3)], axis=1)


def _fit(A, B):
    """A rigidly moved onto B (least squares, rotation and translation)."""
    a, b = A - A.mean(0), B - B.mean(0)
    U, _S, Vt = np.linalg.svd(a.T @ b)
    D = np.diag([1.0, 1.0, float(np.sign(np.linalg.det(U @ Vt)))])
    return a @ (U @ D @ Vt) + B.mean(0)


def tail_numbers(Cs, R, arc_cm=None, step=None):
    """Shape numbers over the same arc up from the tip on any strip (whatever its held band, particle set or bins):
    Cs (T, B, 3) row centrelines, R (B, 3) the rest's, top first; stations every step cm up to arc_cm from the tip
    (TAIL_CM, TAIL_STEP_CM; at most the rest's length). tail_shape_cm: median rms distance of the stations from the
    rest's after the best rigid fit (how far the strip's own shape departs from its rest, the swing taken out);
    tail_bend_x: median summed turning over the rest's; tail_crinkle: mean turning on the lower half of the stations,
    deg per 10 cm, with the rest's (tail_crinkle_rest); tail_hook: frames whose last 15 cm turn back more than 120
    deg."""
    arc_cm = TAIL_CM if arc_cm is None else arc_cm
    step = TAIL_STEP_CM if step is None else step
    R = np.asarray(R, float)
    total = float(np.linalg.norm(np.diff(R, axis=0), axis=1).sum())
    d = np.arange(0.0, min(arc_cm, total) + 1e-9, step)
    Rr = resample_from_tip(R, d)
    tr = turning_deg(Rr[None])[0]
    h = max(1, len(tr) // 2)
    shape, bend, crk, hooks = [], [], [], 0
    k15 = min(len(d) - 1, max(1, int(round(15.0 / step))))
    for C in np.asarray(Cs, float):
        Cr = resample_from_tip(C, d)
        shape.append(float(np.sqrt(((_fit(Cr, Rr) - Rr) ** 2).sum(1).mean())))
        tc = turning_deg(Cr[None])[0]
        bend.append(float(tc.sum()))
        crk.append(float(tc[:h].mean()))
        a, b = Cr[1] - Cr[0], Cr[k15] - Cr[k15 - 1]
        cos = float(a @ b) / max(float(np.linalg.norm(a) * np.linalg.norm(b)), 1e-9)
        hooks += int(cos < math.cos(math.radians(120.0)))
    per10 = 10.0 / step
    return {'tail_cm': float(d[-1]), 'tail_shape_cm': float(np.median(shape)),
            'tail_bend_x': float(np.median(bend)) / max(float(tr.sum()), 1e-9),
            'tail_crinkle': float(np.mean(crk)) * per10, 'tail_crinkle_rest': float(tr[:h].mean()) * per10,
            'tail_hook': hooks}


def centreline(P, bins):
    """(T, B, 3) the mean position of each bin per frame, P: (T, N, 3)."""
    return np.stack([P[:, b].mean(1) for b in bins], axis=1)


def straightness(C):
    """Per frame chord / arc of a centreline (T, B, 3): 1 = straight."""
    seg = np.diff(C, axis=1)
    arc = np.linalg.norm(seg, axis=2).sum(1)
    chord = np.linalg.norm(C[:, -1] - C[:, 0], axis=1)
    return chord / np.maximum(arc, 1e-9)


def bend_deg(C):
    """Per frame the summed turning angle (deg) between successive centreline segments."""
    seg = np.diff(C, axis=1)
    u = seg / np.maximum(np.linalg.norm(seg, axis=2, keepdims=True), 1e-9)
    cos = np.clip((u[:, 1:] * u[:, :-1]).sum(2), -1.0, 1.0)
    return np.degrees(np.arccos(cos)).sum(1)


def kink_deg(C):
    """Per frame the angle (deg) between the upper free half's direction and the lower half's."""
    B = C.shape[1]
    h = B // 2
    up = C[:, h] - C[:, 0]
    lo = C[:, -1] - C[:, h]
    cos = (up * lo).sum(1) / np.maximum(np.linalg.norm(up, axis=1) * np.linalg.norm(lo, axis=1), 1e-9)
    return np.degrees(np.arccos(np.clip(cos, -1.0, 1.0)))


def turning_deg(C):
    """(T, B-2): the angle (deg) between successive segments of each frame's centreline C (T, B, 3)."""
    seg = np.diff(C, axis=1)
    u = seg / np.maximum(np.linalg.norm(seg, axis=2, keepdims=True), 1e-9)
    return np.degrees(np.arccos(np.clip((u[:, 1:] * u[:, :-1]).sum(2), -1.0, 1.0)))


def from_frame(tm7, pts):
    """Points (N, 3) in the frame of a bone transform back out of it (to_frame's inverse)."""
    return np.asarray(pts, float) @ q2m(tm7[3:7]).T + np.asarray(tm7[:3], float)


def carry_step(old_tm, new_tm, scales=(1.0, 1.0)):
    """The rigid move a cloth's particles take before a step for the part of its reference bone's motion that the
    velocity scales do not apply, as Chaos does it: (1 - linear scale) of the bone's translation and (1 - angular
    scale) of its rotation, taken in the old bone frame and about the bone (ChaosClothingSimulationSolver.cpp
    1202-1213, 1313-1324), applied to positions and the rotation to velocities (1764-1765, 1771). Returns
    (move(points), turn(vectors)), or None when nothing is carried (both scales 1)."""
    s_lin, s_ang = (float(scales[0]), float(scales[1]))
    if s_lin >= 1.0 and s_ang >= 1.0:
        return None
    Ro, Rn = q2m(old_tm[3:7]), q2m(new_tm[3:7])
    oo = np.asarray(old_tm[:3], float)
    dl = (np.asarray(new_tm[:3], float) - oo) @ Ro             # the translation in the old bone frame
    M = Ro.T @ Rn                                                # the rotation in the old bone frame
    ang = math.acos(max(-1.0, min(1.0, (float(np.trace(M)) - 1.0) / 2.0)))
    D = np.eye(3)
    if ang > 1e-9:
        ax = np.array([M[2, 1] - M[1, 2], M[0, 2] - M[2, 0], M[1, 0] - M[0, 1]]) / (2.0 * math.sin(ang))
        K = np.array([[0.0, -ax[2], ax[1]], [ax[2], 0.0, -ax[0]], [-ax[1], ax[0], 0.0]])
        a = (1.0 - s_ang) * ang
        D = np.eye(3) + math.sin(a) * K + (1.0 - math.cos(a)) * K @ K
    dp = (1.0 - s_lin) * dl
    W = Ro @ D @ Ro.T                                            # the carried turn in world axes

    def move(p):
        return ((np.asarray(p, float) - oo) @ Ro @ D.T + dp) @ Ro.T + oo

    return move, (lambda v: np.asarray(v, float) @ W.T)


def free_chain(rest, frame_tm, fs=FPS, gravity=FREE_GRAVITY, scales=(1.0, 1.0)):
    """(T, B, 3) in the frame bone's frame: an inextensible chain through the rest centreline rest (B, 3, in that
    frame), its top two nodes carried rigidly by frame_tm (T, 7), the rest falling under gravity (cm/s^2 x 980 down
    the recording's Z), position-based distance constraints, no bending, no collision. Settled FREE_SETTLE frames on
    the first frame's pose first. scales: the cloth's (linear, angular) velocity scales; under 1 each frame first
    carries the chain rigidly with the rest of the frame bone's motion (carry_step), as the solver does."""
    rest = np.asarray(rest, float)
    L = np.linalg.norm(np.diff(rest, axis=0), axis=1)
    x = from_frame(frame_tm[0], rest)
    v = np.zeros_like(x)
    dt = 1.0 / fs / FREE_SUBSTEPS
    seq = [0] * FREE_SETTLE + list(range(len(frame_tm)))
    out = []
    for i, t in enumerate(seq):
        prev = seq[i - 1] if i else t
        a0, a1 = from_frame(frame_tm[prev], rest[:2]), from_frame(frame_tm[t], rest[:2])
        carry = carry_step(frame_tm[prev], frame_tm[t], scales) if prev != t else None
        if carry:
            move, turn = carry
            x, v, a0 = move(x), turn(v), move(a0)        # the old animation targets are carried too (1771)
        for s in range(FREE_SUBSTEPS):
            w = (s + 1.0) / FREE_SUBSTEPS
            v[:, 2] -= 980.0 * gravity * dt
            p = x + v * dt
            p[:2] = a0 * (1 - w) + a1 * w
            for _ in range(FREE_ITERATIONS):
                for k in range(1, len(L)):       # segment 0 joins the two carried nodes
                    d = p[k + 1] - p[k]
                    n = max(float(np.linalg.norm(d)), 1e-9)
                    c = (n - L[k]) / n * d
                    if k == 1:
                        p[2] -= c
                    else:
                        p[k] += 0.5 * c
                        p[k + 1] -= 0.5 * c
            v = (p - x) / dt
            x = p
        if i >= FREE_SETTLE:
            out.append(to_frame(frame_tm[t], x))
    return np.array(out)


def curve_numbers(C, R):
    """The retained-curvature numbers of centrelines C (T, B, 3) against the rest centreline R (B, 3)."""
    ts, tr = turning_deg(C), turning_deg(R[None])[0]
    h = ts.shape[1] // 2
    seg = float(np.median(np.linalg.norm(np.diff(R, axis=0), axis=1)))
    per10 = 10.0 / max(seg, 1e-9)
    corr = [np.corrcoef(ts[t], tr)[0, 1] for t in range(len(ts)) if ts[t].std() > 1e-6] if tr.std() > 1e-6 else []
    arc = np.linalg.norm(np.diff(C, axis=1), axis=2).sum(1) / max(float(np.linalg.norm(np.diff(R, axis=0), axis=1).sum()),
                                                                 1e-9)
    return {'rest_corr': float(np.median(corr)) if corr else float('nan'),
            'bend_x_rest': float(np.median(ts.sum(1))) / max(float(tr.sum()), 1e-9),
            'crinkle': float(ts[:, h:].mean()) * per10, 'crinkle_rest': float(tr[h:].mean()) * per10,
            'arc_x_rest': float(np.median(arc))}


def lag_corr(a, b, lags=range(0, LAG_MAX + 1)):
    """(L, corr): the lag in frames at which b(t) best follows a(t - L), a and b (T, 3) velocities."""
    best = (0, float('nan'))
    for L in lags:
        x, y = (a[:len(a) - L], b[L:]) if L >= 0 else (a[-L:], b[:len(b) + L])
        if len(x) < 4:
            continue
        x = x - x.mean(0)
        y = y - y.mean(0)
        den = math.sqrt(float((x * x).sum()) * float((y * y).sum()))
        c = float((x * y).sum()) / den if den > 1e-9 else 0.0
        if not best[1] == best[1] or c > best[1]:
            best = (L, c)
    return best


def hf_share(x, fs=FPS, hz=HF_HZ):
    """Share of a signal's (T,) or (T, k) Hann-windowed, detrended power above hz."""
    x = np.asarray(x, float)
    if x.ndim == 1:
        x = x[:, None]
    n = len(x)
    if n < 8:
        return float('nan')
    t = np.arange(n)
    tot = hi = 0.0
    f = np.fft.rfftfreq(n, 1.0 / fs)
    for k in range(x.shape[1]):
        r = x[:, k] - np.polyval(np.polyfit(t, x[:, k], 1), t)
        X = np.abs(np.fft.rfft(r * np.hanning(n))) ** 2
        tot += float(X[1:].sum())
        hi += float(X[f > hz].sum())
    return hi / tot if tot > 0 else 0.0


def highpass(x, fs=FPS, hz=HF_HZ):
    """The part of x above hz, along axis 0: the straight line through the take's first and last frames taken off (both
    ends then 0), the rest extended at both ends by its point reflection (-r[k]: no jump and no kink in slope where it
    meets the take, and 0 where the extension wraps), every spectral bin at or below hz removed, the take's own frames
    kept. A brick wall, so a large slow swing leaks next to nothing into it."""
    x = np.asarray(x, float)
    n = len(x)
    if n < 4:
        return np.zeros_like(x)
    ramp = np.linspace(0.0, 1.0, n).reshape((n,) + (1,) * (x.ndim - 1))
    x = x - (x[:1] + (x[-1:] - x[:1]) * ramp)
    ext = np.concatenate([-x[n - 1:0:-1], x, -x[-2::-1]], axis=0)
    X = np.fft.rfft(ext, axis=0)
    X[np.fft.rfftfreq(len(ext), 1.0 / fs) <= hz] = 0.0
    return np.fft.irfft(X, n=len(ext), axis=0)[n - 1:2 * n - 1]


def hf_cm(X, fs=FPS, hz=HF_HZ):
    """rms (over time) of the high-passed motion of X (T, 3): how far the shake above hz moves it, cm."""
    X = np.asarray(X, float)
    if len(X) < 8:
        return float('nan')
    return float(np.sqrt((highpass(X, fs, hz) ** 2).sum(1).mean()))


def rot_deg_series(R0, Rs):
    """(T, 3) rotation vectors (deg) of each Rs[t] against R0 (small-angle log map, about the frame's own axes)."""
    out = []
    for R in Rs:
        M = R0.T @ R
        ang = math.acos(max(-1.0, min(1.0, (np.trace(M) - 1.0) / 2.0)))
        if ang < 1e-9:
            out.append([0.0, 0.0, 0.0])
            continue
        w = np.array([M[2, 1] - M[1, 2], M[0, 2] - M[2, 0], M[1, 0] - M[0, 1]]) / (2 * math.sin(ang))
        out.append(list(np.degrees(ang) * w))
    return np.array(out)


def flips_per_s(X, fs=FPS, thr=FLIP_CM_S2):
    """Acceleration sign reversals per second along X's main motion direction (X: (T, 3) positions), counting only
    accelerations of at least thr."""
    X = np.asarray(X, float)
    if len(X) < 4:
        return 0.0
    _u, _s, vt = np.linalg.svd(X - X.mean(0), full_matrices=False)
    a = second(X @ vt[0], fs)
    sig = [np.sign(v) for v in a if abs(v) >= thr]
    n = sum(1 for p, q in zip(sig, sig[1:]) if p != q)
    return n * fs / max(1, len(X))


def reversals_per_s(X, fs=FPS, min_cm=OVERSHOOT_CM):
    """Swing reversals per second along X's main direction with an excursion of at least min_cm between them."""
    X = np.asarray(X, float)
    if len(X) < 3:
        return 0.0
    _u, _s, vt = np.linalg.svd(X - X.mean(0), full_matrices=False)
    p = X @ vt[0]
    n, ext, d = 0, p[0], 0
    for x in p[1:]:
        if d >= 0 and x > ext:
            ext, d = x, 1
        elif d <= 0 and x < ext:
            ext, d = x, -1
        elif abs(x - ext) >= min_cm:
            n += 1
            ext, d = x, -d if d else (1 if x > ext else -1)
    return n * fs / max(1, len(X))


def bandpass(x, fs=FPS, lo=FOLLOW_HZ, hi=None):
    """The part of x (along axis 0) above lo and, with hi, at or below hi (highpass's brick walls)."""
    x = np.asarray(x, float)
    return highpass(x, fs, lo) if hi is None else highpass(x, fs, lo) - highpass(x, fs, hi)


def _gain(y, x):
    """(gain, corr): the zero-lag least-squares gain of y on x (uncentred, every component pooled) and their
    correlation; nan when either is still."""
    y, x = np.asarray(y, float).reshape(-1), np.asarray(x, float).reshape(-1)
    xx, yy = float(x @ x), float(y @ y)
    if xx < 1e-12 or yy < 1e-12:
        return float('nan'), float('nan')
    return float(x @ y) / xx, float(x @ y) / math.sqrt(xx * yy)


def follow_numbers(tip, body, fs=FPS, hz=FOLLOW_HZ):
    """Does the tip pick up the body's quick motion directly? tip: (T, 3) the simulated tip's world positions; body:
    (T, 3) where the tip would be carried rigidly with the body (its skinned, belt-rigid target). Both band-passed
    above hz (quicker than the strap's own swing), velocities compared in world space:
      follow     zero-lag gain of the tip's horizontal velocity on the body's at the tip: 1 = rides the body rigidly,
                 0 = ignores its quick motion (a free hanging end lags and filters it)
      follow_c   their zero-lag correlation
      follow_v   the same gain, vertical (a taut strap carries a vertical jolt down its length: read it, not a defect)
      follow_lag the lag in frames (0..LAG_MAX) of the tip's best correlation with the body's horizontal motion
      own_cm     rms of the tip's horizontal motion above hz relative to the body's (the strap's own quick motion)
      shake_cm   rms of the tip's horizontal world motion above HF_HZ (the jitter in space itself)
    follow is a gain along the body's motion: a tip moving as much but at right angles to it reads 0, so read it with
    shake_cm and against the free chain's (free_follow, free_shake_cm), never alone."""
    tip, body = np.asarray(tip, float), np.asarray(body, float)
    bt, bb = bandpass(tip, fs, hz), bandpass(body, fs, hz)
    vt, vb = central(bt, fs), central(bb, fs)
    g, c = _gain(vt[:, :2], vb[:, :2])
    gv, _cv = _gain(vt[:, 2:], vb[:, 2:])
    lag, _lc = lag_corr(vb[:, :2], vt[:, :2], range(0, max(0, min(LAG_MAX, len(vt) - 4)) + 1))
    own = bt[:, :2] - bb[:, :2]
    shake = highpass(tip, fs, HF_HZ)[:, :2]
    return {'follow': g, 'follow_c': c, 'follow_v': gv, 'follow_lag': int(lag),
            'own_cm': float(np.sqrt((own ** 2).sum(1).mean())),
            'shake_cm': float(np.sqrt((shake ** 2).sum(1).mean()))}


def own_share(v_sim, v_tgt):
    """1 - R^2 of the least-squares fit v_sim ~ k v_tgt (3D, one scalar k): the share of the simulated velocity the
    animated target's does not explain."""
    v_sim, v_tgt = np.asarray(v_sim, float).reshape(-1), np.asarray(v_tgt, float).reshape(-1)
    tt = float(v_tgt @ v_tgt)
    ss = float(v_sim @ v_sim)
    if ss < 1e-9:
        return 0.0
    k = float(v_sim @ v_tgt) / tt if tt > 1e-9 else 0.0
    r = v_sim - k * v_tgt
    return float(r @ r) / ss


def worst_frames(series, ks, top=5):
    idx = np.argsort(-np.asarray(series))[:top]
    return [(int(ks[i]), round(float(series[i]), 1)) for i in sorted(idx)]


def frame_bone_jitter(frame_tm, parent_tm, fs=FPS, hz=HF_HZ):
    """(cm, deg): the high-passed rms motion of the frame bone in its parent's frame (a simulated bone the strip
    hangs from shaking on its parent), position and rotation."""
    pos = np.stack([to_frame(p, np.asarray(f[:3], float)[None])[0] for f, p in zip(frame_tm, parent_tm)])
    R = [q2m(p[3:7]).T @ q2m(f[3:7]) for f, p in zip(frame_tm, parent_tm)]
    return hf_cm(pos, fs, hz), hf_cm(rot_deg_series(R[0], R), fs, hz)


def score_strip(ks, sim, skin, md, frame_tm, fs=FPS, nbins=BINS, top=5, parent_tm=None, free_ref=True, scales=None):
    """One strip's numbers. ks: frame numbers (T,); sim, skin: (T, N, 3) world positions; md: (N,) max distances;
    frame_tm: (T, 7) the frame bone's world transform per frame; parent_tm: its parent's (optional). free_ref: True
    adds the curve numbers and the free chain's, False the curve numbers alone, None neither. scales: the cloth's
    (linear, angular) velocity scales as it ran (optional): the free chain is also run carried at them
    (carry_follow)."""
    sim, skin = np.asarray(sim, float), np.asarray(skin, float)
    bins, held, _s = bins_along(skin[0], md, nbins)
    simb = np.stack([to_frame(frame_tm[t], sim[t]) for t in range(len(sim))])
    skinb = np.stack([to_frame(frame_tm[t], skin[t]) for t in range(len(skin))])
    C, Ck = centreline(simb, bins), centreline(skinb, bins)
    B = C.shape[1]
    up = C[:, max(1, B // 4)]
    tip, mid = C[:, -1], C[:, B // 2]
    st, stk = straightness(C), straightness(Ck)
    bd, bdk = bend_deg(C), bend_deg(Ck)
    kink = kink_deg(C)
    L, corr = lag_corr(central(up, fs), central(tip, fs))
    acc_tip = second(tip, fs)
    hf_acc = np.linalg.norm(highpass(acc_tip, fs), axis=1)
    held_b = simb[:, held].mean(1) if len(held) else simb[:, 0]
    fpos = np.asarray(frame_tm, float)[:, :3]
    tipw = sim[:, bins[-1]].mean(1)
    tipk = skin[:, bins[-1]].mean(1)
    fb_cm, fb_deg = frame_bone_jitter(frame_tm, parent_tm, fs) if parent_tm is not None else (float('nan'),) * 2
    shake = np.linalg.norm(highpass(tip, fs), axis=1)
    # in world space, the last rows against their body-carried targets: does the tip ride the body's quick motion
    rows_all, _h = strip_rows(skin[0], md)
    tip_rows = np.concatenate(rows_all[-FOLLOW_TIP_ROWS:])
    curve = follow_numbers(sim[:, tip_rows].mean(1), skin[:, tip_rows].mean(1), fs)
    if free_ref is not None:
        cb, _h, _s = bins_along(skin[0], md, CURVE_BINS)
        Cc, R = centreline(simb, cb), centreline(skinb[:1], cb)[0]
        curve.update(curve_numbers(Cc, R))
        rows, _held = strip_rows(skin[0], md)
        Cr, Rr = centreline(simb, rows), centreline(skinb[:1], rows)[0]
        curve.update(tail_numbers(Cr, Rr))
        if free_ref:
            ref = curve_numbers(free_chain(R, frame_tm, fs), R)
            curve.update(free_bend_x=ref['bend_x_rest'], free_crinkle=ref['crinkle'], free_rest_corr=ref['rest_corr'])
            fc = free_chain(Rr, frame_tm, fs)
            tail = tail_numbers(fc, Rr)
            curve.update(free_tail_shape_cm=tail['tail_shape_cm'], free_tail_bend_x=tail['tail_bend_x'],
                         free_tail_crinkle=tail['tail_crinkle'])
            # the follow numbers of the same chain's tip, free (velocity scales 1) and carried at the strip's own
            # velocity scales: what a free end does with this body motion, and what the carry alone makes of it
            k = min(FOLLOW_TIP_ROWS, len(Rr))
            cbody = np.stack([from_frame(frame_tm[t], Rr[-k:].mean(0)[None])[0] for t in range(len(frame_tm))])

            def chain_tip(C):
                return np.stack([from_frame(frame_tm[t], C[t, -k:].mean(0)[None])[0] for t in range(len(C))])

            ff = follow_numbers(chain_tip(fc), cbody, fs)
            curve.update(free_follow=ff['follow'], free_shake_cm=ff['shake_cm'])
            if scales is not None and min(scales) < 1.0:
                curve['carry_follow'] = follow_numbers(chain_tip(free_chain(Rr, frame_tm, fs, scales=scales)),
                                                       cbody, fs)['follow']
    return dict(curve, **{
        'frames': len(ks), 'bins': B, 'held': int(len(held)), 'particles': int(len(md)),
        'straight_p50': float(np.median(st)), 'straight_p10': float(np.percentile(st, 10)),
        'straight_skin_p50': float(np.median(stk)),
        'tip_hf_cm': hf_cm(tip, fs), 'mid_hf_cm': hf_cm(mid, fs), 'up_hf_cm': hf_cm(up, fs),
        'held_hf_cm': hf_cm(held_b, fs), 'frame_bone_hf_cm': fb_cm, 'frame_bone_hf_deg': fb_deg,
        'worst_shake': worst_frames(shake, list(ks), top),
        'bend_p50_deg': float(np.median(bd)), 'bend_p90_deg': float(np.percentile(bd, 90)),
        'bend_skin_p50_deg': float(np.median(bdk)),
        'kink_sd_deg': float(np.std(kink)), 'kink_p50_deg': float(np.median(kink)),
        'lag_frames': int(L), 'lag_corr': float(corr),
        'tip_hf': hf_share(acc_tip, fs), 'mid_hf': hf_share(second(mid, fs), fs),
        'tip_flips_s': flips_per_s(tip, fs), 'mid_flips_s': flips_per_s(mid, fs),
        'held_hf': hf_share(second(held_b, fs), fs), 'frame_bone_hf': hf_share(second(fpos, fs), fs),
        'skin_tip_hf': hf_share(second(tipk, fs), fs),
        'worst': worst_frames(hf_acc, list(ks)[1:-1], top),
        'own': own_share(central(tipw, fs), central(tipk, fs)),
        'swing_cm': float(np.linalg.norm(np.percentile(tip, 95, axis=0) - np.percentile(tip, 5, axis=0))),
        'overshoot_s': reversals_per_s(tip, fs),
    })


def _asset(sample, name):
    for a in (sample.get('cloth_state') or {}).get('assets') or []:
        if a.get('name') == name:
            return a
    return None


def load(capture, body):
    """The body's samples, last per frame, sorted by k."""
    with open(os.path.join(capture, 'samples.json')) as f:
        d = json.load(f)
    by = {}
    for s in d.get(body) or []:
        by[s['k']] = s
    return [by[k] for k in sorted(by)]


def strip_assets(samples):
    names = set()
    for s in samples:
        for a in (s.get('cloth_state') or {}).get('assets') or []:
            if str(a.get('name', '')).startswith('MT_Strap_'):
                names.add(a['name'])
    return sorted(names)


def velocity_scales(samples, name):
    """(linear, angular) velocity scales the asset's cloth ran with, from the first sample whose cloth readback
    (cloth_state.solver.cloths) names it; None when no readback has it. A per-axis linear scale reads as its least."""
    for s in samples:
        for c in (((s.get('cloth_state') or {}).get('solver') or {}).get('cloths') or []):
            if c.get('asset') != name or 'angular_velocity_scale' not in c:
                continue
            lin = c.get('linear_velocity_scale')
            lin = min(lin) if isinstance(lin, list) and lin else lin
            if isinstance(lin, (int, float)):
                return float(lin), float(c['angular_velocity_scale'])
    return None


def contiguous(samples, fs=FPS):
    """The leading run of samples whose recorded times ('t') step by one frame (within half a frame): every number
    here differentiates at a fixed 1/fs, so a sample after a gap (a take's last sample can come two frames on) would
    read as a jump. Samples without times are kept as they are."""
    out = list(samples[:1])
    for a, b in zip(samples, samples[1:]):
        ta, tb = a.get('t'), b.get('t')
        if isinstance(ta, (int, float)) and isinstance(tb, (int, float)) and abs((tb - ta) * fs - 1.0) > 0.5:
            break
        out.append(b)
    return out


def score_capture(capture, body='Grux', assets=None, frame_bone='belt', top=5, parent_bone='pelvis'):
    """{asset: score_strip numbers} of one capture; frames without the asset's particles are left out, and the take
    is read up to its first gap in time (contiguous)."""
    samples = load(capture, body)
    out = {}
    for name in assets or strip_assets(samples):
        fr = contiguous([s for s in samples
                         if (_asset(s, name) or {}).get('sim_xyz') and frame_bone in (s.get('tm') or {})])
        if len(fr) < 8:
            out[name] = {'error': 'only %d frames with particles (render with --cloth-particles)' % len(fr)}
            continue
        first = _asset(fr[0], name)
        sim = np.array([np.reshape(_asset(s, name)['sim_xyz'], (-1, 3)) for s in fr])
        skin = np.array([np.reshape(_asset(s, name)['xyz'], (-1, 3)) for s in fr])
        tm = np.array([s['tm'][frame_bone] for s in fr])
        par = np.array([s['tm'][parent_bone] for s in fr]) if all(parent_bone in s['tm'] for s in fr) else None
        out[name] = score_strip([s['k'] for s in fr], sim, skin, first['max_distance'], tm, top=top, parent_tm=par,
                                scales=velocity_scales(fr, name))
    return out


# the headline columns: the wire (straight, kink_sd, lag/lag_corr), the shake (the *_hf_cm, flips), own accord (own,
# swing, overshoot); the acceleration spectra shares and the skinned references beside them
COLUMNS = (('straight_p50', '%.3f'), ('straight_skin_p50', '%.3f'), ('kink_sd_deg', '%.1f'), ('lag_frames', '%d'),
           ('lag_corr', '%.2f'), ('tip_hf_cm', '%.2f'), ('mid_hf_cm', '%.2f'), ('up_hf_cm', '%.2f'),
           ('held_hf_cm', '%.2f'), ('frame_bone_hf_cm', '%.2f'), ('frame_bone_hf_deg', '%.2f'), ('tip_flips_s', '%.1f'),
           ('tip_hf', '%.2f'), ('skin_tip_hf', '%.2f'), ('own', '%.2f'), ('swing_cm', '%.0f'), ('overshoot_s', '%.2f'))
# the retained-curvature columns, a line of their own under each strip
CURVE_COLUMNS = (('rest_corr', '%.2f'), ('bend_x_rest', '%.2f'), ('free_bend_x', '%.2f'), ('crinkle', '%.1f'),
                 ('crinkle_rest', '%.1f'), ('free_crinkle', '%.1f'), ('arc_x_rest', '%.3f'), ('free_rest_corr', '%.2f'))
# the like-for-like shape numbers over the same arc from the tip, a line of their own
TAIL_COLUMNS = (('tail_cm', '%.0f'), ('tail_shape_cm', '%.2f'), ('free_tail_shape_cm', '%.2f'), ('tail_bend_x', '%.2f'),
                ('free_tail_bend_x', '%.2f'), ('tail_crinkle', '%.1f'), ('tail_crinkle_rest', '%.1f'),
                ('free_tail_crinkle', '%.1f'), ('tail_hook', '%d'))
# does the tip pick up the body's motion directly (world space, above FOLLOW_HZ), a line of its own
FOLLOW_COLUMNS = (('follow', '%.2f'), ('free_follow', '%.2f'), ('carry_follow', '%.2f'), ('follow_c', '%.2f'),
                  ('follow_v', '%.2f'), ('follow_lag', '%d'), ('own_cm', '%.2f'), ('shake_cm', '%.2f'),
                  ('free_shake_cm', '%.2f'))


def lines(capture, res):
    out = ['CLOTH_STRIP %s' % os.path.basename(os.path.normpath(capture))]
    out.append('  %-28s ' % 'asset' + ' '.join('%10s' % k[:10] for k, _f in COLUMNS))
    for name, r in sorted(res.items()):
        if 'error' in r:
            out.append('  %-28s %s' % (name, r['error']))
            continue
        out.append('  %-28s ' % name + ' '.join('%10s' % (f % r[k]) for k, f in COLUMNS))
        out.append('  %-28s shake frames (k, cm above %.0f Hz): %s; hf accel frames (k, cm/s^2): %s'
                   % ('', HF_HZ, r['worst_shake'], r['worst']))
        if 'rest_corr' in r:
            out.append('  %-28s curve: ' % '' + ' '.join('%s %s' % (k, f % r[k]) for k, f in CURVE_COLUMNS if k in r))
        if 'tail_shape_cm' in r:
            out.append('  %-28s tail: ' % '' + ' '.join('%s %s' % (k, f % r[k]) for k, f in TAIL_COLUMNS if k in r))
        if 'follow' in r:
            out.append('  %-28s follow: ' % '' + ' '.join('%s %s' % (k, f % r[k]) for k, f in FOLLOW_COLUMNS
                                                          if k in r))
    return out


def main(argv):
    caps = [a for a in argv if not a.startswith('--')]
    opt = {a: argv[i + 1] for i, a in enumerate(argv) if a.startswith('--') and i + 1 < len(argv)}
    for k in ('--body', '--assets', '--frame-bone', '--json', '--frames-top'):
        if k in opt and opt[k] in caps:
            caps.remove(opt[k])
    if not caps:
        print(__doc__)
        return 2
    allres = {}
    for c in caps:
        res = score_capture(c, opt.get('--body', 'Grux'),
                            [a for a in opt['--assets'].split(',') if a] if '--assets' in opt else None,
                            opt.get('--frame-bone', 'belt'), int(opt.get('--frames-top', 5)))
        allres[os.path.basename(os.path.normpath(c))] = res
        for line in lines(c, res):
            print(line)
    if '--json' in opt:
        with open(opt['--json'], 'w') as f:
            json.dump(allres, f, indent=1, sort_keys=True)
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
