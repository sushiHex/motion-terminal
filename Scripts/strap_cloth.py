"""Can a hero's thin straps (bone-chain driven ribbons) be simulated as mesh cloth instead? The read-only probe.

    python Scripts/strap_cloth.py --hero ParagonGrux                       # editor up; nothing is set or saved
    python Scripts/strap_cloth.py --hero ParagonGrux --prefix loin_cloth_ --dominance 0.5
    python Scripts/strap_cloth.py --hero ParagonGrux --plan        # each strap's held band by the rule, read-only
    python Scripts/strap_cloth.py --hero ParagonGrux --build [--chain C | --chains a,b] [--enable | --disable]
        [--knot-free | --knot-held] [--bending '{"stiffness": s, "flatness": 1}' | --bending none]
        # the ribbons bend by elements (bending_spec). A flag left out keeps what the profile's record says
        # (build_options: enabled, knot, bending), so a plain --build rebuilds the recorded set-up
    python Scripts/strap_cloth.py --hero ParagonGrux --enable | --disable      # whether reviews render it
    python Scripts/strap_cloth.py --hero ParagonGrux --report <review dir> [--frames 27-36]

Why: three skinned bones per strap cannot both wrap a lifted thigh and stay clear of it (the first ~42 cm span is one
straight chord); a deforming simulation mesh can, if the strap's own geometry has the rows to bend on. A clothing
asset is built from ONE WHOLE SECTION of the imported model (UClothingAssetFactory::CreateFromSkeletalMesh ->
ImportToLodInternal, ClothingAssetFactory.cpp 131-209, 324-534): every vertex of that section becomes a particle
(welded by equal position), any degenerate welded triangle refuses the whole import, and the section must not be
bound to a clothing asset already. Painted max distance 0 keeps a particle kinematic, and a render vertex whose
three particles are all kinematic keeps its own skin (ClothingMeshUtils.cpp 1150-1190), so the rest of a shared
section (belt, packs) stays skinned.

What it reads, per strap (a connected piece of the section's triangles whose vertices are skinned to the strap
bones; the chain named by its most weighted bone with the _NN index dropped):
  - the section: index, material slot, vertices, triangles, unique positions (= particles), degenerate triangles,
    the clothing asset already bound ("" when free), whether a clothing asset already covers these vertices
  - the strap: vertices (welded), triangles, length / width / thickness (principal axes of its rest positions),
    rows along its length and the spacing between them, vertices across, coincident (double-sided) triangles
  - wrap: the longest along-length spacing that can follow a thigh of the profile's fitted radius within TOL_CM
    (chord sagitta: 2 sqrt(2 r tol - tol^2)); a strap spaced coarser cannot wrap the thigh whatever simulates it

UHeroDynamicsTools.SectionSkin gives sections and triangles (needs the plugin rebuilt with it); without it the probe
falls back to UHeroDynamicsTools.SkinPoints per chain (positions only: no section, no triangles, rows still read).
Prints STRAP_CLOTH lines and writes Saved/MotionTerminalTests/strap_cloth_<Rig>.json.
"""
import json
import math
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import strap_ribbon  # noqa: E402

DOMINANCE = 0.5      # a vertex belongs to the straps when at least this share of its weight is on strap bones
WELD_CM = 0.01       # positions closer than this are one vertex (the factory welds equal positions only)
ROW_GAP_CM = 0.5     # projections on the strap's length closer than this are one row
TOL_CM = 1.0         # how far a chord may cut into a thigh it wraps
DEGENERATE_CM2 = 1e-4


def chain_of(bone):
    """'loin_cloth_fr_l_02' -> 'loin_cloth_fr_l' (the strap a bone belongs to)."""
    return re.sub(r'_\d+$', '', bone or '')


def wrap_spacing_cm(radius_cm, tol_cm=TOL_CM):
    """The longest straight span that stays within tol_cm of a circle of radius_cm it wraps (the chord whose sagitta
    is tol_cm)."""
    if radius_cm <= 0 or tol_cm <= 0:
        return 0.0
    t = min(tol_cm, radius_cm)
    return 2.0 * math.sqrt(2.0 * radius_cm * t - t * t)


def _sub(a, b):
    return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def principal_axes(points):
    """(centroid, [axis0, axis1, axis2]) by decreasing spread: power iteration on the covariance with deflation."""
    n = len(points)
    c = [sum(p[i] for p in points) / n for i in range(3)]
    cov = [[sum((p[i] - c[i]) * (p[j] - c[j]) for p in points) / n for j in range(3)] for i in range(3)]
    axes = []
    for k in range(3):
        if k == 2:
            v = _cross(axes[0], axes[1])
        else:
            v = [1.0, 0.7, 0.3] if k == 0 else _cross(axes[0], [0.3, 0.2, 1.0])
            if _dot(v, v) < 1e-12:
                v = _cross(axes[0], [1.0, 0.0, 0.0])
            for _ in range(200):
                w = [sum(cov[i][j] * v[j] for j in range(3)) for i in range(3)]
                for a in axes:
                    d = _dot(w, a)
                    w = [w[i] - d * a[i] for i in range(3)]
                norm = math.sqrt(_dot(w, w))
                if norm < 1e-12:
                    w = v
                    norm = math.sqrt(_dot(w, w))
                v = [x / norm for x in w]
        norm = math.sqrt(_dot(v, v))
        axes.append([x / norm for x in v])
    return c, axes


def weld(points, tol=WELD_CM):
    """(ids, uniques): ids[i] the welded index of points[i]."""
    grid, ids, uniq = {}, [], []
    for p in points:
        key = tuple(int(math.floor(x / tol)) for x in p)
        hit = None
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for dz in (-1, 0, 1):
                    for u in grid.get((key[0] + dx, key[1] + dy, key[2] + dz), ()):
                        if math.dist(uniq[u], p) <= tol:
                            hit = u
                            break
                    if hit is not None:
                        break
                if hit is not None:
                    break
            if hit is not None:
                break
        if hit is None:
            hit = len(uniq)
            uniq.append(list(p))
            grid.setdefault(key, []).append(hit)
        ids.append(hit)
    return ids, uniq


def rows_along(points, axis, gap=ROW_GAP_CM):
    """The row centres along axis (projections closer than gap merged), sorted."""
    proj = sorted(_dot(p, axis) for p in points)
    rows, cur = [], [proj[0]] if proj else []
    for x in proj[1:]:
        if x - cur[-1] > gap:
            rows.append(sum(cur) / len(cur))
            cur = [x]
        else:
            cur.append(x)
    if cur:
        rows.append(sum(cur) / len(cur))
    return rows


def measure(points, tris=None):
    """One strap's geometry from its rest positions (and triangles over them, indices into points, optional)."""
    ids, uniq = weld(points)
    out = {'vertices': len(points), 'welded': len(uniq)}
    if len(uniq) < 3:
        return dict(out, length_cm=0.0, width_cm=0.0, thickness_cm=0.0, rows=len(uniq), spacing_max_cm=None,
                    spacing_p50_cm=None, across=None)
    c, axes = principal_axes(uniq)
    ext = []
    for a in axes:
        pr = [_dot(_sub(p, c), a) for p in uniq]
        ext.append(max(pr) - min(pr))
    rows = rows_along(uniq, axes[0])
    gaps = sorted(b - a for a, b in zip(rows, rows[1:]))
    out.update(length_cm=round(ext[0], 2), width_cm=round(ext[1], 2), thickness_cm=round(ext[2], 2), rows=len(rows),
               spacing_max_cm=round(gaps[-1], 2) if gaps else None,
               spacing_p50_cm=round(gaps[len(gaps) // 2], 2) if gaps else None,
               across=round(len(uniq) / float(len(rows)), 2))
    if tris is not None:
        # degenerate as the factory judges it: on positions welded only when equal (here to the record's 0.001 cm
        # rounding), not on the 0.01 cm weld used for shape; SectionSkin's own count is the authoritative one
        exact, exact_pts = weld(points, 1e-6)
        seen, coincident, degenerate, edge_max = set(), 0, 0, 0.0
        for t in tris:
            e = [exact_pts[exact[i]] for i in t]
            n = _cross(_sub(e[1], e[0]), _sub(e[2], e[0]))
            degenerate += 1 if _dot(n, n) <= DEGENERATE_CM2 ** 2 else 0
            w = tuple(sorted(ids[i] for i in t))
            if len(set(w)) < 3:
                continue
            a, b, d = (uniq[i] for i in w)
            coincident += 1 if w in seen else 0
            seen.add(w)
            for x, y in ((a, b), (b, d), (d, a)):
                edge_max = max(edge_max, abs(_dot(_sub(y, x), axes[0])))
        # closed: every edge (on the factory's exact weld, the particles it makes) shared by exactly two triangles.
        # A closed strap simulates as a hollow beam: a closed triangulated surface whose edge lengths are held
        # cannot bend (it keeps its rest curve), and edges soft enough to bend it let it stretch and crumple
        edges = {}
        for t in tris:
            e = [exact[i] for i in t]
            for a, b in ((e[0], e[1]), (e[1], e[2]), (e[2], e[0])):
                if a != b:
                    k = (min(a, b), max(a, b))
                    edges[k] = edges.get(k, 0) + 1
        boundary = sum(1 for n in edges.values() if n == 1)
        out.update(triangles=len(tris), coincident_triangles=coincident, degenerate_triangles=degenerate,
                   edge_along_max_cm=round(edge_max, 2), boundary_edges=boundary,
                   closed=bool(edges) and all(n == 2 for n in edges.values()))
    return out


def islands(n, tris):
    """Connected pieces of the triangles (indices < n): [[triangle index, ...], ...]."""
    parent = list(range(n))

    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    for t in tris:
        for v in t[1:]:
            parent[find(v)] = find(t[0])
    groups = {}
    for k, t in enumerate(tris):
        groups.setdefault(find(t[0]), []).append(k)
    return list(groups.values())


def ribbon_summary(points, tris):
    """The ribbon a strap piece simulates on (strap_ribbon.derive), without its geometry; a piece the derivation
    refuses reads kind 'error' with why."""
    try:
        return strap_ribbon.summary(strap_ribbon.derive(points, tris))
    except ValueError as exc:
        return {'kind': 'error', 'why': str(exc)}


def strap_mesh(section, dominance=DOMINANCE):
    """(points, tris) of a SectionSkin section's strap: its vertices on the bones (share at least dominance) and the
    triangles with every corner among them (what SplitSection moves into the strap's own section), indices into
    points."""
    if not section.get('picked'):
        return [], []
    keep = [i for i in range(len(section['verts'])) if section['share'][i] >= dominance]
    remap = {i: k for k, i in enumerate(keep)}
    local = {v: i for i, v in enumerate(section['verts'])}
    flat = section.get('tris') or []
    tris = []
    for k in range(0, len(flat), 3):
        t = [local.get(v) for v in flat[k:k + 3]]
        if None not in t and all(i in remap for i in t):
            tris.append([remap[i] for i in t])
    return [section['xyz'][3 * i:3 * i + 3] for i in keep], tris


def strap_ribbon_spec(section, dominance=DOMINANCE):
    """What a strap's clothing asset simulates on: for a tube strap the ribbon (strap_ribbon.derive: its particles,
    triangles and rows, plus its summary), for a sheet or flat strap only the summary (kind 'sheet' / 'flat': the
    section simulates as itself). A section read without its triangles, or a strap the derivation refuses, raises:
    a tube must never fall back to simulating as itself."""
    points, tris = strap_mesh(section, dominance)
    if not tris:
        raise ValueError('section %s: no strap triangles read (SectionSkin without "tris"?)' % section.get('section'))
    rib = strap_ribbon.derive(points, tris)
    if rib['kind'] != 'tube':
        return strap_ribbon.summary(rib)
    # the binding the engine should make, mirrored on the section's own vertices: how far off the ribbon each rides
    # (the build checks the engine's against it) and how many lie past their triangle's edges (a knot, a flap)
    emb = strap_ribbon.embed(weld(points, 1e-6)[1], rib['xyz'], rib['tris'])
    return dict(strap_ribbon.summary(rib), xyz=rib['xyz'], tris=rib['tris'], rows=rib['rows'],
                bind_max_cm=round(max(abs(e[2]) for e in emb), 3),
                bind_outside=sum(1 for e in emb if min(e[1]) < -0.01))


def analyse_sections(got, dominance=DOMINANCE):
    """The straps found in a SectionSkin report: [{'chain', 'section', ...measure}] plus the sections they sit in."""
    straps, sections = [], []
    for s in got.get('sections') or []:
        if not s.get('picked'):
            continue
        verts = s['verts']
        local = {v: i for i, v in enumerate(verts)}
        xyz = [s['xyz'][3 * i:3 * i + 3] for i in range(len(verts))]
        flat = s['tris']
        tris = [[local[flat[k]], local[flat[k + 1]], local[flat[k + 2]]] for k in range(0, len(flat), 3)]
        strap_tris = [t for t in tris if all(s['share'][i] >= dominance for i in t)]
        # connected through welded positions: a UV or hard-normal seam splits a vertex, not the strap
        wid, _u = weld(xyz)
        found = []
        for group in islands(len(verts), [[wid[i] for i in t] for t in strap_tris]):
            ts = [strap_tris[k] for k in group]
            members = sorted({i for t in ts for i in t})
            remap = {v: i for i, v in enumerate(members)}
            weights = {}
            for i in members:
                b = s['top_bone'][i]
                weights[chain_of(b)] = weights.get(chain_of(b), 0) + 1
            chain = max(sorted(weights), key=lambda k: weights[k])
            # the strap's edge to the rest of the section: its vertices on a triangle that also has a non-strap vertex
            border = sorted({i for t in tris if any(s['share'][j] < dominance for j in t) for i in t
                             if s['share'][i] >= dominance and i in remap})
            m = measure([xyz[i] for i in members], [[remap[i] for i in t] for t in ts])
            m['ribbon'] = ribbon_summary([xyz[i] for i in members], [[remap[i] for i in t] for t in ts])
            top = max(xyz[i][2] for i in members)
            # the border is where the strap joins the rest of the section: the attach candidates, recorded with their
            # bones so their depth in the thigh can be measured per frame before anything is pinned there
            m.update(chain=chain, section=s['section'], border=len(border),
                     border_below_top_cm=round(max((top - xyz[i][2] for i in border), default=0.0), 2),
                     top_z=round(top, 2), border_xyz=[xyz[i] for i in border],
                     border_bones=sorted({s['top_bone'][i] for i in border}))
            found.append(m)
        straps.extend(found)
        sections.append({k: s.get(k) for k in ('section', 'material_slot', 'material', 'vertices', 'triangles',
                                               'unique_positions', 'degenerate_triangles', 'cloth_asset', 'disabled',
                                               'original_section', 'chunked_parent', 'picked')})
    return straps, sections


def verdict(straps, sections, assets, radius_cm, tol_cm=TOL_CM):
    """[(ok, line)]: what decides whether whole-section cloth can carry these straps."""
    out = []
    wrap = wrap_spacing_cm(radius_cm, tol_cm)
    for st in straps:
        # the coarser of the row spacing and the longest triangle edge along the strap: staggered or curved rows can
        # hide a long edge from the row reading
        sp = max((x for x in (st.get('spacing_max_cm'), st.get('edge_along_max_cm')) if x is not None), default=None)
        out.append((sp is not None and sp <= wrap,
                    '%s: rows %s, longest span along %s cm (wrap limit %.1f cm on a %.1f cm thigh within %.1f cm; a '
                    'circle-chord estimate, not a clearance proof)' % (st['chain'], st['rows'], sp, wrap, radius_cm,
                                                                      tol_cm)))
        if st.get('section') is not None:
            out.append((bool(st.get('border')), '%s: %s vertices join the rest of section %s (an unattached piece '
                        'has nothing to pin)' % (st['chain'], st.get('border'), st['section'])))
        rib = st.get('ribbon') or {}
        if rib.get('kind') == 'tube':
            # a tube (closed, or open only at its ends) simulates on the ribbon derived from it, the tube bound to it
            out.append((True, '%s: %s; the tube drawn on it (%s rows %.2f cm apart, %.2f x %.2f cm across)'
                        % (st['chain'], rib['why'], rib['row_count'], rib['spacing_cm'], rib['width_cm'],
                           rib['thickness_cm'])))
        elif st.get('closed'):
            out.append((False, '%s: a closed surface (no boundary edge) and no ribbon derived from it (%s): as cloth '
                        'from its own vertices it is a hollow beam that keeps its rest curve, or with soft edges '
                        'stretches and crumples' % (st['chain'], rib.get('why') or 'no triangles read')))
    for s in sections:
        free = not s.get('cloth_asset') and not s.get('disabled')
        out.append((free, 'section %s (%s) %s' % (s['section'], s.get('material_slot'),
                                                   'is free to carry a clothing asset' if free else
                                                   'already carries %r or is disabled' % s.get('cloth_asset'))))
        out.append((not s.get('degenerate_triangles'),
                    'section %s: %s degenerate welded triangles (any one refuses the import)'
                    % (s['section'], s.get('degenerate_triangles'))))
    for a in assets or []:
        # weight on the strap bones, not proof the asset covers the strap's vertices in space: a hint only
        out.append((not a.get('on_bones'), 'clothing asset %s: %s of %s particles weighted to the strap bones'
                    % (a['name'], a.get('on_bones'), a.get('particles'))))
    return out


def strap_bones(profile, prefix):
    """The profile's simulated bones whose name starts with prefix, grouped by chain: {chain: [bone, ...]}."""
    out = {}
    for c in profile.get('chains') or []:
        for b in c.get('bones') or []:
            if b.startswith(prefix):
                out.setdefault(chain_of(b), []).append(b)
    return {k: sorted(v) for k, v in sorted(out.items())}


def thigh_radius_cm(profile):
    """The thighs' fitted median radius (the smaller of the two): what a strap must wrap."""
    fitted = (profile.get('colliders') or {}).get('fitted') or {}
    rs = [fitted[b]['radius_p50_cm'] for b in ('thigh_l', 'thigh_r') if 'radius_p50_cm' in (fitted.get(b) or {})]
    return min(rs) if rs else None


def _json(got):
    return json.loads(got) if isinstance(got, str) else got


def _true(got):
    """An editor call's boolean answer (the bridge may hand it back as text)."""
    return got is True or got == 'True'


# --- the experiment: the straps as cloth on a project-owned duplicate ---------------------------------------------
#
# The licensed mesh is never edited. A duplicate under /Game/MT/<short>/ (git-ignored) gets each strap's triangles
# moved into a section of its own (UHeroDynamicsTools.SplitSection: the source section's degenerate triangles stay
# behind), a clothing asset made from each such section with the hero's garment configs (CreateSectionCloth), and
# their particles painted by rule (held_band, plan_pins). One section and one asset per strap: a clothing asset LOD
# binds one section (ClothingAsset.cpp 587-608), each strap is its own disconnected piece, and the review reads the
# penetration per cloth section, so per strap. The profile's secondary.strap_cloth says whether the review renders the
# duplicate; absent or enabled False (every hero by default) changes nothing.
#
# A tube strap (a closed surface, or one open only at its ends) is not simulated on its own vertices: that is a
# hollow beam, rigid in bending while its edges hold (research/strap-cloth-config.md, round 17). Its asset is built by
# CreateRibbonCloth on the ribbon strap_ribbon.derive reads off the section (one row per ring, two particles across on
# the mid-surface), and the tube is bound to it and drawn at its distance. The paint, the falloff, the ride and the
# strap config all act on the asset's particles, so they act on the ribbon unchanged. A sheet or flat strap keeps
# CreateSectionCloth.

PIN_ROWS = 2              # at least this many rows held at the top: one row pins a point, two pin a direction
FOOTPRINT_PAD_CM = 2.0    # belt vertices this far outside the strap's cross-section still count as over it
BAND_MAX_SHARE = 0.25     # the held band never takes more than this share of the strap's length


def duplicate_path(short):
    return '/Game/MT/%s/SK_MT_%s_StrapCloth' % (short, short)


def asset_name(chain):
    return 'MT_Strap_%s' % chain


def body_side_weights(weights, strap_bones, rebind):
    """The skin a split border vertex keeps on the body's side (UHeroDynamicsTools.SplitSection, the same rule): its
    {bone: weight} without the strap bones' influences (nothing drives them for the body once the strap is cloth),
    renormalised; wholly `rebind` when nothing else is left. A vertex on the strap bones alone thus goes to `rebind`
    as before the split, and one the body shares keeps the body's own bones. Never on a strap bone, so the build's
    check (_strap_mismatch: no vertex left at DOMINANCE or more on them) holds."""
    kept = {b: w for b, w in weights.items() if w > 0 and b not in set(strap_bones)}
    total = sum(kept.values())
    return {b: w / total for b, w in kept.items()} if total > 0 else {rebind: 1.0}


def setting(profile):
    """The profile's strap cloth record (secondary.strap_cloth), or None."""
    return ((profile or {}).get('secondary') or {}).get('strap_cloth')


def enabled_setting(profile):
    """The record when the review is to render the duplicate, else None."""
    s = setting(profile)
    return s if s and s.get('enabled') and s.get('mesh') else None


def record_assets(rec):
    """The clothing assets a record made (one per strap; a one-strap record names one)."""
    rec = rec or {}
    return list(rec.get('assets') or ([rec['asset']] if rec.get('asset') else []))


# Settings accepted on renders of the duplicate alone, kept in its record (secondary.strap_cloth) like its config:
# component_garment, garment keys laid over secondary.garment for the whole component; cloth_ride, the
# secondary.cloth_ride the duplicate's renders run with. A rebuild keeps them (record).
DUPLICATE_KEYS = ('component_garment', 'cloth_ride')


def on_mesh(profile, mesh):
    """The profile as a render of `mesh` reads it: when `mesh` is the enabled strap cloth duplicate, its record's
    component_garment laid over secondary.garment and its cloth_ride in place of secondary.cloth_ride; for any other
    mesh (the hero's own, a licensed one, None) the profile unchanged, so what was accepted on the duplicate's renders
    reaches nothing else."""
    rec = enabled_setting(profile)
    if not rec or mesh is None or str(mesh).split('.')[0] != rec['mesh'] or not any(k in rec for k in DUPLICATE_KEYS):
        return profile
    sec = dict(profile.get('secondary') or {})
    if rec.get('component_garment'):
        cg = rec['component_garment']
        if not isinstance(cg, dict) or 'tuned' in cg:
            raise ValueError('secondary.strap_cloth.component_garment must be {garment key: value}, got %r' % (cg,))
        sec['garment'] = dict(sec.get('garment') or {}, **cg)
    if 'cloth_ride' in rec:
        sec['cloth_ride'] = rec['cloth_ride']
    return dict(profile, secondary=sec)


def review_mesh(hero):
    """The mesh a review renders for a hero: the strap cloth duplicate when its profile setting is enabled, else the
    hero's own mesh."""
    s = enabled_setting(hero.get('profile'))
    return s['mesh'] if s else hero['mesh']


def strap_axis(points):
    """(centroid, unit axis along the strap pointing from its bottom to its top): the principal axis, turned so the
    end with the higher Z is the top."""
    c, axes = principal_axes(points)
    a = axes[0]
    proj = [_dot(_sub(p, c), a) for p in points]
    hi = max(range(len(points)), key=lambda i: proj[i])
    lo = min(range(len(points)), key=lambda i: proj[i])
    if points[hi][2] < points[lo][2]:
        a = [-x for x in a]
    return c, a


def cross_sections(points, spacing_cm):
    """Per row along the strap, the cross-section's width and thickness (the row's own principal extents): the
    strap's real width and thickness, where the whole strap's principal axes also read its hang's curve."""
    c, a = strap_axis(points)
    rows = rows_along(points, a)
    out = []
    half = min(max(spacing_cm, ROW_GAP_CM), ROW_GAP_CM * 2) / 2.0
    for r in rows:
        # the row's points flattened onto the plane across the strap, so its run along the strap is not read as width
        flat = [_sub(p, [x * (_dot(p, a) - r) for x in a]) for p in points if abs(_dot(p, a) - r) <= half]
        _wid, uniq = weld(flat)
        if len(uniq) < 2:
            continue
        if len(uniq) == 2:                       # a flat ribbon's row: its two edges
            ext = [math.dist(uniq[0], uniq[1]), 0.0]
        else:
            rc, ax = principal_axes(uniq)
            ext = []
            for k in (0, 1):
                pr = [_dot(_sub(p, rc), ax[k]) for p in uniq]
                ext.append(max(pr) - min(pr))
        out.append({'at': round(r, 2), 'verts': len(uniq), 'width_cm': round(ext[0], 2), 'thickness_cm': round(ext[1], 2)})
    return out


def _median(xs):
    xs = sorted(xs)
    return xs[len(xs) // 2] if xs else None


def collision_thickness(garment_thickness_cm, sections):
    """The strap's collision thickness: the garment's own, never more than half the strap's median cross-section
    thickness... or half its width when it is a flat ribbon (thickness ~0): what keeps a particle on one face from
    reaching past the other."""
    th = _median([s['thickness_cm'] for s in sections])
    wd = _median([s['width_cm'] for s in sections])
    half = (th if th and th > 0.2 else wd or 0.0) / 2.0
    return round(min(garment_thickness_cm, half), 2) if half > 0 else garment_thickness_cm


def held_band(points, belt, spacing_cm, length_cm, belt_centre=None):
    """(band_cm, record): how far below the strap's top its particles are held kinematic.

    The rows the belt covers from outside. belt: the belt bone's triangles ([[p, p, p], ...]; a lone vertex is a
    triangle of one point repeated). In the strap's own frame (its axis; outward, horizontal and square to the axis,
    from the belt's centre, the middle of its bounding box, to the strap's top; sideways, square to both) a triangle
    covers a row when it spans the row along the axis (within half a row), overlaps the strap sideways (within
    FOOTPRINT_PAD_CM), and lies farther out than the strap does at that height: in front of it, however far. From the
    top down the covered rows are held, stopping at the first one not covered: hidden by the belt and riding it there,
    free below to meet the legs. At least PIN_ROWS rows, at most BAND_MAX_SHARE of the length. The record also counts
    the belt triangles beside or behind the strap (near it but not in front: a buckle, a pack, the belt's inside) and
    their deepest reach below the top ('near_cm'), what a footprint-only reading took for cover."""
    c, a = strap_axis(points)
    proj = [_dot(p, a) for p in points]
    top = max(proj)
    rows_min = (PIN_ROWS - 0.5) * spacing_cm
    cap = BAND_MAX_SHARE * length_cm
    tops = [p for p, x in zip(points, proj) if top - x <= spacing_cm / 2.0]
    centre = [sum(p[k] for p in tops) / len(tops) for k in range(3)]
    tris = [t for t in belt or ()]
    flat = [p for t in tris for p in t]
    if belt_centre is None and flat:
        belt_centre = [(min(p[k] for p in flat) + max(p[k] for p in flat)) / 2.0 for k in range(3)]
    out_dir = side = None
    if belt_centre is not None:
        o = _sub(centre, belt_centre)
        o = [o[0], o[1], 0.0]
        o = _sub(o, [x * _dot(o, a) for x in a])
        n = math.sqrt(_dot(o, o))
        if n > 1e-6:
            out_dir = [x / n for x in o]
            side = _cross(a, out_dir)
    near, front = [], []
    if out_dir is not None:
        def frame(p):
            d = _sub(p, centre)
            return _dot(p, a), _dot(d, out_dir), _dot(d, side)
        strap = [frame(p) for p in points]
        s_lo = min(f[2] for f in strap) - FOOTPRINT_PAD_CM
        s_hi = max(f[2] for f in strap) + FOOTPRINT_PAD_CM
        for t in tris:
            fs = [frame(p) for p in t]
            x_lo, x_hi = min(f[0] for f in fs), max(f[0] for f in fs)
            if x_lo > top + spacing_cm / 2.0 or top - x_hi > cap:      # above the strap, or below the cap
                continue
            if max(f[2] for f in fs) < s_lo or min(f[2] for f in fs) > s_hi:
                continue
            near.append((x_lo, x_hi))
            # in front: the triangle's nearest corner farther out than the strap reaches over the triangle's span
            reach_out = [f[1] for f in strap if x_lo - spacing_cm <= f[0] <= x_hi + spacing_cm]
            if reach_out and min(f[1] for f in fs) > max(reach_out):
                front.append((x_lo, x_hi))
    covered_cm = 0.0
    for r in sorted(rows_along(points, a), reverse=True):
        if not any(lo - spacing_cm / 2.0 <= r <= hi + spacing_cm / 2.0 for lo, hi in front):
            break
        covered_cm = top - r + spacing_cm / 2.0
    band = min(max(rows_min, covered_cm), cap)
    why = ('the belt covers %.2f cm of it from outside (%d belt triangles in front)' % (covered_cm, len(front))
           if covered_cm > rows_min else
           '%d rows of %.2f cm (the belt covers %.2f cm from outside)' % (PIN_ROWS, spacing_cm, covered_cm))
    if band < max(rows_min, covered_cm):
        why += ', capped at %.0f%% of the length' % (100 * BAND_MAX_SHARE)
    near_cm = max((top - lo for lo, _hi in near), default=0.0)
    return round(band, 2), {'band_cm': round(band, 2), 'why': why, 'covered_cm': round(covered_cm, 2),
                            'front': len(front), 'beside_or_behind': len(near) - len(front),
                            'near_cm': round(min(near_cm, cap), 2), 'rows_min_cm': round(rows_min, 2)}


def belt_triangles(belt_skin, skip_slots=()):
    """The belt bone's triangles (every corner with share at least DOMINANCE) of a SectionSkin read, as three points
    each, every section but skip_slots (the straps' own once they are bound to the belt)."""
    out = []
    for s in (belt_skin or {}).get('sections') or []:
        if s.get('material_slot') in set(skip_slots) or not s.get('picked'):
            continue
        local = {v: i for i, v in enumerate(s['verts'])}
        xyz = [s['xyz'][3 * i:3 * i + 3] for i in range(len(s['verts']))]
        flat = s.get('tris') or []
        for k in range(0, len(flat), 3):
            ids = [local.get(v) for v in flat[k:k + 3]]
            if None not in ids and all(s['share'][i] >= DOMINANCE for i in ids):
                out.append([xyz[i] for i in ids])
    return out


def vertex_triangles(points):
    """Lone vertices as one-point triangles (what held_band takes when only vertices are known)."""
    return [[p, p, p] for p in points]


def _mean3(pts):
    n = float(len(pts))
    return [sum(p[k] for p in pts) / n for k in range(3)]


def plan_pins(points, band_cm, thickness_cm):
    """Max distance per particle: 0 (held) within band_cm of the strap's top along its axis; below, twice the distance
    from the band's edge plus the thickness, rounded up to the cm. Two hangs from one anchor (the cloth, and the
    skinned target the max distance is centred on: the strap's rest hang on the belt once rebound) are at most twice
    that apart if neither stretches, so the sphere is not meant to bind; a stretched strap can still reach it."""
    _c, a = strap_axis(points)
    proj = [_dot(p, a) for p in points]
    top = max(proj)
    out = []
    for x in proj:
        d = top - x - band_cm
        out.append(0.0 if d <= 0 else float(math.ceil(2.0 * d + thickness_cm)))
    return out


def experiment_spec(hero, chains, skins, dominance=DOMINANCE):
    """What the duplicate is built from (asset_pipeline's spec): the source mesh, per strap (chains {chain: bones},
    skins {chain: SectionSkin of the licensed mesh on that chain's bones}) the one section holding its vertices and its
    welded shape, and the slots in order with the clothing bound to each before any split."""
    straps = []
    first = None
    for chain in sorted(chains):
        skin = skins[chain]
        first = first or skin
        found = [s for s in skin['sections'] if s.get('picked')]
        if len(found) != 1:
            raise ValueError('%s: the strap vertices sit in %d sections, one expected' % (chain, len(found)))
        try:
            ribbon = strap_ribbon_spec(found[0], dominance)
        except ValueError as exc:
            raise ValueError('%s: no simulation mesh: %s' % (chain, exc))
        straps.append({'chain': chain, 'bones': sorted(chains[chain]), 'section': found[0]['section'],
                       'slot': asset_name(chain), 'asset': asset_name(chain),
                       'strap': strap_shape(_picked_points(found[0], dominance)), 'ribbon': ribbon})
    every = sorted({b for bs in chains.values() for b in bs})
    roots = [c.get('root') for c in hero['profile'].get('chains') or [] if set(every) <= set(c.get('bones') or ())]
    belt = roots[0] if roots else None
    before = [[s['material_slot'], s.get('cloth_asset') or ''] for s in first['sections']]
    return {'source': hero['mesh'], 'dominance': dominance, 'straps': straps,
            # every clothing asset of the duplicate (the straps' and the mesh's own) collides with the hero's cloth
            # collision bodies as its own bone-mapped physics asset, the shapes the collision source gives today
            # (dyn_behaviours.cloth_collision_plan: used when the profile's secondary.cloth_collision.assets names
            # them, else the review puts back what each had before)
            'collision': {'bodies': hero.get('cloth_collision_asset'),
                          'assets': collision_assets(straps, before)} if hero.get('cloth_collision_asset') else None,
            'configs_from': next((s['cloth_asset'] for s in first['sections'] if s.get('cloth_asset')), None),
            # the straps' vertices skinned to the chain's root once moved: the cloth rides the belt as the bake hangs
            # it, not the strap bones the rig still swings (their _01 turns up to 76 deg from the bake on the dance)
            'belt_bone': belt, 'rebind_to': belt,
            # what a ribbon's collision thickness allows for across a row: a thigh pressing between its particles
            'thigh_radius_cm': thigh_radius_cm(hero['profile']),
            'before': before}


def collision_assets(straps, before):
    """The clothing assets of the duplicate: one per strap and every one the source mesh's sections carried."""
    return sorted({st['asset'] for st in straps} | {c for _slot, c in before if c})


def _picked_points(section, dominance=DOMINANCE):
    """A SectionSkin section's vertices on the bones (share at least dominance), as points."""
    if not section.get('picked'):
        return []
    return [section['xyz'][3 * i:3 * i + 3] for i in range(len(section['verts'])) if section['share'][i] >= dominance]


def strap_shape(points):
    """What a strap must still be after the split: its welded vertex count and its bounding box (0.01 cm)."""
    _ids, uniq = weld(points)
    return {'welded': len(uniq),
            'lo': [round(min(p[k] for p in uniq), 2) for k in range(3)] if uniq else None,
            'hi': [round(max(p[k] for p in uniq), 2) for k in range(3)] if uniq else None}


SHAPE_TOL_CM = 0.05
RIBBON_TOL_CM = 0.01


def belt_points(belt_skin, skip_slots=()):
    """The belt bone's vertices (share at least DOMINANCE) of a SectionSkin read, every section but skip_slots (the
    straps' own once they are bound to the belt)."""
    out = []
    for s in (belt_skin or {}).get('sections') or []:
        if s.get('material_slot') not in set(skip_slots):
            out += _picked_points(s)
    return out


def describe_reads(skins, garment, belt_skin, skins_all=None, strap_slots=()):
    """The duplicate as read back: SectionSkin per strap chain on its own bones (skins) and on its bones and the
    rebind bone (skins_all: the strap's section, whichever it is bound to), GarmentPoints, SectionSkin on the belt bone.
    The sections in order, each chain's sections, the clothing assets' particles and paint, the belt's points."""
    any_skin = next(iter(skins.values()))
    secs = [[s['material_slot'], s.get('cloth_asset') or ''] for s in any_skin['sections']]
    return {'sections': secs, 'skin': {c: k['sections'] for c, k in skins.items()},
            'skin_all': {c: k['sections'] for c, k in (skins_all or skins).items()}, 'assets': garment['assets'],
            'belt_tris': belt_triangles(belt_skin, strap_slots)}


def mismatch(spec, d):
    """[difference] between the spec and the duplicate as described; empty accepts."""
    gaps = []
    n = len(spec['before'])
    if d['sections'][:n] != spec['before']:
        gaps.append('the sections before the split changed: %s -> %s' % (spec['before'], d['sections'][:n]))
    for st in spec['straps']:
        gaps += _strap_mismatch(spec, st, d)
    if spec.get('bending'):
        gaps += ['bending: ' + g for g in bending_gaps(spec, d.get('configs'))]
    col = spec.get('collision')
    if col:
        # each clothing asset on the bodies, every body and shape on a bone of the mesh (ClothCollisionBodies)
        import dyn_behaviours
        plan = {'own': col['assets'], 'others': []}
        gaps += ['collision: ' + g for g in dyn_behaviours.own_bodies_mismatch(plan, d.get('collision'), col['bodies'])]
    return gaps


def _pkg(path):
    """An asset's package path ('/Game/X/PA' for '/Game/X/PA.PA'), None for none."""
    return str(path).split('.')[0] if path else None


def _strap_mismatch(spec, st, d):
    gaps = []
    skin = d['skin'].get(st['chain']) or []
    skin_all = (d.get('skin_all') or {}).get(st['chain']) or skin
    new = [i for i, s in enumerate(skin_all) if s['material_slot'] == st['slot']]
    if len(new) != 1:
        return ['%d sections carry the slot %s' % (len(new), st['slot'])]
    s = skin_all[new[0]]
    rebind = spec.get('rebind_to')
    if rebind:
        # every strap vertex on the belt now, none left on the chain's own bones anywhere
        tops = set(s.get('top_bone') or ())
        if tops != {rebind}:
            gaps.append('section %s is skinned to %s, not wholly to %s' % (new[0], sorted(tops), rebind))
        still = {x['section']: x['picked'] for x in skin if x.get('picked')}
        if still:
            gaps.append('vertices still on %s bones: %s' % (st['chain'], still))
    if s.get('cloth_asset') != st['asset']:
        gaps.append('section %s carries %r, not %s' % (new[0], s.get('cloth_asset'), st['asset']))
    if s.get('picked') != s.get('vertices'):
        gaps.append('section %s: %s of %s vertices on the strap bones' % (new[0], s.get('picked'), s.get('vertices')))
    if s.get('degenerate_triangles'):
        gaps.append('section %s: %s degenerate triangles' % (new[0], s['degenerate_triangles']))
    # the strap itself, not just a self-consistent one: the licensed strap's welded vertices and bounding box
    shape = strap_shape(_picked_points(s, spec['dominance']))
    want_shape = st.get('strap') or {}
    if shape['welded'] != want_shape.get('welded') or any(
            abs(x - y) > SHAPE_TOL_CM for k in ('lo', 'hi') for x, y in zip(shape[k] or (), want_shape.get(k) or ())):
        gaps.append('section %s is not the licensed strap %s: %s, want %s' % (new[0], st['chain'], shape, want_shape))
    left = skin[st['section']].get('picked') if st['section'] < len(skin) and not rebind else None
    if left:
        gaps.append('section %s still has %s vertices of %s' % (st['section'], left, st['chain']))
    a = next((x for x in d['assets'] if x['name'] == st['asset']), None)
    if a is None:
        return gaps + ['no clothing asset %s' % st['asset']]
    pts = [a['xyz'][i:i + 3] for i in range(0, len(a['xyz']), 3)]
    rib = (st.get('ribbon') or {}).get('xyz')
    if rib:
        # the asset simulates the ribbon it was given, particle for particle (GarmentPoints rounds to 0.001 cm)
        off = max((math.dist(p, q) for p, q in zip(pts, rib)), default=0.0)
        if len(pts) != len(rib) or off > RIBBON_TOL_CM:
            gaps.append('%s has %d particles, not the %d-particle ribbon (largest offset %.3f cm)'
                        % (st['asset'], len(pts), len(rib), off))
        # and its triangles, in order: a reversed or re-split face would change the springs the solver builds
        want_idx = [i for t in st['ribbon']['tris'] for i in t]
        if 'indices' in a and [int(i) for i in a['indices']] != want_idx:
            gaps.append('%s triangles are not the ribbon\'s (%d indices, want %d)'
                        % (st['asset'], len(a['indices']), len(want_idx)))
    elif abs(len(pts) - shape['welded']) > max(2, 0.01 * shape['welded']):
        gaps.append('%s has %d particles for a strap of %d welded vertices' % (st['asset'], len(pts), shape['welded']))
    want = paint_for(pts, d['belt_tris'], a['thickness_cm'], st.get('ribbon'))[0]
    got = a['max_distance']
    bad = [i for i, (w, g) in enumerate(zip(want, got)) if abs(w - g) > 0.01]
    if len(want) != len(got) or bad:
        gaps.append('%s paint differs from the rule at %d particles (first %s)' % (st['asset'], len(bad), bad[:5]))
    if not any(m == 0.0 for m in got) or all(m == 0.0 for m in got):
        gaps.append('%s: %d of %d particles held (some must be, not all)' % (st['asset'],
                                                                             sum(m == 0.0 for m in got), len(got)))
    return gaps


def paint_for(points, belt, thickness_cm, ribbon=None):
    """(max distances, record) for one strap's particles: plan_pins over held_band (belt: the belt's triangles), from
    the particles' own rows; and every particle where a belt vertex is (the strap's seam with the belt, split into
    two sections: a free copy would open it) held too. ribbon (the spec's, when the particles are its): its knot held
    as well (hold_knot)."""
    m = measure(points)
    band, rec = held_band(points, belt, m['spacing_p50_cm'] or ROW_GAP_CM, m['length_cm'])
    md = plan_pins(points, band, thickness_cm)
    corners = {tuple(round(c / WELD_CM) for c in p) for t in belt or () for p in t}
    seam = [i for i, p in enumerate(points) if md[i] > 0 and tuple(round(c / WELD_CM) for c in p) in corners]
    for i in seam:
        md[i] = 0.0
    knot = hold_knot(md, ribbon)
    return md, dict(rec, held=sum(x == 0.0 for x in md), seam_held=len(seam), knot_held=knot,
                    knot_rows=(ribbon or {}).get('knot_rows', 0), particles=len(md),
                    spacing_p50_cm=m['spacing_p50_cm'], length_cm=m['length_cm'])


BENDING_KEYS = ('stiffness', 'flatness', 'buckling_ratio', 'buckling_stiffness')


def bending_spec(cfg):
    """--build --bending '{"stiffness": s, "flatness": f, ...}': the ribbons built to bend by elements (a dihedral
    angle against its rest angle on every edge two triangles share, first order in the fold) instead of by cross-edge
    distance springs (a chord across each shared edge: second order in the fold near flat). flatness 1 (the default):
    rest angles 0, no authored kink remembered. buckling_ratio 0 (the default): the buckling stiffness never used;
    buckling_stiffness defaults to the stiffness. Each 0..1. Recorded in the spec (a change rebuilds); applied by
    UHeroDynamicsTools.SetClothBendingElements and checked on the built configs (bending_gaps)."""
    if not isinstance(cfg, dict) or 'stiffness' not in cfg:
        raise ValueError('--bending wants an object with at least "stiffness": %r' % (cfg,))
    bad = sorted(set(cfg) - set(BENDING_KEYS))
    if bad:
        raise ValueError('--bending: unknown keys %s (keys: %s)' % (bad, ', '.join(BENDING_KEYS)))
    out = {'elements': True, 'stiffness': cfg['stiffness'], 'flatness': cfg.get('flatness', 1.0),
           'buckling_ratio': cfg.get('buckling_ratio', 0.0),
           'buckling_stiffness': cfg.get('buckling_stiffness', cfg['stiffness'])}
    for k in BENDING_KEYS:
        v = out[k]
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or not 0.0 <= v <= 1.0:
            raise ValueError('--bending: %s %r is not a number in 0..1' % (k, v))
        out[k] = float(v)
    return out


def _weighted_low(text):
    """The Low of an exported FChaosClothWeightedValue text '(Low=0.500000,High=0.500000)', or None."""
    m = re.search(r'Low=([-0-9.eE+]+)', text or '')
    return float(m.group(1)) if m else None


def bending_gaps(spec, configs):
    """[difference] between the spec's bending (bending_spec) and the built ribbons' Chaos configs (ClothConfigs'
    export: {asset: {config class: {property: text}}}). Empty when the spec asks nothing."""
    bend = spec.get('bending')
    if not bend:
        return []
    gaps = []
    for st in spec['straps']:
        if not (st.get('ribbon') or {}).get('xyz'):
            continue
        cfg = (((configs or {}).get('assets') or {}).get(st['asset']) or {}).get('ChaosClothConfig')
        if not cfg:
            gaps.append('%s: no ChaosClothConfig read back' % st['asset'])
            continue
        if cfg.get('bUseBendingElements') != 'True':
            gaps.append('%s does not bend by elements' % st['asset'])
        for prop, key in (('BendingStiffnessWeighted', 'stiffness'), ('FlatnessRatio', 'flatness'),
                          ('BucklingStiffnessWeighted', 'buckling_stiffness')):
            got = _weighted_low(cfg.get(prop))
            if got is None or abs(got - bend[key]) > 1e-4:
                gaps.append('%s %s %s, want %s' % (st['asset'], prop, got, bend[key]))
        ratio = cfg.get('BucklingRatio')
        try:
            ok = abs(float(ratio) - bend['buckling_ratio']) <= 1e-4
        except (TypeError, ValueError):
            ok = False
        if not ok:
            gaps.append('%s BucklingRatio %s, want %s' % (st['asset'], ratio, bend['buckling_ratio']))
    return gaps


def free_knots(spec):
    """--build --knot-free: no strap's knot held (each ribbon's knot_rows 0, recorded in the spec, so its digest and the
    duplicate's check follow). For a strap whose knot a limb sweeps through: a held knot is drawn from its own skin,
    and the cloth's collision then cannot move it out of the way."""
    for st in spec['straps']:
        if (st.get('ribbon') or {}).get('knot_rows'):
            st['ribbon']['knot_rows'] = 0
    spec['knot'] = 'free'
    return spec


def hold_knot(md, ribbon):
    """Hold a ribbon's knot (in place, max distance 0, kinematic): the particles of its rows above the strap's regular
    run (strap_ribbon.knot_rows: the knot and its tail flap). The free ribbon then starts where the regular strap does,
    and a render vertex of the knot, its triangle's particles all held, keeps its own skin (ClothingMeshUtils.cpp
    1161-1168). Returns how many particles it held that the band had not. Nothing for a strap that is not a ribbon or
    has no knot, or when the particle count is not the ribbon's."""
    rib = ribbon or {}
    k, rows = rib.get('knot_rows') or 0, rib.get('rows') or []
    if not k or len(rows) != len(md):
        return 0
    n = 0
    for i, r in enumerate(rows):
        if r < k and md[i] != 0.0:
            md[i] = 0.0
            n += 1
    return n


def held_bones(held, points, bones, tol=WELD_CM):
    """{bone: count}: the most weighted bone of each held particle (matched to the section's vertex at its position)."""
    out = {}
    for p in held:
        i = min(range(len(points)), key=lambda k: math.dist(points[k], p)) if points else None
        b = bones[i] if i is not None and math.dist(points[i], p) <= max(tol, 0.01) else '?'
        out[b] = out.get(b, 0) + 1
    return dict(sorted(out.items()))


def same_project(editor_dir, repo):
    """Whether the editor answering runs this checkout's project (asset_pipeline guards this checkout's Content,
    and the profile written is this checkout's)."""
    return os.path.normcase(os.path.normpath(editor_dir or '')) == os.path.normcase(os.path.normpath(repo))


def _skin(ops, mesh, bones, dominance=DOMINANCE):
    got = _json(ops.py("unreal.HeroDynamicsTools.section_skin(unreal.load_asset(%r), list(map(unreal.Name, %r)), %r)\n"
                       % (mesh, list(bones), dominance), timeout=900))
    if not isinstance(got, dict) or not got.get('ok'):
        raise RuntimeError('section_skin %s: %s' % (mesh, str(got)[:300]))
    return got


def _garment(ops, mesh):
    got = _json(ops.py("unreal.HeroDynamicsTools.garment_points(unreal.load_asset(%r))\n" % mesh, timeout=900))
    if not isinstance(got, dict) or not got.get('ok'):
        raise RuntimeError('garment_points %s: %s' % (mesh, str(got)[:300]))
    return got


def _tool(ops, call):
    got = _json(ops.py(call, timeout=1800))
    if not isinstance(got, dict) or not got.get('ok'):
        raise RuntimeError('%s: %s' % (call.split('(')[0], str(got)[:400]))
    return got


def _all_bones(spec, st):
    """A strap's own bones and the bone its vertices are bound to after the split: whichever skins it, its section."""
    return sorted(set(st['bones']) | ({spec['rebind_to']} if spec.get('rebind_to') else set()))


def _section_points(section):
    return [section['xyz'][3 * i:3 * i + 3] for i in range(len(section['verts']))]


BIND_TOL_CM = 0.25    # how much farther off its ribbon the engine may bind a render vertex than the mirror predicts


def ribbon_binding_gaps(rib, got):
    """[what is wrong] with CreateRibbonCloth's reply against the ribbon asked for: the particle and triangle counts,
    and the binding: no render vertex farther off the ribbon than the mirrored binding's farthest
    (strap_ribbon.embed, the spec's bind_max_cm) plus BIND_TOL_CM, which would mean one was embedded in the wrong part
    of the strap."""
    got = got or {}
    gaps = []
    if got.get('particles') != len(rib['xyz']) or got.get('triangles') != len(rib['tris']):
        gaps.append('%s particles / %s triangles, asked %d / %d' % (got.get('particles'), got.get('triangles'),
                                                                   len(rib['xyz']), len(rib['tris'])))
    b = got.get('binding') or {}
    limit = rib['bind_max_cm'] + BIND_TOL_CM
    if not b.get('mapped') or b.get('mapped') != b.get('render_vertices'):
        gaps.append('%s of %s render vertices bound' % (b.get('mapped'), b.get('render_vertices')))
    elif b.get('max_offset_cm') is None or b['max_offset_cm'] > limit:
        gaps.append('a render vertex rides %s cm off the ribbon (at most %.2f)' % (b.get('max_offset_cm'), limit))
    return gaps


def kind(log):
    """The asset_pipeline kind of the strap cloth duplicate. log: a dict the build fills, per chain, with what each
    step said."""
    import asset_pipeline

    def build(ops, path, spec):
        if not _true(ops.py("bool(unreal.EditorAssetLibrary.duplicate_asset(%r, %r))\n" % (spec['source'], path),
                            timeout=900)):
            raise RuntimeError('duplicate_asset %s -> %s failed' % (spec['source'], path))
        new = {}
        for st in spec['straps']:          # every split first: each rebuild of LOD 0 keeps the earlier ones
            # the section holding the strap now, read again before each split: a rebuild may renumber sections
            src = [s for s in _skin(ops, path, st['bones'], spec['dominance'])['sections'] if s.get('picked')]
            if len(src) != 1 or src[0]['material_slot'] != spec['before'][st['section']][0]:
                raise RuntimeError('%s: before its split the strap sits in %s, not in one %s section'
                                   % (st['chain'], [(s['section'], s['material_slot']) for s in src],
                                      spec['before'][st['section']][0]))
            got = _tool(ops, "unreal.HeroDynamicsTools.split_section(unreal.load_asset(%r), %d, "
                             "list(map(unreal.Name, %r)), %r, %r, unreal.Name(%r))\n"
                        % (path, src[0]['section'], st['bones'], spec['dominance'], st['slot'],
                           spec.get('rebind_to') or 'None'))
            log.setdefault(st['chain'], {})['split'] = got
            new[st['chain']] = got['new_section']
        source = next(a for a in _garment(ops, path)['assets'] if a['name'] == spec['configs_from'])
        sections = {}
        for st in spec['straps']:
            skin = _skin(ops, path, _all_bones(spec, st), spec['dominance'])
            sec = next(s for s in skin['sections'] if s['material_slot'] == st['slot'])
            sections[st['chain']] = sec
            pts = _section_points(sec)
            m = measure(pts)
            xs = cross_sections(pts, m['spacing_p50_cm'] or ROW_GAP_CM)
            rib = st.get('ribbon') or {}
            log[st['chain']].update(
                cross_section={'width_cm': _median([x['width_cm'] for x in xs]),
                               'thickness_cm': _median([x['thickness_cm'] for x in xs]),
                               'verts': _median([x['verts'] for x in xs]), 'rows': len(xs)},
                ribbon={k: v for k, v in rib.items() if k not in ('xyz', 'tris', 'rows', 'thicknesses')})
            if rib.get('xyz'):
                # a tube strap: simulated on its ribbon, the tube bound to it at its distance; the ribbon's particles
                # are on the mid-surface, so the collision thickness keeps the drawn faces out of the body
                th = strap_ribbon.collision_thickness(rib, spec.get('thigh_radius_cm'))
                got = _tool(ops, "unreal.HeroDynamicsTools.create_ribbon_cloth(unreal.load_asset(%r), %d, %r, %r, %r, "
                                 "%r, %r, %r)\n" % (path, sec['section'], st['asset'], spec['configs_from'], th,
                                                   [float(c) for p in rib['xyz'] for c in p],
                                                   [int(i) for t in rib['tris'] for i in t],
                                                   [int(r) for r in rib['rows']]))
                bad = ribbon_binding_gaps(rib, got.get('ribbon'))
                if bad:
                    raise RuntimeError('%s: the tube is not bound to its ribbon as derived: %s'
                                       % (st['chain'], '; '.join(bad)))
            else:
                th = collision_thickness(source['thickness_cm'], xs)
                got = _tool(ops, "unreal.HeroDynamicsTools.create_section_cloth(unreal.load_asset(%r), %d, %r, %r, "
                                 "%r)\n" % (path, sec['section'], st['asset'], spec['configs_from'], th))
            log[st['chain']].update(thickness_cm=th, cloth=got)
        slots = [st['slot'] for st in spec['straps']]
        belt = belt_triangles(_skin(ops, path, [spec['belt_bone']]), slots) if spec['belt_bone'] else []
        assets = {a['name']: a for a in _garment(ops, path)['assets']}
        for st in spec['straps']:
            a = assets[st['asset']]
            particles = [a['xyz'][i:i + 3] for i in range(0, len(a['xyz']), 3)]
            md, log[st['chain']]['paint'] = paint_for(particles, belt, a['thickness_cm'], st.get('ribbon'))
            # what the held particles follow: their own skin (the factory keeps each vertex's weights; a ribbon
            # particle takes the nearest section vertex's, on the mid-surface, so it is matched at any distance)
            sec = sections[st['chain']]
            log[st['chain']]['held_bones'] = held_bones([p for p, m in zip(particles, md) if m == 0.0],
                                                        _section_points(sec), sec['top_bone'],
                                                        math.inf if (st.get('ribbon') or {}).get('xyz') else WELD_CM)
            _tool(ops, "unreal.HeroDynamicsTools.set_cloth_max_distances(unreal.load_asset(%r), %r, %r, %r)\n"
                  % (path, st['asset'], list(range(len(md))), md))
        col = spec.get('collision')
        if col:
            # every clothing asset's own physics asset: the hero's cloth collision bodies, bone-mapped (what each
            # had before is recorded: a review that does not use them puts it back for its run)
            got = _tool(ops, "unreal.HeroDynamicsTools.set_clothing_physics_asset(unreal.load_asset(%r), %r, "
                             "unreal.load_asset(%r), False)\n" % (path, col['assets'], col['bodies']))
            log['_collision'] = {'before': {a: _pkg(p) for a, p in sorted(got['before'].items())},
                                 'bodies': got.get('bodies')}
        bend = spec.get('bending')
        ribbons = [st['asset'] for st in spec['straps'] if (st.get('ribbon') or {}).get('xyz')]
        if bend and ribbons:
            # the ribbons bend by elements (a dihedral angle on every shared edge) as the spec asks: build-time only
            log['_bending'] = _tool(ops, "unreal.HeroDynamicsTools.set_cloth_bending_elements(unreal.load_asset(%r), "
                                         "%r, True, %r, %r, %r, %r)\n"
                                    % (path, ribbons, float(bend['stiffness']), float(bend['flatness']),
                                       float(bend['buckling_ratio']), float(bend['buckling_stiffness'])))

    def describe(ops, path, spec):
        d = describe_reads({st['chain']: _skin(ops, path, st['bones'], spec['dominance']) for st in spec['straps']},
                           _garment(ops, path),
                           _skin(ops, path, [spec['belt_bone']]) if spec['belt_bone'] else None,
                           {st['chain']: _skin(ops, path, _all_bones(spec, st), spec['dominance'])
                            for st in spec['straps']},
                           [st['slot'] for st in spec['straps']])
        if spec.get('collision'):
            d['collision'] = _tool(ops, "unreal.HeroDynamicsTools.cloth_collision_bodies(unreal.load_asset(%r))\n"
                                   % path)
        if spec.get('bending'):
            d['configs'] = _tool(ops, "unreal.HeroDynamicsTools.cloth_configs(unreal.load_asset(%r))\n" % path)
        return d

    def save(ops, path):
        if not _true(ops.py("bool(unreal.EditorAssetLibrary.save_asset(%r, only_if_is_dirty=False))\n" % path,
                            timeout=900)):
            raise RuntimeError('save_asset %s did not reach disk' % path)

    return asset_pipeline.Kind('strap_cloth', build, describe, mismatch, save)


def record(spec, built, log, enabled, why, config=None, keep=None):
    """The profile's secondary.strap_cloth: what the review renders and how the duplicate was made, and the straps'
    own simulation settings (config: the previous record's, kept across a rebuild; checked against the new assets).
    keep: the previous record, whose duplicate-only settings (DUPLICATE_KEYS) the rebuild carries over."""
    chains = [st['chain'] for st in spec['straps']]
    out = {'enabled': bool(enabled), 'mesh': built['path'], 'chains': chains, 'configs_from': spec['configs_from'],
           'assets': [st['asset'] for st in spec['straps']], 'spec_digest': built['spec_digest'],
           'straps': {c: {k: (log.get(c) or {}).get(k) for k in ('paint', 'thickness_cm', 'held_bones',
                                                                'cross_section', 'ribbon')} for c in chains},
           'why': why}
    if spec.get('bending'):
        out['bending'] = dict(spec['bending'])
    if spec.get('knot') == 'free':
        out['knot'] = 'free'
    if config:
        strap_config(config, out['assets'])
        out['config'] = config
    for k in DUPLICATE_KEYS:
        if k in (keep or {}):
            out[k] = keep[k]
    col = spec.get('collision')
    if col:
        # the clothing assets the bodies were set on and what each had before (mocap_review.collision_plan); the
        # review uses them only when the profile's secondary.cloth_collision.assets (or --cloth-collision) says so
        out['collision'] = {'bodies': col['bodies'], 'assets': list(col['assets']),
                            'before': dict((log.get('_collision') or {}).get('before') or {})}
    return out


WHY = ('three skinned bones per strap cannot both wrap a lifted thigh and stay clear of it; each strap as cloth on a '
       'project-owned duplicate (its own section, held where the belt covers it, the garment\'s settings) can follow '
       'the leg (strap_cloth)')


def _write_profile(rig, fn):
    path = os.path.join(os.path.dirname(HERE), 'HeroProfiles', '%s.json' % rig)
    with open(path, encoding='utf-8') as f:
        prof = json.load(f)
    fn(prof)
    with open(path, 'w', encoding='utf-8') as f:
        json.dump(prof, f, indent=1, sort_keys=True)
        f.write('\n')
    return path


def chosen_chains(profile, rest):
    """{chain: bones} for --chain X (one) or --chains a,b (several); every strap chain (loin_cloth_*) without either."""
    every = strap_bones(profile, 'loin_cloth_')
    if '--chain' in rest:
        names = [rest[rest.index('--chain') + 1]]
    elif '--chains' in rest:
        names = [c for c in rest[rest.index('--chains') + 1].split(',') if c]
    else:
        names = sorted(every)
    bad = [c for c in names if c not in every]
    if bad or not names:
        raise SystemExit('STRAP_CLOTH unknown chains %s; the straps are %s' % (bad, sorted(every)))
    return {c: every[c] for c in names}


def _editor(rig, rest):
    import dyn_hero
    import hero_onboard
    h = dyn_hero.resolve(rig)
    chains = chosen_chains(h['profile'], rest)
    ops = hero_onboard._ops()
    repo = os.path.dirname(HERE)
    editor = ops.py("unreal.Paths.convert_relative_path_to_full(unreal.Paths.project_dir())", timeout=120)
    if not same_project(editor, repo):
        raise SystemExit('STRAP_CLOTH the editor answering runs %s, not this checkout %s' % (editor, repo))
    return h, chains, ops


def plan_main(rig, rest):
    """Read-only, on the licensed mesh: each strap's held band by the rule, before anything is built."""
    h, chains, ops = _editor(rig, rest)
    skins = {c: _skin(ops, h['mesh'], bs) for c, bs in chains.items()}
    spec = experiment_spec(h, chains, skins)
    belt = belt_triangles(_skin(ops, h['mesh'], [spec['belt_bone']])) if spec['belt_bone'] else []
    for st in spec['straps']:
        sec = next(s for s in skins[st['chain']]['sections'] if s.get('picked'))
        # the particles the asset will have: its ribbon's for a tube strap, else the section's own welded vertices
        rib = (st.get('ribbon') or {}).get('xyz')
        particles = rib if rib else weld(_picked_points(sec), 1e-6)[1]
        md, rec = paint_for(particles, belt, 1.0, st.get('ribbon') if rib else None)
        rec['ribbon'] = {k: v for k, v in (st.get('ribbon') or {}).items()
                         if k not in ('xyz', 'tris', 'rows', 'thicknesses')}
        print('STRAP_CLOTH plan %s %s' % (st['chain'], json.dumps(rec, sort_keys=True)))
    return 0


def build_options(prior, rest):
    """(enabled, knot_free, bending or None) of a --build: each flag given wins (--enable / --disable, --knot-free /
    --knot-held, --bending JSON / --bending none), and a flag left out takes the profile's current record (`prior`,
    secondary.strap_cloth: its 'enabled', 'knot' and 'bending'), so the profile carries the accepted build and a plain
    --build rebuilds it. No record and no flag: not enabled, the knot held, bending by springs (as before)."""
    prior = prior or {}
    for a, b in (('--enable', '--disable'), ('--knot-free', '--knot-held')):
        if a in rest and b in rest:
            raise ValueError('%s and %s together' % (a, b))
    # a record left mid-build by a failed --build is disabled with what it was kept (mark_building)
    enabled = (True if '--enable' in rest else False if '--disable' in rest
               else bool(prior.get(BUILDING, prior.get('enabled'))))
    knot_free = True if '--knot-free' in rest else False if '--knot-held' in rest else prior.get('knot') == 'free'
    if '--bending' in rest:
        i = rest.index('--bending')
        if i + 1 >= len(rest):
            raise ValueError('--bending needs its JSON or none')
        text = rest[i + 1]
        bending = None if text.strip() == 'none' else bending_spec(json.loads(text))
    elif prior.get('bending'):
        bending = bending_spec({k: v for k, v in prior['bending'].items() if k in BENDING_KEYS})
    else:
        bending = None
    return enabled, knot_free, bending


def unpainted(profile, mesh):
    """The profile's secondary.cloth_falloff after `mesh` is rebuilt: its asked assets kept, its 'painted' record
    dropped when it names that mesh (the rebuilt clothing assets carry no anim drive map: the review then asks for
    cloth_falloff.py --paint before it renders, and a run without the drive's set-up is no longer refused). None when
    nothing is recorded."""
    spec = ((profile or {}).get('secondary') or {}).get('cloth_falloff')
    if not spec:
        return None
    if ((spec.get('painted') or {}).get('mesh')) != mesh:
        return spec
    return {k: v for k, v in spec.items() if k != 'painted'}


def partial_build_refusal(profile, assets):
    """Why a --build of only `assets` (the strap assets it would make) must not run, or None. The build replaces
    secondary.strap_cloth with a record of what it made and the duplicate with a mesh holding only those straps as
    cloth, while secondary.cloth_collision.assets, secondary.cloth_falloff.assets and secondary.strap_cloth.config
    per_asset would still name the straps left out: the next review raises on them. Refused rather than reconciled:
    dropping those keys would silently discard the accepted settings of straps nobody asked to rebuild, and the mesh
    would lose their cloth too. A build that names every strap the profile references (or a profile that references
    none beyond it) runs."""
    sec = (profile or {}).get('secondary') or {}
    named = set(record_assets(sec.get('strap_cloth')))
    named |= set(((sec.get('strap_cloth') or {}).get('config') or {}).get(PER_ASSET) or {})
    for key in ('cloth_collision', 'cloth_falloff'):
        named |= {a for a in ((sec.get(key) or {}).get('assets') or {}) if a.startswith(asset_name(''))}
    left = sorted(named - set(assets))
    if not left:
        return None
    return ('a build of %s alone would leave the profile naming %s (secondary.strap_cloth, its config per_asset, '
            'cloth_collision.assets or cloth_falloff.assets) while the duplicate no longer has them: build every '
            'strap (no --chain / --chains), or name them all' % (', '.join(sorted(assets)), ', '.join(left)))


def build_main(rig, rest):
    import asset_pipeline
    h, chains, ops = _editor(rig, rest)
    try:
        enabled, knot_free, bending = build_options(setting(h['profile']), rest)
    except ValueError as e:
        raise SystemExit('STRAP_CLOTH %s' % e)
    why = partial_build_refusal(h['profile'], [asset_name(c) for c in chains])
    if why:
        raise SystemExit('STRAP_CLOTH %s' % why)
    spec = experiment_spec(h, chains, {c: _skin(ops, h['mesh'], bs) for c, bs in chains.items()})
    if knot_free:
        free_knots(spec)
    if bending:
        spec['bending'] = bending
    print('STRAP_CLOTH build options: enabled %s, knot %s, bending %s' % (
        enabled, 'free' if knot_free else 'held', json.dumps(bending, sort_keys=True) if bending else 'springs'))
    if not spec['configs_from']:
        raise SystemExit('STRAP_CLOTH %s has no clothing asset to take the garment configs from' % rig)
    # the straps' own settings are kept across the rebuild: checked against the straps it builds before it starts
    prior = setting(h['profile'])
    strap_config(config_of(prior), [st['asset'] for st in spec['straps']])
    if (prior or {}).get('enabled'):
        # the duplicate is deleted before it is rebuilt: no review may render a missing or half-built one meanwhile.
        # The record says the build is under way, so a failed one leaves the review off the half-built duplicate and
        # a plain retry still rebuilds the accepted set-up enabled (build_options reads 'enabled_before_build')
        building(rig)
    log = {}
    path = duplicate_path(h['short'])
    built = asset_pipeline.realize(ops, kind(log), path, spec)
    for c in sorted(k for k in log if not k.startswith('_')):
        for k in ('split', 'cloth', 'cross_section', 'ribbon', 'thickness_cm', 'paint', 'held_bones'):
            print('STRAP_CLOTH %s %s %s' % (c, k, json.dumps(log[c].get(k), sort_keys=True)))
    rec = record(spec, built, log, enabled, WHY, config_of(prior), keep=prior)
    if rec.get('collision'):
        import dyn_behaviours
        back = (log.get('_collision') or {}).get('bodies')
        print('STRAP_CLOTH collision bodies %s on %s (before: %s); used when secondary.cloth_collision.assets names '
              'them or with mocap_review --cloth-collision asset' % (rec['collision']['bodies'],
                                                                     ', '.join(rec['collision']['assets']),
                                                                     json.dumps(rec['collision']['before'])))
        plan = {'path': 'built', 'own': rec['collision']['assets'], 'add_source': False, 'warning': None}
        for line in dyn_behaviours.cloth_collision_lines(h['short'], plan, back, False)[1:]:
            print(line)
    def put(p):
        sec = p.setdefault('secondary', {})
        sec['strap_cloth'] = rec
        fo = unpainted(p, path)
        if fo is not None and fo != sec.get('cloth_falloff'):
            sec['cloth_falloff'] = fo
            print('STRAP_CLOTH the rebuilt assets carry no anim drive map: secondary.cloth_falloff kept, its painted '
                  'record dropped (python Scripts/cloth_falloff.py --hero %s --paint, before a review)' % rig)
    out = _write_profile(rig, put)
    print('STRAP_CLOTH built %s (%s) with %s; review renders it: %s; recorded in %s'
          % (path, built['spec_digest'], ', '.join(rec['chains']), enabled, out))
    return 0


BUILDING = 'enabled_before_build'


def mark_building(p):
    """The profile while its enabled duplicate is rebuilt: the review renders the hero's own mesh (enabled false),
    and the record keeps what it was (BUILDING), which a retry's build_options reads; the build's own record, written
    only after it succeeds, has neither."""
    s = setting(p)
    s[BUILDING] = bool(s.get(BUILDING) or s.get('enabled'))
    s['enabled'] = False


def building(rig):
    out = _write_profile(rig, mark_building)
    print('STRAP_CLOTH %s: the review renders its own mesh while the duplicate is rebuilt (%s)' % (rig, out))


def toggle_main(rig, on):
    def flip(p):
        s = setting(p)
        if not s:
            raise SystemExit('STRAP_CLOTH %s: no strap cloth built (run --build first)' % rig)
        s['enabled'] = on
        s.pop(BUILDING, None)            # an explicit choice replaces what a failed build kept
    out = _write_profile(rig, flip)
    print('STRAP_CLOTH %s: the review renders %s (%s)' % (rig, 'the strap cloth duplicate' if on else 'its own mesh', out))
    return 0


def frames_arg(text):
    a, _, b = text.partition('-')
    return set(range(int(a), int(b or a) + 1))


def section_rows(samples, asset, frames=None):
    """Per output frame, the strap section's penetration as the review recorded it (MeasureClothPenetration, 'pen'):
    [(k, held_max_raw_cm, held body bone, held_inside, tested, tested max_raw_cm, over_tol_raw)]. A frame whose
    reading lacks the raw fields (an older binary) or tested no free vertex is kept with None depths: unmeasured,
    never read as zero."""
    out = []
    for s in samples:
        if frames is not None and s.get('k') not in frames:
            continue
        sec = next((x for x in ((s.get('pen') or {}).get('sections') or []) if x.get('asset') == asset), None)
        if sec is None:
            continue
        held = sec.get('held_max_raw_cm')
        free = sec.get('max_raw_cm') if sec.get('tested') else None
        out.append((s['k'], None if held is None else round(held, 2), (sec.get('held_worst') or {}).get('body_bone'),
                    sec.get('held_inside'), sec.get('tested'), None if free is None else round(free, 2),
                    sec.get('over_tol_raw')))
    return out


def _cm(x):
    return 'unmeasured' if x is None else '%5.2f' % x


def missing_frames(samples, rows, frames=None):
    """(warm-up, missing): the wanted frames without a strap measurement. The first output frame counts as the
    simulation's warm-up when its reading failed for want of cloth data (the cloth is not simulated before its first
    step: the cloth measure's own 'warming'); any other is missing."""
    want = frames if frames is not None else {x['k'] for x in samples}
    gone = sorted(set(want) - {r[0] for r in rows})
    first = min((x['k'] for x in samples), default=None)
    by_k = {x['k']: x for x in samples}
    warm = [k for k in gone if k == first and 'no cloth simulation data' in str(((by_k.get(k) or {}).get('pen') or
                                                                                {}).get('error', ''))]
    return warm, [k for k in gone if k not in warm]


def report_main(rig, rest):
    import dyn_hero
    import mocap_review as mv
    import strap_cloth_review as scr
    h = dyn_hero.resolve(rig)
    s = setting(h['profile'])
    if not s:
        raise SystemExit('STRAP_CLOTH %s: no strap cloth record' % rig)
    d = rest[rest.index('--report') + 1]
    frames = frames_arg(rest[rest.index('--frames') + 1]) if '--frames' in rest else None
    with open(os.path.join(d, 'samples.json')) as f:
        samples = mv.last_per_frame(json.load(f).get(h['short']) or [])
    run = os.path.basename(d.rstrip('/\\'))
    failed = False
    for asset in record_assets(s):
        rows = section_rows(samples, asset, frames)
        if not rows:
            print('STRAP_CLOTH FAIL no %s section in %s (rendered with the duplicate? strap_cloth --enable)' % (asset, d))
            failed = True
            continue
        warm, missing = missing_frames(samples, rows, frames)
        if warm:
            print('STRAP_CLOTH %s frame %s: warm-up (no cloth data before the first step)' % (asset, warm))
        if missing:
            # a frame without the strap's measurement (no LOD 0 cloth data, a failed read) is no evidence either way
            print('STRAP_CLOTH FAIL %d frames carry no %s measurement: %s' % (len(missing), asset, missing))
            failed = True
        blind = [r[0] for r in rows if r[1] is None or r[5] is None]
        if blind:
            print('STRAP_CLOTH FAIL %d frames of %s unmeasured (no raw depth, or no free vertex tested): %s'
                  % (len(blind), asset, blind))
            failed = True
        print('STRAP_CLOTH %s %s: k, attach (held) depth in the body cm, its body bone, held inside | free vertices '
              'tested, their max raw depth cm, over tol' % (run, asset))
        for r in rows:
            print('  k=%3d held %s %-16s %4s | free %5s %s over %s' % (r[0], _cm(r[1]), r[2], r[3], r[4], _cm(r[5]),
                                                                     r[6]))
        held = [r[1] for r in rows if r[1] is not None]
        free = [r[5] for r in rows if r[5] is not None]
        print('STRAP_CLOTH %s max held %s cm, max free %s cm over %d frames' % (
            asset, _cm(max(held) if held else None), _cm(max(free) if free else None), len(rows)))


    if any((x.get('cloth_state') or {}).get('assets') for x in samples):
        sel = [x for x in samples if frames is None or x['k'] in frames]
        garment = s.get('configs_from') or 'Grux_APEX'
        motion = {a: scr.free_end(sel, a, whole=a in record_assets(s)) for a in record_assets(s) + [garment]}
        for a, by_piece in sorted(motion.items()):
            for p, rows in sorted(by_piece.items()):
                print('STRAP_CLOTH free end %s piece %s: k, angle from vertical deg, speed cm/s, speed against its held '
                      'part cm/s' % (a, p))
                for r in rows:
                    print('  k=%3d %6.1f %8s %8s' % r)
        for line in scr.format_lines(h['short'], motion, scr.pass_through(sel, record_assets(s), garment)):
            print('STRAP_CLOTH ' + line)
        # the held rows against the cloth collision bodies (what the cloth ride acts on; 'held' above is the skin)
        bodies = ((h['profile'].get('secondary') or {}).get('cloth_room') or {}).get('bodies')
        for a in record_assets(s) + [garment] if bodies else []:
            rows = scr.held_in_bodies(sel, a, bodies)
            if rows:
                w = max(rows, key=lambda r: r[1])
                print('STRAP_CLOTH held in bodies %s: deepest held target %.2f cm (%s, k=%d, %d held inside), deepest '
                      'held simulated %.2f cm, over %d frames' % (a, w[1], w[2], w[0], w[3], max(r[4] for r in rows),
                                                                 len(rows)))
    else:
        print('STRAP_CLOTH no particle data (render with --cloth-particles for the free end and the garment crossings)')
    return 1 if failed else 0


# --- the strap assets' own simulation settings (secondary.strap_cloth.config, mocap_review --strap-config) ---------
#
# Each strap asset is its own cloth in the solver, and the values below are per cloth: the clothing interactor of that
# asset writes them into the cloth's own config (ChaosClothingSimulationInteractor.cpp 55-210) and the cloth reads them
# again every update (ChaosClothingSimulationCloth.cpp 1183-1225: gravity, wind, damping, local damping, collision
# thickness, friction, CCD; the constraints' stiffnesses through each constraint's SetProperties,
# ChaosClothConstraints.cpp 1970-2030). They are applied after the hero's garment (mocap_review_dynamics), so they win
# for the straps alone. Not here, and refused as unknown keys:
#   - the solver's iterations, max iterations and substeps: one per component, written to the solver's config
#     (ChaosClothingSimulationInteractor.cpp 322-344) and shared by every cloth of the mesh, the loin cloth included
#   - mass (density, total or uniform mass): intrinsic and not animatable (ChaosClothingSimulationConfig.cpp 79-81),
#     set only when the cloth is added (ChaosClothingSimulationCloth.cpp 303-332). With the point-based wind the asset
#     copies, every force is multiplied by the particle's mass and then by its inverse (ChaosClothingSimulationSolver.cpp
#     1645-1691) and a uniform-density strip's constraints weigh its particles alike, so no mass makes it heavier.
#   - the component's max distance scale (one per mesh)
STRAP_CONFIG_GROUPS = (('damping', 'local_damping'),
                       ('gravity_scale',),
                       ('friction',),
                       ('thickness',),
                       ('stiffness_edge', 'stiffness_bending', 'stiffness_area'),
                       ('tether_stiffness', 'tether_scale'),
                       ('anim_drive_stiffness', 'anim_drive_damping'),
                       ('linear_velocity_scale', 'angular_velocity_scale', 'fictitious_angular_scale'),
                       ('ccd',))
STRAP_CONFIG_KEYS = tuple(k for g in STRAP_CONFIG_GROUPS for k in g)
# true or false, not a number: continuous collision for this cloth alone (UChaosClothingInteractor::SetCollision, its
# own config's UseCCD, read again every update, ChaosClothingSimulationCloth.cpp 1217-1219; the solver keeps one flag
# per cloth, PBDEvolution.h 164), over the mesh-wide one SetClothCollision sent first
BOOL_KEYS = ('ccd',)
PER_ASSET = 'per_asset'
CONFIG_TOL = 1e-4


def _config_part(cfg, where):
    if not isinstance(cfg, dict):
        raise ValueError('%s is not an object: %r' % (where, cfg))
    bad = sorted(k for k in cfg if k not in STRAP_CONFIG_KEYS)
    if bad:
        raise ValueError('%s: unknown strap config keys %s (per-asset keys: %s; the solver\'s iterations and substeps '
                         'and the mass are not per asset)' % (where, bad, ', '.join(STRAP_CONFIG_KEYS)))
    for k, v in cfg.items():
        if k in BOOL_KEYS:
            if not isinstance(v, bool):
                raise ValueError('%s: %s must be true or false: %r' % (where, k, v))
            continue
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
            raise ValueError('%s: %s is not a finite number: %r' % (where, k, v))
        lo, hi = CONFIG_RANGES.get(k, (None, None))
        if (lo is not None and v < lo) or (hi is not None and v > hi):
            raise ValueError('%s: %s %r is outside the engine\'s range %s..%s (ChaosClothConfig.h)'
                             % (where, k, v, lo, hi))
    return dict(cfg)


# each key's range as UChaosClothConfig clamps it (ChaosClothConfig.h UPROPERTY ClampMin / ClampMax): the tether
# scale is also clamped to it by the constraint (PBDLongRangeConstraintsBase.h 28-29), the stiffnesses map 0..1. A
# value outside would be sent and the readback, which reads the cloth's config and not the constraint, would call a
# clamped value as asked. The gravity scale has no engine range (ChaosClothConfig.h 365-366).
CONFIG_RANGES = {'damping': (0.0, 1.0), 'local_damping': (0.0, 1.0), 'friction': (0.0, 10.0),
                 'thickness': (0.0, 1000.0), 'stiffness_edge': (0.0, 1.0), 'stiffness_bending': (0.0, 1.0),
                 'stiffness_area': (0.0, 1.0), 'tether_stiffness': (0.0, 1.0), 'tether_scale': (0.01, 10.0),
                 'anim_drive_stiffness': (0.0, 1.0), 'anim_drive_damping': (0.0, 1.0),
                 'linear_velocity_scale': (0.0, 1.0), 'angular_velocity_scale': (0.0, 1.0),
                 'fictitious_angular_scale': (0.0, 2.0)}


def strap_config(cfg, assets):
    """{asset: settings} for every strap asset (assets: the record's), from a config: per-asset keys applied to every
    strap, and under 'per_asset' {asset name: keys} what one strap takes instead. None for no config. Unknown keys,
    unknown assets and part of a setter's group (the interactor sets a group in one call, mt_drive.apply_garment: the
    rest would be dropped) are errors."""
    if not cfg:
        return None
    if not isinstance(cfg, dict):
        raise ValueError('the strap config is not an object: %r' % (cfg,))
    every = _config_part({k: v for k, v in cfg.items() if k != PER_ASSET}, 'strap config')
    per = cfg.get(PER_ASSET) or {}
    if not isinstance(per, dict):
        raise ValueError('strap config per_asset is not an object: %r' % (per,))
    unknown = sorted(set(per) - set(assets))
    if unknown:
        raise ValueError('strap config per_asset names %s, not strap assets (%s)' % (unknown, ', '.join(assets)))
    out = {}
    for a in assets:
        mine = dict(every, **_config_part(per.get(a) or {}, 'strap config per_asset %s' % a))
        for group in STRAP_CONFIG_GROUPS:
            if any(k in mine for k in group) and not all(k in mine for k in group):
                raise ValueError('strap config for %s: %s go together (it has %s)'
                                 % (a, ', '.join(group), ', '.join(k for k in group if k in mine)))
        if mine:
            out[a] = mine
    return out or None


def config_of(rec):
    """The profile's strap config (secondary.strap_cloth.config) of a strap cloth record."""
    rec = rec or {}
    if 'garment' in rec:
        raise ValueError('secondary.strap_cloth has a "garment" key: rename it to "config" '
                         '(secondary.strap_cloth.config, same contents, keys %s)' % ', '.join(STRAP_CONFIG_KEYS))
    return rec.get('config')


# a config key -> (the readback field of UHeroDynamicsTools.ClothRuntimeState's cloth, what the setter writes there)
def _want(key, value):
    if key == 'linear_velocity_scale':
        return 'linear_velocity_scale', [value] * 3
    if key in ('stiffness_edge', 'stiffness_bending', 'stiffness_area', 'tether_stiffness', 'tether_scale',
               'anim_drive_stiffness', 'anim_drive_damping'):
        field = {'stiffness_edge': 'edge_stiffness', 'stiffness_bending': 'bending_spring_stiffness',
                 'stiffness_area': 'area_stiffness'}.get(key, key)
        return field, [value] * 2                    # SetMaterial / SetLongRangeAttachment / SetAnimDrive: both ends
    return key, value


SHOWN = ('damping', 'local_damping', 'gravity_scale', 'friction', 'thickness', 'edge_stiffness',
         'bending_spring_stiffness', 'bending_element_stiffness', 'area_stiffness', 'tether_stiffness', 'tether_scale',
         'anim_drive_stiffness', 'anim_drive_damping', 'linear_velocity_scale', 'angular_velocity_scale',
         'fictitious_angular_scale', 'ccd', 'mass_mode', 'mass_value', 'point_based_wind')


def _fmt(v):
    if isinstance(v, list):
        return '/'.join(_fmt(x) for x in v)
    if isinstance(v, float):
        return ('%.4f' % v).rstrip('0').rstrip('.') if v == v else 'nan'
    return str(v)


def _same(a, b):
    if isinstance(b, bool):
        return a is b
    if isinstance(b, list):
        return isinstance(a, list) and len(a) == len(b) and all(_same(x, y) for x, y in zip(a, b))
    return isinstance(a, (int, float)) and not isinstance(a, bool) and abs(a - b) <= CONFIG_TOL


def config_lines(short, want, state):
    """(ok, [STRAP_CONFIG line per strap]): each strap's values in force as the running cloth's config reads them back
    (state: ClothRuntimeState, its solver's cloths), against what was asked (want: strap_config's {asset: settings}).
    A strap not running, a binary without the readback, a key its config does not hold (the setter then changes
    nothing: a bending spring asked of a config that bends by elements, an anim drive of one made without it) and a
    value not taken all fail: a rung that did not run must not be read as run."""
    cloths = {c.get('asset'): c for c in ((state or {}).get('solver') or {}).get('cloths') or [] if c.get('asset')}
    ok, lines = True, []
    for a in sorted(want or {}):
        c = cloths.get(a)
        if c is None:
            ok = False
            lines.append('STRAP_CONFIG %s %s FAIL: no running cloth reads back for it (%s)' % (
                short, a, 'rebuild the plugin with the ClothRuntimeState asset readback' if (state or {}).get('solver')
                and not cloths else 'not in the solver'))
            continue
        bad = []
        for k, v in sorted(want[a].items()):
            field, expect = _want(k, v)
            got = c.get(field)
            if got is None and field == 'bending_spring_stiffness' and 'bending_element_stiffness' in c:
                # a ribbon built to bend by elements: no runtime setter writes their stiffness, so the asked value
                # must be the one built (strap_cloth --build --bending)
                if not _same(c['bending_element_stiffness'], expect):
                    bad.append('stiffness_bending asked %s, but the strap bends by elements built at %s (rebuild with '
                               '--bending to change it)' % (_fmt(expect), _fmt(c['bending_element_stiffness'])))
                continue
            if got is None:
                bad.append('%s not held by the config%s' % (k, ' (it bends by elements)' if field ==
                                                            'bending_spring_stiffness' and 'bending_element_stiffness'
                                                            in c else ''))
            elif not _same(got, expect):
                bad.append('%s asked %s, in force %s' % (k, _fmt(expect), _fmt(got)))
        ok = ok and not bad
        lines.append('STRAP_CONFIG %s %s %s (the running cloth\'s config as read back, not its '
                     'constraints)%s' % (
            short, a, ' '.join('%s=%s' % (f, _fmt(c[f])) for f in SHOWN if f in c),
            ': FAIL ' + '; '.join(bad) if bad else ': as asked'))
    return ok, lines


def main(argv):
    import dyn_hero
    rig, rest = dyn_hero.hero_arg(argv)
    if '--plan' in rest:
        return plan_main(rig, rest)
    if '--build' in rest:
        return build_main(rig, rest)
    if '--enable' in rest or '--disable' in rest:
        return toggle_main(rig, '--enable' in rest)
    if '--report' in rest:
        return report_main(rig, rest)
    return probe_main(rig, rest)


def probe_main(rig, rest):
    import dyn_hero
    import hero_onboard
    prefix = rest[rest.index('--prefix') + 1] if '--prefix' in rest else 'loin_cloth_'
    dominance = float(rest[rest.index('--dominance') + 1]) if '--dominance' in rest else DOMINANCE
    h = dyn_hero.resolve(rig)
    chains = strap_bones(h['profile'], prefix)
    if not chains:
        raise SystemExit('STRAP_CLOTH %s: no simulated bones start with %r' % (rig, prefix))
    bones = [b for bs in chains.values() for b in bs]
    radius = thigh_radius_cm(h['profile'])
    ops = hero_onboard._ops()
    has = ops.py("hasattr(unreal.HeroDynamicsTools, 'section_skin')\n", timeout=120)
    report = {'rig': rig, 'mesh': h['mesh'], 'prefix': prefix, 'dominance': dominance, 'chains': chains,
              'thigh_radius_cm': radius, 'wrap_spacing_cm': round(wrap_spacing_cm(radius or 0.0), 2)}
    if has is True or has == 'True':
        got = _json(ops.py("unreal.HeroDynamicsTools.section_skin(unreal.load_asset(%r), list(map(unreal.Name, %r)), "
                           "%r)\n" % (h['mesh'], bones, dominance), timeout=900))
        if not isinstance(got, dict) or not got.get('ok'):
            raise SystemExit('STRAP_CLOTH section_skin failed: %s' % str(got)[:300])
        straps, sections = analyse_sections(got, dominance)
        report.update(source='section_skin', straps=straps, sections=sections, assets=got.get('assets'),
                      all_sections=[{k: s.get(k) for k in ('section', 'material_slot', 'vertices', 'triangles',
                                                          'unique_positions', 'cloth_asset', 'disabled', 'picked')}
                                    for s in got['sections']])
    else:
        print('STRAP_CLOTH section_skin missing (plugin not rebuilt): positions only, per chain, via skin_points')
        straps = []
        for chain, bs in chains.items():
            got = _json(ops.py("unreal.HeroDynamicsTools.skin_points(unreal.load_asset(%r), list(map(unreal.Name, %r)),"
                               " %r)\n" % (h['mesh'], bs, dominance), timeout=600))
            if not isinstance(got, dict) or not got.get('ok'):
                raise SystemExit('STRAP_CLOTH skin_points %s failed: %s' % (chain, str(got)[:300]))
            xyz = [got['xyz'][i:i + 3] for i in range(0, len(got['xyz']), 3)]
            straps.append(dict(measure(xyz), chain=chain, section=None))
        report.update(source='skin_points', straps=straps, sections=[], assets=[])
    for s in report.get('all_sections') or []:
        print('STRAP_CLOTH section %(section)s slot %(material_slot)s: %(vertices)s verts, %(triangles)s tris, '
              '%(unique_positions)s unique, cloth %(cloth_asset)r, disabled %(disabled)s, strap verts %(picked)s' % s)
    for st in report['straps']:
        print('STRAP_CLOTH strap %s' % json.dumps(st, sort_keys=True))
    for a in report.get('assets') or []:
        print('STRAP_CLOTH asset %s' % json.dumps(a, sort_keys=True))
    if radius:
        for ok, line in verdict(report['straps'], report['sections'], report.get('assets'), radius):
            print('STRAP_CLOTH %s %s' % ('OK  ' if ok else 'FAIL', line))
    out = os.path.join(dyn_hero.RECORDS, 'strap_cloth_%s.json' % rig)
    with open(out, 'w', encoding='utf-8') as f:
        json.dump(report, f, indent=1, sort_keys=True)
    print('STRAP_CLOTH wrote %s' % out)
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
