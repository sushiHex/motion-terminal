"""What a hero's mesh garment authors and where it is attached, read from the editor (read-only: nothing is set or
saved). With the editor up, from a normal shell:

    python Scripts/cloth_probe.py --hero ParagonGrux

Prints CLOTH_PROBE lines:
  config   - per clothing asset, the Chaos config values that decide how heavy the cloth reads (UHeroDynamicsTools.
             ClothConfigs, every property by reflection; the weight-related ones listed in WEIGHT_KEYS): mass mode and
             density / uniform / total mass, drag and lift (and whether the point-based wind model is on), gravity scale
             and override, damping and local damping, linear / angular / fictitious velocity scales, anim drive,
             tethers, edge / bending / area stiffness, collision thickness and friction
  paint    - per asset: particles, kinematic now, held within 1 cm now, and the art's (the profile's repaint record
             undone)
  attach   - the attach line (cloth_attach.attach_line at the reference pose, up = +Z) with each particle's max distance
             now and the art's, and its clearance to every cloth collision body at the reference pose (< 0: inside)
The full config dump is written to Saved/MotionTerminalTests/cloth_cfg_<Rig>.json.
"""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

WEIGHT_KEYS = ('MassMode', 'UniformMass', 'TotalMass', 'Density', 'MinPerParticleMass', 'bUsePointBasedWindModel',
               'Drag', 'Lift', 'bEnableOuterDrag', 'OuterDrag', 'bEnableOuterLift', 'OuterLift', 'bUseGravityOverride',
               'GravityScale', 'Gravity', 'DampingCoefficient', 'LocalDampingCoefficient', 'LinearVelocityScale',
               'AngularVelocityScale', 'FictitiousAngularScale', 'AnimDriveStiffness', 'AnimDriveDamping',
               'TetherStiffness', 'TetherScale', 'bUseGeodesicDistance', 'EdgeStiffnessWeighted',
               'BendingStiffnessWeighted', 'AreaStiffnessWeighted', 'bUseBendingElements', 'CollisionThickness',
               'FrictionCoefficient', 'bUseCCD', 'IterationCount', 'MaxIterationCount', 'SubdivisionCount')


def _json(got):
    return json.loads(got) if isinstance(got, str) else got


def main(argv):
    import cloth_attach
    import cloth_rest
    import dyn_hero
    import hero_onboard
    import hit_reaction_core as core
    import mocap_review as mv
    rig, _rest = dyn_hero.hero_arg(argv)
    h = dyn_hero.resolve(rig)
    ops = hero_onboard._ops()
    cfg = _json(ops.py("unreal.HeroDynamicsTools.cloth_configs(unreal.load_asset(%r))\n" % h['mesh'], timeout=600))
    if not isinstance(cfg, dict) or not cfg.get('ok'):
        raise SystemExit('CLOTH_PROBE cloth_configs failed: %s' % str(cfg)[:300])
    out = os.path.join(dyn_hero.RECORDS, 'cloth_cfg_%s.json' % rig)
    with open(out, 'w', encoding='utf-8') as f:
        json.dump(cfg, f, indent=1, sort_keys=True)
    for asset, configs in sorted(cfg['assets'].items()):
        for cls, props in sorted(configs.items()):
            got = {k: props[k] for k in WEIGHT_KEYS if k in props}
            print('CLOTH_PROBE config %s %s %s' % (asset, cls, json.dumps(got, sort_keys=True)))
    pts = _json(ops.py("unreal.HeroDynamicsTools.garment_points(unreal.load_asset(%r))\n" % h['mesh'], timeout=600))
    if not isinstance(pts, dict) or not pts.get('ok'):
        raise SystemExit('CLOTH_PROBE garment_points failed: %s' % str(pts)[:300])
    tms = hero_onboard._ref_tms(h)
    bodies = mv.cloth_bodies(h)
    for a in pts['assets']:
        md = a['max_distance']
        art = cloth_attach.art_paint(a['name'], md, h['profile'])
        xyz = [a['xyz'][i:i + 3] for i in range(0, len(a['xyz']), 3)]
        print('CLOTH_PROBE paint %s: %d particles, kinematic %d now / %d art, held within %.0f cm %d now / %d art, '
              'thickness %s cm, own physics asset %r' % (
                  a['name'], len(md), sum(m < cloth_attach.KINEMATIC_CM for m in md),
                  sum(m < cloth_attach.KINEMATIC_CM for m in art), cloth_attach.HELD_CM,
                  sum(m <= cloth_attach.HELD_CM for m in md), sum(m <= cloth_attach.HELD_CM for m in art),
                  a['thickness_cm'], a['physics_asset']))
        line = cloth_attach.attach_line(xyz, art, [0.0, 0.0, 1.0])
        panels = cloth_attach.panels(xyz)
        print('CLOTH_PROBE attach %s: %d panels %s, attach line %s' % (
            a['name'], len(panels), [len(p) for p in panels], line))
        shapes = [(b['bone'], sh) for b in bodies for sh in core.body_tapered(b, tms)]
        for i in line:
            clear = sorted((-cloth_rest.depth(xyz[i], sh), b) for b, sh in shapes)[:2]
            print('CLOTH_PROBE attach %s particle %3d max distance now %.2f art %.2f, at rest %s' % (
                a['name'], i, md[i], art[i], ', '.join('%.2f cm off %s' % c for c in clear)))
    print('CLOTH_PROBE wrote %s' % out)
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
