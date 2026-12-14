"""Run the leg stages again on the host, from a bake's recording (mocap_retarget_run --record-legs, or mocap_intake
--record-legs: <revision>/retarget/legs/<batch>_r<rev>_<body>_legs.json). No editor.

    python Scripts/leg_replay.py <record.json>                         # as the run planned it, knees before and after
    python Scripts/leg_replay.py <record.json> --no-reach              # the pelvis reach's proven-OFF
    python Scripts/leg_replay.py <record.json> --min-flex 6 --ease-s 0.15 --frames 40-60,170-190 --json out.json

The recording holds what mocap_retarget_run.leg_plan reads (the editor's sample of the bake's leg bones on every
frame, the labels, the landmarks, the stance profile and the source knees), so the replay plans on the same numbers.
It prints, per leg, the knee hitch (knee_hitch.measure) of the bake as sampled and of the legs as planned, the pelvis
drop, and the pivot's frames still past reach; --frames prints the knees per frame beside the source's and the drop.
"""
import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import mocap_retarget_run as run  # noqa: E402


def load(path):
    with open(path, encoding='utf-8') as fh:
        rec = json.load(fh)
    if rec.get('schema') != run.LEGS_RECORD_SCHEMA:
        raise SystemExit('%s: schema %r, this replay reads %r' % (path, rec.get('schema'), run.LEGS_RECORD_SCHEMA))
    return rec


def _frames_arg(text):
    want = set()
    for part in (text or '').split(','):
        if part:
            a, _, b = part.partition('-')
            want |= set(range(int(a), int(b or a) + 1))
    return want


def summary(legs, source_flex=None, inputs=None):
    """The replay's numbers: per stage and leg the knee hitch, the drop, the pivot's frames past reach."""
    reach = legs['reach']
    out = {'knee': run.knee_report(legs['knee'], source_flex),
           'reach': {k: v for k, v in reach.items() if k != 'drop'},
           'drop_max_cm': round(max((reach.get('drop') or {}).values(), default=0.0), 4),
           'pivot_unreachable': {s: leg.get('unreachable') or [] for s, leg in legs['plan']['legs'].items()},
           'pivot_shortfall_cm': {s: round(leg.get('reach_shortfall_cm') or 0.0, 4)
                                  for s, leg in legs['plan']['legs'].items()},
           'lowered_unreachable': legs['lowered']['unreachable'],
           'pre_plant': run.pre_plant_report(legs, inputs) if inputs else None}
    return out


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('record')
    p.add_argument('--no-reach', action='store_true')
    p.add_argument('--min-flex', type=float, default=None, help='the bend a knee keeps (mocap_reach.MIN_FLEX_DEG)')
    p.add_argument('--ease-s', type=float, default=None, help='the drop\'s ease (mocap_reach.EASE_S)')
    p.add_argument('--ramp-frames', type=int, default=None,
                   help='the plant ramps\' frames (mocap_pivot.RAMP_FRAMES); 0: the 4-frame linear blend before round 19')
    p.add_argument('--frames', default=None, help='frames to print per leg, e.g. 40-60,170-190')
    p.add_argument('--json', default=None)
    args = p.parse_args(argv)
    rec = load(args.record)
    inputs = dict(rec['inputs'])
    if args.no_reach:
        inputs['reach'] = False
    extra = {}
    if args.min_flex is not None:
        extra['min_flex'] = args.min_flex
    if args.ease_s is not None:
        extra['ease_s'] = args.ease_s
    inputs['reach_args'] = extra
    if args.ramp_frames is not None:
        inputs['ramp_frames'] = args.ramp_frames or None
    legs = run.leg_plan(inputs)
    out = summary(legs, inputs.get('source_flex'), inputs)
    print('%s: pelvis drop up to %.3f cm on %d frame(s); pivot past reach %s' % (
        os.path.basename(args.record), out['drop_max_cm'], out['reach'].get('frames', 0),
        {s: len(v) for s, v in out['pivot_unreachable'].items()}))
    for stage, by in out['knee'].items():
        for s, m in sorted(by.items()):
            print('  %-5s knee %s: hitch %.1f deg at %s; straight %d frame(s), longest %d; largest step %.1f deg at %s;'
                  ' min %.1f; locked while the source bends %s; straighter than its floor by %s deg' % (
                      stage, s, m['hitch_deg'], m['hitch_frame'], m['straight_frames'], m['longest_straight'],
                      m['max_step_deg'], m['max_step_frame'], m['min_deg'], m.get('locked_vs_source'),
                      m.get('excess_straight_deg')))
    for stage, by in (out['pre_plant'] or {}).items():
        for s, pts in sorted(by.items()):
            print('  %-5s pre-plant %s: %s' % (stage, s, '; '.join(
                '%s accel %.0f cm/s^2, %d forward / %d vertical reversal(s)' % (
                    k, m['accel_max_cm_s2'], m['reversals_fwd'], m['reversals_up']) for k, m in sorted(pts.items()))))
    want = _frames_arg(args.frames)
    if want:
        drop = legs['reach'].get('drop') or {}
        src = inputs.get('source_flex') or {}
        for s in sorted(legs['knee']['final']):
            print('leg %s: frame  bake  final  source  drop(cm)' % s)
            for f in sorted(want):
                if f < len(legs['knee']['final'][s]):
                    sv = src.get(s, [None] * (f + 1))[f] if src.get(s) else None
                    print('    %4d  %5.1f  %5.1f  %6s  %.3f' % (
                        f, legs['knee']['bake'][s][f], legs['knee']['final'][s][f],
                        '-' if sv is None else '%.1f' % sv, drop.get(f, 0.0)))
    if args.json:
        with open(args.json, 'w', encoding='utf-8') as fh:
            json.dump(dict(out, knee_series=legs['knee'], drop={str(k): v for k, v in
                                                                (legs['reach'].get('drop') or {}).items()}),
                      fh, indent=1, default=list)
    return 0


if __name__ == '__main__':
    sys.exit(main())
