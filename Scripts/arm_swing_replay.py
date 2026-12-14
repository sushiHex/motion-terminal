"""Run the arm stage and the held props' finish again on the host, from a bake's recording (mocap_retarget_run
--record-arms, or mocap_intake --record-arms: <revision>/retarget/arms/<batch>_r<rev>_<body>_arms.json). No editor.

    python Scripts/arm_swing_replay.py <record.json>                       # the recorded run, checked against its record
    python Scripts/arm_swing_replay.py <record.json> --heft-hz 2 --heft-aim tip --heft-frame component
    python Scripts/arm_swing_replay.py <record.json> --frames 10-20,300-315 --json out.json
    python Scripts/arm_swing_replay.py <record.json> --carry Plugins/MotionTerminal/Tests/Mocap/carry.json   # as the next bake

The recording holds what mocap_retarget.arm_swing reads (the editor's sample of the bake at every frame, the carry
plan, the source hands' acceleration bands and every switch), so the replay decides on the same numbers: its finish
record is compared with the recorded one (MATCH / DIFFERS). Per armed arm it prints the heft's tries and, on the
frames asked for, the weapon jerk row's reading of the arm without the finish and with it (raw and steadied chest)
against the band, and with --json writes all of it per frame.
"""
import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import mocap_retarget as mr  # noqa: E402
import mocap_retarget_run as run  # noqa: E402


def load(path):
    with open(path, encoding='utf-8') as fh:
        rec = json.load(fh)
    if rec.get('schema') != run.ARMS_RECORD_SCHEMA:
        raise SystemExit('%s: schema %r, this replay reads %r' % (path, rec.get('schema'), run.ARMS_RECORD_SCHEMA))
    return rec


def body_of(path):
    """The body a record was written for, from its file name (<batch>_r<rev>_<body>_arms.json): the carry.json entry
    --carry reads."""
    name = os.path.basename(path)
    if not name.endswith('_arms.json'):
        raise SystemExit('%s: not a <batch>_r<rev>_<body>_arms.json record name' % path)
    return name[:-len('_arms.json')].split('_')[-1]


def _frames_arg(text, keys):
    if not text:
        return list(keys)
    want = set()
    for part in text.split(','):
        a, _, b = part.partition('-')
        want |= set(range(int(a), int(b or a) + 1))
    return [k for k in keys if int(k) in want]


def jerk_table(model, rec, inputs, frames=None):
    """{side: {bone: {frame: {...}}}}: the weapon jerk row's reading per frame of each armed arm's held props without
    the finish and as it ships, against the raw and the steadied chest, beside the band (jerk_over's)."""
    dt = inputs['dt']
    roles, parents = inputs['roles'], inputs['parents']
    keys = model.keys
    finished = model.finish
    model.finish = None
    bare = model.frames_at(rec['alpha'], None, model.corr)
    model.finish = finished
    final = model.frames_at(rec['alpha'], None, model.corr)
    src = inputs['source_accel'] or {}
    out = {}
    for p in inputs['props']:
        s = p['side']
        if s not in src:
            continue
        chest = parents[roles['clavicle_' + s]]
        reads = {}
        for name, fr in (('bare', bare), ('final', final)):
            for hz in (None, mr.JERK_STEADY_HZ):
                reads['%s_%s' % (name, 'steady' if hz else 'raw')] = mr.piece_accel(fr, keys, p['bone'], chest, dt, hz)
        rows = {}
        for i, k in enumerate(keys):
            if frames is not None and k not in frames:
                continue
            ref = max(src[s][max(0, i - mr.JERK_WINDOW):i + mr.JERK_WINDOW + 1])
            band = mr.JERK_GAIN * ref + mr.JERK_FLOOR_DPS2
            rows[int(k)] = dict({n: round(v[i], 1) for n, v in reads.items()}, band=round(band, 1))
        out.setdefault(s, {})[p['bone']] = rows
    return out


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('record')
    p.add_argument('--heft-hz', type=float, default=None)
    p.add_argument('--heft-frame', choices=mr.HEFT_FRAMES, default=None)
    p.add_argument('--heft-aim', choices=mr.HEFT_AIMS, default=None)
    p.add_argument('--no-heft', dest='heft', action='store_false')
    p.add_argument('--heft-follow-hz', type=float, default=None,
                   help='every hefted prop followed at this natural frequency (mocap_retarget.heft_follow)')
    p.add_argument('--carry', default=None,
                   help='a carry.json whose entry for the record\'s body sets the heft (heft_hz, heft_frame, heft_aim, '
                        'heft_follow_hz) over the record\'s: what the next bake would read')
    p.add_argument('--no-heft-follow', dest='heft_follow', action='store_false')
    p.add_argument('--frames', default=None, help='the frames of the per-frame table, e.g. 10-20,300-315')
    p.add_argument('--json', default=None)
    args = p.parse_args(argv)
    rec0 = load(args.record)
    inputs = dict(rec0['inputs'])
    changed = False
    if args.carry:
        with open(args.carry, encoding='utf-8') as fh:
            entry = json.load(fh).get(body_of(args.record))
        for k, v in run.heft_args(entry, argparse.Namespace(), inputs['props']).items():
            changed = changed or v != inputs.get(k)
            inputs[k] = v
    if args.heft_follow_hz is not None:
        inputs['heft_follow'] = {q['bone']: args.heft_follow_hz for q in inputs['props']}
        changed = True
    if not args.heft_follow:
        inputs['heft_follow'], changed = None, True
    if args.heft_hz is not None:
        inputs['heft'] = {q['bone']: args.heft_hz for q in inputs['props']}
        changed = True
    for key in ('heft_frame', 'heft_aim'):
        if getattr(args, key):
            inputs[key] = getattr(args, key)
            changed = True
    if not args.heft:
        inputs['heft'], changed = None, True
    rec, model = run.arm_swing_inputs(inputs)
    same = json.dumps(rec.get('finish'), sort_keys=True, default=list) == \
        json.dumps(rec0.get('finish'), sort_keys=True, default=list)
    print('%s: replay %s the recorded finish%s' % (os.path.basename(args.record), 'MATCHES' if same else 'DIFFERS FROM',
                                                     ' (inputs changed on the command line)' if changed else ''))
    fin = rec.get('finish') or {}
    for s, h in sorted((fin.get('heft') or {}).items()):
        print('arm %s heft: %s' % (s, {k: v for k, v in h.items() if k not in ('tried', 'plan', 'follow',
                                                                                 'bare_steady_dps2')}))
        for t in h.get('tried', []):
            print('    tried %s' % t)
        fo = h.get('follow')
        if fo:
            print('arm %s follow: %s; plan %s' % (s, {k: v for k, v in fo.items() if k not in ('tried', 'plan')},
                                                 fo.get('plan')))
            for t in fo.get('tried', []):
                print('    tried %s' % t)
    table = jerk_table(model, rec, inputs, set(_frames_arg(args.frames, model.keys)) if args.frames else None)
    if args.frames:
        for s, by in sorted(table.items()):
            for bone, rows in sorted(by.items()):
                print('arm %s %s: frame  bare raw / steady  final raw / steady  band (deg/s^2)' % (s, bone))
                for k, r in sorted(rows.items()):
                    print('    %4d  %9.0f / %9.0f  %9.0f / %9.0f  %9.0f' % (
                        k, r['bare_raw'], r['bare_steady'], r['final_raw'], r['final_steady'], r['band']))
    if args.json:
        with open(args.json, 'w', encoding='utf-8') as fh:
            json.dump({'matches': same, 'finish': fin, 'jerk': table}, fh, indent=1, default=list)
    return 0 if same or changed else 1


if __name__ == '__main__':
    sys.exit(main())
