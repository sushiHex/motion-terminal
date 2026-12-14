"""Mocap floor correction: the CMU take's floor drift removed as a recorded, revertible revision 2 (issue #66).

    knots = floor_drift(canon, labels)                  # [(source_frame, height_cm)]: where the planted feet sit
    text  = correct_amc(amc_text, skel, knots, cm_per_unit)
    make_revision(r1_manifest, labels, out_dir)         # a new delivery: revision r1 + 1, supersedes r1
    python Scripts/mocap_correct.py <r1 manifest.json> <labels.json> <out_dir>

Design: docs/specs/2026-11-16-mocap-intake-design.md, section 9, 'The simulated exchange, labelled': revision 2 is
labelled "controlled simulated correction", not a re-solve and never described as one. The label is carried in the
clip's `brief` (the manifest schema has no other free field, and `disclosed_defects` is for injected defects).

The take's planted feet sit above the rest ground and the height drifts over the take (CMU 07_01: about 1 cm early,
about 7 cm late). Each labelled contact window gives one knot: the median over the window of the planted foot's lowest
labelled landmark clearance, at the window's middle source frame. The correction lowers the AMC root's vertical
translation (ASF Y, canonical +Z) on every frame by the piecewise-linear drift, held flat outside the first and last
knot. Every other number and byte of the AMC is untouched; the ASF is copied unchanged. Revision 1 stays as delivered.
Host Python, stdlib only.
"""
import json
import math
import os
import re
import statistics
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import acclaim  # noqa: E402
import mocap_evaluate as ev  # noqa: E402
import mocap_evaluate_run as mer  # noqa: E402
import mocap_intake  # noqa: E402
import mocap_receive as mr  # noqa: E402

METHOD = ('floor drift fitted from the labelled plants: per contact window the median clearance of the planted '
          "foot's lowest landmark, piecewise-linear between window centres, held flat outside; root vertical "
          'translation lowered by it on every frame')
LABEL = 'controlled simulated correction'
VERTICAL = 'ty'                      # ASF Y, canonical +Z with the CMU basis


def window_heights(canon, labels):
    """[{'foot', 'landmark', 'source_frames', 'frame', 'height_cm'}] per labelled contact window (median planted
    clearance). ValueError when a window has no measurable sample or a non-finite value."""
    ev.check_labels(labels)
    take = mer.source_take(canon, labels.get('clip'))
    out = []
    for c in labels['contacts']:
        a, b = c['source_frames']
        lms = ('heel', 'ball') if c['landmark'] == 'both' else (c['landmark'],)
        values = []
        for s in take['samples']:
            if not a <= s['source_frame'] <= b:
                continue
            row = [s['landmarks'][c['foot']][lm].get('clearance_cm') for lm in lms]
            if any(v is None or not math.isfinite(v) for v in row):
                raise ValueError('window %s: a landmark is missing or not finite at source frame %s'
                                 % (c['source_frames'], s['source_frame']))
            values.append(min(row))
        if not values:
            raise ValueError('window %s has no sample in the take' % (c['source_frames'],))
        h = statistics.median(values)
        if not math.isfinite(h):
            raise ValueError('window %s: the median clearance is not finite' % (c['source_frames'],))
        out.append({'foot': c['foot'], 'landmark': c['landmark'], 'source_frames': [a, b], 'frame': (a + b) / 2,
                    'height_cm': h})
    return out


def floor_drift(canon, labels):
    """Sorted [(source_frame, height_cm)] knots. ValueError with fewer than 2 windows or a non-finite value."""
    windows = window_heights(canon, labels)
    if len(windows) < 2:
        raise ValueError('a floor fit needs at least 2 labelled contact windows (got %d)' % len(windows))
    by_frame = {}
    for w in windows:
        by_frame.setdefault(w['frame'], []).append(w['height_cm'])
    return [(f, sum(v) / len(v)) for f, v in sorted(by_frame.items())]


def drift_at(knots, source_frame):
    """Piecewise-linear between the knots; flat before the first and after the last."""
    if not knots:
        raise ValueError('no knots')
    if source_frame <= knots[0][0]:
        return knots[0][1]
    if source_frame >= knots[-1][0]:
        return knots[-1][1]
    for (f0, h0), (f1, h1) in zip(knots, knots[1:]):
        if f0 <= source_frame <= f1:
            return h0 + (h1 - h0) * (source_frame - f0) / (f1 - f0)
    raise ValueError('knots are not sorted')


def correct_amc(amc_text, skel, knots, cm_per_unit):
    """The AMC text with the root's vertical translation lowered by drift_at(frame) / cm_per_unit on every frame.
    Only that one token of each frame's root line changes."""
    order = skel['root']['order']
    if VERTICAL not in order:
        raise ValueError('the root has no %s channel (order %s)' % (VERTICAL, order))
    column = order.index(VERTICAL)
    out, frame = [], None
    for raw in amc_text.splitlines(keepends=True):
        body = raw.split('#', 1)[0].strip()
        tokens = body.split()
        if len(tokens) == 1 and tokens[0].isdigit():
            frame = int(tokens[0])
        elif tokens and tokens[0] == 'root' and frame is not None and '#' not in raw:
            delta = drift_at(knots, frame) / cm_per_unit
            if delta != 0.0:
                text = raw.rstrip()
                tail = raw[len(text):]
                pieces = [[m.group(1), m.group(2)] for m in re.finditer(r'(\s*)(\S+)', text)]
                slot = pieces[1 + column]
                value = float(slot[1]) - delta
                if not math.isfinite(value):
                    raise ValueError('frame %d: corrected value is not finite' % frame)
                slot[1] = '%.6f' % value
                raw = ''.join(a + b for a, b in pieces) + tail
        out.append(raw)
    return ''.join(out)


def _canon(asf_text, amc_text, clip):
    skel = acclaim.parse_asf(asf_text)
    motion = acclaim.parse_amc(amc_text, skel)
    canon = acclaim.to_canonical(skel, motion, mocap_intake.BASIS, fps=clip['fps_source'],
                                 source_frames=clip['source_frames'])
    return skel, canon


def _read(path):
    with open(path, 'rb') as fh:
        return fh.read()


def make_revision(r1_manifest_path, labels_path, out_dir):
    """Write the corrected delivery (take files, manifest.json, correction.json) into the empty out_dir."""
    if os.path.exists(out_dir) and os.listdir(out_dir):
        raise FileExistsError('%s exists and is not empty; a revision is written once' % out_dir)
    m = mr.load_manifest(r1_manifest_path)
    if len(m['clips']) != 1:
        raise ValueError('a correction takes one clip per delivery (got %d)' % len(m['clips']))
    clip = m['clips'][0]
    base = os.path.dirname(os.path.abspath(r1_manifest_path))
    raw = {}
    for kind in mr.CLIP_FILES:
        data = _read(os.path.join(base, *clip['files'][kind].split('/')))
        if mr.sha256_bytes(data) != clip['sha256'][kind]:
            raise ValueError('%s does not hash to the manifest value; the delivery is not revision %d as frozen'
                             % (clip['files'][kind], m['revision']))
        raw[kind] = data
    with open(labels_path, encoding='utf-8') as fh:
        labels = json.load(fh)
    asf = raw['asf'].decode('utf-8')
    amc = raw['amc'].decode('utf-8')
    skel, canon = _canon(asf, amc, clip)
    before = window_heights(canon, labels)
    knots = floor_drift(canon, labels)
    corrected = correct_amc(amc, skel, knots, acclaim.CM_PER_UNIT)
    _, canon2 = _canon(asf, corrected, clip)
    after = window_heights(canon2, labels)

    new_bytes = {'asf': raw['asf'], 'amc': corrected.encode('utf-8')}
    for kind in mr.CLIP_FILES:
        dest = os.path.join(out_dir, *clip['files'][kind].split('/'))
        os.makedirs(os.path.dirname(dest), exist_ok=True)
        with open(dest, 'wb') as fh:
            fh.write(new_bytes[kind])
    r2 = json.loads(json.dumps(m))
    r2['revision'] = m['revision'] + 1
    r2['supersedes'] = m['revision']
    c2 = r2['clips'][0]
    c2['sha256'] = {k: mr.sha256_bytes(new_bytes[k]) for k in mr.CLIP_FILES}
    c2['brief'] = '%s. Revision %d: %s (floor drift removed; not a re-solve).' % (
        clip['brief'].rstrip('. '), r2['revision'], LABEL)
    mr.validate_manifest(r2)
    record = {'label': LABEL, 'method': METHOD, 'cm_per_unit': acclaim.CM_PER_UNIT,
              'knots': [{'source_frame': f, 'height_cm': h} for f, h in knots],
              'r1_sha256': dict(clip['sha256']), 'r2_sha256': dict(c2['sha256']),
              'windows': [{'foot': b['foot'], 'landmark': b['landmark'], 'source_frames': b['source_frames'],
                           'before_cm': b['height_cm'], 'after_cm': a['height_cm']}
                          for b, a in zip(before, after)]}
    for name, value in (('manifest.json', r2), ('correction.json', record)):
        with open(os.path.join(out_dir, name), 'w', encoding='utf-8', newline='\n') as fh:
            fh.write(json.dumps(value, indent=1) + '\n')
    return record


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) != 3:
        print('usage: mocap_correct.py <r1 manifest.json> <labels.json> <out_dir>')
        return 2
    try:
        record = make_revision(*argv)
    except (ValueError, OSError, mr.ReceiveError, acclaim.AcclaimError, ev.EvaluationError) as e:
        print('refused: %s' % e)
        return 1
    for k in record['knots']:
        print('knot frame %8.1f  %.3f cm' % (k['source_frame'], k['height_cm']))
    for w in record['windows']:
        print('window %s %s  %.3f -> %.3f cm' % (w['foot'], w['source_frames'], w['before_cm'], w['after_cm']))
    return 0


if __name__ == '__main__':
    sys.exit(main())
