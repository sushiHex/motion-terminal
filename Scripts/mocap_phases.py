"""Mocap contact phases: when the heel is the planted point and when only the ball is (issue #60, toe-roll pivot).

    contacts = draft_phases(canon, contacts, clip)       # each contact gains "phases": [{landmark, source_frames}]
    python Scripts/mocap_phases.py <canon.json> <labels.json> [--trace]   # writes the phases into the labels in place

The confirmed labels mark every planted window "both". A toe-roll pivot needs the split inside the window: the heel
is the planted point at heel strike, then the foot is flat (both), then the heel lifts and the foot rolls over the
ball (ball). The split is drafted from the same landmarks the evaluator measures (mocap_evaluate_run.source_landmarks:
heel below the ankle joint, ball below the toes joint, at the rest ground) posed per frame, on the revision 2 take
(floor drift removed, so the floor is height 0). It is a draft for a person to confirm; the labels' `status` (the
confirmed contacts) is untouched and `phases_status` says what the phases are.

A landmark is DOWN on a frame when its clearance is within HEIGHT_TOL_CM of the floor AND its horizontal speed is
below SPEED_TOL_CM_S. A frame where only the heel is down is "heel", only the ball "ball", both "both". A frame where
neither is down (the window is labelled planted, so one of them is) takes the landmark that is nearer to being down.
Runs shorter than MIN_RUN_FRAMES merge into the longer neighbour. Every frame of the window is covered, in order.
Host Python, stdlib only.
"""
import copy
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import mocap_evaluate as ev  # noqa: E402
import mocap_evaluate_run as mer  # noqa: E402

# Chosen from the per-contact traces of the revision 2 walk (CMU 07_01) and Charleston (93_03) takes: a flat planted
# foot sits at 0.3-1.0 cm for the heel (the heel point is a rest-pose approximation under the ankle joint) and
# -0.3-0.5 cm for the ball (slightly below the corrected floor), while a lifting heel climbs through 1 cm and keeps
# going to 2-3 cm by the end of the window. 1.0 cm therefore separates "heel down" from "heel lifting" without
# calling the early flat frames lifted; the ball never leaves that band inside a window, so only the heel splits it.
HEIGHT_TOL_CM = 1.0
# Planted landmarks still creep: the source's own planted slide is 1.5-2 cm over a window (about 5-10 cm/s) and
# per-frame jitter at 120 fps reads 5-15 cm/s. Speed is taken over +-SPEED_SPAN frames to damp the jitter; a landmark
# above 20 cm/s is travelling, not planted.
SPEED_TOL_CM_S = 20.0
SPEED_SPAN = 2
# 8 frames is 67 ms at 120 fps: below that the heel/ball flip is jitter around a threshold, not a roll.
MIN_RUN_FRAMES = 8


def _speed(samples, i, foot, lm, fps):
    lo, hi = max(0, i - SPEED_SPAN), min(len(samples) - 1, i + SPEED_SPAN)
    if hi == lo:
        return 0.0
    a = samples[lo]['landmarks'][foot][lm]['position']
    b = samples[hi]['landmarks'][foot][lm]['position']
    axes = [k for k in range(3) if k != ev.UP_AXIS]
    d = math.hypot(*[b[k] - a[k] for k in axes])
    return d / ((samples[hi]['source_frame'] - samples[lo]['source_frame']) / fps)


def frame_states(take, contact, fps):
    """[(source_frame, state, {lm: (clearance_cm, speed_cm_s)})] for each sample inside the contact's window."""
    a, b = contact['source_frames']
    samples = take['samples']
    out = []
    for i, s in enumerate(samples):
        if not a <= s['source_frame'] <= b:
            continue
        m = {}
        for lm in ('heel', 'ball'):
            rec = s['landmarks'][contact['foot']][lm]
            if 'clearance_cm' not in rec:
                raise ValueError('source frame %s: %s landmark invalid (%s)' % (s['source_frame'], lm, rec))
            m[lm] = (rec['clearance_cm'], _speed(samples, i, contact['foot'], lm, fps))
        down = {lm: m[lm][0] <= HEIGHT_TOL_CM and m[lm][1] <= SPEED_TOL_CM_S for lm in m}
        if down['heel'] and down['ball']:
            state = 'both'
        elif down['heel']:
            state = 'heel'
        elif down['ball']:
            state = 'ball'
        else:   # neither: the nearer to down, as excess over its own limits
            def excess(lm):
                return max(m[lm][0] / HEIGHT_TOL_CM, m[lm][1] / SPEED_TOL_CM_S)
            state = 'heel' if excess('heel') < excess('ball') else 'ball'
        out.append((s['source_frame'], state, m))
    return out


def _runs(states):
    runs = []
    for f, st, _ in states:
        if runs and runs[-1][0] == st:
            runs[-1][2] = f
        else:
            runs.append([st, f, f])
    return runs


def merge_short_runs(runs, min_run=MIN_RUN_FRAMES):
    """Merge runs shorter than min_run into their longer neighbour (the earlier on a tie) until none is short or one
    run is left; equal neighbours then join. Frames stay covered: a merge only relabels."""
    runs = [list(r) for r in runs]
    while len(runs) > 1:
        short = [i for i, r in enumerate(runs) if r[2] - r[1] + 1 < min_run]
        if not short:
            break
        i = min(short, key=lambda k: (runs[k][2] - runs[k][1], k))
        nbrs = [j for j in (i - 1, i + 1) if 0 <= j < len(runs)]
        j = max(nbrs, key=lambda k: (runs[k][2] - runs[k][1], -k))
        runs[j][1], runs[j][2] = min(runs[j][1], runs[i][1]), max(runs[j][2], runs[i][2])
        del runs[i]
        joined = []
        for r in runs:
            if joined and joined[-1][0] == r[0]:
                joined[-1][2] = r[2]
            else:
                joined.append(r)
        runs = joined
    return runs


def draft_phases(canon, contacts, clip=None, min_run=MIN_RUN_FRAMES):
    """A copy of contacts where each gains "phases": [{"landmark": heel|ball|both, "source_frames": [a, b]}], in
    order, contiguous, covering exactly the contact's source_frames. ValueError when a window has no sample."""
    take = mer.source_take(canon, clip)
    fps = canon['fps']
    out = []
    for c in contacts:
        c = copy.deepcopy(c)
        a, b = c['source_frames']
        states = frame_states(take, c, fps)
        if [f for f, _, _ in states] != list(range(int(a), int(b) + 1)):
            raise ValueError('window %s: the take lacks a sample on some frame of it' % (c['source_frames'],))
        runs = merge_short_runs(_runs(states), min_run)
        c['phases'] = [{'landmark': st, 'source_frames': [f0, f1]} for st, f0, f1 in runs]
        out.append(c)
    return out


def tolerance_text():
    return ('heel/ball down = clearance <= %g cm and horizontal speed <= %g cm/s (over +-%d frames), runs under %d '
            'frames merged' % (HEIGHT_TOL_CM, SPEED_TOL_CM_S, SPEED_SPAN, MIN_RUN_FRAMES))


def phases_status():
    return ("draft: heel/ball split from the revision-2 take's landmark heights and speeds, %s; to be confirmed by "
            'a person' % tolerance_text())


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    trace = '--trace' in argv
    args = [a for a in argv if a != '--trace']
    if len(args) != 2:
        print('usage: mocap_phases.py <revision 2 canon.json> <labels.json> [--trace]')
        return 2
    canon_path, labels_path = args
    with open(canon_path, encoding='utf-8') as fh:
        canon = json.load(fh)
    with open(labels_path, encoding='utf-8') as fh:
        labels = json.load(fh)
    try:
        ev.check_labels(labels)
        take = mer.source_take(canon, labels.get('clip'))
        if trace:
            for c in labels['contacts']:
                print('contact %s %s' % (c['foot'], c['source_frames']))
                for f, st, m in frame_states(take, c, canon['fps']):
                    print('  %4d %-4s heel %5.2f cm %5.1f cm/s | ball %5.2f cm %5.1f cm/s'
                          % (f, st, m['heel'][0], m['heel'][1], m['ball'][0], m['ball'][1]))
        labels['contacts'] = draft_phases(canon, labels['contacts'], labels.get('clip'))
        labels['phases_status'] = phases_status()
        ev.check_labels(labels)
    except (ValueError, KeyError, ev.EvaluationError) as e:
        print('refused: %s' % e)
        return 1
    with open(labels_path, 'w', encoding='utf-8', newline='\n') as fh:
        fh.write(format_labels(labels))
    for c in labels['contacts']:
        print('%s %s  %s' % (c['foot'], c['source_frames'],
                             '  '.join('%s %d-%d' % (p['landmark'], *p['source_frames']) for p in c['phases'])))
    return 0


def format_labels(labels):
    """The labels file's own layout: top-level fields one per line, contacts one line each."""
    lines = []
    keys = list(labels)
    for i, k in enumerate(keys):
        comma = ',' if i < len(keys) - 1 else ''
        v = labels[k]
        if isinstance(v, list) and v and all(isinstance(x, dict) for x in v):
            body = ',\n'.join('  ' + json.dumps(x, ensure_ascii=False) for x in v)
            lines.append(' %s: [\n%s\n ]%s' % (json.dumps(k), body, comma))
        else:
            lines.append(' %s: %s%s' % (json.dumps(k), json.dumps(v, ensure_ascii=False), comma))
    return '{\n' + '\n'.join(lines) + '\n}\n'


if __name__ == '__main__':
    sys.exit(main())
