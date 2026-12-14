"""The contract take: one Template pawn driven through Idle, Locomotion, Action and Airborne on the plain army stage,
with the Template's ten contract variables read off the running anim instance on every rendered frame.

Pure Python, imported by the host (site_contract_capture.py) and by the editor-side driver
(pie_site_contract_drive.py); nothing here imports `unreal`, so every rule below is unit-tested
(test_site_contract.py).

THE RULE THE WHOLE TAKE EXISTS FOR: a number shown beside a frame is a number the engine held at that frame.
  * The driver writes only what gameplay writes: the movement component's mode and velocity (the source the Template
    derives Speed, IsFalling and GroundedFlag from), a real launch for the jump, and the one-shot UpperBodyState=1
    trigger. Every other contract variable is left at its default and recorded as read.
  * Each row is one rendered frame ('out', the MRQ output index, the convention dyn_overlay draws by).
  * A still is chosen only where the displayed values are the same on the frames either side of it, so a one-frame
    disagreement about which pre-tick shaped which output frame cannot change a shown digit.
  * A state counts as captured only when the graph's own read says so (the Locomotion machine's dominant state, the
    UpperBody slot's montage weight), never because the schedule meant it.
"""
import math

# The Template's contract: name, who sets it, unit for display. docs/guide.md "The Template's contract".
CONTRACT = (
    ('Speed', 'derived', 'cm/s'),
    ('IsFalling', 'derived', None),
    ('GroundedFlag', 'derived', None),
    ('UpperBodyState', 'written', None),
    ('TurnYawDelta', 'written', 'deg'),
    ('AimYaw', 'written', 'deg'),
    ('AimPitch', 'written', 'deg'),
    ('WeaponIKAlpha', 'written', None),
    ('RifleModeAlpha', 'written', None),
    ('AimOffsetAlpha', 'written', None),
)
CONTRACT_NAMES = tuple(c[0] for c in CONTRACT)
# Read alongside, never written and not part of the ten: the foot-IK gate the EventGraph recomputes.
WITNESS_VARS = ('FootIKAlpha',)
SLOT = 'UpperBody'
# What the Template's EventGraph plays into SLOT on UpperBodyState 1 (a literal in ABP_MT_Locomotion, which every hero
# ABP inherits). Its animation and skeleton are the engine template's Mannequin content (/Game/Characters/Mannequins).
ATTACK_MONTAGE = '/Game/MT/AM_MT_Attack.AM_MT_Attack'


def action_missing(events):
    """Why no frame can read as action on this take (None when nothing is known to be missing): the attack montage did
    not load, or loaded without a skeleton (its source content is not in the project), so every Montage_Play of it is
    refused."""
    am = (events or {}).get('attack_montage')
    if not am:
        return None
    if not am.get('loaded'):
        return '%s does not load' % am.get('path')
    if not am.get('skeleton'):
        return ('%s has no skeleton here (its animation and skeleton live in /Game/Characters/Mannequins, which this '
                'project does not have), so the EventGraph\'s Montage_Play is refused on every hero' % am.get('path'))
    return None
MACHINE = 'Locomotion'

STATES = ('idle', 'locomotion', 'airborne', 'action')
REF_LABEL = 'MT_SiteContract_Ref'  # the unsimulated reference pawn's label and second tag (it carries LABEL too)


def pick_tagged_pawn(found, ref=False):
    """Index of the one pawn among the actors carrying the take's tag: the shown pawn, or with ref=True the reference
    pawn (the one whose 'ref' is true). `found` is a list of dicts with 'class', 'label', 'pawn' (whether the actor is
    a Pawn) and 'ref': `place` also tags a floor extension (a StaticMeshActor) and the reference pawn so the cleanup by
    tag removes them, so the tag alone never counts the pawn. Raises ValueError naming every tagged actor when the
    count is not exactly one."""
    pawns = [i for i, f in enumerate(found) if f.get('pawn') and bool(f.get('ref')) == ref]
    if len(pawns) != 1:
        seen = ', '.join('%s "%s"%s' % (f.get('class'), f.get('label'), '' if f.get('pawn') else ' (not a pawn)')
                         for f in found) or 'none'
        raise ValueError('expected one PIE %s pawn tagged %s, found %d among %d tagged actors: %s (run place before '
                         'the render)' % ('reference' if ref else 'shown', LABEL, len(pawns), len(found), seen))
    return pawns[0]


def record_problem(rec):
    """Why a driver record is not a complete run (None when it is): the render can finish while the driver has stopped
    on an error, so a finished render alone is not a captured take."""
    if rec is None:
        return 'the driver wrote no record'
    if rec.get('error'):
        return 'the driver stopped with an error: %s' % rec['error']
    if not rec.get('final'):
        return 'the record is not final (the render ended before the driver read its last frame)'
    return None


LABEL = 'MT_SiteContract'          # the placed pawn's actor label and tag (AnimDebugTools finds it by label)

FPS = 60                             # Seq_Army's display rate: MRQ steps the world at it
RUN_CM_S = 450.0                     # the montage take's run speed
LAUNCH_CM_S = 380.0                  # the jump: apex v^2 / 2g = 73.7 cm at 980 cm/s^2
GRAVITY_CM_S2 = 980.0

# Seconds of rendered output (frame / FPS). Before frame 0 (MRQ warm-up) and for the first 2 s the pawn settles under
# real movement: the first Aurora take began in the air (z 158 at frame 0, landing at 1.5 s), so the idle window
# starts after a settle that covers a fall from there.
#
# The pawn really travels: the run moves it through the world at speed_at(t), the camera following it (follow). Held
# in place (movement mode None, the velocity written but never integrated), the hero's cloth and chains saw no travel:
# the dynamics rig takes its air from the component's own world motion (dynamics_rig.py AirPos) and the mesh cloth
# inherits the reference bone's, so the dress hung straight down through a 450 cm/s run. Real travel from START_X.
#
# The idle window is 4 s (it was 2.5): Aurora's idle is slow, and a 2.4 s loop could not hold a whole cycle (the seam
# read 7.9 times an ordinary frame step).
SCHEDULE = {
    'settle_end': 2.0,
    'idle': (2.0, 6.0),
    'run_ramp': (6.0, 7.0),
    'locomotion': (7.5, 11.0),
    'attacks': (11.5, 14.0, 16.5),
    'action': (11.4, 18.4),
    'decel': (18.6, 19.6),
    'launch': 21.0,
    'airborne': (20.9, 23.0),
    'end': 24.0,
}
# Loop length per state, seconds (None: a still and a clip played once). The action loop spans one attack period.
LOOPS = {'idle': (1.6, 3.9), 'locomotion': (0.8, 2.0), 'action': (2.3, 2.7), 'airborne': None}
# A loop's seam (its last frame to its first) may read at most this many times the loop's median frame step; a longer
# seam is a visible jump, and the state is not captured.
SEAM_MAX = 2.0

# Where the pawn starts (x, cm; it runs along +X) and the stage floor it must stay on: Lvl_MT_Army's floor is a 140 m
# cube (pie_dynamics_drive.py, the floor extension's note), its top at z 0, centred on the origin.
START_X_CM = -3000.0
STAGE_FLOOR_HALF_CM = 7000.0
# The unsimulated reference pawn (the same drive, no dynamics, its cloth blended out, hidden from the camera): what
# the simulated one is measured against. Its own lane, so the two capsules never meet.
REF_LANE_Y_CM = 300.0

# What each state must read as. slot: the UpperBody slot's montage weight.
SLOT_OWNED = 0.5
SLOT_EMPTY = 0.05


def total_frames(schedule=SCHEDULE, fps=FPS):
    return int(round(schedule['end'] * fps))


def clock(out, fps=FPS):
    """Seconds of rendered output for MRQ output index `out`; None during warm-up (out None or negative)."""
    if out is None or out < 0:
        return None
    return out / float(fps)


def _lerp(a, b, f):
    f = max(0.0, min(1.0, f))
    return a + (b - a) * f


def speed_at(t, schedule=SCHEDULE, run=RUN_CM_S):
    """The ground speed written to the movement component at output time t (0 during warm-up)."""
    if t is None:
        return 0.0
    r0, r1 = schedule['run_ramp']
    d0, d1 = schedule['decel']
    if t < r0:
        return 0.0
    if t < r1:
        return _lerp(0.0, run, (t - r0) / (r1 - r0))
    if t < d0:
        return run
    if t < d1:
        return _lerp(run, 0.0, (t - d0) / (d1 - d0))
    return 0.0


def travel_cm(schedule=SCHEDULE, run=RUN_CM_S, fps=FPS):
    """How far the run carries the pawn (cm): speed_at summed over the take's frames, as the driver writes it."""
    return sum(speed_at(n / float(fps), schedule, run) for n in range(total_frames(schedule, fps))) / float(fps)


def follow(cam, at_xy):
    """The camera for a pawn standing at at_xy = (x, y): `cam` (camera(), framed on a pawn at its 'at') moved with the
    pawn on the ground plane, its height and angles unchanged, so the pawn holds one framing while it travels and the
    jump still reads as rising in the frame. Returns (loc, look)."""
    ax, ay = cam.get('at', (0.0, 0.0))
    dx, dy = at_xy[0] - ax, at_xy[1] - ay
    loc, look = cam['loc'], cam['look']
    return ((loc[0] + dx, loc[1] + dy, loc[2]), (look[0] + dx, look[1] + dy, look[2]))


def attacks_due(t, fired, schedule=SCHEDULE):
    """Indices of attacks whose time has come and which have not fired yet."""
    if t is None:
        return []
    return [i for i, a in enumerate(schedule['attacks']) if i not in fired and t >= a]


def launch_due(t, launched, schedule=SCHEDULE):
    return t is not None and not launched and t >= schedule['launch']


def apex_cm(launch=LAUNCH_CM_S, g=GRAVITY_CM_S2):
    return launch * launch / (2.0 * g)


# --- the anim instance's replies -------------------------------------------------------------------------------------

def parse_reply(name, reply):
    """A GetAnimVariable reply ('<name> = <value>') as a Python value: bool for 'true'/'false', int for an integer
    literal, float otherwise. None when the reply is an error or names another variable, or the value is not finite:
    a failed read must never become a number."""
    s = str(reply).strip()
    head = name + ' ='
    if not s.startswith(head):
        return None
    v = s[len(head):].strip()
    if v in ('true', 'false'):
        return v == 'true'
    try:
        if v.lstrip('-').isdigit():
            return int(v)
        f = float(v)
    except ValueError:
        return None
    return f if math.isfinite(f) else None


def dominant_state(debug_text, machine=MACHINE):
    """(state, weight) of the heaviest state of `machine` in a GetAnimDebugState dump, or (None, 0.0). The same read as
    mt_drive.dominant_state, with the weight kept."""
    cur, best, best_w = None, None, 0.0
    for line in str(debug_text).splitlines():
        s = line.strip()
        if s.startswith("machine '"):
            cur = s.split("'")[1]
        elif s.startswith("state '") and cur == machine:
            try:
                w = float(s.rsplit(' ', 1)[1])
            except (IndexError, ValueError):
                w = 0.0
            if w > best_w:
                best, best_w = s.split("'")[1], w
    return best, best_w


# --- what a frame shows ----------------------------------------------------------------------------------------------

def fmt(name, value):
    """The display string for a contract or witness value. A failed read shows as 'n/a', never as a number."""
    if value is None:
        return 'n/a'
    if isinstance(value, bool):
        return 'true' if value else 'false'
    if name == 'Speed':
        return '%d' % int(round(value))
    if name in ('UpperBodyState',):
        return '%d' % int(value)
    if name == 'GroundedFlag':
        return '%d' % int(round(value)) if abs(value - round(value)) < 1e-6 else '%.2f' % value
    if name in ('TurnYawDelta', 'AimYaw', 'AimPitch'):
        return '%.1f' % (0.0 if abs(value) < 0.05 else value)
    return '%.2f' % (0.0 if abs(value) < 0.005 else value)


def display(row):
    """Every string a figure built from this row may show: the ten, the witnesses, the state and the slot weight."""
    v = row.get('vars') or {}
    out = {n: fmt(n, v.get(n)) for n in CONTRACT_NAMES + WITNESS_VARS}
    out['state'] = row.get('state') or 'n/a'
    out['slot'] = fmt('slot', row.get('slot'))
    return out


def readouts(row):
    """The three readouts the figure carries per tab, from one row: (label, value, unit)."""
    d = display(row)
    return [('Speed', d['Speed'], 'cm/s'), ('IsFalling', d['IsFalling'], None),
            ('UpperBody slot', d['slot'], 'montage weight')]


def qualifies(row, state, run=RUN_CM_S):
    """Does this frame read as `state`, by the graph's own account?"""
    v = row.get('vars') or {}
    st, slot, spd = row.get('state'), row.get('slot'), v.get('Speed')
    # every one of the ten must have been read: a frame with a failed read is not a frame of the ten-variable figure
    if slot is None or any(v.get(n) is None for n in CONTRACT_NAMES):
        return False
    if state == 'idle':
        return st == 'Idle' and spd < 1.0 and v['IsFalling'] is False and slot < SLOT_EMPTY
    if state == 'locomotion':
        return st == 'Locomotion' and spd >= 0.9 * run and v['IsFalling'] is False and slot < SLOT_EMPTY
    if state == 'airborne':
        return v['IsFalling'] is True and st in ('Jump', 'Fall')
    if state == 'action':
        return st == 'Locomotion' and slot >= SLOT_OWNED and v['IsFalling'] is False
    raise ValueError(state)


def rendered(rows):
    """{out: row} for the rows that name a rendered frame. Two rows naming one frame keep the later one (the slate
    pre-tick can fire more than once per world step; the driver already drops repeated game times)."""
    by = {}
    for r in rows:
        if r.get('out') is not None and r['out'] >= 0:
            by[int(r['out'])] = r
    return by


def window_rows(rows, state, schedule=SCHEDULE, fps=FPS):
    """The rendered rows inside the state's schedule window, in output order."""
    lo, hi = schedule[state]
    by = rendered(rows)
    return [by[n] for n in sorted(by) if lo <= n / float(fps) < hi]


def stable(by_out, n, keys=None):
    """True when frames n-1, n and n+1 exist and show the same strings for `keys` (default: every display key)."""
    if not all(k in by_out for k in (n - 1, n, n + 1)):
        return False
    d = [display(by_out[k]) for k in (n - 1, n, n + 1)]
    keys = keys or list(d[1])
    return all(d[0][k] == d[1][k] == d[2][k] for k in keys)


# The keys a still's stability is judged on: the three readouts and the ten (state name too).
STILL_KEYS = ('state', 'slot') + CONTRACT_NAMES
# In a real jump Speed is the length of the 3D velocity, which gravity changes on every frame (about 16 cm/s per frame
# at 60 fps), so no airborne frame has a Speed equal to its neighbours'. The airborne still is judged on everything
# else; its Speed is the value read on that row, and the record says so (state_report 'unstable').
UNSTABLE_KEYS = {'airborne': ('Speed',)}


def still_keys(state):
    return tuple(k for k in STILL_KEYS if k not in UNSTABLE_KEYS.get(state, ()))


def pick_still(rows, state, schedule=SCHEDULE, fps=FPS):
    """The rendered frame the tab's still and its numbers come from, or None. Among frames in the state's window that
    qualify, are flanked by qualifying frames and whose shown values are stable across them: for airborne the highest
    (the apex, by the actor's z), for action the heaviest slot weight, otherwise the one nearest the window's middle."""
    by = rendered(rows)
    cand = [r for r in window_rows(rows, state, schedule, fps)
            if all(qualifies(by[k], state) for k in (r['out'] - 1, r['out'], r['out'] + 1) if k in by)
            and stable(by, r['out'], still_keys(state))]
    if not cand:
        return None
    if state == 'airborne':
        return max(cand, key=lambda r: (r.get('z') or 0.0, -r['out']))
    if state == 'action':
        return max(cand, key=lambda r: (r['slot'], -abs(r['out'] - _mid(schedule[state], fps))))
    mid = _mid(schedule[state], fps)
    return min(cand, key=lambda r: abs(r['out'] - mid))


def qualifying_span(rows, state, schedule=SCHEDULE, fps=FPS):
    """(first, last) output index of the longest unbroken run of frames in the state's window that read as the state,
    or None. A loop is cut inside this span only: the first idle loop began in the tail of a landing (Land state)
    and its seam read 16x the idle's median frame step."""
    best, run = None, None
    for r in window_rows(rows, state, schedule, fps):
        if qualifies(r, state):
            run = (run[0], r['out']) if run and r['out'] == run[1] + 1 else (r['out'], r['out'])
        else:
            run = None
        if run and (best is None or run[1] - run[0] > best[1] - best[0]):
            best = run
    return best


def project(point, cam_loc, pitch_deg, yaw_deg, hfov_deg, aspect=16 / 9):
    """Where a world point lands in a camera's image, as (u, v) in -1..1 (u right, v up), roll 0. None when the point
    is behind the camera. Checks the recorded framing: the pawn must be where the camera looks."""
    p, y = math.radians(pitch_deg), math.radians(yaw_deg)
    fwd = (math.cos(p) * math.cos(y), math.cos(p) * math.sin(y), math.sin(p))
    right = (-math.sin(y), math.cos(y), 0.0)
    up = (-math.sin(p) * math.cos(y), -math.sin(p) * math.sin(y), math.cos(p))
    d = tuple(a - b for a, b in zip(point, cam_loc))
    z = sum(a * b for a, b in zip(d, fwd))
    if z <= 0:
        return None
    t = math.tan(math.radians(hfov_deg) / 2.0)
    return (sum(a * b for a, b in zip(d, right)) / z / t, sum(a * b for a, b in zip(d, up)) / z / (t / aspect))


CROP_U = 0.75                      # the centred 4:3 crop of a 16:9 frame keeps |u| <= 0.75
FRAMING_U_MAX = 0.35               # the pawn's centre must sit this close to the crop's centre (crop units, -1..1)


def framing(row, height_cm, aspect=16 / 9):
    """{'u', 'v', 'ok', 'why'}: the pawn's centre (mesh origin plus half its height) through the camera the row
    recorded, in the crop's units. ok False when the row recorded no camera, or the pawn is off the crop's centre."""
    cam, mesh = row.get('cam'), row.get('mesh_w')
    if not cam or not mesh or cam.get('hfov') is None:
        return {'u': None, 'v': None, 'ok': False, 'why': 'the row recorded no camera or mesh position'}
    uv = project((mesh[0], mesh[1], mesh[2] + 0.5 * height_cm), cam['loc'], cam['pitch'], cam['yaw'], cam['hfov'],
                 aspect)
    if uv is None:
        return {'u': None, 'v': None, 'ok': False, 'why': 'the pawn is behind the camera'}
    u = uv[0] / CROP_U
    ok = abs(u) <= FRAMING_U_MAX and abs(uv[1]) <= 0.8
    out = {'u': round(u, 3), 'v': round(uv[1], 3), 'ok': ok,
           'why': None if ok else 'the pawn sits at u=%.2f, v=%.2f of the crop, not near its centre' % (u, uv[1])}
    gone = outside(row, aspect)
    if gone:
        out['outside'] = gone
        if out['ok']:
            out.update(ok=False, why='%s leaves the crop (u=%.2f, v=%.2f)' % (gone[0][0], gone[0][1], gone[0][2]))
    return out


EDGE = 0.02                        # an extent point must stay this far inside the crop's edge (crop units)


def outside(row, aspect=16 / 9, edge=EDGE):
    """The row's extent points (the driver's 'extent': world positions of the weapon's capsule ends and the head, hands
    and feet) that leave the 4:3 crop through the row's camera: [(name, u, v)], crop units, worst first. [] when the
    row has none or all are inside."""
    cam = row.get('cam')
    if not cam or cam.get('hfov') is None:
        return []
    gone = []
    for name, p in sorted((row.get('extent') or {}).items()):
        uv = project(p, cam['loc'], cam['pitch'], cam['yaw'], cam['hfov'], aspect)
        if uv is None:
            gone.append((name, float('inf'), float('inf')))
            continue
        u, v = uv[0] / CROP_U, uv[1]
        if abs(u) > 1.0 - edge or abs(v) > 1.0 - edge:
            gone.append((name, round(u, 3), round(v, 3)))
    return sorted(gone, key=lambda g: -max(abs(g[1]), abs(g[2])))


def clip_outside(rows, aspect=16 / 9):
    """The first rendered frame of `rows` (a loop or clip) with an extent point outside the crop: {'out', 'points'},
    or None when every frame keeps everything in."""
    for r in rows:
        gone = outside(r, aspect)
        if gone:
            return {'out': r.get('out'), 'points': gone}
    return None


def _mid(window, fps):
    return 0.5 * (window[0] + window[1]) * fps


def state_report(rows, state, schedule=SCHEDULE, fps=FPS):
    """Was the state captured, and on how many frames: {'state', 'captured', 'qualifying', 'window', 'still', 'why'}."""
    win = window_rows(rows, state, schedule, fps)
    q = [r for r in win if qualifies(r, state)]
    still = pick_still(rows, state, schedule, fps)
    why = None
    if not win:
        why = 'no rendered frame in the window %s s' % (schedule[state],)
    elif not q:
        seen = sorted({(r.get('state'), round(r.get('slot') or 0.0, 2)) for r in win})[:6]
        why = 'no frame reads as %s (state, slot weight seen: %s)' % (state, seen)
    elif still is None:
        why = '%d frames read as %s but none is stable on both neighbours' % (len(q), state)
    return {'state': state, 'captured': why is None, 'qualifying': len(q), 'window': len(win),
            'still': still['out'] if still else None, 'why': why, 'unstable': list(UNSTABLE_KEYS.get(state, ()))}


# --- the loop --------------------------------------------------------------------------------------------------------

def choose_loop(frames, lo, hi, min_len, max_len):
    """The loop i..j (inclusive indices into `frames`, a sequence of equal-shape float arrays) inside lo..hi whose
    seam frame j -> frame i reads most like an ordinary step: minimises mean|frames[j] - frames[i-1]| over
    min_len <= j - i + 1 <= max_len. Returns (seam, i, j), or None when the window is too short."""
    best = None
    for i in range(max(lo, 1), hi + 1):
        for j in range(i + min_len - 1, min(hi, i + max_len - 1) + 1):
            d = float(abs(frames[j] - frames[i - 1]).mean())
            if best is None or d < best[0]:
                best = (d, i, j)
    return best


# When no true loop exists in the window (Aurora's idle: her body does not come back to any earlier pose within 1.6-3.9
# s, the closest return 0.67 cm off at 43 times her per-frame motion), the loop's last CROSSFADE_FRAMES frames are blended
# toward the frames that lead into its first, so the wrap reads as an ordinary step. The page is told (site.json
# loop.crossfade_frames): those frames are blends, not frames the engine rendered.
CROSSFADE_FRAMES = 15                # 0.25 s at 60 fps


def crossfade_plan(i, j, k=CROSSFADE_FRAMES):
    """The output frames of loop i..j (output indices) with its last k frames blended: [(frame, other, weight)] in
    order, `other` None for a plain frame, else the frame blended in at `weight` (0..1). The tail frame j-k+1+q is
    mixed with frame i-k+q at weight (q+1)/(k+1), so the loop's last frame is nearly frame i-1, the one that really
    leads into frame i. Needs i-k >= the window's first frame (the caller checks)."""
    if k <= 0:
        return [(n, None, 0.0) for n in range(i, j + 1)]
    if j - i + 1 <= 2 * k:
        raise ValueError('a %d-frame loop is too short for a %d-frame crossfade' % (j - i + 1, k))
    plain = [(n, None, 0.0) for n in range(i, j - k + 1)]
    return plain + [(j - k + 1 + q, i - k + q, (q + 1) / float(k + 1)) for q in range(k)]


def blended(frames, plan, at=0):
    """The plan's frames as arrays: frames[n - at] for a plain one, the weighted mix for a blended one."""
    return [frames[n - at] if o is None else frames[n - at] * (1.0 - w) + frames[o - at] * w for n, o, w in plan]


def loop_frames(state, fps=FPS):
    """(min, max) loop length in frames for a looping state, or None."""
    spec = LOOPS.get(state)
    if not spec:
        return None
    return int(round(spec[0] * fps)), int(round(spec[1] * fps))


# --- the camera ------------------------------------------------------------------------------------------------------

FILMBACK_MM = (23.76, 13.365)        # the CineCamera's default filmback (as every driver here assumes)


def camera(height_cm, apex=None, fill=0.78, focal_mm=35.0, azimuth_deg=30.0, tilt_deg=4.0, at=(0.0, 0.0), reach_cm=0.0):
    """A front-three-quarter camera on a pawn facing +X at `at`: the body plus its jump apex plus `reach_cm` (how far
    a held weapon rises above the head: reach()) fill `fill` of the frame height. The driver moves it with the pawn
    (follow). Returns {'loc': (x, y, z), 'look': (x, y, z), 'at', 'focal_mm', 'distance_cm', 'cover_v_cm',
    'reach_cm'}."""
    apex = apex_cm() if apex is None else apex
    span = height_cm + apex + max(0.0, float(reach_cm))
    cover_v = span / fill
    dist = cover_v * focal_mm / FILMBACK_MM[1]
    look_z = 0.5 * span - 0.04 * cover_v      # a little floor below the feet for the contact shadow
    a = math.radians(azimuth_deg)
    loc = (at[0] + dist * math.cos(a), at[1] - dist * math.sin(a), look_z + dist * math.tan(math.radians(tilt_deg)))
    return {'loc': tuple(round(c, 2) for c in loc), 'look': (at[0], at[1], round(look_z, 2)), 'at': tuple(at),
            'focal_mm': focal_mm, 'distance_cm': round(dist, 1), 'cover_v_cm': round(cover_v, 1),
            'reach_cm': round(max(0.0, float(reach_cm)), 1)}


# The weapon's rise above the head when no earlier take measured it: this share of the held prop's length (a blade
# raised in the hand at about head height). The first Aurora take put the sword tip out of the top of the frame.
REACH_SHARE = 0.5
REACH_MARGIN_CM = 10.0


def reach(props=(), rows=(), height_cm=0.0, apex=None):
    """How far above the body plus its jump apex the camera must also cover (cm). From a take's measured extents when
    `rows` carry them (the highest extent point over all rows, less the floor, less height + apex, plus a margin): what
    the hero actually did. Otherwise REACH_SHARE of the longest held prop (props: [{'a', 'b'}], the capsule ends in
    the bone's frame, mocap_retarget.swing_props). 0 with neither."""
    apex = apex_cm() if apex is None else apex
    tops = [p[2] for r in rows for p in (r.get('extent') or {}).values() if p]
    if tops:
        return max(0.0, max(tops) - (height_cm + apex)) + REACH_MARGIN_CM
    lengths = [math.dist(p['a'], p['b']) for p in props or ()]
    return REACH_SHARE * max(lengths) if lengths else 0.0


# --- what the page embeds ---------------------------------------------------------------------------------------------

def site_record(state, rows, still, loop=None, web_fps=30, fps=FPS):
    """The data a page may show for one state: the still's strings and, for a loop or clip, the strings of every frame
    the web encode keeps (every fps/web_fps-th from its first), in order. Strings only, as display() made them."""
    by = rendered(rows)
    rec = {'state': state, 'still_out': still['out'], 'still': display(still),
           'still_unstable': list(UNSTABLE_KEYS.get(state, ())),
           'derived': [n for n, who, _ in CONTRACT if who == 'derived'],
           'written': [n for n, who, _ in CONTRACT if who == 'written'], 'units': {n: u for n, _, u in CONTRACT if u}}
    if loop:
        i, j = loop
        step = max(1, int(round(fps / float(web_fps))))
        rec['loop'] = {'first_out': i, 'last_out': j, 'web_fps': web_fps,
                       'frames': [display(by[n]) for n in range(i, j + 1, step) if n in by]}
    return rec
