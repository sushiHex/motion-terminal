"""The retarget arm stage's speed-ups change no number: the hand-written 3x3 algebra and segment helpers against
the generator forms they replace, bit for bit, and the locals' memo (ArmSwing.memo) against the stage run without
it."""
import contextlib
import json
import math
import random

import acclaim as ac
import mocap_retarget as mr
import test_mocap_arm_rules as rules
import test_mocap_retarget as tr


# --- the generator forms the hand-written ones replace (acclaim and mocap_retarget before the speed-up) ------------
def _mat_mul_ref(a, b):
    return tuple(tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)) for i in range(3))


def _mat_vec_ref(m, v):
    return tuple(sum(m[i][k] * v[k] for k in range(3)) for i in range(3))


def _transpose_ref(m):
    return tuple(tuple(m[j][i] for j in range(3)) for i in range(3))


def _seg_dist_ref(p, a, b):
    ab = [b[i] - a[i] for i in range(3)]
    n = sum(c * c for c in ab)
    t = 0.0 if n < 1e-18 else max(0.0, min(1.0, sum((p[i] - a[i]) * ab[i] for i in range(3)) / n))
    return math.dist(p, [a[i] + t * ab[i] for i in range(3)])


def _seg_closest_ref(p, a, b):
    ab = [b[i] - a[i] for i in range(3)]
    n = sum(c * c for c in ab)
    t = 0.0 if n < 1e-18 else max(0.0, min(1.0, sum((p[i] - a[i]) * ab[i] for i in range(3)) / n))
    return [a[i] + t * ab[i] for i in range(3)]


SPECIAL = [0.0, -0.0, 1.0, -1.0, 1e-300, -1e-300, 5e-324, 1e308, -1e308, 0.1, 1.0 / 3.0, 2.0 ** 53, 0, 1, -2]


def _value(r):
    x = r.random()
    if x < 0.15:
        return r.choice(SPECIAL)
    if x < 0.4:
        return r.uniform(-1.0, 1.0) * 10.0 ** r.randint(-12, 12)
    return r.uniform(-2.0, 2.0)


def _exact(x):
    """repr of a nested result: every float by its own digits (-0.0 apart from 0.0), ints apart from floats."""
    return repr(x)


def test_the_3x3_algebra_is_the_generator_form_bit_for_bit():
    r = random.Random(7)
    for _ in range(20000):
        a = tuple(tuple(_value(r) for _ in range(3)) for _ in range(3))
        b = [[_value(r) for _ in range(3)] for _ in range(3)]
        v = [_value(r) for _ in range(3)]
        assert _exact(ac.mat_mul(a, b)) == _exact(_mat_mul_ref(a, b))
        assert _exact(ac.mat_vec(a, v)) == _exact(_mat_vec_ref(a, v))
        assert _exact(ac.transpose(b)) == _exact(_transpose_ref(b))
    # catastrophic cancellation, where sum's compensated float path differs from left-to-right addition
    a = ((1e16, 1.0, -1e16), (1.0, 1e-16, -1.0), (0.1, 0.2, 0.3))
    b = ((1.0, 0.0, 0.0), (1.0, 1.0, 0.0), (1.0, 0.0, 1.0))
    assert _exact(ac.mat_mul(a, b)) == _exact(_mat_mul_ref(a, b))
    assert ac.mat_mul(a, b)[0][0] == 1.0                    # the compensated sum's; plain addition gives 0.0


def test_the_segment_helpers_are_the_generator_form_bit_for_bit():
    r = random.Random(11)
    for _ in range(20000):
        p, a = [_value(r) for _ in range(3)], [_value(r) for _ in range(3)]
        b = list(a) if r.random() < 0.05 else [_value(r) for _ in range(3)]
        try:
            want = _exact(_seg_dist_ref(p, a, b)), _exact(_seg_closest_ref(p, a, b))
        except (OverflowError, ZeroDivisionError, ValueError) as exc:
            want = type(exc)
        try:
            got = _exact(mr._seg_dist(p, a, b)), _exact(mr._seg_closest(p, a, b))
        except (OverflowError, ZeroDivisionError, ValueError) as exc:
            got = type(exc)
        assert got == want, (p, a, b)


def _corr(keys, deg=30.0):
    return {'l': {k: (ac.quat_from_matrix(rules._rx(deg)), ac.quat_from_matrix(rules._rz(-12.0)),
                      ac.quat_from_matrix(rules._rx(8.0))) for k in keys}}


def test_a_kept_local_is_the_computed_one_and_follows_its_corrections():
    """inside a memo scope a local is computed once and is the scope-free one exactly; a changed correction (one
    float, even 0.0 against -0.0) is a different key"""
    m, keys = rules._all_rules_model()
    corr = _corr(keys)
    bones = ('clavicle_l', 'upperarm_l', 'lowerarm_l', 'hand_l')
    want = {(k, b): _exact(m._local(k, b, 0.8, corr)) for k in keys for b in bones}
    assert m._memo is None
    with m.memo():
        for _ in range(2):
            for k in keys:
                for b in bones:
                    assert _exact(m._local(k, b, 0.8, corr)) == want[k, b]
        kept = len(m._memo)
        for k in keys:
            m._local(k, 'hand_l', 0.8, corr)
        assert len(m._memo) == kept                     # read back, not computed again
        moved = _corr(keys, 31.0)
        for k in keys:
            assert _exact(m._local(k, 'upperarm_l', 0.8, moved)) == _exact(m._local_raw(k, 'upperarm_l', 0.8, moved))
        zero = {'l': {keys[0]: [[0.0, 0.0, 0.0, 1.0]] * 3}}
        signed = {'l': {keys[0]: [[0.0, -0.0, 0.0, 1.0]] * 3}}
        assert m._corr_key(m._memo, zero, keys[0], 'upperarm_l') != m._corr_key(m._memo, signed, keys[0], 'upperarm_l')
        assert m._corr_key(m._memo, None, keys[0], 'upperarm_l') is None
    assert m._memo is None                              # the scope closes with its frame solve / call


def test_a_local_keys_every_correction_it_reads():
    """the hand reads its forearm's correction (_hand_parts) and the upper arm its forearm's (the hand-off): each
    keys its own side's corrections; a bone on no push joint reads none"""
    m, keys = rules._all_rules_model()
    memo = {}
    assert m._corr_sides(memo, 'hand_l') == ('l',)
    assert m._corr_sides(memo, 'upperarm_l') == ('l',)
    assert m._corr_sides(memo, 'clavicle_l') == ()


@contextlib.contextmanager
def _no_memo():
    """ArmSwing.memo opening no scope: every local computed, as before the memo"""
    saved = mr.ArmSwing.memo
    mr.ArmSwing.memo = lambda self: contextlib.nullcontext()
    try:
        yield
    finally:
        mr.ArmSwing.memo = saved


def _stage(profile):
    mr.TALLY.clear()
    rec, model = tr._swing(profile, frames=tr._sw_bake({}, tr._swing_upperarms))
    out = json.dumps({'rec': rec, 'corr': model.corr, 'rot': model.rotations(rec['alpha'], model.corr),
                      'frames': model.frames_at(rec['alpha'], None, model.corr)}, sort_keys=True, default=list)
    return out, dict(mr.TALLY)


def test_the_arm_stage_with_the_memo_is_the_stage_without_it_bit_for_bit():
    """the push-out (its frame solves inside one memo scope each) and every pose call: the same record, corrections,
    keys and poses to the last digit"""
    profile = tr._profile([tr._wall(50.0)])
    with _no_memo():
        bare, tally = _stage(profile)
    fast, _ = _stage(profile)
    assert tally.get('push_solve', 0) > 0                       # the solves ran
    assert fast == bare
