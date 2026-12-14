"""Scripts/chain_bend.py: a chain's joint bends and turn per rendered frame, from a review's samples."""
import math

import pytest

import chain_bend as cb

I = [0.0, 0.0, 0.0, 1.0]
PROFILE = {'secondary': {'parts': [{'root': 't1', 'bones': ['t1', 't2', 't3'], 'parent': 'hub'}]},
           'colliders': {'chains': {'t1': {'tails': [{'bone': 't3', 'local': [0, 0, -2]}]}}}}


def _yaw(deg):
    h = math.radians(deg) / 2.0
    return [0.0, 0.0, math.sin(h), math.cos(h)]


def _row(k, bend_deg, hub_yaw=0.0, drop=None):
    """A chain hanging down -Z from the hub, its last link bent by bend_deg toward +X; the whole thing turned with the
    hub by hub_yaw about Z (body motion, not the chain's)."""
    b = math.radians(bend_deg)
    local = {'t1': [0, 0, 0], 't2': [0, 0, -4], 't3': [4 * math.sin(b), 0, -4 - 4 * math.cos(b)]}
    q = _yaw(hub_yaw)
    import collider_autofit as af
    tm = {'hub': [0, 0, 10] + q}
    for n, p in local.items():
        tm[n] = af.qrot(q, p) + q
    if drop:
        del tm[drop]
    return {'k': k, 'tm': tm}


def test_bends_and_turn_in_the_parents_frame():
    rows = [_row(0, 0.0), _row(1, 30.0, hub_yaw=40.0), _row(2, 30.0, hub_yaw=80.0)]
    got = dict(cb.report(rows, PROFILE, 't1', [(1, 2)]))
    assert sorted(got) == [1, 2]
    assert got[1]['bends'][0] == pytest.approx(30.0)          # t1 -> t2 -> t3
    assert got[1]['bends'][1] == pytest.approx(30.0)          # t2 -> t3 -> the tail's end, hanging straight down
    assert got[1]['turn'] > 1.0                               # the fold moved the tip
    assert got[2]['turn'] == pytest.approx(0.0, abs=1e-6)     # the hub turned, the chain did not: no turn
    assert got[1]['off_bends'] is None


def test_against_the_bake_only_run_and_a_missing_bone():
    on = [_row(0, 50.0), _row(1, 50.0, drop='t2')]
    off = [_row(0, 10.0), _row(1, 10.0)]
    got = dict(cb.report(on, PROFILE, 't1', [(0, 1)], off))
    assert got[0]['bends'][0] - got[0]['off_bends'][0] == pytest.approx(40.0)
    assert got[1]['bends'] == [None, None] and got[1]['turn'] is None    # missing, not 0
