import pytest

import review_session as rs

ASSETS = {'A': {'end': 0.5, 'stiffness': 0.3, 'damping': 0.5}}
PLAIN = {'secondary': {}}
STRAP = {'secondary': {'strap_cloth': {'enabled': True, 'mesh': '/Game/MT/G/SK'}}}
STRAP_FALLOFF = {'secondary': {'strap_cloth': {'enabled': True, 'mesh': '/Game/MT/G/SK'},
                               'cloth_falloff': {'assets': ASSETS, 'painted': {'mesh': '/Game/MT/G/SK'}}}}
CASTS = {'b1': ['Aur', 'Grux', 'Phase'], 'b2': ['Phase', 'Grux']}
PROFILES = {'Aur': PLAIN, 'Grux': STRAP_FALLOFF, 'Phase': PLAIN}


def names(steps):
    return [(n, label) for n, label, _a in steps]


def test_one_take_runs_bake_strap_reference_paint_final_for_the_bodies_that_need_them():
    steps = rs.plan([('b1', 1, 'c')], CASTS, PROFILES, 't')
    assert names(steps) == [('bake', 'b1 r1'), ('strap', 'Grux'), ('reference', 'b1 r1 c'), ('paint', 'Grux'),
                            ('final', 'b1 r1 c')]
    assert steps[0][2] == ['mocap_intake.py', 'b1', '1', '--resume']
    assert steps[1][2] == ['strap_cloth.py', '--hero', 'Grux', '--build']
    assert steps[2][2] == ['mocap_review.py', 'b1', '1', 'c', '--no-dynamics']
    assert steps[3][2] == ['cloth_falloff.py', '--hero', 'Grux', '--paint']
    assert steps[4][2] == ['mocap_review.py', 'b1', '1', 'c', '--cloth-particles', '--tag', 't']


def test_many_takes_bake_each_revision_once_and_paint_only_after_every_reference():
    takes = [('b1', 1, 'c'), ('b1', 1, 'd'), ('b2', 3, 'e')]
    got = names(rs.plan(takes, CASTS, PROFILES, 't'))
    kinds = [k for k, _l in got]
    assert kinds == ['bake', 'bake', 'strap', 'reference', 'reference', 'reference', 'paint', 'final', 'final', 'final']
    assert [l for k, l in got if k == 'bake'] == ['b1 r1', 'b2 r3']          # one bake per revision, before any strap
    assert [l for k, l in got if k == 'strap'] == ['Grux']                    # a body shared by two casts, once


def test_nothing_is_derived_from_a_name_a_body_without_strap_cloth_or_falloff_skips_those_steps():
    swapped = {'Aur': STRAP_FALLOFF, 'Grux': PLAIN, 'Phase': STRAP}
    got = names(rs.plan([('b1', 1, 'c')], CASTS, swapped, 't'))
    assert [l for k, l in got if k == 'strap'] == ['Aur', 'Phase']
    assert [l for k, l in got if k == 'paint'] == ['Aur']
    assert [k for k, _l in names(rs.plan([('b1', 1, 'c')], CASTS, {b: PLAIN for b in CASTS['b1']}, 't'))] == [
        'bake', 'reference', 'final']


def test_a_build_that_did_not_finish_is_retried_but_a_disabled_strap_cloth_is_left_alone():
    half = {'secondary': {'strap_cloth': {'enabled': False, 'enabled_before_build': True}}}
    off = {'secondary': {'strap_cloth': {'enabled': False, 'mesh': '/Game/MT/G/SK'}}}
    assert rs.wants_strap_build(half) and not rs.wants_strap_build(off) and not rs.wants_strap_build(PLAIN)
    assert not rs.wants_paint(STRAP) and rs.wants_paint(STRAP_FALLOFF)
    no_strap = {'secondary': {'cloth_falloff': STRAP_FALLOFF['secondary']['cloth_falloff']}}
    assert not rs.wants_paint(no_strap)


def test_a_body_with_a_garment_hem_corrective_is_planned_before_the_references_render_it():
    hem = {'secondary': {'garment_hem': {'garment_slots': ['shorts']}}}
    got = rs.plan([('b2', 3, 'e')], CASTS, dict(PROFILES, Phase=hem), 't')
    assert names(got) == [('bake', 'b2 r3'), ('strap', 'Grux'), ('hem', 'Phase'), ('reference', 'b2 r3 e'),
                          ('paint', 'Grux'), ('final', 'b2 r3 e')]
    assert got[2][2] == ['garment_hem.py', '--hero', 'Phase', '--build']
    assert rs.wants_hem(hem) and not rs.wants_hem(PLAIN) and not rs.wants_hem(STRAP)


def test_takes_it_cannot_place_are_refused():
    for takes, casts, tag in (([], CASTS, 't'), ([('b1', 1, 'c')], CASTS, 'bad tag'),
                              ([('b1', 1, 'c'), ('b1', 1, 'c')], CASTS, 't'), ([('zz', 1, 'c')], CASTS, 't')):
        with pytest.raises(ValueError):
            rs.plan(takes, casts, PROFILES, tag)
    with pytest.raises(ValueError, match='no profile'):
        rs.plan([('b1', 1, 'c')], CASTS, {'Aur': PLAIN}, 't')


def test_the_arguments_are_a_tag_then_batch_revision_clip_triples():
    assert rs.parse(['t', 'b1', '2', 'c']) == ('t', [('b1', 2, 'c')], False)
    assert rs.parse(['t', 'b1', '2', 'c', 'b2', '3', 'd', '--dry-run']) == ('t', [('b1', 2, 'c'), ('b2', 3, 'd')], True)
    for bad in ([], ['t'], ['t', 'b1', '2'], ['t', 'b1', 'x', 'c'], ['t', 'b1', '2', 'c', 'b2']):
        with pytest.raises(ValueError):
            rs.parse(bad)


def test_the_runner_stops_at_the_first_failure_and_names_the_step():
    steps = rs.plan([('b1', 1, 'c')], CASTS, PROFILES, 't')
    seen, said = [], []

    def call(argv):
        seen.append(argv[1:])
        return 5 if '--no-dynamics' in argv else 0
    assert rs.run(steps, call, said.append) == 5
    assert len(seen) == 3                                     # bake, strap, the failing reference; no paint, no final
    assert 'FAILED: reference b1 r1 c (exit code 5)' in said[-1]
    ok = []
    assert rs.run(steps, lambda a: ok.append(a) or 0, said.append) == 0 and len(ok) == len(steps)


def test_a_stale_rig_is_rebuilt_after_the_strap_build_and_before_any_render():
    got = names(rs.plan([('b1', 1, 'c')], CASTS, PROFILES, 't', stale=['Phase']))
    assert got == [('bake', 'b1 r1'), ('strap', 'Grux'), ('rebuild', 'Phase'), ('reference', 'b1 r1 c'),
                   ('paint', 'Grux'), ('final', 'b1 r1 c')]
    steps = rs.plan([('b1', 1, 'c')], CASTS, PROFILES, 't', stale=['Phase'])
    assert steps[2][2] == ['dynamics_graph.py', '--hero', 'Phase']


def test_no_stale_rig_leaves_the_plan_as_it_was_and_every_stale_body_gets_one_step():
    base = rs.plan([('b1', 1, 'c')], CASTS, PROFILES, 't')
    assert rs.plan([('b1', 1, 'c')], CASTS, PROFILES, 't', stale=[]) == base
    steps = rs.plan([('b1', 1, 'c'), ('b2', 1, 'd')], CASTS, PROFILES, 't', stale=['Grux', 'Aur', 'Phase'])
    assert [l for k, l, _a in steps if k == 'rebuild'] == ['Aur', 'Grux', 'Phase']
    kinds = [k for k, _l, _a in steps]
    assert max(i for i, k in enumerate(kinds) if k in ('bake', 'strap')) < kinds.index('rebuild')
    assert kinds.index('rebuild') + 3 == kinds.index('reference')


def test_a_failed_rebuild_stops_the_session_and_says_to_run_it_again():
    steps = rs.plan([('b1', 1, 'c')], CASTS, PROFILES, 't', stale=['Phase'])
    seen, said = [], []

    def call(argv):
        seen.append(argv[1:])
        return 4 if 'dynamics_graph.py' in argv[1] else 0
    assert rs.run(steps, call, said.append) == 4
    assert len(seen) == 3                                     # bake, strap, the failing rebuild; no render
    assert 'FAILED: rebuild Phase (exit code 4). Fix it and run the same command again' in said[-1]


def test_stale_rigs_uses_the_gates_own_check_and_skips_bodies_without_a_dynamics_abp(monkeypatch):
    import dyn_gate
    import dyn_hero
    heroes = {'A': {'rig': 'RA', 'abp_class': '/Game/X.X_C', 'profile': {}, 'manifest': 'no-such-file.json'},
              'B': {'rig': 'RB', 'abp_class': None, 'profile': {}, 'manifest': 'no-such-file.json'},
              'C': {'rig': 'RC', 'abp_class': '/Game/Y.Y_C', 'profile': {}, 'manifest': 'no-such-file.json'}}
    monkeypatch.setattr(dyn_hero, 'resolve', heroes.__getitem__)
    monkeypatch.setattr(dyn_gate, 'build_problems', lambda build, hero, abp, profile: ['x'] if hero == 'RA' else [])
    assert rs.stale_rigs(['A', 'B', 'C']) == ['A']


def test_mt_routes_review_through_to_the_session_script():
    import mt
    out = mt.command(['review', 't', 'b1', '1', 'c'])
    assert out[0].endswith('review_session.py') and out[1:] == ['t', 'b1', '1', 'c']
