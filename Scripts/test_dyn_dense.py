"""dyn_dense: a chain whose links are long enough for a limb to pass between two of its particles gets a helper chain
of Nulls with probes along each link; every other chain is left exactly as it is."""
import pytest

import dyn_dense as dd

ARM = {'name': 'lowerarm_r', 'owner': 'lowerarm_r', 'type': 'capsule', 'local': {'radius_cm': 4.64}}
HEAD = {'name': 'head', 'owner': 'head', 'type': 'capsule', 'local': {'radius_cm': 9.0}}
SPEC = {'behaviour': 'hair_swing', 'particle_radius_cm': 1.5, 'collides_with': ['lowerarm_r', 'head'],
        'tails': [{'null': 'h_01_tail', 'bone': 'h_04'}]}
BONES = ['h_01', 'h_02', 'h_03', 'h_04']
PARENTS = {'h_02': 'h_01', 'h_03': 'h_02', 'h_04': 'h_03'}
LIMB_BONES = {'lowerarm_r', 'upperarm_l', 'thigh_l'}
LIB = {'behaviours': {'hair_swing': {'native': {}}, 'strip': {'native': {}, 'twist': {'TwistGain': 1.0}}}}


def _pos(lengths):
    out, z = [], 0.0
    for L in [0.0] + list(lengths):
        z -= L
        out.append([0.0, 0.0, z])
    return out


def test_the_gap_a_limb_cannot_pass_is_twice_limb_plus_particle_radius_less_the_margin():
    assert dd.straddle_cm(4.64, 1.5) == pytest.approx(2 * (4.64 + 1.5) - 1.0)


def test_links_per_segment_fill_each_segment_to_within_the_gap_and_stop_at_the_cap():
    assert dd.links([25.0, 15.0, 11.0, 11.28], 4.64, 1.5) == [3, 2, 1, 1]
    assert dd.links([200.0], 4.64, 1.5) == [dd.MAX_LINKS]
    assert dd.links([10.0, 5.0], 4.64, 1.5) == [1, 1]


def test_a_linear_chain_with_a_long_link_against_a_limb_gets_links():
    ns, why = dd.select(SPEC, LIB['behaviours']['hair_swing'], BONES, PARENTS, [ARM, HEAD], [25.0, 15.0, 15.0, 15.0], LIMB_BONES)
    assert ns == [3, 2, 2, 2] and why is None


@pytest.mark.parametrize('change, reason', [
    (lambda s: dict(s, kind='flap'), 'flap'),
    (lambda s: dict(s, behaviour='strip'), 'twist'),
    (lambda s: dict(s, collides_with=['head']), 'limb'),
])
def test_flaps_modified_behaviours_and_chains_that_touch_no_limb_are_left_alone(change, reason):
    spec = change(SPEC)
    ns, why = dd.select(spec, LIB['behaviours'][spec['behaviour']], BONES, PARENTS, [ARM, HEAD],
                        [25.0, 15.0, 15.0, 15.0], LIMB_BONES)
    assert ns is None and reason in why


def test_a_branching_chain_is_left_alone():
    ns, why = dd.select(SPEC, {}, BONES, dict(PARENTS, h_04='h_02'), [ARM, HEAD], [25.0, 15.0, 15.0, 15.0], LIMB_BONES)
    assert ns is None and 'linear' in why


def test_a_chain_whose_links_are_all_short_enough_is_left_alone():
    ns, why = dd.select(SPEC, {}, BONES, PARENTS, [ARM, HEAD], [11.0, 10.0, 9.0, 8.0], LIMB_BONES)
    assert ns is None and 'short' in why


def test_the_thinnest_limb_it_collides_with_sets_the_gap():
    thin = {'name': 'upperarm_l', 'owner': 'upperarm_l', 'type': 'capsule', 'local': {'radius_cm': 2.0}}
    spec = dict(SPEC, collides_with=['lowerarm_r', 'upperarm_l'])
    ns, _why = dd.select(spec, {}, BONES, PARENTS, [ARM, thin], [10.0, 10.0, 10.0, 10.0], LIMB_BONES)
    assert ns == dd.links([10.0] * 4, 2.0, 1.5) == [2, 2, 2, 2]


def test_plan_lays_joints_on_the_bones_and_probes_evenly_between_them():
    joints = BONES + ['h_01_tail']
    p = dd.plan('h_01', joints, _pos([30.0, 20.0, 20.0, 20.0]), [3, 2, 1, 2])
    J = p['joints']
    assert J == [dd.joint_name('h_01', j) for j in range(5)]
    nulls = {n['name']: n for n in p['nulls']}
    assert nulls[J[0]]['parent'] == ('Bone', 'h_01')
    assert [nulls[J[j]]['parent'] for j in range(1, 5)] == [('Null', J[j - 1]) for j in range(1, 5)]
    assert nulls[J[2]]['position'] == pytest.approx([0.0, 0.0, -50.0])
    probes = [n for n in p['nulls'] if n['probe']]
    assert [(n['segment'], n['k']) for n in probes] == [(0, 1), (0, 2), (1, 1), (3, 1)]
    assert nulls[dd.probe_name('h_01', 0, 1)]['position'] == pytest.approx([0.0, 0.0, -10.0])
    assert nulls[dd.probe_name('h_01', 3, 1)]['parent'] == ('Null', J[3])
    # the next joint is added before a joint's probes: the engine's breadth-first order puts it first
    order = [n['name'] for n in p['nulls']]
    assert order.index(J[1]) < order.index(dd.probe_name('h_01', 0, 1))


def test_plan_holds_each_link_straight_with_a_cone_per_probe():
    p = dd.plan('h_01', BONES + ['h_01_tail'], _pos([30.0, 20.0, 20.0, 20.0]), [3, 2, 1, 2])
    J, P = p['joints'], lambda j, k: dd.probe_name('h_01', j, k)   # noqa: E731
    assert p['cones'] == [(J[0], P(0, 1), P(0, 2)), (P(0, 1), P(0, 2), J[1]), (J[1], P(1, 1), J[2]),
                          (J[3], P(3, 1), J[4])]


def test_plan_aims_every_bone_at_the_helper_on_the_next_joint():
    p = dd.plan('h_01', BONES + ['h_01_tail'], _pos([30.0, 20.0, 20.0, 20.0]), [3, 2, 1, 2])
    J = p['joints']
    assert p['aims'] == [('h_01', 'h_02', J[1]), ('h_02', 'h_03', J[2]), ('h_03', 'h_04', J[3]),
                         ('h_04', 'h_01_tail', J[4])]
    assert p['sources'] == {J[0]: 'h_01', J[1]: 'h_02', J[2]: 'h_03', J[3]: 'h_04', J[4]: 'h_01_tail'}


def test_plan_refuses_links_that_do_not_match_the_joints():
    with pytest.raises(ValueError):
        dd.plan('h_01', BONES, _pos([30.0, 20.0, 20.0]), [3, 2])


def test_a_build_record_shows_a_whole_helper_chain_or_is_refused():
    # the record names the solver each chain was spawned on (a chain without mesh link radii stays on the main one)
    whole = {'helpers': 13, 'probes': 8, 'probe_setters': 32, 'cones': 8, 'saved': 4, 'aims': 4, 'joint_setters': 0,
             'solver': 'MT_HeroDynamicsSolver'}
    assert dd.record_problems({'hair': whole}) == [] and dd.record_problems({}) == []
    assert dd.record_problems(None)                                   # a build from before the record
    for key in ('probes', 'cones', 'saved', 'aims', 'probe_setters'):
        assert dd.record_problems({'hair': dict(whole, **{key: 0})}), key
    assert dd.record_problems({'hair': {k: v for k, v in whole.items() if k != 'solver'}})   # before solvers


STEP = {'owner': 'root', 'name': dd.SOLVER_COMPONENT, 'exec_in': ['StepSolver'], 'exec_out': ['DnSaveSet_hair_0'],
        'alpha': ['AlphaGet']}
DENSE_SOLVER_RECORD = {dd.SOLVER_COMPONENT: dict({k.split('.')[1]: v for k, v in dd.SOLVER_SETTINGS.items()},
                                                 owner='root', colliders=['head', 'lowerarm_l'], steps=[STEP],
                                                 witness=list(dd.WITNESS_FLAGS))}
LIMIT_LIB = {'behaviours': {'swing': {'native': {'AngleLimitStrength': 3.0},
                                'chain_curves': {'AngleLimitStrengthMultiplier': [[0.0, 3.0], [1.0, 5.0]]}},
                      'cord': {'native': {'Strength': 0.25, 'AngleLimitStrength': 0.0}}}}
PROFILE_COLLIDERS = {'shapes': [{'name': 'head'}, {'name': 'lowerarm_l'}, {'name': 'thigh_l'}],
                     'chains': {'hair': dict(SPEC, behaviour='swing', collides_with=['head', 'lowerarm_l'],
                                             link_radius_cm=[8.0, 9.0, 10.0, 9.0]),
                                'cape': dict(SPEC, behaviour='swing', collides_with=['thigh_l'])}}
CHAIN = {'helpers': 13, 'probes': 8, 'probe_setters': 40, 'cones': 8, 'saved': 4, 'aims': 4, 'joint_setters': 4,
         'solver': dd.SOLVER_COMPONENT}


def test_the_profile_says_which_chains_the_dense_solver_carries_their_limit_setters_and_its_colliders():
    want = dd.expected_record(PROFILE_COLLIDERS, LIMIT_LIB)
    # cape: no radii, main solver; no chain_links: no soft links, no contact
    assert want == {'chains': {'hair': 4}, 'colliders': ['head', 'lowerarm_l'], 'links': [], 'contacts': [],
                    'contact_props': {}, 'contact_helpers': {'hair': 0}}
    # a behaviour without a limit (hanging_cord) gets no converted limit setters
    cord = {'shapes': PROFILE_COLLIDERS['shapes'],
            'chains': {'cord': dict(PROFILE_COLLIDERS['chains']['hair'], behaviour='cord')}}
    assert dd.expected_record(cord, LIMIT_LIB)['chains'] == {'cord': 0}


def test_a_chain_on_the_dense_solver_needs_that_solver_built_with_its_iterations_colliders_and_step():
    want = dd.expected_record(PROFILE_COLLIDERS, LIMIT_LIB)
    assert dd.record_problems({'hair': CHAIN}, DENSE_SOLVER_RECORD, want) == []
    assert dd.record_problems({'hair': CHAIN}, None, want)                           # no solver record
    rec = DENSE_SOLVER_RECORD[dd.SOLVER_COMPONENT]
    for bad in (dict(rec, NumIterations=1), dict(rec, NumConstraintSubIterations=3), dict(rec, colliders=[]),
                dict(rec, colliders=['head']), dict(rec, steps=[]), dict(rec, steps=[STEP, STEP]),
                dict(rec, steps=[dict(STEP, name='MT_Other')]), dict(rec, steps=[dict(STEP, owner='pelvis')]),
                dict(rec, steps=[dict(STEP, exec_in=[])]), dict(rec, steps=[dict(STEP, exec_out=[])]),
                dict(rec, steps=[dict(STEP, exec_out=['SetTick'])]), dict(rec, steps=[dict(STEP, alpha=[])]),
                dict(rec, witness=[]), dict(rec, witness=['bTeleportDetected'])):
        assert dd.record_problems({'hair': CHAIN}, {dd.SOLVER_COMPONENT: bad}, want), bad
    # every simulated joint with a limit gets its converted limit strength (4 here)
    assert dd.record_problems({'hair': dict(CHAIN, joint_setters=3)}, DENSE_SOLVER_RECORD, want)


def test_a_lost_dense_chain_or_solver_fails_against_the_profile():
    want = dd.expected_record(PROFILE_COLLIDERS, LIMIT_LIB)
    assert dd.record_problems({}, DENSE_SOLVER_RECORD, want)                         # no dense chain at all
    assert dd.record_problems({'hair': dict(CHAIN, solver='MT_PhaseDynamicsSolver')}, {}, want)   # main solver
    assert dd.record_problems({'hair': CHAIN, 'cape': CHAIN}, DENSE_SOLVER_RECORD, want)  # cape has no radii
    # without the profile's expectation the dense solver is still checked when a chain names it
    assert dd.record_problems({'hair': CHAIN}, {dd.SOLVER_COMPONENT: dict(
        DENSE_SOLVER_RECORD[dd.SOLVER_COMPONENT], steps=[])})


@pytest.mark.parametrize('rig, chains, colliders, links, contacts', [
    ('ParagonPhase', {'hair_strand1_01': 4, 'hair_strand2_01': 4}, 19, 14, 13 * 12),   # both strands, every joint limited; 19 = 17 + two hands
    ('ParagonKhaimera', {}, 0, 0, 0), ('ParagonAurora', {}, 0, 0, 0), ('ParagonGrux', {}, 0, 0, 0)])   # no mesh radii
def test_the_shipped_profiles_say_what_the_dense_solver_carries(rig, chains, colliders, links, contacts):
    import dyn_behaviours
    prof = _profile(rig)
    want = dd.expected_record(prof['colliders'], dyn_behaviours.load())
    assert want['chains'] == chains and len(want['colliders']) == colliders and len(want['links']) == links
    assert len(want['contacts']) == contacts
    # a body with no neighbouring dense chains has no chain_links at all: its profile is as it was
    assert ('chain_links' in prof['colliders']) == bool(links)


def _profile(rig):
    import json
    import os
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'HeroProfiles', rig + '.json')) as f:
        return json.load(f)


def test_a_dense_chain_whose_behaviour_has_no_limit_needs_no_limit_setters():
    cord = {'shapes': PROFILE_COLLIDERS['shapes'],
            'chains': {'hair': dict(PROFILE_COLLIDERS['chains']['hair'], behaviour='cord')}}
    want = dd.expected_record(cord, LIMIT_LIB)
    assert dd.record_problems({'hair': dict(CHAIN, joint_setters=0)}, DENSE_SOLVER_RECORD, want) == []
    assert dd.record_problems({'hair': CHAIN}, DENSE_SOLVER_RECORD, want)             # setters it should not have


# Iterations (RigParticleSimulation.cpp UpdateDynamicsStep 1132-1257): the targets (spring and angle limit) are solved
# NumIterations times a step, the distance, cone and collider passes NumConstraintSubIterations times inside each.
# A limit solved once a step sits outside the contact loop; four outer iterations of four passes put it in the loop
# (research/dense-hair-chain.md). The behaviours are authored for one iteration (round 22); converted here:
def _spring_steps(iterations, steps=40, dt=1.0 / 60, hz=4.0, zeta=0.15):
    """An isolated particle (no parent) on its spring, SolveTargetConstraint (183-258) with Alpha 0 and the compliance
    and damping of UpdateParticleTarget (1043-1058), lambda reset each step: its position per step."""
    import math
    w = 2 * math.pi * hz
    comp, damp = 1.0 / w ** 2, 2 * zeta * w
    x, prev, out = 0.0, 0.0, []
    for s in range(steps):
        target = 10.0 * math.sin(0.3 * s)
        tv = 10.0 * 0.3 / dt * math.cos(0.3 * s)
        x, prev = x + (x - prev), x
        lam = 0.0
        a, g = comp / dt ** 2, comp * damp / dt
        for _ in range(iterations):
            c = x - target
            v = (x - prev) / dt - tv
            dl = (-c - a * lam - g * v * dt) / ((1 + g) + a)
            lam += dl
            x += dl
        out.append(x)
    return out


def test_an_isolated_particles_spring_moves_it_the_same_at_any_number_of_iterations():
    # the XPBD lambda carries over the iterations, so the second and later ones find nothing left to do
    assert _spring_steps(4) == pytest.approx(_spring_steps(1), abs=1e-9)


def _limit_passes(excess_deg, hz, passes, dt, limit_deg=18.0):
    """The excess (deg) an isolated particle has left after `passes` angle-limit passes: a transcription of
    SolveTargetAngleConstraint (RigParticleSimulation.cpp:265-345) on vectors, kinematic parent (bOnlyMoveChild or
    parent InvMass 0: InvMassSum = 1), compliance 1 / W^2 (UpdateParticleTarget 1022-1027). The link (12 cm) starts
    limit + excess off the target direction +z; each pass rotates it by the excess (Rodrigues, 312-321) and moves the
    particle Alpha of the chord (322-333)."""
    import math
    target = [0.0, 0.0, 1.0]
    th = math.radians(limit_deg + excess_deg)
    d = [12.0 * math.sin(th), 0.0, 12.0 * math.cos(th)]
    w = 2 * math.pi * hz
    cos_l, sin_l = math.cos(math.radians(limit_deg)), math.sin(math.radians(limit_deg))
    for _ in range(passes):
        n = math.sqrt(sum(x * x for x in d))
        cur = [x / n for x in d]
        ct = max(-1 + 1e-7, min(1 - 1e-7, sum(a * b for a, b in zip(cur, target))))
        if ct >= cos_l:
            break
        ax = [cur[1] * target[2] - cur[2] * target[1], cur[2] * target[0] - cur[0] * target[2],
              cur[0] * target[1] - cur[1] * target[0]]
        an = math.sqrt(sum(x * x for x in ax))
        ax = [x / an for x in ax]
        st = math.sqrt(1 - ct * ct)
        ce, se = ct * cos_l + st * sin_l, st * cos_l - ct * sin_l
        cr = [ax[1] * d[2] - ax[2] * d[1], ax[2] * d[0] - ax[0] * d[2], ax[0] * d[1] - ax[1] * d[0]]
        new = [d[k] * ce + cr[k] * se for k in range(3)]
        a = (1.0 / w ** 2) / dt ** 2
        alpha = 1.0 / (1.0 + a)
        d = [d[k] + (new[k] - d[k]) * alpha for k in range(3)]
    n = math.sqrt(sum(x * x for x in d))
    return math.degrees(math.acos(d[2] / n)) - limit_deg


K = dd.SOLVER_SETTINGS['Settings.NumIterations']


@pytest.mark.parametrize('hz', [9.0, 12.0, 15.0])     # hair_swing's joint limits
def test_the_converted_limit_holds_like_the_authored_one_over_the_excess_phases_strands_meet(hz):
    # a small-angle calibration: exact as the excess goes to zero, within 0.4 deg up to 35 deg of excess (the most a
    # limit pass met on the Charleston in the offline model, research/dense-hair-chain.md) at the solver's 1/60 step
    dt = 1.0 / 60
    got = dd.limit_strength_hz(hz, K, dt)
    assert _limit_passes(0.5, got, K, dt) == pytest.approx(_limit_passes(0.5, hz, 1, dt), rel=2e-3)
    for excess in (5.0, 10.0, 20.0, 30.0, 35.0):
        one, four = _limit_passes(excess, hz, 1, dt), _limit_passes(excess, got, K, dt)
        assert 0.0 <= four - one < 0.4, (excess, one, four)
    assert got < hz and dd.limit_strength_hz(hz, 1, dt) == pytest.approx(hz)
    assert dd.limit_strength_hz(0.0, K, dt) == 0.0                       # no limit stays no limit


def test_the_conversion_is_not_exact_for_a_large_excess_or_another_step():
    # the counterexample: a 100 deg excess at 9 Hz is left at 54.0 deg by one pass, 62.2 by four converted ones
    got = dd.limit_strength_hz(9.0, K, 1.0 / 60)
    assert _limit_passes(100.0, 9.0, 1, 1.0 / 60) == pytest.approx(54.03, abs=0.01)
    assert _limit_passes(100.0, got, K, 1.0 / 60) == pytest.approx(62.18, abs=0.01)
    # converted for the 1/60 step, run at a 120 fps tick's 1/120: up to 15 percent more of the excess is left
    for hz in (9.0, 15.0):
        got = dd.limit_strength_hz(hz, K, 1.0 / 60)
        one, four = _limit_passes(10.0, hz, 1, 1.0 / 120), _limit_passes(10.0, got, K, 1.0 / 120)
        assert one < four < 1.15 * one


def test_the_dense_solver_puts_the_limit_in_the_loop_with_the_contacts():
    s = dd.SOLVER_SETTINGS
    assert s['Settings.NumIterations'] > 1 and s['Settings.NumConstraintSubIterations'] > 1
    assert s['Settings.NumIterations'] * s['Settings.NumConstraintSubIterations'] >= 16   # round 23's passes


def test_a_chains_mesh_link_radii_put_it_on_the_dense_solver_and_none_leave_it_as_built_before():
    spec = dict(SPEC, link_radius_cm=[8.05, 10.72, 10.33, 9.49])
    assert dd.link_radii(spec, 4) == [8.05, 10.72, 10.33, 9.49]
    assert dd.link_radii(SPEC, 4) is None                              # no mesh data: authored as before
    with pytest.raises(ValueError):
        dd.link_radii(spec, 3)
    with pytest.raises(ValueError):
        dd.link_radii(dict(SPEC, link_radius_cm=[8.0, 0.0, 9.0, 9.0]), 4)


def test_probe_properties_on_the_dense_solver_take_the_links_mesh_radius_and_the_converted_limit():
    curves = {'AngleLimitStrengthMultiplier': [[0.0, 3.0], [0.5, 3.0], [1.0, 5.0]]}
    base = {'AngleLimitStrength': 3.0, 'Mass': 1.0, 'Radius': 1.5}
    k = dd.SOLVER_SETTINGS['Settings.NumIterations']
    got = dd.probe_properties(base, curves, 0.25, radius_cm=9.5, iterations=k, dt=1.0 / 60)
    assert got == pytest.approx({'AngleLimitStrength': dd.limit_strength_hz(9.0, k, 1.0 / 60), 'Mass': dd.PROBE_MASS,
                                 'Radius': 9.5})
    assert dd.probe_properties(base, curves, 0.25) == pytest.approx({'AngleLimitStrength': 9.0, 'Mass': dd.PROBE_MASS})


def test_a_joint_on_the_dense_solver_gets_its_converted_limit_strength_at_its_chain_position():
    curves = {'AngleLimitStrengthMultiplier': [[0.0, 3.0], [0.5, 3.0], [1.0, 5.0]]}
    k = dd.SOLVER_SETTINGS['Settings.NumIterations']
    assert dd.joint_properties({'AngleLimitStrength': 3.0}, curves, 1.0, k, 1.0 / 60) == pytest.approx(
        {'AngleLimitStrength': dd.limit_strength_hz(15.0, k, 1.0 / 60)})
    assert dd.joint_properties({'AngleLimitStrength': 0.0}, curves, 1.0, k, 1.0 / 60) == {}


def test_the_dense_solver_spawns_again_every_shape_its_chains_collide_with_under_its_own_names():
    built = [{'name': 'head'}, {'name': 'lowerarm_r'}, {'name': 'thigh_l'}, {'name': 'rest_box'}]
    specs = [dict(SPEC, collides_with=['lowerarm_r', 'head']), dict(SPEC, collides_with=['rest_box', 'head'])]
    assert dd.solver_shapes(specs, built) == ['head', 'lowerarm_r', 'rest_box']
    assert dd.collider_name('MT_head') != 'MT_head' and dd.collider_name('MT_head').startswith('MT_head')


def test_helper_names_map_back_to_their_chain_and_nothing_else_does():
    assert dd.chain_of(dd.joint_name('hair_strand1_01', 0)) == 'hair_strand1_01'
    assert dd.chain_of(dd.probe_name('hair_strand1_01', 2, 1)) == 'hair_strand1_01'
    assert dd.chain_of('hair_strand1_01') is None
    assert dd.chain_of('hair_strand1_01_tail') is None


def test_probes_collide_with_the_limbs_only():
    built = [dict(ARM, owner='lowerarm_r'), dict(HEAD, owner='head'), {'name': 'thigh_l', 'owner': 'thigh_l'},
             {'name': 'rest_box', 'owner': 'pelvis'}]
    assert dd.probe_no_collision(['lowerarm_r', 'head'], built, LIMB_BONES) == ['head', 'rest_box', 'thigh_l']


def test_a_limbs_rest_copy_is_a_limb_by_its_owner_bone_not_its_name():
    rest = {'name': 'rest_h_01_lowerarm_r', 'owner': 'lowerarm_r', 'type': 'capsule', 'local': {'radius_cm': 2.0}}
    spec = dict(SPEC, collides_with=['rest_h_01_lowerarm_r', 'head'])
    ns, _why = dd.select(spec, {}, BONES, PARENTS, [rest, dict(HEAD, owner='head')], [10.0] * 4, LIMB_BONES)
    assert ns == dd.links([10.0] * 4, 2.0, 1.5)
    assert dd.probe_no_collision(spec['collides_with'], [rest, dict(HEAD, owner='head')], LIMB_BONES) == ['head']


def test_a_hand_meets_the_probes_but_sets_no_link_gap():
    # a hand thinner than the forearm: were it a limb, the links would be cut finer; it is not, so they are as before
    hand = {'name': 'hand_r', 'owner': 'hand_r', 'type': 'capsule', 'local': {'radius_cm': 2.0}}
    spec = dict(SPEC, collides_with=['lowerarm_r', 'head', 'hand_r'])
    roles = {'lowerarm_r': 'lowerarm_r', 'upperarm_l': 'upperarm_l', 'thigh_l': 'thigh_l', 'hand_r': 'hand_r',
             'hand_l': 'hand_l', 'head': 'head'}
    assert dd.limb_bones(roles) == LIMB_BONES                        # the hands are not limbs...
    assert dd.probe_bones(roles) == LIMB_BONES | {'hand_l', 'hand_r'}  # ...but a probe meets them
    lengths = [25.0, 15.0, 15.0, 15.0]
    with_hand = dd.select(spec, LIB['behaviours']['hair_swing'], BONES, PARENTS, [ARM, HEAD, hand], lengths,
                          dd.limb_bones(roles))
    assert with_hand == dd.select(SPEC, LIB['behaviours']['hair_swing'], BONES, PARENTS, [ARM, HEAD], lengths,
                                  LIMB_BONES) == ([3, 2, 2, 2], None)
    assert dd.gap_cm(spec, [ARM, HEAD, hand], dd.limb_bones(roles)) == dd.straddle_cm(4.64, 1.5)
    assert dd.probe_no_collision(spec['collides_with'], [ARM, HEAD, hand], dd.probe_bones(roles)) == ['head']
    assert dd.probe_no_collision(spec['collides_with'], [ARM, HEAD, hand], LIMB_BONES) == ['hand_r', 'head']


def test_limb_bones_come_from_the_profile_roles():
    roles = {'lowerarm_l': 'LowerArm_L', 'upperarm_r': 'UpperArm_R', 'calf_l': 'calf_l', 'head': 'head',
             'spine': ['spine_01', 'spine_02']}
    assert dd.limb_bones(roles) == {'LowerArm_L', 'UpperArm_R', 'calf_l'}


def test_a_link_still_longer_than_the_gap_at_the_cap_is_reported():
    gap = dd.straddle_cm(4.64, 1.5)
    ns = dd.links([200.0, 20.0], 4.64, 1.5)
    assert dd.shortfall([200.0, 20.0], ns, gap) == [(0, pytest.approx(200.0 / dd.MAX_LINKS))]
    assert dd.shortfall([20.0], [2], gap) == []


def test_a_behaviour_curve_without_a_plain_per_particle_setter_leaves_the_chain_alone():
    beh = {'chain_curves': {'DampingMultiplier': [[0.0, 1.0], [1.0, 2.0]]}}
    ns, why = dd.select(SPEC, beh, BONES, PARENTS, [dict(ARM, owner='lowerarm_r')], [25.0] * 4, LIMB_BONES)
    assert ns is None and 'DampingMultiplier' in why


# The engine's chain position is depth / (depth + longest path down to a leaf) (RigDynamicsExecutionHelpers.cpp
# 92-119): a probe is a leaf, so it would read the tip of every curve. The rig sets a probe's curve-driven properties
# itself, at its link's end-joint's position.
def _engine_positions(p):
    parent = {n['name']: n['parent'][1] for n in p['nulls'] if n['parent'][0] == 'Null'}
    kids = {}
    for c, a in parent.items():
        kids.setdefault(a, []).append(c)

    def depth(n):
        return 0 if n not in parent else depth(parent[n]) + 1

    def down(n):
        return max([down(c) + 1 for c in kids.get(n, [])] or [0])
    return {n['name']: (depth(n['name']) / float(depth(n['name']) + down(n['name']))) for n in p['nulls']}


def test_the_engine_gives_joints_their_bones_positions_and_probes_the_tip():
    p = dd.plan('h_01', BONES + ['h_01_tail'], _pos([30.0, 20.0, 20.0, 20.0]), [3, 2, 1, 2])
    pos = _engine_positions(p)
    assert [pos[j] for j in p['joints']] == [0.0, 0.25, 0.5, 0.75, 1.0]
    assert all(pos[n['name']] == 1.0 for n in p['nulls'] if n['probe'])
    assert [dd.probe_position(n, 4) for n in p['nulls'] if n['probe']] == [0.25, 0.25, 0.5, 1.0]


def test_probe_properties_are_the_behaviour_at_the_links_end_joint():
    curves = {'StrengthMultiplier': [[0.0, 2.5], [0.25, 2.0], [0.5, 1.5], [0.75, 1.1], [1.0, 0.8]],
              'AngleLimitMultiplier': [[0.0, 0.2], [0.25, 0.4], [0.5, 0.55], [0.75, 0.75], [1.0, 0.9]],
              'AngleLimitStrengthMultiplier': [[0.0, 3.0], [0.5, 3.0], [1.0, 5.0]]}
    base = {'Strength': 2.0, 'AngleLimit': 45.0, 'AngleLimitStrength': 3.0, 'Mass': 1.0}
    got = dd.probe_properties(base, curves, 0.25)
    assert got == pytest.approx({'Strength': 4.0, 'AngleLimit': 18.0, 'AngleLimitStrength': 9.0,
                                 'Mass': dd.PROBE_MASS})
    assert dd.probe_properties(base, curves, 1.0) == pytest.approx({'Strength': 1.6, 'AngleLimit': 40.5,
                                                                    'AngleLimitStrength': 15.0,
                                                                    'Mass': dd.PROBE_MASS})
    # a mass curve scales the probe with its joint; a curve over a property the rig does not know is refused
    assert dd.probe_properties(base, {'MassMultiplier': [[0.0, 1.0], [1.0, 3.0]]}, 0.5)['Mass'] == \
        pytest.approx(2.0 * dd.PROBE_MASS)
    with pytest.raises(ValueError):
        dd.probe_properties({'Mass': 1.0}, {'TargetModeMultiplier': [[0.0, 1.0]]}, 0.5)


def test_curves_are_linear_between_keys_and_flat_past_the_ends():
    keys = [[0.25, 2.0], [0.75, 4.0]]
    assert [dd.curve_value(keys, t) for t in (0.0, 0.25, 0.5, 0.75, 1.0)] == [2.0, 2.0, 3.0, 4.0, 4.0]
    assert dd.curve_value([], 0.3) == 1.0


# The aim after the step. Each bone is turned from where it is now (its parents already turned) to the joint
# positions SAVED before the first turn: the helper line hangs under the root bone, so turning the root also turns
# every helper, and reading the helpers after that turns the rest of the chain twice.
def _rot_x(p, deg, about):
    import math
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    y, z = p[1] - about[1], p[2] - about[2]
    return [p[0], about[1] + c * y - s * z, about[2] + s * y + c * z]


def test_a_rigidly_turned_straight_solution_stays_straight_and_lands_on_the_saved_joints():
    bones = _pos([10.0, 10.0, 10.0])
    saved = [_rot_x(p, 30.0, bones[0]) for p in bones]
    got = dd.aim_chain(bones, saved)
    for g, w in zip(got, saved):
        assert g == pytest.approx(w, abs=1e-9)


def test_reading_helpers_that_ride_the_root_bone_turns_the_rest_of_the_chain_twice():
    bones = _pos([10.0, 10.0, 10.0])
    saved = [_rot_x(p, 30.0, bones[0]) for p in bones]
    got = dd.aim_chain(bones, saved, helpers_ride_root=True)
    assert got[1] == pytest.approx(saved[1], abs=1e-9)                # the root's own aim is right
    assert got[3] != pytest.approx(saved[3], abs=1.0)                 # the rest is turned again
    a = [g - b for g, b in zip(got[1], got[0])]
    b = [g - b for g, b in zip(got[2], got[1])]
    assert sum(x * y for x, y in zip(a, b)) / 100.0 < 0.9             # and the straight line is bent by it

# Soft links between neighbouring dense chains (Spawn Dynamics Constraint, Soft; research/dense-hair-chain.md 'Round 25')
def _strand(x, lengths, y=0.0):
    return [[x, y, z] for _x, _y, z in _pos(lengths)]


def _dense_spec(radii):
    return dict(SPEC, link_radius_cm=list(radii))


ALL_3X3 = [[1, 1], [1, 2], [1, 3], [2, 1], [2, 2], [2, 3], [3, 1], [3, 2], [3, 3]]


def test_two_parallel_dense_chains_that_touch_all_along_link_every_joint_pair_that_touches():
    # two strands 12 cm apart with 8 cm link radii overlap by 4 cm everywhere: every joint's volume touches every
    # joint volume of the other beside, above and below it, so all nine pairs are linked (a swap would stretch or
    # crush some of them). The kinematic roots are never linked.
    chains = {'a': _dense_spec([8.0] * 3), 'b': _dense_spec([8.0] * 3)}
    points = {'a': _strand(0.0, [10.0, 10.0, 10.0]), 'b': _strand(12.0, [10.0, 10.0, 10.0])}
    got = dd.neighbour_links(chains, points)
    # 10 cm segments at one contact helper per 7 cm: two each
    assert got == [{'chains': ['a', 'b'], 'pairs': ALL_3X3, 'strength_hz': dd.LINK_STRENGTH_HZ,
                    'damping_ratio': dd.LINK_DAMPING_RATIO, 'clearance_cm': -4.0,
                    'contact': {'radius_cm': dd.CONTACT_RADIUS_CM, 'helpers': {'a': [2, 2, 2], 'b': [2, 2, 2]}}}]


def test_the_defaults_are_the_ones_that_keep_the_strands_independent():
    # research/dense-hair-chain.md 'Round 26': the 3 Hz springs of round 25 stopped the crossing by making the two
    # strands move as one (tip velocity correlation 0.80, separation spread 3.3 cm on the render). Contact stops it;
    # the springs are weak enough only to draw a pair contact pushed apart back to the animation's spacing.
    assert dd.LINK_STRENGTH_HZ == 1.4 and dd.LINK_DAMPING_RATIO == 1.0 and dd.LINK_GAP_CM == 0.0
    assert dd.CONTACT_RADIUS_CM == 3.5 and dd.CONTACT_SPACING_CM == 7.0
    assert dd.LINK_FIXED == {'ExtraDamping': 0.0, 'bAccelerationMode': True, 'LengthMultiplier': 1.0,
                             'ExtraLength': 0.0}


def test_contact_helpers_fill_each_segment_one_per_spacing_and_sit_mid_way_in_their_share():
    assert dd.contact_counts(_pos([29.8, 16.3, 7.0, 0.5])) == [5, 3, 1, 1]
    assert [dd.contact_share(k, 3) for k in (1, 2, 3)] == pytest.approx([1 / 6.0, 0.5, 5 / 6.0])
    # two helpers of neighbouring segments are as far apart as two on one segment (equal segments)
    p = dd.plan('h_01', BONES + ['h_01_tail'], _pos([14.0] * 4), [2, 2, 2, 2], contact=[2, 2, 2, 2])
    z = [n['position'][2] for n in p['nulls'] if n.get('contact')]
    assert z == pytest.approx([-3.5, -10.5, -17.5, -24.5, -31.5, -38.5, -45.5, -52.5])


def test_plan_adds_contact_helpers_on_their_segment_each_held_by_a_cone_of_its_own():
    p = dd.plan('h_01', BONES + ['h_01_tail'], _pos([30.0, 20.0, 20.0, 20.0]), [3, 2, 1, 2], contact=[3, 1, 1, 2])
    J = p['joints']
    helpers = [n for n in p['nulls'] if n.get('contact')]
    assert [n['name'] for n in helpers] == dd.contact_helpers('h_01', [3, 1, 1, 2])
    assert all(not n['probe'] and n['parent'] == ('Null', J[n['segment']]) for n in helpers)
    c = {n['name']: n for n in helpers}
    assert c[dd.contact_name('h_01', 0, 1)]['position'] == pytest.approx([0.0, 0.0, -5.0])
    assert c[dd.contact_name('h_01', 1, 1)]['t'] == 0.5
    assert (J[0], dd.contact_name('h_01', 0, 2), J[1]) in p['cones']
    assert len(p['cones']) == 4 + 7                                    # the probes' four, one per contact helper
    # without contact the helper chain is exactly as before
    assert dd.plan('h_01', BONES + ['h_01_tail'], _pos([30.0, 20.0, 20.0, 20.0]), [3, 2, 1, 2]) == dd.plan(
        'h_01', BONES + ['h_01_tail'], _pos([30.0, 20.0, 20.0, 20.0]), [3, 2, 1, 2], contact=None)
    for bad in ([3, 1, 1], [3, 1, 0, 2]):
        with pytest.raises(ValueError):
            dd.plan('h_01', BONES + ['h_01_tail'], _pos([30.0, 20.0, 20.0, 20.0]), [3, 2, 1, 2], contact=bad)
    assert dd.chain_of(dd.contact_name('h_01', 2, 1)) == 'h_01'


def test_a_contact_helper_is_a_probe_with_the_contact_radius_and_no_collider_contact():
    base = {'Strength': 4.0, 'Radius': 1.5, 'GravityMultiplier': 1.0, 'Mass': 1.0, 'AngleLimitStrength': 9.0}
    k = dd.SOLVER_SETTINGS['Settings.NumIterations']
    got = dd.contact_properties(base, None, 0.5, 3.5, k, 1.0 / 60)
    assert got == dict(dd.probe_properties(base, None, 0.5, 3.5, k, 1.0 / 60), CollideWithColliders=False)
    assert got['Radius'] == 3.5 and got['Mass'] == dd.PROBE_MASS


def test_a_chain_given_different_contact_helpers_by_two_links_is_refused():
    two = {'chain_links': [{'chains': ['a', 'b'], 'contact': {'radius_cm': 3.5, 'helpers': {'a': [2], 'b': [1]}}},
                           {'chains': ['a', 'c'], 'contact': {'radius_cm': 3.5, 'helpers': {'a': [3], 'c': [1]}}}]}
    with pytest.raises(ValueError):
        dd.contact_plan(two, 'a')
    assert dd.contact_plan(two, 'b') == [1] and dd.contact_plan(two, 'z') is None and dd.contact_plan({}, 'a') is None


def test_joints_whose_own_volumes_lie_apart_are_not_linked_even_when_the_chains_touch():
    # 4 x 10 cm each, 12 cm apart, 6.5 cm radii: joint 1's volume (0 to -20 cm) and the other's joint 4 (-30 to -40)
    # are 15.6 cm apart, more than both radii: 1-4 and 4-1 are left out, every other pair touches (as Phase's strands)
    chains = {'a': _dense_spec([6.5] * 4), 'b': _dense_spec([6.5] * 4)}
    points = {'a': _strand(0.0, [10.0] * 4), 'b': _strand(12.0, [10.0] * 4)}
    pairs = dd.neighbour_links(chains, points)[0]['pairs']
    assert [1, 4] not in pairs and [4, 1] not in pairs and len(pairs) == 14


def test_chains_whose_link_volumes_do_not_touch_or_that_are_not_dense_are_not_linked():
    points = {'a': _strand(0.0, [10.0, 10.0, 10.0]), 'b': _strand(17.0, [10.0, 10.0, 10.0])}
    assert dd.neighbour_links({'a': _dense_spec([8.0] * 3), 'b': _dense_spec([8.0] * 3)}, points) == []  # 1 cm apart
    near = {'a': points['a'], 'b': _strand(12.0, [10.0, 10.0, 10.0])}
    # not on the dense solver (no mesh link radii), a flap, or radii that do not match its joints: never linked
    for b in (dict(SPEC), dict(_dense_spec([8.0] * 3), kind='flap'), _dense_spec([8.0] * 2)):
        assert dd.neighbour_links({'a': _dense_spec([8.0] * 3), 'b': b}, near) == []
    assert dd.neighbour_links({}, {}) == [] and dd.neighbour_links(None, {}) == []


def test_chains_at_right_angles_from_one_root_are_linked_only_where_they_touch_never_tip_to_tip():
    # two 20 cm chains (2 x 10 cm, 3 cm link radii) leave a common root along +X and +Y. Their volumes meet only at
    # the root, so only the joints whose own segments meet there are linked: 1-1. The tips are 28 cm apart across open
    # space; the old rule (any contact links the whole length) tied them together.
    import math
    a = [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [20.0, 0.0, 0.0]]
    b = [[0.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 20.0, 0.0]]
    got = dd.neighbour_links({'a': _dense_spec([3.0, 3.0]), 'b': _dense_spec([3.0, 3.0])}, {'a': a, 'b': b})
    assert [l['pairs'] for l in got] == [[[1, 1]]]
    assert math.dist(a[2], b[2]) == pytest.approx(28.28, abs=0.01)


def test_three_chains_that_all_touch_each_other_are_linked_pairwise():
    chains = {k: _dense_spec([8.0] * 3) for k in 'abc'}
    points = {'a': _strand(0.0, [10.0] * 3), 'b': _strand(12.0, [10.0] * 3), 'c': _strand(6.0, [10.0] * 3, y=10.0)}
    got = dd.neighbour_links(chains, points)
    assert [l['chains'] for l in got] == [['a', 'b'], ['a', 'c'], ['b', 'c']]
    assert all(l['pairs'] == ALL_3X3 for l in got)


def test_a_row_of_three_chains_links_each_to_its_neighbours_only():
    chains = {k: _dense_spec([8.0] * 3) for k in 'abc'}
    points = {'a': _strand(0.0, [10.0] * 3), 'b': _strand(12.0, [10.0] * 3), 'c': _strand(24.0, [10.0] * 3)}
    assert [l['chains'] for l in dd.neighbour_links(chains, points)] == [['a', 'b'], ['b', 'c']]


def test_a_short_chain_beside_a_long_one_is_linked_only_along_the_span_it_touches():
    # a: 30 cm (3 x 10), b: 10 cm (1 x 10), 12 cm apart, 6.5 cm radii: b's tip is linked to a's joints beside it (1, 2),
    # not to a's tip 20 cm further down
    chains = {'a': _dense_spec([6.5] * 3), 'b': _dense_spec([6.5])}
    points = {'a': _strand(0.0, [10.0] * 3), 'b': _strand(12.0, [10.0])}
    assert [l['pairs'] for l in dd.neighbour_links(chains, points)] == [[[1, 1], [2, 1]]]


def test_chains_with_unequal_joint_counts_link_each_joint_to_every_joint_it_touches():
    # a: 2 x 15 cm, b: 3 x 10 cm, 10 cm apart, 6 cm radii (they touch all along): a's joint 1 spans all of a, so it
    # touches every joint of b; a's joint 2 (-15 to -30 cm) touches b's 1 (0 to -20), 2 and 3
    chains = {'a': _dense_spec([6.0] * 2), 'b': _dense_spec([6.0] * 3)}
    points = {'a': _strand(0.0, [15.0, 15.0]), 'b': _strand(10.0, [10.0] * 3)}
    assert [l['pairs'] for l in dd.neighbour_links(chains, points)] == [[[1, 1], [1, 2], [1, 3], [2, 1], [2, 2],
                                                                         [2, 3]]]


def test_the_clearance_is_the_closest_approach_of_the_link_volumes():
    a = [[0.0, 0.0, 0.0], [0.0, 0.0, -10.0]]
    crossing = [[-5.0, 3.0, -5.0], [5.0, 3.0, -5.0]]           # passes 3 cm from a's centre line
    assert dd.link_clearance(a, [1.0], crossing, [1.0]) == pytest.approx(1.0)
    past_end = [[0.0, 0.0, -14.0], [0.0, 0.0, -20.0]]          # end to end, 4 cm
    assert dd.link_clearance(a, [1.0], past_end, [1.5]) == pytest.approx(1.5)
    assert dd.link_clearance(a, [3.0], [[2.0, 0.0, -2.0], [2.0, 0.0, -2.0]], [0.0]) == pytest.approx(-1.0)  # a point
    assert dd.joint_segments(1, 3) == [0, 1] and dd.joint_segments(3, 3) == [2]


def test_phase_strands_are_linked_by_the_rule_from_her_reference_pose():
    # the committed links are what neighbour_links gives on the intake fit's reference pose (the fit is gitignored)
    import json
    import os
    fit_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'Saved', 'MotionTerminalTests', 'intake',
                            'ParagonPhase_fit.json')
    if not os.path.exists(fit_path):
        pytest.skip('no cached intake fit for ParagonPhase')
    with open(fit_path) as f:
        fit = json.load(f)
    prof = _profile('ParagonPhase')
    bones = {c['root']: c['bones'] for c in prof['chains']}
    points = {r: [fit['ref_cs'][b] for b in bones[r]] + [t['end_cs'] for t in fit['chains'][r]['tails']]
              for r, s in prof['colliders']['chains'].items() if s.get('link_radius_cm')}
    assert dd.neighbour_links(prof['colliders']['chains'], points) == prof['colliders']['chain_links']


def test_phases_committed_links_join_her_two_strands_softly_on_the_dense_solver():
    links = _profile('ParagonPhase')['colliders']['chain_links']
    assert [l['chains'] for l in links] == [['hair_strand1_01', 'hair_strand2_01']]
    assert links[0]['pairs'] == PHASE_PAIRS
    assert links[0]['strength_hz'] == 1.4 and links[0]['damping_ratio'] == 1.0 and links[0]['clearance_cm'] < 0.0
    # contact helpers along both strands (segments of 29.8 / 16.3 / 18.9 / 13.7 and 13.8 / 19.7 / 23.9 / 20.8 cm)
    assert links[0]['contact'] == {'radius_cm': 3.5, 'helpers': {'hair_strand1_01': [5, 3, 3, 2],
                                                                 'hair_strand2_01': [2, 3, 4, 3]}}


# Phase's links by the rule from her reference pose: every joint pair but 1-4 and 4-1 (strand1's joint 02 spans the
# root half of her strand, strand2's tail joint the last 21 cm; 2.1 and 12.4 cm apart)
PHASE_PAIRS = [[1, 1], [1, 2], [1, 3], [2, 1], [2, 2], [2, 3], [2, 4], [3, 1], [3, 2], [3, 3], [3, 4], [4, 2], [4, 3],
               [4, 4]]


LINKED_COLLIDERS = dict(PROFILE_COLLIDERS, chains=dict(PROFILE_COLLIDERS['chains'],
                                                       hair2=PROFILE_COLLIDERS['chains']['hair']),
                        chain_links=[{'chains': ['hair', 'hair2'], 'pairs': [[1, 1], [2, 2]], 'strength_hz': 3.0,
                                      'damping_ratio': 1.0, 'clearance_cm': -2.0}])
EVENT = '/Script/ControlRig.RigUnit_PrepareForExecution'


def _graph_text(pins):
    """A graph's pin default values after the rig set `pins` (dyn_dense.link_pins): sub-pins as set, and each whole
    component key as the graph prints it."""
    text = dict(pins)
    for key in ('ParentComponentKey', 'ChildComponentKey'):
        text[key] = '(ElementKey=(Type=%s,Name="%s"),Name="%s")' % (
            pins[key + '.ElementKey.Type'], pins[key + '.ElementKey.Name'], pins[key + '.Name'])
    return text


def _facts(nodes):
    """The graph facts of a rig as dynamics_rig authors it: Construction -> SpawnSolver -> SpawnDense -> the chains'
    spawners -> the links (the first last, so a fault in it touches no other), each link's solver key linked from SpawnDense's, every joint helper a Null."""
    chain = ['Construction', 'SpawnSolver', dd.SPAWN_NODE, 'Chain_hair__hair_swing', 'Chain_hair2__hair_swing'] + nodes[1:] + nodes[:1]
    pairs = [(chain[i] + '.ExecutePin', chain[i + 1] + '.ExecutePin') for i in range(len(chain) - 1)]
    pairs += [(dd.LINK_SOLVER_KEY, n + '.DynamicsSolverComponentKey') for n in nodes]
    return {'pairs': pairs, 'structs': {'Construction': EVENT},
            'spawned': {'Chain_hair__hair_swing': ['hair'], 'Chain_hair2__hair_swing': ['hair2']},
            'nulls': [dd.joint_name(r, j) for r in ('hair', 'hair2') for j in range(4)]}


def _built_links(colliders, change=None, fault=None):
    """The dense solver's 'links' record of a rig authored from the profile's chain_links by dyn_dense.link_pins and
    read back by dyn_dense.link_record with the graph's facts (what dynamics_rig._author_dense_links and report() do).
    change: pins set otherwise on the first link; fault(facts, first link node): the graph changed."""
    links = [(e['chains'][0], ja, e['chains'][1], jb, e) for e in colliders['chain_links'] for ja, jb in e['pairs']]
    nodes = [dd.link_name(a, ja, b, jb) for a, ja, b, jb, _e in links]
    facts = _facts(nodes)
    if fault:
        fault(facts, nodes[0])
    out = []
    for i, (a, ja, b, jb, e) in enumerate(links):
        pins = dict(dd.link_pins(a, ja, b, jb, e['strength_hz'], e['damping_ratio']))
        if i == 0:
            pins.update(change or {})
        out.append(dd.link_record(nodes[i], _graph_text(pins).get, graph=facts))
    return out


def test_links_authored_from_the_profile_read_back_as_the_links_the_profile_asks_for():
    want = dd.expected_links(LINKED_COLLIDERS)
    assert [(l['parent'], l['child']) for l in want] == [('hair_MTdj1', 'hair2_MTdj1'), ('hair_MTdj2', 'hair2_MTdj2')]
    built = _built_links(LINKED_COLLIDERS)
    assert dd.link_problems(built, want) == []
    assert built[0]['after'][:2] == ['DnLink_hair_MTdj2__hair2_MTdj2', 'Chain_hair2__hair_swing']
    assert built[0]['construction'] and built[0]['spawned_before'] == ['hair', 'hair2']
    pins = dict(dd.link_pins('hair', 1, 'hair2', 1, 3.0, 1.0))
    assert pins['ConstraintType'] == 'Soft' and pins['bAccelerationMode'] == 'True'
    assert pins['LengthMultiplier'] == '1.0' and pins['ExtraLength'] == '0.0' and pins['ExtraDamping'] == '0.0'
    assert pins['Owner.Name'] == 'hair_MTdj1' and pins['ConstraintComponentName'] == 'MT_DenseLink_hair2_MTdj1'


@pytest.mark.parametrize('change', [
    {'ConstraintType': 'Hard'}, {'Strength': '6.0'}, {'DampingRatio': '0.15'}, {'ExtraDamping': '2.0'},
    {'bAccelerationMode': 'False'}, {'LengthMultiplier': '0.5'}, {'ExtraLength': '3.0'},
    {'ChildComponentKey.Name': 'DynamicsCollider'}, {'ParentComponentKey.ElementKey.Type': 'Bone'},
    {'ChildComponentKey.ElementKey.Name': 'hair2_MTdj3'}, {'Owner.Type': 'Bone'}, {'Owner.Name': 'hair2_MTdj1'},
    {'ConstraintComponentName': 'DynamicsParticle'}])
def test_a_link_set_otherwise_than_the_profile_says_is_a_problem(change):
    assert dd.link_problems(_built_links(LINKED_COLLIDERS, change), dd.expected_links(LINKED_COLLIDERS))


def _drop_exec(f, n):
    f['pairs'] = [p for p in f['pairs'] if p[1] != n + '.ExecutePin']


def _wrong_event(f, n):
    f['structs'] = {'Construction': '/Script/ControlRig.RigUnit_BeginExecution'}


def _before_spawners(f, n):
    # the first link moved up, right after the dense solver's spawn, before both chains are spawned
    f['pairs'] = [p for p in f['pairs'] if n + '.ExecutePin' not in p
                  and p != (dd.SPAWN_NODE + '.ExecutePin', 'Chain_hair__hair_swing.ExecutePin')]
    f['pairs'] += [(dd.SPAWN_NODE + '.ExecutePin', n + '.ExecutePin'), (n + '.ExecutePin', 'Chain_hair__hair_swing.ExecutePin')]


def _main_solver_key(f, n):
    f['pairs'] = [('SpawnSolver.DynamicsSolverComponentKey', b) if b == n + '.DynamicsSolverComponentKey' else (a, b)
                  for a, b in f['pairs']]


def _key_into_sub_pin(f, n):
    f['pairs'] = [(a, b + '.Name') if b == n + '.DynamicsSolverComponentKey' else (a, b) for a, b in f['pairs']]


def _driven_pin(f, n):
    f['pairs'].append(('SomeFloat.Value', n + '.Strength'))


def _owner_missing(f, n):
    f['nulls'] = [x for x in f['nulls'] if x != 'hair_MTdj1']


@pytest.mark.parametrize('fault, says', [
    (_drop_exec, 'Construction exec chain'), (_wrong_event, 'Construction exec chain'),
    (_before_spawners, 'before the chains'), (_main_solver_key, 'solver key from'), (_key_into_sub_pin, 'solver key from'),
    (_driven_pin, 'driven'), (_owner_missing, 'not a Null in the hierarchy')])
def test_a_link_the_engine_would_not_register_as_recorded_is_a_problem(fault, says):
    # the node only runs in Construction, needs the solver spawned and keyed, adds its component only on a valid
    # owner, and a link into any of its pins would override the default the record reads
    # (RigDynamicsConstraintExecution.cpp:48-52, 58-79)
    bad = dd.link_problems(_built_links(LINKED_COLLIDERS, fault=fault), dd.expected_links(LINKED_COLLIDERS))
    assert bad and all(says in b for b in bad) and 'hair_MTdj1 -> hair2_MTdj1' in bad[0]
    # author()'s own read-back has no graph: it checks the pins alone
    assert dd.link_problems(_built_links(LINKED_COLLIDERS, fault=fault), dd.expected_links(LINKED_COLLIDERS),
                            graph=False) == []


def test_a_spring_built_twice_either_way_round_is_a_problem_and_every_copy_is_compared():
    want = dd.expected_links(LINKED_COLLIDERS)
    good = _built_links(LINKED_COLLIDERS)
    assert len(dd.link_problems(good + [dict(good[0])], want)) == 1                         # the same spring twice
    reversed_ = dict(good[0], parent=good[0]['child'], child=good[0]['parent'], node='DnLink_reversed')
    bad = dd.link_problems(good + [reversed_], want)
    assert any('built 2 times' in b for b in bad)                                          # reversed: the same pair
    # a good copy does not hide a mis-set one: each copy is compared
    mis = _built_links(LINKED_COLLIDERS, {'Strength': '6.0'})[0]
    bad = dd.link_problems(good + [mis], want)
    assert any('built 2 times' in b for b in bad) and any('strength_hz 6.0, not 3.0' in b for b in bad)
    # a profile that asks for one pair twice is named too
    twice = dict(LINKED_COLLIDERS, chain_links=[dict(LINKED_COLLIDERS['chain_links'][0], pairs=[[1, 1], [1, 1]])])
    assert any('asks for it 2 times' in b for b in dd.link_problems([], dd.expected_links(twice)))


def test_a_lost_or_extra_link_fails_the_gate_and_a_body_without_links_needs_none():
    want = dd.expected_record(LINKED_COLLIDERS, LIMIT_LIB)
    assert len(want['links']) == 2
    chains = {'hair': CHAIN, 'hair2': CHAIN}
    solver = DENSE_SOLVER_RECORD[dd.SOLVER_COMPONENT]
    built = _built_links(LINKED_COLLIDERS)
    assert dd.record_problems(chains, {dd.SOLVER_COMPONENT: dict(solver, links=built)}, want) == []
    # every link lost (a rig built before them, or without them): one problem per link
    assert len(dd.record_problems(chains, {dd.SOLVER_COMPONENT: solver}, want)) == 2
    assert len(dd.record_problems(chains, {dd.SOLVER_COMPONENT: dict(solver, links=built[:1])}, want)) == 1
    # a link the profile does not ask for
    plain = dd.expected_record(dict(LINKED_COLLIDERS, chain_links=[]), LIMIT_LIB)
    assert dd.record_problems(chains, {dd.SOLVER_COMPONENT: dict(solver, links=built)}, plain)
    # no links asked, none built (every rig before this): nothing to say
    assert dd.record_problems(chains, {dd.SOLVER_COMPONENT: solver}, plain) == []


def test_links_or_constraint_setters_anywhere_but_on_the_dense_solver_fail_the_gate():
    want = dd.expected_record(LINKED_COLLIDERS, LIMIT_LIB)
    chains = {'hair': CHAIN, 'hair2': CHAIN}
    solver = DENSE_SOLVER_RECORD[dd.SOLVER_COMPONENT]
    built = _built_links(LINKED_COLLIDERS)
    ok = {dd.SOLVER_COMPONENT: dict(solver, links=built)}
    assert dd.record_problems(chains, dict(ok, MT_Solver={'links': built[:1]}), want)
    assert dd.record_problems(chains, {dd.SOLVER_COMPONENT: dict(solver, links=built, constraint_setters=['SetS'])},
                              want)


# Contact between neighbouring dense chains (Enable Dynamics Collision With Particle; research/dense-hair-chain.md
# 'Round 26')
CONTACT_COLLIDERS = dict(LINKED_COLLIDERS, chain_links=[dict(
    LINKED_COLLIDERS['chain_links'][0], strength_hz=0.6, damping_ratio=1.5,
    contact={'radius_cm': 3.5, 'helpers': {'hair': [2, 1, 1, 1], 'hair2': [1, 1, 1, 1]}})])
CONTACT_CHAIN = dict(CHAIN, helpers=CHAIN['helpers'] + 5, cones=CHAIN['cones'] + 5, contact_helpers=5,
                     contact_setters=15)
CONTACT_CHAIN2 = dict(CHAIN, helpers=CHAIN['helpers'] + 4, cones=CHAIN['cones'] + 4, contact_helpers=4,
                      contact_setters=12)


def _contact_facts(nodes):
    """As _facts, the contact nodes after the chains' spawners (the first last); every helper a Null."""
    chain = ['Construction', 'SpawnSolver', dd.SPAWN_NODE, 'Chain_hair__hair_swing', 'Chain_hair2__hair_swing'] + \
        nodes[1:] + nodes[:1]
    pairs = [(chain[i] + '.ExecutePin', chain[i + 1] + '.ExecutePin') for i in range(len(chain) - 1)]
    nulls = [dd.joint_name(r, j) for r in ('hair', 'hair2') for j in range(5)]
    nulls += dd.contact_helpers('hair', [2, 1, 1, 1]) + dd.contact_helpers('hair2', [1, 1, 1, 1])
    return {'pairs': pairs, 'structs': {'Construction': EVENT},
            'spawned': {'Chain_hair__hair_swing': ['hair'], 'Chain_hair2__hair_swing': ['hair2']}, 'nulls': nulls}


def _contact_text(pins):
    text = dict(pins)
    for key in ('DynamicsParticleComponentKey', 'OtherDynamicsParticleComponentKey'):
        text[key] = '(ElementKey=(Type=%s,Name="%s"),Name="%s")' % (
            pins[key + '.ElementKey.Type'], pins[key + '.ElementKey.Name'], pins[key + '.Name'])
    return text


def _built_contacts(colliders, change=None, fault=None):
    """The dense solver's 'contacts' record of a rig authored from the profile by dyn_dense.contact_pins and read back
    by dyn_dense.contact_record with the graph's facts (dynamics_rig._author_dense_contacts and report())."""
    want = dd.expected_contacts(colliders)
    nodes = [dd.contact_node(c['particle'], c['other']) for c in want]
    facts = _contact_facts(nodes)
    if fault:
        fault(facts, nodes[0])
    out = []
    for i, c in enumerate(want):
        pins = dict(dd.contact_pins(c['particle'], c['other']))
        if i == 0:
            pins.update(change or {})
        out.append(dd.contact_record(nodes[i], _contact_text(pins).get, graph=facts))
    return out


def _built_props(colliders, change=None):
    props = {h: dict(v) for h, v in dd.expected_contact_props(colliders).items()}
    first = sorted(props)[0]
    props[first].update(change or {})
    return props


def test_contact_pairs_every_helper_of_one_chain_with_every_helper_of_the_other_once():
    want = dd.expected_contacts(CONTACT_COLLIDERS)
    assert len(want) == 5 * 4
    assert {'particle': 'hair_MTdc0_2', 'other': 'hair2_MTdc3_1'} in want
    props = dd.expected_contact_props(CONTACT_COLLIDERS)
    assert len(props) == 9 and props['hair2_MTdc0_1'] == {'Radius': 3.5, 'CollideWithColliders': False}
    rec = dd.expected_record(CONTACT_COLLIDERS, LIMIT_LIB)
    assert rec['contact_helpers'] == {'hair': 5, 'hair2': 4} and rec['contacts'] == want
    # links without contact (a profile written before it) ask for none
    assert dd.expected_contacts(LINKED_COLLIDERS) == [] and dd.expected_contact_props(LINKED_COLLIDERS) == {}


def test_contacts_authored_from_the_profile_read_back_as_the_profile_asks():
    want = dd.expected_contacts(CONTACT_COLLIDERS)
    built = _built_contacts(CONTACT_COLLIDERS)
    props = dd.expected_contact_props(CONTACT_COLLIDERS)
    assert dd.contact_problems(built, want, props, props) == []
    assert built[0]['construction'] and built[0]['spawned_before'] == ['hair', 'hair2'] and built[0]['present']
    pins = dict(dd.contact_pins('hair_MTdc0_1', 'hair2_MTdc0_1'))
    assert pins['DynamicsParticleComponentKey.ElementKey.Name'] == 'hair_MTdc0_1'
    assert pins['OtherDynamicsParticleComponentKey.Name'] == dd.PARTICLE_COMPONENT


@pytest.mark.parametrize('change, says', [
    ({'OtherDynamicsParticleComponentKey.ElementKey.Name': 'hair2_MTdj1'}, 'the build has none'),
    ({'DynamicsParticleComponentKey.Name': 'DynamicsCollider'}, 'the build has none'),
    ({'OtherDynamicsParticleComponentKey.ElementKey.Type': 'Bone'}, 'the build has none')])
def test_a_contact_keyed_to_anything_but_the_helpers_particles_is_a_problem(change, says):
    bad = dd.contact_problems(_built_contacts(CONTACT_COLLIDERS, change), dd.expected_contacts(CONTACT_COLLIDERS))
    assert any(says in b for b in bad) and any('no such pair' in b for b in bad)


def _contact_owner_missing(f, n):
    f['nulls'] = [x for x in f['nulls'] if x != 'hair_MTdc0_1']


def _contact_driven(f, n):
    f['pairs'].append(('SomeKey.Value', n + '.OtherDynamicsParticleComponentKey'))


@pytest.mark.parametrize('fault, says', [
    (_drop_exec, 'Construction exec chain'), (_wrong_event, 'Construction exec chain'),
    (_before_spawners, 'before the chains'), (_contact_driven, 'driven'),
    (_contact_owner_missing, 'not a Null in the hierarchy')])
def test_a_contact_the_engine_would_not_register_is_a_problem(fault, says):
    # the node only runs in Construction and only on a spawned particle (RigDynamicsParticleExecution.cpp:174-195)
    bad = dd.contact_problems(_built_contacts(CONTACT_COLLIDERS, fault=fault), dd.expected_contacts(CONTACT_COLLIDERS))
    assert bad and all(says in b for b in bad) and 'hair2_MTdc0_1 <-> hair_MTdc0_1' in bad[0]
    assert dd.contact_problems(_built_contacts(CONTACT_COLLIDERS, fault=fault), dd.expected_contacts(CONTACT_COLLIDERS),
                               graph=False) == []


def test_a_contact_built_twice_either_way_round_or_lost_or_extra_is_a_problem():
    want = dd.expected_contacts(CONTACT_COLLIDERS)
    good = _built_contacts(CONTACT_COLLIDERS)
    rev = dict(good[0], particle=good[0]['other'], other=good[0]['particle'], node='DnTouch_reversed')
    assert any('built 2 times' in b for b in dd.contact_problems(good + [rev], want))
    assert len(dd.contact_problems(good[1:], want)) == 1                                  # one lost
    assert len(dd.contact_problems([], want)) == len(want)                               # a rig without contact
    assert dd.contact_problems(good, [])                                                 # not asked for


@pytest.mark.parametrize('change, says', [
    ({'Radius': 8.0}, 'Radius 8.0, not 3.5'), ({'CollideWithColliders': True}, 'CollideWithColliders True, not False'),
    ({'Radius': None}, 'Radius None')])
def test_a_contact_helper_set_otherwise_than_the_profile_says_is_a_problem(change, says):
    # a helper at a probe's radius would push the strands a link's width apart; one colliding with the limbs would
    # push its link off the arm the probes already keep it off
    want = dd.expected_contact_props(CONTACT_COLLIDERS)
    bad = dd.contact_problems(_built_contacts(CONTACT_COLLIDERS), dd.expected_contacts(CONTACT_COLLIDERS),
                              _built_props(CONTACT_COLLIDERS, change), want)
    assert len(bad) == 1 and says in bad[0] and bad[0].startswith('contact helper hair2_MTdc0_1')


def test_a_contact_setter_keyed_to_a_probe_or_driven_is_a_problem():
    # report() credits a setter to the particle its key names, and reads a driven value as 'DRIVEN'
    want = dd.expected_contact_props(CONTACT_COLLIDERS)
    props = _built_props(CONTACT_COLLIDERS)
    stray = dict(props, hair_MTdp0_1={'Radius': 3.5})
    bad = dd.contact_problems([], [], stray, want)
    assert bad == ['contact setters keyed to hair_MTdp0_1, which is no contact helper the profile asks for']
    driven = _built_props(CONTACT_COLLIDERS, {'Radius': 'DRIVEN'})
    assert any('Radius DRIVEN, not 3.5' in b for b in dd.contact_problems([], [], driven, want))


def test_the_gate_checks_the_contact_and_its_helpers_on_the_dense_solver():
    want = dd.expected_record(CONTACT_COLLIDERS, LIMIT_LIB)
    chains = {'hair': CONTACT_CHAIN, 'hair2': CONTACT_CHAIN2}
    solver = dict(DENSE_SOLVER_RECORD[dd.SOLVER_COMPONENT], links=_built_links(CONTACT_COLLIDERS),
                  contacts=_built_contacts(CONTACT_COLLIDERS), contact_props=_built_props(CONTACT_COLLIDERS))
    assert dd.record_problems(chains, {dd.SOLVER_COMPONENT: solver}, want) == []
    # the contact lost (a rig built before it): every pair and every helper's properties named
    lost = dict(solver, contacts=[], contact_props={})
    assert len(dd.record_problems(chains, {dd.SOLVER_COMPONENT: lost}, want)) == 20 + 9
    # helpers missing from a chain, or a chain without its cones for them
    assert any('contact helpers, the profile asks for 5' in b for b in dd.record_problems(
        {'hair': dict(CONTACT_CHAIN, helpers=CHAIN['helpers'], contact_helpers=0, contact_setters=0,
                      cones=CHAIN['cones']), 'hair2': CONTACT_CHAIN2}, {dd.SOLVER_COMPONENT: solver}, want))
    assert any('incomplete' in b for b in dd.record_problems(
        {'hair': dict(CONTACT_CHAIN, cones=CHAIN['cones']), 'hair2': CONTACT_CHAIN2}, {dd.SOLVER_COMPONENT: solver},
        want))
    # contact recorded on any other solver: the gate refuses it
    assert dd.record_problems(chains, {dd.SOLVER_COMPONENT: solver, 'MT_Solver': {'contacts': solver['contacts']}},
                              want)
    # a body that asks for no contact and has none: nothing to say
    plain = dd.expected_record(LINKED_COLLIDERS, LIMIT_LIB)
    assert dd.record_problems({'hair': CHAIN, 'hair2': CHAIN},
                              {dd.SOLVER_COMPONENT: dict(DENSE_SOLVER_RECORD[dd.SOLVER_COMPONENT],
                                                         links=_built_links(LINKED_COLLIDERS))}, plain) == []
