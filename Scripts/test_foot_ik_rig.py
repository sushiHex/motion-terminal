"""Host tests for Scripts/foot_ik_rig.py: the plan the editor applies, and the Template read-back that gates the save.
The rig's effect is measured in the editor by Pie.FootIKNodeIntegration (the sole checks), not here."""
import math

import pytest

import foot_ik_rig as fr

STOCK_NODES = set(fr.STOCK.values())


def _node(pin):
    return pin.split('.', 1)[0]


def test_every_link_joins_nodes_that_exist():
    p = fr.plan()
    planned = {name for name, _, _ in p['nodes']}
    assert len(planned) == len(p['nodes'])                                    # no name twice
    for src, dst in p['links']:
        assert _node(src) in planned | STOCK_NODES, src
        assert _node(dst) in planned, dst                                     # the plan never rewires a stock input
    for pin, _ in p['defaults']:
        assert _node(pin) in planned, pin


def test_variable_nodes_name_declared_variables():
    declared = {name for name, _, _ in fr.variables()}
    assert declared == {'NormalL_Target', 'NormalL', 'NormalR_Target', 'NormalR'}
    assert all(default == fr.UP for _, _, default in fr.variables())
    for name, kind, what in fr.plan()['nodes']:
        if kind in ('get', 'set'):
            assert what in declared, name


def _chain(links, start, pin):
    """The exec chain hanging off `start`: follow `<node>.<pin> -> <next>.<pin>` links."""
    succ = {_node(s): _node(d) for s, d in links if s.endswith('.' + pin) and d.endswith('.' + pin)}
    out, at = [], start
    while at in succ:
        at = succ[at]
        out.append(at)
    return out


def test_each_step_extends_the_stock_chain_in_order():
    links = fr.plan()['links']
    assert _chain(links, fr.STOCK['set_target_r'], 'ExecuteContext') == ['MT_SetNormalL_Target', 'MT_SetNormalR_Target']
    assert _chain(links, fr.STOCK['reset_target_r'], 'ExecuteContext') == ['MT_ResetNormalL_Target',
                                                                           'MT_ResetNormalR_Target']
    assert _chain(links, fr.STOCK['set_pelvis'], 'ExecuteContext') == ['MT_SetNormalL', 'MT_SetNormalR']
    # the feet turn after the Z offsets and before Full Body IK (the stock step D, untouched)
    assert _chain(links, fr.STOCK['modify_pelvis'], 'ExecutePin') == ['MT_SetFootL', 'MT_SetFootR']
    assert not any(_node(d) == fr.STOCK['pbik'] for _, d in links)


def test_the_normal_targets_come_from_each_feet_own_trace():
    links = set(fr.plan()['links'])
    defaults = dict(fr.plan()['defaults'])
    for side, trace in (('L', 'FootTrace'), ('R', 'FootTrace_1')):
        # the limit is applied before the ease: trace -> unit -> within? -> pick(normal, up) -> target
        assert ('%s.Hit Normal' % trace, 'MT_TraceUnit%s.Value' % side) in links
        assert ('MT_TraceUnit%s.Result.Z' % side, 'MT_TraceWithinTilt%s.A' % side) in links
        assert ('MT_TracePick%s.Result' % side, 'MT_SetNormal%s_Target.Value' % side) in links
        assert defaults['MT_TracePick%s.IfFalse' % side] == fr.UP
        assert float(defaults['MT_TraceWithinTilt%s.B' % side]) == pytest.approx(fr.COS_MAX_TILT)
        assert not any(d == 'MT_SetNormal%s_Target.Value' % side and s.startswith(trace) for s, d in links)
    assert defaults['MT_ResetNormalL_Target.Value'] == fr.UP == defaults['MT_ResetNormalR_Target.Value']


def _limit(n):
    """The plan's target clamp, evaluated: unit(n) if its Z >= cos(MAX_TILT) else up."""
    length = math.sqrt(sum(c * c for c in n))
    u = tuple(c / length for c in n)
    return u if u[2] >= fr.COS_MAX_TILT else (0.0, 0.0, 1.0)


def test_a_wall_normal_never_reaches_the_ease():
    assert _limit((1.0, 0.0, 0.0)) == (0.0, 0.0, 1.0)                       # a wall: up, from the first frame
    ramp = (-math.sin(math.radians(20)), 0.0, math.cos(math.radians(20)))
    assert _limit(ramp) == pytest.approx(ramp)                               # the 20 deg ramp passes unchanged
    riser = (-math.sin(math.radians(36)), 0.0, math.cos(math.radians(36)))
    assert _limit(riser) == (0.0, 0.0, 1.0)


def test_the_author_requires_full_body_ik_to_take_foot_rotation():
    good = ('((Bone="foot_l",Transform=(),PositionAlpha=1.000000,RotationAlpha=1.000000,StrengthAlpha=1.000000),'
            '(Bone="foot_r",Transform=(),PositionAlpha=1.000000,RotationAlpha=1.000000,StrengthAlpha=1.000000))')
    assert fr.pbik_takes_foot_rotation(good)
    assert not fr.pbik_takes_foot_rotation(good.replace('RotationAlpha=1.000000', 'RotationAlpha=0.000000', 1))
    assert not fr.pbik_takes_foot_rotation(good.replace('"foot_r"', '"ball_r"'))


def test_the_turn_is_world_space_about_the_foot():
    p = fr.plan()
    defaults, links = dict(p['defaults']), set(p['links'])
    kinds = {n: w for n, _, w in p['nodes']}
    for side, bone in (('L', 'IK_foot_L'), ('R', 'IK_foot_R')):
        assert defaults['MT_SetFoot%s.Item' % side] == '(Type=Bone,Name="%s")' % bone
        assert defaults['MT_SetFoot%s.Space' % side] == 'GlobalSpace' == defaults['MT_GetFoot%s.Space' % side]
        assert kinds['MT_SetFoot%s' % side].endswith('RigUnit_SetRotation')
        # Q * R: the tilt is A, the foot's own rotation B (FQuat A * B applies B first, then A, in world space)
        assert ('MT_Tilt%s.Result' % side, 'MT_TurnFoot%s.A' % side) in links
        assert ('MT_GetFoot%s.Transform.Rotation' % side, 'MT_TurnFoot%s.B' % side) in links
        assert defaults['MT_Tilt%s.A' % side] == fr.UP
        # a normal beyond the tilt limit is replaced by up
        assert defaults['MT_PickNormal%s.IfFalse' % side] == fr.UP
        assert float(defaults['MT_WithinTilt%s.B' % side]) == pytest.approx(math.cos(math.radians(35.0)))


def test_the_ease_is_a_clamped_frame_time_lerp():
    p = fr.plan()
    kinds = {n: w for n, _, w in p['nodes']}
    assert kinds['MT_EaseNormalL'].endswith('MathVectorLerp') and kinds['MT_EaseStep'].endswith('MathFloatClamp')
    assert not any(w.endswith('AlphaInterpVector') for w in kinds.values())    # measured wrong 2026-11-17
    defaults = dict(p['defaults'])
    assert float(defaults['MT_EaseRate.B']) == fr.INTERP_SPEED
    assert (defaults['MT_EaseStep.Minimum'], defaults['MT_EaseStep.Maximum']) == ('0.0', '1.0')


def _described(editor, compiled, pins=('Source', 'Alpha', 'Pose', 'ShouldDoIKTrace'), clean=True):
    node = {'id': fr.CR_NODE_ID, 'pins': [{'name': p} for p in pins],
            'editor': {fr.REFERENCE: {'BlueprintRigClass': "/Script/ControlRig.ControlRigBlueprintGeneratedClass'%s'" % editor}},
            'compiled': {fr.REFERENCE: {'BlueprintRigClass': "/Script/ControlRig.ControlRigBlueprintGeneratedClass'%s'" % compiled}}}
    return {'nodes': [node], 'compile_status': 'clean' if clean else 'warnings'}   # AnimGraphDescribe.cpp StatusName


def test_the_template_read_back_must_name_the_new_rig_on_both_sides():
    new, stock = fr.rig_class(fr.TARGET), fr.rig_class(fr.SOURCE)
    assert new == '/Game/MT/CR_MT_FootIK.CR_MT_FootIK_C'
    assert fr.names_rig(_described(new, new))
    assert not fr.names_rig(_described(new, stock))                        # set but not compiled in
    assert not fr.names_rig(_described(stock, stock))
    assert not fr.names_rig(_described(new, new, pins=('Source', 'Alpha', 'Pose')))   # the variable table was lost
    assert not fr.names_rig(_described(new, new, clean=False))
    assert not fr.names_rig({'nodes': []})
    assert fr.names_rig(_described(stock, stock), fr.SOURCE)               # the --stock revert reads back too


def test_reference_text_is_the_blueprint_rig_form():
    assert fr.reference_text() == '(BlueprintRigClass="/Game/MT/CR_MT_FootIK.CR_MT_FootIK_C",ControlRigAsset=None)'
