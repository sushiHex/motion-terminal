"""CR_MT_FootIK: the stock mannequin foot-IK rig, plus each foot turned to the ground under it (issue #49).

The Template ran Epic's CR_Mannequin_FootIK, which traces under each foot and moves the IK foot bones only in Z: on a
slope the foot reaches the right height but stays flat, so its toe end sits inside a rising surface (the sole check in
Pie.FootIKNodeIntegration, proven-OFF 2026-11-17: sole pitch change ~0 deg on a 20 deg ramp, ball 3-5 cm too low).

This builds /Game/MT/CR_MT_FootIK as a copy of the stock rig with one change of behaviour, and leaves the stock rig
untouched:

    FootTrace (the rig's own trace function) also returns the trace's hit normal, in rig space
        (RigUnit_SphereTraceByTraceChannel already computes it: RigUnit_WorldCollision.cpp, InverseTransformVector).
    Step 1  with the Z offset targets, each foot's normal target is set from its trace (up when the traced normal
        is past MAX_TILT_DEG); with tracing off, to up.
    Step 2  each normal eases toward its target at the stock Z offsets' own speed, 15/s (a frame-time lerp).
    Step 4b after the Z offsets, each IK foot bone is turned by the rotation taking up to its normal, about the
        bone's own position (SetRotation in global space: the translation is kept). The limit is checked again on
        the eased normal, as a backstop.
    Step 5  unchanged: Full Body IK solves the deform feet onto the IK foot bones, rotation included.

The rotation is applied in global space as Q * R (FQuat: R first, then Q), so it turns the foot in the world, whatever
its local axes. ModifyTransforms in AdditiveGlobal is not used for it: that mode computes Global * Delta
(RigUnit_ModifyTransforms.cpp), which rotates about the component origin and would move the foot.

`plan()` is the whole change as data (variables, nodes, pin defaults, links, exec chains), so the host tests read the
same plan the editor applies. `author(unreal)` applies it; run it in the editor through run_file.

Build, from a running editor (python Scripts/mt.py editor start), each step its own call:

    run_file(Scripts/foot_ik_rig.py, FOOT_IK_RIG_ACTION='author')     # first build
    python Scripts/foot_ik_rig.py template                            # the Template runs it; saved after read-back

Rebuild in this order: `template --stock`, `delete`, `author`, `template`. Deleting the rig while the loaded Template
still references it leaves the Template's Control Rig node on a dead class, and the next edit of that node crashes
the editor (2026-11-17, an access violation inside SetAnimNodeProperty).
"""
import math

SOURCE = '/Game/Characters/Mannequins/Rigs/CR_Mannequin_FootIK'
TARGET = '/Game/MT/CR_MT_FootIK'
MAX_TILT_DEG = 35.0
COS_MAX_TILT = math.cos(math.radians(MAX_TILT_DEG))
INTERP_SPEED = 15.0          # 1/s: the stock rig's Z offset AlphaInterp speed, both directions
UP = '(X=0.000000,Y=0.000000,Z=1.000000)'
VECTOR_TYPE = '/Script/CoreUObject.Vector'

FN = '/Script/RigVM.RigVMFunction_'
CR = '/Script/ControlRig.'

# The stock graph's nodes this change attaches to (the dump of CR_Mannequin_FootIK, 2026-11-17). author() checks each
# exists with these links before it changes anything, so a different stock rig is refused, never half-patched.
STOCK = {
    'trace_l': 'FootTrace',             # Branch.True -> FootTrace -> Set ZOffset_L_Target -> FootTrace_1 -> Set ..R
    'trace_r': 'FootTrace_1',
    'set_target_r': 'VariableNode_8',   # the last node of the True branch
    'reset_target_r': 'VariableNode_8_1',   # the last node of the False branch
    'set_pelvis': 'VariableNode_4',     # the last node of step 2 (Set ZOffset_Pelvis)
    'modify_pelvis': 'ModifyTransforms_1_1',  # the last node of step 4, before Full Body IK
    'pbik': 'PBIK',
}
STOCK_LINKS = (
    'FootTrace.ExecuteContext -> VariableNode.ExecuteContext',
    'VariableNode.ExecuteContext -> FootTrace_1.ExecuteContext',
    'FootTrace_1.ExecuteContext -> VariableNode_8.ExecuteContext',
    'VariableNode_9.ExecuteContext -> VariableNode_8_1.ExecuteContext',
    'VariableNode_11.ExecuteContext -> VariableNode_4.ExecuteContext',
    'ModifyTransforms_1.ExecutePin -> ModifyTransforms_1_1.ExecutePin',
    'RerouteNode_1.Value -> PBIK.ExecutePin',
)
FUNCTION = 'FootTrace'
FUNCTION_TRACE = 'SphereTraceByTraceChannel_1'
FUNCTION_RETURN = 'Return'
NORMAL_PIN = 'Hit Normal'

SIDES = (('L', 'IK_foot_L', 'trace_l'), ('R', 'IK_foot_R', 'trace_r'))


def variables():
    """(name, type path, default) for the four normals, every one starting at up."""
    return [(n, VECTOR_TYPE, UP) for s, _, _ in SIDES for n in ('Normal%s_Target' % s, 'Normal%s' % s)]


def plan():
    """The change to the main graph: {'nodes': [(name, kind, what)], 'defaults': [(pin, text)], 'links': [(src, dst)]}
    with kind 'unit' (what = struct path) or 'get'/'set' (what = variable name)."""
    nodes, defaults, links = [], [], []

    def unit(name, struct):
        nodes.append((name, 'unit', struct))
        return name

    def var(name, kind, variable):
        nodes.append((name, kind, variable))
        return name

    # step 1: the normal targets, after the Z targets, in both branches
    prev_true, prev_false = STOCK['set_target_r'], STOCK['reset_target_r']
    for side, _, trace in SIDES:
        # the tilt limit is applied to the TARGET, before any easing: a normal past it (a riser, a grazed wall)
        # never enters the ease, so it cannot turn the foot even for the frames before an eased value would cross
        # the limit (2026-11-17: one 60 Hz frame toward a wall eased to an 18 deg turn, then snapped back)
        unit_t = unit('MT_TraceUnit%s' % side, FN + 'MathVectorUnit')
        links.append(('%s.%s' % (STOCK[trace], NORMAL_PIN), '%s.Value' % unit_t))
        within = unit('MT_TraceWithinTilt%s' % side, FN + 'MathFloatGreaterEqual')
        links.append(('%s.Result.Z' % unit_t, '%s.A' % within))
        defaults.append(('%s.B' % within, repr(COS_MAX_TILT)))
        pick_t = unit('MT_TracePick%s' % side, FN + 'MathVectorSelectBool')
        links += [('%s.Result' % within, '%s.Condition' % pick_t), ('%s.Result' % unit_t, '%s.IfTrue' % pick_t)]
        defaults.append(('%s.IfFalse' % pick_t, UP))
        put = var('MT_SetNormal%s_Target' % side, 'set', 'Normal%s_Target' % side)
        links.append(('%s.ExecuteContext' % prev_true, '%s.ExecuteContext' % put))
        links.append(('%s.Result' % pick_t, '%s.Value' % put))
        prev_true = put
        reset = var('MT_ResetNormal%s_Target' % side, 'set', 'Normal%s_Target' % side)
        links.append(('%s.ExecuteContext' % prev_false, '%s.ExecuteContext' % reset))
        defaults.append(('%s.Value' % reset, UP))
        prev_false = reset

    # step 2: ease each normal toward its target: n += (target - n) * clamp(INTERP_SPEED * dt, 0, 1). Not
    # AlphaInterpVector: measured 2026-11-17 it settled a (0, -0.34, 0.94) target at (0.22, 0.08, 0.30), neither
    # its direction nor unit length, so the tilt clamp rejected it and the foot never turned.
    prev = STOCK['set_pelvis']
    dt = unit('MT_DeltaTime', FN + 'GetDeltaTime')
    rate = unit('MT_EaseRate', FN + 'MathFloatMul')
    links.append(('%s.Result' % dt, '%s.A' % rate))
    defaults.append(('%s.B' % rate, repr(INTERP_SPEED)))
    step = unit('MT_EaseStep', FN + 'MathFloatClamp')
    links.append(('%s.Result' % rate, '%s.Value' % step))
    defaults += [('%s.Minimum' % step, '0.0'), ('%s.Maximum' % step, '1.0')]
    for side, _, _ in SIDES:
        get = var('MT_GetNormal%s_Target' % side, 'get', 'Normal%s_Target' % side)
        now = var('MT_GetNormal%s_Now' % side, 'get', 'Normal%s' % side)
        ease = unit('MT_EaseNormal%s' % side, FN + 'MathVectorLerp')
        links += [('%s.Value' % now, '%s.A' % ease), ('%s.Value' % get, '%s.B' % ease),
                  ('%s.Result' % step, '%s.T' % ease)]
        put = var('MT_SetNormal%s' % side, 'set', 'Normal%s' % side)
        links.append(('%s.ExecuteContext' % prev, '%s.ExecuteContext' % put))
        links.append(('%s.Result' % ease, '%s.Value' % put))
        prev = put

    # step 4b: turn each IK foot to its normal, about its own position
    prev = STOCK['modify_pelvis']
    for side, bone, _ in SIDES:
        get = var('MT_GetNormal%s' % side, 'get', 'Normal%s' % side)
        unit_n = unit('MT_UnitNormal%s' % side, FN + 'MathVectorUnit')
        links.append(('%s.Value' % get, '%s.Value' % unit_n))
        steep = unit('MT_WithinTilt%s' % side, FN + 'MathFloatGreaterEqual')
        links.append(('%s.Result.Z' % unit_n, '%s.A' % steep))
        defaults.append(('%s.B' % steep, repr(COS_MAX_TILT)))
        pick = unit('MT_PickNormal%s' % side, FN + 'MathVectorSelectBool')
        links += [('%s.Result' % steep, '%s.Condition' % pick), ('%s.Result' % unit_n, '%s.IfTrue' % pick)]
        defaults.append(('%s.IfFalse' % pick, UP))
        tilt = unit('MT_Tilt%s' % side, FN + 'MathQuaternionFromTwoVectors')
        defaults.append(('%s.A' % tilt, UP))
        links.append(('%s.Result' % pick, '%s.B' % tilt))
        read = unit('MT_GetFoot%s' % side, CR + 'RigUnit_GetTransform')
        defaults += [('%s.Item' % read, '(Type=Bone,Name="%s")' % bone), ('%s.Space' % read, 'GlobalSpace')]
        turn = unit('MT_TurnFoot%s' % side, FN + 'MathQuaternionMul')
        links += [('%s.Result' % tilt, '%s.A' % turn), ('%s.Transform.Rotation' % read, '%s.B' % turn)]
        put = unit('MT_SetFoot%s' % side, CR + 'RigUnit_SetRotation')
        defaults += [('%s.Item' % put, '(Type=Bone,Name="%s")' % bone), ('%s.Space' % put, 'GlobalSpace'),
                     ('%s.Weight' % put, '1.000000'), ('%s.bPropagateToChildren' % put, 'True')]
        links.append(('%s.Result' % turn, '%s.Value' % put))
        links.append(('%s.ExecutePin' % prev, '%s.ExecutePin' % put))
        prev = put
    return {'nodes': nodes, 'defaults': defaults, 'links': links}


# --- the editor side ------------------------------------------------------------------------------------------------

class RigError(RuntimeError):
    pass


def _need(cond, message):
    if not cond:
        raise RigError('CR_MT_FOOTIK ' + message)


def _links(graph):
    return {'%s -> %s' % (l.get_source_pin().get_pin_path(), l.get_target_pin().get_pin_path())
            for l in graph.get_links()}


def check_stock(bp):
    """Refuse a stock rig that is not the one plan() was written against."""
    graph = bp.get_controller_by_name('RigVMModel').get_graph()
    names = {str(n.get_name()) for n in graph.get_nodes()}
    missing = sorted(set(STOCK.values()) - names)
    _need(not missing, 'the stock rig lacks nodes %s' % missing)
    absent = sorted(set(STOCK_LINKS) - _links(graph))
    _need(not absent, 'the stock rig lacks links %s' % absent)


def _function_graph(bp):
    lib = bp.get_local_function_library()
    fn = next((f for f in lib.get_functions() if str(f.get_name()) == FUNCTION), None)
    _need(fn is not None, 'no %s function in the rig' % FUNCTION)
    return fn


def expose_normal(unreal, bp):
    """FootTrace also returns its trace's hit normal: a new output pin, linked from the sweep's HitNormal."""
    fn = _function_graph(bp)
    ctl = bp.get_or_create_controller(fn.get_contained_graph())
    got = ctl.add_exposed_pin(NORMAL_PIN, unreal.RigVMPinDirection.OUTPUT, 'FVector', VECTOR_TYPE, UP, False, False)
    _need(bool(got), 'could not add the %s output to %s' % (NORMAL_PIN, FUNCTION))
    _need(ctl.add_link('%s.HitNormal' % FUNCTION_TRACE, '%s.%s' % (FUNCTION_RETURN, NORMAL_PIN), False),
          'could not link the trace normal to the %s return' % FUNCTION)


def apply_plan(unreal, bp, p):
    ctl = bp.get_controller_by_name('RigVMModel')
    for name, vtype, default in variables():
        _need(bool(bp.add_member_variable(name, vtype, False, False, default)), 'add_member_variable %s' % name)
    descs = {str(v.get_editor_property('name')): v for v in bp.get_member_variables()}
    for k, (name, kind, what) in enumerate(p['nodes']):
        pos = unreal.Vector2D(2600.0 + 260.0 * (k % 8), -600.0 + 180.0 * (k // 8))
        if kind == 'unit':
            _need(bool(ctl.add_unit_node_from_struct_path(what, 'Execute', pos, name, False, False)),
                  'add %s (%s)' % (name, what))
        else:
            v = descs[what]
            _need(bool(ctl.add_variable_node(what, str(v.get_editor_property('cpp_type')),
                                             v.get_editor_property('cpp_type_object'), kind == 'get', '', pos, name,
                                             False, False)), 'add variable node %s (%s)' % (name, what))
    for pin, text in p['defaults']:
        _need(ctl.set_pin_default_value(pin, text, True, False, False), 'set %s = %s' % (pin, text))
    for src, dst in p['links']:
        _need(ctl.add_link(src, dst, False), 'link %s -> %s' % (src, dst))
    # Full Body IK must take the effectors' rotation, or the turned IK feet change nothing
    pbik = ctl.get_graph().find_node(STOCK['pbik'])
    effectors = str(pbik.find_pin('Effectors').get_default_value())
    _need(pbik_takes_foot_rotation(effectors), 'Full Body IK does not take both feet with RotationAlpha 1: %s'
          % effectors[:400])
    return {'pbik_effectors': effectors}


def pbik_takes_foot_rotation(effectors):
    """True when the PBIK Effectors export text has foot_l and foot_r, each with RotationAlpha=1."""
    import re
    found = {}
    for m in re.finditer(r'\(Bone="(\w+)",.*?RotationAlpha=([0-9.]+)', effectors):
        found[m.group(1)] = float(m.group(2))
    return all(abs(found.get(b, 0.0) - 1.0) < 1e-6 for b in ('foot_l', 'foot_r'))


def readback(bp):
    """What a separate read sees: every planned link present, the FootTrace normal pin, and the variables."""
    graph = bp.get_controller_by_name('RigVMModel').get_graph()
    have = _links(graph)
    want = {'%s -> %s' % (s, d) for s, d in plan()['links']}
    fn_links = _links(_function_graph(bp).get_contained_graph())
    return {'missing_links': sorted(want - have),
            'normal_returned': '%s.HitNormal -> %s.%s' % (FUNCTION_TRACE, FUNCTION_RETURN, NORMAL_PIN) in fn_links,
            'variables': sorted(str(v.get_editor_property('name')) for v in bp.get_member_variables())}


def delete(unreal):
    """Remove an earlier CR_MT_FootIK, in a call of its own: a delete in the same call that loads the package keeps
    its file (research: ue-delete-silently-kept). Then author() in the next call."""
    eal = unreal.EditorAssetLibrary
    if not eal.does_asset_exist(TARGET):
        return {'deleted': False, 'reason': 'absent'}
    _need(eal.delete_asset(TARGET), 'could not delete the old %s' % TARGET)
    return {'deleted': True}


def author(unreal):
    eal = unreal.EditorAssetLibrary
    _need(not eal.does_asset_exist(TARGET), '%s exists; run the delete action first' % TARGET)
    stock = unreal.load_asset(SOURCE)
    _need(stock is not None, '%s did not load (the Third Person template content is not installed)' % SOURCE)
    check_stock(stock)
    bp = eal.duplicate_asset(SOURCE, TARGET)
    _need(bp is not None, 'duplicate %s -> %s failed' % (SOURCE, TARGET))
    expose_normal(unreal, bp)
    info = apply_plan(unreal, bp, plan())
    bp.recompile_vm()
    back = readback(bp)
    _need(not back['missing_links'] and back['normal_returned'], 'readback differs from the plan: %s' % back)
    _need(eal.save_loaded_asset(bp, False), 'save %s failed' % TARGET)
    return dict(info, readback=back, nodes=len(plan()['nodes']))


# --- the Template points at it (host side, over MCP) ----------------------------------------------------------------

TEMPLATE = '/Game/MT/ABP_MT_Locomotion'
CR_NODE_CLASS = '/Script/ControlRigDeveloper.AnimGraphNode_ControlRig'
CR_NODE_ID = 'AnimGraphNode_ControlRig_0'
REFERENCE = 'ControlRigAssetReference'


def rig_class(path=TARGET):
    name = path.rsplit('/', 1)[-1]
    return '%s.%s_C' % (path, name)


def reference_text(path=TARGET):
    """FAnimNode_ControlRig::ControlRigAssetReference for a blueprint rig (dynamics_graph.rig_reference)."""
    return '(BlueprintRigClass="%s",ControlRigAsset=None)' % rig_class(path)


def names_rig(described, path=TARGET):
    """True when DescribeAnimGraph reads the Control Rig node's rig as `path`, in the editor node AND the compiled
    class, and the node still has its ShouldDoIKTrace input (the variable table rebuilt from the new rig)."""
    node = next((n for n in described.get('nodes', []) if n.get('id') == CR_NODE_ID), None)
    if node is None:
        return False
    want = rig_class(path)
    sides = [node.get(k, {}).get(REFERENCE, {}).get('BlueprintRigClass', '') for k in ('editor', 'compiled')]
    pins = {p.get('name') for p in node.get('pins', [])}
    # DescribeAnimGraph's compile_status (AnimGraphDescribe.cpp): only a clean compile is accepted here
    return (all(("'%s'" % want) in s for s in sides) and 'ShouldDoIKTrace' in pins
            and described.get('compile_status') == 'clean')


def point_template(ops, path=TARGET):
    """Set the Template's Control Rig node to `path`, read it back with DescribeAnimGraph (code the setter does not
    share), and save only if the read agrees."""
    import json
    got = ops.call('MotionTerminal.AnimGraphBuildTools', 'SetAnimNodeProperty', AssetPath=TEMPLATE,
                   NodeClass=CR_NODE_CLASS, PropertyPath=REFERENCE, ExportText=reference_text(path))
    if not (isinstance(got, dict) and got.get('ok')):
        raise RigError('CR_MT_FOOTIK SetAnimNodeProperty refused: %s' % (got,))
    described = ops.call('MotionTerminal.AnimGraphTools', 'DescribeAnimGraph', AnimBlueprintPath=TEMPLATE,
                         PathsJson=json.dumps({CR_NODE_ID: [REFERENCE]}))
    if not names_rig(described, path):
        raise RigError('CR_MT_FOOTIK the Template does not read back as %s; not saved' % rig_class(path))
    saved = ops.call('MotionTerminal.AnimGraphBuildTools', 'SaveAnimBlueprint', AssetPath=TEMPLATE)
    if not (isinstance(saved, dict) and saved.get('saved')):
        raise RigError('CR_MT_FOOTIK SaveAnimBlueprint refused: %s' % (saved,))
    return {'template': TEMPLATE, 'rig': rig_class(path), 'set': got, 'saved': True}


if 'FOOT_IK_RIG_ACTION' in globals():                 # run_file(path, FOOT_IK_RIG_ACTION='delete' | 'author')
    import unreal
    MT_RESULT = {'delete': delete, 'author': author}[globals()['FOOT_IK_RIG_ACTION']](unreal)
elif __name__ == '__main__':                          # python Scripts/foot_ik_rig.py template [--stock]
    import json
    import sys
    import editor_ops
    if sys.argv[1:2] != ['template']:
        sys.exit('usage: python Scripts/foot_ik_rig.py template [--stock]')
    print(json.dumps(point_template(editor_ops.shared(), SOURCE if '--stock' in sys.argv else TARGET), indent=1))
