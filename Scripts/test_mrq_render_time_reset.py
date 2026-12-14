"""mrq_render.reset_engine_time (#78): the render callbacks put the engine's time back, and tolerate a binary built
before URenderSessionTools::ResetEngineTimeState existed."""
import importlib
import json
import sys
import types

import pytest


def _mrq(monkeypatch, tools):
    logged = []
    stub = types.ModuleType('unreal')
    stub.RenderSessionTools = tools
    stub.log_warning = logged.append
    monkeypatch.setitem(sys.modules, 'unreal', stub)
    monkeypatch.delitem(sys.modules, 'mrq_render', raising=False)
    mod = importlib.import_module('mrq_render')
    monkeypatch.setitem(sys.modules, 'mrq_render', mod)          # undone at teardown: the stub-bound module leaves
    return mod, logged


def test_a_binary_without_the_reset_is_tolerated_and_logs_nothing(monkeypatch):
    mr, logged = _mrq(monkeypatch, types.SimpleNamespace())
    assert mr.reset_engine_time('render finished') is None and logged == []


def test_a_reset_that_changed_something_is_logged_with_the_returned_state(monkeypatch):
    reply = {'ok': True, 'changed': True, 'cleared_custom_time_step': 'MoviePipelineCustomTimeStep',
             'cleared_fixed_time_step': True}
    mr, logged = _mrq(monkeypatch, types.SimpleNamespace(reset_engine_time_state=lambda: json.dumps(reply)))
    assert mr.reset_engine_time('render finished') == reply
    assert len(logged) == 1 and 'render finished' in logged[0] and 'MoviePipelineCustomTimeStep' in logged[0]


def test_a_reset_that_changed_nothing_still_reports_one_line(monkeypatch):
    reply = {'ok': True, 'changed': False, 'cleared_custom_time_step': '', 'cleared_fixed_time_step': False}
    state = {'ok': True, 'custom_time_step': '', 'use_fixed_time_step': False}
    mr, logged = _mrq(monkeypatch, types.SimpleNamespace(reset_engine_time_state=lambda: json.dumps(reply),
                                                         get_engine_time_state=lambda: json.dumps(state)))
    infos = []
    sys.modules['unreal'].log = infos.append
    assert mr.reset_engine_time('fatal render error') == reply and logged == []
    assert len(infos) == 1 and infos[0].startswith('TIME_STATE_RESET changed=false where=fatal render error')
    assert "before=%s" % state in infos[0] and "after=%s" % state in infos[0]
    assert sys.modules['unreal']._MT_TIME_RESET == infos[0]


def test_a_changing_reset_reports_before_and_after_on_one_warning_line(monkeypatch):
    reply = {'ok': True, 'changed': True, 'cleared_custom_time_step': 'MoviePipelineCustomTimeStep',
             'cleared_fixed_time_step': True}
    states = iter([{'custom_time_step': 'MoviePipelineCustomTimeStep', 'use_fixed_time_step': True},
                   {'custom_time_step': '', 'use_fixed_time_step': False}])
    mr, logged = _mrq(monkeypatch, types.SimpleNamespace(reset_engine_time_state=lambda: json.dumps(reply),
                                                         get_engine_time_state=lambda: json.dumps(next(states))))
    mr.reset_engine_time('render finished')
    assert len(logged) == 1 and logged[0].startswith('TIME_STATE_RESET changed=true where=render finished')
    assert "before={'custom_time_step': 'MoviePipelineCustomTimeStep', 'use_fixed_time_step': True}" in logged[0]
    assert "after={'custom_time_step': '', 'use_fixed_time_step': False}" in logged[0]


def test_an_unreadable_state_prints_as_none_not_as_clean(monkeypatch):
    reply = {'ok': True, 'changed': False, 'cleared_custom_time_step': '', 'cleared_fixed_time_step': False}
    mr, logged = _mrq(monkeypatch, types.SimpleNamespace(reset_engine_time_state=lambda: json.dumps(reply)))
    assert 'before=None after=None' in mr.time_reset_line('x', None, None, reply)


def test_a_failing_reset_is_logged_and_returned_not_raised(monkeypatch):
    def boom():
        raise RuntimeError('no engine')
    mr, logged = _mrq(monkeypatch, types.SimpleNamespace(reset_engine_time_state=boom))
    got = mr.reset_engine_time('render start failure')
    assert 'no engine' in got['error'] and len(logged) == 1 and 'failed' in logged[0]


def test_every_render_exit_path_calls_the_reset():
    import os
    src = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'mrq_render.py'), encoding='utf-8').read()
    for where in ('render finished', 'fatal render error', 'render start failure'):
        assert "reset_engine_time('%s')" % where in src
