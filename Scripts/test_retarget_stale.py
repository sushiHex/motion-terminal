"""The retarget stage is stale exactly when something it reads changes (mocap_intake._retarget_inputs): the code it
reaches at the grain of definitions (code_reach), and the part of each hero profile that code reads (profile_reads).
A hair-only change (the dense links' strength in a profile, the dense-hair rules in dyn_dense.py) leaves it as it was."""
import ast
import json
import os
import shutil

import pytest

import code_reach as cr
import mocap_intake as mi

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
PROFILES = os.path.join(REPO, 'HeroProfiles')


def _write(root, name, text):
    with open(os.path.join(str(root), name), 'w', encoding='utf-8') as fh:
        fh.write(text)


def _append(root, name, text):
    with open(os.path.join(str(root), name), 'a', encoding='utf-8') as fh:
        fh.write(text)


def _reach(root, mod, name=cr.MODULE):
    return cr.Reach(str(root)).add(mod, name)


# --- code_reach: the rules ----------------------------------------------------------------------------------------

def test_an_import_inside_a_function_nothing_calls_is_not_followed(tmp_path):
    _write(tmp_path, 'a.py', 'import b\n\ndef run():\n    return b.used()\n\ndef other():\n    import c\n    return c.x()\n')
    _write(tmp_path, 'b.py', 'def used():\n    return 1\n\ndef unused():\n    import c\n    return c.x()\n')
    _write(tmp_path, 'c.py', 'def x():\n    return 2\n')
    r = _reach(tmp_path, 'a', 'run')
    assert r.reached['b'] == {cr.MODULE, 'used'}
    assert 'c' not in r.digest() and set(r.digest()) == {'a.py', 'b.py'}


def test_a_from_import_a_literal_script_and_its_main_block_are_followed(tmp_path):
    _write(tmp_path, 'a.py', 'from b import f\nRUN = "s.py"\n\ndef go():\n    return f()\n')
    _write(tmp_path, 'b.py', 'def f():\n    return 1\n\ndef g():\n    return 2\n')
    _write(tmp_path, 's.py', 'def main():\n    return 3\n\ndef spare():\n    return 4\n\n'
                             "if __name__ == '__main__':\n    main()\n")
    r = _reach(tmp_path, 'a', 'go')
    assert r.reached['b'] == {cr.MODULE, 'f'}
    assert r.reached['s'] == {cr.MODULE, cr.MAIN, 'main'}       # a file handed over to run: its body and main


def test_a_main_block_does_not_run_on_import(tmp_path):
    _write(tmp_path, 'a.py', 'import b\n\ndef go():\n    return b.f()\n')
    _write(tmp_path, 'b.py', "def f():\n    return 1\n\ndef main():\n    import c\n\n"
                             "if __name__ == '__main__' and 'X' not in globals():\n    main()\n")
    _write(tmp_path, 'c.py', 'Y = 1\n')
    r = _reach(tmp_path, 'a', 'go')
    assert r.reached['b'] == {cr.MODULE, 'f'} and 'c' not in r.digest()


@pytest.mark.parametrize('use', ['x = b\n    return x.f()', 'return getattr(b, "f")()', 'return [b][0].f()'])
def test_a_module_used_other_than_by_attribute_is_reached_whole(tmp_path, use):
    _write(tmp_path, 'a.py', 'import b\n\ndef go():\n    %s\n' % use)
    _write(tmp_path, 'b.py', 'def f():\n    return 1\n\ndef g():\n    return 2\n')
    r = _reach(tmp_path, 'a', 'go')
    assert {'f', 'g'} <= r.reached['b'] and 'b' in r.whole


def test_globals_read_by_literal_key_is_not_a_whole_module_but_a_computed_lookup_is(tmp_path):
    _write(tmp_path, 'a.py', "def f():\n    return 1\n\ndef g():\n    return 2\n\n"
                             "if 'ACT' in globals():\n    _g = globals()\n    R = {'f': lambda: f()}[_g['ACT']]()\n")
    assert _reach(tmp_path, 'a').reached['a'] == {cr.MODULE, 'f'}
    _write(tmp_path, 'a.py', "def f():\n    return 1\n\ndef g():\n    return 2\n\nR = globals()['f' + 'x']\n")
    assert _reach(tmp_path, 'a').reached['a'] >= {'f', 'g'}


def test_a_dynamic_import_by_literal_binds_an_alias_and_by_a_computed_name_reaches_every_module(tmp_path):
    _write(tmp_path, 'a.py', "import importlib\n\ndef go():\n    m = importlib.reload(importlib.import_module('b'))\n"
                             "    return m.f()\n")
    _write(tmp_path, 'b.py', 'def f():\n    return 1\n\ndef g():\n    return 2\n')
    assert _reach(tmp_path, 'a', 'go').reached['b'] == {cr.MODULE, 'f'}
    _write(tmp_path, 'a.py', "import importlib\n\ndef go(n):\n    return importlib.import_module(n)\n")
    assert _reach(tmp_path, 'a', 'go').reached['b'] >= {'f', 'g'}


def test_a_string_of_code_that_imports_a_local_module_reaches_it_whole_and_prose_does_not(tmp_path):
    _write(tmp_path, 'a.py', 'def go(ops):\n    return ops.run("import b; b.f()")\n\n'
                             'def doc():\n    """Read from b, then import the rest."""\n')
    _write(tmp_path, 'b.py', 'def f():\n    return 1\n\ndef g():\n    return 2\n')
    assert _reach(tmp_path, 'a', 'go').reached['b'] >= {'f', 'g'}
    assert 'b' not in _reach(tmp_path, 'a', 'doc').digest()


def test_the_digest_moves_with_a_reached_definition_only(tmp_path):
    _write(tmp_path, 'a.py', 'import b\n\ndef go():\n    return b.f()\n')
    _write(tmp_path, 'b.py', 'K = 1\n\ndef f():\n    return 1\n\ndef g():\n    return 2\n')
    before = _reach(tmp_path, 'a', 'go').digest()
    _write(tmp_path, 'b.py', 'K = 1\n\ndef f():\n    return 1\n\ndef g():\n    return 3\n')
    assert _reach(tmp_path, 'a', 'go').digest() == before          # g is never called
    _write(tmp_path, 'b.py', 'K = 2\n\ndef f():\n    return 1\n\ndef g():\n    return 3\n')
    assert _reach(tmp_path, 'a', 'go').digest() != before          # the module body runs
    _write(tmp_path, 'b.py', 'K = 1\n\ndef f():\n    return 9\n\ndef g():\n    return 3\n')
    assert _reach(tmp_path, 'a', 'go').digest() != before


# --- constructs the walk cannot read name by name: each one moves the key or refuses ------------------------------

PROBES = {
    'decorator_registry': {
        'entry.py': "import lib\ndef go(k):\n    return lib.REG[k]()\n",
        'lib.py': "REG = {}\ndef reg(f):\n    REG[f.__name__] = f\n    return f\n@reg\ndef target():\n    return 1\n",
    },
    'sys_modules_getattr': {
        'entry.py': "import sys\nimport lib\ndef go(k):\n    return lib.dispatch(k)\n",
        'lib.py': "import sys\ndef dispatch(k):\n    return getattr(sys.modules[__name__], 'do_' + k)()\n"
                  "def do_target():\n    return 1\n",
    },
    'module_dict': {
        'entry.py': "import lib\ndef go(k):\n    return lib.__dict__['do_' + k]()\n",
        'lib.py': "def do_target():\n    return 1\n",
    },
    'eval_string': {
        'entry.py': "import lib\ndef go():\n    return lib.run()\n",
        'lib.py': "def run():\n    return eval('target()')\ndef target():\n    return 1\n",
    },
    'self_relaunch_main': {
        'entry.py': "import lib\ndef go():\n    return lib.spawn()\n",
        'lib.py': "import subprocess, sys\ndef spawn():\n    subprocess.run([sys.executable, __file__])\n"
                  "def target():\n    return 1\nif __name__ == '__main__':\n    target()\n",
    },
    'locals_by_computed_name': {
        'entry.py': "import lib\ndef go(k):\n    return lib.pick(k)\n",
        'lib.py': "def pick(k):\n    return globals()['do_' + k]()\ndef do_target():\n    return 1\n",
    },
    'partial_attr': {
        'entry.py': "import functools, lib\ndef go():\n    return functools.partial(lib.target)()\n",
        'lib.py': "def target():\n    return 1\n",
    },
    'instance_method': {
        'entry.py': "from lib import make\ndef go():\n    return make().m()\n",
        'lib.py': "import other\nclass C:\n    def m(self):\n        return other.target()\ndef make():\n    return C()\n",
        'other.py': "def target():\n    return 1\n",
    },
    'editor_code_string_no_import': {
        'entry.py': "import lib\ndef go(ops):\n    return ops.py('lib.target()')\n",
        'lib.py': "def target():\n    return 1\n",
    },
    'ifexp_of_two_scripts': {
        'entry.py': "def go(ops, k):\n    s = 'a.py' if k else 'b.py'\n    return ops.run_file(s)\n",
        'a.py': "x = 0\n",
        'b.py': "def target():\n    return 1\ntarget()\n",
    },
    'forwarded_launcher': {
        'entry.py': "import lib\ndef go(ops):\n    return lib.launch(ops, 'tool.py')\n",
        'lib.py': "def launch(ops, script):\n    return ops.run_file(script)\n",
        'tool.py': "def target():\n    return 1\ntarget()\n",
    },
}


def _probe_digest(root, files):
    root.mkdir(exist_ok=True)
    for n, text in files.items():
        _write(root, n, text)
    return cr.Reach(str(root)).add('entry', 'go').digest()


@pytest.mark.parametrize('case', sorted(PROBES))
def test_an_edit_of_the_function_a_dynamic_construct_runs_moves_the_digest(tmp_path, case):
    before = _probe_digest(tmp_path / 'a', PROBES[case])
    after = _probe_digest(tmp_path / 'b', {n: t.replace('return 1', 'return 2') for n, t in PROBES[case].items()})
    assert before != after


@pytest.mark.parametrize('files', [
    {'entry.py': "import os\ndef go(ops):\n    return ops.run_file(os.path.join('x', 'tool' + '.py'))\n",
     'tool.py': "def target():\n    return 1\n"},                                   # a script path built at run time
    {'entry.py': "def go(ops, name):\n    return ops.run_file(name)\n"},             # a launcher whose callers ...
    {'entry.py': "import subprocess, sys\ndef go(p):\n    return subprocess.run([sys.executable, p + 'x'])\n"},
    {'entry.py': "import sys\ndef go():\n    return ok(sys.argv)\ndef ok(s):\n    return s\nRUN = 'missing.py'\n"},
    {'entry.py': "from . import lib\ndef go():\n    return lib.f()\n"},                # a relative import
    {'entry.py': "import no_such_local_module_xyz\ndef go():\n    return 1\n"},       # an import of nothing found
    {'entry.py': "import lib\ndef go(ops):\n    return lib.later(ops.run_file)\n",   # a launcher passed as a value
     'lib.py': "def later(f):\n    return f('tool.py')\n", 'tool.py': "X = 1\n"},
    {'entry.py': "S = 'a.py'\ndef go(ops, names):\n    for S in names:\n        ops.run_file(S)\n",  # loop rebinds
     'a.py': "x = 0\n", 'b.py': "def target():\n    return 1\ntarget()\n"},
    {'entry.py': "S = 'a.py'\ndef go(ops, pair):\n    _, S = pair\n    return ops.run_file(S)\n",   # unpacking
     'a.py': "x = 0\n"},
    {'entry.py': "def go(ops, k):\n    s = 'a.py' if k else k + '.py'\n    return ops.run_file(s)\n",  # one branch
     'a.py': "x = 0\n"},
    {'entry.py': "S = 'a.py'\ndef go(ops):\n    return [ops.run_file(S) for S in ops.names]\n",     # comprehension
     'a.py': "x = 0\n"},
    {'entry.py': "def go(ops, m):\n    return ops.py('%s.target()' % m)\n",          # a module-name slot
     'lib.py': "def target():\n    return 1\n"},
    {'entry.py': "def go(ops, m):\n    code = '{}.target()'.format(m)\n    return ops.py(code)\n",
     'lib.py': "def target():\n    return 1\n"},
    {'entry.py': "def go(ops, m):\n    return ops.execute_python(f'{m}.target()')\n",
     'lib.py': "def target():\n    return 1\n"},
])
def test_what_the_source_cannot_say_refuses_rather_than_skips(tmp_path, files):
    for n, text in files.items():
        _write(tmp_path, n, text)
    with pytest.raises(cr.Unfollowable):
        cr.Reach(str(tmp_path)).add('entry', 'go')


@pytest.mark.parametrize('code', ["'unreal.load_asset(%r)' % p", "'%s.get_world()' % SUBSYSTEM",
                                  "'{}.get_world()'.format(SUBSYSTEM)"])
def test_editor_code_interpolating_data_or_spelled_out_text_is_followed(tmp_path, code):
    _write(tmp_path, 'entry.py', "SUBSYSTEM = 'unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem)'\n"
                                 "def go(ops, p):\n    return ops.py(%s)\n" % code)
    assert cr.Reach(str(tmp_path)).add('entry', 'go').digest()


def test_code_the_walk_cannot_follow_makes_the_stage_run_on_every_resume(tmp_path, monkeypatch, capsys):
    """Unfollowable is not a failure: the retarget's inputs become a token no record carries, so through
    stage_runner the stage runs, its record is done, and the next resume runs it again rather than keeping it."""
    import stage_runner as sr
    scripts = tmp_path / 'Scripts'
    scripts.mkdir()
    _write(scripts, 'mocap_intake.py', "def retarget(ops):\n    return ops.run_file(ops.script_name)\n")
    repo = tmp_path / 'repo'
    (repo / 'HeroProfiles').mkdir(parents=True)
    monkeypatch.setattr(mi, 'SCRIPTS', str(scripts))
    monkeypatch.setattr(mi.mr, 'REPO', str(repo))
    monkeypatch.setattr(mi, 'CARRY', str(tmp_path / 'carry.json'))
    ran = []
    stage = sr.Stage('retarget', lambda ctx, records: ran.append(1) or {'ok': True}, inputs=mi._retarget_inputs)
    ctx = {'batch': 'B1', 'revision': 1, 'bodies': [], 'out_root': str(tmp_path), 'tests_root': str(tmp_path)}
    ledger = str(tmp_path / 'record.json')
    sr.run([stage], ctx, ledger, resume=True, log=lambda *a: None)
    assert ran == [1] and sr.load(ledger)['retarget']['status'] == sr.DONE
    assert 'retarget' in sr.stale_stages([stage], ctx, sr.load(ledger))
    sr.run([stage], ctx, ledger, resume=True, log=lambda *a: None)
    assert ran == [1, 1] and sr.load(ledger)['retarget']['status'] == sr.DONE
    assert 'cannot be read definition by definition' in capsys.readouterr().out


@pytest.mark.parametrize('after, moves', [
    ("def spare(a, mesh=None, hair=False, exclude=()):\n    return 2\n", False),   # new keyword defaults (2f079a7)
    ("def spare(b, mesh=None):\n    return 2\n", False),                          # a renamed parameter
    ("def spare(a, mesh=make(2)):\n    return 2\n", True),                       # a default that runs code
    ("def spare(a, mesh=None) -> make(1):\n    return 2\n", True),               # an annotation that runs code
])
def test_an_unreached_functions_signature_moves_the_digest_only_when_it_runs_code(tmp_path, after, moves):
    """Reaching lib.used runs lib's module body; of the unreached lib.spare that body holds only what `def`
    evaluates at import and can do something: defaults and annotations that are not literals, by their source."""
    lib = "def make(n):\n    return n\n\ndef used():\n    return 1\n\n%s"
    _write(tmp_path, 'entry.py', 'import lib\n\ndef go():\n    return lib.used()\n')
    _write(tmp_path, 'lib.py', lib % "def spare(a, mesh=None):\n    return 2\n")
    before = cr.Reach(str(tmp_path)).add('entry', 'go').digest()
    _write(tmp_path, 'lib.py', lib % after)
    assert (cr.Reach(str(tmp_path)).add('entry', 'go').digest() != before) is moves


def test_a_changed_default_that_runs_code_moves_the_digest(tmp_path):
    lib = "def make(n):\n    return n\n\ndef used():\n    return 1\n\ndef spare(a, mesh=make(%d)):\n    return 2\n"
    _write(tmp_path, 'entry.py', 'import lib\n\ndef go():\n    return lib.used()\n')
    _write(tmp_path, 'lib.py', lib % 1)
    before = cr.Reach(str(tmp_path)).add('entry', 'go').digest()
    _write(tmp_path, 'lib.py', lib % 2)
    assert cr.Reach(str(tmp_path)).add('entry', 'go').digest() != before


def test_a_file_the_code_reads_or_runs_elsewhere_is_hashed_whole(tmp_path):
    (tmp_path / 'blender').mkdir()
    _write(tmp_path, 'entry.py', "import json\nSPEC = 'table.json'\nRUN = 'side.py'\ndef go():\n    return 1\n")
    _write(tmp_path, 'table.json', '{"a": 1}')
    _write(tmp_path / 'blender', 'side.py', 'X = 1\n')
    before = cr.Reach(str(tmp_path)).add('entry', 'go').digest()
    assert {'file:table.json', 'file:blender/side.py'} <= set(before)
    _write(tmp_path, 'table.json', '{"a": 2}')
    assert cr.Reach(str(tmp_path)).add('entry', 'go').digest() != before


# --- the retarget's real code -------------------------------------------------------------------------------------

@pytest.fixture(scope='module')
def retarget():
    return cr.Reach(HERE).add(*mi.RETARGET_ENTRY)


def test_the_retarget_reaches_its_runner_its_editor_files_and_its_hero(retarget):
    files = set(retarget.digest())
    assert {'mocap_intake.py', 'mocap_retarget_run.py', 'mocap_retarget.py', 'mocap_pivot.py', 'mocap_stance.py',
            'mocap_reach.py', 'knee_hitch.py', 'twist_helpers.py', 'hero_kinds.py', 'hero_onboard_editor.py',
            'dyn_hero.py', 'mocap_import.py', 'mocap_evaluate_run.py'} <= files
    assert 'os.py' not in files and 'json.py' not in files         # only Scripts/ files
    assert retarget.reached['mocap_retarget_run'] >= {'run', '_run', cr.MODULE}
    assert 'editor_set_rotations' in retarget.reached['mocap_retarget']    # dispatched by the editor-side body


def test_the_retarget_does_not_reach_the_dense_hair_rules(retarget):
    """3e4b6dd changed dyn_dense.py's constants and staled the retarget for both clips: the file closure reached it
    through hero_onboard_core.physics_mismatch -> hit_reaction_core -> collider_autofit._dense_why, none of which the
    retarget calls. The hair solver's own modules are not on its path either."""
    files = set(retarget.digest())
    assert not files & {'dyn_dense.py', 'dyn_gate.py', 'dynamics_rig.py', 'strap_cloth.py', 'cloth_belt.py',
                        'garment_hem.py', 'mocap_review_dynamics.py'}
    assert '_dense_why' not in retarget.reached.get('collider_autofit', set())
    assert 'physics_mismatch' not in retarget.reached.get('hero_onboard_core', set())


_DYNAMIC_NAMES = {'eval', 'exec', 'compile', 'globals', 'locals', 'vars', '__import__', '__file__'}
_DYNAMIC_ATTRS = {'__dict__', '__file__', 'run_file', 'import_module', 'run_path', 'run_module', 'load_source',
                  'spec_from_file_location', 'SourceFileLoader'}
_PROCESS = {'run', 'call', 'check_call', 'check_output', 'Popen', 'system', 'popen', 'startfile'}


def _dynamic_constructs(reach):
    """{(module, line): construct} for every construct in the reached code whose target is not a plain name:
    found by this scanner, written apart from code_reach's walk."""
    out = {}
    for mod, names in reach.reached.items():
        m = reach.module(mod)
        if m is None:
            continue
        aliases = dict(m.aliases)
        for name in names:
            for top in m.nodes(name):
                for n in ast.walk(top):
                    if isinstance(n, ast.Import):
                        aliases.update({a.asname or a.name.split('.')[0]: a.name.split('.')[0] for a in n.names})
                    if isinstance(n, ast.Name) and n.id in _DYNAMIC_NAMES:
                        out[(mod, n.lineno)] = n.id
                    elif isinstance(n, ast.Attribute) and (n.attr in _DYNAMIC_ATTRS or (
                            n.attr == 'modules' and isinstance(n.value, ast.Name) and n.value.id == 'sys')):
                        out[(mod, n.lineno)] = n.attr
                    elif isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute) and \
                            isinstance(n.func.value, ast.Name) and n.func.attr in _PROCESS and \
                            aliases.get(n.func.value.id) in ('subprocess', 'os', 'quiet_subprocess'):
                        out[(mod, n.lineno)] = 'process'
                    elif isinstance(n, ast.ImportFrom) and (n.level or any(a.name == '*' for a in n.names)):
                        out[(mod, n.lineno)] = 'import'
    return out


def test_every_dynamic_construct_on_the_retarget_path_is_handled(retarget):
    """The guard for the next construct: a scanner of its own finds each eval/exec, globals/locals/vars, __file__,
    __dict__, sys.modules, dynamic import, script launch and relative or star import in what the retarget reaches,
    and code_reach must have met it (an event says what it did: folder lookup, read by key, the whole module, the
    script launched). One it walked past fails here; add a rule to code_reach, never an exception here."""
    met = {(mod, line) for mod, line, _ in retarget.events}
    missed = {k: v for k, v in _dynamic_constructs(retarget).items() if k not in met}
    assert not missed, 'constructs code_reach did not handle: %s' % sorted(missed.items())


def test_the_retarget_hashes_the_behaviour_library_it_reads(retarget):
    """mocap_retarget.strap_clearance -> dyn_analyze.collider_clearance -> dyn_behaviours.load reads it."""
    assert 'file:dynamics_behaviours.json' in retarget.digest()


# --- the profile: what the retarget reads -------------------------------------------------------------------------

def _key_reads(reach):
    """{(module, definition, line): key} for every x['key'] / x.get('key') / x.pop('key') in the reached code."""
    out = {}
    for mod, names in reach.reached.items():
        m = reach.module(mod)
        if m is None:
            continue
        for name in names:
            for top in (m.body if name == cr.MODULE else m.defs[name]):
                for n in ast.walk(top):
                    key = None
                    if isinstance(n, ast.Subscript) and isinstance(n.slice, ast.Constant):
                        key = n.slice.value
                    elif isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute) and \
                            n.func.attr in ('get', 'pop', 'setdefault') and n.args and isinstance(n.args[0], ast.Constant):
                        key = n.args[0].value
                    if isinstance(key, str):
                        out[(mod, name, n.lineno)] = key
    return out


def _profiles():
    return sorted(f for f in os.listdir(PROFILES) if f.endswith('.json'))


@pytest.mark.parametrize('name', _profiles())
def test_every_profile_key_the_retarget_reads_is_hashed(retarget, name):
    """An AST walk of the reached code for key reads: each one that names a profile section (or a field of a
    FIELD_SECTION) must be in profile_reads, or a change to it would not make the stage stale."""
    with open(os.path.join(PROFILES, name), encoding='utf-8-sig') as fh:
        doc = json.load(fh)
    kept = mi.profile_reads(doc, retarget.strings())
    for where, key in _key_reads(retarget).items():
        if key in doc:
            assert key in kept, '%s reads profile section %r, which the retarget key does not hash' % (where, key)
        for sec in mi.FIELD_SECTIONS:
            if isinstance(doc.get(sec), dict) and key in doc[sec]:
                assert key in kept.get(sec, {}), '%s reads %s.%s, which is not hashed' % (where, sec, key)


# Each reached definition that names a FIELD_SECTION, reviewed to read it field by field (by name), never whole
# (iterated, serialised and read back, walked for strings): a new one fails here until it is reviewed. A section read
# whole must leave FIELD_SECTIONS. pivot_write passes colliders whole into leg_plan's inputs and its optional legs
# record; leg_plan reads colliders.fitted (mocap_stance.leg_radii) and nothing else of it.
FIELD_SECTION_SITES = {
    ('dyn_analyze', 'collider_clearance'), ('mocap_intake', cr.MODULE), ('mocap_retarget', '_arm_swing'),
    ('mocap_retarget', '_body_only'), ('mocap_retarget', 'arm_body_clearance'),
    # #120: the body the free arms clear (colliders.body_shapes, body_missing, body_segments, body_empty, body_fit),
    # each named as a literal, so profile_reads hashes it
    ('mocap_retarget', 'arm_body_problems'), ('mocap_retarget', 'arm_body_shapes'), ('mocap_retarget', 'arm_body_view'), ('mocap_retarget', 'arm_pose_measure'),
    ('mocap_retarget', 'arm_rest_pose'), ('mocap_retarget', 'clearance_bones'), ('mocap_retarget', 'free_arm_align'),
    ('mocap_retarget', 'free_arm_ease'), ('mocap_retarget', 'free_elbow_guard'), ('mocap_retarget', 'swing_capsules'),
    ('mocap_retarget', 'torso_profile'), ('mocap_retarget_run', 'free_arm_check'), ('mocap_retarget_run', 'pivot_write'),
    ('mocap_stance', 'leg_radii'), ('twist_helpers', cr.MODULE)}


def test_every_reached_reader_of_a_field_section_has_been_reviewed(retarget):
    seen = set()
    for mod, names in retarget.reached.items():
        m = retarget.module(mod)
        if m is None:
            continue
        for name in names:
            for top in (m.body if name == cr.MODULE else m.defs[name]):
                if any(isinstance(n, ast.Constant) and n.value in mi.FIELD_SECTIONS for n in ast.walk(top)):
                    seen.add((mod, name))
    assert seen <= FIELD_SECTION_SITES, 'review these readers of %s, then list them: %s' % (
        mi.FIELD_SECTIONS, sorted(seen - FIELD_SECTION_SITES))


# --- the stage key: hair-only changes leave it, retarget changes move it ------------------------------------------

@pytest.fixture
def world(tmp_path, monkeypatch):
    """A copy of Scripts/ and of ParagonPhase's profile the stage key is read from."""
    scripts = tmp_path / 'Scripts'
    shutil.copytree(HERE, str(scripts), ignore=shutil.ignore_patterns('__pycache__', '.pytest_cache'))
    repo = tmp_path / 'repo'
    (repo / 'HeroProfiles' / 'dynamics').mkdir(parents=True)
    shutil.copyfile(os.path.join(PROFILES, 'ParagonPhase.json'), str(repo / 'HeroProfiles' / 'ParagonPhase.json'))
    monkeypatch.setattr(mi, 'SCRIPTS', str(scripts))
    monkeypatch.setattr(mi.mr, 'REPO', str(repo))
    monkeypatch.setattr(mi, 'CARRY', str(tmp_path / 'carry.json'))
    ctx = {'batch': 'B1', 'revision': 1, 'bodies': ['ParagonPhase'], 'out_root': str(tmp_path),
           'tests_root': str(tmp_path)}
    return {'scripts': scripts, 'profile': repo / 'HeroProfiles' / 'ParagonPhase.json', 'ctx': ctx}


def _edit_profile(path, change):
    with open(str(path), encoding='utf-8-sig') as fh:
        doc = json.load(fh)
    change(doc)
    with open(str(path), 'w', encoding='utf-8') as fh:
        json.dump(doc, fh, indent=1)


def _edit_source(path, old, new):
    with open(str(path), encoding='utf-8') as fh:
        text = fh.read()
    assert old in text
    with open(str(path), 'w', encoding='utf-8') as fh:
        fh.write(text.replace(old, new, 1))


def _hair_links(doc):
    for link in doc['colliders']['chain_links']:
        link['strength_hz'] = link['strength_hz'] + 0.8
        link['damping_ratio'] = 0.5


def test_a_hair_only_change_leaves_the_retarget_key(world):
    """The 3e4b6dd shape: the dense links' strength_hz and damping_ratio in the profile, constants in dyn_dense.py,
    and (beyond it) a dense rule in collider_autofit that the retarget never calls."""
    before = mi._retarget_inputs(world['ctx'])
    _edit_profile(world['profile'], _hair_links)
    _append(world['scripts'], 'dyn_dense.py', '\nLINK_STRENGTH_HZ_TRIED = 1.4\n')
    _edit_source(world['scripts'] / 'collider_autofit.py', 'def _dense_why(spec, behaviour, bones, ref, tails, shapes, roles):\n',
                 'def _dense_why(spec, behaviour, bones, ref, tails, shapes, roles):\n    roles = dict(roles)\n')
    assert mi._retarget_inputs(world['ctx']) == before


@pytest.mark.parametrize('change', ['role', 'twist_helper', 'collider_shape', 'mocap_retarget', 'mocap_retarget_body',
                                    'hero_onboard_editor'])
def test_a_change_the_retarget_reads_moves_the_key(world, change):
    before = mi._retarget_inputs(world['ctx'])
    if change == 'role':
        _edit_profile(world['profile'], lambda d: d['roles'].__setitem__('hand_l', 'hand_l_moved'))
    elif change == 'twist_helper':
        _edit_profile(world['profile'], lambda d: d['twist_helpers'][0].__setitem__('axis_bone', 'lowerarm_r'))
    elif change == 'collider_shape':
        _edit_profile(world['profile'], lambda d: d['colliders']['shapes'][0].__setitem__('radius_cm', 99.0))
    elif change == 'mocap_retarget':
        _edit_source(world['scripts'] / 'mocap_retarget.py', '    col = profile.get(\'colliders\') or {}\n    shapes',
                     '    col = profile.get(\'colliders\') or {}\n    col = dict(col)\n    shapes')
    elif change == 'mocap_retarget_body':
        _append(world['scripts'], 'mocap_retarget.py', '\nNEW_SETTING = 1\n')
    else:
        _append(world['scripts'], 'hero_onboard_editor.py', '\nNEW_SETTING = 1\n')
    assert mi._retarget_inputs(world['ctx']) != before
