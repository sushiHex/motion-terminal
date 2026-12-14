"""The Scripts/ code a stage can run, at the grain of top-level definitions, read from the source (stdlib only).

A file-level import closure over-reaches: these modules import each other lazily inside functions, so following every
import of every file reaches modules no call on the stage's path enters (the retarget reached the dense-hair rules
through hero_onboard_core.physics_mismatch -> hit_reaction_core -> collider_autofit._dense_why, none of them called by
the retarget). Here a reached module contributes only what runs: its module body (every top-level statement that is not
a plain function: of an undecorated function only what `def` evaluates at import, its default values and annotations
that are not literals, each by its exact source (never the def line: a new or renamed parameter of an unreached
function is not its module's), every DECORATED function whole, since a decorator can
register it for a dispatch by key, and every class whole), and the top-level functions that reached code names.
Names are followed through:
  * a name of the module's own top-level function or class;
  * `alias.attr` on a local module imported as `alias` (at module level or in the reached body), `from m import x`,
    and `alias = importlib.import_module('m')` (through importlib.reload too);
  * an `import m` itself (its module body runs);
  * a literal 'name.py' (a file handed to the editor to run as a script: its module body, which dispatches, and its
    `if __name__ == '__main__':` blocks, which an import does not run); a 'name.py' only under a subfolder of Scripts/
    (run by another program, e.g. Blender) is hashed as a whole file, and a 'name.json' beside the scripts is data
    they read (dynamics_behaviours.json), hashed as a whole file.

Fail closed where the source cannot say what is used. These reach the WHOLE module (every definition and its main
blocks): a module alias used other than as `alias.attr` (passed along, getattr), `alias.__dict__` / `alias.__file__`,
`from m import *`, globals()/vars()/locals() used other than by literal key (`_g['ACTION']`, the variables a run_file
caller injects), sys.modules, any other `.__dict__` (the module it is in), eval/exec/compile (the module it is in and
every local module it can name), `__file__` used other than for its folder (os.path.dirname(os.path.abspath(__file__)):
reading or relaunching its own source), a dynamic import whose result is not bound to a name, and a string (code run
elsewhere, e.g. ops.py('lib.target()')) that imports a local module or names one as `module.attr`. A dynamic import,
runpy or spec_from_file_location of a computed name reaches EVERY module.
These RAISE Unfollowable (mocap_intake._retarget_inputs then gives the stage a key no record carries: it runs again
on every resume, never resumes, never fails for it): a relative import, an import of a name that is no Scripts/
file, not the standard library, not installed outside the repo and not EDITOR_ONLY, a literal 'name.py' that is no
file under Scripts/, and a script launch (run_file, or a subprocess that runs Python) whose script path is not spelled
out by literals, os.path calls and names bound to them ONLY by plain `name = value` (a loop, with or unpacking target
is a value the source does not hold), nor a parameter of a launcher whose own callers are checked the same way.
Over-inclusion only costs a re-run; a missed definition would let a resume reuse a stale result.

events: every dynamic construct met in the reached code, with what was done about it (test_retarget_stale walks the
reach with its own scanner and fails on a construct with no event). digest(): {file: {definition: sha256 of its
source}} for everything reached (`<module>` the module body) plus {path: sha256} of the whole files above. Source,
not the AST dump, so the digest does not move with the interpreter version."""
import ast
import hashlib
import importlib.util
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
MODULE = '<module>'
MAIN = '<main>'    # the module's `if __name__ == '__main__':` blocks
ALL = '*'          # a definition name standing for every definition of the module
EDITOR_ONLY = ('unreal',)     # importable only inside the editor, never a Scripts/ file
_SCRIPT_NAME = re.compile(r'^[A-Za-z_]\w*\.py$')
_DATA_NAME = re.compile(r'^[\w.-]+\.json$')
_PY_TOKEN = re.compile(r'[\w./\\-]+\.py\b')
_SCOPE_CALLS = {'globals', 'vars', 'locals'}
_EVAL_CALLS = {'eval', 'exec', 'compile'}
_DYNAMIC_IMPORT = {'__import__', 'import_module'}
_RUN_FILE = {'run_path', 'run_module', 'load_source', 'spec_from_file_location', 'SourceFileLoader'}
_PROCESS_MODULES = {'subprocess', 'os'}
_PROCESS_CALLS = {'run', 'call', 'check_call', 'check_output', 'Popen', 'system', 'popen', 'startfile', 'execv',
                  'execve', 'execvp', 'execl', 'execlp', 'spawnv', 'spawnl', 'spawnvp', 'spawnlp'}
_DIR_OF = {'dirname'}
_ABS_OF = {'abspath', 'realpath', 'normpath'}


class Unfollowable(Exception):
    """The source does not say what code a construct runs, and taking more of it cannot cover it."""


class _Module:
    """One parsed Scripts/ file: its top-level functions, its module body, and its module-level import names."""

    def __init__(self, path):
        with open(path, encoding='utf-8') as fh:
            self.text = fh.read()
        self.tree = ast.parse(self.text, filename=path)
        self.defs = {}                       # name -> [FunctionDef, ...] (a name defined twice keeps both)
        body = []                            # the AST pieces that run at import
        for stmt in self.tree.body:
            if isinstance(stmt, (ast.FunctionDef, ast.AsyncFunctionDef)):
                self.defs.setdefault(stmt.name, []).append(stmt)
                if stmt.decorator_list:
                    body.append(stmt)        # a decorator may register it: reached with the module, whole
                else:
                    # what `def` runs at import: its default values. A literal default runs nothing and nothing
                    # unreached can read it; any other default (a call, a name) is the module body's, by its exact
                    # source, not the def line: a new parameter or a renamed one leaves the body as it was
                    a = stmt.args
                    notes = [x.annotation for x in a.posonlyargs + a.args + a.kwonlyargs + [a.vararg, a.kwarg]
                             if x is not None] + [stmt.returns]           # annotations run at import too
                    body += [d for d in a.defaults + a.kw_defaults + notes
                             if d is not None and not _inert(d) and not _plain_name(d)]
            elif _is_main(stmt):
                self.defs.setdefault(MAIN, []).append(stmt)     # runs only when the file is run as a script
            else:
                body.append(stmt)            # a class runs its body at import and is kept whole
        self.body = body
        self.aliases, self.names = _bindings(_flat(body))
        self.lines = self.text.splitlines()
        self.docstrings = {id(d.body[0].value) for d in ast.walk(self.tree)     # text, never run or sent
                           if isinstance(d, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef))
                           and d.body and isinstance(d.body[0], ast.Expr) and _literal_key(d.body[0].value)}
        self.module_bindings = {}            # name -> _bindings_of at module level, read once
        self.assigned = {}               # module-level name -> [value expressions bound to it]
        for n in _flat(body):
            if isinstance(n, ast.Assign):
                for t in n.targets:
                    if isinstance(t, ast.Name):
                        self.assigned.setdefault(t.id, []).append(n.value)

    def segment(self, name):
        """The source of a definition (decorators included) or of the module body's pieces: a statement by its
        lines, a default value by its exact span."""
        out = []
        for n in self.nodes(name):
            if isinstance(n, ast.expr):
                out.append(self.span(n))
                continue
            first = min([n.lineno] + [x.lineno for x in getattr(n, 'decorator_list', [])])
            out.append('\n'.join(self.lines[first - 1:n.end_lineno]))
        return '\n'.join(out)

    def span(self, n):
        """The exact source of an expression (its column offsets are UTF-8 byte offsets)."""
        rows = [r.encode('utf-8') for r in self.lines[n.lineno - 1:n.end_lineno]]
        if len(rows) == 1:
            return rows[0][n.col_offset:n.end_col_offset].decode('utf-8')
        rows[0], rows[-1] = rows[0][n.col_offset:], rows[-1][:n.end_col_offset]
        return b'\n'.join(rows).decode('utf-8')

    def nodes(self, name):
        return self.body if name == MODULE else self.defs[name]


def _inert(e):
    """A default that runs nothing: a constant, -constant, or a tuple/list/set/dict of them."""
    if isinstance(e, ast.Constant):
        return True
    if isinstance(e, ast.UnaryOp) and isinstance(e.op, (ast.USub, ast.UAdd)):
        return _inert(e.operand)
    if isinstance(e, (ast.Tuple, ast.List, ast.Set)):
        return all(_inert(x) for x in e.elts)
    if isinstance(e, ast.Dict):
        return all(k is not None and _inert(k) for k in e.keys) and all(_inert(v) for v in e.values)
    return False


def _plain_name(e):
    """A builtin type name as an annotation (int, str, ...): evaluating it runs nothing."""
    return isinstance(e, ast.Name) and e.id in ('int', 'float', 'str', 'bool', 'bytes', 'list', 'dict', 'tuple',
                                                'set', 'object')


def _flat(nodes):
    return [n for top in nodes for n in ast.walk(top)]


def _bindings(flat):
    """({alias: module}, {name: (module, attr)}) bound by the imports among `flat` (every node of a scope)."""
    aliases, names = {}, {}
    for n in flat:
        if isinstance(n, ast.Import):
            for a in n.names:
                mod = a.name.split('.')[0]
                aliases[a.asname or mod] = mod
        elif isinstance(n, ast.ImportFrom) and n.module and not n.level:
            for a in n.names:
                if a.name != '*':
                    names[a.asname or a.name] = (n.module.split('.')[0], a.name)
        elif isinstance(n, ast.Assign) and len(n.targets) == 1 and isinstance(n.targets[0], ast.Name) and \
                _bound_import(n.value):
            aliases[n.targets[0].id] = _bound_import(n.value)      # mt = importlib.import_module('mt_drive')
    return aliases, names


def _bound_import(expr):
    """The module of `importlib.import_module('m')` / `__import__('m')`, through importlib.reload(...), else None."""
    while isinstance(expr, ast.Call) and _called(expr) == 'reload' and len(expr.args) == 1:
        expr = expr.args[0]
    if isinstance(expr, ast.Call) and _called(expr) in _DYNAMIC_IMPORT and len(expr.args) == 1 and \
            _literal_key(expr.args[0]):
        return expr.args[0].value.split('.')[0]
    return None


class _Scope:
    """One reached definition (or module body) being read: its nodes, their parents, and the names it binds."""

    def __init__(self, mod, m, name):
        self.mod, self.m, self.name = mod, m, name
        self.flat = _flat(m.nodes(name))
        self.parent = {}
        for n in self.flat:
            for c in ast.iter_child_nodes(n):
                self.parent[id(c)] = n
        local_aliases, local_names = _bindings(self.flat)
        self.aliases = dict(m.aliases, **local_aliases)
        self.names = dict(m.names, **local_names)
        self.local_aliases, self.local_names = local_aliases, local_names

    def up(self, node):
        return self.parent.get(id(node))

    def function_of(self, node):
        p = self.up(node)
        while p is not None and not isinstance(p, (ast.FunctionDef, ast.AsyncFunctionDef, ast.Lambda)):
            p = self.up(p)
        return p

    def where(self, node):
        return 'line %d of %s' % (getattr(node, 'lineno', 0), self.mod)


class Reach:
    def __init__(self, scripts_dir=HERE):
        self.dir = os.path.abspath(scripts_dir)
        self.repo = os.path.dirname(self.dir)
        self._mods = {}
        self._subfiles = None
        self.reached = {}            # module -> set of definition names (MODULE for the body)
        self.why = {}                # (module, definition) -> the (module, definition) that first reached it
        self.whole = {}              # module -> why it was reached whole (the first fail-closed rule that took it)
        self.files = {}              # whole files the reached code runs elsewhere or reads: path under Scripts/ -> why
        self.events = {}             # (module, line, construct) -> what was done
        # (module, or '*' for a method, name) -> 'script' | 'process': calls whose script is checked
        self.launchers = {('*', 'run_file'): ('script', 'path', 0)}
        self._checked = set()
        self.roots = set()

    def module(self, mod):
        """The parsed local module, or None for a module that is not a Scripts/ file (stdlib, unreal, ...)."""
        if mod not in self._mods:
            path = os.path.join(self.dir, mod + '.py')
            self._mods[mod] = _Module(path) if os.path.isfile(path) else None
        return self._mods[mod]

    def _local_modules(self):
        return sorted(f[:-3] for f in os.listdir(self.dir) if _SCRIPT_NAME.match(f))

    # --- the walk ---------------------------------------------------------------------------------------------

    def add(self, mod, name=MODULE):
        """Reach `name` (a definition, MODULE, or ALL) of module `mod`, and everything it reaches; then check every
        script launch in what is reached, until that adds nothing."""
        self.roots.add((mod, name))
        self._walk([(mod, name, None)])
        while True:
            size = (sum(len(v) for v in self.reached.values()), len(self.launchers), len(self.files))
            self._walk(self._launch_targets())
            if (sum(len(v) for v in self.reached.values()), len(self.launchers), len(self.files)) == size:
                break
        rooted = self.roots & set(self.launchers)
        if rooted:      # a root that launches its own argument: its callers are outside what is read
            raise Unfollowable('%s.%s launches a script its caller passes' % sorted(rooted)[0])
        return self

    def _walk(self, todo):
        while todo:
            mod, name, parent = todo.pop()
            m = self.module(mod)
            if m is None:
                continue
            got = self.reached.setdefault(mod, set())
            self.why.setdefault((mod, name), parent)
            if name == ALL:
                todo += [(mod, n, (mod, ALL)) for n in [MODULE] + sorted(m.defs) if n not in got]
                continue
            if name in got:
                continue
            if name != MODULE and name not in m.defs:
                name = MODULE                # a module-level variable or class: the body that binds it
                if name in got:
                    continue
            got.add(name)
            self.why.setdefault((mod, name), parent)
            if name != MODULE and MODULE not in got:
                todo.append((mod, MODULE, (mod, name)))   # a definition's module has run
            todo += [(t[0], t[1], (mod, name)) for t in self._refs(_Scope(mod, m, name))]

    def path(self, mod, name):
        """[(module, definition), ...] from a root to `name` of `mod`: why it is reached."""
        out, at = [], (mod, name)
        while at is not None and len(out) < 100:
            out.append(at)
            at = self.why.get(at)
        return out[::-1]

    def _event(self, s, node, construct, done):
        self.events.setdefault((s.mod, getattr(node, 'lineno', 0), construct), done)

    def _whole(self, mod, why):
        if self.module(mod) is not None:
            self.whole.setdefault(mod, why)
        return mod, ALL

    def _every(self, why):
        return [self._whole(x, why) for x in self._local_modules()]

    def _resolve(self, mod, attr, depth=0):
        """(module, definition) for `mod.attr`, following a re-export (`from x import attr` or `import x as attr`)."""
        m = self.module(mod)
        if m is None or depth > 20:
            return []
        if attr in m.defs:
            return [(mod, attr)]
        if attr in m.names:
            return self._resolve(*m.names[attr], depth=depth + 1) + [(mod, MODULE)]
        if attr in m.aliases:
            return [self._whole(m.aliases[attr], 'module %s re-exported by %s' % (attr, mod)), (mod, MODULE)]
        return [(mod, MODULE)]

    def _import(self, s, node, name):
        """A local module name, or None for one outside Scripts/ that need not be hashed; else Unfollowable."""
        if self.module(name) is not None:
            return name
        if name in sys.stdlib_module_names or name in EDITOR_ONLY:
            return None
        try:
            spec = importlib.util.find_spec(name)
        except (ImportError, ValueError):
            spec = None
        origin = getattr(spec, 'origin', None) if spec else None
        if spec is not None and (origin is None or origin in ('built-in', 'frozen') or
                                 not os.path.abspath(origin).startswith(self.repo + os.sep)):
            return None
        raise Unfollowable('import of %r at %s: not a Scripts/ file, the standard library, an installed package or '
                           'EDITOR_ONLY' % (name, s.where(node)))

    def _script(self, s, node, text):
        """A literal 'name.py': the local module run as a script, or a file under a Scripts/ subfolder, hashed whole."""
        base = os.path.basename(text.replace('\\', '/'))
        if self.module(base[:-3]) is not None:
            return [(base[:-3], MODULE), (base[:-3], MAIN)]
        found = [p for p in self._subfiles_list() if os.path.basename(p) == base]
        if not found:
            raise Unfollowable('script %r named at %s is no file under Scripts/' % (text, s.where(node)))
        for p in found:
            self.files.setdefault(p, 'run elsewhere: named at %s' % s.where(node))
        return []

    def _subfiles_list(self):
        if self._subfiles is None:
            self._subfiles = []
            for root, dirs, files in os.walk(self.dir):
                dirs[:] = sorted(d for d in dirs if d != '__pycache__')
                for f in sorted(files):
                    self._subfiles.append(os.path.relpath(os.path.join(root, f), self.dir).replace('\\', '/'))
        return self._subfiles

    def _refs(self, s):
        """[(module, definition)] that the scope names, by the rules in the module doc."""
        mod, m = s.mod, s.m
        aliases, names = s.aliases, s.names
        out = []
        for n in s.flat:
            if isinstance(n, ast.ImportFrom) and n.level:
                raise Unfollowable('relative import at %s' % s.where(n))
            if isinstance(n, ast.Import):
                out += [(x, MODULE) for x in (self._import(s, n, a.name.split('.')[0]) for a in n.names) if x]
            elif isinstance(n, ast.ImportFrom) and n.module:
                if self._import(s, n, n.module.split('.')[0]):
                    out.append((n.module.split('.')[0], MODULE))
        out += [(a, MODULE) for a in s.local_aliases.values() if self.module(a) is not None]
        based, bound, keyed = set(), set(), _keyed_scope_reads(s)
        for n in s.flat:
            if isinstance(n, ast.Assign) and _bound_import(n.value):
                call = n.value
                while _called(call) == 'reload':
                    call = call.args[0]
                bound.add(id(call))
                self._event(s, call, _called(call), 'bound: followed as `import %s`' % _bound_import(n.value))
        for n in s.flat:
            if isinstance(n, ast.Attribute) and isinstance(n.value, ast.Name) and n.value.id in aliases:
                based.add(id(n.value))
                target = aliases[n.value.id]
                if n.attr in ('__dict__', '__file__'):
                    self._event(s, n, n.attr, 'whole %s' % target)
                    out.append(self._whole(target, '%s.%s at %s' % (n.value.id, n.attr, s.where(n))))
                elif target == 'sys' and n.attr == 'modules':
                    out += self._sys_modules(s, n)
                else:
                    out += self._resolve(target, n.attr)
            elif isinstance(n, ast.Attribute) and n.attr == '__dict__':
                self._event(s, n, '__dict__', 'whole %s' % mod)
                out.append(self._whole(mod, '.__dict__ at %s' % s.where(n)))
            elif isinstance(n, ast.ImportFrom) and n.module and any(a.name == '*' for a in n.names):
                self._event(s, n, 'import *', 'whole %s' % n.module)
                out.append(self._whole(n.module.split('.')[0], 'star import at %s' % s.where(n)))
            elif isinstance(n, ast.Call) and _called(n) in _DYNAMIC_IMPORT | _RUN_FILE and id(n) not in bound:
                out += self._dynamic_load(s, n)
            elif isinstance(n, ast.Call) and _called(n) in _EDITOR_CODE and n.args:
                slot = _module_slot(s, n.args[0])
                if slot:
                    raise Unfollowable('editor code at %s interpolates %r where a module name can stand'
                                       % (s.where(n), slot))
                self._event(s, n, 'editor code', 'no module slot')
            elif isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id in _EVAL_CALLS:
                self._event(s, n, n.func.id, 'whole %s and every local module it names' % mod)
                why = '%s at %s' % (n.func.id, s.where(n))
                out.append(self._whole(mod, why))
                out += [self._whole(a, why) for a in set(aliases.values()) | {t[0] for t in names.values()}
                        if self.module(a) is not None]
            elif isinstance(n, ast.Name) and n.id == '__file__':
                if _folder_only(s, n):
                    self._event(s, n, '__file__', 'folder lookup')
                else:
                    self._event(s, n, '__file__', 'whole %s' % mod)
                    out.append(self._whole(mod, '__file__ at %s' % s.where(n)))
            elif _literal_key(n) and id(n) not in m.docstrings:
                if _SCRIPT_NAME.match(n.value):
                    out += self._script(s, n, n.value)
                elif _DATA_NAME.match(n.value) and os.path.isfile(os.path.join(self.dir, n.value)):
                    self.files.setdefault(n.value, 'read: named at %s' % s.where(n))
                else:
                    code = _code_imports(n.value)
                    why = 'code string at %s' % s.where(n)
                    if code == [ALL]:
                        self._event(s, n, 'code string', 'every module')
                        out += self._every(why)
                    elif any(self.module(x) is not None for x in code):
                        self._event(s, n, 'code string', 'whole %s' % code)
                        out += [self._whole(x, why) for x in code if self.module(x) is not None]
                    # code run elsewhere may call a module already imported there: `lib.target()`
                    used = sorted({x for x in _MODULE_USE.findall(n.value) if self.module(x) is not None})
                    if used:
                        self._event(s, n, 'code string', 'whole %s (named as module.attr)' % used)
                        out += [self._whole(x, why) for x in used]
        for n in s.flat:
            if isinstance(n, ast.Name) and isinstance(n.ctx, ast.Load) and id(n) not in based:
                if n.id in _SCOPE_CALLS:
                    if id(n) in keyed:
                        self._event(s, n, n.id, 'read by literal key')
                    else:
                        self._event(s, n, n.id, 'whole %s' % mod)
                        out.append(self._whole(mod, '%s() at %s' % (n.id, s.where(n))))
                elif n.id in aliases:
                    if self.module(aliases[n.id]) is not None:
                        self._event(s, n, 'module value', 'whole %s' % aliases[n.id])
                    out.append(self._whole(aliases[n.id], 'module %s used whole at %s' % (n.id, s.where(n))))
                elif n.id in names:
                    out += self._resolve(*names[n.id])
                elif n.id in m.defs:
                    out.append((mod, n.id))
        return out

    def _sys_modules(self, s, n):
        p = s.up(n)
        why = 'sys.modules at %s' % s.where(n)
        if isinstance(p, ast.Subscript) and p.value is n:
            key = p.slice
            if _literal_key(key):
                self._event(s, n, 'sys.modules', 'whole %s' % key.value)
                return [self._whole(key.value.split('.')[0], why)]
            if isinstance(key, ast.Name) and key.id == '__name__':
                self._event(s, n, 'sys.modules', 'whole %s' % s.mod)
                return [self._whole(s.mod, why)]
        self._event(s, n, 'sys.modules', 'every module')
        return self._every(why)

    def _dynamic_load(self, s, n):
        arg = n.args[0] if n.args else None
        why = '%s at %s' % (_called(n), s.where(n))
        if _literal_key(arg):
            if _called(n) in _DYNAMIC_IMPORT:
                self._event(s, n, _called(n), 'whole %s' % arg.value)
                return [self._whole(arg.value.split('.')[0], why)]
            base = os.path.basename(arg.value.replace('\\', '/'))
            self._event(s, n, _called(n), 'whole %s' % base)
            return [self._whole(base[:-3] if base.endswith('.py') else base.split('.')[0], why)]
        self._event(s, n, _called(n), 'every module')
        return self._every(why)

    # --- script launches ----------------------------------------------------------------------------------------

    def _launch_targets(self):
        """Check every launch call in the reached code (once each); return what the scripts they run reach."""
        out = []
        for mod, names in sorted(self.reached.items()):
            m = self.module(mod)
            if m is None:
                continue
            for name in sorted(names):
                if (mod, name, len(self.launchers)) in self._checked:
                    continue
                self._checked.add((mod, name, len(self.launchers)))
                s = _Scope(mod, m, name)
                for n in s.flat:
                    if isinstance(n, ast.Call):
                        kind = self._launch_kind(s, n)
                        if kind:
                            out += [(t[0], t[1], (mod, name)) for t in self._check_launch(s, n, kind)]
                    elif isinstance(n, (ast.Name, ast.Attribute)) and isinstance(n.ctx, ast.Load):
                        call = s.up(n)
                        if not (isinstance(call, ast.Call) and call.func is n) and \
                                self._launch_kind(s, ast.Call(func=n, args=[], keywords=[])):
                            raise Unfollowable('the launcher %s is passed as a value at %s: its calls are not seen'
                                               % (ast.unparse(n), s.where(n)))
        return out

    def _launch_kind(self, s, call):
        """(kind, parameter name, position) of a launch call: kind 'process' (that argument a command) or 'script'
        (a script path); None: not a launch."""
        f = call.func
        process = ('process', 'args', 0)
        if isinstance(f, ast.Attribute):
            if isinstance(f.value, ast.Name) and f.value.id in s.aliases:
                target = s.aliases[f.value.id]
                if target in _PROCESS_MODULES and f.attr in _PROCESS_CALLS:
                    return process
                if (target, f.attr) in self.launchers:
                    return self.launchers[(target, f.attr)]
            return self.launchers.get(('*', f.attr))
        if isinstance(f, ast.Name):
            if f.id in s.names:
                src = s.names[f.id]
                if src[0] in _PROCESS_MODULES and src[1] in _PROCESS_CALLS:
                    return process
                if src in self.launchers:
                    return self.launchers[src]
            return self.launchers.get((s.mod, f.id))
        return None

    def _check_launch(self, s, call, kind):
        """What the script a launch call runs reaches; Unfollowable when the source does not say which script."""
        what, param, index = kind
        arg = next((k.value for k in call.keywords if k.arg == param), None)
        if arg is None and len(call.args) > index and not any(isinstance(a, ast.Starred) for a in call.args[:index + 1]):
            arg = call.args[index]
        if arg is None:
            raise Unfollowable('a launch at %s whose script (%s) is not passed plainly' % (s.where(call), param))
        if what == 'process':
            return self._command(s, call, arg, 0)
        return self._script_expr(s, call, arg, 0)

    def _forwarded(self, s, call, name, process):
        """A parameter of the enclosing function: that function becomes a launcher, its callers checked alike."""
        fn = s.function_of(call)
        while fn is not None:          # the innermost function binding the name; a lambda's caller is not known
            params = [a.arg for a in fn.args.posonlyargs + fn.args.args + fn.args.kwonlyargs]
            if fn.args.vararg:
                params.append(fn.args.vararg.arg)
            if name in params:
                break
            if any(_bindings_of(fn, name)):
                return False           # bound inside before any parameter: _bound_values reads it
            fn = s.function_of(fn)
        if fn is None or isinstance(fn, ast.Lambda):
            return False
        if any(_bindings_of(fn, name)):
            raise Unfollowable('%s, a parameter the launch at %s runs, is also rebound in %s'
                               % (name, s.where(call), getattr(fn, 'name', 'a lambda')))
        top = s.name not in (MODULE, MAIN) and fn in s.m.defs.get(s.name, [])
        key = (s.mod, fn.name) if top else ('*', fn.name)
        positional = [a.arg for a in fn.args.posonlyargs + fn.args.args]
        index = positional.index(name) if name in positional else 10 ** 6
        if not top and positional[:1] == ['self'] and name in positional:
            index -= 1                 # a method: called on an instance, `self` is not passed
        if fn.args.vararg and fn.args.vararg.arg == name:
            raise Unfollowable('a launch at %s runs *%s: which argument is the script is not known'
                               % (s.where(call), name))
        new = ('process' if process else 'script', name, index)
        if self.launchers.setdefault(key, new) != new:
            raise Unfollowable('%s.%s launches through two different parameters' % key)
        self._event(s, call, 'launch', 'forwarded: callers of %s.%s checked' % key)
        return True

    def _bound_values(self, s, call, name, m=None):
        """The expressions `name` is bound to by plain `name = value` in the innermost enclosing function that binds
        it, else at module level (of `m`, default the scope's module). Unfollowable when it is also bound any other
        way there (a loop or with target, unpacking, +=, :=, except/import as): its value is not in the source."""
        m = m or s.m
        fn = s.function_of(call) if m is s.m else None
        while fn is not None:
            a = fn.args
            if name in [x.arg for x in a.posonlyargs + a.args + a.kwonlyargs + [a.vararg, a.kwarg] if x]:
                raise Unfollowable('%s, which the launch at %s runs, is a parameter whose callers are not seen'
                                   % (name, s.where(call)))
            vals, other = _bindings_of(fn, name)
            if vals or other:
                break
            fn = s.function_of(fn)
        if fn is None:
            if name not in m.module_bindings:
                m.module_bindings[name] = _bindings_of(m.tree, name, module_level=True)
            vals, other = m.module_bindings[name]
        if other:
            raise Unfollowable('%s, which the launch at %s runs, is bound other than by `%s = ...` (line %d)'
                               % (name, s.where(call), name, other[0]))
        return vals

    def _script_expr(self, s, call, expr, depth):
        """What the script a launch runs reaches: `expr` read as a path whose last part names the script."""
        names = self._script_names(s, call, expr, depth)
        out = []
        for base in sorted(names):
            if base == 'SELF':
                self._event(s, call, 'launch', 'relaunch of %s' % s.mod)
                out.append(self._whole(s.mod, 'relaunch at %s' % s.where(call)))
            elif base != 'FORWARDED':
                self._event(s, call, 'launch', 'script %s' % base)
                out += self._script(s, call, base)
        return out

    def _script_names(self, s, call, expr, depth, m=None):
        """{script basename, 'SELF' (__file__), 'FORWARDED' (a launcher parameter)}: what a path expression can name.
        Only literals, names bound to them, os.path.join / abspath / normpath / realpath, str(), .replace(...),
        `a + 'x.py'` and `a if c else b` are read; anything else, or a path naming no script, is Unfollowable."""
        def bad(why):
            return Unfollowable('the script run at %s: %s' % (s.where(call), why))
        if depth > 8:
            raise bad('not followed')
        if _literal_key(expr):
            base = os.path.basename(expr.value.replace('\\', '/'))
            if not _SCRIPT_NAME.match(base):
                raise bad('%r names no script' % expr.value)
            return {base}
        if isinstance(expr, ast.Name):
            if expr.id == '__file__':
                return {'SELF'}
            if m is None and self._forwarded(s, call, expr.id, False):
                return {'FORWARDED'}
            vals = self._bound_values(s, call, expr.id, m)
            if not vals:
                raise bad('%s is bound to no value in the source' % expr.id)
            return set().union(*(self._script_names(s, call, v, depth + 1, m) for v in vals))
        if isinstance(expr, ast.Attribute) and isinstance(expr.value, ast.Name) and expr.value.id in s.aliases:
            other = self.module(s.aliases[expr.value.id])
            vals = other.assigned.get(expr.attr, []) if other else []
            if not vals:
                raise bad('%s is bound to no value in the source' % ast.unparse(expr))
            return set().union(*(self._script_names(s, call, v, depth + 1, other) for v in vals))
        if isinstance(expr, ast.IfExp):
            return self._script_names(s, call, expr.body, depth + 1, m) | \
                self._script_names(s, call, expr.orelse, depth + 1, m)
        if isinstance(expr, ast.BinOp) and isinstance(expr.op, ast.Add) and _literal_key(expr.right):
            return self._script_names(s, call, expr.right, depth + 1, m)
        if isinstance(expr, ast.Call):
            f = _called(expr)
            if f == 'join' and expr.args and not expr.keywords:
                return self._script_names(s, call, expr.args[-1], depth + 1, m)
            if f in _ABS_OF | {'str'} and len(expr.args) == 1:
                return self._script_names(s, call, expr.args[0], depth + 1, m)
            if f == 'replace' and isinstance(expr.func, ast.Attribute) and all(_literal_key(a) for a in expr.args):
                return self._script_names(s, call, expr.func.value, depth + 1, m)
        raise bad('%s is not a path the source spells out' % ast.unparse(expr))

    def _command(self, s, call, expr, depth):
        if depth > 5:
            raise Unfollowable('command of the launch at %s not followed' % s.where(call))
        if isinstance(expr, (ast.List, ast.Tuple)):
            elts = expr.elts
            if not any(_python_marker(e) for e in elts):
                self._event(s, call, 'launch', 'external program')
                return []
            out = []
            for e in elts:
                if _python_marker(e) and not (_literal_key(e) and e.value.endswith('.py')) and \
                        not (isinstance(e, ast.Name) and e.id == '__file__'):
                    continue
                out += self._script_expr(s, call, e, depth + 1)
            if not out and not any(_literal_key(e) and e.value.endswith('.py') for e in elts):
                if not any(isinstance(e, ast.Name) and e.id == '__file__' for e in elts):
                    raise Unfollowable('a Python run at %s names no script' % s.where(call))
            return out
        if _literal_key(expr):
            if not _python_marker(expr):
                self._event(s, call, 'launch', 'external program')
                return []
            tokens = _PY_TOKEN.findall(expr.value)
            if not tokens:
                raise Unfollowable('a Python run at %s names no script' % s.where(call))
            self._event(s, call, 'launch', 'script %s' % tokens[0])
            return [t for tok in tokens for t in self._script(s, expr, os.path.basename(tok.replace('\\', '/')))]
        if isinstance(expr, ast.Name):
            if self._forwarded(s, call, expr.id, True):
                return []
            vals = self._bound_values(s, call, expr.id)
            if vals:
                return [t for v in vals for t in self._command(s, call, v, depth + 1)]
        raise Unfollowable('the command run at %s is not a literal list, a name bound to one, or a launcher '
                           'parameter' % s.where(call))

    # --- results ------------------------------------------------------------------------------------------------

    def digest(self):
        out = {mod + '.py': {name: hashlib.sha256(self.module(mod).segment(name).encode('utf-8')).hexdigest()
                             for name in sorted(names)}
               for mod, names in sorted(self.reached.items()) if self.module(mod) is not None}
        for rel in sorted(self.files):
            with open(os.path.join(self.dir, *rel.split('/')), 'rb') as fh:
                out['file:' + rel] = hashlib.sha256(fh.read()).hexdigest()
        return out

    def strings(self):
        """Every string constant in the reached code (what a key read on a document can name)."""
        out = set()
        for mod, names in self.reached.items():
            m = self.module(mod)
            if m is not None:
                for name in names:
                    out.update(n.value for n in _flat(m.nodes(name)) if _literal_key(n))
        return out


_EDITOR_CODE = {'py', 'execute_python'}
_PCT_SLOT = re.compile(r'(?<!%)%(?:\([^)]*\))?[-#0 +]*\d*(?:\.\d+)?[a-zA-Z](\.[A-Za-z_]\w*)')
_BRACE_SLOT = re.compile(r'\{[^{}]*\}(\.[A-Za-z_]\w*)')
# every %-placeholder (%% skipped), its (key) and the `.name` right after it, if any
_PCT_ANY = re.compile(r'%(?:%|(?:\(([^)]*)\))?[-#0 +]*(?:\d+|\*)?(?:\.(?:\d+|\*))?[a-zA-Z](\.[A-Za-z_]\w*)?)')
_BRACE_ANY = re.compile(r'(?<!\{)\{([^{}]*)\}(?!\})(\.[A-Za-z_]\w*)?')


def _spelled(s, expr, depth=0):
    """Whether an interpolated value is text the source spells out: a literal, or a name (here or `alias.NAME` in a
    local module) bound only by plain assignment to such text. Its own module names are then literals the walk
    reads (the `module.attr` rule)."""
    if depth > 5:
        return False
    if _literal_key(expr):
        return True
    if isinstance(expr, ast.Name):
        fn = s.function_of(expr)
        vals, other = _bindings_of(fn if fn is not None else s.m.tree, expr.id, module_level=fn is None)
        if not vals and fn is not None:
            vals, other = _bindings_of(s.m.tree, expr.id, module_level=True)
        return bool(vals) and not other and all(_spelled(s, v, depth + 1) for v in vals)
    if isinstance(expr, ast.BinOp) and isinstance(expr.op, (ast.Add, ast.Mod)):
        return _spelled(s, expr.left, depth + 1) and _spelled(s, expr.right, depth + 1)
    if isinstance(expr, ast.Tuple):
        return all(_spelled(s, e, depth + 1) for e in expr.elts)
    return False


def _module_slot(s, expr, depth=0):
    """The text after a placeholder where a module name could stand (`'%s.target()' % m`, `'{}.f()'.format(m)`,
    f'{m}.f()') in code sent to the editor, filled by a value the source does not spell out, else None. Followed
    through names bound by plain assignment."""
    if depth > 5:
        return None
    if isinstance(expr, ast.BinOp) and isinstance(expr.op, ast.Mod):
        if _literal_key(expr.left):            # each slot followed by `.name` and the value that fills it
            values = expr.right.elts if isinstance(expr.right, ast.Tuple) else [expr.right]
            slots = [m for m in _PCT_ANY.finditer(expr.left.value) if m.group(0) != '%%']
            for i, m in enumerate(slots):
                if not m.group(2):
                    continue
                if m.group(1) is not None:     # %(key)s from a dict literal
                    d = expr.right
                    v = next((dv for dk, dv in zip(d.keys, d.values) if _literal_key(dk) and dk.value == m.group(1)),
                             None) if isinstance(d, ast.Dict) else None
                else:
                    v = values[i] if i < len(values) else None
                if v is None or not _spelled(s, v):
                    return m.group(2)
            return None
        texts = [x.value for x in ast.walk(expr.left) if _literal_key(x)]
        hits = [h for t in texts for h in _PCT_SLOT.findall(t)]
        if hits and not _spelled(s, expr.right):
            return hits[0]
        return _module_slot(s, expr.left, depth + 1)
    if isinstance(expr, ast.Call) and _called(expr) == 'format' and isinstance(expr.func, ast.Attribute):
        if _literal_key(expr.func.value):
            auto = 0
            for m in _BRACE_ANY.finditer(expr.func.value.value):
                field = m.group(1).split('!')[0].split(':')[0]
                if field == '':
                    v, auto = (expr.args[auto] if auto < len(expr.args) else None), auto + 1
                elif field.isdigit():
                    v = expr.args[int(field)] if int(field) < len(expr.args) else None
                else:
                    v = next((k.value for k in expr.keywords if k.arg == field), None)
                if m.group(2) and (v is None or not _spelled(s, v)):
                    return m.group(2)
            return None
        texts = [x.value for x in ast.walk(expr.func.value) if _literal_key(x)]
        hits = [h for t in texts for h in _BRACE_SLOT.findall(t)]
        filled = list(expr.args) + [k.value for k in expr.keywords]
        return hits[0] if hits and not all(_spelled(s, v) for v in filled) else None
    if isinstance(expr, ast.JoinedStr):
        for a, b in zip(expr.values, expr.values[1:]):
            if isinstance(a, ast.FormattedValue) and _literal_key(b) and re.match(r'\.[A-Za-z_]', b.value) and \
                    not _spelled(s, a.value):
                return b.value
        return None
    if isinstance(expr, ast.BinOp) and isinstance(expr.op, ast.Add):
        return _module_slot(s, expr.left, depth + 1) or _module_slot(s, expr.right, depth + 1)
    if isinstance(expr, ast.Name):
        fn = s.function_of(expr)
        tree = fn if fn is not None else s.m.tree
        for v in _bindings_of(tree, expr.id, module_level=fn is None)[0]:
            hit = _module_slot(s, v, depth + 1)
            if hit:
                return hit
    return None


def _bindings_of(tree, name, module_level=False):
    """([values of plain `name = value`], [lines where `name` is bound any other way]) in `tree`; at module level,
    the bindings inside functions are theirs (a `global name` in one is another way)."""
    vals, other, parent = [], [], {}
    skip = set()
    for n in ast.walk(tree):
        for c in ast.iter_child_nodes(n):
            parent[id(c)] = n
        if module_level and isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef, ast.Lambda)):
            skip |= {id(x) for x in ast.walk(n)} - {id(n)}
            if any(isinstance(x, ast.Global) and name in x.names for x in ast.walk(n)):
                other.append(n.lineno)
    for n in ast.walk(tree):
        if id(n) in skip:
            continue
        if isinstance(n, ast.Name) and n.id == name and isinstance(n.ctx, (ast.Store, ast.Del)):
            p = parent.get(id(n))
            if isinstance(p, ast.Assign) and any(t is n for t in p.targets):
                vals.append(p.value)
            else:
                other.append(n.lineno)
        elif isinstance(n, ast.ExceptHandler) and n.name == name:
            other.append(n.lineno)
        elif isinstance(n, (ast.Import, ast.ImportFrom)) and \
                any((a.asname or a.name.split('.')[0]) == name for a in n.names):
            other.append(n.lineno)
        elif isinstance(n, (ast.Global, ast.Nonlocal)) and name in n.names and not module_level:
            other.append(n.lineno)
    return vals, other


def _python_marker(e):
    """An element of a command that says Python runs: sys.executable, a 'python...' or '*.py' string, __file__."""
    if isinstance(e, ast.Attribute) and e.attr == 'executable':
        return True
    if isinstance(e, ast.Name) and e.id in ('__file__', 'executable'):
        return True
    return _literal_key(e) and ('python' in e.value.lower() or '.py' in e.value)


def _folder_only(s, n):
    """`__file__` used only for its folder: os.path.dirname(__file__) or dirname(abspath(__file__))."""
    p = s.up(n)
    if isinstance(p, ast.Call) and _called(p) in _ABS_OF and len(p.args) == 1 and p.args[0] is n:
        n, p = p, s.up(p)
    return isinstance(p, ast.Call) and _called(p) in _DIR_OF and len(p.args) == 1 and p.args[0] is n


def _literal_key(node):
    return isinstance(node, ast.Constant) and isinstance(node.value, str)


def _keyed_scope_reads(s):
    """ids of the globals()/vars()/locals() Name nodes whose result is only read by literal key: g['X'], g.get('X'),
    g.pop('X'), 'X' in g, directly or through one name bound to it (`_g = globals()` then `_g['X']`). That reads the
    variables a run_file caller injected, not a definition picked by a computed name; any other use is not here."""
    def keyed(expr):
        p = s.up(expr)
        if isinstance(p, ast.Subscript) and p.value is expr:
            return _literal_key(p.slice) and isinstance(p.ctx, ast.Load)
        if isinstance(p, ast.Attribute) and p.value is expr and p.attr in ('get', 'pop'):
            call = s.up(p)
            return isinstance(call, ast.Call) and call.func is p and bool(call.args) and _literal_key(call.args[0])
        if isinstance(p, ast.Compare) and len(p.comparators) == 1 and p.comparators[0] is expr:
            return isinstance(p.ops[0], (ast.In, ast.NotIn)) and _literal_key(p.left)
        return False

    if not any(isinstance(n, ast.Name) and n.id in _SCOPE_CALLS for n in s.flat):
        return set()
    bound_uses = {}
    for n in s.flat:
        if isinstance(n, ast.Name) and isinstance(n.ctx, ast.Load):
            bound_uses.setdefault(n.id, []).append(n)
    out = set()
    for n in s.flat:
        if not (isinstance(n, ast.Name) and n.id in _SCOPE_CALLS):
            continue
        call = s.up(n)
        if not (isinstance(call, ast.Call) and call.func is n and not call.args):
            continue
        if keyed(call):
            out.add(id(n))
            continue
        p = s.up(call)
        if isinstance(p, ast.Assign) and len(p.targets) == 1 and isinstance(p.targets[0], ast.Name):
            if all(keyed(u) for u in bound_uses.get(p.targets[0].id, [])):
                out.add(id(n))
    return out


_CODE_IMPORT = re.compile(r'^\s*(?:import\s+([\w ,.]+)|from\s+(\w+)[\w.]*\s+import\b)', re.M)
_CODE_LOAD = re.compile(r'''(?:import_module|__import__|run_path|load_source)\(\s*(['"]?)(\w*)''')
_MODULE_USE = re.compile(r'(?<![\w.])([A-Za-z_]\w*)\.(?!(?:py|json)\b)[A-Za-z_]')
_CODE_SLOT = re.compile(r'^\s*(?:import|from)\s+(?:%|\{)', re.M)


def _code_imports(text):
    """The modules a string of Python imports (code sent to the editor to run, a template of it, or a fragment of
    one: any line `import x` / `from x import`, and import_module('x') / __import__('x')), with ALL when the module
    is a template slot ('import %s', import_module(name)): it could be any. Prose rarely matches; when it does, it
    only takes more."""
    if 'import' not in text and 'run_path' not in text and 'load_source' not in text:
        return []
    out = set()
    for a, b in _CODE_IMPORT.findall(text):
        out |= {x.strip().split('.')[0].split(' ')[0] for x in (a.split(',') if a else [b]) if x.strip()}
    for quote, name in _CODE_LOAD.findall(text):
        if not quote:
            return [ALL]
        out.add(name)
    if _CODE_SLOT.search(text):
        return [ALL]
    return sorted(out)


def _is_main(stmt):
    """`if __name__ == '__main__':` (either order), also as the first term of an `and`."""
    if not isinstance(stmt, ast.If):
        return False
    test = stmt.test
    terms = test.values if isinstance(test, ast.BoolOp) and isinstance(test.op, ast.And) else [test]
    for t in terms:             # `__name__ == '__main__' and ...` runs only as a script too
        if isinstance(t, ast.Compare) and len(t.ops) == 1 and isinstance(t.ops[0], ast.Eq):
            sides = [t.left] + t.comparators
            if any(isinstance(s, ast.Name) and s.id == '__name__' for s in sides) and \
                    any(isinstance(s, ast.Constant) and s.value == '__main__' for s in sides):
                return True
    return False


def _called(call):
    f = call.func
    return f.id if isinstance(f, ast.Name) else f.attr if isinstance(f, ast.Attribute) else None
