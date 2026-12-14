"""quiet_subprocess: no process this repo starts opens a window, and no new start can bypass it.

A console program started by a process with no console of its own (the editor, pythonw, a detached process) gets a new
console, and with no flag saying otherwise that console has a visible window, which takes the keyboard focus. The
editor scripts' `git check-ignore` did that on every save. The scan below fails on any process start outside
quiet_subprocess, so a new one cannot bring it back.
"""
import ast
import os
import re
import sys

import pytest

import quiet_subprocess as qs

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
HELPER = os.path.join(HERE, 'quiet_subprocess.py')
# Hidden directories (version control, tool state, worktrees) and generated or machine-local trees are not scanned.
SKIP_DIRS = {'Binaries', 'Intermediate', 'Saved', 'DerivedDataCache', 'Content', 'captures', 'node_modules',
             '__pycache__', 'venv'}

# Python that starts a process. `subprocess` itself may be imported by quiet_subprocess alone.
PROCESS_MODULES = {'subprocess', 'multiprocessing', 'pty', 'webbrowser'}
OS_STARTS = re.compile(r'^(system|popen|startfile|spawn\w*|exec[lv]\w*|posix_spawn\w*|fork\w*)$')
POOLS = {'ProcessPoolExecutor', 'create_subprocess_exec', 'create_subprocess_shell'}
SPAWNS = {'run', 'call', 'check_call', 'check_output', 'Popen', 'launch'}      # where a shell= keyword means a shell
# PowerShell / batch that opens a window: Start-Process (even -WindowStyle Hidden creates a console and then asks the
# terminal host to hide it: docs/background-launch.md), Invoke-Item, `start`. -NoNewWindow shares the console.
PS_START = re.compile(r'\b(Start-Process|saps)\b', re.I)
PS_HIDDEN = re.compile(r'-NoNewWindow', re.I)
PS_OPEN = re.compile(r'\b(Invoke-Item|ii)\s', re.I)
BAT_START = re.compile(r'^\s*(@?start|cmd(\.exe)?\s+/c\s+start)\b', re.I | re.M)
# The plugin's C++: any process start. A windowless one needs bLaunchDetached AND bLaunchReallyHidden (only that pair
# gives CREATE_NO_WINDOW; bLaunchReallyHidden alone is SW_HIDE on a new console, WindowsPlatformProcess.cpp
# CreateProcInternal), so each must be looked at: add it to CPP_ALLOWED with the reason.
CPP_START = re.compile(r'\b(CreateProc|ExecProcess|ExecElevatedProcess|LaunchFileInDefaultExternalApplication|'
                       r'LaunchURL|OsExecute|CreateProcessW?|ShellExecute(Ex)?W?|WinExec|_?w?system|_?w?popen|'
                       r'FMonitoredProcess|FInteractiveProcess|FSerializedUATProcess)\s*\(')
CPP_ALLOWED = {}                     # 'path:line text': 'why it cannot show a window'


def _files(exts):
    for root, dirs, files in os.walk(REPO):
        dirs[:] = [d for d in dirs if d not in SKIP_DIRS and not d.startswith('.')]
        for f in files:
            if f.endswith(exts):
                yield os.path.join(root, f)


def _rel(path):
    return os.path.relpath(path, REPO).replace('\\', '/')


def raw_starts(path, source):
    """[(line, what)] of the process starts in a Python source that do not go through quiet_subprocess."""
    found = []
    helper = os.path.normcase(os.path.abspath(path)) == os.path.normcase(HELPER)
    tree = ast.parse(source, path)
    os_names = {a.asname or 'os' for n in ast.walk(tree) if isinstance(n, ast.Import)
                for a in n.names if a.name == 'os'} | {'os'}
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for a in node.names:
                top = a.name.split('.')[0]
                if top in PROCESS_MODULES and not (helper and top == 'subprocess'):
                    found.append((node.lineno, 'import %s' % a.name))
        elif isinstance(node, ast.ImportFrom) and node.module:
            top = node.module.split('.')[0]
            if top in PROCESS_MODULES and not (helper and top == 'subprocess'):
                found.append((node.lineno, 'from %s import' % node.module))
            elif top == 'os' and any(OS_STARTS.match(a.name) for a in node.names):
                found.append((node.lineno, 'from os import %s' % ', '.join(a.name for a in node.names)))
            elif any(a.name in POOLS for a in node.names):
                found.append((node.lineno, 'import of a process pool'))
        elif isinstance(node, ast.Attribute):
            if isinstance(node.value, ast.Name) and node.value.id in os_names and OS_STARTS.match(node.attr):
                found.append((node.lineno, '%s.%s' % (node.value.id, node.attr)))
            elif node.attr in POOLS:
                found.append((node.lineno, node.attr))
        elif isinstance(node, ast.Call):
            fn = node.func
            name = fn.attr if isinstance(fn, ast.Attribute) else fn.id if isinstance(fn, ast.Name) else ''
            for kw in node.keywords:
                if (name in SPAWNS and kw.arg == 'shell'
                        and not (isinstance(kw.value, ast.Constant) and kw.value.value is False)):
                    found.append((node.lineno, 'shell=...'))
            if (name in ('__import__', 'import_module') and node.args and isinstance(node.args[0], ast.Constant)
                    and str(node.args[0].value).split('.')[0] in PROCESS_MODULES):
                found.append((node.lineno, '%s(%r)' % (name, node.args[0].value)))
    return found


def test_every_python_process_start_goes_through_quiet_subprocess():
    bad = []
    for path in _files(('.py', '.pyw')):
        with open(path, encoding='utf-8') as f:
            bad += ['%s:%d %s' % (_rel(path), line, what) for line, what in raw_starts(path, f.read())]
    assert not bad, ('a process started outside Scripts/quiet_subprocess.py can open a console window and take the '
                     'keyboard focus; use quiet_subprocess.run/call/check_output/Popen instead:\n' + '\n'.join(bad))


def test_no_shell_script_opens_a_window():
    bad = []
    for path in _files(('.ps1', '.psm1', '.bat', '.cmd')):
        with open(path, encoding='utf-8', errors='replace') as f:
            text = f.read()
        for n, line in enumerate(text.splitlines(), 1):
            if path.endswith(('.ps1', '.psm1')):
                if (PS_START.search(line) and not PS_HIDDEN.search(line)) or PS_OPEN.search(line):
                    bad.append('%s:%d %s' % (_rel(path), n, line.strip()))
            elif BAT_START.match(line):
                bad.append('%s:%d %s' % (_rel(path), n, line.strip()))
    assert not bad, 'these open a window (docs/background-launch.md):\n' + '\n'.join(bad)


def test_the_plugin_starts_no_process_unreviewed():
    bad = []
    for path in _files(('.cpp', '.h', '.inl')):
        if '/Source/' not in path.replace('\\', '/'):
            continue
        with open(path, encoding='utf-8', errors='replace') as f:
            for n, line in enumerate(f, 1):
                stripped = line.strip()
                if stripped.startswith('//') or not CPP_START.search(line):
                    continue
                key = '%s:%d %s' % (_rel(path), n, stripped)
                if not any(key.startswith(k.split(' ')[0]) for k in CPP_ALLOWED):
                    bad.append(key)
    assert not bad, ('a process started by the editor itself shows a window unless launched windowless '
                     '(FPlatformProcess::CreateProc with bLaunchDetached and bLaunchReallyHidden); review it and list '
                     'it in CPP_ALLOWED:\n'
                     + '\n'.join(bad))


@pytest.mark.parametrize('source, expected', [
    ('import subprocess\n', ['import subprocess']),
    ('import os\nos.system("x")\n', ['os.system']),
    ('import os\nos.startfile("x")\n', ['os.startfile']),
    ('from os import popen\n', ['from os import popen']),
    ('import webbrowser\n', ['import webbrowser']),
    ('import multiprocessing as mp\n', ['import multiprocessing']),
    ('from concurrent.futures import ProcessPoolExecutor\n', ['import of a process pool']),
    ('import importlib\nimportlib.import_module("subprocess")\n', ["import_module('subprocess')"]),
    ('import quiet_subprocess\nquiet_subprocess.run(["git"], shell=True)\n', ['shell=...']),
    ('import quiet_subprocess\nquiet_subprocess.run(["git"], cwd="x")\n', []),
    ('import os\nos.path.join("a")\n', []),
    ('import os as o\no.startfile("x")\n', ['o.startfile']),
    ('parser.add_argument("--x", shell=True)\n', []),
])
def test_the_scan_sees_each_kind_of_start(source, expected):
    assert [what for _line, what in raw_starts('x.py', source)] == expected


def test_shell_and_console_flags_are_refused():
    with pytest.raises(ValueError, match='shell'):
        qs.options({'shell': True})
    with pytest.raises(ValueError, match='window'):
        qs.options({}, window='shown')
    if qs.WINDOWS:
        for flag in (qs.CREATE_NEW_CONSOLE, qs.DETACHED_PROCESS):
            with pytest.raises(ValueError, match='CREATE_NO_WINDOW'):
                qs.options({'creationflags': flag})


@pytest.mark.skipif(os.name != 'nt', reason='the window flags are Windows-only')
def test_with_no_console_a_child_gets_no_window_and_its_output_is_passed_explicitly(monkeypatch):
    monkeypatch.setattr(qs, 'has_console', lambda: False)       # in the editor, under pythonw
    kw = qs.options({'creationflags': 0x00004000, 'capture_output': True})     # BELOW_NORMAL kept
    assert kw['creationflags'] == 0x00004000 | qs.CREATE_NO_WINDOW
    assert kw['startupinfo'].dwFlags & qs.STARTF_USESHOWWINDOW and kw['startupinfo'].wShowWindow == qs.SW_HIDE
    assert 'stdin' not in kw                                     # captured: Python hands the child real handles
    assert qs.options({}, window='background')['startupinfo'].wShowWindow == qs.SW_SHOWMINNOACTIVE
    assert qs.options({})['stdin'] is qs.DEVNULL                 # all three unset: inherit through explicit handles
    assert 'stdin' not in qs.options({'input': 'x'}) and 'stdin' not in qs.options({'input': None})
    given = qs.subprocess.STARTUPINFO()
    qs.options({'startupinfo': given})
    assert given.dwFlags == 0                                    # the caller's own STARTUPINFO is not changed


@pytest.mark.skipif(os.name != 'nt', reason='the window flags are Windows-only')
def test_with_a_console_a_child_shares_it_as_a_plain_start_would(monkeypatch):
    monkeypatch.setattr(qs, 'has_console', lambda: True)        # a terminal, or a hidden background shell
    kw = qs.options({'creationflags': 0x00004000})
    assert kw['creationflags'] == 0x00004000 and 'stdin' not in kw
    assert kw['startupinfo'].wShowWindow == qs.SW_HIDE           # still: a GUI child starts hidden


def test_elsewhere_it_is_subprocess_unchanged(monkeypatch):
    monkeypatch.setattr(qs, 'WINDOWS', False)
    assert qs.options({'cwd': 'x'}) == {'cwd': 'x'}


def test_a_child_runs_and_its_output_reaches_the_caller(capfd):
    out = qs.run([sys.executable, '-c', 'print("captured")'], capture_output=True, text=True)
    assert out.returncode == 0 and out.stdout.strip() == 'captured'
    assert qs.call([sys.executable, '-c', 'print("inherited")']) == 0
    assert 'inherited' in capfd.readouterr().out


@pytest.mark.skipif(os.name != 'nt', reason='pythonw is Windows-only')
def test_from_a_windowless_parent_output_still_reaches_the_caller(tmp_path):
    """pythonw has no console, like Python in the editor: its child gets a windowless console of its own, and the
    child's output must still land where the parent's goes (not in that console)."""
    pyw = os.path.join(os.path.dirname(sys.executable), 'pythonw.exe')
    if not os.path.isfile(pyw):
        pytest.skip('no pythonw.exe beside %s' % sys.executable)
    out = tmp_path / 'out.txt'
    parent = ('import sys; sys.path.insert(0, %r); import quiet_subprocess as q\n'
              'with open(%r, "w") as f:\n'
              '    f.write("console=%%s\\n" %% q.has_console()); f.flush()\n'
              '    q.call([%r, "-c", "import ctypes; print(ctypes.windll.kernel32.GetConsoleWindow() or 0)"], stdout=f)\n'
              % (HERE, str(out), sys.executable))
    assert qs.run([pyw, '-c', parent], timeout=120).returncode == 0
    assert out.read_text().split() == ['console=False', '0']     # no console of its own; the child's has no window


def test_the_launcher_starts_a_job_that_logs_and_returns(tmp_path):
    log = tmp_path / 'logs' / 'job.log'
    code = qs.main(['--log', str(log), '--wait', '--', sys.executable, '-c', 'print("from the job")'])
    text = log.read_text(encoding='utf-8')
    assert code == 0 and 'from the job' in text and 'quiet_subprocess launch' in text and '== pid ' in text
    assert qs.main(['--log', str(log)]) == 2 and qs.main(['--bogus', '--', 'x']) == 2
    assert qs.main(['--wait', '--log', '--', 'x']) == 2                 # a --log with no file is not "no log"
    assert qs.main(['--log', str(log), '--', str(tmp_path / 'no-such-program.exe')]) == 1
    assert 'could not start' in log.read_text(encoding='utf-8')
