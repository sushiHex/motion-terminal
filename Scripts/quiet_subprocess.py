"""Start a process without a window: every process this repo starts goes through here.

    import quiet_subprocess
    quiet_subprocess.run(['git', 'check-ignore', '--quiet', path], cwd=repo)      # run / call / check_call /
                                                                                 # check_output / Popen, as subprocess
    pythonw Scripts/quiet_subprocess.py [--log FILE] [--wait] -- PROGRAM [ARG ...]   # a long job, no window at all

WHY. On Windows a console program started by a process that has no console of its own gets a brand new console, and
that console gets a visible window. The editor is such a process (UnrealEditor.exe is a GUI program, so Python running
inside it has no console), and so are pythonw and anything started detached. With the default terminal left to
Windows (HKCU\\Console\\%%Startup DelegationTerminal = {00000000-...}), the new console opens as a Windows Terminal
window, which takes the keyboard focus. An editor script that asked `git check-ignore` before each save flashed one
every time. A child of a process that does have a console (hidden or not) shares it and shows nothing new.

WHAT EVERY START HERE DOES, on Windows (elsewhere these are subprocess's own functions, unchanged):
  - passes a STARTUPINFO with STARTF_USESHOWWINDOW and SW_HIDE (window='background': SW_SHOWMINNOACTIVE, minimised
    on the taskbar and never activated), which a GUI program's first ShowWindow takes in place of its own, and which
    a console of the child's own would be created with;
  - refuses shell=True (cmd.exe in between, and `start` opens windows: nothing here needs a shell) and
    CREATE_NEW_CONSOLE / DETACHED_PROCESS (a new console's window; a child with no console, whose own console
    children then each get a new window);
  - when THIS process has no console (in the editor, under pythonw), adds CREATE_NO_WINDOW, so the child's own new
    console has no window at all, and gives a child whose standard streams were all left unset stdin=DEVNULL: with
    all three unset Windows would attach the child's output to that new console, where it is lost; with one set,
    Python hands the child this process's stdout and stderr explicitly. When this process has a console (a terminal,
    or the hidden or windowless console of a background shell), the child simply shares it: it opens no window, and
    its input, output and Ctrl+C stay exactly as a plain start's. CREATE_NO_WINDOW there would move the child to a
    console of its own, and this process's console handles do not work from another console (the child's writes to
    them fail).

Scripts/test_quiet_subprocess.py fails on any process start in the repo that does not come through here.
How to launch a long session script with no window: docs/background-launch.md.
"""
import os
import subprocess
import sys
import time
from subprocess import (DEVNULL, PIPE, STDOUT, CalledProcessError, CompletedProcess,  # noqa: F401 (re-exports)
                        SubprocessError, TimeoutExpired, list2cmdline)

WINDOWS = os.name == 'nt'
CREATE_NO_WINDOW = 0x08000000
CREATE_NEW_CONSOLE = 0x00000010
DETACHED_PROCESS = 0x00000008
CREATE_NEW_PROCESS_GROUP = 0x00000200
CREATE_BREAKAWAY_FROM_JOB = 0x01000000
STARTF_USESHOWWINDOW = 0x00000001
SW_HIDE, SW_SHOWMINNOACTIVE = 0, 7
WINDOW = {'hidden': SW_HIDE, 'background': SW_SHOWMINNOACTIVE}


def options(kwargs, window='hidden'):
    """subprocess keyword arguments for a start that shows no window (see the module docstring); raises ValueError
    for a shell or a console-creating flag."""
    kw = dict(kwargs)
    if kw.get('shell'):
        raise ValueError('quiet_subprocess: shell=True is refused: pass the program and its arguments as a list')
    if window not in WINDOW:
        raise ValueError('quiet_subprocess: window must be one of %s, not %r' % (sorted(WINDOW), window))
    if not WINDOWS:
        return kw
    flags = kw.get('creationflags') or 0
    if flags & (CREATE_NEW_CONSOLE | DETACHED_PROCESS):
        raise ValueError('quiet_subprocess: CREATE_NEW_CONSOLE and DETACHED_PROCESS open console windows; '
                         'CREATE_NO_WINDOW is applied instead')
    info = kw['startupinfo'].copy() if kw.get('startupinfo') is not None else subprocess.STARTUPINFO()
    info.dwFlags |= STARTF_USESHOWWINDOW
    info.wShowWindow = WINDOW[window]
    kw['startupinfo'] = info
    if has_console():
        kw['creationflags'] = flags
        return kw
    kw['creationflags'] = flags | CREATE_NO_WINDOW
    if (all(kw.get(k) is None for k in ('stdin', 'stdout', 'stderr'))
            and 'input' not in kw and not kw.get('capture_output')):
        kw['stdin'] = DEVNULL
    return kw


def has_console():
    """Whether this process is attached to a console (visible, hidden or windowless): its console children share it."""
    import ctypes
    ids = (ctypes.c_uint32 * 1)()
    return ctypes.windll.kernel32.GetConsoleProcessList(ids, 1) > 0


def run(args, *, window='hidden', **kwargs):
    return subprocess.run(args, **options(kwargs, window))


def call(args, *, window='hidden', **kwargs):
    return subprocess.call(args, **options(kwargs, window))


def check_call(args, *, window='hidden', **kwargs):
    return subprocess.check_call(args, **options(kwargs, window))


def check_output(args, *, window='hidden', **kwargs):
    return subprocess.check_output(args, **options(kwargs, window))


def Popen(args, *, window='hidden', **kwargs):  # noqa: N802 (subprocess's name)
    return subprocess.Popen(args, **options(kwargs, window))


def launch(args, log=None, window='hidden'):
    """Start `args` to outlive this process, with no window: its output appended to `log` (or discarded), its input
    empty, in its own process group, and out of this process's job where Windows allows it (a job that kills its
    processes when its last handle closes, as a tool shell's can, would otherwise take the child with it; a job that refuses
    breakaway keeps the child, which then ends with it). Always CREATE_NO_WINDOW, whatever this process has: the
    child gets a windowless console of its own, so it outlives this process's console, and its streams are all
    explicit. Returns the Popen."""
    out = _open_append(str(log)) if log else DEVNULL
    try:
        kw = options({'stdin': DEVNULL, 'stdout': out, 'stderr': STDOUT if log else DEVNULL, 'close_fds': True},
                     window)
        if not WINDOWS:
            return subprocess.Popen(args, start_new_session=True, **kw)
        base = kw.pop('creationflags') | CREATE_NO_WINDOW | CREATE_NEW_PROCESS_GROUP
        try:
            return subprocess.Popen(args, creationflags=base | CREATE_BREAKAWAY_FROM_JOB, **kw)
        except OSError as exc:
            if getattr(exc, 'winerror', None) != 5:     # ERROR_ACCESS_DENIED: the job does not allow breakaway
                raise
            return subprocess.Popen(args, creationflags=base, **kw)
    finally:
        if log:
            out.close()


def _open_append(path):
    """`path` for appending, as a handle whose every write lands at the end of the file, the child's included. A
    Python 'ab' file appends only for this process (its C runtime seeks to the end before each write); the child
    inherits a plain handle that writes at the shared file position, over whatever was appended after it started."""
    if not WINDOWS:
        return open(path, 'ab')
    import ctypes
    import msvcrt
    from ctypes import wintypes
    k32 = ctypes.WinDLL('kernel32', use_last_error=True)
    k32.CreateFileW.restype = wintypes.HANDLE
    k32.CreateFileW.argtypes = (wintypes.LPCWSTR, wintypes.DWORD, wintypes.DWORD, ctypes.c_void_p, wintypes.DWORD,
                                wintypes.DWORD, wintypes.HANDLE)
    # FILE_APPEND_DATA | SYNCHRONIZE, no FILE_WRITE_DATA; shared read/write/delete; OPEN_ALWAYS; FILE_ATTRIBUTE_NORMAL
    handle = k32.CreateFileW(path, 0x0004 | 0x00100000, 0x7, None, 4, 0x80, None)
    if handle in (None, wintypes.HANDLE(-1).value):
        raise ctypes.WinError(ctypes.get_last_error())
    return os.fdopen(msvcrt.open_osfhandle(handle, os.O_WRONLY | os.O_APPEND), 'ab')


USAGE = 'usage: pythonw Scripts/quiet_subprocess.py [--log FILE] [--wait] -- PROGRAM [ARG ...]'


def main(argv):
    """The launcher: no window from start to end when run with pythonw (a GUI program, so it has no console, and
    its child's console has no window). Exit 0 once started (with --wait: the child's exit code), 2 on bad usage,
    1 when the program could not start (said in the log, which is the only place pythonw can say it)."""
    if '--' not in argv or argv.index('--') == len(argv) - 1:
        _say(None, USAGE)
        return 2
    opts, args = argv[:argv.index('--')], argv[argv.index('--') + 1:]
    log = opts[opts.index('--log') + 1] if '--log' in opts and opts.index('--log') + 1 < len(opts) else None
    if set(opts) - {'--log', '--wait', log} or ('--log' in opts and log in (None, '--wait')):
        _say(log, USAGE)
        return 2
    if log:
        os.makedirs(os.path.dirname(os.path.abspath(log)), exist_ok=True)
        _say(log, '== %s quiet_subprocess launch: %s' % (time.strftime('%Y-%m-%dT%H:%M:%S'), list2cmdline(args)))
    try:
        proc = launch(args, log)
    except OSError as exc:
        _say(log, '== could not start %s: %s' % (args[0], exc))
        return 1
    _say(log, '== pid %d' % proc.pid)
    return proc.wait() if '--wait' in opts else 0


def _say(log, line):
    """A line for whoever can read it: the log, else stderr (None under pythonw)."""
    if log:
        with _open_append(log) as f:        # true append: the job may be writing to the same file
            f.write((line + '\n').encode('utf-8'))
    elif sys.stderr is not None:
        sys.stderr.write(line + '\n')


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
