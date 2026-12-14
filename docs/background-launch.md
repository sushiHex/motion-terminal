# Running a long job with no window

A session script that drives the editor for hours should never put a window on the desktop or take the keyboard
focus. Inside the repo that is already the case: every process the scripts start goes through
`Scripts/quiet_subprocess.py` (a hidden show state always, and CREATE_NO_WINDOW whenever the caller has no console,
as in the editor; `Scripts/test_quiet_subprocess.py` fails on any start that bypasses it), and `Scripts/editor_session.py start` runs the editor with `-RenderOffScreen`. What is
left is the first process: the script that starts everything else.

## The command

From PowerShell, for `session.ps1` with its arguments:

```
pythonw Scripts/quiet_subprocess.py --log Saved/Logs/session.log -- pwsh -NoProfile -NonInteractive -ExecutionPolicy Bypass -File C:/path/to/session.ps1 -First value -Second "a value with spaces"
```

Run it from the repo root (or give the full path to `Scripts/quiet_subprocess.py`). Everything after `--` is the
command, passed as separate arguments: no shell parses it, so quoting is the calling shell's own.

- `pythonw` is a GUI program, so it has no console; it starts `pwsh` with CREATE_NO_WINDOW, so `pwsh` gets a console
  that has no window, and everything `pwsh` starts shares that console. No window exists at any point: there is
  nothing for a terminal host to show or bring forward.
- `--log FILE`: the job's output and errors, appended, after a header line with the command and a `== pid N` line
  (stop the job with `Stop-Process -Id N`, or `taskkill /T /F /PID N` for it and its children). Without `--log` the
  output is discarded, and a start failure goes unreported, because `pythonw` has nowhere to print it.
- `--wait`: block until the job ends and exit with its code. Without it the launcher returns at once and the job runs
  on, in its own process group and, where the caller's job object allows it, outside that job, so a tool shell that
  closes does not take it down.
- Exit codes of the launcher: 0 started, 1 could not start (reason in the log), 2 usage.

From Git Bash the same command works, but Git Bash rewrites arguments that start with `/` (a `/Game/...` path) into
Windows paths before any program sees them: prefix the command with `MSYS_NO_PATHCONV=1`, or use PowerShell.

## Why not `Start-Process -WindowStyle Hidden`

`Start-Process pwsh -WindowStyle Hidden` creates a console and asks for its window to be hidden. On this machine the
default terminal is left to Windows (`HKCU\Console\%%Startup`, `DelegationTerminal` all zeros), which hands new
consoles to Windows Terminal, so the hidden request is the terminal host's to honour. The command above creates no
console window to hide.

Checked with a windowless parent (`pythonw`, the position Python inside the editor is in): `cmd /c exit`,
`git --version` and a Python child each got a console of their own with no window (`GetConsoleWindow()` returned 0),
the launcher above ran `pwsh -File` with two arguments (one with a space) through to a Python child and `git`, all
output reached the log, and no visible console window (`ConsoleWindowClass`, `CASCADIA_HOSTING_WINDOW_CLASS`,
`PseudoConsoleWindow`) appeared while it ran.

## What still has a window

- `editor_session.py start --visible`: the editor's own windows, on purpose; it starts minimised and not activated.
- `run_verification.py --tier pie --windowed`: the test editor's windows, on purpose. Without `--windowed` the real-RHI
  tier also runs with `-RenderOffScreen`; the default tier (`-NullRHI`) opens none.
- What the engine itself starts, which no script here controls: shader compilers and ZenServer start detached with
  no console (no window); a query of UnrealBuildTool on startup is launched with `bLaunchReallyHidden` but not
  detached, so it gets a console created hidden (SW_HIDE) rather than windowless (DesktopPlatformBase.cpp,
  WindowsPlatformProcess.cpp CreateProcInternal); a play session set to several clients in separate processes would
  start game windows (the scripts use the default single in-editor session).
- A crash report: the editor starts `-unattended`, so the crash reporter runs without its dialog
  (WindowsPlatformCrashContext.cpp adds `-Unattended`).
