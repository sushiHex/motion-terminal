"""Host-side checks a scripted editor session runs first, so a missing precondition fails in seconds, not mid-session.

    python Scripts/mt.py preflight                                  # tree, editor process, Config, profiles
    python Scripts/mt.py preflight --clip <batch> <revision> [<stage>]   # plus that clip's mocap stages and Blender

No Unreal and no editor connection. One line per check, `PREFLIGHT <name> ok|FAIL <detail>` (a FAIL names its fix),
then `PREFLIGHT PASS` or `PREFLIGHT FAIL`; the exit code is 0 only for PASS.

  tree      the working tree is clean: no modified, staged or untracked file (ignored files do not count).
  editor    no UnrealEditor process is running (editor_session._running).
  config    Config/DefaultEngine.ini is unmodified (an editor run can rewrite it).
  profiles  no HeroProfiles/*.json carries a build marker (strap_cloth.BUILDING), which a failed build leaves behind.
  content   every /Game/... package a git-tracked Content/ .uasset or .umap refers to exists on disk under Content/
            (the editor loads a package with a missing dependency with empty defaults).
  clip      for each --clip: every mocap stage before <stage> is fresh, judged exactly as `mt.py mocap --stage` judges
            it (stage_runner.stale_stages over mocap_intake.stages). Without <stage> the session is taken to resume
            from the first stale stage, and nothing is reported stale.
  blender   Blender is found (mocap_fbx.find_blender) when a clip's session will run convert or an earlier stage;
            otherwise not needed.
"""
import argparse
import glob
import json
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import editor_session  # noqa: E402
import mocap_fbx  # noqa: E402
import mocap_intake as mi  # noqa: E402
import mocap_receive as mr  # noqa: E402
import public_gate  # noqa: E402
import quiet_subprocess  # noqa: E402
import stage_runner as sr  # noqa: E402
import strap_cloth  # noqa: E402

REPO = mr.REPO
ENGINE_INI = 'Config/DefaultEngine.ini'
OK = 'ok'
FAIL = 'FAIL'


def _git_status(*paths):
    """Porcelain status lines (untracked included) for the repository or the given paths."""
    out = quiet_subprocess.run(['git', 'status', '--porcelain', '--'] + list(paths), capture_output=True, text=True,
                               cwd=REPO)
    if out.returncode != 0:
        raise RuntimeError('git status failed: %s' % (out.stderr or out.stdout).strip())
    return [ln for ln in out.stdout.splitlines() if ln.strip()]


def _listing(lines, limit=5):
    shown = ', '.join(ln.strip() for ln in lines[:limit])
    return '%d file(s): %s%s' % (len(lines), shown, ' ...' if len(lines) > limit else '')


def check_tree():
    lines = _git_status()
    if lines:
        return FAIL, '%s; commit, stash or discard them' % _listing(lines)
    return OK, 'clean'


def check_editor():
    if editor_session._running():
        return FAIL, 'UnrealEditor.exe is running; stop it: python Scripts/mt.py editor stop'
    return OK, 'none running'


def check_config():
    if _git_status(ENGINE_INI):
        return FAIL, '%s is modified; restore it: git checkout -- %s' % (ENGINE_INI, ENGINE_INI)
    return OK, 'unmodified'


def check_profiles(profiles_dir=None):
    folder = profiles_dir or os.path.join(REPO, 'HeroProfiles')
    marked = []
    for path in sorted(glob.glob(os.path.join(folder, '*.json'))):
        with open(path, encoding='utf-8') as fh:
            record = strap_cloth.setting(json.load(fh))
        if isinstance(record, dict) and strap_cloth.BUILDING in record:
            marked.append(os.path.splitext(os.path.basename(path))[0])
    if marked:
        return FAIL, ('%s carry %s (a failed strap_cloth build); settle each: python Scripts/strap_cloth.py '
                      '--hero <name> --enable (or --disable)' % (', '.join(marked), strap_cloth.BUILDING))
    return OK, 'no build marker'


# A package path: /Game then folders and a name of package characters. Whatever follows it in a string (an object
# suffix `.Asset`, a sub-object `:Part`, a list separator, base64 payload) is not part of the package name and is
# left behind by the character class.
GAME_PACKAGE = re.compile(r'/Game(?:/[A-Za-z0-9_\-]+)+')
PACKAGE_EXTENSIONS = ('.uasset', '.umap')
CONTENT_FIX = "add the template content listed under 'Setup from a clean clone' in docs/guide.md"


def _tracked_content():
    """Repo-relative paths of the git-tracked .uasset/.umap files under Content/."""
    out = quiet_subprocess.run(['git', 'ls-files', '-z', '--', 'Content'], capture_output=True, cwd=REPO)
    if out.returncode != 0:
        raise RuntimeError('git ls-files failed: %s' % out.stderr.decode('utf-8', 'replace').strip())
    return sorted(p for p in out.stdout.decode('utf-8').split('\0') if p.lower().endswith(PACKAGE_EXTENSIONS))


def package_references(path):
    """The /Game/... package names a package file mentions, without object or sub-object suffixes. It reads the
    bytes as public_gate does (Latin-1 and UTF-16), so it sees every name-table string: an import's package name, a
    soft reference's, and the object paths that hold them. Reading imports out of the summary would exclude the
    soft ones, but its layout changes with the engine version and a misread would pass silently, so a dangling soft
    reference counts too: the asset names a package that is not there."""
    text, _ = public_gate.read(path)
    return set(GAME_PACKAGE.findall(text))


def _package_exists(content_dir, package):
    base = os.path.join(content_dir, *package.split('/')[2:])
    return any(os.path.isfile(base + ext) for ext in PACKAGE_EXTENSIONS)


def check_content(content_dir=None, tracked=None):
    """Every tracked package's /Game references resolve to a .uasset or .umap under `content_dir`. A package's own
    path is not a reference, and a tracked file absent from disk is the `tree` check's concern."""
    content_dir = content_dir or os.path.join(REPO, 'Content')
    broken = []                                     # (asset, [missing packages])
    for rel in (tracked if tracked is not None else _tracked_content()):
        path = os.path.join(content_dir, *rel.split('/')[1:])
        if not os.path.isfile(path):
            continue
        own = '/Game/' + os.path.splitext('/'.join(rel.split('/')[1:]))[0]
        missing = sorted(p for p in package_references(path) if p != own and not _package_exists(content_dir, p))
        if missing:
            broken.append((rel, missing))
    if not broken:
        return OK, 'every referenced /Game package exists'
    asset, missing = broken[0]
    more = ' (and %d more asset(s))' % (len(broken) - 1) if len(broken) > 1 else ''
    return FAIL, '%s refers to %d missing package(s): %s%s%s; %s' % (
        asset, len(missing), ', '.join(missing[:3]), ' ...' if len(missing) > 3 else '', more, CONTENT_FIX)


def check_clip(batch, revision, stage=None, ctx=None, chain=None):
    """((ok|FAIL, detail), start): `start` is the stage the session will start at (index into the chain), or None
    when it needs nothing run."""
    label = '%s/r%d' % (batch, revision)
    try:
        ctx = ctx or mi.context(batch, revision)
        chain = chain or mi.stages()
        names = [s.name for s in chain]
        if stage is not None and stage not in names:
            return (FAIL, '%s: no stage %r (stages: %s)' % (label, stage, ', '.join(names))), None
        sr.check(chain)
        stale = sr.stale_stages(chain, ctx, sr.load(mr.ledger_path(ctx['out_root'], batch, revision)))
    except (Exception, SystemExit) as exc:      # an unreadable batch cannot be vouched for
        return (FAIL, '%s: could not be judged (%s)' % (label, exc)), None
    first = next((n for n in names if n in stale), None)
    start = names.index(stage) if stage is not None else (names.index(first) if first is not None else None)
    behind = [n for n in names[:start] if n in stale] if stage is not None else []
    if behind:
        return (FAIL, '%s: stage %s is stale (%s); start the session at it: python Scripts/mt.py mocap %s %d '
                      '--stage %s' % (label, behind[0], stale[behind[0]], batch, revision, behind[0])), start
    return (OK, '%s: %s' % (label, 'every stage fresh' if first is None else 'first stale stage %s' % first)), start


def check_blender(needed):
    if not needed:
        return OK, 'not needed'
    found = mocap_fbx.find_blender()
    if found is None:
        return FAIL, 'convert will run and no Blender is found; set %s to blender.exe or put blender on PATH' \
                     % mocap_fbx.ENV
    return OK, found


def run(clips=(), log=print):
    """Every check, one line each; the exit code (0 only when all pass)."""
    results = []

    def record(name, outcome):
        results.append(outcome[0] == OK)
        log('PREFLIGHT %s %s %s' % (name, outcome[0], outcome[1]))

    convert_at = [s.name for s in mi.stages()].index('convert')
    for name, check in (('tree', check_tree), ('editor', check_editor), ('config', check_config),
                        ('profiles', check_profiles), ('content', check_content)):
        try:
            record(name, check())
        except (Exception, SystemExit) as exc:      # a check that cannot run has not passed
            record(name, (FAIL, 'could not be checked: %s' % exc))
    blender_needed = False
    for batch, revision, stage in clips:
        outcome, start = check_clip(batch, revision, stage)
        record('clip', outcome)
        blender_needed = blender_needed or (start is not None and start <= convert_at)
    record('blender', check_blender(blender_needed))
    log('PREFLIGHT %s' % ('PASS' if all(results) else 'FAIL'))
    return 0 if all(results) else 1


def parse_clips(values):
    """[(batch, revision, stage or None)] from --clip's arguments."""
    clips = []
    for v in values:
        if len(v) not in (2, 3) or not v[1].isdigit():
            raise SystemExit('--clip takes <batch> <revision> [<stage>], got: %s' % ' '.join(v))
        clips.append((v[0], int(v[1]), v[2] if len(v) == 3 else None))
    return clips


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('--clip', nargs='+', action='append', default=[], metavar='ARG',
                   help='<batch> <revision> [<stage>]: the session runs that mocap revision from <stage>')
    args = p.parse_args(argv)
    return run(parse_clips(args.clip))


if __name__ == '__main__':
    sys.exit(main())
