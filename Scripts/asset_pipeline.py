"""One way to make a generated asset, whatever its kind.

    realize(ops, kind, path, spec)

    refuse a target that is not git-ignored  ->  delete what is there  ->  build  ->  describe (a separate read)
    ->  mismatch(spec, described)  ->  save, only if nothing differs  ->  a record of what was made from what

Every generated asset in this project is derived: deleted and rebuilt from a spec, never edited in place, and
accepted on a description read back by code that shares nothing with the builder (docs/architecture.md). This
module is that sequence written once. A kind supplies four functions; the order, the guards and the cleanup are
here, so no builder script can skip the delete, save a graph that is not the spec, or leave a failed build for
the next step to find.

A kind is registered where its pure parts live (the AnimGraph kind is below; a new asset kind adds one Kind).
Design: docs/specs/2026-11-12-asset-pipeline-design.md.
"""
import hashlib
import json
import os

import quiet_subprocess
from asset_delete import HELD, while_held

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


class NotTheSpec(RuntimeError):
    """The asset was built, and its description is not its spec. Nothing was saved."""

    def __init__(self, kind, path, gaps):
        super().__init__('%s %s was built but is not its spec (not saved): %s' % (kind, path, '; '.join(gaps)))
        self.kind, self.path, self.gaps = kind, path, list(gaps)


class Kind:
    """One kind of generated asset: how to build it, read it back, compare and save it.

    build(ops, path, spec) leaves the asset in memory, unsaved, and raises when the build fails.
    describe(ops, path, spec) -> the description, read by code that shares nothing with build.
    mismatch(spec, described) -> [difference], pure; empty accepts.
    save(ops, path) saves what build left in memory, and raises when it does not reach disk."""

    def __init__(self, name, build, describe, mismatch, save):
        self.name, self.build, self.describe, self.mismatch, self.save = name, build, describe, mismatch, save


def digest(value):
    """A spec's identity: the same spec gives the same digest whatever its key order."""
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(',', ':')).encode()).hexdigest()[:16]


def content_file(path, repo=REPO):
    """/Game/Dir/Name -> <repo>/Content/Dir/Name.uasset; any other root is refused."""
    if not path.startswith('/Game/') or path.endswith('/') or '.' in path.rsplit('/', 1)[-1]:
        raise ValueError('%r is not a /Game/Dir/Name asset path' % (path,))
    return os.path.join(repo, 'Content', *path[len('/Game/'):].split('/')) + '.uasset'


def require_gitignored(path, repo=REPO):
    """Refuse a target whose file git would track: generated assets bind licensed content and are rebuilt, not
    versioned. Asked BEFORE anything is written, and failing closed (git missing or erroring refuses too)."""
    target = content_file(path, repo)
    try:
        code = quiet_subprocess.call(['git', 'check-ignore', '--quiet', target], cwd=repo,
                                     stdout=quiet_subprocess.DEVNULL, stderr=quiet_subprocess.DEVNULL)
    except OSError as exc:
        raise RuntimeError('REFUSING TO BUILD %s: git check-ignore could not run (%s)' % (path, exc)) from exc
    if code != 0:
        raise RuntimeError('REFUSING TO BUILD %s: %s is not git-ignored (git check-ignore exit %d)'
                           % (path, target, code))


def delete_asset(ops, path):
    """Delete an asset so it can be built again, and prove it is gone from the registry AND the disk.

    Loaded by one editor call and deleted by the next: a delete that loads the package in its own tick keeps its
    file. Waits out the asset registry's startup scan first (a fresh editor answered "does not exist" for an asset
    on disk, the delete was skipped and the create failed). The disk check runs whether or not this attempt deleted
    anything, so a retry cannot pass on an asset an earlier attempt only unregistered. Retried while held."""
    load = ("unreal.AssetRegistryHelpers.get_asset_registry().wait_for_completion()\n"
            "if unreal.EditorAssetLibrary.does_asset_exist(%r):\n"
            "    unreal.EditorAssetLibrary.load_asset(%r)\n"
            "True\n" % (path, path))
    delete = ("import os\n"
              "p = %r\n"
              "if unreal.EditorAssetLibrary.does_asset_exist(p):\n"
              "    unreal.SystemLibrary.collect_garbage()\n"
              "    assert unreal.EditorAssetLibrary.delete_asset(p), 'could not delete ' + p\n"
              "    unreal.SystemLibrary.collect_garbage()\n"      # or the create after still finds the old object
              "f = os.path.join(unreal.Paths.convert_relative_path_to_full(unreal.Paths.project_content_dir()), "
              "p[len('/Game/'):] + '.uasset')\n"
              "assert not (unreal.EditorAssetLibrary.does_asset_exist(p) or os.path.exists(f)), p + ' %s'\n"
              "True\n" % (path, HELD))

    def attempt():
        ops.py(load)
        return ops.py(delete)
    while_held(attempt)


class FolderHeld(RuntimeError):
    """A folder a run would clear holds assets the run does not own (claim_folder)."""


def folder_inventory(ops, folder):
    """{'registry', 'disk', 'assets'}: every asset under a /Game folder as package paths, read whole. The asset
    registry is read after its startup scan (wait_for_completion: a fresh editor answers "does not exist" for an asset
    on disk until it finishes, see delete_asset), and the package files on disk are listed beside it, so an asset the
    registry has not found yet still counts. Raises unless the editor's reply is that inventory: a falsey or malformed
    reply is never read as an empty folder, and the editor says complete only when the scan finished (the wait did not
    report it could not progress, and the registry is not still loading) and the disk walk met no error."""
    if not folder.startswith('/Game/') or folder.endswith('/'):
        raise ValueError('%r is not a /Game folder' % (folder,))
    script = ("import os\n"
              "reg_ = unreal.AssetRegistryHelpers.get_asset_registry()\n"
              "status = str(reg_.wait_for_completion())\n"
              "why = []\n"
              "if 'UNABLE' in status.upper():\n"
              "    why.append('the asset registry scan could not complete: ' + status)\n"
              "if reg_.is_loading_assets():\n"
              "    why.append('the asset registry is still loading')\n"
              "d = %r\n"
              "reg = ([str(p) for p in unreal.EditorAssetLibrary.list_assets(d, recursive=True)]\n"
              "       if unreal.EditorAssetLibrary.does_directory_exist(d) else [])\n"
              "content = unreal.Paths.convert_relative_path_to_full(unreal.Paths.project_content_dir())\n"
              "disk = []\n"
              "root = os.path.join(content, *d[len('/Game/'):].split('/'))\n"
              "for w, _, fs in (os.walk(root, onerror=lambda e: why.append('the disk walk failed: %%s' %% e))\n"
              "                 if os.path.isdir(root) else ()):\n"      # no folder on disk: nothing there
              "    for f in fs:\n"
              "        if f.endswith('.uasset') or f.endswith('.umap'):\n"
              "            rel = os.path.relpath(os.path.join(w, f), content).replace(os.sep, '/')\n"
              "            disk.append('/Game/' + rel.rsplit('.', 1)[0])\n"
              "{'complete': not why, 'why': why, 'registry': reg, 'disk': sorted(disk)}\n" % folder)
    got = ops.py(script)
    if not (isinstance(got, dict) and got.get('complete') is True and isinstance(got.get('registry'), list)
            and isinstance(got.get('disk'), list)):
        raise RuntimeError('the inventory of %s did not come back whole (%r): nothing there is cleared or written'
                           % (folder, got))
    reg = sorted({str(p).split('.')[0] for p in got['registry']})
    disk = sorted({str(p) for p in got['disk']})
    return {'registry': reg, 'disk': disk, 'assets': sorted(set(reg) | set(disk))}


# --- the record of what a pipeline made in a folder it owns ------------------------------------------------------
# {"folder": "/Game/...", "packages": [package path, ...]}: every package the pipeline made there, written before or
# right after it makes them. A folder is the pipeline's to clear only package by package, as recorded.

def read_owned(record):
    """The packages a folder's record lists (a set; no record file: empty)."""
    if not os.path.isfile(record):
        return set()
    with open(record, encoding='utf-8') as fh:
        doc = json.load(fh)
    return {str(p).split('.')[0] for p in doc.get('packages') or []}


def _write_owned(record, folder, packages, extra=None):
    os.makedirs(os.path.dirname(os.path.abspath(record)), exist_ok=True)
    doc = dict(extra or {}, folder=folder, packages=sorted(packages))
    tmp = record + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as fh:
        json.dump(doc, fh, indent=1, sort_keys=True)
    os.replace(tmp, record)


def add_owned(record, folder, packages):
    """Record `packages` (under folder) as the pipeline's own."""
    pk = {str(p).split('.')[0] for p in packages or ()}
    bad = sorted(p for p in pk if not p.startswith(folder + '/'))
    if bad:
        raise ValueError('not under %s: %s' % (folder, bad))
    _write_owned(record, folder, read_owned(record) | pk)


def drop_owned(record, folder, packages):
    _write_owned(record, folder, read_owned(record) - {str(p).split('.')[0] for p in packages or ()})


def claim_folder(ops, folder, record, replace=False, adopt=None):
    """The ownership rule of a folder a pipeline clears and writes in place (the mocap revision: the intake's import
    stage, the retarget runner and the review, each before it clears or writes). The folder is read whole
    (folder_inventory) before anything is cleared; every package there must be on the pipeline's record (`record`,
    read_owned), or the run refuses (FolderHeld), clearing nothing, unless replace (which gives the foreign packages
    up). adopt: for a folder with no record yet (made before there was one), the package paths the pipeline writes
    there, named as its writers name them (the caller's); the packages present by exactly those names go on the
    record once ('adopted': their list), anything else in the folder stays foreign. Returns the inventory with
    'owned' (recorded and there), 'foreign' and 'adopted'."""
    inv = folder_inventory(ops, folder)
    adopted = []
    if adopt is not None and not os.path.isfile(record):
        names = {str(p).split('.')[0] for p in adopt}
        adopted = [a for a in inv['assets'] if a in names]
        _write_owned(record, folder, adopted, {'adopted_by_name': True})
    mine = read_owned(record)
    foreign = [a for a in inv['assets'] if a not in mine]
    if foreign and not replace:
        raise FolderHeld('%s holds %d package(s) the pipeline did not record making (e.g. %s): give a new revision, '
                         'or --replace to clear them' % (folder, len(foreign), ', '.join(foreign[:3])))
    return dict(inv, owned=sorted(set(inv['assets']) & mine), foreign=foreign, adopted=adopted)


def clear_owned(ops, folder, record, claim):
    """Delete the packages a claim (claim_folder) found recorded, and the foreign ones only where replace gave them
    up (the claim would have refused otherwise), each proven gone (delete_asset), each taken off the record as it
    goes. Nothing else in the folder is touched; there is nothing else (the claim read the folder whole)."""
    for p in list(claim['owned']) + list(claim['foreign']):
        delete_asset(ops, p)
        drop_owned(record, folder, [p])
    claim['cleared'] = True


def record_made(ops, folder, record, claim):
    """After a run that claimed the folder (claim_folder): every package there now is the run's (the claim read the
    folder whole and refused anything unrecorded), so all of it goes on the record; before the clear went through,
    the foreign packages replace gave up are not taken as the run's."""
    held = folder_inventory(ops, folder)['assets']
    skip = set() if claim.get('cleared') else set(claim.get('foreign') or ())
    add_owned(record, folder, [p for p in held if p not in skip])


def delete_recorded(ops, folder, record):
    """A failed step's cleanup: delete the recorded packages the folder holds, nothing else."""
    held = set(folder_inventory(ops, folder)['assets'])
    for p in sorted(read_owned(record) & held):
        delete_asset(ops, p)
        drop_owned(record, folder, [p])


def realize(ops, kind, path, spec, delete=delete_asset, ignored=require_gitignored):
    """Make the asset at `path` from `spec`, or raise and leave nothing there.

    Returns the record {'kind', 'path', 'spec_digest', 'described'}. Raises NotTheSpec when the build's description
    differs from the spec, and whatever build or save raised otherwise; in every failing case the asset is deleted
    again (a failed delete is printed, never allowed to hide the failure that caused it)."""
    spec_digest = digest(spec)      # first: a spec that cannot be digested is refused before anything is deleted
    ignored(path)
    delete(ops, path)
    try:
        kind.build(ops, path, spec)
        described = kind.describe(ops, path, spec)
        gaps = kind.mismatch(spec, described)
        if gaps:
            raise NotTheSpec(kind.name, path, gaps)
        kind.save(ops, path)
    except Exception:
        try:
            delete(ops, path)
        except Exception as exc:          # noqa: BLE001 - the failure being reported is the build's
            print('ASSET_PIPELINE the failed %s at %s was not deleted: %s' % (kind.name, path, str(exc)[:300]),
                  flush=True)
        raise
    return {'kind': kind.name, 'path': path, 'spec_digest': spec_digest, 'described': described}


# --- kinds -------------------------------------------------------------------------------------------------------

def _tool(ops, toolset, name, **arguments):
    reply = ops.call(toolset, name, **arguments)
    if not reply.get('ok'):
        raise RuntimeError('%s.%s: %s' % (toolset, name, reply.get('error')))
    return reply


def animgraph(folded_ok=()):
    """The AnimGraph kind (animgraph_spec): spec -> BuildAnimBlueprint -> DescribeAnimGraph -> mismatch ->
    SaveAnimBlueprint. folded_ok: the compiled values this graph's caller knows cannot be read back."""
    import animgraph_spec as ag
    return Kind(
        'animgraph',
        build=lambda ops, path, spec: _tool(ops, ag.BUILD_TOOLS, 'BuildAnimBlueprint', AssetPath=path,
                                            SpecJson=json.dumps(spec)),
        describe=lambda ops, path, spec: ops.call(ag.READ_TOOLS, 'DescribeAnimGraph', AnimBlueprintPath=path,
                                                  PathsJson=json.dumps(ag.paths(spec))),
        mismatch=lambda spec, described: ag.mismatch(spec, described, folded_ok),
        save=lambda ops, path: _tool(ops, ag.BUILD_TOOLS, 'SaveAnimBlueprint', AssetPath=path))
