"""The cast of a mocap batch: which bodies every stage of it runs on, from one place.

A batch's config, <tests_root>/batches/<batch>.json, names them:

    {"manifest": "<delivery manifest>", "bodies": ["<HeroProfiles name>", ...]}

mocap_intake reads it for its stages; mocap_review, mocap_retarget_run and mocap_evaluate_run default --bodies to the
same list (an explicit --bodies still wins), so a body added to the batch is retargeted, evaluated and rendered
without an edit in any script. A batch that names no bodies is an error: there is no list to fall back on.

Imports nothing local, so the stage scripts and the editor-side files can read it without pulling in the intake.
"""
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
TESTS_ROOT = os.path.join(os.path.dirname(HERE), 'Plugins', 'MotionTerminal', 'Tests', 'Mocap')


def config_path(tests_root, batch):
    return os.path.join(tests_root, 'batches', '%s.json' % batch)


def load_config(tests_root, batch):
    path = config_path(tests_root, batch)
    if not os.path.isfile(path):
        raise SystemExit('no batch config %s (see the header of Scripts/mocap_intake.py)' % path)
    with open(path, encoding='utf-8') as fh:
        config = json.load(fh)
    if not isinstance(config, dict) or not (isinstance(config.get('manifest'), str)
                                            or isinstance(config.get('manifests'), dict)):
        raise SystemExit('%s must be an object with a "manifest" path or "manifests" by revision' % path)
    return config


def bodies(config, batch, tests_root=None):
    """The batch's bodies, in the order the config lists them (the review's left to right). SystemExit when the
    config has none or the list is not a non-empty list of distinct names."""
    names = config.get('bodies')
    if not (isinstance(names, list) and names and all(isinstance(n, str) and n for n in names)
            and len(set(names)) == len(names)):
        raise SystemExit('batch %s names no usable "bodies" (a non-empty list of distinct HeroProfiles names): add '
                         'one to %s, or pass --bodies' % (batch, config_path(tests_root or TESTS_ROOT, batch)))
    return list(names)


def batch_bodies(batch, tests_root=None):
    tests_root = tests_root or TESTS_ROOT
    return bodies(load_config(tests_root, batch), batch, tests_root)


def resolve(requested, batch, tests_root=None):
    """--bodies as given, else the batch's own."""
    return list(requested) if requested else batch_bodies(batch, tests_root)
