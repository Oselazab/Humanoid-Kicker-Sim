"""Find the repository checkout (vision/, mujoco/, firmware/) from an installed node.

Order: the KICKER_REPO environment variable, the path recorded by setup.py at build time,
then the folders above this file (source tree, --symlink-install, tests)."""
import os
import sys


def repo_root():
    cands = [os.environ.get("KICKER_REPO")]
    try:
        from ._repo_path import REPO
        cands.append(REPO)
    except ImportError:
        pass
    here = os.path.dirname(os.path.abspath(__file__))
    cands += [os.path.join(here, *[".."] * n) for n in (3, 2, 4)]
    for c in cands:
        if c and os.path.isfile(os.path.join(c, "vision", "field_vision", "planner.py")):
            return os.path.abspath(c)
    raise RuntimeError("repository not found: set KICKER_REPO to the Humanoid-Kicker-Sim folder")


def use_repo():
    """Put vision/ and mujoco/tools/ on the import path; return the repository root."""
    root = repo_root()
    for p in (os.path.join(root, "vision"), os.path.join(root, "mujoco", "tools")):
        if p not in sys.path:
            sys.path.insert(0, p)
    return root


def moves_header(root=None):
    return os.path.join(root or repo_root(), "firmware", "humanoid_kicker_esp32", "moves.h")
