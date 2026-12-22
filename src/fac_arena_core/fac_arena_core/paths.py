"""Where FacArena looks for scenarios, profiles, caches and run folders.

Search order for scenarios and profiles:
  1. FAC_ARENA_PATH (colon-separated folders that contain scenarios/ and/or profiles/)
  2. the source tree, when FAC_ARENA_ROOT is set (scripts/env.sh sets it), so edits show up without a rebuild
  3. the installed share/ folders of fac_arena_scenarios and fac_arena_robots
"""
from __future__ import annotations

import os
from pathlib import Path


def _share_dir(package: str) -> Path | None:
    try:
        from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
    except ImportError:
        return None
    try:
        return Path(get_package_share_directory(package))
    except PackageNotFoundError:
        return None


def _extra_roots() -> list[Path]:
    return [Path(p).expanduser() for p in os.environ.get("FAC_ARENA_PATH", "").split(os.pathsep) if p]


def source_root() -> Path | None:
    root = os.environ.get("FAC_ARENA_ROOT")
    return Path(root).expanduser() if root else None


def _search(subdir: str, package: str) -> list[Path]:
    dirs = [r / subdir for r in _extra_roots()]
    src = source_root()
    if src:
        dirs.append(src / "src" / package / subdir)
    share = _share_dir(package)
    if share:
        dirs.append(share / subdir)
    seen, out = set(), []
    for d in dirs:
        key = d.resolve() if d.exists() else d
        if d.is_dir() and key not in seen:
            seen.add(key)
            out.append(d)
    return out


def scenario_dirs() -> list[Path]:
    return _search("scenarios", "fac_arena_scenarios")


def profile_dirs() -> list[Path]:
    return _search("profiles", "fac_arena_robots")


def cache_dir() -> Path:
    return Path(os.environ.get("FAC_ARENA_CACHE", "~/.cache/fac_arena")).expanduser()


def runs_dir() -> Path:
    if os.environ.get("FAC_ARENA_RUNS"):
        return Path(os.environ["FAC_ARENA_RUNS"]).expanduser()
    src = source_root()
    return (src / "runs") if src else cache_dir() / "runs"


def schema_dir() -> Path:
    return Path(__file__).resolve().parent / "schema"
