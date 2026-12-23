"""USD assets of a scenario: `nvidia:` (NVIDIA Isaac 6.0 library) and `file:` (your own).

    asset: nvidia:pallet                                   short name from data/nvidia_assets.yaml
    asset: nvidia:Isaac/Props/Dolly/dolly_physics.usd      any path under the 6.0 asset root
    asset: file:assets/machine.usd                         relative to the scenario file (or absolute, ~)
    asset: file:assets/machine.obj                         OBJ/FBX/glTF/GLB/STL, converted to USD

`fac-arena assets sync` (or the launch, before Isaac starts) mirrors NVIDIA assets into
$FAC_ARENA_CACHE/assets/Isaac/6.0, converts meshes, and measures every asset with Kit
(fac_arena_sim.assets). The measurements land in $FAC_ARENA_CACHE/assets/index.json; the
compiler takes footprints from there, so validation, preview and the sim agree.
"""
from __future__ import annotations

import json
import os
import subprocess
import sys
from dataclasses import dataclass, field
from pathlib import Path

import yaml

from .errors import FacArenaError
from .paths import cache_dir

INDEX_FORMAT = "fac_arena.asset_index/1"
USD_EXTS = (".usd", ".usda", ".usdc", ".usdz")
MESH_EXTS = (".obj", ".fbx", ".gltf", ".glb", ".stl")
_ALIASES: dict | None = None


def aliases() -> dict[str, dict]:
    global _ALIASES
    if _ALIASES is None:
        path = Path(__file__).resolve().parent / "data" / "nvidia_assets.yaml"
        _ALIASES = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    return _ALIASES


def mirror_root() -> Path:
    return cache_dir() / "assets" / "Isaac" / "6.0"


def index_path() -> Path:
    return cache_dir() / "assets" / "index.json"


def load_index() -> dict:
    path = index_path()
    if path.is_file():
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            return {}
        if data.get("format") == INDEX_FORMAT:
            return data.get("assets", {})
    return {}


@dataclass
class AssetRef:
    asset: str  # as written in the scenario
    ref: str  # canonical: nvidia:<path> | file:<absolute path>
    kind: str  # nvidia | file
    name: str  # short name for object names and the default semantic label
    alias: dict = field(default_factory=dict)

    @property
    def dynamic_ok(self) -> bool:
        return bool(self.alias.get("dynamic", self.kind == "file"))


def parse(asset: str, base_dir: Path | None) -> AssetRef:
    kind, _, target = asset.partition(":")
    if kind == "nvidia":
        if target in aliases():
            alias = aliases()[target]
            return AssetRef(asset, f"nvidia:{alias['path']}", "nvidia", target, alias)
        if not target.lower().endswith(USD_EXTS):
            near = sorted(aliases())
            raise FacArenaError(f"{asset}: not a known name ({', '.join(near)}) nor a USD path under the asset root")
        return AssetRef(asset, f"nvidia:{target.lstrip('/')}", "nvidia", _stem(target))
    if kind == "file":
        path = Path(os.path.expanduser(target))
        if not path.is_absolute():
            path = (base_dir or Path.cwd()) / path
        path = path.resolve()
        if not path.is_file():
            raise FacArenaError(f"{asset}: file not found: {path}")
        if not path.name.lower().endswith(USD_EXTS + MESH_EXTS):
            raise FacArenaError(f"{asset}: unsupported file type; use USD ({'/'.join(USD_EXTS)}) "
                                f"or a mesh ({'/'.join(MESH_EXTS)})")
        return AssetRef(asset, f"file:{path}", "file", _stem(path.name))
    raise FacArenaError(f"{asset}: expected builtin:, nvidia: or file:")


def _stem(path: str) -> str:
    stem = os.path.splitext(os.path.basename(path))[0].lower()
    return "".join(c if c.isalnum() else "_" for c in stem).strip("_") or "asset"


def lookup(ref: AssetRef, index: dict | None = None) -> tuple[dict | None, bool]:
    """(measurement, synced). Synced: the local USD exists and still matches its source.

    An unsynced NVIDIA short name still has its recorded measurement, so it can be validated
    and previewed; it is downloaded before the sim starts."""
    index = load_index() if index is None else index
    entry = index.get(ref.ref)
    if entry and Path(entry.get("usd", "")).is_file():
        if ref.kind == "file":
            st = Path(ref.ref[5:]).stat()
            if entry.get("mtime") == st.st_mtime and entry.get("bytes") == st.st_size:
                return entry, True
        else:
            return entry, True
    measured = ref.alias.get("measured")
    if measured:
        lo, hi = measured["bbox_min"], measured["bbox_max"]
        return {**measured, "size": [h - l for l, h in zip(lo, hi)], "meters_per_unit": 1.0, "up_axis": "Z"}, False
    return None, False


def isaac_python() -> str:
    return os.path.expanduser(os.environ.get("ISAAC_PYTHON", "~/env_isaac/bin/python3"))


def sync(refs: list[str], *, offline: bool = False, stream=None) -> None:
    """Mirror/convert/measure refs with the Isaac Python worker; raises FacArenaError on failure."""
    if not refs:
        return
    python = isaac_python()
    if not os.path.exists(python):
        raise FacArenaError(f"ISAAC_PYTHON={python} not found; it is needed to download and measure assets "
                            f"(source scripts/env.sh)")
    cmd = [python, "-m", "fac_arena_sim.assets", "--index", str(index_path()), *(["--offline"] if offline else []), *refs]
    stream = stream or sys.stderr
    print(f"fac-arena: syncing {len(refs)} asset(s) with Isaac Sim (first time: download + measure) ...",
          file=stream, flush=True)
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    assert proc.stdout is not None
    for line in proc.stdout:
        if line.startswith("[fac_arena_assets]") or "Error" in line or "error:" in line:
            print(line.rstrip(), file=stream, flush=True)
    if proc.wait() != 0:
        raise FacArenaError(f"asset sync failed (exit {proc.returncode}); see the lines above")
