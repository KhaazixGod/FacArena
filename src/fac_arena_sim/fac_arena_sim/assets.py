"""Asset sync worker (Isaac Python): mirror NVIDIA assets, convert meshes, measure them.

    $ISAAC_PYTHON -m fac_arena_sim.assets --index <index.json> [--offline] <ref>...

A <ref> is one of
  nvidia:<path under the Isaac 6.0 asset root>   e.g. nvidia:Isaac/Props/Pallet/pallet.usd
  file:<absolute path>                           a USD file, or OBJ/FBX/glTF/GLB to convert

For every ref the worker writes an entry to the index (see fac_arena_core.assets):
the local USD to reference, stage units and up axis, the bounding box in metres
(Z up, asset frame), and whether the asset brings its own colliders/rigid bodies.

NVIDIA assets are mirrored with their whole dependency closure into
$FAC_ARENA_CACHE/assets/Isaac/6.0/<same path>, so a scenario runs offline afterwards
(docs/phase0-findings.md, spike c). USD resolves layers, MDL files and textures named in
the layers; the modules and textures that MDL files import themselves (e.g.
`using .::OmniUe4Base import *;`, `texture_2d("./Textures/x.png")`) are followed here.
Usually run through `fac-arena assets sync`, not by hand.
"""
from __future__ import annotations

import argparse
import concurrent.futures
import hashlib
import json
import os
import re
import sys
import time
import urllib.error
import urllib.parse
import urllib.request

INDEX_FORMAT = "fac_arena.asset_index/1"
MESH_EXTS = (".obj", ".fbx", ".gltf", ".glb", ".stl")
USD_EXTS = (".usd", ".usda", ".usdc", ".usdz")


# relative MDL module imports: `using .::A import *;` and `import ..::A::B::*;` (the last part is a name)
_MDL_USING = re.compile(r"^\s*using\s+(\.\.?(?:::\w+)+)\s+import\b", re.M)
_MDL_IMPORT = re.compile(r"^\s*import\s+(\.\.?(?:::\w+)+)::(?:\*|\w+)\s*;", re.M)
# resources an MDL module loads by file path
_MDL_RESOURCE = re.compile(
    r'\b(?:texture_2d|texture_3d|texture_cube|texture_ptex|light_profile|bsdf_measurement)\s*\(\s*"([^"]+)"')


def mdl_dependencies(url: str, text: str) -> set[str]:
    """URLs of the modules and resources an MDL file at url loads by relative path."""
    deps = set()
    for match in list(_MDL_USING.finditer(text)) + list(_MDL_IMPORT.finditer(text)):
        head, *names = match.group(1).split("::")
        deps.add(urllib.parse.urljoin(url, f"{head}/" + "/".join(names) + ".mdl"))
    for match in _MDL_RESOURCE.finditer(text):
        path = match.group(1)
        if path.startswith("/"):  # absolute MDL paths come from the renderer's search paths
            continue
        deps.add(urllib.parse.urljoin(url, path if path.startswith(".") else f"./{path}"))
    return deps


def _log(*parts: object) -> None:
    print("[fac_arena_assets]", *parts, flush=True)


def _http(url: str) -> str:
    return urllib.parse.quote(url, safe=":/%")


class Mirror:
    """NVIDIA asset root (https on S3) -> local mirror with the same relative paths."""

    def __init__(self, cache: str, offline: bool):
        self.offline = offline
        self.local_root = os.path.join(cache, "assets", "Isaac", "6.0")
        self.root = None
        if not offline:
            from isaacsim.storage.native import get_assets_root_path

            self.root = (get_assets_root_path() or "").rstrip("/")
            if not self.root:
                raise RuntimeError("the NVIDIA asset root is not reachable (offline? use --offline for mirrored assets)")

    def local(self, rel: str) -> str:
        return os.path.join(self.local_root, rel)

    def fetch(self, rel: str) -> dict:
        """Mirror rel and everything it depends on; returns {'files': n, 'mb': size}."""
        local = self.local(rel)
        if self.offline:
            if not os.path.isfile(local):
                raise RuntimeError(f"{rel}: not in the local mirror and --offline was given")
            return {"files": 0, "mb": 0.0}
        from pxr import UsdUtils

        url = f"{self.root}/{rel}"
        layers, assets, unresolved = UsdUtils.ComputeAllDependencies(url)
        files = sorted({layer.realPath or layer.identifier for layer in layers} | set(assets))
        in_root = [f for f in files if f.startswith(self.root)]
        if not in_root:
            raise RuntimeError(f"{rel}: not found under {self.root}")
        if unresolved:
            _log(f"{rel}: {len(unresolved)} unresolved dependencies, e.g. {unresolved[0]}")
        with concurrent.futures.ThreadPoolExecutor(16) as pool:
            sizes = list(pool.map(self._download, in_root))
            mdl_files, mdl_mb = self._fetch_mdl_closure(pool, in_root)
        for path in in_root:
            if ".usd" in os.path.basename(path):
                self._rewrite(self._local_of(path))
        return {"files": len(in_root) + mdl_files, "mb": round(sum(sizes) / 1e6 + mdl_mb, 2)}

    def _fetch_mdl_closure(self, pool, have: list[str]) -> tuple[int, float]:
        """Download what the mirrored MDL files import, recursively; returns (files, MB)."""
        seen = {self._local_of(u) for u in have}
        wave = [u for u in have if u.lower().endswith(".mdl")]
        files, size, missing = 0, 0, []
        while wave:
            todo = []
            for url in wave:
                with open(self._local_of(url), encoding="utf-8-sig", errors="replace") as f:
                    text = f.read()
                for dep in sorted(mdl_dependencies(url, text)):
                    if dep.startswith(self.root) and self._local_of(dep) not in seen:
                        seen.add(self._local_of(dep))
                        todo.append(dep)
            wave = []
            for dep, got in zip(todo, pool.map(self._try_download, todo)):
                if got < 0:
                    missing.append(dep[len(self.root) + 1:])
                    continue
                files, size = files + 1, size + got
                if dep.lower().endswith(".mdl"):
                    wave.append(dep)
        if missing:
            _log(f"{len(missing)} file(s) named in MDL modules are not on the server, e.g. {missing[0]}")
        return files, size / 1e6

    def _try_download(self, url: str) -> int:
        try:
            return self._download(url)
        except urllib.error.HTTPError as e:
            if e.code in (403, 404):  # S3 answers 403 for a missing key
                return -1
            raise

    def _local_of(self, url: str) -> str:
        # Kit's resolver hands back URL-encoded paths ("Material%20Library"); layers use the decoded names
        return os.path.join(self.local_root, urllib.parse.unquote(url[len(self.root) + 1:]))

    def _download(self, url: str) -> int:
        local = self._local_of(url)
        if not os.path.exists(local):
            os.makedirs(os.path.dirname(local), exist_ok=True)
            tmp = f"{local}.part{os.getpid()}"
            urllib.request.urlretrieve(_http(url), tmp)
            os.replace(tmp, local)
        return os.path.getsize(local)

    def _rewrite(self, local_layer: str) -> None:
        """Absolute asset-root URLs inside a mirrored layer -> the mirror."""
        from pxr import Sdf, UsdUtils

        layer = Sdf.Layer.FindOrOpen(local_layer)
        if layer is None:
            return
        changed = 0

        def remap(p: str) -> str:
            nonlocal changed
            if p.startswith(self.root):
                changed += 1
                return self.local_root + urllib.parse.unquote(p[len(self.root):])
            return p

        UsdUtils.ModifyAssetPaths(layer, remap)
        if changed:
            layer.Save()


def convert_mesh(app, src: str, cache: str) -> str:
    """OBJ/FBX/glTF/GLB/STL -> USD with omni.kit.asset_converter, cached by content hash."""
    import asyncio

    digest = hashlib.sha256(open(src, "rb").read()).hexdigest()[:16]
    out = os.path.join(cache, "assets", "converted", digest, os.path.splitext(os.path.basename(src))[0] + ".usd")
    if os.path.isfile(out):
        return out
    import omni.kit.app

    manager = omni.kit.app.get_app().get_extension_manager()
    manager.set_extension_enabled_immediate("omni.kit.asset_converter", True)
    import omni.kit.asset_converter as converter

    ctx = converter.AssetConverterContext()
    ctx.ignore_materials = False
    ctx.single_mesh = False
    ctx.use_meter_as_world_unit = True
    os.makedirs(os.path.dirname(out), exist_ok=True)
    task = converter.get_instance().create_converter_task(src, out, None, ctx)
    future = asyncio.ensure_future(task.wait_until_finished())
    for _ in range(36000):  # up to ~10 min of app updates
        app.update()
        if future.done():
            break
    if not future.done() or not future.result():
        raise RuntimeError(f"{src}: conversion to USD failed: {task.get_error_message() if future.done() else 'timeout'}")
    return out


def measure(usd_path: str) -> dict:
    """Units, up axis, bounding box (metres, Z up, asset frame) and physics content of a USD file."""
    from pxr import Usd, UsdGeom, UsdPhysics

    stage = Usd.Stage.Open(usd_path)
    if stage is None:
        raise RuntimeError(f"{usd_path}: cannot open")
    root = stage.GetDefaultPrim()
    if not root:
        top = [p for p in stage.GetPseudoRoot().GetChildren()]
        root = top[0] if len(top) == 1 else stage.GetPseudoRoot()
    mpu = float(UsdGeom.GetStageMetersPerUnit(stage) or 0.01)
    up = str(UsdGeom.GetStageUpAxis(stage))
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render],
                              useExtentsHint=True)
    rng = cache.ComputeWorldBound(root).ComputeAlignedRange()
    if rng.IsEmpty():
        raise RuntimeError(f"{usd_path}: no renderable geometry (empty bounding box)")
    lo, hi = list(rng.GetMin()), list(rng.GetMax())
    if up == "Y":  # rotate +90 deg about X: (x, y, z) -> (x, -z, y)
        lo, hi = [lo[0], -hi[2], lo[1]], [hi[0], -lo[2], hi[1]]
    lo, hi = [v * mpu for v in lo], [v * mpu for v in hi]
    meshes = collision = rigid = articulation = instances = faces = 0
    for prim in Usd.PrimRange(root, Usd.TraverseInstanceProxies()):
        if prim.IsInstance():
            instances += 1
        if prim.IsA(UsdGeom.Mesh):
            meshes += 1
            counts = UsdGeom.Mesh(prim).GetFaceVertexCountsAttr().Get()
            faces += len(counts) if counts else 0
        collision += prim.HasAPI(UsdPhysics.CollisionAPI)
        rigid += prim.HasAPI(UsdPhysics.RigidBodyAPI)
        articulation += prim.HasAPI(UsdPhysics.ArticulationRootAPI)
    return {
        "usd": usd_path, "root_prim": str(root.GetPath()) if root.GetPath().pathString != "/" else "",
        "meters_per_unit": mpu, "up_axis": up,
        "bbox_min": [round(v, 5) for v in lo], "bbox_max": [round(v, 5) for v in hi],
        "size": [round(h - l, 4) for l, h in zip(lo, hi)],
        "meshes": meshes, "faces": faces, "instances": instances,
        "colliders": collision, "rigid_bodies": rigid, "articulations": articulation,
    }


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("refs", nargs="+")
    ap.add_argument("--index", required=True, help="asset index JSON to update")
    ap.add_argument("--offline", action="store_true", help="only measure what is already mirrored")
    args = ap.parse_args(argv)
    cache = os.environ.get("FAC_ARENA_CACHE", os.path.expanduser("~/.cache/fac_arena"))

    from isaacsim import SimulationApp

    app = SimulationApp({"headless": True, "disable_viewport_updates": True})
    failures = 0
    try:
        index = {"format": INDEX_FORMAT, "assets": {}}
        if os.path.isfile(args.index):
            loaded = json.load(open(args.index, encoding="utf-8"))
            if loaded.get("format") == INDEX_FORMAT:
                index = loaded
        mirror = None
        for ref in args.refs:
            kind, _, target = ref.partition(":")
            t0 = time.time()
            try:
                if kind == "nvidia":
                    mirror = mirror or Mirror(cache, args.offline)
                    fetched = mirror.fetch(target)
                    entry = measure(mirror.local(target))
                    entry.update(source=f"{mirror.root or 'offline'}/{target}", downloaded=fetched)
                elif kind == "file":
                    ext = os.path.splitext(target)[1].lower()
                    usd = convert_mesh(app, target, cache) if ext in MESH_EXTS else target
                    if ext not in MESH_EXTS + USD_EXTS:
                        raise RuntimeError(f"{target}: unsupported file type '{ext}' "
                                           f"(USD {'/'.join(USD_EXTS)} or meshes {'/'.join(MESH_EXTS)})")
                    entry = measure(usd)
                    st = os.stat(target)
                    entry.update(source=target, mtime=st.st_mtime, bytes=st.st_size, converted=usd != target)
                else:
                    raise RuntimeError(f"{ref}: expected nvidia:<path> or file:<path>")
            except Exception as e:  # noqa: BLE001 -- report every asset, fail at the end
                failures += 1
                _log(f"FAILED {ref}: {e}")
                continue
            entry["synced_at"] = time.strftime("%Y-%m-%dT%H:%M:%S")
            index["assets"][ref] = entry
            size = " x ".join(f"{v:.2f}" for v in entry["size"])
            _log(f"ok {ref}: {size} m, {entry['colliders']} colliders, {entry['rigid_bodies']} rigid bodies "
                 f"({time.time() - t0:.1f}s)")
            tmp = args.index + ".tmp"
            os.makedirs(os.path.dirname(os.path.abspath(args.index)), exist_ok=True)
            with open(tmp, "w", encoding="utf-8") as f:
                json.dump(index, f, indent=1, sort_keys=True)
            os.replace(tmp, args.index)
    finally:
        sys.stdout.flush()
        os._exit(1 if failures else 0)  # skip Kit's slow teardown


if __name__ == "__main__":
    sys.exit(main())
