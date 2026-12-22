"""Spike (c): can NVIDIA's Isaac 6.0 assets be mirrored locally and used offline?

For each asset: resolve its full dependency closure through Kit's resolver
(https on S3), mirror every file under $FAC_ARENA_CACHE/assets/<same relative
path>, rewrite absolute asset-root URLs inside the mirrored layers, then check
the local copy resolves with nothing left pointing at the network.

    $ISAAC_PYTHON spikes/spike_assets.py [Isaac/Props/Pallet/pallet.usd ...]
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import isaac_common as ic  # noqa: E402

DEFAULT_ASSETS = [
    "Isaac/Props/Pallet/pallet.usd",
    "Isaac/Props/KLT_Bin/small_KLT.usd",
    "Isaac/Props/Forklift/forklift.usd",
    "Isaac/Props/Conveyors/ConveyorBelt_A05.usd",
    "Isaac/Sensors/NVIDIA/Example_Rotary_2D.usda",
    "Isaac/Environments/Simple_Warehouse/warehouse.usd",
]

parser = argparse.ArgumentParser()
parser.add_argument("assets", nargs="*", default=DEFAULT_ASSETS)
parser.add_argument("--max-mb", type=float, default=800.0, help="skip downloading an asset bigger than this")
args = parser.parse_args()

app = ic.start_app(headless=True)

import concurrent.futures  # noqa: E402
import time  # noqa: E402
import urllib.parse  # noqa: E402
import urllib.request  # noqa: E402

from isaacsim.storage.native import get_assets_root_path  # noqa: E402
from pxr import Sdf, Usd, UsdUtils  # noqa: E402

ROOT = get_assets_root_path().rstrip("/")
LOCAL_ROOT = os.path.join(ic.CACHE, "assets", ROOT.split("/Assets/")[-1])  # .../assets/Isaac/6.0
ic.log(f"asset root: {ROOT}\nlocal mirror: {LOCAL_ROOT}")


def closure(path: str) -> tuple[list[str], list[str]]:
    layers, assets, unresolved = UsdUtils.ComputeAllDependencies(path)
    files = sorted({layer.realPath or layer.identifier for layer in layers} | set(assets))
    return files, list(unresolved)


def http_url(url: str) -> str:
    return urllib.parse.quote(url, safe=":/%")


def size_of(url: str) -> int:
    req = urllib.request.Request(http_url(url), method="HEAD")
    with urllib.request.urlopen(req, timeout=30) as resp:
        return int(resp.headers.get("Content-Length", 0))


def download(url: str) -> int:
    # the resolver hands back URL-encoded paths ("Material%20Library"); layers refer to the decoded name
    local = os.path.join(LOCAL_ROOT, urllib.parse.unquote(url[len(ROOT) + 1:]))
    os.makedirs(os.path.dirname(local), exist_ok=True)
    if not os.path.exists(local):
        tmp = local + ".part"
        urllib.request.urlretrieve(http_url(url), tmp)
        os.replace(tmp, local)
    return os.path.getsize(local)


def rewrite_absolute(local_layer_path: str) -> int:
    """Point absolute asset-root URLs at the mirror; returns how many paths changed."""
    layer = Sdf.Layer.FindOrOpen(local_layer_path)
    if layer is None:
        return 0
    changed = 0

    def remap(p: str) -> str:
        nonlocal changed
        if p.startswith(ROOT):
            changed += 1
            return LOCAL_ROOT + p[len(ROOT):]
        return p

    UsdUtils.ModifyAssetPaths(layer, remap)
    if changed:
        layer.Save()
    return changed


results = []
for rel in args.assets:
    url = f"{ROOT}/{rel}"
    row = {"asset": rel}
    t = time.time()
    files, unresolved = closure(url)
    row["resolve_s"] = round(time.time() - t, 1)
    in_root = [f for f in files if f.startswith(ROOT)]
    foreign = [f for f in files if not f.startswith(ROOT)]
    own_dir = url.rsplit("/", 1)[0]
    row.update(files=len(files), outside_own_folder=sum(not f.startswith(own_dir) for f in in_root),
               foreign=foreign[:5], unresolved=unresolved[:5])
    with concurrent.futures.ThreadPoolExecutor(16) as pool:
        sizes = list(pool.map(size_of, in_root))
    row["size_mb"] = round(sum(sizes) / 1e6, 1)
    if row["size_mb"] > args.max_mb:
        row["skipped"] = f"> {args.max_mb} MB"
        results.append(row)
        ic.log(row)
        continue

    t = time.time()
    with concurrent.futures.ThreadPoolExecutor(16) as pool:
        list(pool.map(download, in_root))
    row["download_s"] = round(time.time() - t, 1)
    local_files = [os.path.join(LOCAL_ROOT, f[len(ROOT) + 1:]) for f in in_root]
    row["rewritten_paths"] = sum(rewrite_absolute(p) for p in local_files if ".usd" in os.path.basename(p))

    local = os.path.join(LOCAL_ROOT, rel)
    local_files_after, local_unresolved = closure(local)
    row["local_network_refs"] = sum(f.startswith(("http://", "https://", "omniverse://")) for f in local_files_after)
    row["local_unresolved"] = local_unresolved[:5]
    t = time.time()
    stage = Usd.Stage.Open(local)
    row["local_open_s"] = round(time.time() - t, 2)
    row["local_prims"] = sum(1 for _ in stage.Traverse())
    row["offline_ok"] = row["local_network_refs"] == 0 and not local_unresolved and row["local_prims"] > 0
    results.append(row)
    ic.log(row)

ic.emit_result({"root": ROOT, "mirror": LOCAL_ROOT, "assets": results})
ic.hard_exit(0)
