"""Phase 2 asset catalog: builtin geometry vs. footprints, asset references and the local index."""
import json
import os

import pytest

from fac_arena_core import assets, catalog
from fac_arena_core.errors import FacArenaError


def _xy_extent(prims):
    lo = [min(p["center"][k] - p["size"][k] / 2 for p in prims) for k in (0, 1)]
    hi = [max(p["center"][k] + p["size"][k] / 2 for p in prims) for k in (0, 1)]
    return lo, hi


@pytest.mark.parametrize("name", sorted(catalog.BUILTINS))
def test_colliding_parts_fill_the_footprint(name):
    """What validation and preview use (footprint, offset) is exactly what the lidar will see."""
    built = catalog.build(f"builtin:{name}", {})
    solid = [p for p in built["primitives"] if p.get("collide", True)]
    assert solid and built["height"] > 0
    (lx, ly), (hx, hy) = _xy_extent(solid)
    fx, fy = built["footprint"]
    ox, oy = built.get("footprint_offset", [0.0, 0.0])
    assert (lx, ly, hx, hy) == pytest.approx((ox - fx / 2, oy - fy / 2, ox + fx / 2, oy + fy / 2), abs=0.011)


def test_charger_plate_is_not_a_collider():
    plate = [p for p in catalog.build("builtin:charger", {})["primitives"] if p.get("name") == "plate"]
    assert plate and plate[0]["collide"] is False


def test_unknown_builtin_param_is_named():
    with pytest.raises(FacArenaError, match="unknown param"):
        catalog.build("builtin:shelf", {"lenght": 2.0})


def test_nvidia_short_names_and_paths(tmp_path):
    ref = assets.parse("nvidia:pallet", None)
    assert ref.kind == "nvidia" and ref.ref.startswith("nvidia:") and ref.ref.endswith((".usd", ".usda", ".usdc", ".usdz"))
    assert ref.name == "pallet"
    path = assets.parse("nvidia:Isaac/Props/Foo/bar_baz.usd", None)
    assert path.ref == "nvidia:Isaac/Props/Foo/bar_baz.usd" and path.name == "bar_baz"
    with pytest.raises(FacArenaError, match="not a known name"):
        assets.parse("nvidia:palet", None)


def test_file_assets_resolve_next_to_the_scenario(tmp_path):
    (tmp_path / "m").mkdir()
    (tmp_path / "m" / "Part-01.obj").write_text("v 0 0 0\n")
    ref = assets.parse("file:m/Part-01.obj", tmp_path)
    assert ref.kind == "file" and ref.ref == f"file:{tmp_path / 'm' / 'Part-01.obj'}" and ref.name == "part_01"
    with pytest.raises(FacArenaError, match="file not found"):
        assets.parse("file:m/missing.usd", tmp_path)
    (tmp_path / "m" / "notes.txt").write_text("x")
    with pytest.raises(FacArenaError, match="unsupported file type"):
        assets.parse("file:m/notes.txt", tmp_path)
    with pytest.raises(FacArenaError, match="expected builtin:"):
        assets.parse("http://example.com/a.usd", tmp_path)


def test_lookup_uses_the_index_and_notices_edited_files(tmp_path):
    src = tmp_path / "part.obj"
    src.write_text("v 0 0 0\n")
    usd = tmp_path / "part.usd"
    usd.write_text("#usda 1.0\n")
    ref = assets.parse(f"file:{src}", None)
    st = src.stat()
    entry = {"usd": str(usd), "mtime": st.st_mtime, "bytes": st.st_size, "bbox_min": [0, 0, 0], "bbox_max": [1, 1, 1]}
    assert assets.lookup(ref, {ref.ref: entry}) == (entry, True)
    src.write_text("v 0 0 0\nv 1 1 1\n")  # edited after the sync: must be synced again
    assert assets.lookup(ref, {ref.ref: entry}) == (None, False)


def test_unsynced_short_name_still_has_its_recorded_size():
    ref = assets.parse("nvidia:klt_bin", None)
    info, synced = assets.lookup(ref, {})
    assert not synced and all(s > 0 for s in info["size"])


def test_index_format_is_checked(tmp_path, monkeypatch):
    monkeypatch.setenv("FAC_ARENA_CACHE", str(tmp_path))
    path = assets.index_path()
    path.parent.mkdir(parents=True)
    path.write_text(json.dumps({"format": "something/else", "assets": {"a": {}}}))
    assert assets.load_index() == {}
    path.write_text(json.dumps({"format": assets.INDEX_FORMAT, "assets": {"a": {"usd": os.devnull}}}))
    assert assets.load_index() == {"a": {"usd": os.devnull}}
