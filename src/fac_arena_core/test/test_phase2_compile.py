"""Phase 2 compile rules: USD objects from the asset index, sensors, physics and the render budget,
and the sample scenarios (validate + preview)."""
import json
import shutil
from pathlib import Path

import pytest
import yaml

from fac_arena_core import assets, preview
from fac_arena_core.compile import compile_run, find_scenario
from fac_arena_core.errors import CompileError

pytestmark = pytest.mark.skipif(shutil.which("xacro") is None, reason="xacro not on PATH (source ROS 2)")

AMR = {"name": "amr_1", "profile": "ridgeback", "pose": {"x": 2.0, "y": 2.0}}
LIDAR = {"type": "lidar_2d", "link": "front_laser", "topic": "scan", "hz": 10, "rays": 90}


def _scenario(tmp_path, objects=(), **extra):
    path = tmp_path / "scen" / "scenario.yaml"
    path.parent.mkdir(exist_ok=True)
    path.write_text(yaml.safe_dump({"name": "t", "hall": {"size": [12, 10]}, "objects": list(objects), **extra}))
    return path


def _compile(scenario, robots):
    return compile_run(str(scenario), robots, write=False)[1]


def _errors(scenario, robots):
    with pytest.raises(CompileError) as info:
        _compile(scenario, robots)
    return info.value.errors


def test_file_asset_footprint_origin_and_scale_come_from_the_index(tmp_path, robots_file):
    scen = _scenario(tmp_path)
    usd = scen.parent / "thing.usda"
    usd.write_text("#usda 1.0\n")
    st = usd.stat()
    index = {f"file:{usd}": {"usd": str(usd), "mtime": st.st_mtime, "bytes": st.st_size, "meters_per_unit": 1.0,
                             "up_axis": "Z", "bbox_min": [-0.2, -0.25, -0.1], "bbox_max": [0.8, 0.25, 0.9]}}
    assets.index_path().parent.mkdir(parents=True, exist_ok=True)
    assets.index_path().write_text(json.dumps({"format": assets.INDEX_FORMAT, "assets": index}))
    try:
        scen = _scenario(tmp_path, [
            {"name": "a", "asset": "file:thing.usda", "pose": {"x": 6, "y": 5, "z": 0.2},
             "params": {"origin": "asset", "scale": 2}},
            {"name": "b", "asset": "file:thing.usda", "pose": {"x": 9, "y": 5}}])
        objs = {o["name"]: o for o in _compile(scen, robots_file([AMR]))["objects"]}
    finally:
        assets.index_path().unlink()

    def extent(o):
        xs, ys = zip(*o["footprint_polygon"])
        return [round(v, 6) for v in (min(xs), max(xs), min(ys), max(ys))]

    # origin: asset puts the asset origin on the pose: the bbox (x 0.3 off centre, scaled x2) follows it
    assert extent(objs["a"]) == [5.6, 7.6, 4.5, 5.5]
    assert objs["a"]["base_z"] == pytest.approx(0.0)  # pose z 0.2, bbox bottom 0.1 x 2 below the origin
    # origin: center stands the bounding box on the pose
    assert extent(objs["b"]) == [8.5, 9.5, 4.75, 5.25] and objs["b"]["base_z"] == 0.0


def test_cameras_get_defaults_and_count_against_the_render_budget(tmp_path, robots_file):
    cams = [LIDAR, {"type": "camera", "name": "front", "link": "front_laser"},
            {"type": "camera", "name": "rear", "link": "front_laser", "enabled": True}]
    robots = robots_file([dict(AMR, overrides={"sensors": cams})])
    spec = _compile(_scenario(tmp_path), robots)
    cam = next(s for s in spec["robots"][0]["sensors"] if s["name"] == "front")
    assert cam["topic"] == "camera/front" and (cam["width"], cam["height"], cam["hz"]) == (640, 480, 15)
    assert any("2 rendered sensors" in w for w in spec["warnings"])
    spec = _compile(_scenario(tmp_path, budget={"rendered_sensors": 2}), robots)
    assert not any("rendered sensors" in w for w in spec["warnings"])


def test_sensor_names_must_be_unique(tmp_path, robots_file):
    cams = [LIDAR, {"type": "camera", "link": "front_laser"}, {"type": "camera", "link": "front_laser"}]
    errors = _errors(_scenario(tmp_path), robots_file([dict(AMR, overrides={"sensors": cams})]))
    assert any("two sensors are named 'camera'" in e for e in errors)


def test_physics_defaults_to_cpu_and_determinism_needs_it(tmp_path, robots_file):
    spec = _compile(_scenario(tmp_path), robots_file([AMR]))
    assert spec["physics"]["device"] == "cpu"
    errors = _errors(_scenario(tmp_path, physics={"deterministic": True, "device": "gpu"}), robots_file([AMR]))
    assert any("deterministic: true needs device: cpu" in e for e in errors)


def test_gravity_compensation_that_matches_no_link_is_a_warning(tmp_path, robots_file):
    robots = robots_file([dict(AMR, overrides={"import": {"gravity_compensation": ["^no_such_link$"]}})])
    spec = _compile(_scenario(tmp_path), robots)
    assert any("matches no link" in w for w in spec["warnings"])


def _samples():
    root = Path(find_scenario("empty_hall")).parent.parent
    for scen in sorted(root.iterdir()):
        for robots in sorted(scen.glob("robots*.yaml")):
            yield pytest.param(scen, robots, id=f"{scen.name}/{robots.name}")


@pytest.mark.parametrize(("scenario", "robots"), list(_samples()))
def test_sample_scenarios_validate_and_preview(scenario, robots, tmp_path):
    needs = [p for p in yaml.safe_load(robots.read_text())["robots"] if p.get("profile") == "openarm_ridgeback"]
    if needs and not Path("~/Projects/openarm_ridgeback_ws/src").expanduser().is_dir():
        pytest.skip("the OpenArm description workspace is not on this machine")
    spec = _compile(scenario / "scenario.yaml", str(robots))
    png = preview.render(spec, tmp_path / "p.png", dpi=40)
    assert png.stat().st_size > 5000


def test_a_relative_robots_file_is_also_looked_for_beside_the_scenario(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)  # robots_8.yaml is not in the current directory
    spec = _compile(find_scenario("logistics_demo"), "robots_8.yaml")
    assert Path(spec["inputs"]["robots"]) == Path(find_scenario("logistics_demo")).parent / "robots_8.yaml"
    assert len(spec["robots"]) == 8
    errors = _errors(find_scenario("logistics_demo"), "robots_9.yaml")
    assert any("robots_9.yaml does not exist" in e for e in errors)
