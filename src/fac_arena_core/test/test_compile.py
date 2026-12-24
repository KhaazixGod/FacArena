import json
import math
import shutil

import pytest

from fac_arena_core.compile import compile_run
from fac_arena_core.errors import CompileError

pytestmark = pytest.mark.skipif(shutil.which("xacro") is None, reason="xacro not on PATH (source ROS 2)")


def _errors(scenario, robots):
    with pytest.raises(CompileError) as info:
        compile_run(scenario, robots, write=False)
    return info.value.errors


def test_empty_hall_compiles_and_writes_the_run(tmp_path):
    run_dir, spec = compile_run("empty_hall", out_root=tmp_path)
    assert (run_dir / "run_spec.json").is_file()
    on_disk = json.loads((run_dir / "run_spec.json").read_text())
    assert [r["name"] for r in on_disk["robots"]] == ["amr_1", "amr_2", "arm_1"]
    amr_1, amr_2, arm = on_disk["robots"]
    assert amr_1["pose"] == {"x": 9.0, "y": 13.0, "z": 0.0, "yaw": 0.0} and amr_1["z_auto"]  # from spawn point dock_a
    assert math.isclose(amr_2["pose"]["yaw"], math.pi / 2)
    assert arm["pose"]["z"] == 0.75 and not arm["z_auto"] and arm["import"]["fix_base"]
    assert amr_1["ros"]["tf_topic"] == "/amr_1/tf" and amr_1["ros"]["odom_frame"] == "odom"
    for robot in on_disk["robots"]:
        for path in robot["urdf"].values():
            assert open(path).read().startswith("<")


def test_yaml_pose_drives_the_spawn_pose(robots_file):
    _, spec = compile_run("empty_hall", robots_file([{"name": "amr_1", "profile": "ridgeback",
                                                      "pose": {"x": 7.5, "y": 2.5, "yaw_deg": 180}}]), write=False)
    assert spec["robots"][0]["pose"]["x"] == 7.5 and math.isclose(spec["robots"][0]["pose"]["yaw"], math.pi)


def test_prefixed_tf_mode_prefixes_frames(robots_file):
    _, spec = compile_run("empty_hall", robots_file([{"name": "amr_1", "profile": "ridgeback", "spawn_point": "dock_a"}]),
                          tf_mode="prefixed", write=False)
    ros = spec["robots"][0]["ros"]
    assert (ros["tf_topic"], ros["odom_frame"], ros["base_frame"]) == ("/tf", "amr_1/odom", "amr_1/base_link")
    assert spec["robots"][0]["sensors"][0]["frame_id"] == "amr_1/front_laser"


def test_every_problem_is_reported_at_once(robots_file):
    errors = _errors("empty_hall", robots_file([
        {"name": "amr_1", "profile": "ridgeback", "spawn_point": "nowhere"},
        {"name": "amr_2", "profile": "ridgeback", "pose": {"x": 95.0, "y": 7.0}},
        {"name": "amr_3", "profile": "no_such_profile", "pose": {"x": 5.0, "y": 7.0}},
        {"name": "amr_4", "profile": "ridgeback", "pose": {"x": 36.0, "y": 14.4}},
        {"name": "amr_4", "profile": "ridgeback", "pose": {"x": 6.0, "y": 4.0}},
        {"name": "amr_6", "profile": "ridgeback", "pose": {"x": 30.2, "y": 30.1}},
    ]))
    text = "\n".join(errors)
    assert "spawn_point 'nowhere' is not defined" in text
    assert "'amr_2' at (95.00, 7.00) does not fit inside" in text
    assert "profile 'no_such_profile' not found" in text
    assert "duplicate robot name 'amr_4'" in text
    assert "overlaps object 'pallet_0'" in text
    assert "'amr_6' at (30.20, 30.10) overlaps a pillar" in text


def test_sensor_link_must_exist(robots_file):
    errors = _errors("empty_hall", robots_file([{"name": "amr_1", "profile": "ridgeback", "pose": {"x": 5, "y": 5},
                                                 "overrides": {"sensors": [{"type": "lidar_2d", "link": "rear_laser"}]}}]))
    assert any("link 'rear_laser' is not in the URDF" in e for e in errors)


def test_arm_on_the_workbench_is_not_an_overlap(robots_file):
    _, spec = compile_run("empty_hall", robots_file([{"name": "arm_1", "profile": "so101",
                                                      "pose": {"x": 60.0, "y": 24.0, "z": 0.75}}]), write=False)
    assert spec["robots"][0]["base"]["type"] == "fixed"
    errors = _errors("empty_hall", robots_file([{"name": "arm_1", "profile": "so101", "pose": {"x": 60.0, "y": 24.0}}]))
    assert any("overlaps object 'workbench'" in e for e in errors)
