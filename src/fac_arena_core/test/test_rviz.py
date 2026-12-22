import shutil

import pytest
import yaml

from fac_arena_core.compile import compile_run
from fac_arena_core.rviz import make_config

pytestmark = pytest.mark.skipif(shutil.which("xacro") is None, reason="xacro not on PATH (source ROS 2)")


def _displays(text: str) -> dict:
    return {d["Name"]: d for d in yaml.safe_load(text)["Visualization Manager"]["Displays"]}


def test_namespaced_mode_shows_one_robot_in_its_odom_frame():
    _, spec = compile_run("empty_hall", write=False)
    text, fixed = make_config(spec, "amr_2")
    displays = _displays(text)
    assert fixed == "odom"
    assert displays["amr_2 model"]["Description Topic"]["Value"] == "/amr_2/robot_description"
    assert displays["amr_2 model"]["TF Prefix"] == ""
    assert displays["amr_2 lidar"]["Topic"]["Value"] == "/amr_2/scan"
    assert not any(name.startswith("amr_1") for name in displays)


def test_namespaced_arm_uses_the_world_frame():
    _, spec = compile_run("empty_hall", write=False)
    _, fixed = make_config(spec, "arm_1")
    assert fixed == "world"


def test_prefixed_mode_shows_every_robot_in_world():
    _, spec = compile_run("empty_hall", tf_mode="prefixed", write=False)
    text, fixed = make_config(spec)
    displays = _displays(text)
    assert fixed == "world"
    for name in ("amr_1", "amr_2", "arm_1"):
        assert displays[f"{name} model"]["TF Prefix"] == name
    assert {"amr_1 lidar", "amr_2 lidar"} <= displays.keys()


def test_unknown_robot_is_an_error():
    _, spec = compile_run("empty_hall", write=False)
    with pytest.raises(ValueError, match="not in this run"):
        make_config(spec, "amr_9")
