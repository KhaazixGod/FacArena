"""ros.control: ros2_control: joint selection, the <ros2_control> block, the controller parameters, and
compile's checks. The ROS 2 packages are faked present or missing, so these run before they are installed."""
import shutil
import xml.etree.ElementTree as ET

import pytest
import yaml

from fac_arena_core import ros2_control as r2c
from fac_arena_core.compile import compile_run
from fac_arena_core.description import parse_structure
from fac_arena_core.errors import CompileError, FacArenaError

JTC = "joint_trajectory_controller/JointTrajectoryController"
ARM = [f"joint_{k}" for k in range(1, 6)]


def _eff(**targets):
    return [{"name": n, "type": "revolute", "target": t} for n, t in targets.items()]


def test_default_joints_are_the_position_targets_without_mimic_joints():
    eff = _eff(j1="position", j2="position", finger_b="position", wheel="velocity", rocker="none")
    urdf = [{"name": n, "mimic": "j2" if n == "finger_b" else None} for n in ("j1", "j2", "finger_b", "wheel", "rocker")]
    assert r2c.select_joints({}, eff, urdf) == ["j1", "j2"]


def test_joint_regexes_pick_joints_and_must_each_match():
    eff = _eff(arm_1="position", arm_2="position", lift="position")
    assert r2c.select_joints({"joints": ["^arm_"]}, eff, []) == ["arm_1", "arm_2"]
    with pytest.raises(FacArenaError, match="matches no movable joint"):
        r2c.select_joints({"joints": ["^arm_", "^gripper$"]}, eff, [])


def test_joints_without_a_position_target_cannot_be_under_ros2_control():
    with pytest.raises(FacArenaError, match=r"\['wheel'\] have no position target"):
        r2c.select_joints({"joints": ["."]}, _eff(arm="position", wheel="velocity"), [])
    with pytest.raises(FacArenaError, match="no joint has a position target"):
        r2c.select_joints({}, _eff(wheel="velocity"), [])


def test_controllers_claim_only_joints_under_ros2_control():
    r2c.check_controllers({"controllers": {"arm": {"type": JTC, "joints": ["a", "b"]}}}, ["a", "b"])
    with pytest.raises(FacArenaError, match=r"\['c'\] are not under ros2_control"):
        r2c.check_controllers({"controllers": {"arm": {"type": JTC, "joints": ["a"], "joint": "c"}}}, ["a"])
    with pytest.raises(FacArenaError, match="added by the arena"):
        r2c.check_controllers({"controllers": {"joint_state_broadcaster": {"type": "x/Y"}}}, ["a"])


def test_urdf_block_names_the_topics_and_each_joint():
    block = ET.fromstring(r2c.urdf_block("arm_1", ["joint_1", "gripper"]))
    hw = block.find("hardware")
    assert block.get("name") == "arm_1" and hw.findtext("plugin") == r2c.PLUGIN
    params = {p.get("name"): p.text for p in hw.findall("param")}
    assert params == {"joint_commands_topic": "/arm_1/sim/joint_command", "joint_states_topic": "/arm_1/sim/joint_states"}
    joints = block.findall("joint")
    assert [j.get("name") for j in joints] == ["joint_1", "gripper"]
    assert [c.get("name") for c in joints[0].findall("command_interface")] == ["position"]
    assert [c.get("name") for c in joints[0].findall("state_interface")] == ["position", "velocity"]


def test_parameters_are_keyed_by_the_namespaced_node_names():
    cfg = {"update_rate": 100, "controllers": {"arm_controller": {"type": JTC, "joints": ARM}}}
    params = r2c.parameters("arm_1", cfg)
    manager = params["/arm_1/controller_manager"]["ros__parameters"]
    assert manager["update_rate"] == 100 and manager["use_sim_time"] is True
    assert manager["arm_controller"] == {"type": JTC}
    assert manager["joint_state_broadcaster"]["type"] == "joint_state_broadcaster/JointStateBroadcaster"
    assert params["/arm_1/arm_controller"]["ros__parameters"] == {"use_sim_time": True, "joints": ARM}


def test_urdf_mimic_joints_are_recorded():
    urdf = """<robot name="g"><link name="a"/><link name="b"/><link name="c"/>
      <joint name="f1" type="revolute"><parent link="a"/><child link="b"/></joint>
      <joint name="f2" type="revolute"><parent link="a"/><child link="c"/><mimic joint="f1" multiplier="1"/></joint>
    </robot>"""
    _, joints, _ = parse_structure(urdf, "g")
    assert [(j["name"], j["mimic"]) for j in joints] == [("f1", None), ("f2", "f1")]


# ------------------------------------------------------------------ compile

needs_xacro = pytest.mark.skipif(shutil.which("xacro") is None, reason="xacro not on PATH (source ROS 2)")
ARM_1 = {"name": "arm_1", "profile": "so101", "pose": {"x": 4.0, "y": 4.0, "z": 0.8},
         "overrides": {"ros": {"control": "ros2_control"}}}


@needs_xacro
def test_compile_adds_the_block_to_the_ros_urdf_only_and_writes_the_parameters(tmp_path, robots_file, monkeypatch):
    monkeypatch.setattr(r2c, "missing_packages", lambda names=r2c.PACKAGES: [])
    run_dir, spec = compile_run("empty_hall", robots_file([ARM_1, dict(ARM_1, name="arm_2", pose={"x": 6, "y": 4})]),
                                out_root=tmp_path)
    for robot in spec["robots"]:
        name, rc = robot["name"], robot["ros"]["ros2_control"]
        assert sorted(rc["joints"]) == sorted(ARM + ["gripper_joint"])  # in URDF order, the gripper first
        assert (rc["joint_states_topic"], rc["joint_commands_topic"]) == (f"/{name}/sim/joint_states",
                                                                          f"/{name}/sim/joint_command")
        ros_urdf = ET.parse(robot["urdf"]["ros"]).getroot()
        assert [b.get("name") for b in ros_urdf.findall("ros2_control")] == [name]
        assert ET.parse(robot["urdf"]["isaac"]).getroot().find("ros2_control") is None
        params = yaml.safe_load(open(rc["params_file"]))
        assert set(params[f"/{name}/controller_manager"]["ros__parameters"]) >= {
            "update_rate", "joint_state_broadcaster", "arm_controller", "gripper_controller"}


@needs_xacro
def test_compile_names_the_missing_packages(robots_file, monkeypatch):
    monkeypatch.setattr(r2c, "missing_packages", lambda names=r2c.PACKAGES: ["controller_manager"])
    with pytest.raises(CompileError) as info:
        compile_run("empty_hall", robots_file([ARM_1]), write=False)
    assert any("controller_manager" in e and "apt install" in e for e in info.value.errors)


@needs_xacro
def test_the_default_so101_keeps_joint_command_and_no_ros2_control_section(robots_file):
    _, spec = compile_run("empty_hall", robots_file([dict(ARM_1, overrides={})]), write=False)
    ros = spec["robots"][0]["ros"]
    assert ros["control"] == "joint_command" and "ros2_control" not in ros
