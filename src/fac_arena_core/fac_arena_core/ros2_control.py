"""ros.control: ros2_control (docs/PLAN.md, "ROS2 interface của mỗi robot").

The runner publishes /<ns>/sim/joint_states and takes /<ns>/sim/joint_command; between them
topic_based_ros2_control's TopicBasedSystem is the hardware of /<ns>/controller_manager, whose
controllers (e.g. a JointTrajectoryController for MoveIt) the profile lists under ros.ros2_control.
joint_state_broadcaster publishes /<ns>/joint_states for the joints under ros2_control; the runner
keeps publishing the robot's other joints there (wheels, passive joints) and robot_state_publisher
works out mimic joints from the URDF.

This module only builds text and checks names: the <ros2_control> block that goes into the
robot_description and the controller_manager parameter file. arena.launch.py starts the nodes.
"""
from __future__ import annotations

import re
from xml.sax.saxutils import escape, quoteattr

from .errors import FacArenaError

PLUGIN = "topic_based_ros2_control/TopicBasedSystem"
BROADCASTER = "joint_state_broadcaster"
PACKAGES = ("controller_manager", "topic_based_ros2_control", "joint_state_broadcaster")
INSTALL_HINT = ("sudo apt install ros-jazzy-ros2-control ros-jazzy-ros2-controllers, then build "
                "topic_based_ros2_control (vcs import src/external < fac_arena.repos; colcon build); see README")


def missing_packages(names=PACKAGES) -> list[str]:
    """The ROS 2 packages of names that this environment cannot find."""
    try:
        from ament_index_python.packages import PackageNotFoundError, get_package_prefix
    except ImportError:
        return list(names)
    out = []
    for name in names:
        try:
            get_package_prefix(name)
        except (PackageNotFoundError, KeyError, OSError, ValueError):
            out.append(name)
    return out


def select_joints(cfg: dict, effective: list[dict], urdf_joints: list[dict]) -> list[str]:
    """Joints under ros2_control, in URDF order.

    cfg["joints"] (regexes) picks them; by default every joint with a position target. Mimic joints
    stay out: Isaac moves them with the joint they follow and robot_state_publisher computes them.
    """
    mimic = {j["name"] for j in urdf_joints if j.get("mimic")}
    target = {j["name"]: j["target"] for j in effective}
    if cfg.get("joints"):
        try:
            regexes = [re.compile(p) for p in cfg["joints"]]
        except re.error as e:
            raise FacArenaError(f"ros.ros2_control.joints: bad regex ({e})") from e
        chosen = [j["name"] for j in effective if any(r.search(j["name"]) for r in regexes)]
        for p, r in zip(cfg["joints"], regexes):
            if not any(r.search(n) for n in chosen):
                raise FacArenaError(f"ros.ros2_control.joints: {p!r} matches no movable joint")
    else:
        chosen = [n for n, t in target.items() if t == "position"]
    chosen = [n for n in chosen if n not in mimic]
    if not chosen:
        raise FacArenaError("ros.control: ros2_control, but no joint has a position target "
                            "(set joints: rules with target: position, or ros.ros2_control.joints)")
    passive = [n for n in chosen if target[n] != "position"]
    if passive:
        raise FacArenaError(f"ros.ros2_control: joint(s) {passive} have no position target in joints:; "
                            "ros2_control commands positions here")
    return chosen


def check_controllers(cfg: dict, joints: list[str]) -> None:
    """Every controller claims only joints under ros2_control (the hardware exports nothing else)."""
    for name, ctrl in cfg["controllers"].items():
        if name in (BROADCASTER, "controller_manager"):
            raise FacArenaError(f"ros.ros2_control.controllers: '{name}' is added by the arena; pick another name")
        claimed = list(ctrl.get("joints", [])) + ([ctrl["joint"]] if ctrl.get("joint") else [])
        outside = [j for j in claimed if j not in joints]
        if outside:
            raise FacArenaError(f"ros.ros2_control.controllers.{name}: joint(s) {outside} are not under "
                                f"ros2_control (under it: {', '.join(joints)})")


def topics(ns: str) -> dict:
    return {"joint_states_topic": f"/{ns}/sim/joint_states", "joint_commands_topic": f"/{ns}/sim/joint_command"}


def urdf_block(ns: str, joints: list[str]) -> str:
    """The <ros2_control> element for the robot_description (robot_state_publisher's copy only)."""
    t = topics(ns)
    lines = [f"  <ros2_control name={quoteattr(ns)} type=\"system\">",
             "    <hardware>",
             f"      <plugin>{PLUGIN}</plugin>",
             f"      <param name=\"joint_commands_topic\">{escape(t['joint_commands_topic'])}</param>",
             f"      <param name=\"joint_states_topic\">{escape(t['joint_states_topic'])}</param>",
             "    </hardware>"]
    for j in joints:
        lines += [f"    <joint name={quoteattr(j)}>",
                  "      <command_interface name=\"position\"/>",
                  "      <state_interface name=\"position\"/>",
                  "      <state_interface name=\"velocity\"/>",
                  "    </joint>"]
    lines.append("  </ros2_control>")
    return "\n".join(lines) + "\n"


def parameters(ns: str, cfg: dict) -> dict:
    """The parameter file of /<ns>/controller_manager and its controllers (keys are node names)."""
    manager = {"update_rate": int(cfg["update_rate"]), "use_sim_time": True,
               BROADCASTER: {"type": "joint_state_broadcaster/JointStateBroadcaster"}}
    out = {f"/{ns}/controller_manager": {"ros__parameters": manager},
           f"/{ns}/{BROADCASTER}": {"ros__parameters": {"use_sim_time": True}}}
    for name, ctrl in cfg["controllers"].items():
        manager[name] = {"type": ctrl["type"]}
        out[f"/{ns}/{name}"] = {"ros__parameters": {"use_sim_time": True,
                                                    **{k: v for k, v in ctrl.items() if k != "type"}}}
    return out
