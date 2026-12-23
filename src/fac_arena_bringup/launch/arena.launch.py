"""The arena: compile scenario + robots, start Isaac Sim, robot_state_publisher per robot, RViz.

    ros2 launch fac_arena_bringup arena.launch.py scenario:=empty_hall [robots:=my_robots.yaml]
        [gui:=true] [rviz:=true] [tf_mode:=prefixed] [realtime:=false]

The scenario and robot files are validated here, in the launch process, before Isaac Sim
starts: a bad file stops the launch in about a second with every problem listed.
"""
import os
import shlex
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            RegisterEventHandler, Shutdown)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ARGS = [
    ("scenario", "empty_hall", "scenario name (see `fac-arena list`), scenario folder or scenario.yaml"),
    ("robots", "", "robots file with the start poses: a path, or a file name beside the scenario "
                "(robots_8.yaml); empty = robots.yaml next to the scenario"),
    ("gui", "false", "open the Isaac Sim window (headless otherwise)"),
    ("rviz", "false", "open RViz"),
    ("rviz_robot", "", "tf_mode namespaced: the robot RViz shows (default: the first one)"),
    ("tf_mode", "namespaced", "namespaced: /<robot>/tf with plain frames (Nav2 multi-robot) | "
                              "prefixed: global /tf with <robot>/<frame>, one RViz for all robots"),
    ("realtime", "true", "hold the sim to real time; false runs as fast as it can"),
    ("sync_assets", "true", "download and measure missing nvidia:/file: assets before Isaac starts "
                            "(false: fail instead; see `fac-arena assets sync`)"),
    ("isaac_python", os.environ.get("ISAAC_PYTHON", "~/env_isaac/bin/python3"), "Isaac Sim Python interpreter"),
    ("runner_args", "", "extra fac_arena_sim.runner arguments, e.g. --debug"),
]


class ArenaLaunchError(RuntimeError):
    """Raised for bad inputs; ros2 launch prints the message and exits with code 1."""


def _flag(value: str) -> bool:
    if value.lower() in ("1", "true", "yes", "on"):
        return True
    if value.lower() in ("0", "false", "no", "off", ""):
        return False
    raise ArenaLaunchError(f"expected true/false, got '{value}'")


def _setup(context):
    from fac_arena_core import rviz as rvizmod
    from fac_arena_core.compile import compile_run
    from fac_arena_core.errors import CompileError

    def arg(name: str) -> str:
        return LaunchConfiguration(name).perform(context)

    gui, rviz, realtime, tf_mode = _flag(arg("gui")), _flag(arg("rviz")), _flag(arg("realtime")), arg("tf_mode")
    try:
        run_dir, spec = compile_run(arg("scenario"), arg("robots") or None, tf_mode=tf_mode, realtime=realtime, gui=gui,
                                    sync_assets=_flag(arg("sync_assets")))
    except CompileError as e:
        raise ArenaLaunchError("scenario/robots files are not valid -- Isaac Sim was not started\n" + e.report()) from None
    isaac_python = os.path.expanduser(arg("isaac_python"))
    if not os.access(isaac_python, os.X_OK):
        raise ArenaLaunchError(f"isaac_python '{isaac_python}' is not executable (source scripts/env.sh or pass "
                               "isaac_python:=/path/to/env_isaac/bin/python3)")

    spec_path = run_dir / "run_spec.json"
    summary = ", ".join(f"{r['name']}@({r['pose']['x']:g}, {r['pose']['y']:g})" for r in spec["robots"])
    actions = [LogInfo(msg=f"FacArena run {spec['run_id']}: {spec['scenario']['name']}, robots {summary}; "
                           f"spec {spec_path}")]
    actions += [LogInfo(msg=f"warning: {w}") for w in spec["warnings"]]

    cmd = [isaac_python, "-m", "fac_arena_sim.runner", "--spec", str(spec_path)]
    cmd += (["--gui"] if gui else []) + shlex.split(arg("runner_args"))
    isaac = ExecuteProcess(cmd=cmd, name="isaac_sim", output="screen", sigterm_timeout="20",
                           additional_env={"PYTHONUNBUFFERED": "1"})
    actions += [isaac, RegisterEventHandler(OnProcessExit(target_action=isaac,
                                                          on_exit=[Shutdown(reason="Isaac Sim exited")]))]

    robot_launch = Path(get_package_share_directory("fac_arena_bringup")) / "launch" / "robot.launch.py"
    for robot in spec["robots"]:
        args = {"name": robot["name"], "urdf": robot["urdf"]["ros"], "tf_mode": tf_mode}
        rc = robot["ros"].get("ros2_control")
        if rc:
            args.update({"controllers": rc["params_file"], "controller_names": ",".join(rc["controllers"])})
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(robot_launch)),
                                                launch_arguments=args.items()))

    if rviz:
        try:
            text, _fixed = rvizmod.make_config(spec, arg("rviz_robot") or None)
        except ValueError as e:
            raise ArenaLaunchError(str(e)) from None
        shown = spec["robots"][0]["name"] if spec["robots"] else ""
        if tf_mode == "namespaced" and arg("rviz_robot"):
            shown = arg("rviz_robot")
        config = run_dir / ("rviz_all.rviz" if tf_mode == "prefixed" else f"rviz_{shown}.rviz")
        config.write_text(text, encoding="utf-8")
        remaps = [] if tf_mode == "prefixed" or not shown else [("/tf", f"/{shown}/tf"),
                                                                 ("/tf_static", f"/{shown}/tf_static")]
        actions.append(Node(package="rviz2", executable="rviz2", name="rviz2", output="log",
                            arguments=["-d", str(config)], parameters=[{"use_sim_time": True}], remappings=remaps))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(n, default_value=d, description=h) for n, d, h in ARGS]
                             + [OpaqueFunction(function=_setup)])
