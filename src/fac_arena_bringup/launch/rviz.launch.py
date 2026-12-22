"""RViz for a robot of a running arena (tf_mode namespaced shows one TF tree per window).

    ros2 launch fac_arena_bringup rviz.launch.py robot:=amr_2 [run:=runs/<id>]

run defaults to the newest folder under runs/ (FAC_ARENA_RUNS or $FAC_ARENA_ROOT/runs).
"""
import json
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context):
    from fac_arena_core import rviz as rvizmod
    from fac_arena_core.paths import runs_dir

    robot = LaunchConfiguration("robot").perform(context) or None
    run = LaunchConfiguration("run").perform(context)
    if run:
        run_dir = Path(run).expanduser().resolve()
    else:
        candidates = sorted((p for p in runs_dir().glob("*/run_spec.json")), key=lambda p: p.stat().st_mtime)
        if not candidates:
            raise RuntimeError(f"no runs under {runs_dir()}; start the arena first or pass run:=<folder>")
        run_dir = candidates[-1].parent
    spec = json.loads((run_dir / "run_spec.json").read_text(encoding="utf-8"))
    text, _fixed = rvizmod.make_config(spec, robot)
    prefixed = spec["options"]["tf_mode"] == "prefixed"
    shown = robot or (spec["robots"][0]["name"] if spec["robots"] else "")
    config = run_dir / ("rviz_all.rviz" if prefixed else f"rviz_{shown}.rviz")
    config.write_text(text, encoding="utf-8")
    remaps = [] if prefixed or not shown else [("/tf", f"/{shown}/tf"), ("/tf_static", f"/{shown}/tf_static")]
    return [Node(package="rviz2", executable="rviz2", name=f"rviz2_{shown or 'all'}", output="log",
                 arguments=["-d", str(config)], parameters=[{"use_sim_time": True}], remappings=remaps)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot", default_value="", description="robot to show (namespaced TF)"),
        DeclareLaunchArgument("run", default_value="", description="run folder; default: the newest one"),
        OpaqueFunction(function=_setup),
    ])
