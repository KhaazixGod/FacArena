"""robot_state_publisher for one arena robot (arena.launch.py includes this once per robot).

    ros2 launch fac_arena_bringup robot.launch.py name:=amr_1 urdf:=runs/<id>/robots/amr_1.urdf

tf_mode namespaced: frames are plain (base_link, ...) and TF goes to /<name>/tf, /<name>/tf_static.
tf_mode prefixed:   frames are <name>/base_link, ... on the global /tf, /tf_static.
"""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _setup(context):
    name = LaunchConfiguration("name").perform(context)
    urdf = Path(LaunchConfiguration("urdf").perform(context)).expanduser()
    tf_mode = LaunchConfiguration("tf_mode").perform(context)
    if tf_mode not in ("namespaced", "prefixed"):
        raise RuntimeError(f"tf_mode must be namespaced or prefixed, got '{tf_mode}'")
    prefixed = tf_mode == "prefixed"
    return [Node(
        package="robot_state_publisher", executable="robot_state_publisher", namespace=name,
        name="robot_state_publisher", output="log",
        parameters=[{"robot_description": ParameterValue(urdf.read_text(encoding="utf-8"), value_type=str),
                     "use_sim_time": True, "frame_prefix": f"{name}/" if prefixed else ""}],
        remappings=[] if prefixed else [("/tf", "tf"), ("/tf_static", "tf_static")],
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("name", description="robot name = ROS namespace"),
        DeclareLaunchArgument("urdf", description="URDF with file:// mesh paths (runs/<id>/robots/<name>.urdf)"),
        DeclareLaunchArgument("tf_mode", default_value="namespaced", description="namespaced | prefixed"),
        OpaqueFunction(function=_setup),
    ])
