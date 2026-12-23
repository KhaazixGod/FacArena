"""robot_state_publisher for one arena robot (arena.launch.py includes this once per robot).

    ros2 launch fac_arena_bringup robot.launch.py name:=amr_1 urdf:=runs/<id>/robots/amr_1.urdf

tf_mode namespaced: frames are plain (base_link, ...) and TF goes to /<name>/tf, /<name>/tf_static.
tf_mode prefixed:   frames are <name>/base_link, ... on the global /tf, /tf_static.

ros.control ros2_control (controllers:=<name>.controllers.yaml from compile): also /<name>/controller_manager
on topic_based_ros2_control (its hardware block is in the URDF) and a spawner for joint_state_broadcaster
and controller_names:=a,b. The runner is the other end of /<name>/sim/joint_states and sim/joint_command.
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
    actions = [Node(
        package="robot_state_publisher", executable="robot_state_publisher", namespace=name,
        name="robot_state_publisher", output="log",
        parameters=[{"robot_description": ParameterValue(urdf.read_text(encoding="utf-8"), value_type=str),
                     "use_sim_time": True, "frame_prefix": f"{name}/" if prefixed else ""}],
        remappings=[] if prefixed else [("/tf", "tf"), ("/tf_static", "tf_static")],
    )]
    controllers = LaunchConfiguration("controllers").perform(context)
    if controllers:
        names = [n for n in LaunchConfiguration("controller_names").perform(context).split(",") if n]
        actions += [
            # the parameter file (use_sim_time, update_rate, controller types and parameters) is keyed by
            # /<name>/<node>; the robot_description comes from robot_state_publisher's latched topic
            Node(package="controller_manager", executable="ros2_control_node", namespace=name,
                 name="controller_manager", output="log", parameters=[controllers],
                 remappings=[("~/robot_description", "robot_description")]),
            Node(package="controller_manager", executable="spawner", namespace=name, output="log",
                 arguments=["joint_state_broadcaster", *names, "--controller-manager", f"/{name}/controller_manager"]),
        ]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("name", description="robot name = ROS namespace"),
        DeclareLaunchArgument("urdf", description="URDF with file:// mesh paths (runs/<id>/robots/<name>.urdf)"),
        DeclareLaunchArgument("tf_mode", default_value="namespaced", description="namespaced | prefixed"),
        DeclareLaunchArgument("controllers", default_value="",
                              description="ros2_control parameter file (runs/<id>/robots/<name>.controllers.yaml); "
                                          "empty: no controller_manager"),
        DeclareLaunchArgument("controller_names", default_value="",
                              description="comma-separated controllers to spawn besides joint_state_broadcaster"),
        OpaqueFunction(function=_setup),
    ])
