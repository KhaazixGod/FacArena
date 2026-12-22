"""Spike (a) + (b), simulator side. Run with $ISAAC_PYTHON (see run_spike_reset.sh).

(a) Does simulation_interfaces' ResetSimulation (isaacsim.ros2.sim_control) put a
    robot that the arena authored -- not one spawned through SpawnEntity -- back at
    its start pose, and does the kinematic drive keep working after the reset?
(b) Can a plain rclpy node live inside the Isaac process next to
    isaacsim.ros2.bridge / sim_control (for the arena's own /arena/* topics)?

The scene: a small hall, one Ridgeback at amr_1's start pose. An in-process rclpy
node subscribes /amr_1/cmd_vel (fed into the kinematic drive) and publishes
/arena/probe (JSON ground-truth pose) at ~10 Hz; an OmniGraph publishes /clock.
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import isaac_common as ic  # noqa: E402

parser = argparse.ArgumentParser()
parser.add_argument("--gui", action="store_true")
parser.add_argument("--max-seconds", type=float, default=600.0, help="wall-clock safety limit")
parser.add_argument("--fabric", action="store_true", help="PhysX writes to Fabric instead of USD every step")
args = parser.parse_args()

app = ic.start_app(headless=not args.gui, extensions=("isaacsim.ros2.bridge",), rate_limit=True)

import json  # noqa: E402
import threading  # noqa: E402
import time  # noqa: E402

import omni.timeline  # noqa: E402

# --- (b) rclpy inside the Isaac process ------------------------------------
# Initialise rclpy *before* isaacsim.ros2.sim_control does, without rclpy's own
# SIGINT/SIGTERM handlers: those shut the context down under every executor
# thread (ExternalShutdownException) instead of letting the arena exit cleanly.
import rclpy  # noqa: E402
from rclpy.signals import SignalHandlerOptions  # noqa: E402

rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
ic.enable_extensions(app, ("isaacsim.ros2.sim_control",))  # its rclpy.init() now finds ours

START = (4.0, 3.0, 0.05, 30.0)  # x, y, z, yaw_deg -- what robots.yaml would say

stage = ic.new_stage(app, physics_hz=120.0)
if args.fabric:
    from isaacsim.core.simulation_manager import SimulationManager

    SimulationManager.enable_fabric(True)
    ic.log(f"fabric enabled: {SimulationManager.is_fabric_enabled()}")
ic.build_hall(stage, size=(20.0, 12.0), pillar_spacing=0.0)
usd = ic.cached_urdf_import(ic.RIDGEBACK_URDF, os.path.join(ic.CACHE, "spike", "ridgeback"),
                            fix_base=False, joint_target_type="none")
robot = ic.add_robot(stage, "/World/Robots/amr_1", usd, START[:3], START[3])
ic.bind_frictionless(stage, [robot])
ic.build_clock_graph()
app.update()

drive = ic.KinematicDrive(["/World/Robots/amr_1"])

from geometry_msgs.msg import Twist  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from std_msgs.msg import String  # noqa: E402

ic.log(f"rclpy imported from {os.path.dirname(rclpy.__file__)}")
node = rclpy.create_node("fac_arena_spike")
probe_pub = node.create_publisher(String, "/arena/probe", 10)
cmd_count = {"n": 0}


def on_cmd(msg: Twist) -> None:
    cmd_count["n"] += 1
    drive.set_command(0, msg.linear.x, msg.linear.y, msg.angular.z)


node.create_subscription(Twist, "/amr_1/cmd_vel", on_cmd, 10)
executor = SingleThreadedExecutor()
executor.add_node(node)
threading.Thread(target=executor.spin, daemon=True).start()

timeline = omni.timeline.get_timeline_interface()
timeline.play()
ic.log("playing; waiting for the client")

started = time.time()
frame = 0
while app.is_running() and not ic.STOP.is_set() and time.time() - started < args.max_seconds:
    app.update()
    frame += 1
    if frame % 6:
        continue
    payload = {"sim_time": ic.sim_time(), "playing": timeline.is_playing(), "valid": drive.valid(),
               "physics_steps": drive.steps, "cmd_msgs": cmd_count["n"]}
    if payload["valid"]:
        x, y, z, yaw = drive.poses()[0]
        payload["amr_1"] = [float(x), float(y), float(z), float(yaw)]
    probe_pub.publish(String(data=json.dumps(payload)))

ic.log("exiting")
ic.hard_exit(0)
