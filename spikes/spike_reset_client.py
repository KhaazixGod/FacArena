#!/usr/bin/env python3
"""Spike (a) + (b), ROS 2 side (system Python). Driven by run_spike_reset.sh.

1. wait for /arena/probe   -> (b) rclpy inside Isaac publishes across processes
2. drive amr_1 via cmd_vel -> kinematic drive works
3. ResetSimulation         -> (a) robot back at its authored start pose?
4. drive again             -> drive survives the stop/play the reset does
Prints one JSON report.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import String

parser = argparse.ArgumentParser()
parser.add_argument("--timeout", type=float, default=240.0, help="seconds to wait for the simulator")
args = parser.parse_args()

rclpy.init()
node = rclpy.create_node("spike_reset_client")
latest: dict = {}
node.create_subscription(String, "/arena/probe", lambda m: latest.update(json.loads(m.data)), 10)
cmd_pub = node.create_publisher(Twist, "/amr_1/cmd_vel", 10)
report: dict = {}


def spin_for(seconds: float) -> None:
    end = time.time() + seconds
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.02)


def pose() -> list[float]:
    """x, y, z, yaw, sim_time"""
    spin_for(0.3)
    return [*latest["amr_1"], latest["sim_time"]]


def track(label: str, a: list[float], b: list[float], window: tuple[float, float, float],
          v_cmd: float, w_cmd: float) -> None:
    """Achieved/commanded ratios over the commanded window, in *sim* time; plus its RTF."""
    dist, turned = planar_error(a, b)
    sim_start, sim_stop, wall_s = window
    dsim = sim_stop - sim_start
    report[f"{label}_sim_s"] = round(dsim, 3)
    report[f"{label}_rtf"] = round(dsim / wall_s, 3)
    if v_cmd:
        report[f"{label}_speed_ratio"] = round(dist / (v_cmd * dsim), 3)
    if w_cmd:
        report[f"{label}_turn_ratio"] = round(math.radians(turned) / (w_cmd * dsim), 3)


def planar_error(a: list[float], b: list[float]) -> tuple[float, float]:
    dyaw = math.degrees(math.atan2(math.sin(a[3] - b[3]), math.cos(a[3] - b[3])))
    return math.hypot(a[0] - b[0], a[1] - b[1]), abs(dyaw)


def drive(vx: float, vy: float, wz: float, seconds: float) -> tuple[float, float, float]:
    """Command for `seconds` of wall time; returns (sim_start, sim_stop, wall_s) of the window."""
    msg = Twist()
    msg.linear.x, msg.linear.y, msg.angular.z = vx, vy, wz
    cmd_pub.publish(msg)
    spin_for(0.05)
    sim_start, wall_start = latest["sim_time"], time.time()
    end = wall_start + seconds
    while time.time() < end:
        cmd_pub.publish(msg)
        spin_for(0.05)
    sim_stop, wall_stop = latest["sim_time"], time.time()
    cmd_pub.publish(Twist())
    spin_for(0.5)
    return sim_start, sim_stop, wall_stop - wall_start


# 1. (b) probe from the in-process rclpy node
deadline = time.time() + args.timeout
while time.time() < deadline and not latest.get("valid"):
    rclpy.spin_once(node, timeout_sec=0.2)
report["b_probe_received"] = bool(latest.get("valid"))
if not report["b_probe_received"]:
    print(json.dumps(report, indent=2))
    sys.exit(1)
spin_for(2.0)  # let the robot settle on the floor
p0 = pose()
report["start_pose"] = [round(v, 4) for v in p0]
names_types = dict(node.get_service_names_and_types())
report["sim_services"] = sorted(n for n in names_types if "simulation_interfaces" in names_types[n][0])

# 2. drive: pure rotation first (turn rate is exact even while turning), then straight
window = drive(0.0, 0.0, 0.3, 3.0)
p_turn = pose()
track("turn", p0, p_turn, window, 0.0, 0.3)
window = drive(0.5, 0.0, 0.0, 3.0)
p1 = pose()
track("straight", p_turn, p1, window, 0.5, 0.0)
report["moved_m"], report["turned_deg"] = (round(v, 3) for v in planar_error(p0, p1))
report["cmd_msgs_seen_by_sim"] = latest.get("cmd_msgs")

# 3. (a) reset
from simulation_interfaces.srv import ResetSimulation  # noqa: E402

reset_srv = next((n for n in report["sim_services"] if n.endswith("reset_simulation")), "/reset_simulation")
client = node.create_client(ResetSimulation, reset_srv)
report["reset_service_ready"] = client.wait_for_service(timeout_sec=10.0)
started = time.time()
future = client.call_async(ResetSimulation.Request())
rclpy.spin_until_future_complete(node, future, timeout_sec=30.0)
report["reset_call_s"] = round(time.time() - started, 2)
result = future.result()
report["reset_result"] = (result.result.result, result.result.error_message) if result else "timeout"
spin_for(2.5)  # the handler stops, waits a frame, plays again; then the robot settles
p2 = pose()
err_m, err_deg = planar_error(p0, p2)
report["after_reset_error_m"], report["after_reset_error_deg"] = round(err_m, 4), round(err_deg, 3)
report["a_reset_restores_pose"] = err_m < 0.01 and err_deg < 0.5
# use_sim_time consumers (TF buffers, Nav2, the referee) must cope if /clock jumps back
report["sim_time_before_reset"], report["sim_time_after_reset"] = round(p1[4], 2), round(p2[4], 2)
report["clock_restarts_on_reset"] = p2[4] < p1[4]

# 4. drive again after the reset
window = drive(0.5, 0.0, 0.0, 2.0)
p3 = pose()
track("after_reset", p2, p3, window, 0.5, 0.0)
report["moved_after_reset_m"] = round(planar_error(p2, p3)[0], 3)
report["drive_survives_reset"] = report.get("after_reset_speed_ratio", 0) > 0.9

print(json.dumps(report, indent=2))
node.destroy_node()
rclpy.shutdown()
