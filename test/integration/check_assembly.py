#!/usr/bin/env python3
"""ROS-side checks for a running assembly_cell_demo arena (Phase 2: mobile manipulator and camera).

    python3 test/integration/check_assembly.py [--mm mm_1] [--timeout 120]

Prints one JSON report and exits 0 only if every check passed.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan

from check_empty_hall import tf_chain, yaw_of

# arm, lift and gripper targets; finger_joint2 follows finger_joint1 through a mimic joint
TARGETS = {"openarm_left_joint1": 0.6, "openarm_right_joint4": 1.0, "openarm_body_z_joint": -0.3,
           "openarm_left_finger_joint1": 0.5}


class Checker(Node):
    def __init__(self, mm: str):
        super().__init__("fac_arena_check_assembly")
        self.mm = mm
        self.last: dict[str, object] = {}
        self.stamps: dict[str, list[float]] = {}
        self.cam = f"/{mm}/camera/chest"
        for msg_type, topic in [(Clock, "/clock"), (Odometry, f"/{mm}/odom"), (LaserScan, f"/{mm}/scan"),
                                (Imu, f"/{mm}/imu"), (JointState, f"/{mm}/joint_states"),
                                (Image, f"{self.cam}/image_raw"), (CameraInfo, f"{self.cam}/camera_info"),
                                (JointState, "/arm_1/joint_states"), (LaserScan, "/amr_1/scan")]:
            self.create_subscription(msg_type, topic, lambda m, t=topic: self._store(t, m), 10)
        self.cmd = self.create_publisher(Twist, f"/{mm}/cmd_vel", 10)
        self.joint_cmd = self.create_publisher(JointState, f"/{mm}/joint_command", 10)

    def _store(self, topic: str, msg) -> None:
        self.last[topic] = msg
        stamp = getattr(msg, "header", None)
        if stamp is not None:
            self.stamps.setdefault(topic, []).append(stamp.stamp.sec + stamp.stamp.nanosec * 1e-9)

    def sim_now(self) -> float:
        c = self.last.get("/clock")
        return c.clock.sec + c.clock.nanosec * 1e-9 if c else 0.0

    def spin_sim(self, sim_seconds: float, publish=None, max_wall: float = 90.0) -> None:
        end_wall = time.time() + 0.1
        while time.time() < end_wall:
            rclpy.spin_once(self, timeout_sec=0.01)
        start, wall0, last_pub = self.sim_now(), time.time(), 0.0
        while self.sim_now() - start < sim_seconds and time.time() - wall0 < max_wall:
            if publish and time.time() - last_pub > 0.05:
                publish()
                last_pub = time.time()
            rclpy.spin_once(self, timeout_sec=0.01)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--mm", default="mm_1")
    ap.add_argument("--timeout", type=float, default=120.0)
    args = ap.parse_args()
    checks: dict = {}

    def check(name, ok, **info):
        checks[name] = {"ok": bool(ok), **info}

    rclpy.init()
    node = Checker(args.mm)
    mm, cam = args.mm, node.cam
    need = ["/clock", f"/{mm}/odom", f"/{mm}/scan", f"/{mm}/imu", f"/{mm}/joint_states",
            f"{cam}/image_raw", f"{cam}/camera_info", "/arm_1/joint_states", "/amr_1/scan"]
    t0 = time.time()
    while time.time() - t0 < args.timeout and not all(t in node.last for t in need):
        rclpy.spin_once(node, timeout_sec=0.05)
    missing = [t for t in need if t not in node.last]
    check("topics_up", not missing, missing=missing, waited_s=round(time.time() - t0, 1))
    if missing:
        print(json.dumps({"ok": False, "checks": checks}, indent=2))
        return 1

    # camera: image format and rate per sim second, intrinsics from the 87 deg field of view
    node.stamps.clear()
    node.spin_sim(4.0)
    img: Image = node.last[f"{cam}/image_raw"]
    stamps = node.stamps.get(f"{cam}/image_raw", [])
    rate = (len(stamps) - 1) / (stamps[-1] - stamps[0]) if len(stamps) > 2 and stamps[-1] > stamps[0] else 0.0
    check("camera_image", img.width == 640 and img.height == 480 and img.encoding == "rgb8"
          and img.header.frame_id == "openarm_chest_camera_optical_frame" and len(img.data) == 640 * 480 * 3,
          size=[img.width, img.height], encoding=img.encoding, frame=img.header.frame_id)
    check("camera_rate_15hz", abs(rate - 15.0) < 1.0, per_sim_second=round(rate, 2), images=len(stamps))
    data = bytes(img.data)
    mean = sum(data[::97]) / len(data[::97])
    check("camera_not_blank", 10 < mean < 245, mean_value=round(mean, 1))
    info: CameraInfo = node.last[f"{cam}/camera_info"]
    fx_expected = 320.0 / math.tan(math.radians(87.0) / 2)
    check("camera_info", abs(info.k[0] - fx_expected) < 1.0 and abs(info.k[2] - 320) < 1 and abs(info.k[5] - 240) < 1,
          fx=round(info.k[0], 1), expected_fx=round(fx_expected, 1))

    # arms, lift and gripper follow joint_command (gravity-compensated arms track exactly)
    names, positions = list(TARGETS), list(TARGETS.values())
    node.spin_sim(4.0, publish=lambda: node.joint_cmd.publish(JointState(name=names, position=positions)))
    js: JointState = node.last[f"/{mm}/joint_states"]
    pos = dict(zip(js.name, js.position))
    errors = {j: round(pos.get(j, float("nan")) - v, 4) for j, v in TARGETS.items()}
    check("mm_joint_command", all(abs(e) < 5e-3 for e in errors.values()), errors=errors)
    mimic = pos.get("openarm_left_finger_joint2", float("nan"))
    check("mm_gripper_mimic", abs(mimic - pos.get("openarm_left_finger_joint1", float("nan"))) < 5e-3,
          finger_joint1=round(pos.get("openarm_left_finger_joint1", float("nan")), 4), finger_joint2=round(mimic, 4))

    # the base still drives like a Ridgeback with the arms out
    o0: Odometry = node.last[f"/{mm}/odom"]
    fwd = Twist()
    fwd.linear.x = 0.25
    node.spin_sim(2.0, publish=lambda: node.cmd.publish(fwd))
    for _ in range(3):
        node.cmd.publish(Twist())
    node.spin_sim(0.5)
    o1: Odometry = node.last[f"/{mm}/odom"]
    dx = o1.pose.pose.position.x - o0.pose.pose.position.x
    dyaw = yaw_of(o1.pose.pose.orientation) - yaw_of(o0.pose.pose.orientation)
    check("mm_cmd_vel_forward", abs(dx - 0.5) < 0.03 and abs(dyaw) < 0.02, odom_dx=round(dx, 3), expected=0.5)
    imu: Imu = node.last[f"/{mm}/imu"]
    check("mm_imu_at_rest", abs(imu.linear_acceleration.z - 9.81) < 0.3, accel_z=round(imu.linear_acceleration.z, 3))

    node.destroy_node()
    check("mm_tf_chain", tf_chain(mm, "odom", "openarm_left_ee_link1"), chain="odom->openarm_left_ee_link1")
    rclpy.shutdown()
    report = {"ok": all(c["ok"] for c in checks.values()), "checks": checks}
    print(json.dumps(report, indent=2))
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
