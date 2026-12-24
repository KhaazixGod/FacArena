#!/usr/bin/env python3
"""ROS-side checks for a running empty_hall arena (Phase 1 "done when" criteria).

Run with the system Python while the arena is up (same ROS_DOMAIN_ID):
    python3 test/integration/check_empty_hall.py [--amr amr_1] [--arm arm_1] [--timeout 120]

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
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState, LaserScan
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def ray(scan: LaserScan, angle: float) -> float:
    k = round((angle - scan.angle_min) / scan.angle_increment)
    return scan.ranges[max(0, min(len(scan.ranges) - 1, k))]


class Checker(Node):
    def __init__(self, amr: str, arm: str):
        super().__init__("fac_arena_check", parameter_overrides=[])
        self.amr, self.arm = amr, arm
        self.last: dict[str, object] = {}
        self.counts: dict[str, int] = {}
        self.stamps: dict[str, list[float]] = {}
        latched = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        subs = [(Clock, "/clock", 10), (Odometry, f"/{amr}/odom", 10), (LaserScan, f"/{amr}/scan", 10),
                (Imu, f"/{amr}/imu", 10), (JointState, f"/{amr}/joint_states", 10), (TFMessage, f"/{amr}/tf", 10),
                (JointState, f"/{arm}/joint_states", 10), (TFMessage, f"/{arm}/tf_static", latched)]
        for msg_type, topic, qos in subs:
            self.create_subscription(msg_type, topic, lambda m, t=topic: self._store(t, m), qos)
        self.cmd = self.create_publisher(Twist, f"/{amr}/cmd_vel", 10)
        self.joint_cmd = self.create_publisher(JointState, f"/{arm}/joint_command", 10)

    def _store(self, topic: str, msg) -> None:
        self.last[topic] = msg
        self.counts[topic] = self.counts.get(topic, 0) + 1
        header = getattr(msg, "header", None)
        if header is not None:
            self.stamps.setdefault(topic, []).append(header.stamp.sec + header.stamp.nanosec * 1e-9)

    def sim_now(self) -> float:
        c = self.last.get("/clock")
        return c.clock.sec + c.clock.nanosec * 1e-9 if c else 0.0

    def spin_for(self, wall: float) -> None:
        end = time.time() + wall
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def spin_sim(self, sim_seconds: float, publish=None, max_wall: float = 60.0) -> None:
        """Spin until the sim clock advanced sim_seconds, calling publish() at ~20 Hz wall."""
        self.spin_for(0.1)  # catch up first: /clock may be stale if another node was spun meanwhile
        start, wall0, last_pub = self.sim_now(), time.time(), 0.0
        while self.sim_now() - start < sim_seconds and time.time() - wall0 < max_wall:
            if publish and time.time() - last_pub > 0.05:
                publish()
                last_pub = time.time()
            rclpy.spin_once(self, timeout_sec=0.01)

    def drive(self, twist: Twist, sim_seconds: float) -> None:
        """Hold a twist for sim_seconds, then stop the way teleop does (zero twist) and let it settle."""
        self.spin_sim(sim_seconds, publish=lambda: self.cmd.publish(twist))
        for _ in range(3):
            self.cmd.publish(Twist())
        self.spin_sim(0.5)


def tf_chain(namespace: str, target: str, source: str, timeout: float = 15.0) -> bool:
    """Can target <- source be resolved on /<namespace>/tf (+ tf_static)? Needs robot_state_publisher."""
    node = rclpy.create_node(f"fac_arena_tf_check_{namespace}", cli_args=[
        "--ros-args", "-r", f"/tf:=/{namespace}/tf", "-r", f"/tf_static:=/{namespace}/tf_static"])
    buffer = Buffer()
    listener = TransformListener(buffer, node, spin_thread=False)  # noqa: F841 -- keeps the subscriptions
    end = time.time() + timeout
    ok = False
    while time.time() < end and not ok:
        rclpy.spin_once(node, timeout_sec=0.1)
        ok = buffer.can_transform(target, source, rclpy.time.Time())
    node.destroy_node()
    return ok


def reset_simulation(node: Checker, check, expect_y: float) -> None:
    """ResetSimulation (isaacsim.ros2.sim_control): the robots go back to their spawn, sim time restarts,
    and the arena keeps working afterwards."""
    try:
        from simulation_interfaces.srv import ResetSimulation
    except ImportError:
        check("reset_simulation", True, skipped="simulation_interfaces is not importable (source scripts/env.sh)")
        return
    amr, arm = node.amr, node.arm
    client = node.create_client(ResetSimulation, "/reset_simulation")
    if not client.wait_for_service(timeout_sec=10.0):
        check("reset_simulation", False, error="/reset_simulation not available")
        return
    before = node.sim_now()
    future = client.call_async(ResetSimulation.Request())
    end = time.time() + 30
    while not future.done() and time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    result = future.result() if future.done() else None
    end = time.time() + 20  # the clock restarts from 0; give the robots a sim second to settle
    while time.time() < end and not (1.0 < node.sim_now() < before):
        rclpy.spin_once(node, timeout_sec=0.02)
    odom: Odometry = node.last[f"/{amr}/odom"]
    p = odom.pose.pose.position
    err_m, err_deg = math.hypot(p.x, p.y), abs(math.degrees(yaw_of(odom.pose.pose.orientation)))
    right = ray(node.last[f"/{amr}/scan"], -math.pi / 2)
    joints = dict(zip(node.last[f"/{arm}/joint_states"].name, node.last[f"/{arm}/joint_states"].position))
    ok = (result is not None and result.result.result == 1 and node.sim_now() < before
          and err_m < 0.01 and err_deg < 0.5 and abs(right - expect_y) < 0.05)
    check("reset_simulation", ok,
          result=(result.result.result, result.result.error_message) if result else "timeout",
          sim_time_before=round(before, 2), sim_time_after=round(node.sim_now(), 2),
          odom_error_m=round(err_m, 4), odom_error_deg=round(err_deg, 3), range_to_south_wall=round(right, 3),
          arm_joint_1=round(joints.get("joint_1", float("nan")), 3))

    x0 = node.last[f"/{amr}/odom"].pose.pose.position.x
    forward = Twist()
    forward.linear.x = 0.5
    node.drive(forward, 1.0)
    dx = node.last[f"/{amr}/odom"].pose.pose.position.x - x0
    check("drive_after_reset", 0.4 < dx < 0.6, dx=round(dx, 3), expected=0.5)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--amr", default="amr_1")
    ap.add_argument("--arm", default="arm_1")
    ap.add_argument("--timeout", type=float, default=180.0, help="wall seconds to wait for the arena")
    ap.add_argument("--expect-y", type=float, default=13.0, help="spawn y of --amr (yaw 0): range to the south wall")
    ap.add_argument("--arm-link", default="jaw_tip", help="arm link that world -> link must resolve to")
    ap.add_argument("--quick", action="store_true", help="only topics, spawn pose and TF (no driving)")
    args = ap.parse_args()

    rclpy.init()
    node = Checker(args.amr, args.arm)
    report: dict[str, object] = {"checks": {}}
    checks = report["checks"]

    def check(name: str, ok: bool, **info) -> None:
        checks[name] = {"ok": bool(ok), **info}

    amr, arm = args.amr, args.arm
    need = ["/clock", f"/{amr}/odom", f"/{amr}/scan", f"/{amr}/imu", f"/{amr}/joint_states", f"/{amr}/tf",
            f"/{arm}/joint_states", f"/{arm}/tf_static"]
    wall0 = time.time()
    while time.time() - wall0 < args.timeout and not all(t in node.last for t in need):
        rclpy.spin_once(node, timeout_sec=0.1)
    check("topics_up", all(t in node.last for t in need), missing=[t for t in need if t not in node.last],
          waited_s=round(time.time() - wall0, 1))
    if not checks["topics_up"]["ok"]:
        print(json.dumps(report, indent=2))
        return 1
    # a second simulator on the domain (e.g. a leftover run) interleaves its clock with ours
    clocks = node.count_publishers("/clock")
    check("single_clock_source", clocks == 1, clock_publishers=clocks)
    if not checks["single_clock_source"]["ok"]:
        print(json.dumps(report, indent=2))
        return 1

    # rates over 3 sim seconds: from the messages' own stamps where they have a header (a count over a
    # window is off by a message or two at its ends), else counted against /clock
    node.counts, node.stamps = {}, {}
    t0 = node.sim_now()
    node.spin_sim(3.0)
    dt = max(node.sim_now() - t0, 1e-6)

    def per_sim_second(topic):
        s = node.stamps.get(topic, [])
        if len(s) >= 3 and s[-1] > s[0]:
            return round((len(s) - 1) / (s[-1] - s[0]), 2)
        return round(node.counts.get(topic, 0) / dt, 1)
    rates = {t: per_sim_second(t) for t in need if t != f"/{arm}/tf_static"}
    check("rates", 9.5 <= rates[f"/{amr}/scan"] <= 10.5 and rates[f"/{amr}/odom"] >= 30
          and rates[f"/{arm}/joint_states"] >= 30, per_sim_second=rates)

    # scan sanity at the start pose (dock_a: 9, 13, yaw 0): the south wall is ~13 m to the right
    scan: LaserScan = node.last[f"/{amr}/scan"]
    finite = [r for r in scan.ranges if math.isfinite(r)]
    near = [r for r in finite if r < 0.3]
    right0 = ray(scan, -math.pi / 2)
    check("scan_shape", len(scan.ranges) == 270 and scan.header.frame_id == "front_laser", rays=len(scan.ranges),
          frame=scan.header.frame_id, angle_min=round(scan.angle_min, 3), angle_max=round(scan.angle_max, 3))
    check("scan_no_self_hits", len(near) == 0, rays_under_0_3m=len(near), min_range=round(min(finite), 3) if finite else None,
          finite=len(finite))
    check("spawn_pose_from_yaml", abs(right0 - args.expect_y) < 0.05, range_to_south_wall=round(right0, 3),
          expected=args.expect_y)
    check("amr_tf_chain", tf_chain(amr, "odom", "front_laser") and tf_chain(amr, "odom", "front_left_wheel_link"),
          chains=["odom->front_laser", "odom->front_left_wheel_link"])
    check("arm_tf_chain", tf_chain(arm, "world", args.arm_link), chain=f"world->{args.arm_link}")
    if args.quick:
        report["ok"] = all(c["ok"] for c in checks.values())
        print(json.dumps(report, indent=2))
        return 0 if report["ok"] else 1

    # IMU at rest
    imu: Imu = node.last[f"/{amr}/imu"]
    acc = imu.linear_acceleration
    check("imu_at_rest", abs(acc.z - 9.81) < 0.3 and abs(acc.x) < 0.3 and abs(acc.y) < 0.3,
          accel=[round(acc.x, 3), round(acc.y, 3), round(acc.z, 3)], frame=imu.header.frame_id)

    # odom at start ~ identity
    o: Odometry = node.last[f"/{amr}/odom"]
    p = o.pose.pose.position
    check("odom_start", abs(p.x) < 0.02 and abs(p.y) < 0.02 and abs(yaw_of(o.pose.pose.orientation)) < 0.02,
          xyz=[round(p.x, 4), round(p.y, 4), round(p.z, 4)], frame=o.header.frame_id, child=o.child_frame_id)

    # drive: forward 0.5 m/s for 2 s, then sideways -0.3 m/s for 2 s (mecanum), then turn
    fwd = Twist()
    fwd.linear.x = 0.5
    node.drive(fwd, 2.0)
    o = node.last[f"/{amr}/odom"]
    x_after = o.pose.pose.position.x
    check("cmd_vel_forward", 0.85 < x_after < 1.15, odom_x=round(x_after, 3), expected=1.0)

    side = Twist()
    side.linear.y = -0.3
    scan_before = ray(node.last[f"/{amr}/scan"], -math.pi / 2)
    node.drive(side, 2.0)
    o = node.last[f"/{amr}/odom"]
    scan_after = ray(node.last[f"/{amr}/scan"], -math.pi / 2)
    check("cmd_vel_sideways", -0.7 < o.pose.pose.position.y < -0.5, odom_y=round(o.pose.pose.position.y, 3), expected=-0.6)
    check("scan_follows_robot", 0.45 < scan_before - scan_after < 0.75,
          south_wall_before=round(scan_before, 3), after=round(scan_after, 3))

    turn = Twist()
    turn.angular.z = 0.5
    yaw0 = yaw_of(node.last[f"/{amr}/odom"].pose.pose.orientation)
    node.drive(turn, 2.0)
    yaw1 = yaw_of(node.last[f"/{amr}/odom"].pose.pose.orientation)
    dyaw = math.atan2(math.sin(yaw1 - yaw0), math.cos(yaw1 - yaw0))
    check("cmd_vel_turn", 0.85 < dyaw < 1.15, dyaw=round(dyaw, 3), expected=1.0)

    tfm: TFMessage = node.last[f"/{amr}/tf"]
    check("amr_tf", any(t.header.frame_id == "odom" and t.child_frame_id == "base_link" for t in tfm.transforms),
          pairs=[(t.header.frame_id, t.child_frame_id) for t in tfm.transforms])
    st: TFMessage = node.last[f"/{arm}/tf_static"]
    check("arm_tf_static", any(t.header.frame_id == "world" and t.child_frame_id == "base_link" for t in st.transforms),
          pairs=[(t.header.frame_id, t.child_frame_id) for t in st.transforms])

    # arm: joint_1 -> 0.5 rad, joint_2 -> -0.3 rad
    js: JointState = node.last[f"/{arm}/joint_states"]
    names = list(js.name)
    cmd = JointState(name=["joint_1", "joint_2"], position=[0.5, -0.3])
    node.spin_sim(2.0, publish=lambda: node.joint_cmd.publish(cmd))
    js = node.last[f"/{arm}/joint_states"]
    pos = dict(zip(js.name, js.position))
    check("arm_joint_command", abs(pos.get("joint_1", 9) - 0.5) < 0.05 and abs(pos.get("joint_2", 9) + 0.3) < 0.05,
          joints=names, joint_1=round(pos.get("joint_1", float("nan")), 3), joint_2=round(pos.get("joint_2", float("nan")), 3))

    reset_simulation(node, check, args.expect_y)

    report["ok"] = all(c["ok"] for c in checks.values())
    print(json.dumps(report, indent=2))
    node.destroy_node()
    rclpy.shutdown()
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
