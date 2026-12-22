"""The runner's ROS 2 side: one rclpy node inside the Isaac process (Phase 0, spike b).

Everything is stamped with the same sim time and published after each app frame:
  /clock                                  every frame
  /<ns>/joint_states                      ros.joint_states_hz
  /<ns>/odom + odom->base on tf_topic     ros.odom_hz (mobile bases; pose relative to the spawn pose)
  /<ns>/<scan topic>, /<ns>/<imu topic>   sensor hz (raycast lidar, IMU; RTX lidars publish via OmniGraph)
  tf_static: world-><prefix>odom (prefixed TF, mobile), world-><prefix><root link> (fixed bases)
Subscriptions: /<ns>/cmd_vel (Twist or TwistStamped), /<ns>/joint_command (sensor_msgs/JointState).
"""
from __future__ import annotations

import math
import threading

import numpy as np

from . import transforms as tf
from .app import log


def _topic(namespace: str, name: str) -> str:
    return name if name.startswith("/") else f"/{namespace}/{name}"


def _stamp(t: float):
    from builtin_interfaces.msg import Time

    sec = math.floor(t)
    return Time(sec=int(sec), nanosec=min(int(round((t - sec) * 1e9)), 999_999_999))


class Rate:
    """Publish schedule in sim time; restarts when the sim clock goes back (reset)."""

    def __init__(self, hz: float):
        self.period = 1.0 / float(hz)
        self.next = 0.0

    def due(self, now: float) -> bool:
        if now + 1e-9 < self.next - self.period:  # clock jumped back
            self.next = 0.0
        if now + 1e-9 >= self.next:
            self.next = max(self.next + self.period, now)
            return True
        return False


class RobotIO:
    def __init__(self, node, robot: dict, group, index: int, sensors: list, qos):
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import Imu, JointState, LaserScan

        self.robot, self.group, self.i = robot, group, index
        ros = robot["ros"]
        self.ns = ros["namespace"]
        self.mobile = robot["base"]["type"] != "fixed"
        self.joint_rate = Rate(ros["joint_states_hz"])
        self.joint_pub = node.create_publisher(JointState, f"/{self.ns}/joint_states", qos) if group.dof_names else None
        self.odom_pub = node.create_publisher(Odometry, f"/{self.ns}/odom", qos) if self.mobile and ros["odom"] else None
        self.odom_rate = Rate(ros["odom_hz"])
        pose = robot["pose"]
        self.origin = (np.array([pose["x"], pose["y"], pose["z"] if not robot["z_auto"] else 0.0]),
                       tf.quat_from_yaw(pose["yaw"]))
        self.scans, self.imus = [], []
        for s in sensors:
            if s.kind == "lidar_2d":
                self.scans.append((s, node.create_publisher(LaserScan, _topic(self.ns, s.spec["topic"]), qos),
                                   Rate(s.spec["hz"])))
            elif s.kind == "imu":
                self.imus.append((s, node.create_publisher(Imu, _topic(self.ns, s.spec["topic"]), qos),
                                  Rate(s.spec["hz"])))
        self.warned: set[str] = set()

    def static_transforms(self) -> list:
        from geometry_msgs.msg import TransformStamped

        ros = self.robot["ros"]
        out = []
        if self.mobile and ros["frame_prefix"]:
            p, q = self.origin
            out.append(_transform(TransformStamped(), "world", ros["odom_frame"], p, q))
        if not self.mobile and self.robot["description"]["root_link"] != "world":
            pose = self.robot["pose"]
            out.append(_transform(TransformStamped(), "world", ros["base_frame"],
                                  [pose["x"], pose["y"], pose["z"]], tf.quat_from_yaw(pose["yaw"])))
        return out


def _transform(msg, parent: str, child: str, p, q):
    msg.header.frame_id, msg.child_frame_id = parent, child
    t = msg.transform.translation
    t.x, t.y, t.z = (float(v) for v in p)
    r = msg.transform.rotation
    r.w, r.x, r.y, r.z = (float(v) for v in q)
    return msg


class RosIO:
    def __init__(self, spec: dict, groups: list, sensors_of: dict[str, list]):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from rosgraph_msgs.msg import Clock
        from tf2_msgs.msg import TFMessage

        self.node = rclpy.create_node("fac_arena_sim")
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.clock_pub = self.node.create_publisher(Clock, "/clock", qos)
        self.now = 0.0
        self.robots: list[RobotIO] = []
        self.tf_pubs: dict[str, object] = {}
        static: dict[str, list] = {}
        by_name = {r["name"]: r for r in spec["robots"]}
        for group in groups:
            for i, name in enumerate(group.names):
                robot = by_name[name]
                rio = RobotIO(self.node, robot, group, i, sensors_of.get(name, []), qos)
                self.robots.append(rio)
                ros = robot["ros"]
                if rio.mobile and ros["tf_topic"] not in self.tf_pubs:
                    self.tf_pubs[ros["tf_topic"]] = self.node.create_publisher(TFMessage, ros["tf_topic"], qos)
                static.setdefault(ros["tf_static_topic"], []).extend(rio.static_transforms())
                self._subscribe(rio)
        self.static_pubs = []
        for topic, transforms in static.items():
            if transforms:
                pub = self.node.create_publisher(TFMessage, topic, latched)
                pub.publish(TFMessage(transforms=transforms))
                self.static_pubs.append(pub)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        threading.Thread(target=self._spin, name="fac_arena_ros", daemon=True).start()
        log(f"ROS 2: {len(self.robots)} robots, tf topics {sorted(self.tf_pubs)}, "
            f"static {sorted(t for t, v in static.items() if v)}")

    def _spin(self) -> None:
        try:
            self.executor.spin()
        except Exception as e:  # noqa: BLE001 -- context shut down at exit
            log(f"ROS executor stopped: {e}")

    # ------------------------------------------------------------ subscriptions

    def _subscribe(self, rio: RobotIO) -> None:
        from geometry_msgs.msg import Twist, TwistStamped
        from sensor_msgs.msg import JointState

        ros = rio.robot["ros"]
        if ros["control"] == "none":
            return
        if rio.mobile and rio.group.kinematic[rio.i]:
            stamped = ros["cmd_vel_type"] == "twist_stamped"

            def on_cmd(msg, rio=rio, stamped=stamped):
                t = msg.twist if stamped else msg
                rio.group.set_cmd_vel(rio.i, t.linear.x, t.linear.y, t.angular.z, self.now)

            self.node.create_subscription(TwistStamped if stamped else Twist, f"/{rio.ns}/cmd_vel", on_cmd, 10)
        if any(t in ("position", "velocity") for t in rio.group.joint_target[rio.i].values()):
            def on_joints(msg, rio=rio):
                rejected = rio.group.set_joint_command(rio.i, list(msg.name), list(msg.position), list(msg.velocity))
                new = [n for n in rejected if n not in rio.warned]
                if new:
                    rio.warned.update(new)
                    log(f"{rio.ns}/joint_command: ignoring {new} (not a joint with a position/velocity target, "
                        f"or no value for its target type)")

            self.node.create_subscription(JointState, f"/{rio.ns}/joint_command", on_joints, 10)

    # ------------------------------------------------------------ publishing (main thread)

    def clock_publishers(self) -> int:
        """Publishers of /clock on this domain, this runner included."""
        return self.node.count_publishers("/clock")

    def publish_clock(self, now: float) -> None:
        from rosgraph_msgs.msg import Clock

        self.now = now
        self.clock_pub.publish(Clock(clock=_stamp(now)))

    def publish(self, now: float, states: dict) -> None:
        """states: group -> Group.read() result (None when physics is not running)."""
        from geometry_msgs.msg import TransformStamped
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import Imu, JointState, LaserScan
        from tf2_msgs.msg import TFMessage

        stamp = _stamp(now)
        tf_out: dict[str, list] = {}
        for rio in self.robots:
            state = states.get(id(rio.group))
            if state is None:
                continue
            i, ros = rio.i, rio.robot["ros"]
            if rio.joint_pub and rio.joint_rate.due(now):
                msg = JointState(name=rio.group.dof_names)
                msg.header.stamp = stamp
                msg.position = state["joint_pos"][i].tolist()
                msg.velocity = state["joint_vel"][i].tolist()
                rio.joint_pub.publish(msg)
            if rio.mobile and rio.odom_rate.due(now):
                p, q = tf.relative(*rio.origin, state["p"][i], state["q"][i])
                qi = tf.qconj(state["q"][i])
                v_body, w_body = tf.rotate(qi, state["v"][i]), tf.rotate(qi, state["w"][i])
                t = _transform(TransformStamped(), ros["odom_frame"], ros["base_frame"], p, q)
                t.header.stamp = stamp
                tf_out.setdefault(ros["tf_topic"], []).append(t)
                if rio.odom_pub:
                    odom = Odometry()
                    odom.header.stamp, odom.header.frame_id, odom.child_frame_id = stamp, ros["odom_frame"], ros["base_frame"]
                    pose = odom.pose.pose
                    pose.position.x, pose.position.y, pose.position.z = (float(v) for v in p)
                    pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z = (float(v) for v in q)
                    tw = odom.twist.twist
                    tw.linear.x, tw.linear.y, tw.linear.z = (float(v) for v in v_body)
                    tw.angular.x, tw.angular.y, tw.angular.z = (float(v) for v in w_body)
                    rio.odom_pub.publish(odom)
            for sensor, pub, rate in rio.scans:
                if not rate.due(now):
                    continue
                ranges = sensor.ranges()
                if ranges is None:
                    continue
                msg = LaserScan()
                msg.header.stamp, msg.header.frame_id = stamp, sensor.spec["frame_id"]
                msg.angle_min, msg.angle_max = float(sensor.angles[0]), float(sensor.angles[-1])
                msg.angle_increment = float(sensor.angles[1] - sensor.angles[0]) if len(sensor.angles) > 1 else 0.0
                msg.scan_time, msg.time_increment = rate.period, 0.0
                msg.range_min, msg.range_max = sensor.range_min, sensor.range_max
                msg.ranges = ranges.tolist()
                pub.publish(msg)
            for sensor, pub, rate in rio.imus:
                if not rate.due(now):
                    continue
                acc, gyro, orient = sensor.read()
                msg = Imu()
                msg.header.stamp, msg.header.frame_id = stamp, sensor.spec["frame_id"]
                o = msg.orientation
                o.w, o.x, o.y, o.z = (float(v) for v in orient)
                msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = (float(v) for v in gyro)
                a = msg.linear_acceleration
                a.x, a.y, a.z = (float(v) for v in acc)
                pub.publish(msg)
        for topic, transforms in tf_out.items():
            self.tf_pubs[topic].publish(TFMessage(transforms=transforms))
