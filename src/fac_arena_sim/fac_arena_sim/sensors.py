"""Robot sensors from the profile: 2D lidar (PhysX raycast by default, RTX on request) and IMU.

Raycast lidars and IMUs are read by ros_io and published with rclpy (Phase 0, spike d:
8 raycast lidars keep RTF 0.90, 8 RTX lidars only 0.31). RTX lidars publish through an
OmniGraph ROS2RtxLidarHelper, which uses the same sim time. The IMU is computed from the
articulation's link state (see Imu) rather than Isaac's IMUSensor.
"""
from __future__ import annotations

import math
import os

import numpy as np

from . import transforms as tf
from .app import log
from .robots import link_prim


def _np(value) -> np.ndarray:
    return np.asarray(value.numpy() if hasattr(value, "numpy") else value)


class RaycastLidar:
    """2D lidar from PhysX raycasts (isaacsim.sensors.experimental.physics.RaycastSensor).

    Gated casting (Phase 2): a registered RaycastSensor casts all its rays on every physics step
    (120 Hz), while a scan is published at `hz` (10 Hz). ros_io arms the sensor one frame before a
    scan is due and disarms it once the scan is read, so it casts on ~2 of every 12 steps:
    8 lidars x 270 rays went from ~5.9 to ~1 ms/frame. Registering a sensor costs ~10 us.

    Two Isaac 6.0 quirks are handled here (Phase 1 findings):
    - the reading's "depths" are always min_range; ranges come from |hit_positions| (sensor frame)
    - rays that start inside the robot's own colliders (lidars mounted in a chassis recess, which
      a convex collision hull fills) report a hit at min_range. self_filter() moves the origin of
      every ray that hits its own robot out past the robot, so the robot is transparent to its own
      lidar along those rays, like a laser self-filter on a real robot.
    """

    kind = "lidar_2d"

    def __init__(self, stage, robot: dict, robot_path: str, sensor: dict):
        from isaacsim.sensors.experimental.physics import Raycast, RaycastSensor

        mount = link_prim(stage, robot_path, sensor["link"])
        if mount is None:
            raise RuntimeError(f"{robot['name']}: link prim '{sensor['link']}' not found for sensor '{sensor['name']}'")
        self.robot, self.spec, self.robot_path = robot["name"], sensor, robot_path
        self.range_min, self.range_max = (float(v) for v in sensor["range"])
        fov = math.radians(sensor["fov_deg"])
        n = int(sensor["rays"])
        # angle_increment * (n - 1) == fov, rays counter-clockwise from -fov/2 (REP 103 / LaserScan)
        self.angles = np.linspace(-fov / 2, fov / 2, n) if n > 1 else np.zeros(1)
        self.directions = np.stack([np.cos(self.angles), np.sin(self.angles), np.zeros(n)], axis=1)
        self.offsets = np.zeros(n)  # per-ray origin shift along the ray (self filter)
        self._own_rays: set[int] = set()
        # rays start at origin + dir * min_range, which also keeps them out of the sensor's own housing
        self.path = f"{mount}/fac_arena_{sensor['name']}"
        self.debug = os.environ.get("FAC_ARENA_DEBUG_RAYS") == "1"
        self.self_filter_enabled = bool(sensor.get("self_filter", True))
        self.sensor = RaycastSensor(Raycast.create(
            self.path, ray_origins=np.zeros_like(self.directions), ray_directions=self.directions,
            min_range=self.range_min, max_range=self.range_max, translations=[[0.0, 0.0, 0.0]],
            report_hit_prim_paths=self.self_filter_enabled or self.debug))
        self.period = 1.0 / float(sensor["hz"])
        self.gated = True  # RosIO turns this off when scans are due (nearly) every frame

    def arm(self) -> None:
        """Register the C++ sensor: it casts on every physics step from now on (idempotent, ~10 us)."""
        self.sensor._ensure_sensor()  # private in Isaac 6.0.0.1; get_sensor_reading() would also register

    def disarm(self) -> None:
        """Unregister the C++ sensor until the next arm(): no raycasts on the steps in between."""
        if self.gated:
            self.sensor.reset()

    def _hits(self):
        data = self.sensor.get_data()
        pos = _np(data["hit_positions"]).astype(np.float64).reshape(-1, 3)
        if pos.shape[0] != self.angles.shape[0]:
            return None, None  # no reading yet (first steps after play)
        return np.linalg.norm(pos, axis=1), [str(p) for p in data.get("hit_prim_paths", [])]

    def ranges(self) -> np.ndarray | None:
        r, prims = self._hits()
        if r is None:
            return None
        if self.debug and self.offsets.any() and not getattr(self, "_dumped", False):
            self._dumped = True
            attr = self.sensor_prim_origins()
            near = [k for k in range(len(r)) if 0 < r[k] < 0.1]
            log(f"DEBUG {self.robot}: rays still under 0.1 m: {[(k, round(math.degrees(self.angles[k]), 1), round(self.offsets[k], 3), prims[k] if k < len(prims) else '?') for k in near][:12]}")
            for k in range(0, len(r), 15):
                log(f"DEBUG {self.robot} ray {k:3d} {math.degrees(self.angles[k]):7.1f} deg offset {self.offsets[k]:.3f} "
                    f"authored {attr[k] if attr is not None else '?'} |hit| {r[k]:.3f} prim {prims[k] if k < len(prims) else '?'}")
        # a miss reports the sensor origin; LaserScan wants +inf for "nothing within range"
        hit = (r > 1e-6) & (r < self.range_max)
        return np.where(hit, np.maximum(r, self.range_min), np.inf).astype(np.float32)

    def own(self, prim: str) -> bool:
        return prim == self.robot_path or prim.startswith(self.robot_path + "/")

    def collect_own_hits(self) -> None:
        """Remember rays that hit this robot (called on a few frames while the robot settles)."""
        r, prims = self._hits()
        if r is not None and len(prims) == len(r):
            self._own_rays.update(k for k, prim in enumerate(prims) if self.own(prim))

    def self_filter(self, stage) -> int:
        """Call once physics runs and the robot still stands at its spawn pose; returns rays changed.

        For each ray that hits this robot, cast back from 3 m out along the ray and move the ray's
        origin just past the robot's outermost surface on that line. Takes effect on the next play.
        """
        if not self.self_filter_enabled:
            return 0
        import carb
        from omni.physx import get_physx_scene_query_interface
        from pxr import Usd, UsdGeom

        r, prims = self._hits()
        if r is None or len(prims) != len(r):
            log(f"WARNING {self.robot}/{self.spec['name']}: no raycast reading yet, self filter skipped")
            return 0
        self.collect_own_hits()
        own_rays = sorted(self._own_rays)
        if not own_rays:
            return 0
        p, q = tf.from_gf_matrix(UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(
            stage.GetPrimAtPath(self.path)))
        query, reach = get_physx_scene_query_interface(), 3.0
        for k in own_rays:
            d = tf.rotate(q, self.directions[k])
            start = p + d * reach
            hits: list[float] = []

            seen: list = []

            def report(hit, hits=hits, seen=seen) -> bool:
                seen.append((str(hit.rigid_body), str(hit.collision), round(float(hit.distance), 3)))
                if self.own(str(hit.rigid_body)) or self.own(str(hit.collision)):
                    hits.append(float(hit.distance))
                return True

            query.raycast_all(carb.Float3(*start), carb.Float3(*(-d)), reach, report)
            if hits:
                self.offsets[k] = max(0.0, reach - min(hits)) + 0.005
            elif self.debug:
                log(f"DEBUG {self.robot} ray {k} ({math.degrees(self.angles[k]):.1f} deg) hit {prims[k]} at "
                    f"{r[k]:.3f} m but the reverse cast saw {seen}; sensor at {np.round(p, 3).tolist()}")
        moved = self.offsets[self.offsets > 0]
        if len(moved):
            log(f"{self.robot}/{self.spec['name']}: {len(moved)}/{len(r)} rays hit the robot itself; their origins "
                f"move out {moved.min():.2f}-{moved.max():.2f} m (self filter)")
        return len(moved)

    def sensor_prim_origins(self):
        import omni.usd

        attr = omni.usd.get_context().get_stage().GetPrimAtPath(self.path).GetAttribute("rayOrigins")
        value = attr.Get() if attr else None
        return [tuple(round(float(c), 3) for c in v) for v in value] if value is not None else None

    def apply_offsets(self, stage) -> None:
        """Author the shifted ray origins (and stop resolving hit prims). Call while stopped."""
        from pxr import Vt

        prim = stage.GetPrimAtPath(self.path)
        origins = self.directions * self.offsets[:, None]
        prim.GetAttribute("rayOrigins").Set(Vt.Vec3fArray([tuple(map(float, o)) for o in origins]))
        prim.GetAttribute("reportHitPrimPaths").Set(bool(self.debug))


class RtxLidar:
    """`engine: rtx`: rendered lidar, published by an OmniGraph helper (one render product each)."""

    kind = "lidar_2d_rtx"

    def __init__(self, stage, robot: dict, robot_path: str, sensor: dict, namespace: str):
        import omni.graph.core as og
        import usdrt.Sdf
        from isaacsim.sensors.experimental.rtx import Lidar

        mount = link_prim(stage, robot_path, sensor["link"])
        if mount is None:
            raise RuntimeError(f"{robot['name']}: link prim '{sensor['link']}' not found for sensor '{sensor['name']}'")
        self.robot, self.spec = robot["name"], sensor
        lidar = Lidar.create(path=f"{mount}/fac_arena_{sensor['name']}", config=sensor.get("rtx_config",
                                                                                            "Example_Rotary_2D"))
        self.path = str(next(iter(lidar.paths)))
        keys = og.Controller.Keys
        og.Controller.edit(
            {"graph_path": f"/World/Graphs/{robot['name']}_{sensor['name']}", "evaluator_name": "execution"},
            {
                keys.CREATE_NODES: [
                    ("Tick", "omni.graph.action.OnPlaybackTick"),
                    ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                    ("RunOnce", "isaacsim.core.nodes.OgnIsaacRunOneSimulationFrame"),
                    ("RenderProduct", "isaacsim.core.nodes.IsaacCreateRenderProduct"),
                    ("Scan", "isaacsim.ros2.bridge.ROS2RtxLidarHelper"),
                ],
                keys.CONNECT: [
                    ("Tick.outputs:tick", "RunOnce.inputs:execIn"),
                    ("RunOnce.outputs:step", "RenderProduct.inputs:execIn"),
                    ("RenderProduct.outputs:execOut", "Scan.inputs:execIn"),
                    ("RenderProduct.outputs:renderProductPath", "Scan.inputs:renderProductPath"),
                    ("Context.outputs:context", "Scan.inputs:context"),
                ],
                keys.SET_VALUES: [
                    ("Context.inputs:useDomainIDEnvVar", True),
                    ("RenderProduct.inputs:cameraPrim", [usdrt.Sdf.Path(self.path)]),
                    ("Scan.inputs:type", "laser_scan"),
                    ("Scan.inputs:topicName", sensor["topic"]),
                    ("Scan.inputs:nodeNamespace", namespace),
                    ("Scan.inputs:frameId", sensor["frame_id"]),
                ],
            },
        )


class Camera:
    """Rendered RGB(-D) camera: a USD camera on the URDF optical frame, images published by OmniGraph.

    Topics (in the robot's namespace): <topic>/image_raw (rgb8), <topic>/camera_info and, with depth,
    <topic>/depth/image_raw (32FC1, metres).

    Cost (Phase 2, RTX 3070 Ti, Isaac 6.0 RealTimePathTracing): a render product renders on every app
    frame whatever its publish rate; the first camera adds ~10 ms per frame (it starts the RTX render
    pipeline), each further one ~5-9 ms, nearly independent of resolution (320x240 to 1280x720).
    Rendering only the published frames is not possible in 6.0: toggling the render product's
    hydra texture (set_updates_enabled) crashes DLSS ray reconstruction (NGX CreateFeature
    0xbad00002), with or without the DL denoiser, and a per-texture hydraTickRate is ignored.
    """

    kind = "camera"
    APERTURE_MM = 20.955  # USD's default horizontal aperture; the focal length sets the field of view

    def __init__(self, stage, robot: dict, robot_path: str, sensor: dict, namespace: str, render_hz: float = 60.0):
        import omni.graph.core as og
        import usdrt.Sdf
        from pxr import Gf, UsdGeom

        mount = link_prim(stage, robot_path, sensor["link"])
        if mount is None:
            raise RuntimeError(f"{robot['name']}: link prim '{sensor['link']}' not found for sensor '{sensor['name']}'")
        self.robot, self.spec = robot["name"], sensor
        cam = UsdGeom.Camera.Define(stage, f"{mount}/fac_arena_{sensor['name']}")
        # ROS optical frame: z forward, y down. USD cameras look along -z with y up: turn 180 deg about x.
        UsdGeom.Xformable(cam.GetPrim()).AddRotateXOp().Set(180.0)
        w, h = int(sensor["width"]), int(sensor["height"])
        cam.CreateHorizontalApertureAttr().Set(self.APERTURE_MM)
        cam.CreateVerticalApertureAttr().Set(self.APERTURE_MM * h / w)
        cam.CreateFocalLengthAttr().Set(self.APERTURE_MM / 2.0 / math.tan(math.radians(sensor["hfov_deg"]) / 2.0))
        cam.CreateClippingRangeAttr().Set(Gf.Vec2f(*map(float, sensor["range"])))
        self.path = str(cam.GetPath())
        skip = max(0, round(render_hz / float(sensor["hz"])) - 1)
        self.hz = render_hz / (skip + 1)
        if abs(self.hz - float(sensor["hz"])) > 0.5:
            log(f"{robot['name']}/{sensor['name']}: {sensor['hz']:g} Hz is not a whole fraction of the "
                f"{render_hz:g} Hz render rate; publishing at {self.hz:g} Hz")
        topic = sensor["topic"].rstrip("/")
        publishers = [("Color", "isaacsim.ros2.bridge.ROS2CameraHelper", "rgb", f"{topic}/image_raw"),
                      ("Info", "isaacsim.ros2.bridge.ROS2CameraInfoHelper", None, f"{topic}/camera_info")]
        if sensor.get("depth"):
            publishers.append(("Depth", "isaacsim.ros2.bridge.ROS2CameraHelper", "depth", f"{topic}/depth/image_raw"))
        nodes = [("Tick", "omni.graph.action.OnPlaybackTick"), ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                 ("RunOnce", "isaacsim.core.nodes.OgnIsaacRunOneSimulationFrame"),
                 ("RenderProduct", "isaacsim.core.nodes.IsaacCreateRenderProduct")]
        connect = [("Tick.outputs:tick", "RunOnce.inputs:execIn"),
                   ("RunOnce.outputs:step", "RenderProduct.inputs:execIn")]
        values = [("Context.inputs:useDomainIDEnvVar", True),
                  ("RenderProduct.inputs:cameraPrim", [usdrt.Sdf.Path(self.path)]),
                  ("RenderProduct.inputs:width", w), ("RenderProduct.inputs:height", h)]
        for node, node_type, data, topic_name in publishers:
            nodes.append((node, node_type))
            connect += [("RenderProduct.outputs:execOut", f"{node}.inputs:execIn"),
                        ("RenderProduct.outputs:renderProductPath", f"{node}.inputs:renderProductPath"),
                        ("Context.outputs:context", f"{node}.inputs:context")]
            values += [(f"{node}.inputs:topicName", topic_name), (f"{node}.inputs:frameId", sensor["frame_id"]),
                       (f"{node}.inputs:nodeNamespace", namespace), (f"{node}.inputs:frameSkipCount", skip)]
            if data:
                values.append((f"{node}.inputs:type", data))
        keys = og.Controller.Keys
        og.Controller.edit({"graph_path": f"/World/Graphs/{robot['name']}_{sensor['name']}",
                            "evaluator_name": "execution"},
                           {keys.CREATE_NODES: nodes, keys.CONNECT: connect, keys.SET_VALUES: values})
        self.topics = [f"/{namespace}/{t}" for *_, t in publishers]


class Imu:
    """Ideal IMU on a link, computed from the articulation's link state (PhysX tensors).

    Isaac 6.0's experimental IMUSensor segfaults on the first physics step when the same
    articulation also carries a RaycastSensor (found in Phase 1), so the arena computes the
    IMU itself, once per rendered frame for all IMUs of a group (control.Group.read feeds it;
    an IMU publishes at most once per frame anyway):
      orientation      link orientation in the world (wxyz)
      angular_velocity link angular velocity, link frame
      linear_accel     link acceleration minus gravity (specific force), link frame; the
                       acceleration is the change in velocity since the previous frame
    The link's linear velocity is PhysX's centre-of-mass velocity; for a sensor link that is
    rigidly mounted the difference is negligible.
    """

    kind = "imu"
    GRAVITY = np.array([0.0, 0.0, -9.81])

    def __init__(self, stage, robot: dict, robot_path: str, sensor: dict):
        self.path = link_prim(stage, robot_path, sensor["link"])
        if self.path is None:
            raise RuntimeError(f"{robot['name']}: link prim '{sensor['link']}' not found for sensor '{sensor['name']}'")
        self.robot, self.spec = robot["name"], sensor
        self.period = 1.0 / float(sensor["hz"])
        self.reset()

    def reset(self) -> None:
        self._v_prev = None
        self.acc = -self.GRAVITY.copy()
        self.gyro = np.zeros(3)
        self.orient = np.array([1.0, 0.0, 0.0, 0.0])

    def update(self, q_wxyz, v_world, w_world, dt: float) -> None:
        Imu.update_all([self], [q_wxyz], [v_world], [w_world], dt)

    @staticmethod
    def update_all(imus: list, q_wxyz, v_world, w_world, dt: float) -> None:
        """Row k of the (k, 4) / (k, 3) arrays is imus[k]; dt is the sim time since their last update."""
        q = tf.qnorm_n(np.asarray(q_wxyz, dtype=float).reshape(-1, 4))
        v = np.asarray(v_world, dtype=float).reshape(-1, 3)
        w = np.asarray(w_world, dtype=float).reshape(-1, 3)
        prev = np.array([v[k] if imu._v_prev is None else imu._v_prev for k, imu in enumerate(imus)])
        a = (v - prev) / dt if dt > 0 else np.zeros_like(v)
        qi = tf.qconj_n(q)
        acc, gyro = tf.rotate_n(qi, a - Imu.GRAVITY), tf.rotate_n(qi, w)
        for k, imu in enumerate(imus):
            imu._v_prev, imu.acc, imu.gyro, imu.orient = v[k].copy(), acc[k], gyro[k], q[k]

    def read(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """(linear acceleration incl. gravity reaction, angular velocity, orientation wxyz), sensor frame."""
        return self.acc, self.gyro, self.orient


def create(stage, robot: dict, robot_path: str) -> list:
    out = []
    for sensor in robot["sensors"]:
        if sensor["type"] == "lidar_2d":
            if sensor.get("engine", "raycast") == "rtx":
                out.append(RtxLidar(stage, robot, robot_path, sensor, robot["ros"]["namespace"]))
            else:
                out.append(RaycastLidar(stage, robot, robot_path, sensor))
        elif sensor["type"] == "imu":
            out.append(Imu(stage, robot, robot_path, sensor))
        elif sensor["type"] == "camera":
            if not sensor.get("enabled", True):
                log(f"{robot['name']}: camera '{sensor['name']}' on {sensor['link']} is declared but disabled")
                continue
            out.append(Camera(stage, robot, robot_path, sensor, robot["ros"]["namespace"]))
        else:  # the schema only lets known types through
            raise RuntimeError(f"{robot['name']}: unsupported sensor type {sensor['type']}")
        log(f"{robot['name']}: {sensor['type']} '{sensor['name']}' on {sensor['link']} -> {out[-1].path}")
    return out
