"""Batched state readout and commands per group of identical robots (one tensor view each).

Kinematic bases (Phase 0, spikes a/b/d): the planar velocity of the base is written every
physics step from the latest cmd_vel; wheels are frictionless so they do not fight it.

Per-step and per-frame work goes straight to the PhysX tensor view and is vectorised over the
robots of a group (Phase 2: 8 robots went from ~4.4 to well under 1 ms/frame for drive + IMU).

The articulation's root *body* is not always the URDF root link: a massless base_link
becomes a plain Xform and its first child (e.g. chassis_link) the root body. Every robot
therefore carries the static root-body -> base-link transform, measured on the stage
before play, and all poses/velocities here are of the URDF root link.
"""
from __future__ import annotations

import math
import threading
import time

import numpy as np

from . import transforms as tf
from .app import log


class Group:
    """Robots sharing one USD: one Articulation view; per-robot arrays are in `names` order."""

    def __init__(self, robots: list[dict], paths: list[str], root_to_base: list[tuple]):
        from isaacsim.core.experimental.prims import Articulation
        from isaacsim.core.simulation_manager import SimulationEvent, SimulationManager

        self.robots = robots
        self.names = [r["name"] for r in robots]
        self.view = Articulation(paths)
        roots = list(self.view.paths)
        # the view orders its rows by articulation root; map each robot to its row
        self.rows = np.zeros(len(robots), dtype=int)
        found = set()
        for row, root in enumerate(roots):
            for i, p in enumerate(paths):
                if root == p or root.startswith(p + "/"):
                    self.rows[i] = row
                    found.add(i)
        if len(found) != len(robots):
            raise RuntimeError(f"articulation roots {roots} do not match robot prims {paths}")
        self.root_paths = [roots[r] for r in self.rows]
        self.dof_names = list(self.view.dof_names)
        self.root_to_base = root_to_base  # per robot: (p, q) of the base link in the root body frame
        self.mobile = [r["base"]["type"] != "fixed" for r in robots]
        self.kinematic = [m and r["base"]["drive"] == "kinematic" for m, r in zip(self.mobile, robots)]
        self.holonomic = [r["base"]["type"] in ("mecanum", "omni") for r in robots]
        self.limits = [(float(r["base"]["max_linear"]), float(r["base"]["max_angular"])) for r in robots]
        self.timeout = np.array([float(r["base"]["cmd_timeout"]) for r in robots])
        self.joint_target = [{j["name"]: j["target"] for j in r["joints"]} for r in robots]

        self.lock = threading.Lock()
        self.cmd = np.zeros((len(robots), 3))  # base-frame vx, vy, wz
        self.cmd_time = np.full(len(robots), -1e9)
        self.pending: dict[int, dict[str, tuple[str, float]]] = {}  # robot -> joint -> (kind, value)
        self.steps = 0
        self.busy = {"pre_step": 0.0}  # seconds spent in the physics step callback (--perf)
        self.imus: list = []
        self._imu_t: float | None = None  # sim time of the last IMU update
        p_rb = np.array([p for p, _ in root_to_base], dtype=float).reshape(-1, 3)
        q_rb = np.array([q for _, q in root_to_base], dtype=float).reshape(-1, 4)
        self._p_rb, self._q_rb = p_rb, q_rb
        kin = np.flatnonzero(self.kinematic)
        self._kin = kin  # robot indices with a kinematic base
        self._kin_rows = self.rows[kin]
        self._kin_p_rb, self._kin_q_rb = p_rb[kin], q_rb[kin]
        self._kin_rows_wp = None  # warp index array, made on the first step (needs the device)
        self._sub = None
        if any(self.kinematic):
            self._sub = SimulationManager.register_callback(self._pre_step, event=SimulationEvent.PHYSICS_PRE_STEP)

    def valid(self) -> bool:
        return self.view.is_physics_tensor_entity_valid()

    # ------------------------------------------------------------ commands (any thread)

    def set_cmd_vel(self, i: int, vx: float, vy: float, wz: float, now: float) -> None:
        vmax, wmax = self.limits[i]
        if not self.holonomic[i]:
            vy = 0.0
        speed = math.hypot(vx, vy)
        if speed > vmax:
            vx, vy = vx * vmax / speed, vy * vmax / speed
        with self.lock:
            self.cmd[i] = (vx, vy, max(-wmax, min(wmax, wz)))
            self.cmd_time[i] = now

    def set_joint_command(self, i: int, names, positions, velocities) -> list[str]:
        """Queue targets; returns the joint names that cannot be commanded."""
        rejected = []
        targets = self.joint_target[i]
        with self.lock:
            queue = self.pending.setdefault(i, {})
            for k, name in enumerate(names):
                kind = targets.get(name)
                if kind == "position" and k < len(positions):
                    queue[name] = ("position", float(positions[k]))
                elif kind == "velocity" and k < len(velocities):
                    queue[name] = ("velocity", float(velocities[k]))
                else:
                    rejected.append(name)
        return rejected

    def stop_all(self) -> None:
        with self.lock:
            self.cmd[:] = 0.0
            self.cmd_time[:] = -1e9
            self.pending.clear()
        for *_, imu in self.imus:
            imu.reset()

    # ------------------------------------------------------------ main thread

    def expire(self, now: float) -> None:
        """Zero cmd_vel older than cmd_timeout (sim time), or stamped in the future (clock reset)."""
        with self.lock:
            age = now - self.cmd_time
            self.cmd[(age > self.timeout) | (age < -1e-6)] = 0.0

    def apply_joint_commands(self) -> None:
        if not self.pending or not self.valid():
            return
        with self.lock:
            pending, self.pending = self.pending, {}
        for i, joints in pending.items():
            row = [int(self.rows[i])]
            for kind in ("position", "velocity"):
                names = [n for n, (k, _) in joints.items() if k == kind and n in self.dof_names]
                if not names:
                    continue
                values = np.array([[joints[n][1] for n in names]], dtype=np.float32)
                dofs = [self.dof_names.index(n) for n in names]
                if kind == "position":
                    self.view.set_dof_position_targets(values, indices=row, dof_indices=dofs)
                else:
                    self.view.set_dof_velocity_targets(values, indices=row, dof_indices=dofs)

    def _pre_step(self, dt, context):  # noqa: ARG002
        if not self.valid():
            return
        t0 = time.perf_counter()
        try:
            self._drive_step()
        finally:
            self.busy["pre_step"] += time.perf_counter() - t0

    def _backend(self):
        """The PhysX tensor ArticulationView (xyzw quaternions; isaacsim.core.experimental wraps it)."""
        return self.view._physics_articulation_view

    def _drive_step(self) -> None:
        import warp as wp

        self.steps += 1
        backend = self._backend()
        poses = backend.get_root_transforms()  # (n, 7): position, quaternion xyzw (world)
        vel = backend.get_root_velocities()  # (n, 6): linear, angular (world)
        if self._kin_rows_wp is None:
            self._kin_rows_wp = wp.array(self._kin_rows.astype(np.int32), dtype=wp.int32, device=vel.device)
        q_root = tf.wxyz_from_xyzw(poses.numpy()[self._kin_rows, 3:7])
        v = np.array(vel.numpy(), dtype=np.float32)
        with self.lock:
            cmd = self.cmd[self._kin]
        twist = tf.kinematic_root_twist_n(q_root, self._kin_p_rb, self._kin_q_rb, cmd)
        v[self._kin_rows, 0], v[self._kin_rows, 1], v[self._kin_rows, 5] = twist[:, 0], twist[:, 1], twist[:, 2]
        backend.set_root_velocities(wp.from_numpy(v, dtype=wp.float32, device=vel.device), self._kin_rows_wp)

    # ------------------------------------------------------------ IMUs (updated once per frame in read())

    def attach_imus(self, stage, imus_of: dict[int, list]) -> None:
        """Bind sensors.Imu objects to articulation links: robot index -> list of Imu."""
        from pxr import Usd, UsdGeom

        cache = UsdGeom.XformCache(Usd.TimeCode.Default())
        self.imus = []  # (robot index, link index, (p, q) mount-in-link, imu)
        for i, imus in imus_of.items():
            links = list(self.view.link_paths[int(self.rows[i])])
            for imu in imus:
                path = imu.path
                while path and path not in links:  # mounted on a merged/fixed child: use the nearest link
                    path = path.rsplit("/", 1)[0]
                if not path:
                    raise RuntimeError(f"{self.names[i]}: IMU link {imu.path} is not part of the articulation")
                offset = tf.relative(*tf.from_gf_matrix(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(path))),
                                     *tf.from_gf_matrix(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(imu.path))))
                self.imus.append((i, links.index(path), offset, imu))
        self._imu_rows = np.array([self.rows[i] for i, *_ in self.imus], dtype=int)
        self._imu_links = np.array([link for _, link, *_ in self.imus], dtype=int)
        self._imu_p_off = np.array([p for _, _, (p, _), _ in self.imus], dtype=float).reshape(-1, 3)
        self._imu_q_off = np.array([q for _, _, (_, q), _ in self.imus], dtype=float).reshape(-1, 4)
        self._imu_objs = [imu for *_, imu in self.imus]

    def _update_imus(self, backend, now: float) -> None:
        if self._imu_t is not None:
            if now < self._imu_t - 1e-9:  # the clock went back (reset): start over
                for imu in self._imu_objs:
                    imu.reset()
                self._imu_t = None
            elif now <= self._imu_t + 1e-9:
                return  # paused: the physics state has not changed
        dt = now - self._imu_t if self._imu_t is not None else 0.0
        n = len(self.view.paths)
        links = (self._imu_rows, self._imu_links)
        t = np.asarray(backend.get_link_transforms().numpy()).reshape(n, -1, 7)[links]  # (k, 7), xyzw
        v = np.asarray(backend.get_link_velocities().numpy()).reshape(n, -1, 6)[links]  # (k, 6), world
        q_link, w = tf.wxyz_from_xyzw(t[:, 3:7]), v[:, 3:].astype(float)
        v_mount = v[:, :3].astype(float) + np.cross(w, tf.rotate_n(q_link, self._imu_p_off))
        type(self._imu_objs[0]).update_all(self._imu_objs, tf.qmul_n(q_link, self._imu_q_off), v_mount, w, dt)
        self._imu_t = now

    def read(self, now: float | None = None) -> dict | None:
        """Base-link poses (world, wxyz) and twists (world), joint states; None while physics restarts.

        With `now` (sim time) the group's IMUs are updated too."""
        if not self.valid():
            for imu in getattr(self, "_imu_objs", []):
                imu.reset()
            self._imu_t = None
            return None
        backend = self._backend()
        poses = np.asarray(backend.get_root_transforms().numpy())[self.rows]  # robot order
        vel = np.asarray(backend.get_root_velocities().numpy())[self.rows]
        quat = tf.wxyz_from_xyzw(poses[:, 3:7])
        w = vel[:, 3:].astype(float)
        p = poses[:, :3].astype(float) + tf.rotate_n(quat, self._p_rb)
        v = vel[:, :3].astype(float) + np.cross(w, tf.rotate_n(quat, self._p_rb))
        q = tf.qnorm_n(tf.qmul_n(quat, self._q_rb))
        dof_pos = np.asarray(backend.get_dof_positions().numpy())[self.rows].astype(float)
        dof_vel = np.asarray(backend.get_dof_velocities().numpy())[self.rows].astype(float)
        if self.imus and now is not None:
            self._update_imus(backend, now)
        return {"p": list(p), "q": list(q), "v": list(v), "w": list(w),
                "joint_pos": list(dof_pos), "joint_vel": list(dof_vel)}


def root_to_base(stage, root_body_path: str, base_link_path: str | None) -> tuple[np.ndarray, np.ndarray]:
    """Static pose of the URDF root link in the root body frame, from the authored stage."""
    from pxr import Usd, UsdGeom

    if not base_link_path or base_link_path == root_body_path:
        return np.zeros(3), np.array([1.0, 0.0, 0.0, 0.0])
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    a = tf.from_gf_matrix(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(root_body_path)))
    b = tf.from_gf_matrix(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(base_link_path)))
    return tf.relative(*a, *b)


def make_groups(stage, robots: list[dict], usd_of: dict[str, str], path_of: dict[str, str],
                base_link_of: dict[str, str | None], sensors_of: dict[str, list]) -> list[Group]:
    """One Group per USD. Call after the stage is authored and before play."""
    from .robots import root_body

    by_usd: dict[str, list[dict]] = {}
    for r in robots:
        by_usd.setdefault(usd_of[r["name"]], []).append(r)
    groups = []
    for members in by_usd.values():
        offsets = []
        for r in members:
            body = root_body(stage, path_of[r["name"]])
            if body is None:
                raise RuntimeError(f"{r['name']}: no rigid body under {path_of[r['name']]}")
            offsets.append(root_to_base(stage, body, base_link_of[r["name"]]))
            p, q = offsets[-1]
            if np.linalg.norm(p) > 1e-6 or abs(tf.yaw(q)) > 1e-6:
                log(f"{r['name']}: root body {body.rsplit('/', 1)[-1]} -> {r['description']['root_link']} "
                    f"offset {np.round(p, 4).tolist()}, yaw {math.degrees(tf.yaw(q)):.1f} deg")
        group = Group(members, [path_of[r["name"]] for r in members], offsets)
        imus = {i: [s for s in sensors_of.get(r["name"], []) if s.kind == "imu"] for i, r in enumerate(members)}
        group.attach_imus(stage, {i: v for i, v in imus.items() if v})
        log(f"articulation group {', '.join(group.names)}: dofs {group.dof_names}")
        groups.append(group)
    return groups
