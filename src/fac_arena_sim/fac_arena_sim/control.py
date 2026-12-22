"""Batched state readout and commands per group of identical robots (one tensor view each).

Kinematic bases (Phase 0, spikes a/b/d): the planar velocity of the base is written every
physics step from the latest cmd_vel; wheels are frictionless so they do not fight it.

The articulation's root *body* is not always the URDF root link: a massless base_link
becomes a plain Xform and its first child (e.g. chassis_link) the root body. Every robot
therefore carries the static root-body -> base-link transform, measured on the stage
before play, and all poses/velocities here are of the URDF root link.
"""
from __future__ import annotations

import math
import threading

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
        self.imus: list = []
        self._sub = self._imu_sub = None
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
        self.steps += 1
        _, quat = self.view.get_world_poses()
        quat = quat.numpy()
        lin, ang = self.view.get_velocities()
        lin, ang = lin.numpy().copy(), ang.numpy().copy()
        with self.lock:
            cmd = self.cmd.copy()
        for i, kinematic in enumerate(self.kinematic):
            if not kinematic:
                continue
            row = self.rows[i]
            p_rb, q_rb = self.root_to_base[i]
            lin[row, 0], lin[row, 1], ang[row, 2] = tf.kinematic_root_twist(quat[row], p_rb, q_rb, *cmd[i])
        self.view.set_velocities(lin, ang)

    # ------------------------------------------------------------ IMUs (fed every physics step)

    def attach_imus(self, stage, imus_of: dict[int, list]) -> None:
        """Bind sensors.Imu objects to articulation links: robot index -> list of Imu."""
        from isaacsim.core.simulation_manager import SimulationEvent, SimulationManager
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
        if self.imus:
            self._imu_sub = SimulationManager.register_callback(self._post_step, event=SimulationEvent.PHYSICS_POST_STEP)

    def _post_step(self, dt, context):  # noqa: ARG002
        if not self.valid():
            for *_, imu in self.imus:
                imu.reset()
            return
        backend = getattr(self.view, "_physics_articulation_view", None)
        if backend is None:
            return
        n = len(self.view.paths)
        transforms = np.asarray(backend.get_link_transforms().numpy()).reshape(n, -1, 7)
        velocities = np.asarray(backend.get_link_velocities().numpy()).reshape(n, -1, 6)
        for i, link, (p_off, q_off), imu in self.imus:
            row = self.rows[i]
            t, v = transforms[row, link], velocities[row, link]
            q_link = np.array([t[6], t[3], t[4], t[5]])  # tensors give xyzw
            w = v[3:].astype(float)
            v_mount = v[:3].astype(float) + np.cross(w, tf.rotate(q_link, p_off))
            imu.update(tf.qnorm(tf.qmul(q_link, q_off)), v_mount, w, float(dt))

    def read(self) -> dict | None:
        """Base-link poses (world, wxyz) and twists (world), joint states; None while physics restarts."""
        if not self.valid():
            return None
        pos, quat = self.view.get_world_poses()
        lin, ang = self.view.get_velocities()
        pos, quat, lin, ang = pos.numpy(), quat.numpy(), lin.numpy(), ang.numpy()
        q, qd = self.view.get_dof_positions().numpy(), self.view.get_dof_velocities().numpy()
        out = {"p": [], "q": [], "v": [], "w": [], "joint_pos": [], "joint_vel": []}
        for i, row in enumerate(self.rows):
            p_rb, q_rb = self.root_to_base[i]
            p, qq = tf.compose(pos[row], quat[row], p_rb, q_rb)
            w = ang[row].astype(float)
            v = lin[row].astype(float) + np.cross(w, tf.rotate(quat[row], p_rb))
            out["p"].append(p)
            out["q"].append(qq)
            out["v"].append(v)
            out["w"].append(w)
            out["joint_pos"].append(q[row].astype(float))
            out["joint_vel"].append(qd[row].astype(float))
        return out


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
