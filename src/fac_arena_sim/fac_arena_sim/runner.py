"""Isaac side of the arena: build the run spec's world and robots, then step and talk ROS 2.

    $ISAAC_PYTHON -m fac_arena_sim.runner --spec runs/<id>/run_spec.json [--gui] [--exit-after 30]

The spec comes from fac_arena_core.compile (system Python), which has already validated
everything; this process only builds, so it needs nothing beyond Isaac Sim itself.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from pathlib import Path

SPEC_FORMAT = "fac_arena.run_spec/1"


def parse_args(argv=None):
    p = argparse.ArgumentParser(prog="fac_arena_sim.runner", description=__doc__.split("\n\n")[0])
    p.add_argument("--spec", required=True, help="run_spec.json written by `fac-arena compile` / arena.launch.py")
    p.add_argument("--gui", action="store_true", help="open the Isaac Sim window (overrides the spec)")
    p.add_argument("--fast", action="store_true", help="no real-time rate limit (overrides the spec)")
    p.add_argument("--exit-after", type=float, default=0.0, help="quit after this many wall seconds (tests)")
    p.add_argument("--debug", action="store_true", help="log every robot's base pose and joints once per sim second")
    p.add_argument("--perf", type=float, default=0.0, metavar="SECONDS",
                   help="log the real-time factor and frame time every SECONDS of wall time")
    p.add_argument("--verify", action="store_true",
                   help="check every object's bounding box against its compiled footprint, log the result")
    p.add_argument("--snapshot", metavar="DIR", default="",
                   help="once READY, render the hall (overview.png, top.png) and each robot (robot_<name>.png) into DIR; works headless")
    return p.parse_args(argv)


def main(argv=None) -> None:
    args = parse_args(argv)
    spec_path = Path(args.spec).expanduser().resolve()
    spec = json.loads(spec_path.read_text(encoding="utf-8"))
    if spec.get("format") != SPEC_FORMAT:
        sys.exit(f"{spec_path}: not a {SPEC_FORMAT} file (format: {spec.get('format')!r})")
    opts = spec["options"]
    gui = bool(args.gui or opts.get("gui"))
    realtime = bool(opts.get("realtime", True) and not args.fast)

    from . import app as appmod

    sim_app = appmod.start(gui=gui, realtime=realtime)
    log = appmod.log
    try:
        run(sim_app, spec, spec_path, gui=gui, realtime=realtime, exit_after=args.exit_after, debug=args.debug,
            snapshot=args.snapshot, verify=args.verify, perf=args.perf)
    except Exception:  # noqa: BLE001 -- report, then skip Kit's slow teardown
        import traceback

        traceback.print_exc()
        log("FATAL: runner failed")
        appmod.hard_exit(1)
    appmod.hard_exit(0)


def run(sim_app, spec: dict, spec_path: Path, *, gui: bool, realtime: bool, exit_after: float,
        debug: bool = False, snapshot: str = "", verify: bool = False, perf: float = 0.0) -> None:
    from . import app as appmod
    from . import control, robots, ros_io, sensors, world

    log = appmod.log
    # rclpy first, without signal handlers, so sim_control shares our context (Phase 0, spike b)
    appmod.init_rclpy()
    appmod.enable(sim_app, ("isaacsim.ros2.sim_control",))

    import omni.timeline
    from isaacsim.core.simulation_manager import SimulationManager

    started = time.time()
    stage = world.new_stage(sim_app, spec["physics"])
    SimulationManager.enable_fabric(bool(spec["options"].get("fabric", True)))
    world.build_hall(stage, spec["hall"], spec["zones"])
    unsynced = [o["name"] for o in spec["objects"] if o.get("kind") == "usd" and not o.get("usd")]
    if unsynced:
        raise RuntimeError(f"objects without a local USD (run `fac-arena assets sync`): {', '.join(unsynced[:5])}")
    for warning in world.build_objects(stage, spec["objects"]):
        log(f"WARNING: {warning}")
    log(f"world: hall {spec['hall']['size']} m, {len(spec['objects'])} objects, {len(spec['zones'])} zones")
    if verify:
        problems = world.verify_objects(stage, spec["objects"])
        for line in problems:
            log(f"VERIFY FAIL {line}")
        log(f"VERIFY objects: {len(spec['objects']) - len(problems)}/{len(spec['objects'])} match their footprints")

    cache_root = Path(spec["options"].get("cache_dir") or os.environ.get("FAC_ARENA_CACHE")
                      or "~/.cache/fac_arena").expanduser()
    version = appmod.isaac_version()
    usd_of, path_of = {}, {}
    for robot in spec["robots"]:
        usd_of[robot["name"]] = robots.import_usd(robot, cache_root, version)
        path_of[robot["name"]] = robots.spawn(stage, robot, usd_of[robot["name"]])
    sim_app.update()

    base_of, sensors_of = {}, {}
    for robot in spec["robots"]:
        name, path = robot["name"], path_of[robot["name"]]
        gained = robots.apply_joint_gains(stage, path, robot["joints"])
        missing = sorted({j["name"] for j in robot["joints"]} - set(gained))
        if missing:
            log(f"{name}: WARNING joints not found in the USD: {missing}")
        art = robots.articulation_root(stage, path)
        if art is None:
            raise RuntimeError(f"{name}: the imported USD has no articulation root")
        robots.set_self_collision(stage, art, robot["import"]["self_collision"])
        if robot["import"].get("gravity_compensation"):
            weightless = robots.set_gravity_compensation(stage, path, robot["import"]["gravity_compensation"])
            log(f"{name}: gravity compensation on {len(weightless)} links")
        if robot["base"]["type"] != "fixed" and robot["base"]["drive"] == "kinematic":
            robots.bind_frictionless(stage, [path])
        if robot["z_auto"]:
            z = robots.drop_to_floor(stage, path)
            log(f"{name}: dropped to the floor, z = {z:.3f}")
        base_of[name] = robots.link_prim(stage, path, robot["description"]["root_link"])
        sensors_of[name] = sensors.create(stage, robot, path)
        p = robot["pose"]
        log(f"{name}: spawned at x={p['x']:.2f} y={p['y']:.2f} yaw={p['yaw']:.3f} rad ({robot['profile'] or 'inline'})")

    groups = control.make_groups(stage, spec["robots"], usd_of, path_of, base_of, sensors_of)
    ros = ros_io.RosIO(spec, groups, sensors_of)

    timeline = omni.timeline.get_timeline_interface()

    def on_stop(_event) -> None:
        for g in groups:
            g.stop_all()

    stop_sub = timeline.get_timeline_event_stream().create_subscription_to_pop_by_type(  # noqa: F841 -- keep alive
        int(omni.timeline.TimelineEventType.STOP), on_stop)

    if gui:
        _frame_view(spec["hall"])
    timeline.play()
    sim_app.update()
    _self_filter_lidars(sim_app, stage, timeline, [s for v in sensors_of.values() for s in v if s.kind == "lidar_2d"])
    _check_joints(groups, spec)
    clocks = ros.clock_publishers()
    if clocks > 1:
        log(f"WARNING: {clocks - 1} other node(s) publish /clock on ROS_DOMAIN_ID="
            f"{os.environ.get('ROS_DOMAIN_ID', '0')}; sim time will jump. Stop the other simulator or use another domain.")
    log(f"READY run {spec['run_id']}: {len(spec['robots'])} robots in {time.time() - started:.1f}s "
        f"(realtime={realtime}, gui={gui}, fabric={SimulationManager.is_fabric_enabled()})")
    print("FAC_ARENA_READY " + json.dumps({"run_id": spec["run_id"], "robots": [r["name"] for r in spec["robots"]]}),
          flush=True)
    if debug:
        _debug_drives(groups)
    if snapshot:
        from . import snapshot as snap

        t0 = time.time()
        for path in snap.capture_all(sim_app, spec["hall"], Path(snapshot).expanduser(), robots=spec["robots"]):
            log(f"snapshot: {path}")
        log(f"snapshots took {time.time() - t0:.1f}s")

    wall0, next_debug = time.time(), 0.0
    perf_wall, perf_sim, perf_frames = time.time(), timeline.get_current_time(), 0
    physics_timer = _PhysicsTimer() if perf else None
    handlers = {"export_layout": lambda: _export_layout(stage, spec, spec_path.parent)}
    busy = {"update": 0.0, "read": 0.0, "publish": 0.0}
    while sim_app.is_running() and not appmod.STOP.is_set():
        if appmod.orphaned():
            log("the process that started the runner is gone: stopping")
            break
        now = timeline.get_current_time()
        for g in groups:
            g.expire(now)
            g.apply_joint_commands()
        t0 = time.perf_counter()
        sim_app.update()
        t1 = time.perf_counter()
        now = timeline.get_current_time()
        ros.publish_clock(now)
        ros.serve(handlers)
        if timeline.is_playing():
            states = {id(g): g.read(now) for g in groups}  # also updates the IMUs
            t2 = time.perf_counter()
            ros.publish(now, states)
            busy["read"] += t2 - t1
            busy["publish"] += time.perf_counter() - t2
            if debug and now >= next_debug:
                next_debug = now + 1.0
                _debug_line(now, groups, states, sensors_of)
        busy["update"] += t1 - t0
        perf_frames += 1
        if perf and time.time() - perf_wall >= perf:
            wall_dt, sim_dt = time.time() - perf_wall, now - perf_sim
            if sim_dt >= 0:  # not across a reset
                per = 1000.0 / perf_frames  # ms per frame
                drive = sum(g.busy["pre_step"] for g in groups)
                log(f"PERF rtf={sim_dt / wall_dt:.3f} frame_ms={per * wall_dt:.2f} sim_time={now:.1f} "
                    f"update_ms={per * busy['update']:.2f} (physics_ms={per * physics_timer.take():.2f} "
                    f"drive_ms={per * drive:.2f}) read_ms={per * busy['read']:.2f} (incl. IMUs) "
                    f"publish_ms={per * busy['publish']:.2f}")
            perf_wall, perf_sim, perf_frames = time.time(), now, 0
            busy = dict.fromkeys(busy, 0.0)
            for g in groups:
                g.busy = dict.fromkeys(g.busy, 0.0)
        if exit_after and time.time() - wall0 > exit_after:
            log(f"--exit-after {exit_after}s reached")
            break
    log("exiting")


def _self_filter_lidars(sim_app, stage, timeline, lidars: list) -> None:
    """Find rays that start inside their own robot, then restart the sim with their origins moved out."""
    if not lidars:
        return
    for _ in range(30):  # the first raycast readings arrive after a physics step or two
        if all(lidar.ranges() is not None for lidar in lidars):
            break
        sim_app.update()
    # robots drop the last few mm onto the floor; rays grazing their own hull change on the way down
    for _ in range(20):
        sim_app.update()
        for lidar in lidars:
            lidar.collect_own_hits()
    changed = sum(lidar.self_filter(stage) for lidar in lidars)
    for lidar in lidars:
        lidar.apply_offsets(stage)
    timeline.stop()  # ray attributes are read when the simulation starts
    sim_app.update()
    timeline.play()
    sim_app.update()
    if changed:
        from .app import log

        log(f"self filter: {changed} lidar rays restarted outside their robots")


def _export_layout(stage, spec: dict, run_dir: Path) -> tuple[bool, str]:
    """/arena/export_layout: object poses on the stage (moved in the GUI) -> scenario.yaml."""
    from fac_arena_core import layout
    from pxr import Usd, UsdGeom

    from .app import log

    current, tilted = {}, []
    for obj in spec["objects"]:
        prim = stage.GetPrimAtPath(f"/World/Factory/Objects/{obj['name']}")
        if not prim:
            continue
        m = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        t, x_axis, z_axis = m.ExtractTranslation(), m.GetRow3(0).GetNormalized(), m.GetRow3(2).GetNormalized()
        if z_axis[2] < math.cos(math.radians(1.0)):
            tilted.append(obj["name"])
        current[obj["name"]] = (float(t[0]), float(t[1]), float(t[2]), math.atan2(x_axis[1], x_axis[0]))
    result = layout.export(spec["inputs"]["scenario"], spec["objects"], current, backup_dir=run_dir)
    updated = {o["source"]["index"] for o in spec["objects"] if o["name"] in current} if result["updated"] else set()
    for obj in spec["objects"]:  # the file now holds these poses: a second export only writes newer moves
        if obj["source"]["index"] in updated and obj["name"] in current:
            x, y, z, yaw = current[obj["name"]]
            obj["pose"] = dict(obj["pose"], x=x, y=y, z=z, yaw=yaw)
    notes = result["problems"] + ([f"tilted (only x, y, z and the heading are kept): {', '.join(tilted)}"]
                                  if tilted else [])
    if result["updated"]:
        msg = (f"wrote {len(result['updated'])} pose(s) to {result['path']}: {', '.join(result['updated'])}"
               f" (the file before the first export: {result['backup']})")
    else:
        msg = "no object moved"
    if notes:
        msg += "; " + "; ".join(notes)
    log(f"export_layout: {msg}")
    return not result["problems"], msg


class _PhysicsTimer:
    """--perf: wall time from each physics step's pre-step to its post-step callbacks (PhysX simulate,
    our drive callback, sensors stepped by PhysX such as raycast lidars)."""

    def __init__(self):
        from isaacsim.core.simulation_manager import SimulationEvent, SimulationManager

        self.total, self._t0 = 0.0, None
        self._subs = [SimulationManager.register_callback(self._pre, event=SimulationEvent.PHYSICS_PRE_STEP),
                      SimulationManager.register_callback(self._post, event=SimulationEvent.PHYSICS_POST_STEP)]

    def _pre(self, *_):
        self._t0 = time.perf_counter()

    def _post(self, *_):
        if self._t0 is not None:
            self.total += time.perf_counter() - self._t0
            self._t0 = None

    def take(self) -> float:
        total, self.total = self.total, 0.0
        return total


def _debug_line(now: float, groups, states: dict, sensors_of: dict) -> None:
    import math

    import numpy as np

    from . import transforms as tf
    from .app import log

    for g in groups:
        st = states.get(id(g))
        if st is None:
            continue
        for i, name in enumerate(g.names):
            w, x, y, z = st["q"][i]
            roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
            pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
            p = st["p"][i]
            extra = ""
            for s in sensors_of.get(name, []):
                if s.kind == "imu":
                    extra += f" imu_acc={np.round(s.acc, 2).tolist()}"
                elif s.kind == "lidar_2d":
                    r = s.ranges()
                    if r is not None:
                        fin = r[np.isfinite(r)]
                        extra += f" scan[min={fin.min() if len(fin) else float('inf'):.2f} n_finite={len(fin)}]"
            try:  # the three joints furthest from their position targets
                targets = np.asarray(g.view.get_dof_position_targets().numpy())[g.rows[i]]
                driven = [k for k, n in enumerate(g.dof_names) if g.joint_target[i].get(n) == "position"]
                for k in sorted(driven, key=lambda k: -abs(targets[k] - st["joint_pos"][i][k]))[:3]:
                    extra += f" track[{g.dof_names[k]}: target={targets[k]:+.5f} pos={st['joint_pos'][i][k]:+.5f}]"
            except Exception:  # noqa: BLE001 -- debug output only
                pass
            log(f"t={now:6.2f} {name}: xyz={np.round(p, 3).tolist()} rpy_deg="
                f"{[round(math.degrees(a), 1) for a in (roll, pitch, tf.yaw(st['q'][i]))]} "
                f"joints={np.round(st['joint_pos'][i], 3).tolist()}{extra}")


def _debug_drives(groups) -> None:
    """The drive parameters PhysX actually uses (per radian / metre), first robot of each group."""
    import numpy as np

    from .app import log

    for g in groups:
        try:
            stiff, damp = (np.asarray(a.numpy())[0] for a in g.view.get_dof_gains())
            effort = np.asarray(g.view.get_dof_max_efforts().numpy())[0]
            vel = np.asarray(g.view.get_dof_max_velocities().numpy())[0]
        except Exception as e:  # noqa: BLE001 -- debug output only
            log(f"{g.names[0]}: could not read drive parameters: {e}")
            continue
        for k, name in enumerate(g.dof_names):
            log(f"drive {g.names[0]}/{name}: stiffness={stiff[k]:.6g} damping={damp[k]:.6g} "
                f"max_effort={effort[k]:.6g} max_velocity={vel[k]:.6g}")


def _check_joints(groups, spec) -> None:
    """URDF joint names must survive the import, or joint_states will not match robot_state_publisher."""
    from .app import log

    by_name = {r["name"]: r for r in spec["robots"]}
    for g in groups:
        urdf = {j["name"] for j in by_name[g.names[0]]["joints"]}
        extra, missing = sorted(set(g.dof_names) - urdf), sorted(urdf - set(g.dof_names))
        if extra or missing:
            log(f"WARNING {g.names}: USD dofs and URDF movable joints differ: extra {extra}, missing {missing}")


def _frame_view(hall: dict) -> None:
    try:
        from isaacsim.core.rendering_manager import ViewportManager

        sx, sy = hall["size"]
        ViewportManager.set_camera_view("/OmniverseKit_Persp", eye=[sx * 0.5, -0.35 * sy, 0.6 * max(sx, sy)],
                                        target=[sx * 0.5, sy * 0.45, 0.0])
    except Exception as e:  # noqa: BLE001 -- cosmetic
        from .app import log

        log(f"could not frame the viewport: {e}")


if __name__ == "__main__":
    main()
