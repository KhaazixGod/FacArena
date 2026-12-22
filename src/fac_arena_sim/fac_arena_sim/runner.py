"""Isaac side of the arena: build the run spec's world and robots, then step and talk ROS 2.

    $ISAAC_PYTHON -m fac_arena_sim.runner --spec runs/<id>/run_spec.json [--gui] [--exit-after 30]

The spec comes from fac_arena_core.compile (system Python), which has already validated
everything; this process only builds, so it needs nothing beyond Isaac Sim itself.
"""
from __future__ import annotations

import argparse
import json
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
        run(sim_app, spec, spec_path, gui=gui, realtime=realtime, exit_after=args.exit_after, debug=args.debug)
    except Exception:  # noqa: BLE001 -- report, then skip Kit's slow teardown
        import traceback

        traceback.print_exc()
        log("FATAL: runner failed")
        appmod.hard_exit(1)
    appmod.hard_exit(0)


def run(sim_app, spec: dict, spec_path: Path, *, gui: bool, realtime: bool, exit_after: float,
        debug: bool = False) -> None:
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
    world.build_objects(stage, spec["objects"])
    log(f"world: hall {spec['hall']['size']} m, {len(spec['objects'])} objects, {len(spec['zones'])} zones")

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

    wall0, next_debug = time.time(), 0.0
    while sim_app.is_running() and not appmod.STOP.is_set():
        if appmod.orphaned():
            log("the process that started the runner is gone: stopping")
            break
        now = timeline.get_current_time()
        for g in groups:
            g.expire(now)
            g.apply_joint_commands()
        sim_app.update()
        now = timeline.get_current_time()
        ros.publish_clock(now)
        if timeline.is_playing():
            states = {id(g): g.read() for g in groups}
            ros.publish(now, states)
            if debug and now >= next_debug:
                next_debug = now + 1.0
                _debug_line(now, groups, states, sensors_of)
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
            log(f"t={now:6.2f} {name}: xyz={np.round(p, 3).tolist()} rpy_deg="
                f"{[round(math.degrees(a), 1) for a in (roll, pitch, tf.yaw(st['q'][i]))]} "
                f"joints={np.round(st['joint_pos'][i], 3).tolist()}{extra}")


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
