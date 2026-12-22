"""Spike (d): RTF / VRAM budget for N Ridgebacks in a 50x30 m hall.

Every robot drives circles with the kinematic drive; optionally each carries a
2D lidar that publishes sensor_msgs/LaserScan on /amr_<i>/scan:
  --lidar-engine rtx      RTX lidar (rendered), published by ROS2RtxLidarHelper
  --lidar-engine raycast  PhysX raycast sensor (no rendering), published with rclpy from this process

    $ISAAC_PYTHON spikes/spike_perf.py --robots 8 --lidar --ros
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import isaac_common as ic  # noqa: E402

parser = argparse.ArgumentParser()
parser.add_argument("--robots", type=int, default=8)
parser.add_argument("--lidar", action="store_true", help="RTX lidar on every robot")
parser.add_argument("--ros", action="store_true", help="publish each lidar as LaserScan via ROS 2")
parser.add_argument("--lidar-config", default="Example_Rotary_2D")
parser.add_argument("--lidar-engine", choices=("rtx", "raycast"), default="rtx")
parser.add_argument("--raycast-rays", type=int, default=270, help="rays per raycast lidar (1 deg over 270 deg)")
parser.add_argument("--scan-hz", type=float, default=10.0, help="raycast lidar publish rate, sim time")
parser.add_argument("--physics-hz", type=float, default=120.0)
parser.add_argument("--warmup", type=float, default=3.0, help="sim seconds before measuring")
parser.add_argument("--sim-seconds", type=float, default=20.0)
parser.add_argument("--max-wall", type=float, default=240.0, help="give up measuring after this many wall seconds")
parser.add_argument("--renderer", default=None, help="SimulationApp renderer, e.g. RaytracedLighting")
parser.add_argument("--no-viewport", action="store_true", help="stop rendering the (unused) headless viewport")
parser.add_argument("--no-drive", action="store_true", help="no kinematic drive callback (robots stand still)")
parser.add_argument("--fabric", action="store_true", help="PhysX writes to Fabric instead of USD every step")
args = parser.parse_args()

app = ic.start_app(headless=True, extensions=("isaacsim.ros2.bridge",) if args.ros else (),
                   renderer=args.renderer, viewport=not args.no_viewport)

import time  # noqa: E402

import omni.graph.core as og  # noqa: E402
import omni.timeline  # noqa: E402
import usdrt.Sdf  # noqa: E402

t_build = time.time()
stage = ic.new_stage(app, physics_hz=args.physics_hz)
from isaacsim.core.simulation_manager import SimulationManager  # noqa: E402

if args.fabric:
    SimulationManager.enable_fabric(True)
fabric = SimulationManager.is_fabric_enabled()
ic.log(f"fabric enabled: {fabric}")
ic.build_hall(stage, size=(50.0, 30.0))
usd = ic.cached_urdf_import(ic.RIDGEBACK_URDF, os.path.join(ic.CACHE, "spike", "ridgeback"),
                            fix_base=False, joint_target_type="none")
paths = []
for i in range(args.robots):
    x, y = 5.0 + (i % 4) * 11.0, 7.5 + (i // 4) * 15.0
    paths.append(f"/World/Robots/amr_{i}")
    ic.add_robot(stage, paths[-1], usd, (x, y, 0.05), 45.0 * i)
ic.bind_frictionless(stage, [stage.GetPrimAtPath(p) for p in paths])
app.update()

lidars = []
raycasts = []
if args.lidar and args.lidar_engine == "raycast":
    import numpy as np
    from isaacsim.sensors.experimental.physics import Raycast, RaycastSensor

    fov = np.deg2rad(270.0)
    angles = np.linspace(-fov / 2, fov / 2, args.raycast_rays)
    directions = np.stack([np.cos(angles), np.sin(angles), np.zeros_like(angles)], axis=1)
    for p in paths:
        mount = ic.find_child(stage, p, "front_laser") or p
        raycasts.append(RaycastSensor(Raycast.create(
            f"{mount}/raycast_lidar", ray_origins=np.zeros_like(directions), ray_directions=directions,
            min_range=0.05, max_range=25.0, translations=[[0.0, 0.0, 0.0]])))
    ic.log(f"{len(raycasts)} raycast lidars x {args.raycast_rays} rays")
    scan_pubs = []
    if args.ros:
        import rclpy
        from rclpy.signals import SignalHandlerOptions
        from sensor_msgs.msg import LaserScan

        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        ros_node = rclpy.create_node("fac_arena_perf_scans")
        scan_pubs = [ros_node.create_publisher(LaserScan, f"/amr_{i}/scan", 10) for i in range(len(raycasts))]
        ic.build_clock_graph()

    def publish_scans(now: float) -> None:
        for i, sensor in enumerate(raycasts):
            depths = sensor.get_data()["depths"]
            depths = np.asarray(depths.numpy() if hasattr(depths, "numpy") else depths, dtype=np.float32)
            if not scan_pubs:
                continue
            msg = LaserScan()
            msg.header.frame_id = "front_laser"
            msg.header.stamp.sec, msg.header.stamp.nanosec = int(now), int((now % 1.0) * 1e9)
            msg.angle_min, msg.angle_max = float(angles[0]), float(angles[-1])
            msg.angle_increment = float(angles[1] - angles[0])
            msg.scan_time, msg.range_min, msg.range_max = 1.0 / args.scan_hz, 0.05, 25.0
            msg.ranges = np.where(depths > 0.0, depths, np.inf).astype(np.float32).tolist()
            scan_pubs[i].publish(msg)
elif args.lidar:
    from isaacsim.sensors.experimental.rtx import Lidar, LidarSensor

    for p in paths:
        mount = ic.find_child(stage, p, "front_laser") or p
        lidars.append(Lidar.create(path=f"{mount}/rtx_lidar", config=args.lidar_config))
    lidar_paths = [str(path) for lidar in lidars for path in lidar.paths]
    ic.log(f"{len(lidar_paths)} lidars, e.g. {lidar_paths[0]}")
    if args.ros:
        keys = og.Controller.Keys
        for i, lidar_path in enumerate(lidar_paths):
            og.Controller.edit(
                {"graph_path": f"/World/Graphs/amr_{i}_lidar", "evaluator_name": "execution"},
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
                        ("RenderProduct.inputs:cameraPrim", [usdrt.Sdf.Path(lidar_path)]),
                        ("Scan.inputs:type", "laser_scan"),
                        ("Scan.inputs:topicName", "scan"),
                        ("Scan.inputs:nodeNamespace", f"amr_{i}"),
                        ("Scan.inputs:frameId", "front_laser"),
                    ],
                },
            )
        ic.build_clock_graph()
    else:
        # without a consumer the RTX lidar is never rendered; attach an annotator instead
        sensors = [LidarSensor(lidar, annotators=["generic-model-output"]) for lidar in lidars]

drive = ic.KinematicDrive(paths) if paths and not args.no_drive else None
if drive:
    drive.commands[:] = (0.6, 0.0, 0.3)  # 2 m radius circles
build_s = time.time() - t_build

next_scan = 0.0
scans_published = 0


def tick() -> None:
    """One app frame, plus the raycast lidar publishing at --scan-hz (sim time)."""
    global next_scan, scans_published
    app.update()
    if raycasts and ic.sim_time() >= next_scan:
        next_scan = ic.sim_time() + 1.0 / args.scan_hz
        publish_scans(ic.sim_time())
        scans_published += 1


timeline = omni.timeline.get_timeline_interface()
timeline.play()
while ic.sim_time() < args.warmup and not ic.STOP.is_set():
    tick()

ic.log("measuring")
steps0, cb0 = (drive.steps, drive.callback_s) if drive else (0, 0.0)
wall0, sim0, frames = time.time(), ic.sim_time(), 0
scans0 = scans_published
while ic.sim_time() - sim0 < args.sim_seconds and not ic.STOP.is_set() and time.time() - wall0 < args.max_wall:
    tick()
    frames += 1
wall, sim = time.time() - wall0, ic.sim_time() - sim0
moved = ic.math.hypot(*(drive.poses()[0][:2] - (5.0, 7.5))) if drive else 0.0
steps = (drive.steps - steps0) if drive else 0

ic.emit_result({
    "robots": args.robots, "ros": args.ros, "fabric": fabric,
    "lidar": (args.lidar_config if args.lidar_engine == "rtx" else f"raycast_{args.raycast_rays}") if args.lidar else None,
    "raycast_scans_per_sim_s": round((scans_published - scans0) / sim, 1) if raycasts else None,
    "renderer": args.renderer or "default", "viewport": not args.no_viewport,
    "physics_hz": args.physics_hz, "build_s": round(build_s, 1), "sim_s": round(sim, 2), "wall_s": round(wall, 2),
    "rtf": round(sim / wall, 3), "frames_per_wall_s": round(frames / wall, 1),
    "ms_per_frame": round(1000 * wall / max(frames, 1), 1), "physics_steps_per_sim_s": round(steps / sim, 1),
    "drive_ms_per_step": round(1000 * (drive.callback_s - cb0) / max(steps, 1), 2) if drive else None,
    "amr_0_displacement_m": round(moved, 2),
})
ic.hard_exit(0)
