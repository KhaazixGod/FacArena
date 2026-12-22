"""Helpers shared by the Phase 0 spikes. Run under the Isaac Sim Python ($ISAAC_PYTHON).

The spikes answer yes/no questions for docs/PLAN.md; the real implementation
belongs in src/fac_arena_sim (Phase 1), which may reuse pieces of this file.
"""
from __future__ import annotations

import json
import math
import os
import shutil
import signal
import sys
import threading
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
CACHE = os.environ.get("FAC_ARENA_CACHE", os.path.expanduser("~/.cache/fac_arena"))
# The ROS 1 Ridgeback in isaacsim-env-test ships a flattened URDF with relative
# mesh paths, so it imports without any package resolution.
RIDGEBACK_URDF = os.path.expanduser(
    "~/Projects/isaacsim-env-test/ridgeback/ridgeback_description/urdf/ridgeback.urdf"
)

STOP = threading.Event()
_T0 = time.time()


def log(*parts: object) -> None:
    print(f"[spike {time.time() - _T0:7.1f}s]", *parts, flush=True)


def _request_stop(signum, frame):  # noqa: ARG001
    STOP.set()


def hard_exit(code: int = 0) -> None:
    """Skip Kit's slow teardown (it outlasts ros2 launch's SIGTERM grace period)."""
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(code)


def start_app(*, headless: bool = True, extensions: tuple[str, ...] = (), rate_limit: bool = False,
              renderer: str | None = None, viewport: bool = True):
    """SimulationApp + PhysX + extensions. Must run before any omni/pxr import.

    Isaac 6 renders a 1280x720 RealTimePathTracing viewport every frame even when headless;
    `renderer` (e.g. RaytracedLighting) and `viewport=False` trade that cost away.
    Sensor render products (RTX lidar, cameras) are rendered either way.
    """
    from isaacsim import SimulationApp

    config = {"headless": headless, "disable_viewport_updates": not viewport}
    if renderer:
        config["renderer"] = renderer
    app = SimulationApp(config)
    signal.signal(signal.SIGINT, _request_stop)
    signal.signal(signal.SIGTERM, _request_stop)

    import carb

    enable_extensions(app, ("omni.physx.bundle", *extensions))
    if not rate_limit:
        # Let the loop run as fast as it can, so the measured RTF shows the headroom.
        carb.settings.get_settings().set("/app/runLoops/main/rateLimitEnabled", False)
    log(f"app ready, extensions: {', '.join(extensions) or '-'}, renderer: {renderer or 'default'}, viewport: {viewport}")
    return app


def enable_extensions(app, extensions) -> None:
    import omni.kit.app

    manager = omni.kit.app.get_app().get_extension_manager()
    for ext in extensions:
        manager.set_extension_enabled_immediate(ext, True)
        # some extensions finish registering (OG node types, services) a few updates later
        for _ in range(60):
            app.update()
            if manager.is_extension_enabled(ext):
                break
        if not manager.is_extension_enabled(ext):
            log(f"FAILED to enable {ext}")
            hard_exit(2)


def new_stage(app, *, physics_hz: float = 120.0):
    import omni.usd
    from pxr import Gf, PhysxSchema, UsdGeom, UsdLux, UsdPhysics

    ctx = omni.usd.get_context()
    ctx.new_stage()
    app.update()
    stage = ctx.get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.SetDefaultPrim(stage.DefinePrim("/World", "Xform"))

    scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0.0, 0.0, -1.0))
    scene.CreateGravityMagnitudeAttr().Set(9.81)
    physx = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
    physx.CreateSolverTypeAttr().Set("TGS")
    physx.CreateTimeStepsPerSecondAttr().Set(int(physics_hz))

    UsdLux.DomeLight.Define(stage, "/World/Lights/Dome").CreateIntensityAttr().Set(600.0)
    UsdLux.DistantLight.Define(stage, "/World/Lights/Sun").CreateIntensityAttr().Set(2500.0)
    return stage


def make_box(stage, path: str, *, size, center, color=(0.5, 0.5, 0.5)):
    """Static box collider (no rigid body)."""
    from pxr import Gf, UsdGeom, UsdPhysics

    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr().Set(1.0)
    xf = UsdGeom.Xformable(cube.GetPrim())
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(*center))
    xf.AddScaleOp().Set(Gf.Vec3f(*size))
    cube.CreateDisplayColorAttr().Set([Gf.Vec3f(*color)])
    UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    return cube.GetPrim()


def build_hall(stage, *, size=(50.0, 30.0), wall_height=3.0, pillar_spacing=10.0) -> None:
    """Floor, four walls and a pillar grid; hall corner at the origin, like scenario.yaml."""
    length, width = size
    t = 0.2
    make_box(stage, "/World/Factory/Floor", size=(length + 2 * t, width + 2 * t, 0.1),
             center=(length / 2, width / 2, -0.05), color=(0.42, 0.43, 0.45))
    walls = {
        "South": ((length + 2 * t, t, wall_height), (length / 2, -t / 2, wall_height / 2)),
        "North": ((length + 2 * t, t, wall_height), (length / 2, width + t / 2, wall_height / 2)),
        "West": ((t, width, wall_height), (-t / 2, width / 2, wall_height / 2)),
        "East": ((t, width, wall_height), (length + t / 2, width / 2, wall_height / 2)),
    }
    for name, (dims, center) in walls.items():
        make_box(stage, f"/World/Factory/Walls/{name}", size=dims, center=center, color=(0.7, 0.7, 0.68))
    if pillar_spacing:
        for i, x in enumerate(np.arange(pillar_spacing, length, pillar_spacing)):
            for j, y in enumerate(np.arange(pillar_spacing, width, pillar_spacing)):
                make_box(stage, f"/World/Factory/Pillars/P_{i}_{j}", size=(0.5, 0.5, wall_height),
                         center=(float(x), float(y), wall_height / 2), color=(0.85, 0.6, 0.1))


def cached_urdf_import(urdf_path: str, cache_dir: str, *, fix_base: bool, **config_kwargs) -> str:
    """Import a URDF once into cache_dir and return the USD path.

    Always imports into an empty directory: when <out>/<stem> already exists the
    importer silently writes <stem>_N instead (isaacsim-env-test/import_openarm.py).
    """
    marker = os.path.join(cache_dir, ".usd_path")
    if os.path.exists(marker):
        usd = open(marker, encoding="utf-8").read().strip()
        if os.path.exists(usd):
            log(f"robot USD cache hit: {usd}")
            return usd

    import omni.kit.app

    omni.kit.app.get_app().get_extension_manager().set_extension_enabled_immediate(
        "isaacsim.asset.importer.urdf", True
    )
    from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig

    shutil.rmtree(cache_dir, ignore_errors=True)
    os.makedirs(cache_dir)
    config = URDFImporterConfig(
        urdf_path=os.path.abspath(urdf_path), usd_path=os.path.abspath(cache_dir), fix_base=fix_base, **config_kwargs
    )
    started = time.time()
    usd = URDFImporter(config).import_urdf()
    log(f"imported {os.path.basename(urdf_path)} -> {usd} in {time.time() - started:.1f}s")
    with open(marker, "w", encoding="utf-8") as f:
        f.write(usd)
    return usd


def add_robot(stage, path: str, usd_path: str, xyz, yaw_deg: float):
    from pxr import Gf, UsdGeom

    prim = stage.DefinePrim(path, "Xform")
    prim.GetReferences().AddReference(usd_path)
    variants = prim.GetVariantSets()
    if variants.HasVariantSet("Physics"):
        variants.GetVariantSet("Physics").SetVariantSelection("physx")
    xf = UsdGeom.Xformable(prim)
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(*xyz))
    xf.AddRotateZOp().Set(float(yaw_deg))
    return prim


def bind_frictionless(stage, prims) -> None:
    """Kinematic drive moves the base by velocity; wheel friction would only fight it."""
    from pxr import PhysxSchema, UsdPhysics, UsdShade

    mat_path = "/World/PhysicsMaterials/Frictionless"
    if not stage.GetPrimAtPath(mat_path):
        material = UsdShade.Material.Define(stage, mat_path)
        api = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
        api.CreateStaticFrictionAttr().Set(0.0)
        api.CreateDynamicFrictionAttr().Set(0.0)
        api.CreateRestitutionAttr().Set(0.0)
        # PhysX averages the two materials by default, which leaves (0 + floor)/2 friction:
        # in-place turns of a skid/mecanum base then lose ~20 %. "min" makes the contact frictionless.
        physx = PhysxSchema.PhysxMaterialAPI.Apply(material.GetPrim())
        physx.CreateFrictionCombineModeAttr().Set("min")
        physx.CreateRestitutionCombineModeAttr().Set("min")
    material = UsdShade.Material(stage.GetPrimAtPath(mat_path))
    for prim in prims:
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(
            material, bindingStrength=UsdShade.Tokens.strongerThanDescendants, materialPurpose="physics"
        )


def find_child(stage, root_path: str, name: str) -> str | None:
    from pxr import Usd

    root = stage.GetPrimAtPath(root_path)
    for prim in Usd.PrimRange(root):
        if prim.GetName() == name:
            return str(prim.GetPath())
    return None


class KinematicDrive:
    """`drive: kinematic` from the plan: write planar root velocities every physics step."""

    def __init__(self, robot_paths: list[str]):
        from isaacsim.core.experimental.prims import Articulation
        from isaacsim.core.simulation_manager import SimulationEvent, SimulationManager

        # The wrapper re-binds its physics view on every PHYSICS_READY (i.e. after stop/play).
        self.view = Articulation(robot_paths)
        roots = list(self.view.paths)
        # map each articulation root back to the robot prim that contains it
        self.order = [next(i for i, p in enumerate(robot_paths) if r.startswith(p)) for r in roots]
        self.commands = np.zeros((len(robot_paths), 3))  # body-frame vx, vy, wz per robot
        self.steps = 0
        self.callback_s = 0.0  # wall time spent inside the pre-step callback
        self._sub = SimulationManager.register_callback(self._on_pre_step, event=SimulationEvent.PHYSICS_PRE_STEP)

    def set_command(self, index: int, vx: float, vy: float, wz: float) -> None:
        self.commands[index] = (vx, vy, wz)

    def valid(self) -> bool:
        return self.view.is_physics_tensor_entity_valid()

    def poses(self) -> np.ndarray:
        """(N, 4) x, y, z, yaw per robot, in robot_paths order."""
        pos, quat = self.view.get_world_poses()
        pos, q = pos.numpy(), quat.numpy()
        yaw = np.arctan2(2 * (q[:, 0] * q[:, 3] + q[:, 1] * q[:, 2]), 1 - 2 * (q[:, 2] ** 2 + q[:, 3] ** 2))
        out = np.zeros((len(self.order), 4))
        for row, robot in enumerate(self.order):
            out[robot] = (*pos[row], yaw[row])
        return out

    def _on_pre_step(self, dt, context):  # noqa: ARG002
        if not self.valid():
            return
        t0 = time.perf_counter()
        self.steps += 1
        _, quat = self.view.get_world_poses()
        q = quat.numpy()
        yaw = np.arctan2(2 * (q[:, 0] * q[:, 3] + q[:, 1] * q[:, 2]), 1 - 2 * (q[:, 2] ** 2 + q[:, 3] ** 2))
        lin, ang = self.view.get_velocities()
        lin, ang = lin.numpy().copy(), ang.numpy().copy()
        cmd = self.commands[self.order]
        c, s = np.cos(yaw), np.sin(yaw)
        lin[:, 0] = c * cmd[:, 0] - s * cmd[:, 1]
        lin[:, 1] = s * cmd[:, 0] + c * cmd[:, 1]
        ang[:, 2] = cmd[:, 2]
        self.view.set_velocities(lin, ang)
        self.callback_s += time.perf_counter() - t0


def build_clock_graph(path: str = "/World/Graphs/Clock") -> None:
    import omni.graph.core as og

    keys = og.Controller.Keys
    og.Controller.edit(
        {"graph_path": path, "evaluator_name": "execution"},
        {
            keys.CREATE_NODES: [
                ("Tick", "omni.graph.action.OnPlaybackTick"),
                ("SimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                ("Clock", "isaacsim.ros2.bridge.ROS2PublishClock"),
            ],
            keys.CONNECT: [
                ("Tick.outputs:tick", "Clock.inputs:execIn"),
                ("Context.outputs:context", "Clock.inputs:context"),
                ("SimTime.outputs:simulationTime", "Clock.inputs:timeStamp"),
            ],
            keys.SET_VALUES: [("Context.inputs:useDomainIDEnvVar", True)],
        },
    )


def sim_time() -> float:
    import omni.timeline

    return omni.timeline.get_timeline_interface().get_current_time()


def emit_result(payload: dict) -> None:
    """One machine-readable line the run scripts grep for."""
    print("RESULT " + json.dumps(payload), flush=True)


__all__ = [
    "CACHE", "HERE", "RIDGEBACK_URDF", "STOP", "KinematicDrive", "add_robot", "bind_frictionless",
    "build_clock_graph", "build_hall", "cached_urdf_import", "emit_result", "find_child", "hard_exit",
    "log", "make_box", "math", "new_stage", "sim_time", "start_app",
]
