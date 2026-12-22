"""The factory shell (floor, walls, pillars, lane paint, lights) and scenario objects.

Objects arrive from the compiler as box primitives (fac_arena_core.catalog), so
this module only knows how to place boxes.
"""
from __future__ import annotations

import math

FLOOR_THICKNESS = 0.1
WALL_COLOR = (0.78, 0.78, 0.76)
PILLAR_COLOR = (0.62, 0.62, 0.60)
LANE_COLOR = (0.95, 0.78, 0.05)
KEEPOUT_COLOR = (0.85, 0.15, 0.10)
AREA_COLOR = (0.20, 0.45, 0.85)


def new_stage(app, physics: dict):
    import omni.usd
    from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics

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
    physx.CreateSolverTypeAttr().Set(physics.get("solver", "TGS"))
    physx.CreateTimeStepsPerSecondAttr().Set(int(physics.get("hz", 120)))
    if physics.get("deterministic"):
        physx.CreateEnableEnhancedDeterminismAttr().Set(True)
        physx.CreateEnableGPUDynamicsAttr().Set(False)
        physx.CreateBroadphaseTypeAttr().Set("MBP")
    return stage


def box(stage, path: str, size, center, color, *, collide: bool = True, yaw: float = 0.0):
    from pxr import Gf, UsdGeom, UsdPhysics

    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr().Set(1.0)
    xf = UsdGeom.Xformable(cube.GetPrim())
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(*center))
    if yaw:
        xf.AddRotateZOp().Set(math.degrees(yaw))
    xf.AddScaleOp().Set(Gf.Vec3f(*size))
    cube.CreateDisplayColorAttr().Set([Gf.Vec3f(*color)])
    if collide:
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    return cube


def _floor_patch(stage, path: str, polygon, z: float, color, opacity: float):
    from pxr import Gf, UsdGeom

    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr().Set([Gf.Vec3f(float(x), float(y), z) for x, y in polygon])
    mesh.CreateFaceVertexCountsAttr().Set([len(polygon)])
    mesh.CreateFaceVertexIndicesAttr().Set(list(range(len(polygon))))
    mesh.CreateDisplayColorAttr().Set([Gf.Vec3f(*color)])
    mesh.CreateDisplayOpacityAttr().Set([opacity])
    mesh.CreateDoubleSidedAttr().Set(True)
    return mesh


def build_hall(stage, hall: dict, zones: list[dict]) -> None:
    from pxr import UsdGeom, UsdLux, UsdPhysics

    root = "/World/Factory/Hall"
    UsdGeom.Xform.Define(stage, root)
    sx, sy = hall["size"]
    h, t = hall["height"], hall["wall_thickness"]
    floor_color = tuple(hall.get("floor", {}).get("color", (0.42, 0.44, 0.46)))
    # the slab is only seen; contacts come from an infinite plane at z = 0 (robust against wheels)
    box(stage, f"{root}/Floor", (sx + 2 * t, sy + 2 * t, FLOOR_THICKNESS), (sx / 2, sy / 2, -FLOOR_THICKNESS / 2),
        floor_color, collide=False)
    ground = UsdGeom.Plane.Define(stage, f"{root}/GroundCollider")
    ground.CreateAxisAttr().Set(UsdGeom.Tokens.z)
    ground.CreateWidthAttr().Set(float(sx + 2 * t))
    ground.CreateLengthAttr().Set(float(sy + 2 * t))
    ground.CreatePurposeAttr().Set(UsdGeom.Tokens.guide)
    UsdGeom.Xformable(ground.GetPrim()).AddTranslateOp().Set((sx / 2, sy / 2, 0.0))
    UsdPhysics.CollisionAPI.Apply(ground.GetPrim())
    for name, size, center in (
        ("WallSouth", (sx + 2 * t, t, h), (sx / 2, -t / 2, h / 2)),
        ("WallNorth", (sx + 2 * t, t, h), (sx / 2, sy + t / 2, h / 2)),
        ("WallWest", (t, sy, h), (-t / 2, sy / 2, h / 2)),
        ("WallEast", (t, sy, h), (sx + t / 2, sy / 2, h / 2)),
    ):
        box(stage, f"{root}/{name}", size, center, WALL_COLOR)
    pillars = hall.get("pillars")
    if pillars:
        s = pillars["size"]
        for i, (x, y) in enumerate(pillars["positions"]):
            box(stage, f"{root}/Pillars/Pillar_{i}", (s, s, h), (x, y, h / 2), PILLAR_COLOR)

    if hall.get("floor", {}).get("lanes", True):
        inset, w, z = 0.6, 0.1, 0.0015
        for name, size, center in (
            ("South", (sx - 2 * inset, w, 0.003), (sx / 2, inset, z)),
            ("North", (sx - 2 * inset, w, 0.003), (sx / 2, sy - inset, z)),
            ("West", (w, sy - 2 * inset, 0.003), (inset, sy / 2, z)),
            ("East", (w, sy - 2 * inset, 0.003), (sx - inset, sy / 2, z)),
        ):
            box(stage, f"{root}/Lanes/{name}", size, center, LANE_COLOR, collide=False)
    for zone in zones:
        color, opacity = (KEEPOUT_COLOR, 0.45) if zone["type"] == "keepout" else (AREA_COLOR, 0.18)
        _floor_patch(stage, f"/World/Factory/Zones/{zone['name']}", zone["polygon"], 0.002, color, opacity)

    lights = "/World/Factory/Lights"
    dome = UsdLux.DomeLight.Define(stage, f"{lights}/Dome")
    dome.CreateIntensityAttr().Set(350.0 if hall.get("lighting") == "industrial" else 900.0)
    if hall.get("lighting", "industrial") == "industrial":
        # high-bay lamps on a ~10 m grid just under the roof line
        nx, ny = max(1, round(sx / 10)), max(1, round(sy / 10))
        for i in range(nx):
            for j in range(ny):
                lamp = UsdLux.SphereLight.Define(stage, f"{lights}/Lamp_{i}_{j}")
                lamp.CreateRadiusAttr().Set(0.4)
                lamp.CreateIntensityAttr().Set(60000.0)
                UsdGeom.Xformable(lamp.GetPrim()).AddTranslateOp().Set(
                    ((i + 0.5) * sx / nx, (j + 0.5) * sy / ny, h - 0.5))
    else:
        UsdLux.DistantLight.Define(stage, f"{lights}/Sun").CreateIntensityAttr().Set(2500.0)


def build_objects(stage, objects: list[dict]) -> None:
    from pxr import Gf, UsdGeom, UsdPhysics

    for obj in objects:
        path = f"/World/Factory/Objects/{obj['name']}"
        xform = UsdGeom.Xform.Define(stage, path)
        xf = UsdGeom.Xformable(xform.GetPrim())
        xf.AddTranslateOp().Set(Gf.Vec3d(obj["pose"]["x"], obj["pose"]["y"], obj["pose"]["z"]))
        xf.AddRotateZOp().Set(math.degrees(obj["pose"]["yaw"]))
        prim = xform.GetPrim()
        prim.CreateAttribute("fac_arena:asset", _string()).Set(obj["asset"])
        prim.CreateAttribute("fac_arena:semantic", _string()).Set(obj["semantic"])
        for k, p in enumerate(obj["primitives"]):
            box(stage, f"{path}/part_{k}", p["size"], p["center"], p["color"], collide=obj["physics"] != "none")
        if obj["physics"] == "dynamic":
            UsdPhysics.RigidBodyAPI.Apply(prim)
            UsdPhysics.MassAPI.Apply(prim).CreateMassAttr().Set(float(obj.get("mass") or 10.0))


def _string():
    from pxr import Sdf

    return Sdf.ValueTypeNames.String
