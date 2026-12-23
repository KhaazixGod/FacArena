"""The factory shell (floor, walls, pillars, lane paint, lights) and scenario objects.

Builtin objects arrive from the compiler as box primitives (fac_arena_core.catalog).
nvidia:/file: objects arrive as a synced local USD plus its measured bounding box
(fac_arena_core.assets); they are referenced under a placement Xform, so the asset's
own root transform stays as it was measured.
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
    # CPU PhysX by default (Phase 2): GPU dynamics cost a fixed ~2.5 ms per step here, which a hall
    # with a few robots never wins back (8 AMRs: 6.6 -> 1.5 ms of physics per frame on the CPU)
    gpu = physics.get("device", "cpu") == "gpu"
    physx.CreateEnableGPUDynamicsAttr().Set(gpu)
    physx.CreateBroadphaseTypeAttr().Set("GPU" if gpu else "MBP")
    if physics.get("deterministic"):
        physx.CreateEnableEnhancedDeterminismAttr().Set(True)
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


def build_objects(stage, objects: list[dict]) -> list[str]:
    """Author every object under /World/Factory/Objects; returns warnings."""
    from pxr import Gf, Sdf, UsdGeom, UsdPhysics

    warnings: list[str] = []
    for obj in objects:
        path = f"/World/Factory/Objects/{obj['name']}"
        xform = UsdGeom.Xform.Define(stage, path)
        xf = UsdGeom.Xformable(xform.GetPrim())
        xf.AddTranslateOp().Set(Gf.Vec3d(obj["pose"]["x"], obj["pose"]["y"], obj["pose"]["z"]))
        xf.AddRotateZOp().Set(math.degrees(obj["pose"]["yaw"]))
        prim = xform.GetPrim()
        prim.CreateAttribute("fac_arena:asset", _string()).Set(obj["asset"])
        prim.CreateAttribute("fac_arena:semantic", _string()).Set(obj["semantic"])
        _label(prim, obj["semantic"])
        if obj.get("kind", "builtin") == "builtin":
            used: set[str] = set()
            for k, p in enumerate(obj["primitives"]):
                name = p.get("name") or f"part_{k}"
                name = name if name not in used else f"{name}_{k}"
                used.add(name)
                box(stage, f"{path}/{name}", p["size"], p["center"], p["color"],
                    collide=obj["physics"] != "none" and p.get("collide", True))
                if not p.get("collide", True):  # e.g. the charger's floor plate: driven over, not in the footprint
                    stage.GetPrimAtPath(f"{path}/{name}").CreateAttribute(
                        "fac_arena:in_footprint", Sdf.ValueTypeNames.Bool).Set(False)
            if obj["physics"] == "dynamic":
                UsdPhysics.RigidBodyAPI.Apply(prim)
                UsdPhysics.MassAPI.Apply(prim).CreateMassAttr().Set(float(obj.get("mass") or 10.0))
        else:
            warnings += _usd_object(stage, path, obj)
    return warnings


def verify_objects(stage, objects: list[dict], tol: float = 0.03) -> list[str]:
    """Compare each authored object's world bounding box with the footprint and height compile used.

    Run before physics starts (dynamic objects move afterwards, and Fabric keeps their poses).
    Returns one line per object whose box is off by more than tol metres.
    """
    from pxr import Gf, Usd, UsdGeom

    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])

    def bound(prim):
        if obj.get("kind", "builtin") != "builtin":
            return cache.ComputeWorldBound(prim).ComputeAlignedRange()
        box = Gf.Range3d()
        for part in prim.GetChildren():
            flag = part.GetAttribute("fac_arena:in_footprint")
            if not (flag and flag.Get() is False):
                box.UnionWith(cache.ComputeWorldBound(part).ComputeAlignedRange())
        return box

    problems = []
    for obj in objects:
        prim = stage.GetPrimAtPath(f"/World/Factory/Objects/{obj['name']}")
        if not prim.IsValid():
            problems.append(f"{obj['name']}: no prim")
            continue
        box = bound(prim)
        if box.IsEmpty():
            problems.append(f"{obj['name']}: empty bounding box")
            continue
        lo, hi = box.GetMin(), box.GetMax()
        z0 = obj.get("base_z", obj["pose"]["z"])
        want = {"z min": z0, "z max": z0 + obj["height"]}
        if obj.get("footprint_polygon"):
            xs = [q[0] for q in obj["footprint_polygon"]]
            ys = [q[1] for q in obj["footprint_polygon"]]
            want.update({"x min": min(xs), "x max": max(xs), "y min": min(ys), "y max": max(ys)})
        got = {"x min": lo[0], "x max": hi[0], "y min": lo[1], "y max": hi[1], "z min": lo[2], "z max": hi[2]}
        off = {k: got[k] - v for k, v in want.items() if abs(got[k] - v) > tol}
        if off:
            problems.append(f"{obj['name']} ({obj['asset']}): " + ", ".join(f"{k} {d:+.3f} m" for k, d in off.items()))
    return problems


APPROX = {"mesh": "none", "convex_hull": "convexHull", "convex_decomposition": "convexDecomposition"}


def _implicit_shapes():
    from pxr import UsdGeom

    return (UsdGeom.Cube, UsdGeom.Sphere, UsdGeom.Cylinder, UsdGeom.Capsule, UsdGeom.Cone)


def _usd_object(stage, path: str, obj: dict) -> list[str]:
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    IMPLICIT_SHAPES = _implicit_shapes()
    info, k = obj["usd_info"], float(obj["scale"])
    lo, hi = info["bbox_min"], info["bbox_max"]
    place = UsdGeom.Xform.Define(stage, f"{path}/place")
    pxf = UsdGeom.Xformable(place.GetPrim())
    if obj["origin"] == "center":  # footprint centre at the pose, bottom on the floor
        pxf.AddTranslateOp().Set(Gf.Vec3d(-(lo[0] + hi[0]) / 2 * k, -(lo[1] + hi[1]) / 2 * k, -lo[2] * k))
    if info.get("up_axis") == "Y":
        pxf.AddRotateXOp().Set(90.0)
    unit = float(info.get("meters_per_unit") or 1.0) * k
    if abs(unit - 1.0) > 1e-9:
        pxf.AddScaleOp().Set(Gf.Vec3f(unit, unit, unit))
    asset = stage.DefinePrim(f"{path}/place/asset")
    root = info.get("root_prim") or ""
    if root and root != "/":
        asset.GetReferences().AddReference(obj["usd"], root)
    else:
        asset.GetReferences().AddReference(obj["usd"])
    if not asset.IsValid() or not asset.GetChildren() and not asset.GetTypeName():
        return [f"object '{obj['name']}': {obj['usd']} brought no prims"]

    dynamic, physics, mode = obj["physics"] == "dynamic", obj["physics"], obj["collision"]
    has_colliders = (info.get("colliders") or 0) > 0
    needs_edit = physics == "none" or dynamic or mode != "auto" or not has_colliders or (info.get("rigid_bodies") or 0)
    if needs_edit:
        _deinstance(asset)
    meshes = [p for p in Usd.PrimRange(asset) if p.IsA(UsdGeom.Mesh)]
    shapes = [p for p in Usd.PrimRange(asset) if any(p.IsA(t) for t in IMPLICIT_SHAPES)]
    colliders = [p for p in Usd.PrimRange(asset) if p.HasAPI(UsdPhysics.CollisionAPI)]
    bodies = [p for p in Usd.PrimRange(asset) if p.HasAPI(UsdPhysics.RigidBodyAPI)]

    if physics == "none" or mode == "box":
        for p in colliders:
            UsdPhysics.CollisionAPI(p).CreateCollisionEnabledAttr().Set(False)
    if physics != "none":
        if mode == "box":
            centre = ((0.0, 0.0) if obj["origin"] == "center" else ((lo[0] + hi[0]) / 2 * k, (lo[1] + hi[1]) / 2 * k))
            z0 = 0.0 if obj["origin"] == "center" else lo[2] * k
            cube = box(stage, f"{path}/collider", [(hi[i] - lo[i]) * k for i in range(3)],
                       (centre[0], centre[1], z0 + (hi[2] - lo[2]) * k / 2), (0.5, 0.5, 0.5))
            UsdGeom.Imageable(cube.GetPrim()).CreatePurposeAttr().Set(UsdGeom.Tokens.guide)
        elif mode != "auto" or not has_colliders:
            approx = APPROX.get(mode) or ("convexHull" if dynamic else "none")
            for p in meshes:
                UsdPhysics.CollisionAPI.Apply(p)
                UsdPhysics.MeshCollisionAPI.Apply(p).CreateApproximationAttr().Set(approx)
            for p in shapes:  # cubes, spheres... collide as they are
                UsdPhysics.CollisionAPI.Apply(p)
            if not meshes and not shapes:
                return [f"object '{obj['name']}': {obj['usd']} has no meshes or shapes to collide with"]
        elif dynamic:  # PhysX cannot simulate triangle-mesh colliders on a moving body
            for p in colliders:
                if p.IsA(UsdGeom.Mesh):
                    api = UsdPhysics.MeshCollisionAPI.Apply(p)
                    if (api.GetApproximationAttr().Get() or "none") == "none":
                        api.CreateApproximationAttr().Set("convexHull")

    if dynamic:
        if not bodies:
            stage_prim = stage.GetPrimAtPath(path)
            UsdPhysics.RigidBodyAPI.Apply(stage_prim)
            if obj.get("mass"):
                UsdPhysics.MassAPI.Apply(stage_prim).CreateMassAttr().Set(float(obj["mass"]))
    else:
        for p in bodies:  # static props keep their colliders but must not fall or be pushed
            api = UsdPhysics.RigidBodyAPI(p)
            if physics == "none":
                api.CreateRigidBodyEnabledAttr().Set(False)
            else:
                api.CreateKinematicEnabledAttr().Set(True)
    return []


def _deinstance(prim) -> None:
    """Make instanced prims under prim editable (colliders and bodies are applied per mesh)."""
    from pxr import Usd

    for _ in range(8):  # nested instancing
        instances = [p for p in Usd.PrimRange(prim) if p.IsInstance()]
        if not instances:
            return
        for p in instances:
            p.SetInstanceable(False)


def _label(prim, semantic: str) -> None:
    """Semantic class label (UsdSemantics), used by Replicator annotators."""
    try:
        from pxr import UsdSemantics
    except ImportError:
        return
    UsdSemantics.LabelsAPI.Apply(prim, "class").CreateLabelsAttr().Set([semantic])


def _string():
    from pxr import Sdf

    return Sdf.ValueTypeNames.String
