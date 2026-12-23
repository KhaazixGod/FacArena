"""URDF -> USD import (cached), spawning at the YAML pose, drive gains."""
from __future__ import annotations

import hashlib
import json
import math
import os
import re
import shutil
import time
from pathlib import Path

from .app import log

FRICTIONLESS = "/World/PhysicsMaterials/Frictionless"
COLLISION_TYPES = {"convex_hull": "Convex Hull", "convex_decomposition": "Convex Decomposition",
                   "bounding_cube": "Bounding Cube", "bounding_sphere": "Bounding Sphere"}


def _model_name(urdf_text: str, fallback: str) -> str:
    m = re.search(r"<robot[^>]*\bname\s*=\s*[\"']([^\"']+)", urdf_text)
    return re.sub(r"[^A-Za-z0-9_]", "_", m.group(1)) if m else fallback


# import options applied to the spawned robot, not to the cached USD: they must not change its cache key
SPAWN_TIME_IMPORT_KEYS = ("gravity_compensation",)


def import_usd(robot: dict, cache_root: Path, isaac_version: str) -> str:
    """The robot's USD: description.usd if given, else the URDF imported once per (URDF, meshes, config, Isaac)."""
    if robot["description"].get("usd"):
        return robot["description"]["usd"]
    targets = {f"^{re.escape(j['name'])}$": j["target"] for j in robot["joints"]}
    imported = {k: v for k, v in robot["import"].items() if k not in SPAWN_TIME_IMPORT_KEYS}
    config = {"import": imported, "targets": targets, "isaac": isaac_version, "importer_layout": 1}
    key = hashlib.sha256((robot["description"]["content_hash"] + json.dumps(config, sort_keys=True)).encode()).hexdigest()
    folder = cache_root / "robots" / key[:16]
    marker = folder / ".usd_path"
    if marker.exists():
        usd = marker.read_text(encoding="utf-8").strip()
        if os.path.exists(usd):
            log(f"{robot['name']}: robot USD from cache {usd}")
            return usd

    from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig

    urdf_text = Path(robot["urdf"]["isaac"]).read_text(encoding="utf-8")
    model = _model_name(urdf_text, robot["name"])
    # always into an empty folder: the importer writes <stem>_N when <stem> already exists
    shutil.rmtree(folder, ignore_errors=True)
    (folder / "src").mkdir(parents=True)
    src = folder / "src" / f"{model}.urdf"
    src.write_text(urdf_text, encoding="utf-8")
    imp = robot["import"]
    kwargs = dict(urdf_path=str(src), usd_path=str(folder / "usd"), fix_base=bool(imp["fix_base"]),
                  collision_type=COLLISION_TYPES[imp["collision"]], merge_fixed_joints=bool(imp["merge_fixed_joints"]),
                  allow_self_collision=bool(imp["self_collision"]), joint_target_type=targets or "none")
    if imp.get("link_density"):
        kwargs["link_density"] = float(imp["link_density"])
    started = time.time()
    usd = URDFImporter(URDFImporterConfig(**kwargs)).import_urdf()
    _fix_prismatic_velocity(usd)
    marker.write_text(usd, encoding="utf-8")
    log(f"{robot['name']}: imported {model} -> {usd} in {time.time() - started:.1f}s")
    return usd


def _fix_prismatic_velocity(usd_path: str) -> None:
    """The importer converts every URDF velocity limit rad/s -> deg/s, prismatic joints included."""
    from pxr import Usd, UsdPhysics

    stage = Usd.Stage.Open(usd_path)
    changed = 0
    for prim in stage.Traverse():
        vel = prim.GetAttribute("urdf:limit:velocity")
        if prim.IsA(UsdPhysics.PrismaticJoint) and vel and vel.Get() is not None:
            prim.GetAttribute("physxJoint:maxJointVelocity").Set(vel.Get())
            changed += 1
    if changed:
        for layer in stage.GetLayerStack(includeSessionLayers=False):
            if layer.dirty:
                layer.Save()


def spawn(stage, robot: dict, usd: str) -> str:
    from pxr import Gf, UsdGeom

    path = f"/World/Robots/{robot['name']}"
    prim = stage.DefinePrim(path, "Xform")
    prim.GetReferences().AddReference(usd)
    variants = prim.GetVariantSets()
    if variants.HasVariantSet("Physics"):
        variants.GetVariantSet("Physics").SetVariantSelection("physx")
    xf = UsdGeom.Xformable(prim)
    xf.ClearXformOpOrder()
    pose = robot["pose"]
    xf.AddTranslateOp().Set(Gf.Vec3d(pose["x"], pose["y"], pose["z"]))
    xf.AddRotateZOp().Set(math.degrees(pose["yaw"]))
    return path


def drop_to_floor(stage, path: str, clearance: float = 0.003) -> float:
    """Raise/lower a robot so its lowest geometry sits just above z = 0; returns the new z."""
    from pxr import Gf, Usd, UsdGeom

    prim = stage.GetPrimAtPath(path)
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render,
                                                       UsdGeom.Tokens.proxy, UsdGeom.Tokens.guide])
    box = cache.ComputeWorldBound(prim).ComputeAlignedBox()
    if box.IsEmpty():
        log(f"{path}: empty bounding box, left at its z")
        return 0.0
    op = next(op for op in UsdGeom.Xformable(prim).GetOrderedXformOps() if op.GetOpType() == UsdGeom.XformOp.TypeTranslate)
    t = op.Get()
    z = t[2] - box.GetMin()[2] + clearance
    op.Set(Gf.Vec3d(t[0], t[1], z))
    return z


def find_child(stage, root_path: str, name: str) -> str | None:
    from pxr import Usd

    for prim in Usd.PrimRange(stage.GetPrimAtPath(root_path)):
        if prim.GetName() == name:
            return str(prim.GetPath())
    return None


def link_prim(stage, robot_path: str, link: str) -> str | None:
    """Prim of a URDF link: the importer puts links under <robot>/Geometry (nested by kinematic tree)."""
    geometry = f"{robot_path}/Geometry"
    if stage.GetPrimAtPath(geometry):
        found = find_child(stage, geometry, link)
        if found:
            return found
    return find_child(stage, robot_path, link)


def root_body(stage, robot_path: str) -> str | None:
    """The articulation's root rigid body (what the tensor view reports poses for)."""
    from pxr import Usd, UsdPhysics

    start = articulation_root(stage, robot_path) or robot_path
    for prim in Usd.PrimRange(stage.GetPrimAtPath(start)):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            return str(prim.GetPath())
    return None


def articulation_root(stage, root_path: str) -> str | None:
    from pxr import Usd, UsdPhysics

    for prim in Usd.PrimRange(stage.GetPrimAtPath(root_path)):
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            return str(prim.GetPath())
    return None


def apply_joint_gains(stage, path: str, joints: list[dict]) -> list[str]:
    """Author stiffness/damping/maxForce (SI in the profile; USD angular drives are per degree) and armature."""
    from pxr import PhysxSchema, Usd, UsdPhysics

    by_name = {j["name"]: j for j in joints}
    done = []
    for prim in Usd.PrimRange(stage.GetPrimAtPath(path)):
        j = by_name.get(prim.GetName())
        if j is None or not prim.IsA(UsdPhysics.Joint):
            continue
        angular = prim.IsA(UsdPhysics.RevoluteJoint)
        kind = "angular" if angular else "linear"
        if j.get("armature"):  # SI for both joint types
            PhysxSchema.PhysxJointAPI.Apply(prim).CreateArmatureAttr().Set(float(j["armature"]))
        drive = UsdPhysics.DriveAPI.Get(prim, kind)
        if j["target"] == "none":
            if prim.HasAPI(UsdPhysics.DriveAPI, kind):
                drive.CreateStiffnessAttr().Set(0.0)
                drive.CreateDampingAttr().Set(float(j.get("damping") or 0.0) * (math.pi / 180 if angular else 1.0))
            done.append(j["name"])
            continue
        drive = UsdPhysics.DriveAPI.Apply(prim, kind)
        scale = math.pi / 180.0 if angular else 1.0
        drive.CreateTypeAttr().Set("force")
        drive.CreateStiffnessAttr().Set(float(j.get("stiffness") or 0.0) * scale)
        drive.CreateDampingAttr().Set(float(j.get("damping") or 0.0) * scale)
        if j.get("max_force"):
            drive.CreateMaxForceAttr().Set(float(j["max_force"]))
        done.append(j["name"])
    return done


def set_gravity_compensation(stage, path: str, patterns: list[str]) -> list[str]:
    """Bodies whose link name matches a pattern ignore gravity; returns their names."""
    from pxr import PhysxSchema, Usd, UsdPhysics

    regexes = [re.compile(p) for p in patterns]
    done = []
    for prim in Usd.PrimRange(stage.GetPrimAtPath(path)):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI) and any(r.search(prim.GetName()) for r in regexes):
            PhysxSchema.PhysxRigidBodyAPI.Apply(prim).CreateDisableGravityAttr().Set(True)
            done.append(prim.GetName())
    return done


def set_self_collision(stage, articulation_path: str, enabled: bool) -> None:
    from pxr import PhysxSchema

    prim = stage.GetPrimAtPath(articulation_path)
    PhysxSchema.PhysxArticulationAPI.Apply(prim).CreateEnabledSelfCollisionsAttr().Set(bool(enabled))


def bind_frictionless(stage, prim_paths: list[str]) -> None:
    """Kinematic bases: wheels must not fight the written velocity (combine mode min, see Phase 0)."""
    from pxr import PhysxSchema, UsdPhysics, UsdShade

    if not stage.GetPrimAtPath(FRICTIONLESS):
        material = UsdShade.Material.Define(stage, FRICTIONLESS)
        api = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
        api.CreateStaticFrictionAttr().Set(0.0)
        api.CreateDynamicFrictionAttr().Set(0.0)
        api.CreateRestitutionAttr().Set(0.0)
        physx = PhysxSchema.PhysxMaterialAPI.Apply(material.GetPrim())
        physx.CreateFrictionCombineModeAttr().Set("min")
        physx.CreateRestitutionCombineModeAttr().Set("min")
    material = UsdShade.Material(stage.GetPrimAtPath(FRICTIONLESS))
    for p in prim_paths:
        UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath(p)).Bind(
            material, bindingStrength=UsdShade.Tokens.strongerThanDescendants, materialPurpose="physics")
