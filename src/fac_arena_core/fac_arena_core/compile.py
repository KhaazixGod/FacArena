"""scenario.yaml + robots.yaml + profiles -> runs/<id>/run_spec.json (system Python, no Isaac).

Everything that can fail on a typo fails here, before Isaac's ~20 s start-up.
The Isaac runner only reads the spec, so a run can be reproduced from its folder.
"""
from __future__ import annotations

import copy
import datetime as dt
import json
import math
import re
import secrets
from pathlib import Path

import yaml

from . import assets as assetmod, catalog, description as descmod, geometry as geo, validation
from . import ros2_control as r2c
from .errors import CompileError, DescriptionError, FacArenaError
from .paths import cache_dir, profile_dirs, runs_dir, scenario_dirs
from .schema_tools import apply_defaults, validate

SPEC_FORMAT = "fac_arena.run_spec/1"
PROFILE_KEYS = ("description", "import", "joints", "base", "sensors", "ros", "footprint")
TF_MODES = ("namespaced", "prefixed")


# ---------------------------------------------------------------- loading


def load_yaml(path: Path) -> dict:
    try:
        with open(path, encoding="utf-8") as f:
            data = yaml.safe_load(f)
    except yaml.YAMLError as e:
        raise CompileError([f"{path}: YAML syntax error: {e}"]) from e
    if not isinstance(data, dict):
        raise CompileError([f"{path}: expected a mapping at the top level"])
    return data


def find_scenario(ref: str) -> Path:
    """A scenario name (folder under scenarios/), a scenario folder or a scenario.yaml path."""
    p = Path(ref).expanduser()
    if p.is_file():
        return p.resolve()
    if p.is_dir() and (p / "scenario.yaml").is_file():
        return (p / "scenario.yaml").resolve()
    for d in scenario_dirs():
        if (d / ref / "scenario.yaml").is_file():
            return (d / ref / "scenario.yaml").resolve()
    known = sorted({c.parent.name for d in scenario_dirs() for c in d.glob("*/scenario.yaml")})
    raise CompileError([f"scenario '{ref}' not found; known: {', '.join(known) or '(none)'}"])


def find_profile(ref: str, relative_to: Path) -> Path:
    """A profile name (profiles/<name>.yaml) or a path (relative to the robots file)."""
    if ref.endswith((".yaml", ".yml")) or "/" in ref:
        p = Path(ref).expanduser()
        p = p if p.is_absolute() else relative_to / p
        if p.is_file():
            return p.resolve()
        raise FacArenaError(f"profile file {p} does not exist")
    for d in profile_dirs():
        if (d / f"{ref}.yaml").is_file():
            return (d / f"{ref}.yaml").resolve()
    known = sorted({c.stem for d in profile_dirs() for c in d.glob("*.yaml")})
    raise FacArenaError(f"profile '{ref}' not found; known: {', '.join(known) or '(none)'}")


def list_available() -> dict:
    return {
        "scenarios": sorted({c.parent.name for d in scenario_dirs() for c in d.glob("*/scenario.yaml")}),
        "profiles": sorted({c.stem for d in profile_dirs() for c in d.glob("*.yaml")}),
    }


def deep_merge(base: dict, over: dict) -> dict:
    out = copy.deepcopy(base)
    for key, value in over.items():
        if isinstance(value, dict) and isinstance(out.get(key), dict):
            out[key] = deep_merge(out[key], value)
        else:
            out[key] = copy.deepcopy(value)
    return out


# ---------------------------------------------------------------- pieces


def norm_pose(pose: dict, z_default: float = 0.0) -> dict:
    return {"x": float(pose["x"]), "y": float(pose["y"]), "z": float(pose.get("z", z_default)), "yaw": geo.yaw_of(pose)}


def pillar_positions(hall: dict) -> list[list[float]]:
    pillars = hall.get("pillars")
    if not pillars:
        return []
    (sx, sy), (dx, dy), half = hall["size"], pillars["spacing"], pillars["size"] / 2
    xs = [i * dx for i in range(1, int(sx / dx) + 1) if i * dx < sx - half - 1e-6]
    ys = [j * dy for j in range(1, int(sy / dy) + 1) if j * dy < sy - half - 1e-6]
    return [[x, y] for x in xs for y in ys]


USD_PARAMS = {"scale": 1.0, "origin": "center", "collision": "auto", "mass": None}
COLLISION_MODES = ("auto", "mesh", "convex_hull", "convex_decomposition", "box")


def asset_refs(objects: list[dict], base_dir: Path, label: str, errors: list[str]) -> dict[int, assetmod.AssetRef]:
    """objects[i] -> parsed nvidia:/file: reference (builtins are left out)."""
    refs = {}
    for i, obj in enumerate(objects):
        if obj["asset"].startswith("builtin:"):
            continue
        try:
            refs[i] = assetmod.parse(obj["asset"], base_dir)
        except FacArenaError as e:
            errors.append(f"{label}: objects[{i}]: {e}")
    return refs


def _usd_object(obj: dict, ref: assetmod.AssetRef, index: dict) -> dict:
    """Footprint, height and placement data of an nvidia:/file: object, from the asset index."""
    params = dict(obj.get("params") or {})
    unknown = set(params) - set(USD_PARAMS)
    if unknown:
        raise FacArenaError(f"{obj['asset']}: unknown param(s) {sorted(unknown)}; USD assets take {sorted(USD_PARAMS)}")
    p = {**USD_PARAMS, **params}
    if not (isinstance(p["scale"], (int, float)) and p["scale"] > 0):
        raise FacArenaError(f"{obj['asset']}: params.scale must be a number > 0")
    if p["origin"] not in ("center", "asset"):
        raise FacArenaError(f"{obj['asset']}: params.origin must be 'center' or 'asset'")
    if p["collision"] not in COLLISION_MODES:
        raise FacArenaError(f"{obj['asset']}: params.collision must be one of {', '.join(COLLISION_MODES)}")
    if obj.get("physics") == "dynamic" and not ref.dynamic_ok:
        raise FacArenaError(f"{obj['asset']}: physics: dynamic is not supported for this asset "
                            f"(short names marked dynamic in nvidia_assets.yaml, and file: assets, are)")
    info, synced = assetmod.lookup(ref, index)
    out = {"kind": "usd", "ref": ref.ref, "usd": info.get("usd") if (info and synced) else None,
           "synced": synced, "scale": float(p["scale"]), "origin": p["origin"], "collision": p["collision"],
           "mass": p["mass"] if p["mass"] is not None else ref.alias.get("mass")}
    if info is None:
        out.update(footprint=None, height=0.0, footprint_offset=[0.0, 0.0], z_offset=0.0, usd_info=None)
        return out
    k = float(p["scale"])
    lo, hi = info["bbox_min"], info["bbox_max"]
    out["usd_info"] = {key: info.get(key) for key in ("meters_per_unit", "up_axis", "bbox_min", "bbox_max", "colliders",
                                                       "rigid_bodies", "instances", "root_prim")}
    out["footprint"] = [(hi[0] - lo[0]) * k, (hi[1] - lo[1]) * k]
    out["height"] = (hi[2] - lo[2]) * k
    centre = [(hi[0] + lo[0]) / 2 * k, (hi[1] + lo[1]) / 2 * k]
    out["footprint_offset"] = [0.0, 0.0] if p["origin"] == "center" else centre
    # origin: center stands the bounding box on pose.z; origin: asset puts the asset's origin there
    out["z_offset"] = 0.0 if p["origin"] == "center" else lo[2] * k
    return out


def expand_objects(objects: list[dict], label: str, errors: list[str], refs: dict | None = None,
                   index: dict | None = None) -> list[dict]:
    out, counters = [], {}
    refs = refs or {}
    for i, obj in enumerate(objects):
        try:
            if i in refs:
                built = _usd_object(obj, refs[i], index if index is not None else assetmod.load_index())
                asset_name = refs[i].name
                semantic = refs[i].alias.get("semantic", asset_name)
            elif obj["asset"].startswith("builtin:"):
                built = catalog.build(obj["asset"], obj.get("params"), obj.get("color"))
                built["kind"] = "builtin"
                asset_name = semantic = obj["asset"].partition(":")[2]
                if obj.get("physics") == "dynamic" and asset_name not in catalog.DYNAMIC_OK:
                    raise FacArenaError(f"physics: dynamic is only supported for builtin "
                                        f"{'/'.join(sorted(catalog.DYNAMIC_OK))}")
            else:
                continue  # a bad nvidia:/file: reference, already reported by asset_refs
        except FacArenaError as e:
            errors.append(f"{label}: objects[{i}]: {e}")
            continue
        base = norm_pose(obj["pose"])
        nx, ny = obj["array"]["count"] if "array" in obj else (1, 1)
        stepx, stepy = obj["array"]["step"] if "array" in obj else (0.0, 0.0)
        c, s = math.cos(base["yaw"]), math.sin(base["yaw"])
        for ix in range(nx):
            for iy in range(ny):
                lx, ly = ix * stepx, iy * stepy
                pose = dict(base, x=base["x"] + c * lx - s * ly, y=base["y"] + s * lx + c * ly)
                if obj.get("name"):
                    name = obj["name"] if nx * ny == 1 else f"{obj['name']}_{ix * ny + iy}"
                else:
                    counters[asset_name] = counters.get(asset_name, 0) + 1
                    name = f"{asset_name}_{counters[asset_name]}"
                polygon = None
                if built["footprint"]:
                    local = geo.rect(*built["footprint"], offset=tuple(built.get("footprint_offset", (0.0, 0.0))))
                    polygon = [list(p) for p in geo.transform(local, pose["x"], pose["y"], pose["yaw"])]
                entry = {
                    "name": name, "asset": obj["asset"], "kind": built["kind"], "pose": pose,
                    "physics": obj.get("physics", "static"), "semantic": obj.get("semantic", semantic),
                    "base_z": pose["z"] + built.get("z_offset", 0.0),
                    "height": built["height"], "top": built.get("top", built["height"]),
                    "container": bool(built.get("container")),
                    "mass": built.get("mass"), "footprint": built["footprint"],
                    "footprint_polygon": polygon, "source": {"index": i, "element": [ix, iy] if nx * ny > 1 else None},
                }
                if built["kind"] == "builtin":
                    entry["primitives"] = built["primitives"]
                else:
                    entry.update({k: built[k] for k in ("ref", "usd", "synced", "scale", "origin", "collision",
                                                        "usd_info")})
                out.append(entry)
    return out


def effective_joints(rules: list[dict], joints: list[dict], label: str, warnings: list[str]) -> list[dict]:
    """Per movable joint: the last matching rule wins; unmatched joints are passive (target none)."""
    compiled = []
    for rule in rules:
        try:
            compiled.append((re.compile(rule["match"]), rule))
        except re.error as e:
            raise FacArenaError(f"{label}: joints: bad regex {rule['match']!r}: {e}") from e
    used = set()
    out = []
    for j in joints:
        if j["type"] in ("fixed", "floating", "planar"):
            continue
        eff = {"name": j["name"], "type": j["type"], "target": "none", "stiffness": 0.0, "damping": 0.0,
               "max_force": None, "armature": None}
        for regex, rule in compiled:
            if regex.search(j["name"]):
                used.add(rule["match"])
                eff.update({k: rule[k] for k in ("target", "stiffness", "damping", "max_force", "armature")
                            if k in rule})
        if eff["target"] == "position" and not eff["stiffness"]:
            warnings.append(f"{label}: joint '{j['name']}' has a position target but stiffness 0; it will not hold")
        out.append(eff)
    for rule in rules:
        if rule["match"] not in used:
            warnings.append(f"{label}: joints rule {rule['match']!r} matches no movable joint")
    return out


# ---------------------------------------------------------------- main entry


def compile_run(scenario: str, robots: str | None = None, *, tf_mode: str = "namespaced", realtime: bool = True,
                gui: bool = False, write: bool = True, out_root: Path | None = None,
                run_id: str | None = None, sync_assets: bool = False) -> tuple[Path | None, dict]:
    """Validate everything and build the run spec. Raises CompileError listing every problem found.

    sync_assets: download/convert/measure nvidia: and file: assets that are not in the local
    index yet (needs ISAAC_PYTHON). A written run (write=True) needs every asset synced."""
    if tf_mode not in TF_MODES:
        raise CompileError([f"tf_mode must be one of {TF_MODES}, got '{tf_mode}'"])
    errors: list[str] = []
    warnings: list[str] = []

    scen_path = find_scenario(scenario)
    scen = load_yaml(scen_path)
    errors += validate(scen, "scenario.schema.json", scen_path.name)
    robots_path = Path(robots).expanduser().resolve() if robots else scen_path.parent / "robots.yaml"
    if robots and not robots_path.is_file() and not Path(robots).expanduser().is_absolute():
        beside = scen_path.parent / Path(robots).expanduser()  # e.g. robots:=robots_8.yaml of the scenario
        if beside.is_file():
            robots_path = beside.resolve()
    if not robots_path.is_file():
        errors.append(f"robots file {robots_path} does not exist (pass robots:=... or add robots.yaml next to the scenario)")
        raise CompileError(errors)
    rob = load_yaml(robots_path)
    errors += validate(rob, "robots.schema.json", robots_path.name)
    if errors:
        raise CompileError(errors)
    apply_defaults(scen, "scenario.schema.json")

    hall = copy.deepcopy(scen["hall"])
    hall.setdefault("floor", {})
    if hall.get("pillars"):
        hall["pillars"]["positions"] = pillar_positions(hall)
    spawn_points = [{"name": sp["name"], "pose": norm_pose(sp["pose"])} for sp in scen["spawn_points"]]
    spawn_by_name = {sp["name"]: sp for sp in spawn_points}
    refs = asset_refs(scen["objects"], scen_path.parent, scen_path.name, errors)
    index = assetmod.load_index()
    unsynced = sorted({ref.ref for ref in refs.values() if not assetmod.lookup(ref, index)[1]})
    if unsynced and sync_assets:
        try:
            assetmod.sync(unsynced)
        except FacArenaError as e:
            errors.append(str(e))
        index = assetmod.load_index()
        unsynced = sorted({ref.ref for ref in refs.values() if not assetmod.lookup(ref, index)[1]})
    objects = expand_objects(scen["objects"], scen_path.name, errors, refs, index)
    if unsynced:
        msg = (f"{len(unsynced)} asset(s) not downloaded/measured yet: {', '.join(unsynced[:4])}"
               f"{' ...' if len(unsynced) > 4 else ''}; run `fac-arena assets sync {scen['name']}`")
        (errors if write else warnings).append(msg)

    names = [r["name"] for r in rob["robots"]]
    for dup in sorted({n for n in names if names.count(n) > 1}):
        errors.append(f"{robots_path.name}: duplicate robot name '{dup}' (names are ROS namespaces)")

    resolved_cache: dict[str, descmod.ResolvedDescription] = {}
    profile_files: dict[str, str] = {}
    robot_specs = []
    for i, r in enumerate(rob["robots"]):
        name, label = r["name"], f"{robots_path.name}: robots[{i}] ({r['name']})"
        try:
            prof: dict = {}
            if "profile" in r:
                prof_path = find_profile(r["profile"], robots_path.parent)
                profile_files[r["profile"]] = str(prof_path)
                prof = load_yaml(prof_path)
                prof_errors = validate(prof, "profile.schema.json", f"profile {prof_path.name}")
                if prof_errors:
                    errors += prof_errors
                    continue
            merged = deep_merge(deep_merge(prof, {k: r[k] for k in PROFILE_KEYS if k in r}), r.get("overrides", {}))
            merged_errors = validate(merged, "profile.schema.json", f"{label} (profile + overrides)")
            if merged_errors:
                errors += merged_errors
                continue
            apply_defaults(merged, "profile.schema.json")

            base = merged["base"]
            mobile = base["type"] != "fixed"
            if base["drive"] == "physical" and mobile:
                raise FacArenaError("base.drive: physical is not implemented yet; use kinematic")
            control = merged["ros"].get("control") or ("cmd_vel" if mobile else "joint_command")
            merged["ros"]["control"] = control
            if mobile and merged["import"]["fix_base"]:
                raise FacArenaError(f"base.type {base['type']} cannot have import.fix_base: true")
            if not mobile:
                merged["import"]["fix_base"] = True

            key = json.dumps(merged["description"], sort_keys=True)
            if key not in resolved_cache:
                resolved_cache[key] = descmod.resolve(merged["description"], label)
            desc = resolved_cache[key]

            for pattern in merged["import"]["gravity_compensation"]:
                try:
                    regex = re.compile(pattern)
                except re.error as e:
                    raise FacArenaError(f"import.gravity_compensation: bad regex {pattern!r}: {e}") from e
                if not any(regex.search(link) for link in desc.links):
                    warnings.append(f"{label}: import.gravity_compensation {pattern!r} matches no link")

            seen_sensors = set()
            for sensor in merged["sensors"]:
                if sensor["name"] in seen_sensors:
                    raise FacArenaError(f"two sensors are named '{sensor['name']}'; give each a unique name")
                seen_sensors.add(sensor["name"])
                if sensor["type"] == "camera" and not sensor.get("topic"):
                    sensor["topic"] = f"camera/{sensor['name']}"
                if sensor["link"] not in desc.links:
                    raise FacArenaError(f"sensor '{sensor['name']}': link '{sensor['link']}' is not in the URDF "
                                        f"(is it enabled by a xacro arg or env var?) links: {', '.join(desc.links)}")
            for key_name in ("left", "right"):
                if base.get(key_name) and not desc.joint(base[key_name]):
                    raise FacArenaError(f"base.{key_name}: joint '{base[key_name]}' is not in the URDF")
            for wheel in base.get("wheels", []):
                if not desc.joint(wheel):
                    raise FacArenaError(f"base.wheels: joint '{wheel}' is not in the URDF")
            joints = effective_joints(merged["joints"], desc.joints, label, warnings)
            r2c_cfg = None
            if control == "ros2_control":
                r2c_cfg = merged["ros"].get("ros2_control")
                if not r2c_cfg:
                    raise FacArenaError("ros.control: ros2_control needs ros.ros2_control.controllers "
                                        "(the controllers to start; see profile.schema.json)")
                r2c_joints = r2c.select_joints(r2c_cfg, joints, desc.joints)
                r2c.check_controllers(r2c_cfg, r2c_joints)
                missing = r2c.missing_packages()
                if missing:
                    raise FacArenaError(f"ros.control: ros2_control needs the ROS 2 package(s) {', '.join(missing)}, "
                                        f"which this environment cannot find: {r2c.INSTALL_HINT}")
        except (FacArenaError, DescriptionError) as e:
            errors.append(f"{label}: {e}")
            continue

        if "spawn_point" in r:
            if r["spawn_point"] not in spawn_by_name:
                errors.append(f"{label}: spawn_point '{r['spawn_point']}' is not defined in {scen_path.name} "
                              f"(defined: {', '.join(spawn_by_name) or 'none'})")
                continue
            src_pose = spawn_by_name[r["spawn_point"]]["pose"]
            z_given = False
        else:
            src_pose = norm_pose(r["pose"])
            z_given = "z" in r["pose"]
        pose = dict(src_pose)
        z_auto = mobile and not z_given
        if z_auto:
            pose["z"] = 0.0

        prefix = f"{name}/" if tf_mode == "prefixed" else ""
        ros = dict(merged["ros"])
        ros.update({
            "namespace": name, "frame_prefix": prefix,
            "tf_topic": "/tf" if tf_mode == "prefixed" else f"/{name}/tf",
            "tf_static_topic": "/tf_static" if tf_mode == "prefixed" else f"/{name}/tf_static",
            "odom_frame": f"{prefix}odom", "base_frame": f"{prefix}{desc.root_link}",
        })
        ros.pop("ros2_control", None)  # a profile may carry the section for robots that switch to it
        if r2c_cfg:
            ros["ros2_control"] = {"update_rate": r2c_cfg["update_rate"], "joints": r2c_joints,
                                   "controllers": r2c_cfg["controllers"], **r2c.topics(name), "params_file": None}
        sensors = [dict(s, frame_id=f"{prefix}{s['link']}") for s in merged["sensors"]]
        footprint = merged.get("footprint")
        robot_specs.append({
            "name": name, "profile": r.get("profile"), "pose": pose, "z_auto": z_auto,
            "description": {
                "package": desc.package, "root": str(desc.root), "entry": str(desc.entry), "root_link": desc.root_link,
                "links": desc.links, "joints": desc.joints, "content_hash": desc.content_hash,
                "usd": str(Path(merged["description"]["usd"]).expanduser()) if merged["description"].get("usd") else None,
            },
            "_resolved": desc,
            "import": merged["import"], "joints": joints, "base": base, "sensors": sensors, "ros": ros,
            "footprint": footprint,
            "footprint_polygon": ([list(p) for p in geo.transform(geo.footprint_local(footprint), pose["x"], pose["y"],
                                                                  pose["yaw"])] if footprint else None),
        })

    spec = {
        "format": SPEC_FORMAT,
        "run_id": run_id or f"{scen['name']}-{dt.datetime.now():%Y%m%d-%H%M%S}-{secrets.token_hex(2)}",
        "created": dt.datetime.now().isoformat(timespec="seconds"),
        "inputs": {"scenario": str(scen_path), "robots": str(robots_path), "profiles": profile_files,
                   "asset_index": str(assetmod.index_path())},
        "options": {"tf_mode": tf_mode, "realtime": realtime, "gui": gui, "fabric": True,
                    "cache_dir": str(cache_dir())},
        "scenario": {"name": scen["name"], "description": scen.get("description", "")},
        "hall": hall, "physics": scen["physics"], "budget": scen.get("budget", {}),
        "spawn_points": spawn_points, "zones": scen["zones"],
        "objects": objects, "robots": robot_specs,
    }
    # geometric checks run on whatever compiled, so one bad robot does not hide the others' problems
    sem_errors, sem_warnings = validation.check(spec)
    errors = list(dict.fromkeys(errors + sem_errors))
    warnings = list(dict.fromkeys(warnings + sem_warnings))
    if errors:
        raise CompileError(errors, warnings)

    run_dir = None
    if write:
        run_dir = (out_root or runs_dir()) / spec["run_id"]
        for robot in spec["robots"]:
            rc = robot["ros"].get("ros2_control")
            ros_urdf, isaac_urdf = robot["_resolved"].write(
                run_dir / "robots", robot["name"], ros_extra=r2c.urdf_block(robot["name"], rc["joints"]) if rc else "")
            robot["urdf"] = {"ros": str(ros_urdf), "isaac": str(isaac_urdf)}
            if rc:
                params = run_dir / "robots" / f"{robot['name']}.controllers.yaml"
                params.write_text(yaml.safe_dump(r2c.parameters(robot["name"], rc), sort_keys=False), encoding="utf-8")
                rc["params_file"] = str(params)
    for robot in spec["robots"]:
        robot.pop("_resolved")
        robot.setdefault("urdf", None)
    spec["warnings"] = warnings
    if write:
        (run_dir / "run_spec.json").write_text(json.dumps(spec, indent=2), encoding="utf-8")
    return run_dir, spec
