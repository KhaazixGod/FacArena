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

from . import catalog, description as descmod, geometry as geo, validation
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


def expand_objects(objects: list[dict], label: str, errors: list[str]) -> list[dict]:
    out, counters = [], {}
    for i, obj in enumerate(objects):
        try:
            built = catalog.build(obj["asset"], obj.get("params"), obj.get("color"))
        except FacArenaError as e:
            errors.append(f"{label}: objects[{i}]: {e}")
            continue
        asset_name = obj["asset"].partition(":")[2]
        if obj.get("physics") == "dynamic" and asset_name not in catalog.DYNAMIC_OK:
            errors.append(f"{label}: objects[{i}]: physics: dynamic is only supported for builtin "
                          f"{'/'.join(sorted(catalog.DYNAMIC_OK))}")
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
                local = geo.rect(*built["footprint"])
                out.append({
                    "name": name, "asset": obj["asset"], "pose": pose, "physics": obj.get("physics", "static"),
                    "semantic": obj.get("semantic", asset_name), "height": built["height"],
                    "mass": built.get("mass"), "footprint": built["footprint"],
                    "footprint_polygon": [list(p) for p in geo.transform(local, pose["x"], pose["y"], pose["yaw"])],
                    "primitives": built["primitives"],
                })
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
               "max_force": None}
        for regex, rule in compiled:
            if regex.search(j["name"]):
                used.add(rule["match"])
                eff.update({k: rule[k] for k in ("target", "stiffness", "damping", "max_force") if k in rule})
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
                run_id: str | None = None) -> tuple[Path | None, dict]:
    """Validate everything and build the run spec. Raises CompileError listing every problem found."""
    if tf_mode not in TF_MODES:
        raise CompileError([f"tf_mode must be one of {TF_MODES}, got '{tf_mode}'"])
    errors: list[str] = []
    warnings: list[str] = []

    scen_path = find_scenario(scenario)
    scen = load_yaml(scen_path)
    errors += validate(scen, "scenario.schema.json", scen_path.name)
    robots_path = Path(robots).expanduser().resolve() if robots else scen_path.parent / "robots.yaml"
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
    objects = expand_objects(scen["objects"], scen_path.name, errors)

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
            if control == "ros2_control":
                raise FacArenaError("ros.control: ros2_control comes in Phase 2; use joint_command for now")
            merged["ros"]["control"] = control
            if mobile and merged["import"]["fix_base"]:
                raise FacArenaError(f"base.type {base['type']} cannot have import.fix_base: true")
            if not mobile:
                merged["import"]["fix_base"] = True

            key = json.dumps(merged["description"], sort_keys=True)
            if key not in resolved_cache:
                resolved_cache[key] = descmod.resolve(merged["description"], label)
            desc = resolved_cache[key]

            for sensor in merged["sensors"]:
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
        "inputs": {"scenario": str(scen_path), "robots": str(robots_path), "profiles": profile_files},
        "options": {"tf_mode": tf_mode, "realtime": realtime, "gui": gui, "fabric": True,
                    "cache_dir": str(cache_dir())},
        "scenario": {"name": scen["name"], "description": scen.get("description", "")},
        "hall": hall, "physics": scen["physics"], "spawn_points": spawn_points, "zones": scen["zones"],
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
            ros_urdf, isaac_urdf = robot["_resolved"].write(run_dir / "robots", robot["name"])
            robot["urdf"] = {"ros": str(ros_urdf), "isaac": str(isaac_urdf)}
    for robot in spec["robots"]:
        robot.pop("_resolved")
        robot.setdefault("urdf", None)
    spec["warnings"] = warnings
    if write:
        (run_dir / "run_spec.json").write_text(json.dumps(spec, indent=2), encoding="utf-8")
    return run_dir, spec
