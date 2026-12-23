"""Write moved object poses back into scenario.yaml (the Phase 2 layout editor, /arena/export_layout).

Move objects in the Isaac Sim GUI by their root prim (/World/Factory/Objects/<name>), then call the
service: the runner reads every object's pose and this module edits the scenario file in place.

Only the pose numbers change. PyYAML's composer gives the exact source span of every scalar, so
values are replaced where they stand and a missing key (z, yaw_deg) is added next to the others:
comments, key order, flow or block style and number formatting elsewhere stay as written.

An array entry (array: {count, step}) has one pose for all its elements. It is updated when its
elements still form the same grid (moved or turned together, e.g. as one selection); elements moved
on their own are reported, not exported.
"""
from __future__ import annotations

import math
from pathlib import Path

import yaml

from .errors import FacArenaError

TOL_M = 1e-3  # a move below 1 mm ...
TOL_RAD = math.radians(0.05)  # ... or 0.05 deg is not a move


class LayoutError(FacArenaError):
    pass


def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def _moved(old: dict, new: tuple) -> bool:
    x, y, z, yaw = new
    return (abs(x - old["x"]) > TOL_M or abs(y - old["y"]) > TOL_M or abs(z - old["z"]) > TOL_M
            or abs(_wrap(yaw - old["yaw"])) > TOL_RAD)


def pose_updates(objects: list[dict], current: dict[str, tuple]) -> tuple[dict[int, dict], list[str]]:
    """New poses per scenario object entry.

    objects: the compiled spec's objects (each with name, pose and source {index, element});
    current: object name -> (x, y, z, yaw) on the stage now. Returns ({entry index: pose with
    x, y, z, yaw (rad)} for the entries that moved, problems)."""
    groups: dict[int, list[dict]] = {}
    for obj in objects:
        groups.setdefault(obj["source"]["index"], []).append(obj)
    updates, problems = {}, []
    for index, elems in sorted(groups.items()):
        missing = [e["name"] for e in elems if e["name"] not in current]
        if missing:
            problems.append(f"objects entry {index}: no pose for {', '.join(missing)} (not on the stage)")
            continue
        if not any(_moved(e["pose"], current[e["name"]]) for e in elems):
            continue
        first = next((e for e in elems if not e["source"].get("element") or e["source"]["element"] == [0, 0]), None)
        if first is None:
            problems.append(f"objects entry {index}: element [0, 0] is missing")
            continue
        x0, y0, z0, yaw0 = current[first["name"]]
        if len(elems) > 1:  # the others must still sit where the grid puts them around element 0
            o, bad = first["pose"], []
            c0, s0, c1, s1 = math.cos(o["yaw"]), math.sin(o["yaw"]), math.cos(yaw0), math.sin(yaw0)
            for e in elems:
                dx, dy = e["pose"]["x"] - o["x"], e["pose"]["y"] - o["y"]
                lx, ly = c0 * dx + s0 * dy, -s0 * dx + c0 * dy  # grid offset in the entry's frame
                x, y, z, yaw = current[e["name"]]
                if (math.hypot(x - (x0 + c1 * lx - s1 * ly), y - (y0 + s1 * lx + c1 * ly)) > 10 * TOL_M
                        or abs(z - z0 - (e["pose"]["z"] - o["z"])) > 10 * TOL_M
                        or abs(_wrap(yaw - yaw0)) > 10 * TOL_RAD):
                    bad.append(e["name"])
            if bad:
                problems.append(f"array '{elems[0]['name'].rsplit('_', 1)[0]}' (objects entry {index}): "
                                f"{', '.join(bad)} moved on their own; an array keeps one pose, so move all its "
                                f"elements together or split the entry")
                continue
        updates[index] = {"x": x0, "y": y0, "z": z0, "yaw": _wrap(yaw0)}
    return updates, problems


def _num(v: float, digits: int) -> str:
    s = f"{round(v, digits) + 0.0:.{digits}f}".rstrip("0")
    return s + "0" if s.endswith(".") else s


def _key_nodes(mapping: yaml.MappingNode) -> dict[str, tuple]:
    return {k.value: (k, v) for k, v in mapping.value if isinstance(k, yaml.ScalarNode)}


def apply(text: str, updates: dict[int, dict], old_poses: dict[int, dict] | None = None) -> str:
    """scenario.yaml text with objects[i].pose set to updates[i] (x, y, z, yaw in rad).

    z is written when the entry had one or it changed (old_poses[i]["z"]); the heading keeps the
    entry's unit (yaw_deg or yaw) and is added as yaw_deg when it was missing and is not zero."""
    root = yaml.compose(text)
    if not isinstance(root, yaml.MappingNode):
        raise LayoutError("scenario.yaml is not a mapping")
    top = _key_nodes(root)
    if "objects" not in top or not isinstance(top["objects"][1], yaml.SequenceNode):
        raise LayoutError("scenario.yaml has no objects list")
    items = top["objects"][1].value
    edits: list[tuple[int, int, str]] = []  # (start, end, replacement) in the original text
    for index, pose in updates.items():
        if not 0 <= index < len(items) or not isinstance(items[index], yaml.MappingNode):
            raise LayoutError(f"objects entry {index} not found in the scenario file")
        fields = _key_nodes(items[index])
        if "pose" not in fields or not isinstance(fields["pose"][1], yaml.MappingNode):
            raise LayoutError(f"objects entry {index} has no pose mapping")
        node = fields["pose"][1]
        keys = _key_nodes(node)
        old = (old_poses or {}).get(index, {})
        values = {"x": _num(pose["x"], 3), "y": _num(pose["y"], 3)}
        if "z" in keys or abs(pose["z"] - old.get("z", pose["z"])) > TOL_M:
            values["z"] = _num(pose["z"], 3)
        if "yaw" in keys:
            values["yaw"] = _num(pose["yaw"], 4)
        elif "yaw_deg" in keys or abs(pose["yaw"]) > TOL_RAD:
            values["yaw_deg"] = _num(math.degrees(pose["yaw"]), 2)
        add = []
        for key, value in values.items():
            if key in keys:
                v = keys[key][1]
                if not isinstance(v, yaml.ScalarNode):
                    raise LayoutError(f"objects entry {index}: pose.{key} is not a number")
                edits.append((v.start_mark.index, v.end_mark.index, value))
            else:
                add.append(f"{key}: {value}")
        if add:
            last = node.value[-1][1]
            if node.flow_style:  # {x: 1, y: 2} -> {x: 1, y: 2, yaw_deg: 30}
                edits.append((last.end_mark.index, last.end_mark.index, "".join(f", {a}" for a in add)))
            else:  # one more "key: value" line, indented like the pose's first key
                eol = text.find("\n", last.end_mark.index)
                eol = len(text) if eol < 0 else eol
                indent = " " * node.value[0][0].start_mark.column
                edits.append((eol, eol, "".join(f"\n{indent}{a}" for a in add)))
    out = text
    for start, end, value in sorted(edits, key=lambda e: e[0], reverse=True):
        out = out[:start] + value + out[end:]
    _check(text, out, updates)
    return out


def _check(before: str, after: str, updates: dict[int, dict]) -> None:
    """The edited file must load, with only the updated poses changed."""
    old, new = yaml.safe_load(before), yaml.safe_load(after)
    for index, pose in updates.items():
        p = new["objects"][index]["pose"]
        yaw = math.radians(p["yaw_deg"]) if "yaw_deg" in p else p.get("yaw", 0.0)
        if (abs(p["x"] - pose["x"]) > 1e-3 or abs(p["y"] - pose["y"]) > 1e-3
                or abs(_wrap(yaw - pose["yaw"])) > 1e-3 or ("z" in p and abs(p["z"] - pose["z"]) > 1e-3)):
            raise LayoutError(f"internal error: objects entry {index} reads back as {p}")
        new["objects"][index]["pose"] = old["objects"][index]["pose"]
    if new != old:
        raise LayoutError("internal error: the edit changed more than the poses")


def export(scenario_path: str | Path, objects: list[dict], current: dict[str, tuple],
           backup_dir: str | Path | None = None) -> dict:
    """Write the moved objects' poses into the scenario file. The file as it was before the first
    export into backup_dir (the run folder) is kept there; later exports do not overwrite it.

    Returns {"updated": [entry names], "problems": [...], "path": ..., "backup": ...}."""
    path = Path(scenario_path)
    updates, problems = pose_updates(objects, current)
    result = {"updated": [], "problems": problems, "path": str(path), "backup": None}
    if not updates:
        return result
    text = path.read_text(encoding="utf-8")
    old_poses = {}
    for obj in objects:
        if obj["source"]["index"] in updates and (not obj["source"].get("element") or obj["source"]["element"] == [0, 0]):
            old_poses[obj["source"]["index"]] = obj["pose"]
    new_text = apply(text, updates, old_poses)
    if backup_dir is not None:
        backup = Path(backup_dir) / f"{path.name}.before_export"
        if not backup.exists():
            backup.parent.mkdir(parents=True, exist_ok=True)
            backup.write_text(text, encoding="utf-8")
        result["backup"] = str(backup)
    path.write_text(new_text, encoding="utf-8")
    entries = yaml.safe_load(new_text)["objects"]
    result["updated"] = [entries[i].get("name", f"entry {i} ({entries[i]['asset']})") for i in sorted(updates)]
    return result
