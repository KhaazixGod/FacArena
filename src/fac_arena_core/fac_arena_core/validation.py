"""Checks on the compiled scene that a schema cannot express.

Errors stop the run before Isaac starts; warnings are reported and the run goes on.
"""
from __future__ import annotations

from collections import Counter

from . import geometry as geo

FLOOR_Z = 0.05  # a robot whose base is below this is standing on the floor


def _dupes(names: list[str]) -> list[str]:
    return sorted(n for n, c in Counter(names).items() if c > 1)


def _bottom(obj: dict) -> float:
    """World z of the object's lowest point (differs from pose z for USD assets placed by their origin)."""
    return obj.get("base_z", obj["pose"]["z"])


def _stacked(top: dict, below: dict) -> bool:
    """top stands on below (a box on a pallet) or on one of its levels (goods in a rack)."""
    if below.get("container") and _bottom(top) > _bottom(below) + 0.05:
        return True
    return _bottom(top) >= _bottom(below) + below.get("top", below["height"]) - 0.02


def check(spec: dict) -> tuple[list[str], list[str]]:
    errors: list[str] = []
    warnings: list[str] = []
    hall = spec["hall"]
    sx, sy = hall["size"]

    for kind, items in (("object", spec["objects"]),
                        ("spawn point", spec["spawn_points"]), ("zone", spec["zones"])):
        for name in _dupes([i["name"] for i in items]):
            errors.append(f"duplicate {kind} name '{name}'")

    pillar = hall.get("pillars")
    pillar_polys = [geo.transform(geo.rect(pillar["size"], pillar["size"]), x, y, 0.0)
                    for x, y in pillar["positions"]] if pillar else []

    objs = [o for o in spec["objects"] if o["footprint_polygon"]]
    for obj in spec["objects"]:
        if not obj["footprint_polygon"]:
            warnings.append(f"object '{obj['name']}' ({obj['asset']}): size unknown until the asset is synced; "
                            f"overlap checks skipped")
    for obj in objs:
        poly = obj["footprint_polygon"]
        if not geo.inside_rect(poly, 0.0, 0.0, sx, sy):
            errors.append(f"object '{obj['name']}' ({obj['asset']}) at ({obj['pose']['x']:.2f}, {obj['pose']['y']:.2f}) "
                          f"is not fully inside the {sx:g} x {sy:g} m hall")
        if any(geo.overlap(poly, p) for p in pillar_polys):
            warnings.append(f"object '{obj['name']}' overlaps a pillar")
    for i, a in enumerate(objs):
        for b in objs[i + 1:]:
            if _stacked(a, b) or _stacked(b, a) or a["asset"] == b["asset"] == "builtin:fence":
                continue  # fence segments share their corner posts
            if geo.overlap(a["footprint_polygon"], b["footprint_polygon"]):
                warnings.append(f"objects '{a['name']}' and '{b['name']}' overlap (fine if one stands on the other)")

    placed = []
    for robot in spec["robots"]:
        pose, name = robot["pose"], robot["name"]
        poly = robot.get("footprint_polygon")
        where = f"robot '{name}' at ({pose['x']:.2f}, {pose['y']:.2f})"
        if poly is None:
            if not (0.0 <= pose["x"] <= sx and 0.0 <= pose["y"] <= sy):
                errors.append(f"{where} is outside the {sx:g} x {sy:g} m hall")
            if robot["base"]["type"] != "fixed":
                warnings.append(f"robot '{name}' has no footprint; overlap checks skipped")
            continue
        if not geo.inside_rect(poly, 0.0, 0.0, sx, sy):
            errors.append(f"{where} does not fit inside the {sx:g} x {sy:g} m hall")
        on_floor = robot["z_auto"] or pose["z"] < FLOOR_Z
        if on_floor:
            for p in pillar_polys:
                if geo.overlap(poly, p):
                    errors.append(f"{where} overlaps a pillar")
                    break
        for obj in objs:
            if pose["z"] >= _bottom(obj) + obj.get("top", obj["height"]) - 0.01 and not robot["z_auto"]:
                continue  # mounted on top of it (e.g. an arm on a table)
            if geo.overlap(poly, obj["footprint_polygon"]):
                errors.append(f"{where} overlaps object '{obj['name']}' ({obj['asset']})")
        for other, other_poly, other_floor in placed:
            if on_floor == other_floor and geo.overlap(poly, other_poly):
                errors.append(f"robots '{other}' and '{name}' overlap at their start poses")
        placed.append((name, poly, on_floor))
        for zone in spec["zones"] if robot["base"]["type"] != "fixed" else []:  # keep-outs are for mobile robots
            if zone["type"] == "keepout" and geo.point_in_polygon((pose["x"], pose["y"]), zone["polygon"]):
                warnings.append(f"{where} starts inside keepout zone '{zone['name']}'")

    for zone in spec["zones"]:
        if not geo.inside_rect([tuple(p) for p in zone["polygon"]], 0.0, 0.0, sx, sy):
            warnings.append(f"zone '{zone['name']}' extends outside the hall")
    for sp in spec["spawn_points"]:
        if not (0.0 <= sp["pose"]["x"] <= sx and 0.0 <= sp["pose"]["y"] <= sy):
            errors.append(f"spawn point '{sp['name']}' is outside the hall")

    physics = spec.get("physics", {})
    if physics.get("deterministic") and physics.get("device", "cpu") == "gpu":
        errors.append("physics: deterministic: true needs device: cpu")

    # rendered sensors render on every frame whatever their rate (docs/phase2-notes.md, sensor budget)
    rendered = [f"{r['name']}/{s.get('name', s['type'])}" for r in spec["robots"] for s in r.get("sensors", [])
                if s.get("enabled", True) and (s["type"] == "camera" or s.get("engine") == "rtx")]
    budget = spec.get("budget", {}).get("rendered_sensors", 1)
    if len(rendered) > budget:
        warnings.append(f"{len(rendered)} rendered sensors ({', '.join(rendered)}) exceed the scenario's budget of "
                        f"{budget}: they render on every frame (RTX 3070 Ti: ~10-13 ms for the first, ~5-9 ms "
                        f"each after), so the run may fall below real time; raise budget.rendered_sensors "
                        f"to accept that")
    return errors, warnings
