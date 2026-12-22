"""Checks on the compiled scene that a schema cannot express.

Errors stop the run before Isaac starts; warnings are reported and the run goes on.
"""
from __future__ import annotations

from collections import Counter

from . import geometry as geo

FLOOR_Z = 0.05  # a robot whose base is below this is standing on the floor


def _dupes(names: list[str]) -> list[str]:
    return sorted(n for n, c in Counter(names).items() if c > 1)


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

    for obj in spec["objects"]:
        poly = obj["footprint_polygon"]
        if not geo.inside_rect(poly, 0.0, 0.0, sx, sy):
            errors.append(f"object '{obj['name']}' ({obj['asset']}) at ({obj['pose']['x']:.2f}, {obj['pose']['y']:.2f}) "
                          f"is not fully inside the {sx:g} x {sy:g} m hall")
        if any(geo.overlap(poly, p) for p in pillar_polys):
            warnings.append(f"object '{obj['name']}' overlaps a pillar")
    objs = spec["objects"]
    for i, a in enumerate(objs):
        for b in objs[i + 1:]:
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
        for obj in spec["objects"]:
            if pose["z"] >= obj["height"] - 0.01 and not robot["z_auto"]:
                continue  # mounted on top of it (e.g. an arm on a table)
            if geo.overlap(poly, obj["footprint_polygon"]):
                errors.append(f"{where} overlaps object '{obj['name']}' ({obj['asset']})")
        for other, other_poly, other_floor in placed:
            if on_floor == other_floor and geo.overlap(poly, other_poly):
                errors.append(f"robots '{other}' and '{name}' overlap at their start poses")
        placed.append((name, poly, on_floor))
        for zone in spec["zones"]:
            if zone["type"] == "keepout" and geo.point_in_polygon((pose["x"], pose["y"]), zone["polygon"]):
                warnings.append(f"{where} starts inside keepout zone '{zone['name']}'")

    for zone in spec["zones"]:
        if not geo.inside_rect([tuple(p) for p in zone["polygon"]], 0.0, 0.0, sx, sy):
            warnings.append(f"zone '{zone['name']}' extends outside the hall")
    for sp in spec["spawn_points"]:
        if not (0.0 <= sp["pose"]["x"] <= sx and 0.0 <= sp["pose"]["y"] <= sy):
            errors.append(f"spawn point '{sp['name']}' is outside the hall")
    return errors, warnings
