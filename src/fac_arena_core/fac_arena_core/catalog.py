"""Built-in parametric assets, compiled to box primitives.

Each builtin becomes a list of boxes in the object's local frame (origin on the
floor at the footprint centre, +X along the object's length), plus its 2D
footprint and height. The Isaac side only instantiates boxes, so the geometry
and the footprint used for validation can never disagree.

A primitive may carry a "name" (the prim name, e.g. the conveyor's "belt") and
"collide": false for decals such as a charger's floor plate.
"""
from __future__ import annotations

from typing import Any

from .errors import FacArenaError

WOOD = (0.72, 0.55, 0.35)
CARDBOARD = (0.66, 0.50, 0.33)
STEEL = (0.55, 0.56, 0.58)
DARK_STEEL = (0.25, 0.25, 0.28)
RACK_BLUE = (0.10, 0.25, 0.60)
RACK_ORANGE = (0.95, 0.45, 0.05)
SAFETY_YELLOW = (0.95, 0.75, 0.05)
MACHINE_GREY = (0.78, 0.80, 0.80)
GLASS = (0.35, 0.50, 0.60)
RUBBER = (0.08, 0.08, 0.09)
GREEN = (0.10, 0.65, 0.25)


def _box(size, center, color, *, name: str | None = None, collide: bool = True) -> dict:
    out = {"shape": "box", "size": [float(v) for v in size], "center": [float(v) for v in center],
           "color": [float(v) for v in color]}
    if name:
        out["name"] = name
    if not collide:
        out["collide"] = False
    return out


def _params(params: dict, defaults: dict, asset: str) -> dict:
    unknown = set(params) - set(defaults)
    if unknown:
        raise FacArenaError(f"builtin:{asset}: unknown param(s) {sorted(unknown)}; known: {sorted(defaults)}")
    return {**defaults, **params}


def box(params: dict, color) -> dict:
    p = _params(params, {"size": [1.0, 1.0, 1.0], "mass": 10.0}, "box")
    sx, sy, sz = p["size"]
    return {"primitives": [_box((sx, sy, sz), (0, 0, sz / 2), color or CARDBOARD)],
            "footprint": [sx, sy], "height": sz, "mass": p["mass"]}


def pallet(params: dict, color) -> dict:
    """EUR pallet 1.2 x 0.8 x 0.144 m: top deck, 3x3 blocks, 3 bottom boards."""
    p = _params(params, {"mass": 25.0}, "pallet")
    c = color or WOOD
    prims = [_box((1.2, 0.8, 0.022), (0, 0, 0.133), c)]
    for x in (-0.5275, 0.0, 0.5275):
        for y in (-0.35, 0.0, 0.35):
            prims.append(_box((0.145, 0.1, 0.078), (x, y, 0.061), c))
    for y in (-0.35, 0.0, 0.35):
        prims.append(_box((1.2, 0.1, 0.022), (0, y, 0.011), c))
    return {"primitives": prims, "footprint": [1.2, 0.8], "height": 0.144, "mass": p["mass"]}


def rack(params: dict, color) -> dict:
    """Selective pallet rack: uprights every bay, a pair of beams per level, optional shelf plates."""
    p = _params(params, {"bays": 3, "levels": 3, "bay_width": 2.7, "depth": 1.1, "level_height": 1.5,
                         "shelves": True}, "rack")
    bays, levels, bw, depth, lh = int(p["bays"]), int(p["levels"]), p["bay_width"], p["depth"], p["level_height"]
    if bays < 1 or levels < 1:
        raise FacArenaError("builtin:rack: bays and levels must be >= 1")
    length, height, upright, beam_h = bays * bw, levels * lh + 0.3, 0.09, 0.12
    prims = []
    for i in range(bays + 1):
        x = -length / 2 + i * bw
        for y in (-depth / 2 + upright / 2, depth / 2 - upright / 2):
            prims.append(_box((upright, upright, height), (x, y, height / 2), color or RACK_BLUE))
    for i in range(bays):
        x = -length / 2 + (i + 0.5) * bw
        for k in range(1, levels + 1):
            z = k * lh
            for y in (-depth / 2 + 0.025, depth / 2 - 0.025):
                prims.append(_box((bw - upright, 0.05, beam_h), (x, y, z), RACK_ORANGE))
            if p["shelves"]:
                prims.append(_box((bw - upright, depth - 0.1, 0.02), (x, 0, z + beam_h / 2 + 0.01), STEEL))
    return {"primitives": prims, "footprint": [length + upright, depth], "height": height, "container": True}


def table(params: dict, color) -> dict:
    """Table: top plate on four legs. Mount a fixed arm on it with pose.z = height."""
    p = _params(params, {"size": [1.2, 0.8, 0.75]}, "table")
    sx, sy, sz = p["size"]
    top, leg, inset = 0.04, 0.06, 0.05
    prims = [_box((sx, sy, top), (0, 0, sz - top / 2), color or STEEL)]
    for x in (-sx / 2 + inset + leg / 2, sx / 2 - inset - leg / 2):
        for y in (-sy / 2 + inset + leg / 2, sy / 2 - inset - leg / 2):
            prims.append(_box((leg, leg, sz - top), (x, y, (sz - top) / 2), DARK_STEEL))
    return {"primitives": prims, "footprint": [sx, sy], "height": sz, "top": sz}


def workbench(params: dict, color) -> dict:
    """Assembly workbench: top, legs, a drawer cabinet under one end and an optional tool wall at the back (+Y)."""
    p = _params(params, {"size": [1.6, 0.8, 0.9], "tool_wall": True}, "workbench")
    sx, sy, sz = p["size"]
    out = table({"size": [sx, sy, sz]}, color or (0.45, 0.47, 0.50))
    prims = out["primitives"]
    cab = min(0.5, sx / 3)
    prims.append(_box((cab, sy - 0.12, sz - 0.25), (sx / 2 - 0.06 - cab / 2, 0, (sz - 0.25) / 2 + 0.1), RACK_BLUE))
    if p["tool_wall"]:
        prims.append(_box((sx, 0.03, 1.0), (0, sy / 2 - 0.015, sz + 0.5), (0.30, 0.32, 0.36)))
    out["height"] = sz + (1.0 if p["tool_wall"] else 0.0)
    out["top"] = sz  # robots and parts stand on the bench top, not on the tool wall
    return out


def shelf(params: dict, color) -> dict:
    """Light shelving for bins and parts: four posts and evenly spaced shelf plates."""
    p = _params(params, {"length": 1.8, "depth": 0.6, "height": 2.0, "levels": 4}, "shelf")
    lx, ly, h, levels = p["length"], p["depth"], p["height"], int(p["levels"])
    if levels < 1:
        raise FacArenaError("builtin:shelf: levels must be >= 1")
    post = 0.04
    prims = [_box((post, post, h), (x, y, h / 2), color or DARK_STEEL)
             for x in (-lx / 2 + post / 2, lx / 2 - post / 2) for y in (-ly / 2 + post / 2, ly / 2 - post / 2)]
    for k in range(levels):
        z = 0.12 + k * (h - 0.2) / max(levels - 1, 1)
        prims.append(_box((lx, ly, 0.025), (0, 0, z), STEEL))
    return {"primitives": prims, "footprint": [lx, ly], "height": h, "container": True}


def fence(params: dict, color) -> dict:
    """Safety fence segment along +X: posts, a mesh panel (solid to lidar) and a top rail."""
    p = _params(params, {"length": 2.0, "height": 2.0, "post_spacing": 2.0, "panel": True}, "fence")
    length, h, spacing = p["length"], p["height"], max(p["post_spacing"], 0.2)
    if length <= 0 or h <= 0:
        raise FacArenaError("builtin:fence: length and height must be > 0")
    n = max(1, int(-(-length // spacing)))  # posts at both ends, at most post_spacing apart
    post = 0.06
    prims = [_box((post, post, h), (-length / 2 + i * length / n, 0, h / 2), color or SAFETY_YELLOW)
             for i in range(n + 1)]
    prims.append(_box((length, 0.04, 0.04), (0, 0, h - 0.02), color or SAFETY_YELLOW))
    if p["panel"]:
        prims.append(_box((length - post, 0.01, h - 0.25), (0, 0, 0.15 + (h - 0.25) / 2), DARK_STEEL, name="panel"))
    return {"primitives": prims, "footprint": [length + post, post], "height": h}


def cnc(params: dict, color) -> dict:
    """Machine tool enclosure. The front (door window, control panel) faces +Y."""
    p = _params(params, {"size": [2.4, 1.8, 2.2]}, "cnc")
    sx, sy, sz = p["size"]
    body = color or MACHINE_GREY
    prims = [
        _box((sx, sy, 0.1), (0, 0, 0.05), DARK_STEEL),
        _box((sx, sy, sz - 0.1), (0, 0, 0.1 + (sz - 0.1) / 2), body),
        _box((sx * 0.55, 0.03, sz * 0.5), (-sx * 0.1, sy / 2 + 0.015, sz * 0.55), (0.30, 0.32, 0.35), name="door"),
        _box((sx * 0.4, 0.035, sz * 0.25), (-sx * 0.1, sy / 2 + 0.02, sz * 0.6), GLASS, name="window"),
        _box((0.35, 0.12, 0.5), (sx * 0.33, sy / 2 + 0.06, sz * 0.6), RUBBER, name="control_panel"),
        _box((0.08, 0.08, 0.25), (sx / 2 - 0.15, -sy / 2 + 0.15, sz + 0.125), GREEN, name="beacon"),
    ]
    # door, window and control panel stick out up to 0.12 m at the front (+Y) only
    return {"primitives": prims, "footprint": [sx, sy + 0.12], "footprint_offset": [0.0, 0.06], "height": sz + 0.25}


def charger(params: dict, color) -> dict:
    """AMR charging station: a wall unit at the back (-X) and a floor plate in front of it (no collider).
    A robot docks on the plate, so the footprint (used for overlap checks) is only the wall unit."""
    p = _params(params, {"plate": [1.0, 0.8]}, "charger")
    px, py = p["plate"]
    unit = (0.25, 0.6, 1.2)
    prims = [
        _box(unit, (0, 0, unit[2] / 2), color or (0.20, 0.22, 0.25)),
        _box((0.02, 0.3, 0.1), (unit[0] / 2 + 0.01, 0, 0.9), GREEN, name="status_light"),
        _box((0.12, 0.35, 0.15), (unit[0] / 2 + 0.06, 0, 0.3), DARK_STEEL, name="contacts"),
        _box((px, py, 0.01), (unit[0] / 2 + px / 2, 0, 0.005), SAFETY_YELLOW, name="plate", collide=False),
    ]
    return {"primitives": prims, "footprint": [unit[0] + 0.12, unit[1]], "height": unit[2],
            "footprint_offset": [0.06, 0.0]}


def conveyor(params: dict, color) -> dict:
    """Belt conveyor along +X: belt (prim 'belt', moving in Phase 4), side frames, legs."""
    p = _params(params, {"length": 4.0, "width": 0.6, "height": 0.8, "leg_spacing": 1.5}, "conveyor")
    lx, w, h = p["length"], p["width"], p["height"]
    if lx <= 0 or w <= 0 or h <= 0.1:
        raise FacArenaError("builtin:conveyor: length, width > 0 and height > 0.1")
    frame = color or STEEL
    prims = [_box((lx, w, 0.03), (0, 0, h - 0.015), RUBBER, name="belt")]
    for y in (-(w / 2 + 0.025), w / 2 + 0.025):
        prims.append(_box((lx, 0.05, 0.14), (0, y, h - 0.05), frame))
    n = max(1, int(-(-lx // p["leg_spacing"])))
    for i in range(n + 1):
        x = -lx / 2 + 0.05 + i * (lx - 0.1) / n
        for y in (-(w / 2 + 0.025), w / 2 + 0.025):
            prims.append(_box((0.05, 0.05, h - 0.12), (x, y, (h - 0.12) / 2), DARK_STEEL))
        prims.append(_box((0.04, w, 0.04), (x, 0, 0.2), DARK_STEEL))
    return {"primitives": prims, "footprint": [lx, w + 0.1], "height": h}


BUILTINS = {"box": box, "pallet": pallet, "rack": rack, "table": table, "workbench": workbench, "shelf": shelf,
            "fence": fence, "cnc": cnc, "charger": charger, "conveyor": conveyor}
DYNAMIC_OK = {"box", "pallet"}


def build(asset: str, params: dict[str, Any] | None, color=None) -> dict:
    source, _, name = asset.partition(":")
    if source != "builtin":
        raise FacArenaError(f"{asset}: not a builtin asset")
    if name not in BUILTINS:
        raise FacArenaError(f"{asset}: unknown builtin; available: {', '.join(sorted(BUILTINS))}")
    return BUILTINS[name](dict(params or {}), color)
