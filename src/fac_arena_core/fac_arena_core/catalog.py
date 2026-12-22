"""Built-in parametric assets, compiled to box primitives.

Each builtin becomes a list of boxes in the object's local frame (origin on the
floor at the footprint centre, +X along the object's length), plus its 2D
footprint and height. The Isaac side only instantiates boxes, so the geometry
and the footprint used for validation can never disagree.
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


def _box(size, center, color) -> dict:
    return {"shape": "box", "size": [float(v) for v in size], "center": [float(v) for v in center],
            "color": [float(v) for v in color]}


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
    return {"primitives": prims, "footprint": [length + upright, depth], "height": height}


def table(params: dict, color) -> dict:
    """Workbench: top plate on four legs. Mount a fixed arm on it with pose.z = height."""
    p = _params(params, {"size": [1.2, 0.8, 0.75]}, "table")
    sx, sy, sz = p["size"]
    top, leg, inset = 0.04, 0.06, 0.05
    prims = [_box((sx, sy, top), (0, 0, sz - top / 2), color or STEEL)]
    for x in (-sx / 2 + inset + leg / 2, sx / 2 - inset - leg / 2):
        for y in (-sy / 2 + inset + leg / 2, sy / 2 - inset - leg / 2):
            prims.append(_box((leg, leg, sz - top), (x, y, (sz - top) / 2), DARK_STEEL))
    return {"primitives": prims, "footprint": [sx, sy], "height": sz}


BUILTINS = {"box": box, "pallet": pallet, "rack": rack, "table": table}
DYNAMIC_OK = {"box", "pallet"}


def build(asset: str, params: dict[str, Any] | None, color=None) -> dict:
    source, _, name = asset.partition(":")
    if source != "builtin":
        raise FacArenaError(f"{asset}: '{source}:' assets come in Phase 2; Phase 1 has builtin:{'|'.join(BUILTINS)}")
    if name not in BUILTINS:
        raise FacArenaError(f"{asset}: unknown builtin; available: {', '.join(sorted(BUILTINS))}")
    return BUILTINS[name](dict(params or {}), color)
