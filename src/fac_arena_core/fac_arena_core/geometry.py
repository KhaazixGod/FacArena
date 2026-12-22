"""Small 2D helpers for footprints (hall frame: metres, yaw about +Z)."""
from __future__ import annotations

import math

Point = tuple[float, float]
Polygon = list[Point]


def yaw_of(pose: dict) -> float:
    if "yaw" in pose:
        return float(pose["yaw"])
    return math.radians(float(pose.get("yaw_deg", 0.0)))


def transform(points: Polygon, x: float, y: float, yaw: float) -> Polygon:
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in points]


def rect(length: float, width: float, offset: Point = (0.0, 0.0)) -> Polygon:
    hx, hy = length / 2.0, width / 2.0
    ox, oy = offset
    return [(ox - hx, oy - hy), (ox + hx, oy - hy), (ox + hx, oy + hy), (ox - hx, oy + hy)]


def circle(radius: float, offset: Point = (0.0, 0.0), sides: int = 16) -> Polygon:
    ox, oy = offset
    return [(ox + radius * math.cos(2 * math.pi * i / sides), oy + radius * math.sin(2 * math.pi * i / sides))
            for i in range(sides)]


def footprint_local(footprint: dict) -> Polygon:
    offset = tuple(footprint.get("offset", (0.0, 0.0)))
    if "box" in footprint:
        return rect(*footprint["box"], offset=offset)
    return circle(footprint["radius"], offset=offset)


def _axes(poly: Polygon):
    for i, (x1, y1) in enumerate(poly):
        x2, y2 = poly[(i + 1) % len(poly)]
        yield (y1 - y2, x2 - x1)


def overlap(a: Polygon, b: Polygon, margin: float = 0.0) -> bool:
    """Separating-axis test for convex polygons; touching within `margin` counts as overlap."""
    for ax, ay in list(_axes(a)) + list(_axes(b)):
        norm = math.hypot(ax, ay)
        if norm == 0:
            continue
        ax, ay = ax / norm, ay / norm
        pa = [px * ax + py * ay for px, py in a]
        pb = [px * ax + py * ay for px, py in b]
        if max(pa) + margin <= min(pb) or max(pb) + margin <= min(pa):
            return False
    return True


def bounds(poly: Polygon) -> tuple[float, float, float, float]:
    xs, ys = [p[0] for p in poly], [p[1] for p in poly]
    return min(xs), min(ys), max(xs), max(ys)


def inside_rect(poly: Polygon, xmin: float, ymin: float, xmax: float, ymax: float) -> bool:
    bx0, by0, bx1, by1 = bounds(poly)
    return bx0 >= xmin and by0 >= ymin and bx1 <= xmax and by1 <= ymax


def point_in_polygon(pt: Point, poly: Polygon) -> bool:
    x, y = pt
    inside = False
    for i, (x1, y1) in enumerate(poly):
        x2, y2 = poly[(i + 1) % len(poly)]
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            inside = not inside
    return inside
