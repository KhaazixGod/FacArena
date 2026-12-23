#!/usr/bin/env python3
"""Integration check of USD objects (scenario test/integration/scenarios/usd_props).

amr_1's lidar must see every prop where its compiled footprint says it is:
  * at each prop's bearing, the scan range equals the distance to the footprint's near face
    (the dolly is an open frame: any range inside its footprint passes);
  * the dynamic carton, spawned 0.3 m up (above the lidar plane), is seen once it has landed, and it stays put;
  * rays between the props reach the east wall;
  * the file: assets compiled to the sizes they were authored with (cm / Y-up USD, OBJ).
Prints a JSON report; exit code 0 when every check passed.

    python3 check_usd_props.py --spec runs/<id>/run_spec.json
"""
from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
import time

import rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan

FACE_TOL = 0.05  # m: raycast hits vs. bounding-box faces of real meshes
WALL_TOL = 0.02
# box-shaped (or round and hit square on): the ray must stop at the near face of the footprint;
# the others (an open dolly frame, a cabinet narrower at the lidar's height than its top) anywhere inside it
FACE_EXACT = {"barrel", "obj_cube", "usda_box", "loose_carton"}


def ray_hits(origin, bearing: float, polygon) -> list[float]:
    """Distances along the ray where it crosses the polygon's edges."""
    ox, oy = origin
    dx, dy = math.cos(bearing), math.sin(bearing)
    hits = []
    for (ax, ay), (bx, by) in zip(polygon, polygon[1:] + polygon[:1]):
        ex, ey = bx - ax, by - ay
        den = dx * ey - dy * ex
        if abs(den) < 1e-12:
            continue
        t = ((ax - ox) * ey - (ay - oy) * ex) / den
        u = ((ax - ox) * dy - (ay - oy) * dx) / den
        if t > 0 and -1e-9 <= u <= 1 + 1e-9:
            hits.append(t)
    return sorted(hits)


class Scans(Node):
    def __init__(self, robot: str):
        super().__init__("fac_arena_check_usd_props")
        self.scans: list[tuple[float, LaserScan]] = []
        self.sim = 0.0
        self.create_subscription(Clock, "/clock", self._on_clock, 10)
        self.create_subscription(LaserScan, f"/{robot}/scan", lambda m: self.scans.append((self.sim, m)), 10)

    def _on_clock(self, msg: Clock) -> None:  # not _clock: rclpy.Node keeps its clock there
        self.sim = msg.clock.sec + msg.clock.nanosec * 1e-9

    def spin_until(self, sim_time: float, max_wall: float) -> bool:
        end = time.time() + max_wall
        while self.sim < sim_time and time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        return self.sim >= sim_time

    def median_ranges(self, since: float) -> tuple[LaserScan, list[float]]:
        recent = [m for t, m in self.scans if t >= since]
        if not recent:
            raise RuntimeError("no scans")
        ranges = [statistics.median(m.ranges[i] for m in recent) for i in range(len(recent[0].ranges))]
        return recent[-1], ranges


def ray_near(scan: LaserScan, ranges: list[float], bearing: float) -> tuple[float, float]:
    """(angle, range) of the scan ray closest to bearing; expectations use that ray's exact angle."""
    k = max(0, min(len(ranges) - 1, round((bearing - scan.angle_min) / scan.angle_increment)))
    return scan.angle_min + k * scan.angle_increment, ranges[k]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--spec", required=True)
    ap.add_argument("--robot", default="amr_1")
    ap.add_argument("--timeout", type=float, default=90.0)
    args = ap.parse_args()
    spec = json.load(open(args.spec, encoding="utf-8"))
    robot = next(r for r in spec["robots"] if r["name"] == args.robot)
    lidar = next(s for s in robot["sensors"] if s["type"] == "lidar_2d")
    if robot["pose"]["yaw"] != 0.0 or lidar["link"] != "front_laser":
        raise SystemExit("check_usd_props expects amr_1 at yaw 0 with its front_laser lidar")
    origin = (robot["pose"]["x"] + 0.3932, robot["pose"]["y"])  # ridgeback front_laser_joint: x 0.3932
    objects = {o["name"]: o for o in spec["objects"]}

    checks: dict[str, dict] = {}

    def check(name: str, ok: bool, **info) -> None:
        checks[name] = {"ok": bool(ok), **info}

    # compiled sizes of the file: assets
    box, cube = objects["usda_box"], objects["obj_cube"]
    check("usda_cm_yup_size", all(abs(a - b) < 1e-3 for a, b in zip(box["footprint"] + [box["height"]], [0.4, 0.6, 1.0])),
          footprint=box["footprint"], height=box["height"])
    check("obj_size", all(abs(a - 0.5) < 1e-3 for a in cube["footprint"] + [cube["height"]]),
          footprint=cube["footprint"], height=cube["height"])

    rclpy.init()
    node = Scans(args.robot)
    try:
        if not node.spin_until(2.0, args.timeout):
            check("sim_runs", False, sim_time=node.sim, scans=len(node.scans))
            return report(checks)
        scan, early = node.median_ranges(since=1.0)
        node.spin_until(5.0, args.timeout)
        scan, ranges = node.median_ranges(since=4.0)
    finally:
        node.destroy_node()
        rclpy.shutdown()

    for name, obj in objects.items():
        poly = obj["footprint_polygon"]
        cx, cy = sum(p[0] for p in poly) / len(poly), sum(p[1] for p in poly) / len(poly)
        angle, got = ray_near(scan, ranges, math.atan2(cy - origin[1], cx - origin[0]))
        hits = ray_hits(origin, angle, poly)
        near, far = hits[0], hits[-1]
        if name in FACE_EXACT:
            ok = abs(got - near) <= FACE_TOL
        else:
            ok = near - FACE_TOL <= got <= far + FACE_TOL
        check(f"sees_{name}", ok, ray_deg=round(math.degrees(angle), 2), expected_near=round(near, 3),
              expected_far=round(far, 3), scan=round(got, 3), face_exact=name in FACE_EXACT)
        if obj["physics"] == "dynamic":
            _, got_early = ray_near(scan, early, angle)
            check(f"{name}_landed_and_stays", abs(got_early - got) < 0.02 and abs(got - near) <= FACE_TOL,
                  scan_t1_2s=round(got_early, 3), scan_t4_5s=round(got, 3))

    sx = spec["hall"]["size"][0]
    for deg in (20.0, -20.0):  # between the props: the east wall
        angle, got = ray_near(scan, ranges, math.radians(deg))
        want = (sx - origin[0]) / math.cos(angle)
        check(f"wall_at_{deg:+.0f}deg", abs(got - want) <= WALL_TOL, ray_deg=round(math.degrees(angle), 2),
              expected=round(want, 3), scan=round(got, 3))
    return report(checks)


def report(checks: dict) -> int:
    ok = all(c["ok"] for c in checks.values()) and bool(checks)
    print(json.dumps({"ok": ok, "checks": checks}, indent=2))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
