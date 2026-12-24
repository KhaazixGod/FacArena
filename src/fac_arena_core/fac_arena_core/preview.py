"""Top-down PNG of a compiled scenario: hall, pillars, zones, objects, spawn points, robots.

    fac-arena preview logistics_demo [--robots my_robots.yaml] [-o layout.png]

Drawn from the same compiled spec that validation checks and the sim builds, so what
the picture shows is what Isaac Sim will load (no Isaac needed).
"""
from __future__ import annotations

import math
from pathlib import Path

ROBOT_COLORS = ["#e6194b", "#3cb44b", "#4363d8", "#f58231", "#911eb4", "#46f0f0", "#f032e6", "#bcf60c",
                "#008080", "#9a6324"]
SEMANTIC_COLORS = {
    "rack": "#2f5fa8", "shelf": "#4a6fa5", "pallet": "#c49a6c", "box": "#b5865a", "crate": "#5b8fb9",
    "bin": "#5b8fb9", "conveyor": "#444444", "cnc": "#9aa3a8", "workbench": "#7d8b99", "table": "#8c96a0",
    "fence": "#e0b000", "charger": "#2e7d32", "forklift": "#f2a900", "cart": "#8d6e63", "barrel": "#1565c0",
}


def render(spec: dict, out: Path, *, dpi: int = 110, labels: bool = True) -> Path:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import FancyArrow, Polygon, Rectangle

    sx, sy = spec["hall"]["size"]
    scale = min(16.0 / sx, 11.0 / sy)
    fig, ax = plt.subplots(figsize=(max(sx * scale, 6.0) + 1.5, max(sy * scale, 4.0) + 1.2), dpi=dpi)
    ax.set_aspect("equal")
    margin = 1.0
    ax.set_xlim(-margin, sx + margin)
    ax.set_ylim(-margin, sy + margin)
    ax.set_facecolor("#f4f4f2")
    ax.add_patch(Rectangle((0, 0), sx, sy, facecolor="#e2e2de", edgecolor="#333333", linewidth=2.5, zorder=0))
    step = 10 if max(sx, sy) > 60 else 5 if max(sx, sy) > 25 else 2
    ax.set_xticks(range(0, int(sx) + 1, step))
    ax.set_yticks(range(0, int(sy) + 1, step))
    ax.grid(True, color="#ffffff", linewidth=0.8, zorder=0.5)
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")

    pillars = spec["hall"].get("pillars")
    if pillars:
        half = pillars["size"] / 2
        for x, y in pillars["positions"]:
            ax.add_patch(Rectangle((x - half, y - half), 2 * half, 2 * half, color="#7a7a76", zorder=2))

    for zone in spec["zones"]:
        keepout = zone["type"] == "keepout"
        ax.add_patch(Polygon(zone["polygon"], closed=True, zorder=1,
                             facecolor="#e53935" if keepout else "#1e88e5", alpha=0.15 if keepout else 0.10,
                             edgecolor="#c62828" if keepout else "#1565c0", linewidth=1.2,
                             hatch="//" if keepout else None, linestyle="--"))
        if labels:
            cx = sum(p[0] for p in zone["polygon"]) / len(zone["polygon"])
            cy = sum(p[1] for p in zone["polygon"]) / len(zone["polygon"])
            ax.text(cx, cy, zone["name"], ha="center", va="center", fontsize=7, zorder=6,
                    color="#b71c1c" if keepout else "#0d47a1", style="italic")

    for obj in spec["objects"]:
        poly = obj["footprint_polygon"]
        if not poly:
            ax.plot(obj["pose"]["x"], obj["pose"]["y"], marker="x", color="#d32f2f", markersize=8, zorder=4)
            continue
        key = obj["asset"].partition(":")[2]
        color = SEMANTIC_COLORS.get(key) or SEMANTIC_COLORS.get(obj["semantic"], "#9e9e9e")
        stacked = obj.get("base_z", obj["pose"]["z"]) > 0.05
        ax.add_patch(Polygon(poly, closed=True, facecolor=color, edgecolor="#222222", linewidth=0.5,
                             alpha=0.55 if stacked else 0.85, zorder=3.5 if stacked else 3))
        area = abs(_area(poly))
        if labels and area > 2.5 and not stacked:
            ax.text(obj["pose"]["x"], obj["pose"]["y"], obj["name"], ha="center", va="center", fontsize=5.5,
                    zorder=6, color="#111111")

    for sp in spec["spawn_points"]:
        p = sp["pose"]
        ax.add_patch(FancyArrow(p["x"], p["y"], 0.6 * math.cos(p["yaw"]), 0.6 * math.sin(p["yaw"]), width=0.06,
                                head_width=0.25, head_length=0.2, color="#455a64", zorder=4))
        if labels:
            ax.text(p["x"], p["y"] - 0.45, sp["name"], ha="center", va="top", fontsize=6, color="#455a64", zorder=6)

    for i, robot in enumerate(spec["robots"]):
        color = ROBOT_COLORS[i % len(ROBOT_COLORS)]
        p = robot["pose"]
        if robot.get("footprint_polygon"):
            ax.add_patch(Polygon(robot["footprint_polygon"], closed=True, facecolor=color, edgecolor="#000000",
                                 linewidth=1.0, alpha=0.9, zorder=5))
        else:
            ax.plot(p["x"], p["y"], marker="o", color=color, markersize=7, markeredgecolor="#000000", zorder=5)
        ax.add_patch(FancyArrow(p["x"], p["y"], 0.7 * math.cos(p["yaw"]), 0.7 * math.sin(p["yaw"]), width=0.05,
                                head_width=0.22, head_length=0.18, color="#000000", zorder=5.5))
        ax.text(p["x"], p["y"] + 0.6, robot["name"], ha="center", va="bottom", fontsize=7, weight="bold",
                color=color, zorder=7, bbox={"boxstyle": "round,pad=0.15", "fc": "white", "ec": "none", "alpha": 0.7})

    name = spec["scenario"]["name"]
    ax.set_title(f"{name}  ({sx:g} x {sy:g} m, {len(spec['objects'])} objects, {len(spec['robots'])} robots)",
                 fontsize=10)
    fig.tight_layout()
    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out)
    plt.close(fig)
    return out


def _area(poly) -> float:
    return 0.5 * sum(x0 * y1 - x1 * y0 for (x0, y0), (x1, y1) in zip(poly, poly[1:] + poly[:1]))
