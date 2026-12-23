"""Still images of the stage without the viewport, for headless checks, tests and docs.

    $ISAAC_PYTHON -m fac_arena_sim.runner --spec run_spec.json --snapshot out_dir --exit-after 1

writes ``out_dir/<view>.png`` for each view in ``views(hall)`` once the run is READY. A render product
renders even when the viewport is off (headless runs), like the RTX sensors do.
"""
from __future__ import annotations

import math
from pathlib import Path


def views(hall: dict, robots: list[dict] | None = None) -> dict[str, tuple[list[float], list[float], float]]:
    """name -> (eye, target, focal length mm): the whole hall, then a close-up of each robot."""
    sx, sy = hall["size"]
    span = max(sx, sy)
    out = {
        # the same framing as the GUI viewport (runner._frame_view)
        "overview": ([sx * 0.5, -0.35 * sy, 0.6 * span], [sx * 0.5, sy * 0.45, 0.0], 18.0),
        # straight down, comparable with `fac-arena preview`; the target is nudged so "up" stays +Y
        "top": ([sx * 0.5, sy * 0.5, 1.15 * span], [sx * 0.5, sy * 0.5 + 0.01, 0.0], 18.0),
    }
    for robot in robots or []:  # from the robot's front right, 3.4 m away
        p = robot["pose"]
        c, s = math.cos(p["yaw"]), math.sin(p["yaw"])
        ox, oy = 2.4, -2.4
        eye = [p["x"] + c * ox - s * oy, p["y"] + s * ox + c * oy, p["z"] + 1.9]
        out[f"robot_{robot['name']}"] = (eye, [p["x"], p["y"], p["z"] + 0.6], 24.0)
    return out


def capture(sim_app, out: Path, eye, target, *, focal_length: float = 18.0,
            resolution: tuple[int, int] = (1600, 900), warmup: int = 12) -> Path:
    """Render one RGB frame from a temporary camera into ``out`` (PNG)."""
    import numpy as np
    import omni.replicator.core as rep
    from PIL import Image

    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    camera = rep.create.camera(position=tuple(eye), look_at=tuple(target), focal_length=focal_length,
                               clipping_range=(0.05, 10000.0))
    product = rep.create.render_product(camera, resolution)
    rgb = rep.AnnotatorRegistry.get_annotator("rgb")
    rgb.attach([product])
    try:
        data = None
        for _ in range(warmup):  # the first frames come back empty while the renderer warms up
            sim_app.update()
            data = rgb.get_data()
        if data is None or np.asarray(data).size == 0:
            rep.orchestrator.step(rt_subframes=4)
            data = rgb.get_data()
        pixels = np.asarray(data)
        if pixels.size == 0:
            raise RuntimeError("the render product returned no pixels")
        Image.fromarray(pixels[..., :3].astype(np.uint8)).save(out)
    finally:
        rgb.detach()
        product.destroy()
    return out


def capture_all(sim_app, hall: dict, out_dir: Path, names: list[str] | None = None,
                robots: list[dict] | None = None) -> list[Path]:
    written = []
    for name, (eye, target, focal) in views(hall, robots).items():
        if names and name not in names:
            continue
        written.append(capture(sim_app, Path(out_dir) / f"{name}.png", eye, target, focal_length=focal))
    return written
