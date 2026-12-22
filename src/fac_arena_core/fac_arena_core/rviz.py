"""RViz 2 configs for a compiled run (no ROS imports; the launch file writes the result).

tf_mode prefixed: one view of every robot, fixed frame "world" (frames are <robot>/<link>).
tf_mode namespaced: each robot has its own TF tree on /<robot>/tf, so a view shows one robot;
  the launch file remaps /tf and /tf_static of that RViz to the robot's topics.
"""
from __future__ import annotations

import yaml


def _robot_displays(robot: dict, tf_prefix: str) -> list[dict]:
    ns = robot["ros"]["namespace"]
    out = [{
        "Class": "rviz_default_plugins/RobotModel", "Name": f"{ns} model", "Enabled": True,
        "Description Source": "Topic",
        "Description Topic": {"Value": f"/{ns}/robot_description", "Durability Policy": "Transient Local",
                              "Reliability Policy": "Reliable", "History Policy": "Keep Last", "Depth": 1},
        "TF Prefix": tf_prefix, "Visual Enabled": True, "Collision Enabled": False, "Alpha": 1,
    }]
    for sensor in robot["sensors"]:
        if sensor["type"] != "lidar_2d":
            continue
        topic = sensor["topic"] if sensor["topic"].startswith("/") else f"/{ns}/{sensor['topic']}"
        out.append({
            "Class": "rviz_default_plugins/LaserScan", "Name": f"{ns} {sensor['name']}", "Enabled": True,
            "Topic": {"Value": topic, "Reliability Policy": "Best Effort", "Durability Policy": "Volatile",
                      "History Policy": "Keep Last", "Depth": 5},
            "Size (m)": 0.05, "Style": "Points", "Size (Pixels)": 3, "Color Transformer": "FlatColor",
            "Color": "255; 60; 60", "Decay Time": 0,
        })
    return out


def make_config(spec: dict, robot: str | None = None) -> tuple[str, str]:
    """(rviz YAML text, fixed frame). robot: the one to show in namespaced mode (default: the first)."""
    prefixed = spec["options"]["tf_mode"] == "prefixed"
    robots = spec["robots"]
    if prefixed:
        shown, fixed = robots, "world"
    else:
        chosen = next((r for r in robots if r["name"] == robot), None) if robot else (robots[0] if robots else None)
        if robot and chosen is None:
            raise ValueError(f"rviz_robot '{robot}' is not in this run (robots: {', '.join(r['name'] for r in robots)})")
        shown = [chosen] if chosen else []
        fixed = "odom" if chosen and chosen["base"]["type"] != "fixed" else "world"
    sx, sy = spec["hall"]["size"]
    displays: list[dict] = [
        {"Class": "rviz_default_plugins/Grid", "Name": "Grid", "Enabled": True, "Cell Size": 1,
         "Plane Cell Count": int(max(sx, sy)) + 2, "Reference Frame": "<Fixed Frame>", "Color": "160; 160; 164",
         "Offset": {"X": sx / 2 if prefixed else 0, "Y": sy / 2 if prefixed else 0, "Z": 0}},
        {"Class": "rviz_default_plugins/TF", "Name": "TF", "Enabled": True, "Show Names": False,
         "Show Axes": True, "Show Arrows": False, "Marker Scale": 0.5},
    ]
    for r in shown:
        displays += _robot_displays(r, r["name"] if prefixed else "")
    focal = ({"X": sx / 2, "Y": sy / 2, "Z": 0} if prefixed else {"X": 0, "Y": 0, "Z": 0})
    config = {
        "Panels": [{"Class": "rviz_common/Displays", "Name": "Displays"}],
        "Visualization Manager": {
            "Class": "", "Name": "root", "Enabled": True,
            "Displays": displays,
            "Global Options": {"Fixed Frame": fixed, "Frame Rate": 30, "Background Color": "48; 48; 48"},
            "Tools": [{"Class": "rviz_default_plugins/Interact"}, {"Class": "rviz_default_plugins/MoveCamera"},
                      {"Class": "rviz_default_plugins/Measure"}],
            "Views": {"Current": {"Class": "rviz_default_plugins/Orbit", "Name": "Current View",
                                  "Distance": max(sx, sy) * (1.1 if prefixed else 0.25), "Pitch": 0.9, "Yaw": 4.0,
                                  "Focal Point": focal, "Target Frame": "<Fixed Frame>"}},
        },
        "Window Geometry": {"Height": 900, "Width": 1400},
    }
    return yaml.safe_dump(config, sort_keys=False), fixed
