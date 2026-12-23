"""Checks /arena/export_layout against a running arena built from a *copy* of a scenario folder.

Moves two objects with simulation_interfaces/SetEntityState (what dragging them in the GUI does to
their root prim), calls the service and reads the scenario file back. Prints a JSON report; exit 1 on
any failure.

  python3 check_layout_export.py --scenario /tmp/copy/scenario.yaml
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time

import rclpy
import yaml

MOVES = {  # object name -> (x, y, yaw_deg): barrel is a flow-style pose, obj_cube gets its yaw changed
    "barrel": (6.5, 5.25, 30.0),
    "obj_cube": (5.0, 3.0, 0.0),
}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--scenario", required=True)
    ap.add_argument("--timeout", type=float, default=60.0)
    args = ap.parse_args()
    checks: dict = {}
    report = {"ok": False, "checks": checks}

    def check(name, ok, **info):
        checks[name] = {"ok": bool(ok), **info}

    from std_srvs.srv import Trigger

    rclpy.init()
    node = rclpy.create_node("check_layout_export")
    export = node.create_client(Trigger, "/arena/export_layout")
    try:
        from simulation_interfaces.srv import SetEntityState
    except ImportError:
        SetEntityState = None
    set_state = node.create_client(SetEntityState, "/set_entity_state") if SetEntityState else None

    def call(client, request):
        if not client.wait_for_service(timeout_sec=args.timeout):
            return None
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=args.timeout)
        return future.result()

    before = open(args.scenario, encoding="utf-8").read()
    res = call(export, Trigger.Request())
    check("export_with_nothing_moved", res is not None and res.success and res.message.startswith("no object moved"),
          message=res.message if res else "no answer")

    if set_state is None:
        check("move_objects", False, error="simulation_interfaces is not importable (source scripts/env.sh)")
    else:
        moved = {}
        for name, (x, y, yaw_deg) in MOVES.items():
            req = SetEntityState.Request()
            req.entity = f"/World/Factory/Objects/{name}"
            req.state.pose.position.x, req.state.pose.position.y, req.state.pose.position.z = x, y, 0.0
            half = math.radians(yaw_deg) / 2
            req.state.pose.orientation.w, req.state.pose.orientation.z = math.cos(half), math.sin(half)
            r = call(set_state, req)
            moved[name] = (r.result.result, r.result.error_message) if r else "no answer"
        check("move_objects", all(isinstance(v, tuple) and v[0] == 1 for v in moved.values()), results=moved)
        time.sleep(0.5)

        res = call(export, Trigger.Request())
        check("export_after_moves", res is not None and res.success and all(n in res.message for n in MOVES),
              message=res.message if res else "no answer")
        data = yaml.safe_load(open(args.scenario, encoding="utf-8"))
        by_name = {o.get("name"): o for o in data["objects"]}
        for name, (x, y, yaw_deg) in MOVES.items():
            pose = by_name[name]["pose"]
            yaw = pose.get("yaw_deg", math.degrees(pose.get("yaw", 0.0)))
            check(f"{name}_pose_written", abs(pose["x"] - x) < 2e-3 and abs(pose["y"] - y) < 2e-3
                  and abs(yaw - yaw_deg) < 0.05, pose=pose, expected=[x, y, yaw_deg])
        after = open(args.scenario, encoding="utf-8").read()
        changed = [(a, b) for a, b in zip(before.splitlines(), after.splitlines()) if a != b]
        check("only_pose_lines_changed", len(before.splitlines()) == len(after.splitlines())
              and len(changed) == len(MOVES) and all("pose:" in b for _, b in changed),
              changed=[b.strip()[:120] for _, b in changed])
        res = call(export, Trigger.Request())
        check("second_export_writes_nothing", res is not None and res.message.startswith("no object moved"),
              message=res.message if res else "no answer")

    node.destroy_node()
    rclpy.shutdown()
    report["ok"] = all(c["ok"] for c in checks.values())
    print(json.dumps(report, indent=2))
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
