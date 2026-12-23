#!/usr/bin/env python3
"""Measure the real-time factor, frame time and GPU memory of one scenario run (headless).

    source scripts/env.sh
    python3 test/perf/measure_perf.py logistics_demo --robots <robots_8.yaml> [--seconds 30] [--realtime]

Compiles the scenario, starts the runner with --perf, waits for READY plus a warm-up, then averages the
runner's PERF lines. By default the runner is not held to real time (--fast), so the RTF shows the head
room: RTF = sim seconds per wall second; 1 frame = 1/60 s of sim time (docs/phase0-findings.md, spike d).
GPU memory is the whole card's usage from nvidia-smi, minus what it was before the runner started.
Prints one JSON object. Uses ROS_DOMAIN_ID=${FAC_ARENA_TEST_DOMAIN:-42}.
"""
from __future__ import annotations

import argparse
import json
import os
import re
import signal
import statistics
import subprocess
import sys
import threading
import time
from pathlib import Path


def gpu_used_mb() -> float | None:
    try:
        out = subprocess.run(["nvidia-smi", "--query-gpu=memory.used", "--format=csv,noheader,nounits"],
                             capture_output=True, text=True, timeout=10, check=True).stdout
        return float(out.split()[0])
    except (OSError, subprocess.SubprocessError, ValueError, IndexError):
        return None


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("scenario")
    ap.add_argument("--robots", default=None)
    ap.add_argument("--seconds", type=float, default=30.0, help="measurement window after the warm-up")
    ap.add_argument("--warmup", type=float, default=15.0, help="wall seconds after READY that are not counted")
    ap.add_argument("--realtime", action="store_true", help="hold the sim to real time (RTF then caps at 1)")
    ap.add_argument("--log", default=None, help="runner log file (default: next to the run spec)")
    args = ap.parse_args()

    from fac_arena_core.compile import compile_run  # needs scripts/env.sh (or a sourced install)

    os.environ.setdefault("ROS_DOMAIN_ID", os.environ.get("FAC_ARENA_TEST_DOMAIN", "42"))
    run_dir, spec = compile_run(args.scenario, args.robots, realtime=args.realtime)
    log_path = Path(args.log) if args.log else run_dir / "perf_runner.log"
    sensors: dict[str, int] = {}
    for robot in spec["robots"]:
        for s in robot["sensors"]:
            if s.get("enabled", True):
                key = s["type"] + ("_rtx" if s.get("engine") == "rtx" else "")
                sensors[key] = sensors.get(key, 0) + 1

    idle_mb = gpu_used_mb()
    cmd = [os.environ["ISAAC_PYTHON"], "-m", "fac_arena_sim.runner", "--spec", str(run_dir / "run_spec.json"),
           "--perf", "5"] + ([] if args.realtime else ["--fast"])
    log = open(log_path, "w", encoding="utf-8")
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
    ready, perf, peak_mb = threading.Event(), [], [idle_mb or 0.0]
    t_ready = [0.0]

    def reader():
        for line in proc.stdout:
            log.write(line)
            if "FAC_ARENA_READY" in line:
                t_ready[0] = time.time()
                ready.set()
            m = re.search(r"PERF rtf=([\d.]+) frame_ms=([\d.]+)", line)
            if m and ready.is_set() and time.time() - t_ready[0] > args.warmup:
                perf.append((float(m.group(1)), float(m.group(2))))

    threading.Thread(target=reader, daemon=True).start()
    started = time.time()
    try:
        deadline = time.time() + 600
        while not ready.wait(timeout=1.0):
            if proc.poll() is not None or time.time() > deadline:
                print(json.dumps({"ok": False, "error": f"runner exited or never became ready, see {log_path}"}))
                return 1
        ready_s = t_ready[0] - started
        end = time.time() + args.warmup + args.seconds + 1.0
        while time.time() < end and proc.poll() is None:
            used = gpu_used_mb()
            if used is not None:
                peak_mb[0] = max(peak_mb[0], used)
            time.sleep(2.0)
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=30)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        log.close()
    if not perf:
        print(json.dumps({"ok": False, "error": f"no PERF lines after the warm-up, see {log_path}"}))
        return 1
    rtf = [p[0] for p in perf]
    report = {
        "ok": True, "scenario": spec["scenario"]["name"], "robots": len(spec["robots"]),
        "objects": len(spec["objects"]), "physics_hz": spec["physics"].get("hz", 120), "sensors": sensors,
        "mode": "realtime" if args.realtime else "fast", "ready_s": round(ready_s, 1),
        "rtf_mean": round(statistics.mean(rtf), 3), "rtf_min": round(min(rtf), 3),
        "frame_ms_mean": round(statistics.mean(p[1] for p in perf), 2), "samples": len(perf),
        "gpu_mb_idle": idle_mb, "gpu_mb_peak": peak_mb[0],
        "gpu_mb_added": round(peak_mb[0] - idle_mb, 0) if idle_mb is not None else None,
        "log": str(log_path),
    }
    print(json.dumps(report))
    return 0


if __name__ == "__main__":
    sys.exit(main())
