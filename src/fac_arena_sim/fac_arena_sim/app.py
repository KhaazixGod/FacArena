"""SimulationApp start-up for the runner (Isaac Python only).

Lessons from Phase 0 (docs/phase0-findings.md) baked in here:
- headless runs stop rendering the unused viewport (~14.5 ms/frame saved)
- rclpy is initialised without signal handlers *before* isaacsim.ros2.sim_control,
  so sim_control shares our context and Ctrl+C does not kill the executor threads
- SIGINT/SIGTERM only set STOP; the runner exits with os._exit (Kit teardown can
  outlast ros2 launch's SIGTERM timeout)
- the runner also stops when the process that started it is gone: a SIGKILLed
  ros2 launch leaves no orphan Isaac Sim publishing /clock on the domain
"""
from __future__ import annotations

import os
import signal
import sys
import threading
import time

STOP = threading.Event()
_T0 = time.time()
_PARENT = os.getppid()


def log(*parts: object) -> None:
    try:
        print(f"[fac_arena_sim {time.time() - _T0:6.1f}s]", *parts, flush=True)
    except (OSError, ValueError):  # stdout was a pipe to a launch that is gone: keep going
        pass


def _request_stop(signum, _frame) -> None:
    # STOP first: Python may run this handler inside a Kit callback, which swallows exceptions
    STOP.set()
    log(f"signal {signum}: stopping")


def orphaned() -> bool:
    """True once the process that started the runner has exited (e.g. ros2 launch was SIGKILLed)."""
    return os.getppid() != _PARENT


def hard_exit(code: int = 0) -> None:
    for stream in (sys.stdout, sys.stderr):
        try:
            stream.flush()
        except (OSError, ValueError):
            pass
    os._exit(code)


def start(*, gui: bool, realtime: bool):
    from isaacsim import SimulationApp

    app = SimulationApp({"headless": not gui, "disable_viewport_updates": not gui})
    signal.signal(signal.SIGINT, _request_stop)
    signal.signal(signal.SIGTERM, _request_stop)

    import carb

    settings = carb.settings.get_settings()
    # realtime: at most 60 frames/s = 1 sim second per wall second; otherwise as fast as it goes
    settings.set("/app/runLoops/main/rateLimitEnabled", bool(realtime))
    if realtime:
        settings.set("/app/runLoops/main/rateLimitFrequency", 60)
    enable(app, ("omni.physx.bundle", "isaacsim.ros2.bridge", "isaacsim.asset.importer.urdf",
                 "isaacsim.sensors.experimental.physics"))
    return app


def enable(app, extensions) -> None:
    import omni.kit.app

    manager = omni.kit.app.get_app().get_extension_manager()
    for ext in extensions:
        manager.set_extension_enabled_immediate(ext, True)
        for _ in range(60):  # some register OmniGraph nodes / services a few updates later
            app.update()
            if manager.is_extension_enabled(ext):
                break
        if not manager.is_extension_enabled(ext):
            log(f"FATAL: could not enable {ext}")
            hard_exit(2)


def init_rclpy() -> None:
    import rclpy
    from rclpy.signals import SignalHandlerOptions

    if not rclpy.ok():
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    log(f"rclpy from {os.path.dirname(rclpy.__file__)}")


def isaac_version() -> str:
    try:
        from importlib.metadata import version

        return version("isaacsim")
    except Exception:  # noqa: BLE001
        return "unknown"
