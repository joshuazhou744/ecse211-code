"""Isolated subprocess worker for manual robot actions and script execution.

Acquires an exclusive hardware lock in live mode, converts SIGTERM/SIGINT into
``KeyboardInterrupt`` (exit code 130), and always calls ``config.stop_motors()``
in a ``finally`` block when running on hardware.
"""

from __future__ import annotations

import argparse
import fcntl
import json
import math
import os
import runpy
import signal
import sys
import time
from typing import Any

HARDWARE_LOCK_PATH = f"/tmp/ecse211-final-hardware-{os.getuid()}.lock"
DEMO_ALLOWED_SCRIPTS = frozenset({
    "scripts/map_street.py",
    "scripts/check_environment.py",
})
MAP_STREET_SCRIPT = "scripts/map_street.py"
DRIVE_LIMIT_CM = 100.0
TURN_LIMIT_DEG = 180.0
DEMO_MOVE_DELAY_S = 0.6


def emit_telemetry(payload: dict[str, Any]) -> None:
    """Emit a structured ``@robot <json>`` telemetry line to stdout."""
    print(f"@robot {json.dumps(payload, separators=(',', ':'))}", flush=True)


def _install_signal_handlers() -> None:
    def _handle_signal(signum: int, _frame: Any) -> None:
        raise KeyboardInterrupt(f"Received signal {signum}")

    signal.signal(signal.SIGINT, _handle_signal)
    signal.signal(signal.SIGTERM, _handle_signal)
    if hasattr(signal, "SIGHUP"):
        signal.signal(signal.SIGHUP, _handle_signal)


def _acquire_hardware_lock() -> Any:
    lock_file = open(HARDWARE_LOCK_PATH, "a+", encoding="utf-8")
    try:
        fcntl.flock(lock_file.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        lock_file.close()
        raise RuntimeError(
            "Another robot hardware task is already running "
            f"(lock busy: {HARDWARE_LOCK_PATH})."
        )
    lock_file.seek(0)
    lock_file.truncate()
    lock_file.write(f"{os.getpid()}\n")
    lock_file.flush()
    return lock_file


def _script_to_module(script_rel: str) -> str:
    cleaned = script_rel.strip().replace("\\", "/")
    if cleaned.endswith(".py"):
        cleaned = cleaned[:-3]
    parts = [p for p in cleaned.split("/") if p]
    if not parts:
        raise ValueError(f"Invalid script path: {script_rel!r}")
    return "final_project." + ".".join(parts)


def _validate_value(action: str, value: float | None) -> float:
    if value is None or not math.isfinite(value):
        raise ValueError(f"{action} requires a finite numeric value.")
    limit = DRIVE_LIMIT_CM if action == "drive" else TURN_LIMIT_DEG
    if abs(value) > limit:
        raise ValueError(f"{action} value {value} exceeds limit ±{limit}.")
    return float(value)


def _run_demo(action: str, value: float | None, script: str | None, script_argv: list[str]) -> int:
    if action == "drive":
        dist = _validate_value("drive", value)
        print(f"[demo] Driving {dist:+.1f} cm...", flush=True)
        time.sleep(DEMO_MOVE_DELAY_S)
        emit_telemetry({"pose": {"x": round(dist, 2), "y": 0.0, "heading": 0.0}})
        print(f"[demo] Drive complete ({dist:+.1f} cm).", flush=True)
        return 0

    if action == "turn":
        deg = _validate_value("turn", value)
        print(f"[demo] Turning {deg:+.1f} deg...", flush=True)
        time.sleep(DEMO_MOVE_DELAY_S)
        emit_telemetry({"pose": {"x": 0.0, "y": 0.0, "heading": round(deg, 2)}})
        print(f"[demo] Turn complete ({deg:+.1f} deg).", flush=True)
        return 0

    if action == "script":
        if not script:
            print("Error: --script is required for script action.", file=sys.stderr, flush=True)
            return 2
        if script not in DEMO_ALLOWED_SCRIPTS:
            print(
                f"Blocked in demo mode: '{script}' requires Raspberry Pi hardware.",
                file=sys.stderr,
                flush=True,
            )
            return 2
        if script == MAP_STREET_SCRIPT and "--hardware" in script_argv:
            print(
                "Blocked in demo mode: --hardware is not allowed for scripts/map_street.py.",
                file=sys.stderr,
                flush=True,
            )
            return 2

        module_name = _script_to_module(script)
        sys.argv = [module_name, *script_argv]
        runpy.run_module(module_name, run_name="__main__")
        return 0

    print(f"Error: Unknown action {action!r}.", file=sys.stderr, flush=True)
    return 2


def _stop_motors_safely() -> None:
    try:
        from final_project import config
        config.stop_motors()
    except Exception:
        pass


def _run_live(action: str, value: float | None, script: str | None, script_argv: list[str]) -> int:
    lock_file = _acquire_hardware_lock()
    try:
        if action in ("drive", "turn"):
            amount = _validate_value(action, value)
            from final_project import config, movement, odometer

            config.initialize()
            odo = odometer.Odometer()
            if action == "drive":
                print(f"Driving {amount:+.1f} cm...", flush=True)
                movement.drive_distance(amount, odometer=odo)
            else:
                print(f"Turning {amount:+.1f} deg...", flush=True)
                movement.turn_to(amount, odometer=odo)

            pose = odo.pose()
            emit_telemetry({"pose": pose})
            print(
                f"Done: x={pose['x']:.1f} cm, y={pose['y']:.1f} cm, "
                f"heading={pose['heading']:.1f} deg",
                flush=True,
            )
            return 0

        if action == "script":
            if not script:
                print("Error: --script is required for script action.", file=sys.stderr, flush=True)
                return 2
            module_name = _script_to_module(script)
            sys.argv = [module_name, *script_argv]
            runpy.run_module(module_name, run_name="__main__")
            return 0

        print(f"Error: Unknown action {action!r}.", file=sys.stderr, flush=True)
        return 2
    finally:
        _stop_motors_safely()
        try:
            fcntl.flock(lock_file.fileno(), fcntl.LOCK_UN)
        except OSError:
            pass
        lock_file.close()


def _parse_args(argv: list[str] | None = None) -> tuple[argparse.Namespace, list[str]]:
    raw = list(sys.argv[1:] if argv is None else argv)
    if "--" in raw:
        idx = raw.index("--")
        worker_args = raw[:idx]
        script_argv = raw[idx + 1:]
    else:
        worker_args = raw
        script_argv = []

    parser = argparse.ArgumentParser(description="ECSE 211 robot worker subprocess")
    parser.add_argument("--simulate", action="store_true", help="Run in demo simulation mode")
    parser.add_argument("--action", required=True, choices=("drive", "turn", "script"))
    parser.add_argument("--value", type=float, default=None)
    parser.add_argument("--script", type=str, default=None)
    ns = parser.parse_args(worker_args)
    return ns, script_argv


def main(argv: list[str] | None = None) -> int:
    _install_signal_handlers()
    try:
        ns, script_argv = _parse_args(argv)
        if ns.simulate:
            return _run_demo(ns.action, ns.value, ns.script, script_argv)
        return _run_live(ns.action, ns.value, ns.script, script_argv)
    except KeyboardInterrupt:
        print("Task interrupted.", file=sys.stderr, flush=True)
        return 130
    except SystemExit as exc:
        code = exc.code
        return code if isinstance(code, int) else (0 if code is None else 1)
    except Exception as exc:
        print(f"Error: {exc}", file=sys.stderr, flush=True)
        return 1


if __name__ == "__main__":
    sys.exit(main())
