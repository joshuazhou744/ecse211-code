"""Subprocess controller for the ECSE 211 robot control panel.

Manages one active worker subprocess at a time, streams logs and ``@robot``
JSON telemetry, enforces heartbeat and per-task watchdogs, safely discovers
runnable scripts, checks ``config.py`` via AST, and coordinates ``map_street``
result files.
"""

from __future__ import annotations

import ast
from collections import deque
import json
import math
import os
from pathlib import Path
import shlex
import signal
import subprocess
import sys
import threading
import time
from typing import Any

from final_project.devtools.script_options import COLLECT_STREET_SCRIPT, MAP_STREET_SCRIPT, panel_options

MAX_LOG_LINES = 800
HEARTBEAT_TIMEOUT_S = 8.0
WATCHDOG_INTERVAL_S = 0.25
STOP_WAIT_S = 2.0

DRIVE_LIMIT_CM = 100.0
TURN_LIMIT_DEG = 180.0
MANUAL_TIMEOUT_S = 20.0
MIN_SCRIPT_TIMEOUT_S = 1.0
MAX_SCRIPT_TIMEOUT_S = 600.0
DEFAULT_SCRIPT_TIMEOUT_S = 120.0

EXCLUDED_DIRS = frozenset({
    "devtools",
    "mapping",
    "tests",
    "__pycache__",
    "runtime",
})

LIBRARY_MODULES = frozenset({
    "__init__.py",
    "config.py",
    "drive.py",
    "odometer.py",
    "movement.py",
    "sensors.py",
    "touch.py",
    "intake.py",
    "outtake.py",
})

# Older Pis can retain these files after a normal sync.
RETIRED_SCRIPTS = frozenset({"scripts/spin_motor.py", "scripts/nudge_motor.py", "scripts/test_forward_turn.py", "scripts/calibrate_odometry_map.py"})

ROBOT_TELEMETRY_PREFIX = "@robot "


def _default_package_root() -> Path:
    return Path(__file__).resolve().parents[1]


def _is_within_root(path: Path, root: Path) -> bool:
    try:
        path.resolve().relative_to(root.resolve())
        return True
    except ValueError:
        return False


def _has_main_guard(path: Path) -> bool:
    try:
        source = path.read_text(encoding="utf-8")
        tree = ast.parse(source, filename=str(path))
    except (OSError, SyntaxError, UnicodeDecodeError):
        return False

    for node in tree.body:
        if isinstance(node, ast.If) and isinstance(node.test, ast.Compare):
            left = node.test.left
            if (
                isinstance(left, ast.Name)
                and left.id == "__name__"
                and len(node.test.comparators) == 1
                and isinstance(node.test.comparators[0], ast.Constant)
                and node.test.comparators[0].value == "__main__"
            ):
                return True
    return False


def available_scripts(root: Path | None = None) -> list[str]:
    """Safely discover runnable Python scripts under ``final_project/``.

    Excludes symlinks pointing outside ``root``, ``devtools/``, ``mapping/``,
    ``tests/``, ``__pycache__/``, ``runtime/``, private files, and core library
    modules.
    """
    pkg_root = (root or _default_package_root()).resolve()
    if not pkg_root.is_dir():
        return []

    found: list[str] = []

    for dirpath, dirnames, filenames in os.walk(pkg_root, followlinks=False):
        current_dir = Path(dirpath)
        # Prune excluded and hidden directories, plus symlinks outside root
        kept_dirs: list[str] = []
        for d in sorted(dirnames):
            if d.startswith(".") or d in EXCLUDED_DIRS:
                continue
            candidate = current_dir / d
            if candidate.is_symlink() and not _is_within_root(candidate, pkg_root):
                continue
            kept_dirs.append(d)
        dirnames[:] = kept_dirs

        rel_dir = current_dir.relative_to(pkg_root)
        is_root_dir = rel_dir == Path(".")

        for filename in sorted(filenames):
            if not filename.endswith(".py") or filename.startswith("_"):
                continue
            full_path = current_dir / filename
            if full_path.is_symlink() and not _is_within_root(full_path, pkg_root):
                continue
            if not _is_within_root(full_path, pkg_root):
                continue

            if is_root_dir:
                if filename in LIBRARY_MODULES:
                    continue
                if not _has_main_guard(full_path):
                    continue

            rel_posix = full_path.relative_to(pkg_root).as_posix()
            if rel_posix not in RETIRED_SCRIPTS:
                found.append(rel_posix)

    found.sort()
    return found


def missing_configuration(config_path: Path | None = None) -> list[str]:
    """Check ``config.py`` via AST for uncalibrated ALL_CAPS constants set to ``None``."""
    path = config_path or (_default_package_root() / "config.py")
    if not path.is_file():
        return []

    try:
        source = path.read_text(encoding="utf-8")
        tree = ast.parse(source, filename=str(path))
    except (OSError, SyntaxError, UnicodeDecodeError):
        return []

    missing: list[str] = []
    for stmt in tree.body:
        target_name: str | None = None
        value_node: ast.AST | None = None

        if isinstance(stmt, ast.Assign) and len(stmt.targets) == 1:
            if isinstance(stmt.targets[0], ast.Name):
                target_name = stmt.targets[0].id
                value_node = stmt.value
        elif isinstance(stmt, ast.AnnAssign) and stmt.value is not None:
            if isinstance(stmt.target, ast.Name):
                target_name = stmt.target.id
                value_node = stmt.value

        if (
            target_name
            and not target_name.startswith("_")
            and target_name.isupper()
            and isinstance(value_node, ast.Constant)
            and value_node.value is None
        ):
            missing.append(target_name)

    return missing


def _mapping_result_path(root: Path) -> Path:
    return root / "runtime" / "latest-map.json"


def _clear_mapping_result(root: Path) -> None:
    path = _mapping_result_path(root)
    try:
        path.unlink(missing_ok=True)
    except FileNotFoundError:
        pass
    except OSError:
        pass


def _load_mapping_result(root: Path) -> dict[str, Any] | None:
    path = _mapping_result_path(root)
    try:
        raw = path.read_text(encoding="utf-8")
        data = json.loads(raw)
        return data if isinstance(data, dict) else None
    except (OSError, json.JSONDecodeError):
        return None


def _reset_brickpi_motors() -> None:
    try:
        import brickpi3  # type: ignore[import-not-found]

        brickpi3.BrickPi3().reset_all()
    except Exception:
        pass


class RobotController:
    """Manages robot worker subprocess lifecycle, telemetry, logs, and watchdog."""

    def __init__(
        self,
        simulate: bool = False,
        root: Path | None = None,
        heartbeat_timeout: float = HEARTBEAT_TIMEOUT_S,
        watchdog_interval: float = WATCHDOG_INTERVAL_S,
    ) -> None:
        self.simulate = bool(simulate)
        self.root = (root or _default_package_root()).resolve()
        self.project_dir = self.root.parent
        self.heartbeat_timeout = float(heartbeat_timeout)
        self.watchdog_interval = float(watchdog_interval)

        self._lock = threading.RLock()
        self._proc: subprocess.Popen[str] | None = None
        self._task: str | None = None
        self._task_script: str | None = None
        self._started_at: float | None = None
        self._finished_at: float | None = None
        self._timeout: float | None = None
        self._exit_code: int | None = None
        self._pose: dict[str, Any] | None = None
        self._logs: deque[str] = deque(maxlen=MAX_LOG_LINES)
        self._last_heartbeat: float = time.monotonic()
        self._mapping_error: str | None = None
        self._closed = False

        self._watchdog_thread = threading.Thread(
            target=self._watchdog_loop,
            name="robot-controller-watchdog",
            daemon=True,
        )
        self._watchdog_thread.start()

    def heartbeat(self) -> None:
        with self._lock:
            self._last_heartbeat = time.monotonic()

    def _append_log(self, line: str) -> None:
        with self._lock:
            self._logs.append(line)

    def _build_subprocess_env(self) -> dict[str, str]:
        env = dict(os.environ)
        existing = [p for p in env.get("PYTHONPATH", "").split(os.pathsep) if p]
        project_str = str(self.project_dir)
        if project_str not in existing:
            existing.insert(0, project_str)
        env["PYTHONPATH"] = os.pathsep.join(existing)
        env["PYTHONUNBUFFERED"] = "1"
        return env

    def start(self, payload: dict[str, Any]) -> dict[str, Any]:
        """Validate and launch a drive, turn, or script task."""
        if not isinstance(payload, dict):
            raise ValueError("Request body must be a JSON object.")

        action = payload.get("action")
        if action not in ("drive", "turn", "script"):
            raise ValueError("action must be 'drive', 'turn', or 'script'.")

        cmd: list[str]
        timeout: float
        task_label: str
        task_script: str | None = None

        if action in ("drive", "turn"):
            raw_value = payload.get("value")
            if isinstance(raw_value, bool) or not isinstance(raw_value, (int, float)):
                raise ValueError(f"{action} requires a numeric 'value'.")
            value = float(raw_value)
            if not math.isfinite(value):
                raise ValueError(f"{action} value must be finite.")
            limit = DRIVE_LIMIT_CM if action == "drive" else TURN_LIMIT_DEG
            if value == 0 or abs(value) > limit:
                raise ValueError(
                    f"{action} value must be non-zero and within ±{limit:g}."
                )

            timeout = MANUAL_TIMEOUT_S
            unit = "cm" if action == "drive" else "deg"
            task_label = f"{action} {value:+.1f} {unit}"
            cmd = [
                sys.executable,
                "-u",
                "-m",
                "final_project.devtools.worker",
                "--action",
                action,
                "--value",
                str(value),
            ]
            if self.simulate:
                cmd.append("--simulate")

        else:
            script = payload.get("script")
            if not isinstance(script, str) or not script:
                raise ValueError("script action requires a 'script' path.")
            valid_scripts = available_scripts(self.root)
            if script not in valid_scripts:
                raise ValueError(f"Unknown or disallowed script: {script!r}")

            argv: list[str] = []
            raw_argv = payload.get("argv")
            if raw_argv is not None:
                if not isinstance(raw_argv, list) or not all(
                    isinstance(item, str) for item in raw_argv
                ):
                    raise ValueError("'argv' must be a list of strings.")
                argv.extend(raw_argv)

            raw_args = payload.get("args")
            if raw_args is not None:
                if not isinstance(raw_args, str):
                    raise ValueError("'args' must be a string.")
                if raw_args.strip():
                    try:
                        argv.extend(shlex.split(raw_args))
                    except ValueError as exc:
                        raise ValueError(f"Invalid args syntax: {exc}") from exc

            raw_timeout = payload.get("timeout", DEFAULT_SCRIPT_TIMEOUT_S)
            if script in (COLLECT_STREET_SCRIPT, MAP_STREET_SCRIPT):
                for index, arg in enumerate(argv):
                    if arg == "--time-limit":
                        value = argv[index + 1] if index + 1 < len(argv) else ""
                    elif arg.startswith("--time-limit="):
                        value = arg.split("=", 1)[1]
                    else:
                        continue
                    try:
                        raw_timeout = float(value)
                    except ValueError as exc:
                        raise ValueError("--time-limit requires a number of seconds.") from exc
            if isinstance(raw_timeout, bool) or not isinstance(raw_timeout, (int, float)):
                raise ValueError("'timeout' must be a number between 1 and 600.")
            timeout = float(raw_timeout)
            if not math.isfinite(timeout) or not (
                MIN_SCRIPT_TIMEOUT_S <= timeout <= MAX_SCRIPT_TIMEOUT_S
            ):
                raise ValueError("'timeout' must be between 1 and 600 seconds.")

            if script == MAP_STREET_SCRIPT:
                if self.simulate:
                    if "--hardware" in argv:
                        raise ValueError("--hardware is not allowed in demo mode.")
                else:
                    if "--hardware" not in argv:
                        argv.append("--hardware")

            task_script = script
            task_label = script if not argv else f"{script} {' '.join(argv)}"
            cmd = [
                sys.executable,
                "-u",
                "-m",
                "final_project.devtools.worker",
                "--action",
                "script",
                "--script",
                script,
            ]
            if self.simulate:
                cmd.append("--simulate")
            if argv:
                cmd.append("--")
                cmd.extend(argv)

        with self._lock:
            if self._proc is not None and self._proc.poll() is None:
                raise RuntimeError("A task is already running. Stop it first.")

            if task_script == MAP_STREET_SCRIPT:
                _clear_mapping_result(self.root)
                self._mapping_error = None

            self._last_heartbeat = time.monotonic()
            self._task = task_label
            self._task_script = task_script
            self._started_at = time.monotonic()
            self._finished_at = None
            self._timeout = timeout
            self._exit_code = None
            self._logs.append(f"$ {task_label}")

            proc = subprocess.Popen(
                cmd,
                cwd=str(self.project_dir),
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,
                start_new_session=True,
                env=self._build_subprocess_env(),
            )
            self._proc = proc

        reader = threading.Thread(
            target=self._read_output,
            args=(proc, task_script),
            name="robot-worker-reader",
            daemon=True,
        )
        reader.start()
        return self.state()

    def _read_output(self, proc: subprocess.Popen[str], task_script: str | None) -> None:
        stream = proc.stdout
        if stream is not None:
            try:
                for raw_line in stream:
                    line = raw_line.rstrip("\r\n")
                    if line.startswith(ROBOT_TELEMETRY_PREFIX):
                        self._handle_telemetry(line[len(ROBOT_TELEMETRY_PREFIX):], task_script)
                    else:
                        self._append_log(line)
            finally:
                try:
                    stream.close()
                except OSError:
                    pass

        rc = proc.wait()
        with self._lock:
            if self._proc is proc:
                self._exit_code = rc
                self._finished_at = time.monotonic()
                self._proc = None
                if task_script == MAP_STREET_SCRIPT and rc != 0 and not self._mapping_error:
                    self._mapping_error = f"Mapping exited with code {rc}."

    def _handle_telemetry(self, raw_json: str, task_script: str | None) -> None:
        try:
            data = json.loads(raw_json)
        except json.JSONDecodeError:
            self._append_log(f"{ROBOT_TELEMETRY_PREFIX}{raw_json}")
            return

        if not isinstance(data, dict):
            return

        with self._lock:
            pose = data.get("pose")
            if isinstance(pose, dict):
                self._pose = pose
            error = data.get("error")
            if isinstance(error, str) and task_script == MAP_STREET_SCRIPT:
                self._mapping_error = error

    def stop(self, reason: str | None = None) -> bool:
        """Stop the active task via SIGINT -> 2s wait -> SIGKILL, and reset motors."""
        with self._lock:
            proc = self._proc
            task_script = self._task_script
            if proc is not None and reason:
                self._logs.append(f"[controller] Stopping task ({reason})...")

        stopped = False
        if proc is not None and proc.poll() is None:
            stopped = True
            try:
                os.killpg(proc.pid, signal.SIGINT)
            except (ProcessLookupError, PermissionError, OSError):
                pass

            try:
                proc.wait(timeout=STOP_WAIT_S)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(proc.pid, signal.SIGKILL)
                except (ProcessLookupError, PermissionError, OSError):
                    pass
                try:
                    proc.wait(timeout=STOP_WAIT_S)
                except subprocess.TimeoutExpired:
                    pass

            with self._lock:
                if self._proc is proc:
                    self._exit_code = proc.returncode
                    self._finished_at = time.monotonic()
                    self._proc = None
                    if task_script == MAP_STREET_SCRIPT and reason and not self._mapping_error:
                        self._mapping_error = f"Mapping stopped ({reason})."

        if not self.simulate:
            _reset_brickpi_motors()

        return stopped

    def _watchdog_loop(self) -> None:
        while not self._closed:
            time.sleep(self.watchdog_interval)
            reason: str | None = None
            with self._lock:
                proc = self._proc
                if proc is None:
                    continue
                if proc.poll() is not None:
                    continue
                now = time.monotonic()
                if self._started_at is not None and self._timeout is not None:
                    if now - self._started_at > self._timeout:
                        reason = f"time limit ({self._timeout:g}s) exceeded"
                if reason is None and (now - self._last_heartbeat > self.heartbeat_timeout):
                    reason = "browser heartbeat timeout"

            if reason is not None:
                self.stop(reason=reason)

    def state(self) -> dict[str, Any]:
        """Return the complete JSON-serializable state snapshot for ``GET /api/state``."""
        scripts = available_scripts(self.root)
        script_opts = {
            script: panel_options(script, self.root / script, simulate=self.simulate)
            for script in scripts
        }
        missing = missing_configuration(self.root / "config.py")
        with self._lock:
            mapping_data = _load_mapping_result(self.root)
            running = self._proc is not None and self._proc.poll() is None
            if running and self._started_at is not None:
                elapsed = round(max(0.0, time.monotonic() - self._started_at), 2)
            elif self._started_at is not None and self._finished_at is not None:
                elapsed = round(max(0.0, self._finished_at - self._started_at), 2)
            else:
                elapsed = 0.0

            return {
                "simulate": self.simulate,
                "running": running,
                "task": self._task,
                "elapsed": elapsed,
                "exit": self._exit_code,
                "pose": self._pose,
                "logs": list(self._logs),
                "scripts": scripts,
                "script_options": script_opts,
                "missing_config": missing,
                "mapping": mapping_data,
                "mapping_running": running and (self._task_script == MAP_STREET_SCRIPT),
                "mapping_error": self._mapping_error,
            }

    def shutdown(self) -> None:
        self._closed = True
        self.stop(reason="server shutdown")
