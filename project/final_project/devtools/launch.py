"""Python <3.9 safe bootstrapper for launching the control panel on Raspberry Pi.

Probes candidate Python interpreters and Dexter/BrickPi3 driver paths to locate
an environment with Python >= 3.9, ``brickpi3``, and ``spidev`` without
initializing any hardware, then ``os.execvpe``s ``final_project.devtools.server``
forwarding all CLI arguments.
"""

import os
import shutil
import subprocess
import sys

MIN_PYTHON = (3, 9)

DEXTER_PATHS = (
    "/home/pi/Dexter/BrickPi3/Software/Python",
    "/usr/local/lib/python3.9/dist-packages",
    "/usr/local/lib/python3.7/dist-packages",
    "/usr/lib/python3/dist-packages",
)

_PROBE_SCRIPT = (
    "import importlib.util, sys; "
    "ok_ver = sys.version_info >= (3, 9); "
    "ok_bp = importlib.util.find_spec('brickpi3') is not None; "
    "ok_spi = importlib.util.find_spec('spidev') is not None; "
    "sys.exit(0 if (ok_ver and ok_bp and ok_spi) else 1)"
)

_PROBE_SIMULATE_SCRIPT = (
    "import sys; "
    "sys.exit(0 if sys.version_info >= (3, 9) else 1)"
)


def _project_root():
    # .../pi-source/project/final_project/devtools/launch.py -> .../pi-source/project
    return os.path.dirname(
        os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    )


def candidate_interpreters(project_root=None):
    """Return an ordered, deduplicated list of existing candidate Python paths."""
    root = os.path.abspath(project_root) if project_root else _project_root()
    parent_dir = os.path.dirname(root)
    grandparent_dir = os.path.dirname(parent_dir)

    raw = [
        os.path.join(root, ".venv", "bin", "python3"),
        os.path.join(parent_dir, ".venv", "bin", "python3"),
        os.path.join(grandparent_dir, ".venv", "bin", "python3"),
        shutil.which("python3"),
        "/usr/local/bin/python3.9",
        "/usr/bin/python3",
        sys.executable,
    ]

    seen = set()
    result = []
    for path in raw:
        if not path:
            continue
        norm = os.path.abspath(path)
        if norm in seen:
            continue
        if os.path.isfile(norm) and os.access(norm, os.X_OK):
            seen.add(norm)
            result.append(norm)
    return result


def extra_python_paths(project_root=None):
    """Return existing Dexter/BrickPi3 and project paths for PYTHONPATH."""
    root = os.path.abspath(project_root) if project_root else _project_root()
    paths = [root]
    for entry in DEXTER_PATHS:
        if os.path.isdir(entry) and entry not in paths:
            paths.append(entry)
    return paths


def _build_env(base_env, extra_paths):
    env = dict(base_env)
    existing = [p for p in env.get("PYTHONPATH", "").split(os.pathsep) if p]
    merged = []
    for p in list(extra_paths) + existing:
        if p and p not in merged:
            merged.append(p)
    if merged:
        env["PYTHONPATH"] = os.pathsep.join(merged)
    return env


def probe_interpreter(python_exe, extra_paths=None, require_hardware=True, timeout=5):
    """Check whether ``python_exe`` meets Python >= 3.9 (+ brickpi3 & spidev).

    Uses ``importlib.util.find_spec`` so no hardware drivers are imported or
    initialized during probing.
    """
    env = _build_env(os.environ, extra_paths or [])
    script = _PROBE_SCRIPT if require_hardware else _PROBE_SIMULATE_SCRIPT
    try:
        proc = subprocess.run(
            [python_exe, "-c", script],
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            timeout=timeout,
        )
        return proc.returncode == 0
    except (OSError, subprocess.SubprocessError):
        return False


def find_robot_python(project_root=None, require_hardware=True):
    """Locate a compatible Python interpreter and environment dict.

    Returns ``(python_exe, env)`` or ``(None, None)`` if none matches.
    """
    root = os.path.abspath(project_root) if project_root else _project_root()
    candidates = candidate_interpreters(root)
    dexter_paths = extra_python_paths(root)

    # First pass: try with just the project root on PYTHONPATH
    for exe in candidates:
        if probe_interpreter(exe, extra_paths=[root], require_hardware=require_hardware):
            return exe, _build_env(os.environ, [root])

    # Second pass: include Dexter/BrickPi3 and system dist-packages paths
    if require_hardware and len(dexter_paths) > 1:
        for exe in candidates:
            if probe_interpreter(exe, extra_paths=dexter_paths, require_hardware=True):
                return exe, _build_env(os.environ, dexter_paths)

    return None, None


def main(argv=None):
    args = list(sys.argv[1:] if argv is None else argv)
    require_hardware = "--simulate" not in args
    python_exe, env = find_robot_python(require_hardware=require_hardware)
    if not python_exe:
        sys.stderr.write(
            "Error: Could not find a Python >= 3.9 interpreter"
            + (" with brickpi3 and spidev.\n" if require_hardware else ".\n")
            + "Checked candidates: {}\n".format(", ".join(candidate_interpreters()))
        )
        return 1

    cmd = [python_exe, "-u", "-m", "final_project.devtools.server"] + args
    os.execvpe(python_exe, cmd, env)
    return 0


if __name__ == "__main__":
    sys.exit(main())
