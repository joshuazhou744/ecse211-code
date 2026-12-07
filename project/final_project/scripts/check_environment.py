"""Verify Python environment, package imports, hardware drivers, and config status."""

from __future__ import annotations

import argparse
import importlib
import importlib.util
import json
import platform
import sys
from typing import Any, Optional

from final_project import config

CORE_MODULES = (
    "final_project.config",
    "final_project.drive",
    "final_project.odometer",
    "final_project.movement",
    "final_project.sensors",
    "final_project.intake",
    "final_project.outtake",
)

HARDWARE_MODULES = (
    "utils.brick",
    "brickpi3",
    "spidev",
)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Check Python runtime, robot imports, BrickPi3 availability, and config calibration."
    )
    parser.add_argument(
        "--json",
        action="store_true",
        help="Output diagnostic report as JSON.",
    )
    parser.add_argument(
        "--strict",
        action="store_true",
        help="Exit non-zero if hardware modules or config values are missing.",
    )
    return parser


def _find_missing_config_constants() -> list[str]:
    missing: list[str] = []
    for name, value in vars(config).items():
        if name.isupper() and not name.startswith("_") and value is None:
            missing.append(name)
    return sorted(missing)


def collect_diagnostics() -> dict[str, Any]:
    py_ver = sys.version_info
    core_imports: dict[str, str] = {}
    for mod_name in CORE_MODULES:
        try:
            importlib.import_module(mod_name)
            core_imports[mod_name] = "ok"
        except Exception as exc:
            core_imports[mod_name] = f"error: {exc}"

    hardware_available: dict[str, bool] = {}
    for mod_name in HARDWARE_MODULES:
        try:
            spec = importlib.util.find_spec(mod_name)
        except (ImportError, ModuleNotFoundError, ValueError):
            spec = None
        hardware_available[mod_name] = spec is not None

    missing_cfg = _find_missing_config_constants()

    return {
        "python_version": platform.python_version(),
        "python_ok": (py_ver.major, py_ver.minor) >= (3, 9),
        "executable": sys.executable,
        "platform": platform.platform(),
        "core_imports": core_imports,
        "hardware_available": hardware_available,
        "missing_config": missing_cfg,
    }


def run_check(*, as_json: bool = False, strict: bool = False) -> int:
    report = collect_diagnostics()

    if as_json:
        print(json.dumps(report, indent=2), flush=True)
    else:
        print(f"Python: {report['python_version']} ({report['executable']})")
        print(f"Platform: {report['platform']}")
        print(f"Python >= 3.9: {'OK' if report['python_ok'] else 'FAIL'}")
        print("\nCore package imports:")
        for mod, status in report["core_imports"].items():
            print(f"  - {mod}: {status}")
        print("\nHardware driver availability (without initializing hardware):")
        for mod, present in report["hardware_available"].items():
            print(f"  - {mod}: {'available' if present else 'not installed'}")
        print("\nConfiguration status (config.py):")
        if report["missing_config"]:
            print(
                f"  Uncalibrated (None) constants ({len(report['missing_config'])}): "
                + ", ".join(report["missing_config"])
            )
        else:
            print("  All constants calibrated.")

    core_ok = report["python_ok"] and all(
        status == "ok" for status in report["core_imports"].values()
    )
    if not core_ok:
        return 1
    if strict and (
        not all(report["hardware_available"].values()) or bool(report["missing_config"])
    ):
        return 1
    return 0


def main(argv: Optional[list[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    return run_check(as_json=args.json, strict=args.strict)


if __name__ == "__main__":
    sys.exit(main())
