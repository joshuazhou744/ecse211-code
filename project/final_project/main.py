"""Main entry point for running ECSE 211 robot routines."""

from __future__ import annotations

import argparse
import json
import sys
from typing import Optional

from final_project import config
from final_project.movement import drive_distance, turn_to
from final_project.odometer import Odometer


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Run the ECSE 211 final project robot routine."
    )
    parser.add_argument(
        "--mode",
        choices=["check", "drive-test"],
        default="check",
        help="Routine to execute (default: check).",
    )
    parser.add_argument(
        "--distance",
        type=float,
        default=20.0,
        help="Distance in cm for drive-test mode.",
    )
    return parser


def main(argv: Optional[list[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    if args.mode == "check":
        from final_project.scripts.check_environment import run_check

        return run_check()

    try:
        config.initialize()
        odometer = Odometer()
        pose = drive_distance(args.distance, odometer=odometer)
        print(f"@robot {json.dumps({'pose': pose})}", flush=True)
        pose = turn_to(0.0, odometer=odometer)
        print(f"@robot {json.dumps({'pose': pose})}", flush=True)
    finally:
        config.stop_motors()
    return 0


if __name__ == "__main__":
    sys.exit(main())
