"""Follow the latest mapped street from the origin with the intake running."""
from __future__ import annotations

import argparse
import math
import signal
import sys

from final_project import config
from final_project.mapping.collection import run_collection
from final_project.mapping.phase_one import entrance_cells


def build_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--s1", nargs=2, type=int, required=True, metavar=("X", "Y"),
        help="LEFT entrance endpoint when facing into the street.",
    )
    parser.add_argument(
        "--s2", nargs=2, type=int, required=True, metavar=("X", "Y"),
        help="RIGHT entrance endpoint when facing into the street.",
    )
    parser.add_argument("--d1", nargs=2, type=int, required=True, metavar=("X", "Y"),
                        help="Drop-off edge endpoint on the robot's rear left after the pivot.")
    parser.add_argument("--d2", nargs=2, type=int, required=True, metavar=("X", "Y"),
                        help="Drop-off edge endpoint on the robot's rear right after the pivot.")
    parser.add_argument("--time-limit", type=float, default=120.0, metavar="SECONDS",
                        help="Stop the full collection run after this many seconds (1–600).")
    return parser


def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    if not math.isfinite(args.time_limit) or not 1 <= args.time_limit <= 600:
        parser.error("--time-limit must be between 1 and 600 seconds.")
    try:
        entrance_cells(tuple(args.s1), tuple(args.s2))
    except ValueError as exc:
        parser.error(str(exc))

    def phase_timeout(_signum, _frame):
        config.stop_motors()
        raise TimeoutError(f"Collection reached its {args.time_limit:g}-second phase limit.")

    previous_alarm = signal.signal(signal.SIGALRM, phase_timeout)
    signal.setitimer(signal.ITIMER_REAL, args.time_limit)
    try:
        return run_collection(args.s1, args.s2, args.d1, args.d2, time_limit_s=args.time_limit)
    except KeyboardInterrupt:
        print("Collection stopped by operator.", flush=True)
        return 130
    except (OSError, RuntimeError, TimeoutError, ValueError) as exc:
        config.stop_motors()
        print(f"Collection stopped: {exc}", file=sys.stderr, flush=True)
        return 1
    finally:
        signal.setitimer(signal.ITIMER_REAL, 0)
        signal.signal(signal.SIGALRM, previous_alarm)
        config.stop_motors()


if __name__ == "__main__":
    raise SystemExit(main())
