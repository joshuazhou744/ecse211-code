"""Contact-led hardware surveying and branch/return planner development."""
from __future__ import annotations

import argparse
import json
import math
import signal
from pathlib import Path

from final_project import config
from final_project.mapping.contact_motion import PHASE_LIMIT_S
from final_project.mapping.phase_one import PhaseOneMapper, entrance_cells
from final_project.mapping.results import RESULT_PATH, save_result

def build_parser():
    parser = argparse.ArgumentParser(description="Contact-led surveying on the robot; branch/return planning in demo mode.")
    parser.add_argument("--scenario", choices=["default", "straight", "corner", "two-exits"],
                        default="default", help="Hardware-free layout with an unmarked wider exit area.")
    parser.add_argument("--budget", type=int, default=40,
                        help="Exploration move budget; the return journey is additional.")
    parser.add_argument("--start-at-entrance", action="store_true",
                        help="Demo-only: skip the virtual origin approach (all demos are untimed).")
    parser.add_argument("--traverse", action="store_true",
                        help="Continuous hardware traversal with left-wall correction, successive corners and a sustained open-area check.")
    parser.add_argument("--hardware", action="store_true", help="Use the Pi hardware; this moves the robot.")
    parser.add_argument("--time-limit", type=float, default=120.0, metavar="SECONDS",
                        help="Hardware time limit including the return (1–600 seconds).")
    parser.add_argument("--s1", nargs=2, type=int, metavar=("X", "Y"),
                        help="LEFT entrance endpoint when facing into the street.")
    parser.add_argument("--s2", nargs=2, type=int, metavar=("X", "Y"),
                        help="RIGHT entrance endpoint when facing into the street.")
    parser.add_argument("--check-contact-turn", action="store_true",
                        help="Hardware: stop after one contact, backup and sensor-selected turn.")
    parser.add_argument("--return-after-turns", type=int,
                        help="Hardware contact test: return home after this many corners.")
    parser.add_argument("--resume-contact-result", type=Path,
                        help="Resume a saved initial straight-leg stop ONLY if the robot has not moved.")
    parser.add_argument("--stop-at-side-opening", action="store_true",
                        help="Hardware test: pass the first sensor-selected corner, then stop when the left wall ends.")
    parser.add_argument("--output", type=Path, default=RESULT_PATH,
                        help="Result file (use a separate path for diagnostic simulations).")
    return parser

def run_mapping(args):
    if args.traverse:
        from final_project.mapping.traversal import TraversalRun
        def update_traversal(payload):
            save_result(payload, path=args.output)
            print("@robot " + json.dumps({"pose": payload["pose"]}), flush=True)
            print(payload["summary"], flush=True)
        return TraversalRun(
            on_update=update_traversal, s1=args.s1, s2=args.s2, time_limit=args.time_limit
        ).run()
    if args.hardware and args.s1 is None:
        from final_project.mapping.contact_motion import ContactMappingRun
        def update_contact(payload):
            save_result(payload, path=args.output)
            print("@robot " + json.dumps({"pose": payload["pose"]}), flush=True)
            print(payload["summary"], flush=True)
        return ContactMappingRun(check_one_corner=args.check_contact_turn,
                                 return_after_turns=args.return_after_turns,
                                 stop_at_side_opening=args.stop_at_side_opening,
                                 resume_from=args.resume_contact_result,
                                 time_limit=args.time_limit,
                                 on_update=update_contact).run()
    if args.hardware:
        from final_project.mapping.left_sonar import LeftSonarBackend
        backend = LeftSonarBackend(args.s1, args.s2)
    else:
        from final_project.mapping.phase_simulation import PhaseOneSimulator
        backend = PhaseOneSimulator(args.scenario, start_at_entrance=args.start_at_entrance)

    def update(payload):
        save_result(payload, path=args.output)
        print("@robot " + json.dumps({"pose": payload["pose"]}), flush=True)
        print(payload["summary"], flush=True)

    result = PhaseOneMapper(backend, budget=args.budget, on_update=update,
                            time_limit=args.time_limit if args.hardware else PHASE_LIMIT_S).run()
    print("Mapping %s: %s" % (result["status"], result["summary"]), flush=True)
    return result

def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    if not math.isfinite(args.time_limit) or not 1 <= args.time_limit <= 600:
        parser.error("--time-limit must be between 1 and 600 seconds.")

    def phase_timeout(_signum, _frame):
        config.stop_motors()
        raise TimeoutError(f"Phase 1 reached its {args.time_limit:g}-second limit.")
    if args.traverse and (
        not args.hardware
        or args.check_contact_turn or args.return_after_turns is not None
        or args.stop_at_side_opening or args.resume_contact_result is not None
    ):
        parser.error("--traverse requires --hardware and cannot be combined with staged tests.")
    if args.stop_at_side_opening and (
        not args.hardware or args.s1 is not None or args.check_contact_turn
        or args.return_after_turns is not None
    ):
        parser.error("--stop-at-side-opening requires contact-led --hardware mode without another motion-check mode.")
    if args.resume_contact_result is not None and (not args.hardware or args.s1 is not None):
        parser.error("--resume-contact-result requires contact-led --hardware mode.")
    if args.budget < 0:
        parser.error("--budget must be nonnegative.")
    if args.return_after_turns is not None and (
        args.return_after_turns < 1 or not args.hardware or args.s1 is not None or args.check_contact_turn
    ):
        parser.error("--return-after-turns needs a positive number and --hardware without entrance coordinates or --check-contact-turn.")
    if args.check_contact_turn and (not args.hardware or args.s1 is not None):
        parser.error("--check-contact-turn uses --hardware without entrance coordinates.")
    if args.hardware:
        if (args.s1 is None) != (args.s2 is None):
            parser.error("Provide both --s1 and --s2, or omit both to discover from the origin.")
        if args.start_at_entrance:
            parser.error("Hardware always starts with the axle at (0,0), facing north.")
        try:
            if args.s1 is not None:
                entrance_cells(tuple(args.s1), tuple(args.s2))
        except ValueError as exc:
            parser.error(str(exc))
    previous_alarm = None
    if args.hardware:
        previous_alarm = signal.signal(signal.SIGALRM, phase_timeout)
        signal.setitimer(signal.ITIMER_REAL, args.time_limit)
    try:
        result = run_mapping(args)
    except KeyboardInterrupt:
        return 130
    except TimeoutError as exc:
        config.stop_motors()
        print(str(exc), flush=True)
        return 1
    except (ValueError, OSError) as exc:
        parser.error(str(exc))
    finally:
        if previous_alarm is not None:
            signal.setitimer(signal.ITIMER_REAL, 0)
            signal.signal(signal.SIGALRM, previous_alarm)
    return 0 if result["status"] in ("complete", "motion_check_complete", "return_check_complete", "side_opening_check_complete", "traversal_open_area") else 1

if __name__ == "__main__":
    raise SystemExit(main())
