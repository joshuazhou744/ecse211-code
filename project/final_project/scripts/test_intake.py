"""Test the intake or cycle the outtake door once."""

from __future__ import annotations

import argparse

from final_project import config
from final_project.intake import Intake
from final_project.outtake import Outtake


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Test the intake or cycle the outtake door.")
    parser.add_argument("--outtake", action="store_true", help="Cycle the door once. Start with it closed.")
    parser.add_argument("--duration", type=float, default=2.0, help="Intake run time or door-open hold time in seconds.")
    parser.add_argument("--power", type=float, help="Motor power override in percent. Defaults to config.")
    parser.add_argument("--direction", choices=["in", "out"], default="in", help="Intake direction.")
    parser.add_argument("--with-wheels", action="store_true", help="Drive forward during the intake test.")
    parser.add_argument("--wheel-power", type=float, default=20.0, help="Wheel power with --with-wheels.")
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if not 0 <= args.duration <= 30 or (not args.outtake and args.duration == 0):
        parser.error("--duration must be 0–30 seconds for the door, or positive and at most 30 for intake.")
    if args.power is not None and not 0 < args.power <= 100:
        parser.error("--power must be greater than 0 and at most 100.")
    if args.outtake and (args.with_wheels or args.direction == "out"):
        parser.error("--with-wheels and --direction out are available for intake only.")
    if args.with_wheels and not 0 < args.wheel_power <= 100:
        parser.error("--wheel-power must be greater than 0 and at most 100.")

    if args.outtake:
        print(f"Cycling the outtake by {config.OUTTAKE_ANGLE_DEG:g}° from closed.", flush=True)
        Outtake().cycle(power=args.power, hold_s=args.duration)
    else:
        print(f"Running intake for {args.duration:g} seconds.", flush=True)
        try:
            if args.with_wheels:
                if config.INTAKE_MOTOR_PORT in (config.LEFT_MOTOR_PORT, config.RIGHT_MOTOR_PORT):
                    raise RuntimeError("Intake and wheels must use distinct motor ports.")
                config.initialize()
                config.get_left_motor().set_power(args.wheel_power)
                config.get_right_motor().set_power(args.wheel_power)
            Intake().run_for(args.duration, power=args.power, reverse=args.direction == "out")
        finally:
            config.stop_motors()
    print("Motor test complete.", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
