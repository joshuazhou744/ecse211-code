"""Spin a single BrickPi3 motor port (default: MD), optionally alongside drive wheels."""

from __future__ import annotations

import argparse
import sys
import time
from typing import Optional

from final_project.drive import DriveMotor

MOTOR_PORT_CHOICES = ("MD", "MA", "MB", "MC")


def normalize_port(port: str) -> str:
    """Convert a BrickPi3 label like ``MD`` or ``D`` to the single-letter port."""
    cleaned = port.strip().upper()
    if cleaned.startswith("M") and len(cleaned) == 2:
        cleaned = cleaned[1:]
    if cleaned not in ("A", "B", "C", "D"):
        raise ValueError(f"Unsupported motor port: {port!r} (expected MA, MB, MC, or MD).")
    return cleaned


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Spin a single motor connected to a BrickPi3 port (default: MD)."
    )
    parser.add_argument(
        "--port",
        choices=list(MOTOR_PORT_CHOICES),
        default="MD",
        help="BrickPi3 motor port label (default: MD).",
    )
    parser.add_argument(
        "--power",
        type=float,
        default=50.0,
        help="Motor power percentage 1-100 (default: 50.0).",
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=2.0,
        help="Spin duration in seconds, 0.1-30 (default: 2.0).",
    )
    parser.add_argument(
        "--direction",
        choices=["forward", "reverse"],
        default="forward",
        help="Spin direction: 'forward' or 'reverse' (default: forward).",
    )
    parser.add_argument(
        "--with-wheels",
        action="store_true",
        help="Also spin left and right wheel motors while running.",
    )
    parser.add_argument(
        "--left-wheel-port",
        choices=["MC", "MA", "MB", "MD"],
        default="MC",
        help="Left wheel motor port (default: MC).",
    )
    parser.add_argument(
        "--right-wheel-port",
        choices=["MB", "MA", "MC", "MD"],
        default="MB",
        help="Right wheel motor port (default: MB).",
    )
    parser.add_argument(
        "--wheel-power",
        type=float,
        default=40.0,
        help="Wheel motor power percentage 1-100 (default: 40.0).",
    )
    parser.add_argument(
        "--wheel-direction",
        choices=["forward", "reverse"],
        default="forward",
        help="Wheel spin direction: 'forward' or 'reverse' (default: forward).",
    )
    parser.add_argument(
        "--invert-left",
        action="store_true",
        help="Invert left wheel motor direction.",
    )
    parser.add_argument(
        "--invert-right",
        action="store_true",
        help="Invert right wheel motor direction.",
    )
    return parser


def _safe_stop_all(motors: list[DriveMotor]) -> None:
    for m in motors:
        try:
            m.stop()
        except Exception:
            pass
        try:
            m.float_motor()
        except Exception:
            pass


def main(argv: Optional[list[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    if args.duration <= 0 or args.duration > 30:
        parser.error("--duration must be between 0.1 and 30 seconds.")
    if args.power <= 0 or args.power > 100:
        parser.error("--power must be between 1 and 100.")

    brick_port = normalize_port(args.port)
    signed_power = args.power if args.direction == "forward" else -args.power

    wheel_motors: list[DriveMotor] = []
    signed_wheel_power = 0.0
    if args.with_wheels:
        if args.wheel_power <= 0 or args.wheel_power > 100:
            parser.error("--wheel-power must be between 1 and 100.")
        left_port = normalize_port(args.left_wheel_port)
        right_port = normalize_port(args.right_wheel_port)
        if len({brick_port, left_port, right_port}) < 3:
            parser.error(
                f"Motor ports must be distinct (got main={args.port}, "
                f"left={args.left_wheel_port}, right={args.right_wheel_port})."
            )
        signed_wheel_power = (
            args.wheel_power if args.wheel_direction == "forward" else -args.wheel_power
        )

    motor = DriveMotor(brick_port, lazy=False)
    active_motors: list[DriveMotor] = [motor]

    if args.with_wheels:
        left_motor = DriveMotor(
            normalize_port(args.left_wheel_port),
            inverted=args.invert_left,
            lazy=False,
        )
        right_motor = DriveMotor(
            normalize_port(args.right_wheel_port),
            inverted=args.invert_right,
            lazy=False,
        )
        wheel_motors = [left_motor, right_motor]
        active_motors.extend(wheel_motors)

    start_deg: Optional[float] = None
    try:
        start_deg = motor.get_position()
    except Exception:
        start_deg = None

    if args.with_wheels:
        print(
            f"Spinning motor {args.port} ({args.direction} @ {args.power:.1f}%) "
            f"+ wheels L:{args.left_wheel_port} R:{args.right_wheel_port} "
            f"({args.wheel_direction} @ {args.wheel_power:.1f}%) for {args.duration:.2f}s...",
            flush=True,
        )
    else:
        print(
            f"Spinning motor {args.port} ({args.direction}) at {args.power:.1f}% for {args.duration:.2f}s...",
            flush=True,
        )

    try:
        motor.set_power(signed_power)
        for wm in wheel_motors:
            wm.set_power(signed_wheel_power)
        time.sleep(float(args.duration))
    finally:
        _safe_stop_all(active_motors)

    if start_deg is not None:
        try:
            delta_deg = motor.get_position() - start_deg
            print(f"Motor {args.port} stopped (delta: {delta_deg:+.1f} deg).", flush=True)
            return 0
        except Exception:
            pass

    print(f"Motor {args.port} stopped.", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
