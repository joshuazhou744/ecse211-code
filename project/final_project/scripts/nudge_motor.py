"""Move a single BrickPi3 motor by a small angle (default: 45 deg on MA) and return to start."""

from __future__ import annotations

import argparse
import sys
import time
from typing import Optional

from final_project.drive import DriveMotor

MOTOR_PORT_CHOICES = ("MA", "MB", "MC", "MD")
CONTROL_DT = 0.015
ANGLE_TOLERANCE_DEG = 2.0


def normalize_port(port: str) -> str:
    """Convert a BrickPi3 label like ``MA`` or ``A`` to the single-letter port."""
    cleaned = port.strip().upper()
    if cleaned.startswith("M") and len(cleaned) == 2:
        cleaned = cleaned[1:]
    if cleaned not in ("A", "B", "C", "D"):
        raise ValueError(f"Unsupported motor port: {port!r} (expected MA, MB, MC, or MD).")
    return cleaned


def move_to_angle(
    motor: DriveMotor,
    target_deg: float,
    *,
    speed_dps: float,
    tolerance_deg: float = ANGLE_TOLERANCE_DEG,
    timeout_s: float = 4.0,
) -> float:
    """Drive ``motor`` to ``target_deg`` using encoder feedback with proportional slowdown."""
    min_dps = min(35.0, abs(speed_dps))
    deadline = time.monotonic() + max(1.0, timeout_s)
    initial_err = target_deg - motor.get_position()
    if abs(initial_err) <= tolerance_deg:
        motor.stop()
        return motor.get_position()

    initial_sign = 1.0 if initial_err > 0 else -1.0
    try:
        while time.monotonic() < deadline:
            current = motor.get_position()
            err = target_deg - current
            # Stop once within tolerance or if we just crossed the target
            if abs(err) <= tolerance_deg or (err * initial_sign) < 0:
                break
            mag = min(abs(speed_dps), max(min_dps, abs(err) * 4.0))
            motor.set_dps(mag if err > 0 else -mag)
            time.sleep(CONTROL_DT)
    finally:
        motor.stop()

    return motor.get_position()


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Move a motor by a set angle (default: 45 deg on MA) and return to start."
    )
    parser.add_argument(
        "--port",
        choices=list(MOTOR_PORT_CHOICES),
        default="MA",
        help="BrickPi3 motor port label (default: MA).",
    )
    parser.add_argument(
        "--angle",
        type=float,
        default=45.0,
        help="Rotation angle in degrees, 5-360 (default: 45.0).",
    )
    parser.add_argument(
        "--speed",
        type=float,
        default=120.0,
        help="Target speed in degrees per second, 20-500 (default: 120.0).",
    )
    parser.add_argument(
        "--hold",
        type=float,
        default=0.4,
        help="Pause duration at target angle in seconds, 0-10 (default: 0.4).",
    )
    parser.add_argument(
        "--direction",
        choices=["reverse", "forward"],
        default="reverse",
        help="Initial move direction before returning to start (default: reverse).",
    )
    return parser


def main(argv: Optional[list[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    if args.angle < 5 or args.angle > 360:
        parser.error("--angle must be between 5 and 360 degrees.")
    if args.speed < 20 or args.speed > 500:
        parser.error("--speed must be between 20 and 500 deg/s.")
    if args.hold < 0 or args.hold > 10:
        parser.error("--hold must be between 0 and 10 seconds.")

    brick_port = normalize_port(args.port)
    delta = -args.angle if args.direction == "reverse" else args.angle
    leg_timeout = max(2.0, (args.angle / max(args.speed, 20.0)) * 4.0 + 1.5)

    motor = DriveMotor(brick_port, lazy=False)
    start_deg = motor.get_position()
    target_deg = start_deg + delta

    print(
        f"Moving motor {args.port} {delta:+.1f} deg at {args.speed:.0f} deg/s "
        f"(start={start_deg:.1f} -> target={target_deg:.1f})...",
        flush=True,
    )
    try:
        reached = move_to_angle(
            motor,
            target_deg,
            speed_dps=args.speed,
            timeout_s=leg_timeout,
        )
        print(f"Reached {reached - start_deg:+.1f} deg; holding {args.hold:.2f}s...", flush=True)
        if args.hold > 0:
            time.sleep(float(args.hold))

        print(f"Returning motor {args.port} to start ({start_deg:.1f} deg)...", flush=True)
        final_deg = move_to_angle(
            motor,
            start_deg,
            speed_dps=args.speed,
            timeout_s=leg_timeout,
        )
        print(
            f"Motor {args.port} returned to start (offset: {final_deg - start_deg:+.1f} deg).",
            flush=True,
        )
    finally:
        try:
            motor.stop()
        except Exception:
            pass
        try:
            motor.float_motor()
        except Exception:
            pass

    return 0


if __name__ == "__main__":
    sys.exit(main())
