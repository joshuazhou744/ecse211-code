"""Closed-loop drive and turn primitives built on :class:`Odometer`."""

from __future__ import annotations

import math
import time
from typing import Callable, Optional

from final_project import config
from final_project.odometer import Odometer

PIVOT_BIAS_DEG = 8.0


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def heading_error(target: float, current: float) -> float:
    """Return shortest signed angular error ``target - current`` in ``[-180, 180)``."""
    return (float(target) - float(current) + 180.0) % 360.0 - 180.0


def drive_distance(
    cm: float,
    odometer: Optional[Odometer] = None,
    *,
    speed_dps: Optional[float] = None,
    timeout: Optional[float] = None,
    tolerance_cm: Optional[float] = None,
    stop_when: Optional[Callable[[], bool]] = None,
    steering_dps: Optional[Callable[[], float]] = None,
    heading_reference_deg: Optional[float | Callable[[], float]] = None,
    ramp_dps_per_cm: Optional[float] = None,
    speed_slew_dps_per_s: Optional[float] = None,
) -> dict[str, float]:
    """Drive straight by ``cm`` centimetres (positive forward, negative backward).

    Returns the final pose, including when ``stop_when`` requests an early stop.
    Positive steering_dps biases the wheels counterclockwise. Heading hold uses
    the starting heading unless heading_reference_deg is supplied (a value or callback).
    A larger ramp_dps_per_cm maintains speed closer to the endpoint.
    Raises TimeoutError if the drive cannot finish by its deadline.
    """
    config.require_initialized()
    odom = odometer if odometer is not None else Odometer()
    left = config.get_left_motor()
    right = config.get_right_motor()

    target_cm = float(cm)
    if not math.isfinite(target_cm):
        raise ValueError("Drive distance must be finite.")
    if abs(target_cm) < 1e-6:
        return odom.update()

    max_speed = abs(float(speed_dps if speed_dps is not None else config.DRIVE_SPEED_DPS))
    min_speed = min(max_speed, float(config.MIN_DRIVE_SPEED_DPS))
    tol = float(tolerance_cm if tolerance_cm is not None else config.POSITION_TOLERANCE_CM)
    ramp = float(config.DRIVE_KP if ramp_dps_per_cm is None else ramp_dps_per_cm)
    if not math.isfinite(ramp) or ramp <= 0:
        raise ValueError("Drive ramp must be positive and finite.")

    start_pose = odom.update()
    start_x = start_pose["x"]
    start_y = start_pose["y"]
    start_heading = start_pose["heading"]
    heading_reference = start_heading if heading_reference_deg is None else heading_reference_deg
    heading_rad = math.radians(start_heading)
    direction = 1.0 if target_cm >= 0.0 else -1.0
    deadline = _motion_deadline(timeout, abs(target_cm), max_speed * math.pi * config.WHEEL_RADIUS_CM / 180, tol)
    if speed_slew_dps_per_s is not None:
        if not math.isfinite(speed_slew_dps_per_s) or speed_slew_dps_per_s <= 0:
            raise ValueError("Speed slew rate must be positive and finite.")
        if timeout is None:
            deadline += max_speed / speed_slew_dps_per_s
    previous_speed, previous_time = 0.0, time.monotonic()

    try:
        while True:
            pose = odom.update()
            dx = pose["x"] - start_x
            dy = pose["y"] - start_y
            # Signed projection onto initial heading vector.
            traveled = dx * math.cos(heading_rad) + dy * math.sin(heading_rad)
            remaining = target_cm - traveled

            if abs(remaining) <= tol or remaining * direction <= 0.0:
                break
            if stop_when is not None and stop_when():
                break
            if time.monotonic() >= deadline:
                raise TimeoutError(f"Drive did not reach {target_cm:g} cm.")

            base_speed = _clamp(
                abs(remaining) * ramp,
                min_speed,
                max_speed,
            ) * direction
            if speed_slew_dps_per_s is not None:
                now = time.monotonic()
                step = speed_slew_dps_per_s * (now - previous_time)
                base_speed = _clamp(base_speed, previous_speed - step, previous_speed + step)
                previous_speed, previous_time = base_speed, now

            bias = steering_dps() if steering_dps is not None else 0.0
            reference = heading_reference() if callable(heading_reference) else heading_reference
            err_deg = heading_error(reference, pose["heading"])
            correction_limit = 0.4 * (max_speed if speed_slew_dps_per_s is None else abs(base_speed))
            correction = _clamp(
                err_deg * float(config.HEADING_HOLD_KP) + bias,
                -correction_limit,
                correction_limit,
            )

            left.set_dps(base_speed - correction)
            right.set_dps(base_speed + correction)
            time.sleep(float(config.CONTROL_DT))
    finally:
        try:
            left.stop()
        finally:
            right.stop()

    return odom.update()


def pivot_turn(
    angle_deg: float,
    odometer: Optional[Odometer] = None,
    *,
    speed_dps: Optional[float] = None,
    timeout: Optional[float] = None,
    tolerance_deg: Optional[float] = None,
) -> dict[str, float]:
    """Pivot relative to the current heading, adding bias in the turn direction."""
    angle = float(angle_deg)
    if not math.isfinite(angle) or abs(angle) > 180.0:
        raise ValueError("Pivot angle must be between -180 and 180 degrees.")
    config.require_initialized()
    odom = odometer if odometer is not None else Odometer()
    start = odom.update()["heading"]
    if angle == 0:
        return odom.pose()
    adjusted = angle + math.copysign(PIVOT_BIAS_DEG, angle)
    if abs(adjusted) >= 180.0:
        # Keep each leg below 180° so shortest-path steering keeps its direction.
        began = time.monotonic()
        turn_to(
            start + adjusted / 2, odom, speed_dps=speed_dps,
            timeout=timeout, tolerance_deg=tolerance_deg,
        )
        if timeout is not None:
            timeout -= time.monotonic() - began
            if timeout <= 0:
                raise TimeoutError("Pivot did not finish within its time limit.")
    return turn_to(
        start + adjusted, odom, speed_dps=speed_dps,
        timeout=timeout, tolerance_deg=tolerance_deg,
    )


def turn_to(
    deg: float,
    odometer: Optional[Odometer] = None,
    *,
    speed_dps: Optional[float] = None,
    timeout: Optional[float] = None,
    tolerance_deg: Optional[float] = None,
    stop_when: Optional[Callable[[], bool]] = None,
) -> dict[str, float]:
    """Rotate in place to absolute target heading ``deg`` (degrees).

    Returns the final pose, including when ``stop_when`` requests an early stop.
    """
    config.require_initialized()
    odom = odometer if odometer is not None else Odometer()
    left = config.get_left_motor()
    right = config.get_right_motor()

    target_deg = float(deg)
    if not math.isfinite(target_deg):
        raise ValueError("Target heading must be finite.")
    max_speed = abs(float(speed_dps if speed_dps is not None else config.TURN_SPEED_DPS))
    min_speed = min(max_speed, float(config.MIN_TURN_SPEED_DPS))
    tol = float(tolerance_deg if tolerance_deg is not None else config.HEADING_TOLERANCE_DEG)
    turn_rate = 2 * max_speed * config.WHEEL_RADIUS_CM / config.TRACK_WIDTH_CM
    initial_heading = odom.update()["heading"]
    angle = abs(heading_error(target_deg, initial_heading))
    deadline = _motion_deadline(timeout, angle, turn_rate, tol)

    try:
        while True:
            pose = odom.update()
            err = heading_error(target_deg, pose["heading"])
            if err == -180.0 and target_deg > initial_heading:
                err = 180.0
            if stop_when is not None and stop_when():
                break
            if abs(err) <= tol:
                break
            if time.monotonic() >= deadline:
                raise TimeoutError(f"Turn did not reach heading {target_deg:g} degrees.")

            turn_speed = _clamp(
                abs(err) * float(config.TURN_KP),
                min_speed,
                max_speed,
            )
            direction = 1.0 if err > 0.0 else -1.0
            # Positive heading error (CCW): left backward, right forward.
            left.set_dps(-turn_speed * direction)
            right.set_dps(turn_speed * direction)
            time.sleep(float(config.CONTROL_DT))
    finally:
        try:
            left.stop()
        finally:
            right.stop()

    return odom.update()


def turn_by(
    delta_deg: float,
    odometer: Optional[Odometer] = None,
    *,
    speed_dps: Optional[float] = None,
    timeout: Optional[float] = None,
    tolerance_deg: Optional[float] = None,
) -> dict[str, float]:
    """Turn by up to 180 degrees, counterclockwise for positive angles."""
    if not math.isfinite(delta_deg) or abs(delta_deg) > 180:
        raise ValueError("Relative turn must be within -180 to 180 degrees.")
    config.require_initialized()
    odom = odometer if odometer is not None else Odometer()
    current = odom.update()["heading"]
    return turn_to(
        current + float(delta_deg),
        odometer=odom,
        speed_dps=speed_dps,
        timeout=timeout,
        tolerance_deg=tolerance_deg,
    )


def _motion_deadline(timeout: Optional[float], distance: float, rate: float, tolerance: float) -> float:
    if not math.isfinite(rate) or rate <= 0 or not math.isfinite(tolerance) or tolerance <= 0:
        raise ValueError("Motion speed and tolerance must be positive and finite.")
    seconds = 3.0 + 3.0 * distance / rate if timeout is None else timeout
    if not math.isfinite(seconds) or seconds <= 0:
        raise ValueError("Motion timeout must be positive and finite.")
    return time.monotonic() + seconds
