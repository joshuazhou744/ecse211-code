"""Snow outtake/disposal mechanism motor wrapper (lazy hardware imports)."""

from __future__ import annotations

import math
import time
from typing import Any, Callable, Optional

from final_project import config
from final_project.drive import DriveMotor


class Outtake:
    """Controls the snow-disposal outtake motor."""

    def __init__(
        self,
        motor: Optional[DriveMotor] = None,
        *,
        port: Any = None,
        inverted: Optional[bool] = None,
    ) -> None:
        self._motor = motor
        self._door: Optional[OuttakeDoor] = None
        self._port = port
        self._inverted = (
            config.OUTTAKE_MOTOR_INVERTED if inverted is None else bool(inverted)
        )

    def _resolve_motor(self) -> DriveMotor:
        if self._motor is not None:
            return self._motor
        if config.is_initialized():
            motor = config.get_outtake_motor()
            if motor is None:
                raise RuntimeError("Outtake is disabled for this run. Start a collection run to use it.")
            self._motor = motor
            return self._motor
        port = self._port if self._port is not None else config.OUTTAKE_MOTOR_PORT
        if port is None:
            raise RuntimeError(
                "OUTTAKE_MOTOR_PORT is not configured in config.py and no motor was provided."
            )
        self._motor = DriveMotor(port, inverted=self._inverted, lazy=False)
        return self._motor

    def _positioned_door(self) -> OuttakeDoor:
        if self._door is None:
            self._door = OuttakeDoor(
                self._resolve_motor(), config.OUTTAKE_ANGLE_DEG, abs(config.OUTTAKE_POWER)
            )
        return self._door

    def open(self, *, power: Optional[float] = None) -> None:
        """Open from the captured closed position. Start with the door physically closed."""
        self._positioned_door().open(power=power)

    def close(self, *, power: Optional[float] = None) -> None:
        """Return to the closed position captured on first open."""
        if self._door is None:
            raise RuntimeError("Open the outtake first to capture its closed position.")
        self._door.close(power=power)

    def cycle(self, *, power: Optional[float] = None, hold_s: float = 0.0) -> None:
        """Open the door, optionally wait, then return to the closed position."""
        self._positioned_door().cycle(power=power, hold_s=hold_s)

    def start(self, power: Optional[float] = None) -> None:
        """Apply continuous opening power. Use open() for encoder-limited travel."""
        pwr = abs(float(config.OUTTAKE_POWER if power is None else power))
        self._resolve_motor().set_power(pwr)

    def reverse(self, power: Optional[float] = None) -> None:
        """Apply continuous closing power. Use close() for encoder-limited travel."""
        pwr = abs(float(config.OUTTAKE_POWER if power is None else power))
        self._resolve_motor().set_power(-pwr)

    def stop(self) -> None:
        """Stop the outtake motor."""
        if self._motor is not None:
            self._motor.stop()

    def discharge(
        self, turns: int, *, speed_dps: float, timeout_s: Optional[float] = None,
        on_spin: Optional[Callable[[], None]] = None,
    ) -> None:
        """Spin the outtake forward by the requested number of encoder revolutions."""
        if not math.isfinite(speed_dps) or speed_dps <= 0:
            raise ValueError("Outtake speed must be positive and finite.")
        if not isinstance(turns, int) or isinstance(turns, bool) or turns <= 0:
            raise ValueError("Outtake turns must be a positive whole number.")
        motor = self._resolve_motor()
        distance = turns * 360.0
        started = time.monotonic()
        limit = distance / speed_dps + config.OUTTAKE_MOVE_TIMEOUT_S
        if timeout_s is not None:
            limit = min(limit, timeout_s)
        if limit <= 0:
            raise TimeoutError("No time left for outtake discharge.")
        start = motor.get_position()
        if not OuttakeDoor._finite_number(start):
            raise RuntimeError("Outtake encoder reading is unavailable.")
        best, last_progress = 0.0, started
        try:
            motor.set_dps(speed_dps)
            while True:
                position = motor.get_position()
                if not OuttakeDoor._finite_number(position):
                    raise RuntimeError("Outtake encoder reading is unavailable.")
                travel = position - start
                if travel >= distance:
                    break
                now = time.monotonic()
                if travel < -5:
                    raise RuntimeError("Outtake is spinning in the wrong direction.")
                if travel > best:
                    best, last_progress = travel, now
                if now - started >= limit or now - last_progress >= config.OUTTAKE_STALL_TIMEOUT_S:
                    raise TimeoutError(f"Outtake stopped at {travel / 360:.2f} of {turns} turns.")
                if on_spin is not None:
                    on_spin()
                time.sleep(config.OUTTAKE_POLL_INTERVAL_S)
        finally:
            motor.stop()

    def run_for(
        self,
        duration_s: float,
        *,
        power: Optional[float] = None,
        reverse: bool = False,
    ) -> None:
        """Run outtake for ``duration_s`` seconds and guarantee stop on exit."""
        if duration_s < 0:
            raise ValueError("duration_s must be non-negative.")
        try:
            if reverse:
                self.reverse(power=power)
            else:
                self.start(power=power)
            time.sleep(float(duration_s))
        finally:
            self.stop()


def start_outtake(power: Optional[float] = None) -> Outtake:
    """Convenience helper to start the configured outtake motor."""
    outtake = Outtake()
    outtake.start(power=power)
    return outtake


def stop_outtake() -> None:
    """Convenience helper to stop the configured outtake motor if initialized."""
    if config.is_initialized():
        motor = config.get_outtake_motor()
        if motor is not None:
            motor.stop()


class OuttakeDoor:
    """Capture the closed reference once; every cycle returns to that reference.

    The door must physically be closed when this object is created. Encoder zero
    is arbitrary and is never reset. Angle refers to motor-shaft rotation.
    """

    def __init__(self, motor, angle_deg, power, clock=time.monotonic, sleep=time.sleep):
        if not self._finite_number(angle_deg) or not 0 < angle_deg <= 360:
            raise ValueError("Outtake angle must be between 0 and 360 degrees")
        if not self._finite_number(power) or not 0 < abs(power) <= 100:
            raise ValueError("Outtake power must be nonzero and within -100 to 100")
        self.motor = motor
        self.power_limit = abs(power)
        self.clock = clock
        self.sleep = sleep
        self.closed_angle = self._position()
        self.open_angle = self.closed_angle + math.copysign(angle_deg, power)

    @staticmethod
    def _finite_number(value):
        return (isinstance(value, (int, float)) and not isinstance(value, bool)
                and math.isfinite(value))

    def _position(self):
        position = self.motor.get_position()
        if not self._finite_number(position):
            raise RuntimeError("Outtake encoder reading is unavailable")
        return position

    def _power_for(self, remaining, power_limit):
        """Use the configured power far away, and reduce it near the endpoint."""
        minimum = min(config.OUTTAKE_MIN_MOVING_POWER, power_limit)
        scaled = power_limit * abs(remaining) / config.OUTTAKE_SLOW_ZONE_DEG
        return min(power_limit, max(minimum, scaled))

    def _move_to(self, target, power):
        """Drive toward a fixed target, allowing reversal after normal overshoot."""
        power_limit = self.power_limit if power is None else power
        if not self._finite_number(power_limit) or not 0 < power_limit <= 100:
            raise ValueError("Outtake power must be between 0 and 100.")
        try:
            self.motor.set_power(0)
            start = self._position()
            direction = 1 if target > start else -1
            started = self.clock()
            last_progress = started
            best_remaining = abs(target - start)
            commanded_power = 0

            while True:
                position = self._position()
                remaining = direction * (target - position)
                # A crossing also finishes the leg; the next leg reverses back.
                if remaining <= config.OUTTAKE_POSITION_TOLERANCE_DEG:
                    return
                if direction * (position - start) < -5:
                    raise RuntimeError("Outtake encoder moved opposite the commanded direction")

                now = self.clock()
                if remaining < best_remaining - 0.5:
                    best_remaining = remaining
                    last_progress = now
                if now - last_progress >= config.OUTTAKE_STALL_TIMEOUT_S:
                    raise TimeoutError(
                        "Outtake encoder is not changing toward target: "
                        "start={}, current={}, target={}, power={}. "
                        "Check wiring or a blocked door.".format(start, position, target, commanded_power)
                    )
                if now - started >= config.OUTTAKE_MOVE_TIMEOUT_S:
                    raise TimeoutError("Outtake target {} not reached; encoder is {}".format(target, position))

                power = direction * self._power_for(remaining, power_limit)
                if power != commanded_power:
                    self.motor.set_power(power)
                    commanded_power = power
                self.sleep(config.OUTTAKE_POLL_INTERVAL_S)
        finally:
            self.motor.set_power(0)

    def open(self, *, power=None):
        self._move_to(self.open_angle, power)

    def close(self, *, power=None):
        self._move_to(self.closed_angle, power)

    def cycle(self, *, power=None, hold_s=0.0):
        """Open then close once, based on the same closed encoder reference."""
        if not math.isfinite(hold_s) or hold_s < 0:
            raise ValueError("Outtake hold duration must be finite and nonnegative.")
        self.open(power=power)
        if hold_s:
            self.sleep(hold_s)
        self.close(power=power)
