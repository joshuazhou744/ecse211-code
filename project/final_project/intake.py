"""Snow intake mechanism motor wrapper (lazy hardware imports)."""

from __future__ import annotations

import time
from typing import Any, Optional

from final_project import config
from final_project.drive import DriveMotor


class Intake:
    """Controls the snow-collection intake motor."""

    def __init__(
        self,
        motor: Optional[DriveMotor] = None,
        *,
        port: Any = None,
        inverted: Optional[bool] = None,
    ) -> None:
        self._motor = motor
        self._port = port
        self._inverted = (
            config.INTAKE_MOTOR_INVERTED if inverted is None else bool(inverted)
        )

    def _resolve_motor(self) -> DriveMotor:
        if self._motor is not None:
            return self._motor
        if config.is_initialized():
            motor = config.get_intake_motor()
            if motor is not None:
                self._motor = motor
                return self._motor
        port = self._port if self._port is not None else config.INTAKE_MOTOR_PORT
        if port is None:
            raise RuntimeError(
                "INTAKE_MOTOR_PORT is not configured in config.py and no motor was provided."
            )
        self._motor = DriveMotor(port, inverted=self._inverted, lazy=False)
        return self._motor

    def start(self, power: Optional[float] = None) -> None:
        """Run intake inward at ``power`` (defaults to ``config.INTAKE_POWER``)."""
        pwr = abs(float(config.INTAKE_POWER if power is None else power))
        self._resolve_motor().set_power(pwr)

    def reverse(self, power: Optional[float] = None) -> None:
        """Run intake in reverse to clear jams."""
        pwr = abs(float(config.INTAKE_POWER if power is None else power))
        self._resolve_motor().set_power(-pwr)

    def stop(self) -> None:
        """Stop the intake motor."""
        if self._motor is not None:
            self._motor.stop()

    def run_for(
        self,
        duration_s: float,
        *,
        power: Optional[float] = None,
        reverse: bool = False,
    ) -> None:
        """Run intake for ``duration_s`` seconds and guarantee stop on exit."""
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


def start_intake(power: Optional[float] = None) -> Intake:
    """Convenience helper to start the configured intake motor."""
    intake = Intake()
    intake.start(power=power)
    return intake


def stop_intake() -> None:
    """Convenience helper to stop the configured intake motor if initialized."""
    if config.is_initialized():
        motor = config.get_intake_motor()
        if motor is not None:
            motor.stop()
