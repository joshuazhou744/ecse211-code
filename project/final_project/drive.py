"""Motor wrapper around BrickPi3 / ``utils.brick.Motor`` with encoder tracking."""

from __future__ import annotations

import math
from typing import Any, Optional


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


class DriveMotor:
    """Safe wrapper for a BrickPi3 motor with optional inversion and lazy init."""

    def __init__(
        self,
        port: Any,
        *,
        inverted: bool = False,
        motor: Any = None,
        lazy: bool = True,
    ) -> None:
        self.port = port
        self.inverted = bool(inverted)
        self._motor: Any = motor
        self._encoder_offset: float = 0.0
        if self._motor is None and not lazy:
            self.connect()

    @property
    def _sign(self) -> float:
        return -1.0 if self.inverted else 1.0

    def connect(self) -> Any:
        """Lazily construct the underlying ``utils.brick.Motor`` instance."""
        if self._motor is None:
            if self.port is None:
                raise RuntimeError("Cannot connect DriveMotor: port is None.")
            try:
                from utils import brick
            except ImportError as exc:
                raise RuntimeError(
                    "utils.brick is not available; run on the Raspberry Pi or pass a mock motor."
                ) from exc
            if type(brick.BP).__module__.endswith("dummy"):
                raise RuntimeError("Real BrickPi hardware is unavailable")
            self._motor = brick.Motor(self.port)
        return self._motor

    def _raw_position(self) -> float:
        motor = self.connect()
        if hasattr(motor, "get_position"):
            pos = motor.get_position()
        elif hasattr(motor, "get_encoder"):
            pos = motor.get_encoder()
        else:
            raise AttributeError("Underlying motor does not expose get_position or get_encoder.")
        if pos is None or not math.isfinite(pos):
            raise RuntimeError(f"Motor {self.port!r} encoder reading is unavailable.")
        return float(pos)

    def reset_encoder(self) -> None:
        """Zero the motor encoder."""
        motor = self.connect()
        if hasattr(motor, "reset_encoder"):
            motor.reset_encoder()
            self._encoder_offset = 0.0
        else:
            self._encoder_offset = self._raw_position()

    def get_position(self) -> float:
        """Return signed encoder angle in degrees, respecting ``inverted``."""
        raw = self._raw_position() - self._encoder_offset
        return raw * self._sign

    def encoder_degrees(self) -> float:
        """Alias for :meth:`get_position`."""
        return self.get_position()

    def set_limits(
        self,
        power: Optional[float] = None,
        dps: Optional[float] = None,
    ) -> None:
        """Configure optional power (%) and speed (deg/s) limits."""
        motor = self.connect()
        if hasattr(motor, "set_limits"):
            power_limit = 0 if power is None else _clamp(float(power), 0.0, 100.0)
            dps_limit = 0 if dps is None else max(0.0, float(dps))
            motor.set_limits(power=power_limit, dps=dps_limit)

    def set_power(self, power: float) -> None:
        """Drive the motor at a percentage power in ``[-100, 100]``."""
        if not math.isfinite(power):
            raise ValueError("Motor power must be finite.")
        motor = self.connect()
        clamped = _clamp(float(power), -100.0, 100.0) * self._sign
        motor.set_power(clamped)

    def set_dps(self, dps: float) -> None:
        """Drive the motor at a target speed in degrees per second."""
        if not math.isfinite(dps):
            raise ValueError("Motor speed must be finite.")
        motor = self.connect()
        target = float(dps) * self._sign
        if hasattr(motor, "set_dps"):
            motor.set_dps(target)
        else:
            motor.set_power(_clamp(target / 10.0, -100.0, 100.0))

    def stop(self) -> None:
        """Actively brake/hold the motor at zero speed."""
        if self._motor is None:
            return
        if hasattr(self._motor, "set_dps"):
            self._motor.set_dps(0)
        elif hasattr(self._motor, "set_power"):
            self._motor.set_power(0)

    def float_motor(self) -> None:
        """Release motor power so the axle can spin freely."""
        if self._motor is None:
            return
        if hasattr(self._motor, "FLOAT"):
            self._motor.set_power(self._motor.FLOAT)
        elif hasattr(self._motor, "float_motor"):
            self._motor.float_motor()
        elif hasattr(self._motor, "set_power"):
            self._motor.set_power(0)
