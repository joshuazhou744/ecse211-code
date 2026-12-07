"""Differential-drive wheel odometry tracking ``(x, y, heading)``."""

from __future__ import annotations

import math
from typing import Any, Optional

from final_project import config


def _normalize_deg(angle_deg: float) -> float:
    """Wrap an angle in degrees to ``[-180.0, 180.0)``."""
    return (float(angle_deg) + 180.0) % 360.0 - 180.0


class Odometer:
    """Tracks robot pose ``(x, y, heading)`` from left and right wheel encoders.

    Coordinate convention:
    - ``x`` and ``y`` are in centimetres.
    - ``heading`` is in degrees in ``[-180, 180)``, counter-clockwise positive
      (0 deg along +x, +90 deg along +y).
    """

    def __init__(
        self,
        left_motor: Any = None,
        right_motor: Any = None,
        *,
        wheel_radius_cm: Optional[float] = None,
        track_width_cm: Optional[float] = None,
        x: float = 0.0,
        y: float = 0.0,
        heading: float = 0.0,
    ) -> None:
        self._left_motor = left_motor
        self._right_motor = right_motor
        self._wheel_radius_cm = wheel_radius_cm
        self._track_width_cm = track_width_cm

        self.x: float = float(x)
        self.y: float = float(y)
        self.heading: float = _normalize_deg(heading)

        self._update_observer = None
        self._last_left_deg: Optional[float] = None
        self._last_right_deg: Optional[float] = None
        self._sync_encoders_if_available()

    def _get_motors(self) -> tuple[Any, Any]:
        left = self._left_motor if self._left_motor is not None else config.get_left_motor()
        right = self._right_motor if self._right_motor is not None else config.get_right_motor()
        return left, right

    def _get_geometry(self) -> tuple[float, float]:
        radius = (
            self._wheel_radius_cm
            if self._wheel_radius_cm is not None
            else config.WHEEL_RADIUS_CM
        )
        track_width = (
            self._track_width_cm
            if self._track_width_cm is not None
            else config.TRACK_WIDTH_CM
        )
        if radius is None or track_width is None:
            raise RuntimeError(
                "WHEEL_RADIUS_CM and TRACK_WIDTH_CM must be configured before updating Odometer."
            )
        radius_f = float(radius)
        track_width_f = float(track_width)
        if radius_f <= 0.0 or track_width_f <= 0.0:
            raise ValueError("wheel_radius_cm and track_width_cm must be positive.")
        return radius_f, track_width_f

    @staticmethod
    def _read_deg(motor: Any) -> float:
        if hasattr(motor, "get_position"):
            return float(motor.get_position())
        if hasattr(motor, "encoder_degrees"):
            return float(motor.encoder_degrees())
        raise AttributeError("Motor object must expose get_position() or encoder_degrees().")

    def _sync_encoders_if_available(self) -> None:
        if self._left_motor is not None and self._right_motor is not None:
            self._last_left_deg = self._read_deg(self._left_motor)
            self._last_right_deg = self._read_deg(self._right_motor)
        elif config.is_initialized():
            left, right = self._get_motors()
            self._last_left_deg = self._read_deg(left)
            self._last_right_deg = self._read_deg(right)

    def reset(
        self,
        x: float = 0.0,
        y: float = 0.0,
        heading: float = 0.0,
    ) -> dict[str, float]:
        """Reset pose and re-baseline encoder readings."""
        self.x = float(x)
        self.y = float(y)
        self.heading = _normalize_deg(heading)
        self._last_left_deg = None
        self._last_right_deg = None
        self._sync_encoders_if_available()
        return self.pose()

    def set_update_observer(self, observer) -> None:
        """Attach a passive measured-pose/encoder recorder; None detaches it."""
        self._update_observer = observer
        if observer is not None:
            observer(self.pose(), self._last_left_deg, self._last_right_deg)

    def _observed_pose(self) -> dict[str, float]:
        value = self.pose()
        if self._update_observer is not None:
            self._update_observer(value, self._last_left_deg, self._last_right_deg)
        return value

    def update(self) -> dict[str, float]:
        """Read wheel encoder deltas, integrate pose, and return current pose."""
        left_motor, right_motor = self._get_motors()
        radius_cm, track_width_cm = self._get_geometry()

        left_deg = self._read_deg(left_motor)
        right_deg = self._read_deg(right_motor)

        if self._last_left_deg is None or self._last_right_deg is None:
            self._last_left_deg = left_deg
            self._last_right_deg = right_deg
            return self._observed_pose()

        d_left_deg = left_deg - self._last_left_deg
        d_right_deg = right_deg - self._last_right_deg
        self._last_left_deg = left_deg
        self._last_right_deg = right_deg

        cm_per_deg = (math.pi * radius_cm) / 180.0
        ds_left = d_left_deg * cm_per_deg
        ds_right = d_right_deg * cm_per_deg

        ds = 0.5 * (ds_left + ds_right)
        d_theta_rad = (ds_right - ds_left) / track_width_cm
        mid_heading_rad = math.radians(self.heading) + 0.5 * d_theta_rad

        self.x += ds * math.cos(mid_heading_rad)
        self.y += ds * math.sin(mid_heading_rad)
        self.heading = _normalize_deg(self.heading + math.degrees(d_theta_rad))
        return self._observed_pose()

    def pose(self) -> dict[str, float]:
        """Return the current robot pose as ``{'x': float, 'y': float, 'heading': float}``."""
        return {
            "x": round(self.x, 3),
            "y": round(self.y, 3),
            "heading": round(self.heading, 3),
        }
