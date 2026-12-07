"""Binary touch sensor with time-based press and release filtering."""

from __future__ import annotations

import math
import time
from typing import Any, Callable, Optional

from final_project import config


class TouchSensor:
    """Wrapper around ``utils.brick.TouchSensor`` with lazy hardware binding."""

    def __init__(
        self,
        port: int = config.TOUCH_SENSOR_PORT,
        *,
        sensor: Any = None,
        lazy: bool = True,
        min_press_s: Optional[float] = None,
    ) -> None:
        self.port = port
        self.min_press_s = config.TOUCH_MIN_PRESS_S if min_press_s is None else min_press_s
        if not math.isfinite(self.min_press_s) or self.min_press_s < 0:
            raise ValueError("Touch press duration must be finite and nonnegative.")
        self._changed_at: Optional[float] = None
        self._candidate: Optional[bool] = None
        self._pressed = False
        self._sensor: Any = sensor
        if self._sensor is None and not lazy:
            self.connect()

    def connect(self) -> Any:
        if config.active_phase() == "collection":
            raise RuntimeError("The touch sensor is disabled during collection.")
        if self._sensor is None:
            if self.port is None:
                raise RuntimeError("Cannot connect TouchSensor: port is None.")
            try:
                from utils.brick import TouchSensor as _BrickTouch  # type: ignore[import-not-found]
            except ImportError as exc:
                raise RuntimeError(
                    "utils.brick is not available; run on the Raspberry Pi or pass a mock sensor."
                ) from exc
            self._sensor = _BrickTouch(self.port)
        return self._sensor

    def read_raw(self) -> Optional[bool]:
        """Read the switch. None means the sensor is unavailable."""
        sensor = self.connect()
        if hasattr(sensor, "get_value"):
            value = sensor.get_value()
            return value == 1 if value in (0, 1) else None
        return bool(sensor.is_pressed())

    def is_pressed(self) -> bool:
        """Report the immediate switch state."""
        return self.read_raw() is True

    def poll(self, on_press: Optional[Callable[[], None]] = None) -> bool:
        """Register one event per press. Call regularly, including during release."""
        raw = self.read_raw()
        if raw is None:
            self._candidate = None
            self._changed_at = None
            return False

        now = time.monotonic()
        if self._candidate != raw:
            self._candidate = raw
            self._changed_at = now
        if raw == self._pressed or now - self._changed_at < self.min_press_s:
            return False

        self._pressed = raw
        if raw and on_press is not None:
            on_press()
        return raw
