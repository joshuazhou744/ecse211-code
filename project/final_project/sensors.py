"""Lazy BrickPi3 color and ultrasonic sensors and ultrasonic filtering."""

from __future__ import annotations

import math
import statistics
import time
from dataclasses import dataclass
from typing import Any, Optional

from final_project import config


def wait_ready_sensors(sensors) -> None:
    """Wait for the requested sensors with one shared deadline."""
    connected = [(sensor.port, sensor.connect()) for sensor in sensors]
    deadline = time.monotonic() + config.SENSOR_READY_TIMEOUT_S
    while connected:
        statuses = [(port, sensor, sensor.get_status()) for port, sensor in connected]
        pending = [(port, sensor) for port, sensor, status in statuses if status != "VALID_DATA"]
        if pending and time.monotonic() >= deadline:
            details = ", ".join(f"S{port}: {status}" for port, _, status in statuses if status != "VALID_DATA")
            raise TimeoutError(f"Sensors did not initialize ({details}).")
        connected = pending
        if connected:
            time.sleep(0.05)


class ColorSensor:
    """Wrapper around ``utils.brick.EV3ColorSensor`` with lazy hardware binding."""

    def __init__(
        self,
        port: Any,
        *,
        sensor: Any = None,
        lazy: bool = True,
        nxt: bool = False,
    ) -> None:
        self.port = port
        self._nxt = nxt
        self._sensor: Any = sensor
        if self._sensor is None and not lazy:
            self.connect()

    def connect(self) -> Any:
        if self._sensor is None:
            if self.port is None:
                raise RuntimeError("Cannot connect ColorSensor: port is None.")
            try:
                from utils.brick import EV3ColorSensor, NXTColorSensor
            except ImportError as exc:
                raise RuntimeError(
                    "utils.brick is not available; run on the Raspberry Pi or pass a mock sensor."
                ) from exc
            sensor_type = NXTColorSensor if self._nxt else EV3ColorSensor
            self._sensor = sensor_type(self.port)
        return self._sensor

    def read_rgb(self) -> Optional[tuple[float, float, float]]:
        """Return ``(r, g, b)`` tuple or ``None`` if no valid reading."""
        sensor = self.connect()
        if hasattr(sensor, "get_rgb"):
            rgb = sensor.get_rgb()
        elif hasattr(sensor, "get_value"):
            rgb = sensor.get_value()
        else:
            raise AttributeError("Color sensor does not expose get_rgb() or get_value().")
        if rgb is None or len(rgb) < 3 or any(v is None for v in rgb[:3]):
            return None
        return (float(rgb[0]), float(rgb[1]), float(rgb[2]))

    def read_intensity(self) -> Optional[float]:
        """Return scalar brightness estimate (average RGB or reflected intensity)."""
        sensor = self.connect()
        if hasattr(sensor, "get_red") and not hasattr(sensor, "get_rgb"):
            val = sensor.get_red()
            return None if val is None else float(val)
        rgb = self.read_rgb()
        if rgb is None:
            return None
        return (rgb[0] + rgb[1] + rgb[2]) / 3.0


class LineSensor(ColorSensor):
    """Color sensor specialization for dark/light street line detection."""

    def __init__(self, port: Any, *, channel: int, threshold: float, **kwargs: Any) -> None:
        self._channel = channel
        self._threshold = threshold
        super().__init__(port, **kwargs)

    def read_intensity(self) -> Optional[float]:
        rgb = self.read_rgb()
        return None if rgb is None else rgb[self._channel]

    def is_dark(self, threshold: Optional[float] = None) -> bool:
        """Return True when measured intensity is at or below ``threshold``."""
        limit = self._threshold if threshold is None else threshold
        intensity = self.read_intensity()
        if intensity is None:
            return False
        return intensity <= float(limit)


class UltrasonicSensor:
    """Wrapper around ``utils.brick.EV3UltrasonicSensor`` with lazy binding."""

    def __init__(
        self,
        port: Any,
        *,
        sensor: Any = None,
        lazy: bool = True,
    ) -> None:
        self.port = port
        self._sensor: Any = sensor
        if self._sensor is None and not lazy:
            self.connect()

    def connect(self) -> Any:
        if self._sensor is None:
            if self.port is None:
                raise RuntimeError("Cannot connect UltrasonicSensor: port is None.")
            try:
                from utils.brick import EV3UltrasonicSensor  # type: ignore[import-not-found]
            except ImportError as exc:
                raise RuntimeError(
                    "utils.brick is not available; run on the Raspberry Pi or pass a mock sensor."
                ) from exc
            self._sensor = EV3UltrasonicSensor(self.port)
        return self._sensor

    def read_cm(self) -> Optional[float]:
        """Return distance in centimetres, or ``None`` if unavailable."""
        sensor = self.connect()
        if hasattr(sensor, "get_cm"):
            val = sensor.get_cm()
        elif hasattr(sensor, "get_value"):
            val = sensor.get_value()
        else:
            raise AttributeError("Ultrasonic sensor does not expose get_cm() or get_value().")
        return None if val is None else float(val)

    def read_filtered(self, *, deadline: Optional[float] = None) -> UltrasonicReading:
        """Sample a batch and return the estimated range and reading quality."""
        if deadline is None:
            deadline = time.monotonic() + sampling_window_seconds() + 1.0
        return UltrasonicReader(self.connect()).read(deadline)

    def wall_detected(self, threshold_cm: Optional[float] = None) -> bool:
        """Return True if measured distance is within ``threshold_cm``."""
        limit = threshold_cm if threshold_cm is not None else config.WALL_DISTANCE_CM
        dist = self.read_cm()
        if dist is None:
            return False
        return dist <= float(limit)


def valid_ultrasonic_range(value):
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(value) and 0 < value < 255)


@dataclass(frozen=True)
class UltrasonicReading:
    raw_samples: tuple
    inliers: tuple
    distance_cm: Optional[float]
    stddev_cm: Optional[float]
    reason: Optional[str]


def filter_ultrasonic_samples(samples, minimum_inliers=6, tolerance_cm=2.0,
                              mad_multiplier=3.0, max_stddev_cm=3.0):
    """Reject spikes around a robust median, then average a stable majority.

    MAD is median absolute deviation. Unlike variance of the raw batch, a large
    outlier cannot easily inflate this first rejection threshold. A standard
    deviation check on the retained values rejects noisy or split batches.
    """
    if not isinstance(minimum_inliers, int) or isinstance(minimum_inliers, bool) or minimum_inliers < 1:
        raise ValueError("Minimum ultrasonic inliers must be a positive integer")
    if any(not math.isfinite(value) or value <= 0
           for value in (tolerance_cm, mad_multiplier, max_stddev_cm)):
        raise ValueError("Ultrasonic filter thresholds must be positive and finite")
    raw = tuple(value if isinstance(value, (int, float)) and not isinstance(value, bool)
                and math.isfinite(value) else None for value in samples)
    valid = [value for value in raw if valid_ultrasonic_range(value)]
    if len(valid) < minimum_inliers:
        return UltrasonicReading(raw, (), None, None, "insufficient_valid_samples")
    centre = statistics.median(valid)
    mad = statistics.median(abs(value - centre) for value in valid)
    cutoff = max(tolerance_cm, mad_multiplier * 1.4826 * mad)
    inliers = tuple(value for value in valid if abs(value - centre) <= cutoff)
    if len(inliers) < minimum_inliers:
        return UltrasonicReading(raw, inliers, None, None, "insufficient_inliers")
    stddev = statistics.pstdev(inliers)
    if stddev > max_stddev_cm:
        return UltrasonicReading(raw, inliers, None, stddev, "unstable_batch")
    return UltrasonicReading(raw, inliers, statistics.mean(inliers), stddev, None)


def sampling_window_seconds():
    """Minimum elapsed time between the first and last configured sample."""
    return (config.US_SAMPLE_COUNT - 1) * config.US_SAMPLE_INTERVAL_S


class UltrasonicReader:
    def __init__(self, sensor, clock=time.monotonic, sleep=time.sleep):
        self.sensor = sensor
        self.clock = clock
        self.sleep = sleep

    def read(self, deadline):
        count = config.US_SAMPLE_COUNT
        interval = config.US_SAMPLE_INTERVAL_S
        if not isinstance(count, int) or isinstance(count, bool) or count < 1:
            raise ValueError("US_SAMPLE_COUNT must be a positive integer")
        if not math.isfinite(interval) or interval <= 0:
            raise ValueError("US_SAMPLE_INTERVAL_S must be positive and finite")
        if not 1 <= config.US_MIN_INLIERS <= count:
            raise ValueError("US_MIN_INLIERS must fit within the batch size")
        samples = []
        for index in range(count):
            if self.clock() >= deadline:
                raise TimeoutError("Ultrasonic batch deadline reached")
            sampled_at = self.clock()
            try:
                value = self.sensor.get_cm()
            except (OSError, ValueError, TypeError):
                value = None
            samples.append(value)
            if self.clock() >= deadline:
                raise TimeoutError("Ultrasonic batch deadline reached")
            if index < count - 1:
                # Enforce spacing between acquisitions; never sleep after the last.
                delay = max(0, sampled_at + interval - self.clock())
                remaining = deadline - self.clock()
                if delay >= remaining:
                    raise TimeoutError("Not enough time to finish the ultrasonic batch")
                if delay:
                    self.sleep(delay)
        return filter_ultrasonic_samples(
            samples, minimum_inliers=config.US_MIN_INLIERS,
            tolerance_cm=config.US_OUTLIER_TOLERANCE_CM,
            mad_multiplier=config.US_MAD_MULTIPLIER,
            max_stddev_cm=config.US_MAX_STDDEV_CM,
        )
