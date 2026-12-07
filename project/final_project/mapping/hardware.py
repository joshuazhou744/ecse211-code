"""Hardware mapping backend using lazy imports so macOS imports stay clean."""

from __future__ import annotations

import math
from typing import Any

from final_project.config import WALL_DISTANCE_CM
from final_project.mapping.backend import MappingBackend, SenseReading
from final_project.mapping.grid import Pose, step_coord
from final_project.mapping.sensing import SensorCalibration, interpret_sensors

DEFAULT_TILE_SIZE_CM: float = 30.48


class HardwareBackend(MappingBackend):
    """BrickPi3 hardware backend for street exploration."""

    def __init__(
        self,
        *,
        tile_size_cm: float = DEFAULT_TILE_SIZE_CM,
        s1: float | None = None,
        s2: float | None = None,
        start_at_entrance: bool = False,
    ) -> None:
        self._tile_size_cm = float(tile_size_cm)
        self._calibration = SensorCalibration(s1=s1, s2=s2, wall_threshold_cm=WALL_DISTANCE_CM)
        start_x = -1 if start_at_entrance else 0
        self._pose = Pose(start_x, 1, 0.0)
        self._initialized = False
        self._odometer: Any = None
        self._config: Any = None
        self._movement: Any = None
        self._sensors: dict[str, Any] = {}

    @property
    def mode(self) -> str:
        return "hardware"

    @property
    def scenario(self) -> str:
        return "hardware"

    def _ensure_initialized(self) -> None:
        if self._initialized:
            return
        from final_project import config, movement, odometer

        if config.ULTRASONIC_MOUNT_ANGLE_DEG != 0:
            raise RuntimeError(
                "The legacy hardware mapper requires a forward-facing ultrasonic sensor. "
                "The left-facing sensor is configured for the new mapping routine."
            )
        self._config = config
        self._sensors = config.initialize(phase="mapping")["sensors"]
        self._movement = movement
        self._odometer = odometer.Odometer()
        self._initialized = True

    def get_pose(self) -> Pose:
        return Pose(self._pose.x, self._pose.y, self._pose.heading)

    def sense(self) -> SenseReading:
        self._ensure_initialized()
        front_cm = self._sensors["ultrasonic"].read_cm()
        if front_cm is not None and (not math.isfinite(front_cm) or front_cm <= 0):
            front_cm = None

        reading = interpret_sensors(
            self._pose.heading,
            front_cm=front_cm,
            calibration=self._calibration,
        )
        if self._sensors["touch"].is_pressed():
            reading.walls[self._pose.side] = True
        reading.on_line = all(
            self._sensors[name].is_dark(threshold=self._calibration.s2)
            for name in ("left_line", "right_line")
        )
        return reading

    def turn_to(self, target: str | float) -> Pose:
        self._ensure_initialized()
        target_heading = self.resolve_heading(target)
        self._movement.turn_to(target_heading, odometer=self._odometer)
        self._pose = Pose(self._pose.x, self._pose.y, target_heading)
        return self.get_pose()

    def step_forward(self) -> bool:
        self._ensure_initialized()
        reading = self.sense()
        side = self._pose.side
        if reading.walls.get(side, True):
            return False
        self._movement.drive_distance(self._tile_size_cm, odometer=self._odometer)
        nx, ny = step_coord(*self._pose.tile_xy, side)
        self._pose = Pose(nx, ny, self._pose.heading)
        return True

    def close(self) -> None:
        if self._config is not None:
            try:
                self._config.stop_motors()
            except Exception:
                pass
