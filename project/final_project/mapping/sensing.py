"""Sensor interpretation helpers for walls, street lines, and exits."""

from __future__ import annotations

from dataclasses import dataclass

from final_project.mapping.backend import SenseReading
from final_project.mapping.grid import (
    LEFT_SIDE,
    OPPOSITE_SIDE,
    RIGHT_SIDE,
    TILE_EXIT,
    TILE_STREET,
    heading_to_side,
)

DEFAULT_WALL_THRESHOLD_CM: float = 22.0
DEFAULT_LINE_THRESHOLD: float = 0.35
EXIT_COLOR_NAMES: frozenset[str] = frozenset({"green", "yellow", "red", "exit"})


@dataclass(frozen=True)
class SensorCalibration:
    """Optional sensor calibration parameters (including CLI --s1 / --s2)."""

    s1: float | None = None
    s2: float | None = None
    wall_threshold_cm: float = DEFAULT_WALL_THRESHOLD_CM
    line_threshold: float = DEFAULT_LINE_THRESHOLD

    @property
    def effective_wall_threshold_cm(self) -> float:
        if self.s1 is not None and self.s1 > 0:
            return float(self.s1)
        return float(self.wall_threshold_cm)

    @property
    def effective_line_threshold(self) -> float:
        if self.s2 is not None and self.s2 > 0:
            return float(self.s2)
        return float(self.line_threshold)


def relative_to_cardinal(heading: float, relative: str) -> str:
    """Map a robot-relative direction ('front', 'left', 'right', 'back') to N/E/S/W."""
    front = heading_to_side(heading)
    rel = relative.lower()
    if rel == "front":
        return front
    if rel == "left":
        return LEFT_SIDE[front]
    if rel == "right":
        return RIGHT_SIDE[front]
    if rel == "back":
        return OPPOSITE_SIDE[front]
    raise ValueError(f"Unknown relative direction: {relative!r}")


def classify_wall(
    distance_cm: float | None,
    threshold_cm: float = DEFAULT_WALL_THRESHOLD_CM,
) -> bool:
    """Return True if an ultrasonic reading indicates a wall on the tile edge."""
    if distance_cm is None:
        return False
    return 0.0 <= float(distance_cm) <= float(threshold_cm)


def classify_line(
    intensity: float | None,
    threshold: float = DEFAULT_LINE_THRESHOLD,
) -> bool:
    """Return True if a normalized reflectance/intensity value indicates a dark line."""
    if intensity is None:
        return False
    return float(intensity) <= float(threshold)


def classify_exit(
    color_name: str | None = None,
    rgb: tuple[float, float, float] | None = None,
) -> bool:
    """Return True if color sensor reading indicates a street exit marker."""
    if color_name and color_name.strip().lower() in EXIT_COLOR_NAMES:
        return True
    if rgb is not None and len(rgb) == 3:
        r, g, b = (float(rgb[0]), float(rgb[1]), float(rgb[2]))
        # Detect saturated green or bright yellow tape markers.
        if g > 110 and g > r * 1.25 and g > b * 1.25:
            return True
        if r > 140 and g > 140 and b < 90:
            return True
    return False


def interpret_sensors(
    heading: float,
    *,
    front_cm: float | None = None,
    left_cm: float | None = None,
    right_cm: float | None = None,
    back_cm: float | None = None,
    line_intensity: float | None = None,
    color_name: str | None = None,
    rgb: tuple[float, float, float] | None = None,
    calibration: SensorCalibration | None = None,
) -> SenseReading:
    """Convert raw robot-relative sensor measurements into a SenseReading."""
    cal = calibration or SensorCalibration()
    wall_thresh = cal.effective_wall_threshold_cm
    line_thresh = cal.effective_line_threshold

    relative_distances: dict[str, float | None] = {
        "front": front_cm,
        "left": left_cm,
        "right": right_cm,
        "back": back_cm,
    }
    walls: dict[str, bool] = {}
    distances_cm: dict[str, float | None] = {}

    for rel, dist in relative_distances.items():
        if dist is None:
            continue
        cardinal = relative_to_cardinal(heading, rel)
        distances_cm[cardinal] = float(dist)
        walls[cardinal] = classify_wall(dist, threshold_cm=wall_thresh)

    on_line = classify_line(line_intensity, threshold=line_thresh)
    is_exit = classify_exit(color_name=color_name, rgb=rgb)
    exits: list[str] = []
    if is_exit:
        front_side = relative_to_cardinal(heading, "front")
        if not walls.get(front_side, False):
            exits.append(front_side)

    return SenseReading(
        walls=walls,
        exits=exits,
        tile_kind=TILE_EXIT if is_exit else TILE_STREET,
        on_line=on_line,
        line_color=color_name,
        distances_cm=distances_cm,
    )
