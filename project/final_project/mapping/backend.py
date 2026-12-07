"""Abstract backend interface for street-mapping exploration."""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field

from final_project.mapping.grid import Pose, TILE_STREET, side_to_heading


@dataclass
class SenseReading:
    """Normalized sensor observation at the robot's current tile."""

    walls: dict[str, bool] = field(default_factory=dict)
    exits: list[str] = field(default_factory=list)
    tile_kind: str = TILE_STREET
    on_line: bool = False
    line_color: str | None = None
    distances_cm: dict[str, float | None] = field(default_factory=dict)


class MappingBackend(ABC):
    """Abstract interface implemented by simulated and hardware backends."""

    @property
    @abstractmethod
    def mode(self) -> str:
        """Execution mode identifier (e.g., 'demo' or 'hardware')."""

    @property
    @abstractmethod
    def scenario(self) -> str:
        """Scenario name (or 'hardware' on a physical robot)."""

    @abstractmethod
    def get_pose(self) -> Pose:
        """Return the robot's current pose in grid coordinates."""

    @abstractmethod
    def sense(self) -> SenseReading:
        """Sense walls, street lines, and exits at the current tile."""

    @abstractmethod
    def turn_to(self, target: str | float) -> Pose:
        """Rotate in place to face a cardinal side ('N','E','S','W') or heading."""

    @abstractmethod
    def step_forward(self) -> bool:
        """Advance one grid tile along the current heading. Return True if moved."""

    def move_to_neighbor(self, side: str) -> bool:
        """Turn toward *side* and step one tile forward."""
        self.turn_to(side)
        return self.step_forward()

    def close(self) -> None:
        """Release any hardware resources held by the backend."""
        return None

    @staticmethod
    def resolve_heading(target: str | float) -> float:
        if isinstance(target, str):
            return side_to_heading(target)
        return float(target) % 360.0
