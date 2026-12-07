"""Deterministic simulated street scenarios for demo-mode mapping."""

from __future__ import annotations

import time
from dataclasses import dataclass

from final_project.mapping.backend import MappingBackend, SenseReading
from final_project.mapping.grid import (
    OPPOSITE_SIDE,
    SIDES,
    TILE_EXIT,
    TILE_STREET,
    Pose,
    in_bounds,
    step_coord,
)


@dataclass(frozen=True)
class SimulatedScenario:
    """Definition of a deterministic street layout on the 9x5 grid."""

    name: str
    description: str
    street_tiles: frozenset[tuple[int, int]]
    start_tile: tuple[int, int]
    entrance_tile: tuple[int, int]
    start_heading: float
    exits: frozenset[tuple[int, int, str]]
    blocked_edges: frozenset[tuple[int, int, str]] = frozenset()

    def has_wall(self, x: int, y: int, side: str) -> bool:
        """Return True if there is a wall on *side* of tile (x, y)."""
        if (x, y, side) in self.exits:
            return False
        if (x, y, side) in self.blocked_edges:
            return True
        nx, ny = step_coord(x, y, side)
        if (nx, ny, OPPOSITE_SIDE[side]) in self.blocked_edges:
            return True
        return (nx, ny) not in self.street_tiles

    def exits_at(self, x: int, y: int) -> list[str]:
        return [side for side in SIDES if (x, y, side) in self.exits]


def _build_scenarios() -> dict[str, SimulatedScenario]:
    default_tiles = frozenset(
        {
            (-1, 1),
            (0, 1),
            (1, 1),
            (2, 1),
            (3, 1),
            (4, 1),
            (5, 1),
            (2, 0),
            (3, 2),
            (4, 2),
        }
    )
    straight_tiles = frozenset(
        {(-1, 1), (0, 1), (1, 1), (2, 1), (3, 1), (4, 1), (5, 1), (6, 1)}
    )
    corner_tiles = frozenset(
        {
            (-1, 0),
            (0, 0),
            (1, 0),
            (2, 0),
            (3, 0),
            (4, 0),
            (4, 1),
            (4, 2),
            (4, 3),
        }
    )
    two_exits_tiles = frozenset(
        {
            (-1, 1),
            (0, 1),
            (1, 1),
            (2, 1),
            (3, 1),
            (4, 1),
            (5, 1),
            (6, 1),
            (3, 2),
            (3, 3),
            (2, 0),
            (3, 0),
        }
    )

    scenarios = [
        SimulatedScenario(
            name="default",
            description="Main corridor with north alcove, south pocket, and east exit.",
            street_tiles=default_tiles,
            start_tile=(0, 1),
            entrance_tile=(-1, 1),
            start_heading=0.0,
            exits=frozenset({(5, 1, "E")}),
        ),
        SimulatedScenario(
            name="straight",
            description="Straight west-to-east street with a single east exit.",
            street_tiles=straight_tiles,
            start_tile=(0, 1),
            entrance_tile=(-1, 1),
            start_heading=0.0,
            exits=frozenset({(6, 1, "E")}),
        ),
        SimulatedScenario(
            name="corner",
            description="L-shaped street turning north to an exit along the top edge.",
            street_tiles=corner_tiles,
            start_tile=(0, 0),
            entrance_tile=(-1, 0),
            start_heading=0.0,
            exits=frozenset({(4, 3, "N")}),
        ),
        SimulatedScenario(
            name="two-exits",
            description="Branching street with both an east exit and a north exit.",
            street_tiles=two_exits_tiles,
            start_tile=(0, 1),
            entrance_tile=(-1, 1),
            start_heading=0.0,
            exits=frozenset({(6, 1, "E"), (3, 3, "N")}),
        ),
    ]
    return {item.name: item for item in scenarios}


SCENARIOS: dict[str, SimulatedScenario] = _build_scenarios()
SCENARIO_NAMES: tuple[str, ...] = tuple(SCENARIOS.keys())


def get_scenario(name: str) -> SimulatedScenario:
    """Look up a simulated scenario by name."""
    if name not in SCENARIOS:
        valid = ", ".join(SCENARIO_NAMES)
        raise ValueError(f"Unknown scenario {name!r}; expected one of: {valid}")
    return SCENARIOS[name]


class SimulatedBackend(MappingBackend):
    """Deterministic in-memory backend for running mapping without hardware."""

    def __init__(
        self,
        scenario_name: str = "default",
        *,
        start_at_entrance: bool = False,
        step_delay: float = 0.0,
    ) -> None:
        self._scenario = get_scenario(scenario_name)
        start_x, start_y = (
            self._scenario.entrance_tile
            if start_at_entrance
            else self._scenario.start_tile
        )
        self._pose = Pose(start_x, start_y, self._scenario.start_heading)
        self._step_delay = max(0.0, float(step_delay))

    @property
    def mode(self) -> str:
        return "demo"

    @property
    def scenario(self) -> str:
        return self._scenario.name

    def get_pose(self) -> Pose:
        return Pose(self._pose.x, self._pose.y, self._pose.heading)

    def sense(self) -> SenseReading:
        x, y = self._pose.tile_xy
        walls: dict[str, bool] = {}
        distances_cm: dict[str, float | None] = {}
        for side in SIDES:
            walled = self._scenario.has_wall(x, y, side)
            walls[side] = walled
            distances_cm[side] = 10.0 if walled else 45.0
        exits = self._scenario.exits_at(x, y)
        tile_kind = TILE_EXIT if exits else TILE_STREET
        return SenseReading(
            walls=walls,
            exits=exits,
            tile_kind=tile_kind,
            on_line=True,
            line_color="green" if exits else "black",
            distances_cm=distances_cm,
        )

    def turn_to(self, target: str | float) -> Pose:
        heading = self.resolve_heading(target)
        self._pose = Pose(self._pose.x, self._pose.y, heading)
        return self.get_pose()

    def step_forward(self) -> bool:
        x, y = self._pose.tile_xy
        side = self._pose.side
        if self._scenario.has_wall(x, y, side):
            return False
        nx, ny = step_coord(x, y, side)
        if not in_bounds(nx, ny) or (nx, ny) not in self._scenario.street_tiles:
            return False
        if self._step_delay > 0:
            time.sleep(self._step_delay)
        self._pose = Pose(nx, ny, self._pose.heading)
        return True
