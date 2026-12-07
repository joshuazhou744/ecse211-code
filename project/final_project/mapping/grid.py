"""9x5 street grid representation, wall edges, and coordinate/heading helpers."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

MIN_X: int = -1
MAX_X: int = 7
MIN_Y: int = -1
MAX_Y: int = 3

BOUNDS: dict[str, int] = {
    "min_x": MIN_X,
    "max_x": MAX_X,
    "min_y": MIN_Y,
    "max_y": MAX_Y,
}

TILE_UNKNOWN = "unknown"
TILE_STREET = "street"
TILE_VISITED = "visited"
TILE_EXIT = "exit"
TILE_BLOCKED = "blocked"

VALID_TILE_KINDS: frozenset[str] = frozenset(
    {TILE_UNKNOWN, TILE_STREET, TILE_VISITED, TILE_EXIT, TILE_BLOCKED}
)

SIDES: tuple[str, ...] = ("N", "E", "S", "W")

SIDE_DELTAS: dict[str, tuple[int, int]] = {
    "N": (0, 1),
    "E": (1, 0),
    "S": (0, -1),
    "W": (-1, 0),
}

OPPOSITE_SIDE: dict[str, str] = {
    "N": "S",
    "E": "W",
    "S": "N",
    "W": "E",
}

LEFT_SIDE: dict[str, str] = {
    "N": "W",
    "W": "S",
    "S": "E",
    "E": "N",
}

RIGHT_SIDE: dict[str, str] = {
    "N": "E",
    "E": "S",
    "S": "W",
    "W": "N",
}

SIDE_TO_HEADING: dict[str, float] = {
    "E": 0.0,
    "N": 90.0,
    "W": 180.0,
    "S": 270.0,
}

HEADING_ORDER: tuple[str, ...] = ("E", "N", "W", "S")


def normalize_heading(heading: float) -> float:
    """Normalize a heading angle in degrees into [0.0, 360.0)."""
    return float(heading) % 360.0


def side_to_heading(side: str) -> float:
    """Convert a cardinal side ('N', 'E', 'S', 'W') to heading in degrees."""
    key = side.upper()
    if key not in SIDE_TO_HEADING:
        raise ValueError(f"Unknown side: {side!r}")
    return SIDE_TO_HEADING[key]


def heading_to_side(heading: float) -> str:
    """Snap a heading angle in degrees to the nearest cardinal side."""
    norm = normalize_heading(heading)
    index = int(((norm + 45.0) % 360.0) // 90.0)
    return HEADING_ORDER[index]


def step_coord(x: int, y: int, side: str) -> tuple[int, int]:
    """Return the adjacent tile coordinates one step in *side*."""
    key = side.upper()
    if key not in SIDE_DELTAS:
        raise ValueError(f"Unknown side: {side!r}")
    dx, dy = SIDE_DELTAS[key]
    return x + dx, y + dy


def in_bounds(
    x: int,
    y: int,
    min_x: int = MIN_X,
    max_x: int = MAX_X,
    min_y: int = MIN_Y,
    max_y: int = MAX_Y,
) -> bool:
    """Check whether (x, y) lies inside the 9x5 street grid bounds."""
    return min_x <= x <= max_x and min_y <= y <= max_y


@dataclass
class Tile:
    """A single tile in the 9x5 street grid."""

    x: int
    y: int
    kind: str = TILE_UNKNOWN
    visited: bool = False

    def __post_init__(self) -> None:
        if self.kind not in VALID_TILE_KINDS:
            raise ValueError(f"Invalid tile kind: {self.kind!r}")

    def to_dict(self) -> dict[str, Any]:
        return {
            "x": int(self.x),
            "y": int(self.y),
            "kind": self.kind,
            "visited": bool(self.visited),
        }


@dataclass(frozen=True)
class Wall:
    """A wall segment along one side of a tile."""

    x: int
    y: int
    side: str
    sensed: bool = True

    def __post_init__(self) -> None:
        if self.side not in SIDES:
            raise ValueError(f"Invalid wall side: {self.side!r}")

    def to_dict(self) -> dict[str, Any]:
        return {
            "x": int(self.x),
            "y": int(self.y),
            "side": self.side,
            "sensed": bool(self.sensed),
        }


@dataclass(frozen=True)
class Exit:
    """A street exit located on a side of a tile."""

    x: int
    y: int
    side: str

    def __post_init__(self) -> None:
        if self.side not in SIDES:
            raise ValueError(f"Invalid exit side: {self.side!r}")

    def to_dict(self) -> dict[str, Any]:
        return {
            "x": int(self.x),
            "y": int(self.y),
            "side": self.side,
        }


@dataclass
class Pose:
    """Robot pose in grid tile coordinates and heading in degrees."""

    x: float
    y: float
    heading: float = 0.0

    def __post_init__(self) -> None:
        self.heading = normalize_heading(self.heading)

    @property
    def tile_xy(self) -> tuple[int, int]:
        return int(round(self.x)), int(round(self.y))

    @property
    def side(self) -> str:
        return heading_to_side(self.heading)

    def to_dict(self) -> dict[str, float]:
        return {
            "x": round(float(self.x), 3),
            "y": round(float(self.y), 3),
            "heading": round(normalize_heading(self.heading), 2),
        }


class StreetGrid:
    """Mutable 9x5 street map tracking tiles, walls, exits, origin, and pose."""

    def __init__(
        self,
        origin: tuple[int, int] = (0, 0),
        pose: Pose | None = None,
        min_x: int = MIN_X,
        max_x: int = MAX_X,
        min_y: int = MIN_Y,
        max_y: int = MAX_Y,
    ) -> None:
        self.min_x = min_x
        self.max_x = max_x
        self.min_y = min_y
        self.max_y = max_y
        self.origin: tuple[int, int] = (int(origin[0]), int(origin[1]))
        self.pose: Pose = pose if pose is not None else Pose(origin[0], origin[1], 0.0)
        self._tiles: dict[tuple[int, int], Tile] = {}
        self._walls: dict[tuple[int, int, str], Wall] = {}
        self._exits: dict[tuple[int, int, str], Exit] = {}

    def in_bounds(self, x: int, y: int) -> bool:
        return in_bounds(x, y, self.min_x, self.max_x, self.min_y, self.max_y)

    def get_tile(self, x: int, y: int) -> Tile:
        return self._tiles.get((x, y), Tile(x, y, TILE_UNKNOWN, False))

    def set_tile(
        self,
        x: int,
        y: int,
        kind: str = TILE_STREET,
        visited: bool | None = None,
    ) -> Tile:
        if not self.in_bounds(x, y):
            raise ValueError(f"Tile ({x}, {y}) out of grid bounds")
        if kind not in VALID_TILE_KINDS:
            raise ValueError(f"Invalid tile kind: {kind!r}")
        existing = self._tiles.get((x, y))
        is_visited = (
            bool(visited)
            if visited is not None
            else (existing.visited if existing is not None else False)
        )
        if kind == TILE_VISITED:
            is_visited = True
        # Preserve exit classification if tile was already marked as exit.
        final_kind = TILE_EXIT if (existing and existing.kind == TILE_EXIT and kind == TILE_STREET) else kind
        tile = Tile(x=int(x), y=int(y), kind=final_kind, visited=is_visited)
        self._tiles[(int(x), int(y))] = tile
        return tile

    def mark_visited(self, x: int, y: int, kind: str = TILE_STREET) -> Tile:
        return self.set_tile(x, y, kind=kind, visited=True)

    def set_wall(self, x: int, y: int, side: str, sensed: bool = True) -> Wall:
        side_key = side.upper()
        if side_key not in SIDES:
            raise ValueError(f"Invalid wall side: {side!r}")
        key = (int(x), int(y), side_key)
        existing = self._walls.get(key)
        # Never downgrade a sensed wall to an unsensed boundary wall.
        if existing is not None and existing.sensed and not sensed:
            return existing
        wall = Wall(x=int(x), y=int(y), side=side_key, sensed=bool(sensed))
        self._walls[key] = wall
        return wall

    def has_wall(self, x: int, y: int, side: str) -> bool:
        side_key = side.upper()
        if (x, y, side_key) in self._walls:
            return True
        nx, ny = step_coord(x, y, side_key)
        return (nx, ny, OPPOSITE_SIDE[side_key]) in self._walls

    def add_boundary_walls(self) -> None:
        """Mark unsensed boundary walls along the outer perimeter of the 9x5 grid."""
        for x in range(self.min_x, self.max_x + 1):
            self.set_wall(x, self.max_y, "N", sensed=False)
            self.set_wall(x, self.min_y, "S", sensed=False)
        for y in range(self.min_y, self.max_y + 1):
            self.set_wall(self.min_x, y, "W", sensed=False)
            self.set_wall(self.max_x, y, "E", sensed=False)

    def add_exit(self, x: int, y: int, side: str) -> Exit:
        side_key = side.upper()
        if side_key not in SIDES:
            raise ValueError(f"Invalid exit side: {side!r}")
        exit_obj = Exit(x=int(x), y=int(y), side=side_key)
        self._exits[(int(x), int(y), side_key)] = exit_obj
        if self.in_bounds(x, y):
            existing = self._tiles.get((x, y))
            self.set_tile(x, y, kind=TILE_EXIT, visited=existing.visited if existing else False)
        return exit_obj

    @property
    def tiles(self) -> list[Tile]:
        return [
            self._tiles[coord]
            for coord in sorted(self._tiles.keys(), key=lambda c: (c[1], c[0]))
        ]

    @property
    def walls(self) -> list[Wall]:
        return [
            self._walls[key]
            for key in sorted(self._walls.keys(), key=lambda k: (k[1], k[0], SIDES.index(k[2])))
        ]

    @property
    def exits(self) -> list[Exit]:
        return [
            self._exits[key]
            for key in sorted(self._exits.keys(), key=lambda k: (k[1], k[0], SIDES.index(k[2])))
        ]

    def visited_count(self) -> int:
        return sum(1 for tile in self._tiles.values() if tile.visited)

    def sensed_wall_count(self) -> int:
        return sum(1 for wall in self._walls.values() if wall.sensed)

    def to_dict(
        self,
        *,
        status: str,
        summary: str,
        mode: str,
        scenario: str,
    ) -> dict[str, Any]:
        """Serialize grid state into the UI mapping JSON contract."""
        return {
            "status": status,
            "summary": summary,
            "mode": mode,
            "scenario": scenario,
            "bounds": {
                "min_x": self.min_x,
                "max_x": self.max_x,
                "min_y": self.min_y,
                "max_y": self.max_y,
            },
            "tiles": [tile.to_dict() for tile in self.tiles],
            "walls": [wall.to_dict() for wall in self.walls],
            "origin": {"x": self.origin[0], "y": self.origin[1]},
            "pose": self.pose.to_dict(),
            "exits": [exit_obj.to_dict() for exit_obj in self.exits],
        }
