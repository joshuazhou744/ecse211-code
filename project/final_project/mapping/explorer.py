"""Frontier-based street exploration algorithm for the 9x5 street grid."""

from __future__ import annotations

from collections import deque
from typing import Any, Callable

from final_project.mapping.backend import MappingBackend, SenseReading
from final_project.mapping.grid import (
    OPPOSITE_SIDE,
    SIDES,
    TILE_BLOCKED,
    TILE_EXIT,
    TILE_STREET,
    Pose,
    StreetGrid,
    step_coord,
)


class StreetExplorer:
    """Explores reachable street tiles within a step budget and builds a StreetGrid."""

    def __init__(
        self,
        backend: MappingBackend,
        *,
        budget: int | float = 40,
        on_update: Callable[[dict[str, Any]], None] | None = None,
        on_pose: Callable[[Pose], None] | None = None,
    ) -> None:
        self.backend = backend
        self.budget = max(0, int(budget))
        self.on_update = on_update
        self.on_pose = on_pose

        initial_pose = backend.get_pose()
        self.grid = StreetGrid(origin=initial_pose.tile_xy, pose=initial_pose)
        self._passable: set[tuple[int, int]] = {initial_pose.tile_xy}
        self._visited: set[tuple[int, int]] = set()
        self.steps_taken: int = 0

    def _emit_pose(self) -> None:
        pose = self.backend.get_pose()
        self.grid.pose = pose
        if self.on_pose is not None:
            self.on_pose(pose)

    def _emit_snapshot(self, status: str, summary: str) -> dict[str, Any]:
        payload = self.grid.to_dict(
            status=status,
            summary=summary,
            mode=self.backend.mode,
            scenario=self.backend.scenario,
        )
        if self.on_update is not None:
            self.on_update(payload)
        return payload

    def _apply_observation(self, coord: tuple[int, int], reading: SenseReading) -> None:
        x, y = coord
        tile_kind = TILE_EXIT if reading.exits else reading.tile_kind
        self.grid.mark_visited(x, y, kind=tile_kind)
        self._visited.add(coord)
        self._passable.add(coord)

        for exit_side in reading.exits:
            self.grid.add_exit(x, y, exit_side)

        for side in SIDES:
            is_wall = reading.walls.get(side, False)
            if is_wall:
                self.grid.set_wall(x, y, side, sensed=True)
                continue

            if side in reading.exits:
                continue

            nx, ny = step_coord(x, y, side)
            if self.grid.in_bounds(nx, ny):
                self._passable.add((nx, ny))
                existing = self.grid.get_tile(nx, ny)
                if not existing.visited and existing.kind != TILE_BLOCKED:
                    self.grid.set_tile(nx, ny, kind=TILE_STREET, visited=False)

    def _shortest_path_to_frontier(
        self,
        start: tuple[int, int],
    ) -> list[str] | None:
        """BFS over known passable tiles to find the nearest unvisited tile."""
        queue: deque[tuple[tuple[int, int], list[str]]] = deque([(start, [])])
        seen: set[tuple[int, int]] = {start}

        while queue:
            current, path = queue.popleft()
            if current != start and current not in self._visited:
                return path
            cx, cy = current
            for side in SIDES:
                if self.grid.has_wall(cx, cy, side):
                    continue
                nxt = step_coord(cx, cy, side)
                if nxt in seen or nxt not in self._passable:
                    continue
                if not self.grid.in_bounds(*nxt):
                    continue
                if self.grid.get_tile(*nxt).kind == TILE_BLOCKED:
                    continue
                seen.add(nxt)
                queue.append((nxt, path + [side]))
        return None

    def _build_summary(self, status: str) -> str:
        visited = self.grid.visited_count()
        sensed_walls = self.grid.sensed_wall_count()
        exits = len(self.grid.exits)
        tile_word = "tile" if visited == 1 else "tiles"
        wall_word = "wall" if sensed_walls == 1 else "walls"
        exit_word = "exit" if exits == 1 else "exits"
        move_word = "move" if self.steps_taken == 1 else "moves"
        prefix = "Mapped" if status == "complete" else "Partially mapped"
        return (
            f"{prefix} {visited} {tile_word}, {sensed_walls} sensed {wall_word}, "
            f"{exits} {exit_word} in {self.steps_taken} {move_word}."
        )

    def explore(self) -> dict[str, Any]:
        """Run exploration until all reachable tiles are visited or budget runs out."""
        self._emit_pose()
        start_coord = self.grid.pose.tile_xy
        self._apply_observation(start_coord, self.backend.sense())
        self._emit_snapshot(
            status="running",
            summary=f"Exploring {self.backend.scenario} ({self.grid.visited_count()} visited)...",
        )

        status = "complete"
        while True:
            current = self.backend.get_pose().tile_xy
            path = self._shortest_path_to_frontier(current)
            if not path:
                status = "complete"
                break

            if self.steps_taken >= self.budget:
                status = "budget_exhausted"
                break

            step_side = path[0]
            moved = self.backend.move_to_neighbor(step_side)
            self._emit_pose()

            if not moved:
                # Unexpected obstacle encountered: record sensed wall and replan.
                cx, cy = current
                self.grid.set_wall(cx, cy, step_side, sensed=True)
                nx, ny = step_coord(cx, cy, step_side)
                if self.grid.in_bounds(nx, ny):
                    self.grid.set_wall(nx, ny, OPPOSITE_SIDE[step_side], sensed=True)
                    if (nx, ny) not in self._visited:
                        self.grid.set_tile(nx, ny, kind=TILE_BLOCKED, visited=False)
                        self._passable.discard((nx, ny))
                continue

            self.steps_taken += 1
            new_coord = self.backend.get_pose().tile_xy
            if new_coord not in self._visited:
                self._apply_observation(new_coord, self.backend.sense())

            self._emit_snapshot(
                status="running",
                summary=f"Exploring {self.backend.scenario} ({self.grid.visited_count()} visited, {self.steps_taken}/{self.budget} moves)...",
            )

        self.grid.add_boundary_walls()
        summary = self._build_summary(status)
        return self._emit_snapshot(status=status, summary=summary)
