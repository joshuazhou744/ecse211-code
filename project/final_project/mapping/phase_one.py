"""Phase 1 exploration shared by the robot and hardware-free tests.

Only confirmed open edges are traversable. A complete open 2x2 square is
evidence of the wider apron under the handout's one-tile-wide-street rule.
A T or cross junction alone is not an exit.
"""
from __future__ import annotations

from collections import deque
import time

from final_project.mapping.grid import (
    SIDES, OPPOSITE_SIDE, Pose, StreetGrid, step_coord,
)

PHASE_LIMIT_S = 120.0  # ECSE211 F26 project, Phase 1 (includes return).


def entrance_cells(s1, s2, grid=None):
    """s1 is LEFT and s2 RIGHT when facing INTO the street."""
    grid = grid or StreetGrid()
    if len(s1) != 2 or len(s2) != 2:
        raise ValueError("Each entrance endpoint needs X Y.")
    if any(not isinstance(v, int) or isinstance(v, bool) for v in (*s1, *s2)):
        raise ValueError("Entrance coordinates must be integers.")
    dx, dy = s2[0] - s1[0], s2[1] - s1[1]
    if abs(dx) + abs(dy) != 1:
        raise ValueError("Entrance endpoints must be one grid edge apart.")
    # Into street is the counterclockwise normal to the s1 -> s2 vector.
    nx, ny = -dy, dx
    mx, my = (s1[0] + s2[0]) / 2, (s1[1] + s2[1]) / 2
    import math
    inside = (math.floor(mx + nx / 2), math.floor(my + ny / 2))
    outside = (math.floor(mx - nx / 2), math.floor(my - ny / 2))
    if not all(grid.in_bounds(*p) for p in (inside, outside)):
        raise ValueError("Both sides of the entrance must be on the board.")
    return outside, inside


def side_between(a, b):
    for side in SIDES:
        if step_coord(*a, side) == b:
            return side
    raise ValueError("Moves must join adjacent tile centres.")


class PhaseOneMapper:
    """Explore, return to the origin, stop. Never starts snow collection.

    Backend contract: start(deadline), get_pose(), scan(sides),
    move_to_neighbor(side), finish(), close(), estimate_work(path, scan_sides).
    estimate_work includes the approach route home. Timing is an estimate,
    while the backend must enforce the absolute monotonic deadline.
    """

    def __init__(self, backend, *, budget=40, on_update=None,
                 clock=time.monotonic, time_limit=PHASE_LIMIT_S):
        if budget < 0 or not 0 < time_limit <= 600:
            raise ValueError("Budget must be nonnegative; time limit must be in (0, 600].")
        self.backend = backend
        self.budget = int(budget)
        self.clock = clock
        self.limit = float(time_limit)
        self.on_update = on_update
        self.grid = StreetGrid()
        self.entry = backend.entry
        self.outside = backend.outside
        self.auto_origin = getattr(backend, "auto_origin", False)
        self.edges = {}  # (x, y, side) -> True wall / False open. Absent = UNKNOWN.
        self.visited = set()
        self.travelled = set()  # Undirected edges that were actually crossed.
        self.wide = set()
        self.steps = 0
        self.return_steps = 0
        self.returned = False
        self.mapping_complete = False
        self.started = None
        self.deadline = None
        self.phase = "preparing"
        self.reason = ""
        self.return_estimate = 0.0
        self.boundary_openings = set()

    def _check_time(self):
        if self.clock() >= self.deadline:
            raise TimeoutError(f"The {self.limit:g}-second Phase 1 deadline was reached; motors stopped.")

    def _record(self, coord, side, wall):
        if type(wall) is not bool:
            raise RuntimeError("Unknown sensor reading; refusing to assume an opening.")
        other = step_coord(*coord, side)
        for p, s in ((coord, side), (other, OPPOSITE_SIDE[side])):
            key = (*p, s)
            if key in self.edges and self.edges[key] != wall:
                raise RuntimeError("Conflicting wall observations at %s." % (key,))
            self.edges[key] = wall
        if not wall and not self.grid.in_bounds(*other):
            self.boundary_openings.add((*coord, side))

    def _neighbors(self, p, *, travelled=False):
        for side in SIDES:
            nxt = step_coord(*p, side)
            if self.edges.get((*p, side)) is not False:
                continue
            if not self.grid.in_bounds(*nxt) or nxt == self.outside:
                continue
            if travelled and frozenset((p, nxt)) not in self.travelled:
                continue
            yield side, nxt

    def _path(self, start, targets, *, travelled=False, allowed=None):
        queue = deque([(start, [])])
        seen = {start}
        while queue:
            p, route = queue.popleft()
            if p in targets:
                return route
            for side, nxt in self._neighbors(p, travelled=travelled):
                if nxt in seen or (allowed is not None and nxt not in allowed):
                    continue
                seen.add(nxt)
                queue.append((nxt, route + [side]))
        return None

    def _street_component(self):
        if self.entry in self.wide and not self.auto_origin:
            raise RuntimeError(
                "The supplied entrance lies in a wide open area. Check s1/s2 order "
                "and placement; this geometry is not a one-tile-wide entrance."
            )
        seen = {self.entry}
        queue = deque([self.entry])
        while queue:
            p = queue.popleft()
            for _, nxt in self._neighbors(p):
                if (self.auto_origin or nxt not in self.wide) and nxt not in seen:
                    seen.add(nxt)
                    queue.append(nxt)
        return seen

    def _find_wide_area(self):
        for x in range(self.grid.min_x, self.grid.max_x):
            for y in range(self.grid.min_y, self.grid.max_y):
                square = {(x, y), (x + 1, y), (x, y + 1), (x + 1, y + 1)}
                if self.outside in square:
                    continue  # Do not classify through the known entrance portal.
                edges = ((x, y, "E"), (x, y, "N"),
                         (x + 1, y, "N"), (x, y + 1, "E"))
                if all(self.edges.get(edge) is False for edge in edges):
                    self.wide.update(square)

    def _scan(self):
        p = self.backend.get_pose().tile_xy
        sides = [s for s in SIDES if (*p, s) not in self.edges]
        readings = self.backend.scan(sides)
        self._check_time()
        for side in sides:
            self._record(p, side, readings.get(side))
        self.visited.add(p)
        self._find_wide_area()

    def _move(self, side, *, returning=False):
        before = self.backend.get_pose().tile_xy
        expected = step_coord(*before, side)
        if self.edges.get((*before, side)) is not False or not self.grid.in_bounds(*expected):
            raise RuntimeError("Refusing an unobserved move or a move off the board.")
        self._check_time()
        moved = self.backend.move_to_neighbor(side)
        self._check_time()
        if not moved or self.backend.get_pose().tile_xy != expected:
            # The physical position may now be between centres. Never pretend it
            # reached the next tile, mark the whole tile blocked, or blindly retry.
            raise RuntimeError("Tile movement was incomplete; stopped for position recovery.")
        self.travelled.add(frozenset((before, expected)))
        if returning:
            self.return_steps += 1
        else:
            self.steps += 1

    def _snapshot(self, status, summary):
        grid = StreetGrid(origin=(0, 0), pose=self.backend.get_pose())
        for p in self.visited:
            grid.mark_visited(*p)
        for (x, y, side), wall in self.edges.items():
            if wall and grid.in_bounds(x, y):
                grid.set_wall(x, y, side, sensed=True)
        component = set()
        if self.auto_origin or self.entry not in self.wide:
            component = self._street_component()
        for p in component - self.wide:
            for side, nxt in self._neighbors(p):
                if nxt in self.wide:
                    grid.add_exit(*p, side)
        payload = grid.to_dict(status=status, summary=summary,
                               mode=self.backend.mode, scenario=self.backend.scenario)
        payload.update(
            phase=self.phase,
            phase_limit_s=self.limit,
            elapsed_s=round(self.clock() - self.started, 3) if self.started is not None else 0,
            mapping_complete=self.mapping_complete,
            returned_to_origin=self.returned,
            awaiting_phase_2=(status == "complete"),
            steps=self.steps,
            return_steps=self.return_steps,
            street_tiles=[list(p) for p in sorted(component - self.wide)],
            mapped_free_tiles=[list(p) for p in sorted(component)],
            discovery_mode="from-origin" if self.auto_origin else "known-entrance",
            open_area_tiles=[list(p) for p in sorted(self.wide)],
            boundary_openings=[list(e) for e in sorted(self.boundary_openings)],
            open_edges=[list(e) for e, wall in sorted(self.edges.items()) if not wall
                        and grid.in_bounds(e[0], e[1])],
            traversed_edges=[sorted(list(p) for p in edge) for edge in
                             sorted(self.travelled, key=lambda e: sorted(e))],
            return_estimate_s=round(self.return_estimate, 3),
            timing_estimate_validated=False,
            origin_cm={"x": 0, "y": 0, "heading": 90},
            pose_cm=self.backend.pose_cm(),
        )
        payload["origin"] = {"x": -0.5, "y": -0.5}
        if getattr(self.backend, "s1", None) is not None:
            payload.update(s1=list(self.backend.s1), s2=list(self.backend.s2))
        if self.on_update:
            self.on_update(payload)
        return payload

    def run(self):
        self.started = self.clock()
        self.deadline = self.started + self.limit
        try:
            self.phase = "approaching"
            self.backend.start(self.deadline)
            self._check_time()
            if self.backend.get_pose().tile_xy != self.entry:
                raise RuntimeError("Entrance approach did not reach the entry tile centre.")
            if self.outside is not None:
                self._record(self.entry, side_between(self.entry, self.outside), False)
            self.phase = "mapping"
            self._snapshot("running", "Checking walls and branches from the first tile centre.")

            while True:
                current = self.backend.get_pose().tile_xy
                home = self._path(current, {self.entry}, travelled=True)
                if home is None:
                    raise RuntimeError("No confirmed return route to the entrance.")
                unknown = [s for s in SIDES if (*current, s) not in self.edges]
                self.return_estimate = self.backend.estimate_work(home, [])
                if self.clock() + self.backend.estimate_work(home, unknown) >= self.deadline:
                    self.reason = "Returning early to leave estimated time for the route home."
                    break
                if current not in self.visited:
                    self._scan()
                component = self._street_component()
                targets = component - self.visited
                if not targets:
                    # A scanned component without an apron is not sufficient to
                    # claim the full street was found (e.g. an out-of-range ray).
                    has_exit = any(n in self.wide for p in component - self.wide for _, n in self._neighbors(p))
                    self.mapping_complete = has_exit
                    self.reason = ("Street explored." if has_exit else
                                   "No wider exit area confirmed; map is incomplete.")
                    break
                if self.steps >= self.budget:
                    self.reason = "Exploration move budget reached; returning with a partial map."
                    break
                route = self._path(current, targets)
                if not route:
                    raise RuntimeError("An unresolved branch is unreachable in the observed graph.")
                side = route[0]
                nxt = step_coord(*current, side)
                # Reserve a trip out AND back plus the home route before exploring.
                prospective = [side, OPPOSITE_SIDE[side]] + home
                self.return_estimate = self.backend.estimate_work(prospective, list(SIDES))
                if self.clock() + self.return_estimate >= self.deadline:
                    self.reason = "Insufficient estimated time for another tile and the return."
                    break
                self._move(side)
                self._snapshot("running", "Mapping branches; %d tile moves." % self.steps)

            self.phase = "returning"
            self._snapshot("running", self.reason + " Returning to origin.")
            current = self.backend.get_pose().tile_xy
            route = self._path(current, {self.entry}, travelled=True)
            if route is None:
                raise RuntimeError("No confirmed route home.")
            for side in route:
                self._move(side, returning=True)
                self._snapshot("running", "Returning along the recorded route.")
            self.backend.finish()
            self._check_time()
            self.returned = True
            self.phase = "paused"
            status = "complete" if self.mapping_complete else "incomplete"
            return self._snapshot(
                status, self.reason + " At origin, motors stopped. "
                "Phase 2 requires a separate facilitator-authorized start."
            )
        except KeyboardInterrupt:
            self.phase = "stopped"
            self._snapshot("interrupted", "Operator stopped mapping; partial map saved.")
            raise
        except (RuntimeError, TimeoutError, OSError, ValueError) as exc:
            self.phase = "stopped"
            return self._snapshot("failed", str(exc))
        finally:
            self.backend.close()
