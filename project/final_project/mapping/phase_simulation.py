"""Hardware-free fixtures for the SAME PhaseOneMapper used on the Pi.

Fixtures include unmarked wider exit areas. The mapper receives only wall
observations, never an exit label or the hidden layout. This is not a timing
or mechanical model of the assembled robot.
"""
from __future__ import annotations

from final_project import config
from final_project.mapping.grid import Pose, step_coord, side_to_heading, StreetGrid

class PhaseOneSimulator:
    mode = "demo"

    def __init__(self, scenario="default", *, start_at_entrance=False):
        self.scenario = scenario
        self.entry, self.outside = (1, 1), (0, 1)
        self.s1, self.s2 = (1, 2), (1, 1)
        straight = {(x, 1) for x in range(1, 5)}
        east_apron = {(x, y) for x in (5, 6) for y in (1, 2)}
        junction = {(x, 1) for x in range(1, 5)}
        north_apron = {(x, y) for x in (4, 5) for y in (2, 3)}
        south_apron = {(x, y) for x in (4, 5) for y in (-1, 0)}
        scenarios = {
            "straight": straight | east_apron,
            "corner": {(1, 1), (2, 1), (3, 1)} | {(x, y) for x in (3, 4) for y in (2, 3)},
            "default": junction | north_apron | south_apron,
            "two-exits": junction | north_apron | south_apron,
        }
        if scenario not in scenarios:
            raise ValueError("Unknown simulated scenario: " + scenario)
        self.free = scenarios[scenario] | {self.outside}
        self.pose = Pose(*self.entry, 0)
        self.moves = []
        self.closed = False
        self.finished = False
        self.start_at_entrance = start_at_entrance

    def start(self, deadline):
        self.deadline = deadline
        self.pose = Pose(*self.entry, 0)

    def get_pose(self):
        return self.pose

    def pose_cm(self):
        return {"x": (self.pose.x + .5) * config.TILE_SIZE,
                "y": (self.pose.y + .5) * config.TILE_SIZE,
                "heading": self.pose.heading}

    def scan(self, sides):
        return {side: step_coord(*self.pose.tile_xy, side) not in self.free for side in sides}

    def move_to_neighbor(self, side):
        target = step_coord(*self.pose.tile_xy, side)
        if target not in self.free or not StreetGrid().in_bounds(*target):
            return False
        self.moves.append((self.pose.tile_xy, target))
        self.pose = Pose(*target, side_to_heading(side))
        return True

    def estimate_work(self, path, scan_sides):
        return 0.0  # Untimed geometry simulator. Never evidence for the 120s requirement.

    def finish(self):
        if self.pose.tile_xy != self.entry:
            raise RuntimeError("Simulator was not returned to the entrance.")
        self.finished = True
        self.pose = Pose(-0.5, -0.5, 90)

    def close(self):
        self.closed = True
