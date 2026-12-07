"""Direct waypoint movement on known clear ground."""

import math

from final_project import config
from final_project.movement import drive_distance, turn_to


def travel_to(x_tile, y_tile, odom):
    """Turn and drive to a waypoint given in tile units. Returns the final pose."""
    goal_x = x_tile * config.TILE_SIZE
    goal_y = y_tile * config.TILE_SIZE
    pose = odom.update()
    dx, dy = goal_x - pose["x"], goal_y - pose["y"]
    if math.hypot(dx, dy) <= config.POSITION_TOLERANCE_CM:
        return pose

    pose = turn_to(math.degrees(math.atan2(dy, dx)), odom)
    return drive_distance(math.hypot(goal_x - pose["x"], goal_y - pose["y"]), odom)


def navigate_shortest(waypoints, odom):
    """Follow the supplied waypoints in order, using straight legs."""
    for x, y in waypoints:
        travel_to(x, y, odom)
