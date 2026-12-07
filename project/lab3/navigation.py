import math
import time
import config
from movement import drive_distance, turn_to
from delivery import drop_cube


def travel_to(x_tile, y_tile, odom, timeout=60):
    """Travel directly, short path"""
    target_x = x_tile * config.TILE_SIZE
    target_y = y_tile * config.TILE_SIZE

    odom.update()
    x, y, _ = odom.get_position()
    dx = target_x - x
    dy = target_y - y
    distance = math.hypot(dx, dy)

    if distance <= config.POSITION_TOLERANCE:
        return

    heading = math.degrees(math.atan2(dx, dy))
    turn_to(heading, odom)
    print("turn")
    odom.print_position()
    odom.update()
    x, y, _ = odom.get_position()
    distance = math.hypot(target_x - x, target_y - y)
    drive_distance(distance, odom)
    print("drive")
    odom.print_position()

def navigate_shortest(waypoints, odom):
    for x_tile, y_tile in waypoints:
        travel_to(x_tile, y_tile, odom)

def _line_seen(sensor, channel, threshold):
    reading = sensor.get_value()

    if reading is None:
        return False

    return reading[channel] < threshold

def _align_at_line(odom):
    """Move each wheel until its corresponding sensor detects black."""
    left_done = False
    right_done = False

    try:
        while not (left_done and right_done):
            left_done = left_done or _line_seen(
                config.left_sensor, 0, config.LEFT_LINE_THRESHOLD
            )
            right_done = right_done or _line_seen(
                config.right_sensor, 1, config.RIGHT_LINE_THRESHOLD
            )

            config.left_motor.set_power(
                0 if left_done else config.ALIGN_POWER
            )
            config.right_motor.set_power(
                0 if right_done else config.ALIGN_POWER
            )

            odom.update()
            time.sleep(0.01)

    finally:
        config.stop_motors()
        time.sleep(0.1)
        odom.update()

def _travel_to_grid_line(axis, line_position, heading, odom, final_line=False):
    """Cross one known line, align, then move the axle onto it."""
    odom.update()
    x, y, _ = odom.get_position()

    coordinate = x if axis == "x" else y
    direction = 1 if heading in (0, 90) else -1
    distance = direction * (line_position - coordinate)

    # Approach slowly enough to begin sensor checks before the line.
    approach = (
        distance
        - config.SENSOR_OFFSET
        - config.LINE_APPROACH_MARGIN
    )

    if approach > 0:
        drive_distance(approach, odom)

    _align_at_line(odom)

    # Sensors are on the line; the axle is behind it.
    axle_position = (
        line_position - direction * config.SENSOR_OFFSET
    )

    if axis == "x":
        odom.correct(x=axle_position, theta=heading)
    else:
        odom.correct(y=axle_position, theta=heading)

    if final_line:
        drive_distance(-1, odom)


def navigate_safest(waypoints, odom):
    """Visit integer grid waypoints, moving along y then x."""
    odom.update()
    x, y, _ = odom.get_position()
    current_x_tile = round(x / config.TILE_SIZE)
    current_y_tile = round(y / config.TILE_SIZE)

    for target_x_tile, target_y_tile in waypoints:
        if (
            int(target_x_tile) != target_x_tile
            or int(target_y_tile) != target_y_tile
        ):
            raise ValueError("Safest navigation requires integer tiles")

        target_x_tile = int(target_x_tile)
        target_y_tile = int(target_y_tile)

        # First move along y.
        if target_y_tile != current_y_tile:
            step = 1 if target_y_tile > current_y_tile else -1
            heading = 0 if step == 1 else 180
            turn_to(heading, odom)

            while current_y_tile != target_y_tile:
                current_y_tile += step
                _travel_to_grid_line(
                    "y",
                    current_y_tile * config.TILE_SIZE,
                    heading,
                    odom,
                    final_line=(current_y_tile == target_y_tile),
                )

        # Then move along x.
        if target_x_tile != current_x_tile:
            step = 1 if target_x_tile > current_x_tile else -1
            heading = 90 if step == 1 else 270
            turn_to(heading, odom)

            while current_x_tile != target_x_tile:
                current_x_tile += step
                _travel_to_grid_line(
                    "x",
                    current_x_tile * config.TILE_SIZE,
                    heading,
                    odom,
                    final_line=(current_x_tile == target_x_tile),
                )


def navigate_and_deliver(waypoints, odom, safest=False):
	delivery_count = sum(
		1 for x, y in waypoints if (x, y) != (0, 0)
	)
	if delivery_count != 4:
		raise ValueError("Provide exactly four delivery waypoints")

	drop_number = 0

	for waypoint_number, waypoint in enumerate(waypoints, start=1):
		print(f"Travelling to waypoint {waypoint_number}: {waypoint}")

		if safest:
		    # One call per waypoint: navigation starts from the current tile.
		    navigate_safest([waypoint], odom)
		else:
		    navigate_shortest([waypoint], odom)

		config.stop_motors()
		odom.update()
		odom.print_position()

		if tuple(waypoint) == (0, 0):
		    continue  # no delivery at the origin

		print(f"Delivering cube {drop_number + 1}")
		drive_distance(config.DROPPER_OFFSET, odom)
		drop_cube(drop_number)
		drive_distance(-config.DROPPER_OFFSET, odom)
		drop_number += 1

		odom.update()
