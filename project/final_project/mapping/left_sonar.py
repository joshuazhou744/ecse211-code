"""Tile-centre mapping with the existing left sonar, bumper and two floor sensors.

The robot rotates to aim the side sonar at unknown edges. This requires physical
turning clearance in a 30.48 cm tile. No actuator is initialized at import time.
"""
from __future__ import annotations

import math
import statistics
import time

from final_project import config, movement
from final_project.odometer import Odometer
from final_project.mapping.grid import Pose, StreetGrid, heading_to_side, step_coord, side_to_heading
from final_project.mapping.phase_one import entrance_cells, side_between

# Retained from the existing, robot-specific corridor mapper. These still need
# validation on the assembled robot at tile centres; they are not test criteria.
LEFT_WALL_MAX_CM = 15.0
RANGE_SAMPLES = 3
RANGE_SAMPLE_S = 0.08
RIGHT_LINE_DARK_READINGS = 1
ORIGIN_TAPE_LEAD_IN_CM = 3.5  # Start with both sensor heads this far before the tape.
ORIGIN_LINE_CREEP_DPS = 110.0
ENTRANCE_LINE_DPS = 150.0
ENTRANCE_DRIVE_DPS = 320.0
ENTRANCE_DRIVE_RAMP_DPS_PER_CM = 55.0
ENTRANCE_TURN_DPS = 210.0
EXIT_RETURN_TAPE_Y_CM = 0.0  # The first tape found in reverse is the origin row.
EXIT_RETURN_TAPE_BACKUP_MAX_CM = 40.0
EXIT_RETURN_TAPE_BACKUP_DPS = 190.0
EXIT_RETURN_TAPE_TIMEOUT_S = 16.0
EXIT_RIGHT_POST_TURN_BACKUP_CM = 5.0  # Clear the exit arc before searching for return tape.
EXIT_RIGHT_POST_TURN_BACKUP_DPS = 210.0
EXIT_RIGHT_POST_TURN_BACKUP_RAMP_DPS_PER_CM = 35.0
EXIT_RETURN_DRIVE_DPS = 420.0
EXIT_RETURN_DRIVE_RAMP_DPS_PER_CM = 70.0
EXIT_RETURN_TURN_DPS = 250.0
EXIT_RETURN_LINE_DPS = 160.0
RETURN_TAPE_SQUARE_DPS = 150.0
ORIGIN_FINAL_BACKUP_CM = 6.0
MAPPING_RETURN_SPEED_SCALE = 1.25


def _drive_seconds(distance):
    """Controller-model estimate, not a guarantee of physical completion time."""
    # Integrate the configured proportional/constant/minimum speed controller.
    distance = abs(distance)
    max_speed = config.DRIVE_SPEED_DPS
    min_speed = config.MIN_DRIVE_SPEED_DPS
    gain = config.DRIVE_KP
    slow_at, minimum_at = max_speed / gain, min_speed / gain
    conversion = math.pi * config.WHEEL_RADIUS_CM / 180
    result = max(0, distance - slow_at) / (max_speed * conversion)
    upper = min(distance, slow_at)
    lower = max(config.POSITION_TOLERANCE_CM, minimum_at)
    if upper > lower:
        result += math.log(upper / lower) / (gain * conversion)
    result += max(0, min(distance, minimum_at) - config.POSITION_TOLERANCE_CM) / (
        min_speed * conversion
    )
    return result


class LeftSonarBackend:
    mode = "hardware"
    scenario = "junction-mapping"

    def __init__(self, s1=None, s2=None, *, speed_scale=1.0, return_line_speed_dps=None,
                 creep_speed_scale=1.0):
        if (s1 is None) != (s2 is None):
            raise ValueError("Provide both entrance endpoints, or neither.")
        self.auto_origin = s1 is None
        self.speed_scale = speed_scale
        self.creep_speed_scale = creep_speed_scale
        self.return_line_speed_dps = return_line_speed_dps
        self.drive_ramp_override = None
        self.speed_slew_override = None
        self.line_speed_override = None
        self.s1 = None if s1 is None else tuple(s1)
        self.s2 = None if s2 is None else tuple(s2)
        self.outside, self.entry = ((None, (0, 0)) if self.auto_origin
                                   else entrance_cells(self.s1, self.s2))
        self.odom = None
        self.deadline = None
        self.sensors = {}
        self.approach_points = [(0.0, 0.0)]
        self.longest_step_s = 0.0
        self.longest_quarter_turn_s = 0.0
        self.longest_scan_s = 0.0
        self._initialized = False
        self._approaching = False
        self._returning = False

    def pose_cm(self):
        return self.odom.pose() if self.odom else {"x": 0.0, "y": 0.0, "heading": 90.0}

    def get_pose(self):
        p = self.pose_cm()
        return Pose(p["x"] / config.TILE_SIZE - 0.5,
                    p["y"] / config.TILE_SIZE - 0.5, p["heading"])

    def _guard(self):
        if time.monotonic() >= self.deadline:
            raise TimeoutError("Phase 1 time limit reached.")
        touch = self.sensors.get("touch")
        if touch is not None:
            pressed = touch.read_raw()
            if pressed is None:
                raise RuntimeError("Front bumper reading unavailable.")
            if pressed:
                raise RuntimeError("Front bumper pressed. Stopped; recover position before restarting.")
        return False

    def _turn(self, heading):
        self._guard()
        initial = self.odom.update()["heading"]
        angle = abs(movement.heading_error(heading, initial))
        began = time.monotonic()
        speed = ENTRANCE_TURN_DPS if self._approaching else None
        if self._returning:
            speed = EXIT_RETURN_TURN_DPS
        if self.speed_scale != 1.0:
            speed = (config.TURN_SPEED_DPS if speed is None else speed) * self.speed_scale
        movement.turn_to(heading, self.odom, speed_dps=speed, stop_when=self._guard)
        self._guard()
        if abs(movement.heading_error(heading, self.odom.pose()["heading"])) > config.MAP_HEADING_TOLERANCE_DEG:
            raise RuntimeError("Turn stopped before reaching its target.")
        if angle >= 90 - config.MAP_HEADING_TOLERANCE_DEG:
            self.longest_quarter_turn_s = max(
                self.longest_quarter_turn_s, (time.monotonic() - began) * 90 / angle
            )

    def _drive(self, distance):
        self._guard()
        speed = ENTRANCE_DRIVE_DPS if self._approaching else None
        ramp = ENTRANCE_DRIVE_RAMP_DPS_PER_CM if self._approaching else None
        if self._returning:
            speed = EXIT_RETURN_DRIVE_DPS
            ramp = EXIT_RETURN_DRIVE_RAMP_DPS_PER_CM
        if self.speed_scale != 1.0:
            speed = (config.DRIVE_SPEED_DPS if speed is None else speed) * self.speed_scale
            ramp = (config.DRIVE_KP if ramp is None else ramp) * self.speed_scale
        if self.drive_ramp_override is not None:
            ramp = self.drive_ramp_override
        movement.drive_distance(
            distance, self.odom, speed_dps=speed, ramp_dps_per_cm=ramp,
            speed_slew_dps_per_s=self.speed_slew_override, stop_when=self._guard
        )
        self._guard()

    def _square_on_line(self, axis, line_cm, heading, *, origin=False, immediate=False,
                        count_next=False):
        sign = 1 if heading in (0, 90) else -1
        key = ("x", "y")[axis]
        aligned_position = line_cm - sign * config.LIGHT_SENSOR_OFFSET
        expected = ORIGIN_TAPE_LEAD_IN_CM if origin else aligned_position
        start_position = self.odom.pose()[key]
        distance = sign * (expected - start_position)
        if not (origin or immediate or count_next) and distance > config.LINE_APPROACH_MARGIN_CM:
            self._drive(distance - config.LINE_APPROACH_MARGIN_CM)
        motors = config.get_left_motor(), config.get_right_motor()
        sensors = self.sensors["left_line"], self.sensors["right_line"]
        thresholds = config.LEFT_LINE_THRESHOLD, config.RIGHT_LINE_THRESHOLD
        required = config.LINE_DARK_READINGS, RIGHT_LINE_DARK_READINGS
        armed = [immediate, immediate]  # An exit arc can finish with a sensor already on the tape.
        dark = [0, 0]
        confirmed = [False, False]
        lowest = [None, None]
        timeout = EXIT_RETURN_TAPE_TIMEOUT_S if immediate else config.LINE_ALIGNMENT_TIMEOUT_S
        until = min(self.deadline, time.monotonic() + timeout)
        creep_started = time.monotonic()
        def line_details():
            return f" Lowest L/R {lowest}; thresholds {thresholds}; confirmed {confirmed}."

        try:
            while not all(confirmed):
                p = self.odom.update()
                self._guard()
                if time.monotonic() >= until:
                    raise RuntimeError("Both floor sensors did not confirm the expected grid line." + line_details())
                if (immediate or count_next) and sign * (p[key] - start_position) > (
                    config.TILE_SIZE + (config.LINE_SEARCH_MAX_CM if count_next else 0)
                ):
                    raise RuntimeError("No return tape confirmed within the travel limit." + line_details())
                if not (immediate or count_next) and sign * (p[key] - expected) > config.LINE_SEARCH_MAX_CM:
                    raise RuntimeError("Passed the expected line without both floor sensors confirming." + line_details())
                if abs(movement.heading_error(heading, p["heading"])) > config.LINE_ALIGNMENT_MAX_ANGLE_DEG:
                    raise RuntimeError("Line squaring exceeded the configured angle limit.")
                for i, sensor in enumerate(sensors):
                    if confirmed[i]:
                        continue
                    value = sensor.read_intensity()
                    if value is None or not math.isfinite(value):
                        raise RuntimeError("Floor sensor reading unavailable.")
                    lowest[i] = value if lowest[i] is None else min(lowest[i], value)
                    armed[i] |= value > thresholds[i]
                    near_line = immediate or count_next or abs(p[key] - expected) <= config.LINE_SEARCH_MAX_CM
                    dark[i] = dark[i] + 1 if (
                        armed[i] and near_line and value <= thresholds[i]
                    ) else 0
                    confirmed[i] = dark[i] >= required[i]
                for i, motor in enumerate(motors):
                    speed = ORIGIN_LINE_CREEP_DPS if origin else (
                        ENTRANCE_LINE_DPS if self._approaching else config.MIN_DRIVE_SPEED_DPS
                    )
                    speed *= self.speed_scale * self.creep_speed_scale
                    if self._returning:
                        speed = (EXIT_RETURN_LINE_DPS * self.speed_scale
                                 if self.return_line_speed_dps is None else self.return_line_speed_dps)
                    if self.line_speed_override is not None:
                        speed = self.line_speed_override
                    if self.speed_slew_override is not None:
                        speed = min(speed, (time.monotonic() - creep_started) * self.speed_slew_override)
                    if count_next and (any(dark) or any(confirmed)
                                       or sign * (expected - p[key]) <= config.LINE_APPROACH_MARGIN_CM):
                        speed = min(speed, RETURN_TAPE_SQUARE_DPS * self.creep_speed_scale)
                    # Hold the first wheel on the tape while its reading is debounced.
                    hold = confirmed[i] or (count_next and dark[i] > 0)
                    motor.set_dps(0 if hold else speed)
                time.sleep(config.CONTROL_DT)
        finally:
            config.stop_motors()
        p = self.odom.update()
        p[key] = aligned_position
        self.odom.reset(x=p["x"], y=p["y"], heading=heading)

    def _go_to_point(self, point, *, on_line_aligned=None, return_count=None,
                     first_tape_backup_cm=0.0, planned_start=None):
        """One straight, axis-aligned leg; square on each crossed tape line."""
        p = self.odom.update()
        dx, dy = point[0] - p["x"], point[1] - p["y"]
        planned_delta = ((dx, dy) if planned_start is None else
                         tuple(end - start for start, end in zip(planned_start, point)))
        if planned_delta == (0, 0):
            return return_count
        axis = 0 if abs(planned_delta[0]) > abs(planned_delta[1]) else 1
        other = 1 - axis
        if abs(point[other] - p[("x", "y")[other]]) > config.MAP_POSITION_TOLERANCE_CM:
            raise RuntimeError("Recorded route is no longer aligned with the measured position.")
        delta = (dx, dy)[axis]
        if abs(delta) <= config.POSITION_TOLERANCE_CM:
            return return_count
        sign = 1 if planned_delta[axis] > 0 else -1
        if sign * delta < 0:
            raise RuntimeError("Robot is already beyond the planned return waypoint.")
        heading = ((0, 180), (90, 270))[axis][sign < 0]
        self._turn(heading)
        key = ("x", "y")[axis]
        start_sensor = self.odom.pose()[key] + sign * config.LIGHT_SENSOR_OFFSET
        end_sensor = point[axis] + sign * config.LIGHT_SENSOR_OFFSET
        tile = config.TILE_SIZE
        lines = [
            k * tile for k in range(-1, 9)
            if sign * (k * tile - start_sensor) > config.POSITION_TOLERANCE_CM
            and sign * (end_sensor - k * tile) >= 0
        ]
        lines.sort(reverse=sign < 0)
        if lines and return_count == 0 and first_tape_backup_cm > 0:
            print(f"Facing {heading}° along the route home. Backing {first_tape_backup_cm:g} cm before the first tape.", flush=True)
            self._drive(-first_tape_backup_cm)
        for line in lines:
            self._square_on_line(
                axis, line, heading, immediate=return_count == 0,
                count_next=return_count is not None and return_count > 0,
            )
            if return_count is not None:
                return_count += 1
                print(f"Return tape {return_count}: {key}={line / tile:g}.", flush=True)
            if on_line_aligned is not None:
                on_line_aligned()
                on_line_aligned = None
        if on_line_aligned is not None:
            raise RuntimeError("No entrance tape crossing was planned.")
        remaining = sign * (point[axis] - self.odom.pose()[key])
        if remaining < -config.MAP_POSITION_TOLERANCE_CM:
            raise RuntimeError("Overshot the target tile centre.")
        if remaining > config.POSITION_TOLERANCE_CM:
            self._drive(remaining)
        p = self.odom.update()
        if math.hypot(p["x"] - point[0], p["y"] - point[1]) > config.MAP_POSITION_TOLERANCE_CM:
            raise RuntimeError("Drive ended outside the configured position tolerance.")
        return return_count

    def start(self, deadline, *, odom=None, sensors=None, require_ultrasonic=True,
              on_entrance_aligned=None):
        self.deadline = deadline
        if require_ultrasonic and config.ULTRASONIC_MOUNT_ANGLE_DEG != 90:
            raise RuntimeError("This mapper requires the ultrasonic sensor facing left.")
        self._initialized = True  # close() must also stop partially initialized devices.
        self.sensors = config.initialize(phase="mapping")["sensors"] if sensors is None else sensors
        # Facing north, with both floor sensors just before the origin tape.
        self.odom = Odometer(x=0.0, y=0.0, heading=90.0) if odom is None else odom
        self._guard()
        self._approaching = True
        try:
            print("Creeping to the origin tape (y=0).", flush=True)
            self._square_on_line(1, 0.0, 90, origin=True)
            print("Squared on the origin tape.", flush=True)
            self._approach_from_origin(on_entrance_aligned=on_entrance_aligned)
        finally:
            self._approaching = False

    def _approach_from_origin(self, *, on_entrance_aligned=None):
        if self.auto_origin:
            print("Discovering from axle (0,0), north; all coordinates are relative to placement.", flush=True)
            # Reach the northeast tile centre from the origin intersection.
            # No layout is supplied. The bumper aborts an obstructed approach.
            half = config.TILE_SIZE / 2
            for point in ((0.0, half), (half, half)):
                self._go_to_point(point)
                self.approach_points.append(point)
            return
        normal_axis = 0 if self.entry[0] != self.outside[0] else 1
        parallel_axis = 1 - normal_axis
        if parallel_axis == 0:
            self._go_to_point((0.0, 0.0))
        outside_cm = tuple((v + 0.5) * config.TILE_SIZE for v in self.outside)
        corner = [0.0, 0.0]
        corner[parallel_axis] = outside_cm[parallel_axis]
        entry_cm = tuple((v + 0.5) * config.TILE_SIZE for v in self.entry)
        print("Phase 1: localized at origin tape; entrance %s -> %s." % (self.s1, self.s2), flush=True)
        # Like the existing approach, this assumes the outside apron route is
        # clear. The bumper stops immediately on any unexpected obstruction.
        for point in (tuple(corner), outside_cm, entry_cm):
            if point != self.approach_points[-1]:
                callback = on_entrance_aligned if point == entry_cm else None
                self._go_to_point(point, on_line_aligned=callback)
                self.approach_points.append(point)

    def face_into_street(self):
        """At the first street tile, face inward and return the commanded heading."""
        heading = side_to_heading(side_between(self.outside, self.entry))
        self._approaching = True
        try:
            self._turn(heading)
        finally:
            self._approaching = False
        return heading

    def scan(self, sides):
        todo = list(sides)
        result = {}
        began = time.monotonic()
        while todo:
            # Aim the LEFT-mounted sensor toward the requested world direction.
            current = self.odom.pose()["heading"]
            side = min(todo, key=lambda s: abs(movement.heading_error(
                side_to_heading(s) - 90, current)))
            self._turn((side_to_heading(side) - 90) % 360)
            values = []
            for _ in range(RANGE_SAMPLES):
                self._guard()
                value = self.sensors["ultrasonic"].read_cm()
                if value is None or not math.isfinite(value) or not 0 < value <= 255:
                    raise RuntimeError("Ultrasonic reading unavailable; edge remains unknown.")
                values.append(value)
                time.sleep(RANGE_SAMPLE_S)
            distance = statistics.median(values)
            result[side] = distance <= LEFT_WALL_MAX_CM
            print("Tile %s %s: %.1f cm -> %s" % (
                self.get_pose().tile_xy, side, distance, "wall" if result[side] else "open"
            ), flush=True)
            todo.remove(side)
        if sides:
            self.longest_scan_s = max(self.longest_scan_s, time.monotonic() - began)
        return result

    def move_to_neighbor(self, side):
        current = self.get_pose().tile_xy
        target = step_coord(*current, side)
        if not StreetGrid().in_bounds(*target):
            raise RuntimeError("Refusing to drive off the board.")
        began = time.monotonic()
        self._go_to_point(tuple((v + 0.5) * config.TILE_SIZE for v in target))
        self.longest_step_s = max(self.longest_step_s, time.monotonic() - began)
        return self.get_pose().tile_xy == target

    def _turn_seconds(self, angle):
        """Integrate the existing turn controller; correct with observed duration."""
        angle = abs(angle)
        gain = config.TURN_KP
        high, low = config.TURN_SPEED_DPS, config.MIN_TURN_SPEED_DPS
        factor = 2 * config.WHEEL_RADIUS_CM / config.TRACK_WIDTH_CM
        upper = min(angle, high / gain)
        lower = max(config.HEADING_TOLERANCE_DEG, low / gain)
        seconds = max(0, angle - high / gain) / (high * factor)
        if upper > lower:
            seconds += math.log(upper / lower) / (gain * factor)
        seconds += max(0, min(angle, low / gain) - config.HEADING_TOLERANCE_DEG) / (low * factor)
        return max(seconds, self.longest_quarter_turn_s * angle / 90)

    def estimate_work(self, path, scan_sides):
        # Account for actual route headings instead of charging a half-turn at
        # every tile. Observed slow moves increase the estimate during the run.
        heading = self.pose_cm()["heading"]
        estimate = 0.0
        per_step = max(self.longest_step_s, _drive_seconds(config.TILE_SIZE)
                       + config.LINE_ALIGNMENT_TIMEOUT_S)
        if scan_sides:
            estimate += max(self.longest_scan_s, 4 * self._turn_seconds(90)
                            + RANGE_SAMPLES * RANGE_SAMPLE_S * len(scan_sides))
            # The scan may end facing away from the next move.
            estimate += self._turn_seconds(180)
        for side in path:
            target = side_to_heading(side)
            estimate += self._turn_seconds(movement.heading_error(target, heading)) + per_step
            heading = target
        points = list(reversed(self.approach_points))
        for a, b in zip(points, points[1:]):
            distance = math.dist(a, b)
            target = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
            line_count = math.ceil(distance / config.TILE_SIZE)
            estimate += (_drive_seconds(distance)
                         + line_count * config.LINE_ALIGNMENT_TIMEOUT_S
                         + self._turn_seconds(movement.heading_error(target, heading)))
            heading = target
        estimate += self._turn_seconds(movement.heading_error(90, heading))
        return estimate

    def finish(self):
        for point in list(reversed(self.approach_points))[1:]:
            self._go_to_point(point)
        self._finish_at_origin()

    def return_direct_to_origin(self, *, exit_turn):
        """Orient with the return tape, arc west, and follow grid legs home."""
        self._returning = True
        original_speed_scale = self.speed_scale
        original_creep_scale = self.creep_speed_scale
        self.speed_scale *= MAPPING_RETURN_SPEED_SCALE
        self.creep_speed_scale *= MAPPING_RETURN_SPEED_SCALE
        try:
            pose = self.odom.update()
            if heading_to_side(pose["heading"]) == "S" and pose["x"] > 0:
                self._back_up_to_return_tape()
                tile = config.TILE_SIZE
                exit_column = math.floor(self.odom.pose()["x"] / tile)
                exit_turn(180.0, self._guard)
                self._turn(180.0)
                if EXIT_RIGHT_POST_TURN_BACKUP_CM > 0:
                    print(f"Backing straight {EXIT_RIGHT_POST_TURN_BACKUP_CM:g} cm after the exit right turn.", flush=True)
                    movement.drive_distance(
                        -EXIT_RIGHT_POST_TURN_BACKUP_CM,
                        self.odom,
                        speed_dps=EXIT_RIGHT_POST_TURN_BACKUP_DPS * self.speed_scale,
                        ramp_dps_per_cm=EXIT_RIGHT_POST_TURN_BACKUP_RAMP_DPS_PER_CM * self.speed_scale,
                        heading_reference_deg=180.0,
                        timeout=max(config.CONTROL_DT, self.deadline - time.monotonic()),
                        stop_when=self._guard,
                    )
                print(f"Moving forward to find the first return tape (x={exit_column}).", flush=True)
                self._square_on_line(0, exit_column * tile, 180.0, immediate=True)
                for remaining in range(exit_column - 1, -1, -1):
                    self._square_on_line(0, remaining * tile, 180.0, count_next=True)
                    print(f"Counted return tape x={remaining}; {remaining} left.", flush=True)
                pose = self.odom.update()
            # The forward arc changes the row, so straighten and head west
            # along the new row before closing any remaining north/south gap.
            self._go_to_point((0.0, pose["y"]))
            self._go_to_point((0.0, 0.0))
            self._finish_at_origin()
            print(f"Backing straight {ORIGIN_FINAL_BACKUP_CM:g} cm from the origin.", flush=True)
            movement.drive_distance(
                -ORIGIN_FINAL_BACKUP_CM,
                self.odom,
                speed_dps=ORIGIN_LINE_CREEP_DPS * self.speed_scale,
                heading_reference_deg=90.0,
                timeout=max(config.CONTROL_DT, self.deadline - time.monotonic()),
                stop_when=self._guard,
            )
            self._guard()
        finally:
            self._returning = False
            self.speed_scale = original_speed_scale
            self.creep_speed_scale = original_creep_scale

    def _back_up_to_return_tape(self):
        """Reverse north while facing south and square on the first tape crossing."""
        heading = 270.0
        backup_speed = EXIT_RETURN_TAPE_BACKUP_DPS * self.speed_scale
        start = self.odom.update()
        deadline = min(self.deadline, time.monotonic() + EXIT_RETURN_TAPE_TIMEOUT_S)
        motors = config.get_left_motor(), config.get_right_motor()
        sensors = self.sensors["left_line"], self.sensors["right_line"]
        thresholds = config.LEFT_LINE_THRESHOLD, config.RIGHT_LINE_THRESHOLD
        required = config.LINE_DARK_READINGS, RIGHT_LINE_DARK_READINGS
        armed, dark, confirmed = [False, False], [0, 0], [False, False]
        print("Backing up to find the return tape.", flush=True)
        try:
            while not all(confirmed):
                pose = self.odom.update()
                self._guard()
                if (time.monotonic() >= deadline or
                        math.hypot(pose["x"] - start["x"], pose["y"] - start["y"]) >= EXIT_RETURN_TAPE_BACKUP_MAX_CM):
                    raise RuntimeError("Both sensors did not confirm the return tape within the backup limit.")
                for i, sensor in enumerate(sensors):
                    if confirmed[i]:
                        continue
                    value = sensor.read_intensity()
                    if value is None or not math.isfinite(value):
                        raise RuntimeError("Floor sensor reading unavailable during return backup.")
                    armed[i] |= value > thresholds[i]
                    dark[i] = dark[i] + 1 if armed[i] and value <= thresholds[i] else 0
                    confirmed[i] = dark[i] >= required[i]
                correction = 0.0
                if not any(confirmed):
                    error = movement.heading_error(heading, pose["heading"])
                    limit = backup_speed * 0.4
                    correction = max(-limit, min(limit, error * config.HEADING_HOLD_KP))
                for i, adjustment in enumerate((-correction, correction)):
                    motors[i].set_dps(0 if confirmed[i] else -backup_speed + adjustment)
                if not all(confirmed):
                    time.sleep(config.CONTROL_DT)
        finally:
            config.stop_motors()
        pose = self.odom.update()
        self.odom.reset(x=pose["x"], y=EXIT_RETURN_TAPE_Y_CM + config.LIGHT_SENSOR_OFFSET, heading=heading)
        print("Squared on return tape. Starting forward right arc.", flush=True)

    def return_via_waypoints(self, waypoints, *, inward_heading, first_tape_backup_cm=0.0):
        """Use the return speed and tape alignment on a planned route home."""
        self._returning = True
        try:
            center, *route = waypoints
            pose = self.odom.update()
            # Clear the edge before correcting lateral drift from the jog.
            inward_axis = 0 if inward_heading in (0, 180) else 1
            rejoin = [pose["x"], pose["y"]]
            rejoin[inward_axis] = center[inward_axis]
            self._go_to_point(rejoin)
            count = 0
            for start, point in zip((center, *route), route):
                count = self._go_to_point(
                    point, return_count=count, first_tape_backup_cm=first_tape_backup_cm,
                    planned_start=start,
                )
            self._finish_at_origin(announce=False)
        finally:
            self._returning = False

    def _finish_at_origin(self, *, announce=True):
        self._turn(90.0)
        self._guard()
        config.stop_motors()
        p = self.pose_cm()
        if math.hypot(p["x"], p["y"]) > config.MAP_POSITION_TOLERANCE_CM:
            raise RuntimeError("Return did not reach the origin.")
        if announce:
            print("At origin. Phase 1 stopped; no collection will start automatically.", flush=True)

    def close(self):
        if self._initialized:
            config.stop_motors()
