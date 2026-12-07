"""Map-guided, intake-on collection prototype with grid tape and left sonar."""
from __future__ import annotations

import json
import math
import time
from collections import deque
from pathlib import Path

from final_project import config, movement
from final_project.intake import Intake
from final_project.mapping.grid import StreetGrid
from final_project.mapping.left_sonar import LeftSonarBackend, RIGHT_LINE_DARK_READINGS
from final_project.mapping.phase_one import entrance_cells
from final_project.mapping.results import RESULT_PATH
from final_project.odometer import Odometer
from final_project.outtake import Outtake

COLLECTION_LIMIT_S = 120.0
COLLECTION_SPEED_DPS = 225.0
COLLECTION_MIN_SPEED_DPS = 105.0
COLLECTION_LINE_CREEP_DPS = 155.0
COLLECTION_APPROACH_RETURN_SPEED_SCALE = 1.5
COLLECTION_SHARED_CREEP_SPEED_SCALE = 1.2
COLLECTION_EXIT_TO_DROPOFF_SPEED_SCALE = 2.0
COLLECTION_EXIT_TO_DROPOFF_LINE_DPS = 290.0
COLLECTION_EXIT_TO_DROPOFF_RAMP_DPS_PER_CM = 38.0
COLLECTION_EXIT_TO_DROPOFF_SLEW_DPS_PER_S = 540.0
COLLECTION_RETURN_LINE_CREEP_DPS = 360.0
COLLECTION_LINE_CREEP_WINDOW_CM = 5.0
COLLECTION_LINE_TIMEOUT_S = 16.0
COLLECTION_STRAIGHT_HEADING_KP = 4.0
COLLECTION_LEFT_TURN_RADIUS_CM = 12.0
COLLECTION_RIGHT_TURN_RADIUS_CM = 12.0
COLLECTION_TURN_BACKUP_CM = 8.0
COLLECTION_TURN_BACKUP_DPS = 213.75
COLLECTION_TURN_OUTER_DPS = 165.0
COLLECTION_TURN_TOLERANCE_DEG = 2.0
COLLECTION_TURN_STALL_S = 2.0
COLLECTION_MAX_CORRECTION_DPS = 60.0
COLLECTION_WALL_TARGET_CM = 8.0
COLLECTION_WALL_DEADBAND_CM = 1.0
COLLECTION_WALL_MAX_RANGE_CM = 18.0
COLLECTION_WALL_KP = 3.0
COLLECTION_WALL_MAX_CORRECTION_DPS = 22.0
COLLECTION_WALL_SAMPLE_INTERVAL_S = 0.1
COLLECTION_DROPOFF_PIVOT_DPS = 450.0
COLLECTION_DROPOFF_BACKUP_DPS = 157.5
COLLECTION_DROPOFF_BACKUP_CM = 13.0
COLLECTION_DISCHARGE_JOG_CM = 2.0
COLLECTION_RETURN_TAPE_BACKUP_CM = 3.0
COLLECTION_DISCHARGE_JOG_DPS = 220.0  # Step directly between forward and reverse.


def _finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def load_collection_path(path: Path, s1, s2):
    """Build a route through the mapped cell centers to the exit edge."""
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise RuntimeError(f"Cannot read the saved map at {path}: {exc}") from exc

    if data.get("mode") != "hardware" or data.get("scenario") != "continuous-traversal":
        raise RuntimeError("Collection needs a hardware traversal trace from map_street.py --traverse.")
    if data.get("s1") != list(s1) or data.get("s2") != list(s2):
        raise RuntimeError("The saved map uses different s1/s2 entrance points.")

    _outside, entry = entrance_cells(tuple(s1), tuple(s2))
    if data.get("entry_cell") != list(entry):
        raise RuntimeError("The saved map entry does not match the supplied entrance.")

    raw_path = data.get("odometry_path")
    if not isinstance(raw_path, list) or len(raw_path) < 2:
        raise RuntimeError("The saved map has no usable street path.")
    cells = []
    for point in raw_path:
        if not isinstance(point, dict) or not _finite(point.get("x")) or not _finite(point.get("y")):
            raise RuntimeError("The saved map contains an invalid path point.")
        cell = tuple(math.floor(point[axis] + 0.5) for axis in ("x", "y"))
        if cells and cell == cells[-1]:
            continue
        if cell in cells:
            # A mapping backup can briefly retrace the previous cell.
            del cells[cells.index(cell) + 1:]
        else:
            cells.append(cell)
    if not cells or cells[0] != entry or len(cells) < 2:
        raise RuntimeError("The saved cell route must start at the supplied entrance and contain two or more cells.")
    if any(abs(b[0] - a[0]) + abs(b[1] - a[1]) != 1 for a, b in zip(cells, cells[1:])):
        raise RuntimeError("The saved cell route skips a tile. Run mapping again before collecting.")

    tile = config.TILE_SIZE
    route = [((x + 0.5) * tile, (y + 0.5) * tile) for x, y in cells]
    end_x, end_y = route[-1]
    prev_x, prev_y = route[-2]
    exit_point = (end_x + (end_x - prev_x) / 2, end_y + (end_y - prev_y) / 2)
    edge = data.get("exit_points")
    if isinstance(edge, dict):
        e1, e2 = edge.get("e1"), edge.get("e2")
        if all(isinstance(p, (list, tuple)) and len(p) == 2 and all(map(_finite, p)) for p in (e1, e2)):
            dx, dy = e2[0] - e1[0], e2[1] - e1[1]
            midpoint = ((e1[0] + e2[0]) * tile / 2, (e1[1] + e2[1]) * tile / 2)
            expected = (end_x - dy * tile / 2, end_y + dx * tile / 2)
            if abs(dx) + abs(dy) == 1 and math.dist(midpoint, expected) < 0.01:
                exit_point = midpoint
    route.append(exit_point)
    return route


class MapPathFollower:
    """Advance one mapped boundary at a time, using tape to confirm progress."""

    def __init__(self, path_cm, odom, deadline, *, sensors):
        self.path = path_cm
        self.odom = odom
        self.deadline = deadline
        self.ultrasonic = sensors.get("ultrasonic")
        self.line_sensors = sensors["left_line"], sensors["right_line"]
        self.wall_samples = deque(maxlen=3)
        self.next_wall_sample = 0.0

    def _check_deadline(self):
        if time.monotonic() >= self.deadline:
            raise TimeoutError("Collection exceeded its time limit.")

    def _turn_corner(self, incoming, outgoing, radius):
        self.wall_samples.clear()
        left, right = config.get_left_motor(), config.get_right_motor()
        left.stop()
        right.stop()
        print(f"Collection corner: {incoming:g}° to {outgoing:g}°, radius {radius:g} cm.", flush=True)
        direction = 1 if movement.heading_error(outgoing, incoming) > 0 else -1
        half_track = config.TRACK_WIDTH_CM / 2
        outer = COLLECTION_TURN_OUTER_DPS
        inner = outer * (radius - half_track) / (radius + half_track)
        speeds = (inner, outer) if direction > 0 else (outer, inner)
        best_remaining, last_progress = math.inf, time.monotonic()
        try:
            while True:
                self._check_deadline()
                remaining = direction * movement.heading_error(outgoing, self.odom.update()["heading"])
                if remaining <= COLLECTION_TURN_TOLERANCE_DEG:
                    break
                now = time.monotonic()
                if remaining < best_remaining - 0.5:
                    best_remaining, last_progress = remaining, now
                elif now - last_progress >= COLLECTION_TURN_STALL_S:
                    raise RuntimeError("Collection corner stopped making heading progress.")
                left.set_dps(speeds[0])
                right.set_dps(speeds[1])
                time.sleep(config.CONTROL_DT)
        finally:
            left.stop()
            right.stop()

        if COLLECTION_TURN_BACKUP_CM > 0:
            movement.drive_distance(
                -COLLECTION_TURN_BACKUP_CM, self.odom,
                speed_dps=COLLECTION_TURN_BACKUP_DPS,
                heading_reference_deg=outgoing,
                timeout=max(config.CONTROL_DT, self.deadline - time.monotonic()),
                stop_when=self._check_deadline,
            )
        self._check_deadline()

    def _wall_correction(self):
        # Same proportional steering sign and opening behavior as traversal.
        if self.ultrasonic is None:
            return 0.0
        now = time.monotonic()
        if now >= self.next_wall_sample:
            self.next_wall_sample = now + COLLECTION_WALL_SAMPLE_INTERVAL_S
            distance = self.ultrasonic.read_cm()
            if not _finite(distance) or not 0 < distance <= COLLECTION_WALL_MAX_RANGE_CM:
                self.wall_samples.clear()
            else:
                self.wall_samples.append(distance)
        if len(self.wall_samples) < self.wall_samples.maxlen:
            return 0.0
        clearance = sorted(self.wall_samples)[1]
        error = clearance - COLLECTION_WALL_TARGET_CM
        outside_band = max(0.0, abs(error) - COLLECTION_WALL_DEADBAND_CM)
        correction = COLLECTION_WALL_KP * math.copysign(outside_band, error)
        return max(-COLLECTION_WALL_MAX_CORRECTION_DPS,
                   min(COLLECTION_WALL_MAX_CORRECTION_DPS, correction))

    @staticmethod
    def _heading(start, end):
        return round(math.degrees(math.atan2(end[1] - start[1], end[0] - start[0])) / 90) * 90 % 360

    def _cross_line(self, line, heading, *, creep_only=False):
        axis = 0 if heading in (0, 180) else 1
        key = ("x", "y")[axis]
        sign = 1 if heading in (0, 90) else -1
        expected = line[axis] - sign * config.LIGHT_SENSOR_OFFSET
        window = min(config.LINE_SEARCH_MAX_CM, config.TILE_SIZE / 3)
        motors = config.get_left_motor(), config.get_right_motor()
        thresholds = config.LEFT_LINE_THRESHOLD, config.RIGHT_LINE_THRESHOLD
        required = config.LINE_DARK_READINGS, RIGHT_LINE_DARK_READINGS
        armed, dark, latched = [False, False], [0, 0], [False, False]
        until = min(self.deadline, time.monotonic() + COLLECTION_LINE_TIMEOUT_S)
        self.wall_samples.clear()
        print(f"Looking for tape {key}={line[axis] / config.TILE_SIZE:g}.", flush=True)
        try:
            while not all(latched):
                self._check_deadline()
                pose = self.odom.update()
                remaining = sign * (expected - pose[key])
                if remaining < -window or time.monotonic() >= until:
                    raise RuntimeError(f"Collection could not square on tape {key}={line[axis] / config.TILE_SIZE:g}.")
                for i, sensor in enumerate(self.line_sensors):
                    if latched[i]:
                        continue
                    value = sensor.read_intensity()
                    if not _finite(value):
                        raise RuntimeError("Collection floor sensor reading unavailable.")
                    armed[i] |= value > thresholds[i]
                    if armed[i] and value <= thresholds[i] and abs(remaining) <= window:
                        dark[i] += 1
                        latched[i] = dark[i] >= required[i]
                    else:
                        dark[i] = 0

                squaring = any(latched) or any(dark)
                creep = creep_only or squaring or remaining <= COLLECTION_LINE_CREEP_WINDOW_CM
                speed = COLLECTION_LINE_CREEP_DPS if creep else COLLECTION_SPEED_DPS
                steering = 0.0
                if not squaring:
                    heading_correction = COLLECTION_STRAIGHT_HEADING_KP * movement.heading_error(
                        heading, pose["heading"]
                    )
                    wall = 0.0 if creep_only else self._wall_correction()
                    steering = wall if heading_correction * wall < 0 else heading_correction + wall
                    limit = min(COLLECTION_MAX_CORRECTION_DPS, speed * 0.5)
                    steering = max(-limit, min(limit, steering))
                for i, motor in enumerate(motors):
                    motor.set_dps(0 if latched[i] else speed + (-steering if i == 0 else steering))
                if not all(latched):
                    time.sleep(config.CONTROL_DT)
        finally:
            for motor in motors:
                motor.stop()
        pose = self.odom.update()
        pose[key] = expected
        self.odom.reset(x=pose["x"], y=pose["y"], heading=heading)

    def run(self, heading):
        legs = list(zip(self.path, self.path[1:]))
        headings = [self._heading(a, b) for a, b in legs]
        corners = {}
        for index, outgoing in enumerate(headings):
            incoming = heading if index == 0 else headings[index - 1]
            turn = movement.heading_error(outgoing, incoming)
            if abs(turn) < 1:
                continue
            if abs(turn) != 90:
                raise RuntimeError("Collection route requires a turn other than 90 degrees.")
            radius = COLLECTION_LEFT_TURN_RADIUS_CM if turn > 0 else COLLECTION_RIGHT_TURN_RADIUS_CM
            if not config.TRACK_WIDTH_CM / 2 < radius <= config.TILE_SIZE / 2:
                raise RuntimeError("Collection turn radius must be between half the track width and half a tile.")
            corners[index] = incoming, radius

        for index, ((start, end), outgoing) in enumerate(zip(legs, headings)):
            if index in corners:
                incoming, radius = corners[index]
                axis = 0 if incoming in (0, 180) else 1
                sign = 1 if incoming in (0, 90) else -1
                key = ("x", "y")[axis]
                # Start the arc one radius before the corner center so it
                # finishes on the outgoing centerline.
                advance = sign * (start[axis] - self.odom.update()[key]) - radius
                if abs(advance) > config.POSITION_TOLERANCE_CM:
                    movement.drive_distance(
                        advance, self.odom, speed_dps=COLLECTION_LINE_CREEP_DPS,
                        heading_reference_deg=incoming,
                        timeout=max(config.CONTROL_DT, self.deadline - time.monotonic()),
                        stop_when=self._check_deadline,
                    )
                self._turn_corner(incoming, outgoing, radius)
            # Cell centers define a shared edge. The final waypoint already
            # is the exit edge rather than another cell center.
            line = end if index == len(legs) - 1 else tuple((a + b) / 2 for a, b in zip(start, end))
            self._cross_line(line, outgoing, creep_only=index in corners)
            print(f"Collection tape crossing {index + 1}/{len(legs)} confirmed.", flush=True)
        return headings[-1]


def _on_perimeter(grid, cell):
    x, y = cell
    return x in (grid.min_x, grid.max_x) or y in (grid.min_y, grid.max_y)


def _perimeter_path(grid, start, goals, street):
    queue = deque([(start, [start])])
    seen = {start}
    while queue:
        cell, path = queue.popleft()
        if cell in goals:
            return path
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            neighbor = cell[0] + dx, cell[1] + dy
            if (neighbor not in seen and neighbor not in street and grid.in_bounds(*neighbor)
                    and _on_perimeter(grid, neighbor)):
                seen.add(neighbor)
                queue.append((neighbor, path + [neighbor]))
    return None


def plan_dropoff(route, d1, d2):
    """Reach the perimeter along the exit direction, then follow its open tiles."""
    grid = StreetGrid()
    tile = config.TILE_SIZE
    dx, dy = d2[0] - d1[0], d2[1] - d1[1]
    if abs(dx) + abs(dy) != 1:
        raise ValueError("d1 and d2 must be adjacent grid vertices.")
    outward = dy, -dx
    midpoint = ((d1[0] + d2[0]) / 2, (d1[1] + d2[1]) / 2)
    inside = tuple(math.floor(p - h / 2) for p, h in zip(midpoint, outward))
    outside = tuple(math.floor(p + h / 2) for p, h in zip(midpoint, outward))
    if not grid.in_bounds(*inside) or grid.in_bounds(*outside):
        raise ValueError("d1 and d2 must define a table edge, ordered rear left then rear right.")

    street = {tuple(math.floor(v / tile) for v in point) for point in route[:-1]}
    exit_center, exit_edge = route[-2:]
    step = tuple(round(2 * (edge - center) / tile) for center, edge in zip(exit_center, exit_edge))
    last_cell = tuple(math.floor(v / tile) for v in exit_center)
    cell = tuple(a + b for a, b in zip(last_cell, step))
    access = []
    while grid.in_bounds(*cell) and cell not in street:
        access.append(cell)
        if _on_perimeter(grid, cell):
            break
        cell = tuple(a + b for a, b in zip(cell, step))
    if not access or not _on_perimeter(grid, access[-1]):
        raise RuntimeError("No inboard route from the street exit to the table perimeter.")

    dropoff = _perimeter_path(grid, access[-1], {inside}, street)
    if dropoff is None:
        raise RuntimeError("No perimeter route to the drop-off. The mapped street blocks access.")
    origin_cells = {(-1, -1), (-1, 0), (0, -1)} - street
    home = _perimeter_path(grid, inside, origin_cells, street)
    if home is None:
        raise RuntimeError("No perimeter route from the drop-off to the origin.")
    drive_out = [tuple((v + 0.5) * tile for v in p) for p in access[:-1] + dropoff]
    drive_home = [tuple((v + 0.5) * tile for v in p) for p in home]
    drive_home.extend(((0.0, drive_home[-1][1]), (0.0, 0.0)))
    heading = math.degrees(math.atan2(outward[1], outward[0])) % 360
    return drive_out, heading, drive_home


def _straight_run_endpoints(path):
    """Keep the corners and final stop, skipping centers on straight runs."""
    for start, point, end in zip(path, path[1:], path[2:]):
        incoming = tuple(b - a for a, b in zip(start, point))
        outgoing = tuple(b - a for a, b in zip(point, end))
        if (not math.isclose(incoming[0], outgoing[0], abs_tol=1e-6)
                or not math.isclose(incoming[1], outgoing[1], abs_tol=1e-6)):
            yield point
    if len(path) > 1:
        yield path[-1]


def discharge_with_jog(odom, deadline=None):
    """Jog forward first, then reverse to the backed-up discharge position."""
    start = odom.update()
    heading = math.radians(start["heading"])
    ux, uy = math.cos(heading), math.sin(heading)
    left, right = config.get_left_motor(), config.get_right_motor()
    direction = 1

    def jog():
        nonlocal direction
        pose = odom.update()
        distance = (pose["x"] - start["x"]) * ux + (pose["y"] - start["y"]) * uy
        if direction > 0 and distance >= COLLECTION_DISCHARGE_JOG_CM:
            direction = -1
        elif direction < 0 and distance <= 0:
            direction = 1
        speed = direction * COLLECTION_DISCHARGE_JOG_DPS
        left.set_dps(speed)
        right.set_dps(speed)

    try:
        Outtake().discharge(
            config.OUTTAKE_DISCHARGE_TURNS, speed_dps=config.OUTTAKE_SPEED_DPS,
            timeout_s=None if deadline is None else deadline - time.monotonic(), on_spin=jog,
        )
    finally:
        config.stop_motors()


def run_collection(s1, s2, d1, d2, *, map_path=RESULT_PATH, time_limit_s=COLLECTION_LIMIT_S):
    """Navigate to the entrance, then follow the saved route until stopped or it ends."""
    outside, entry = entrance_cells(tuple(s1), tuple(s2))
    route = load_collection_path(map_path, s1, s2)
    dropoff_path, dropoff_heading, home_path = plan_dropoff(route, d1, d2)
    started = time.monotonic()
    deadline = started + time_limit_s
    initialized = False
    approach = LeftSonarBackend(
        s1, s2, speed_scale=COLLECTION_APPROACH_RETURN_SPEED_SCALE,
        return_line_speed_dps=COLLECTION_RETURN_LINE_CREEP_DPS,
        creep_speed_scale=COLLECTION_SHARED_CREEP_SPEED_SCALE,
    )
    intake = Intake()
    try:
        devices = config.initialize(phase="collection")
        initialized = True
        odom = Odometer(x=0.0, y=0.0, heading=90.0)
        last_telemetry = [0.0]

        def publish_pose(pose, _left_deg, _right_deg):
            now = time.monotonic()
            if now - last_telemetry[0] >= 0.25:
                print("@robot " + json.dumps({"pose": pose}, separators=(",", ":")), flush=True)
                last_telemetry[0] = now

        odom.set_update_observer(publish_pose)
        print(f"Collection map loaded: {len(route)} path points, entrance {outside} -> {entry}.", flush=True)
        print("Navigating from (0,0) to the entrance using the line-sensor approach.", flush=True)
        def start_intake_at_tape():
            print(f"Squared on entrance tape; starting intake at {abs(config.INTAKE_POWER):g}%.", flush=True)
            intake.start()

        approach.start(
            deadline, odom=odom, sensors=devices["sensors"], require_ultrasonic=False,
            on_entrance_aligned=start_intake_at_tape,
        )
        heading = approach.face_into_street()
        pose = odom.update()
        start_error = math.dist((pose["x"], pose["y"]), route[0])
        if start_error > config.MAP_POSITION_TOLERANCE_CM:
            raise RuntimeError(
                f"At the entrance, but odometry is {start_error:.1f} cm from the map start. Stopped."
            )
        odom.reset(x=pose["x"], y=pose["y"], heading=heading)
        exit_heading = MapPathFollower(route, odom, deadline, sensors=devices["sensors"]).run(heading)
        print("Driving straight half a tile past the mapped exit.", flush=True)
        movement.drive_distance(
            config.TILE_SIZE / 2 + config.LIGHT_SENSOR_OFFSET,
            odom,
            speed_dps=COLLECTION_MIN_SPEED_DPS * COLLECTION_EXIT_TO_DROPOFF_SPEED_SCALE,
            heading_reference_deg=exit_heading,
            ramp_dps_per_cm=COLLECTION_EXIT_TO_DROPOFF_RAMP_DPS_PER_CM,
            speed_slew_dps_per_s=COLLECTION_EXIT_TO_DROPOFF_SLEW_DPS_PER_S,
            timeout=max(config.CONTROL_DT, deadline - time.monotonic()),
        )
        intake.stop()
        print(f"Navigating to drop-off {tuple(d1)}–{tuple(d2)}.", flush=True)
        approach.speed_scale *= COLLECTION_EXIT_TO_DROPOFF_SPEED_SCALE
        approach.drive_ramp_override = COLLECTION_EXIT_TO_DROPOFF_RAMP_DPS_PER_CM
        approach.speed_slew_override = COLLECTION_EXIT_TO_DROPOFF_SLEW_DPS_PER_S
        approach.line_speed_override = COLLECTION_EXIT_TO_DROPOFF_LINE_DPS
        try:
            for point in _straight_run_endpoints(dropoff_path):
                approach._go_to_point(point)
        finally:
            approach.speed_scale = COLLECTION_APPROACH_RETURN_SPEED_SCALE
            approach.drive_ramp_override = None
            approach.speed_slew_override = None
            approach.line_speed_override = None
        rear_aligned_heading = (dropoff_heading + 180.0) % 360.0
        pivot_angle = movement.heading_error(rear_aligned_heading, odom.update()["heading"])
        if abs(pivot_angle) > config.HEADING_TOLERANCE_DEG:
            print(f"Pivoting {pivot_angle:+.1f}° to face the rear toward the drop-off edge.", flush=True)
            movement.pivot_turn(
                pivot_angle, odom, speed_dps=COLLECTION_DROPOFF_PIVOT_DPS,
                timeout=max(config.CONTROL_DT, deadline - time.monotonic()),
            )
        if COLLECTION_DROPOFF_BACKUP_CM > 0:
            print(f"Backing {COLLECTION_DROPOFF_BACKUP_CM:g} cm toward the drop-off edge.", flush=True)
            movement.drive_distance(
                -COLLECTION_DROPOFF_BACKUP_CM, odom,
                speed_dps=COLLECTION_DROPOFF_BACKUP_DPS,
                heading_reference_deg=odom.update()["heading"],
                timeout=max(config.CONTROL_DT, deadline - time.monotonic()),
            )
        print(f"Drop-off pivot complete. Discharging for {config.OUTTAKE_DISCHARGE_TURNS} turns.", flush=True)
        discharge_with_jog(odom, deadline)
        print("Discharge complete. Returning to (0,0).", flush=True)
        approach.return_via_waypoints(
            home_path, inward_heading=rear_aligned_heading,
            first_tape_backup_cm=COLLECTION_RETURN_TAPE_BACKUP_CM,
        )
        print("Collection complete at the origin.", flush=True)
        return 0
    finally:
        intake.stop()
        if initialized:
            config.stop_motors()
        approach.close()

