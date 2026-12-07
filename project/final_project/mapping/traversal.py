"""Continuous reactive traversal using live ranges, contacts and wheel odometry."""
import math
import time
from final_project import config, movement
from final_project.odometer import Odometer
from final_project.mapping.left_sonar import LeftSonarBackend, MAPPING_RETURN_SPEED_SCALE
from final_project.mapping.grid import heading_to_side, side_to_heading
from final_project.mapping.trajectory import TRAJECTORY_PATH, TrajectoryRecorder, save_trajectory
from final_project.mapping.contact_motion import (
    ContactNavigator, ContactMappingRun, SideClearanceStop, FrontContact,
    SIDE_BUFFER_CM, BACKUP_MIN_CM, TURN_TOLERANCE_DEG,
    PHASE_LIMIT_S, OPEN_RAY_CM, RANGE_SAMPLES, FORWARD_DPS,
)

# Inherited from the original map_street.py wall follower. These are starting
# control settings, not a validated clearance guarantee for this chassis.
WALL_STEERING_KP = 8.0
WALL_STEERING_MAX_DPS = 48.0
WALL_STEERING_DEADBAND_CM = 0.4  # Inherited original wall-follower resolution.
WALL_TARGET_CM = SIDE_BUFFER_CM + WALL_STEERING_DEADBAND_CM / 2
CLOSE_WALL_IMMEDIATE_MARGIN_CM = 1.0  # React to one valid reading this far inside the buffer.
CORNER_TURN_DEG = 90.0
CORNER_BACKUP_CM = 15.0
CORNER_BACKUP_DPS = 220.0
CORNER_BACKUP_RAMP_DPS_PER_CM = 24.0
CORNER_RADIUS_CM = 18.0  # Radius at the axle midpoint.
LEFT_CORNER_BACKUP_CM = 15.0
LEFT_CORNER_BACKUP_DPS = 200.0
LEFT_CORNER_BACKUP_RAMP_DPS_PER_CM = 22.0
LEFT_CORNER_RADIUS_CM = 20.0  # Tune independently from the right corner.
CORNER_OUTER_DPS = 180.0
STREET_PIVOT_DPS = 90.0
EXIT_RIGHT_TURN_RADIUS_CM = 16.0  # Axle-midpoint radius for the return arc.
ARC_STALL_TIMEOUT_S = 2.0
POST_TURN_BACKUP_CM = 6.0  # Set to 0 to skip the post-arc reverse.
POST_TURN_BACKUP_DPS = 220.0
POST_TURN_BACKUP_RAMP_DPS_PER_CM = 70.0
END_NO_WALL_SECONDS = 3.5  # Continuous clear readings with no front bumper contact.
END_OPEN_RANGE_CM = 30.48  # Left readings at or above this distance count as clear.
TAPE_HEADING_TOLERANCE_DEG = 12.0
TRAVERSAL_TAPE_PAIR_WINDOW_CM = 3.0
MAP_HEADING_BIAS_DEG = 1.0  # Positive rotates the drawn path counterclockwise about the entrance.


class TraversalNavigator(ContactNavigator):
    def __init__(self, *args, corner_turn_deg=CORNER_TURN_DEG, **kwargs):
        super().__init__(*args, **kwargs)
        self.corner_turn_deg = corner_turn_deg
        self.turn_speed_dps = STREET_PIVOT_DPS
        self.correcting = False
        self.correction_start = None
        self.correction_initial_range = None
        self.open_start = None
        self.open_started_at = None
        self.timed_exit_enabled = False
        self.reverse_available = 0.
        self.attempt_turns = None
        self.wall_follow_state = "acquiring"
        self.wall_visible = False
        self.wall_history = []
        self.wall_stable = []
        self.wall_travel = 0.
        self.last_wall_frame = -math.inf
        self.wall_derivative = 0.
        self.post_turn_heading = None
        self.forward_grid_heading = None
        self.tape_armed = False
        self.tape_hits = [None, None]

    def _sample_left(self):
        last_sample = self.last_sample
        super()._sample_left()
        if self.phase == "forward" and self.forward_grid_heading is not None and last_sample != self.last_sample:
            self._correct_pose_on_tape(self.trace[-1])

    def _correct_pose_on_tape(self, sample):
        readings = sample.get("left_line"), sample.get("right_line")
        if any(value is None for value in readings):
            self.tape_armed = False
            self.tape_hits = [None, None]
            return
        thresholds = config.LEFT_LINE_THRESHOLD, config.RIGHT_LINE_THRESHOLD
        dark = [value <= threshold for value, threshold in zip(readings, thresholds)]
        if not any(dark):
            self.tape_armed = True
            self.tape_hits = [None, None]
            return
        pose = self.odom.pose()
        heading = self.forward_grid_heading
        if not self.tape_armed or abs(movement.heading_error(heading, pose["heading"])) > TAPE_HEADING_TOLERANCE_DEG:
            return
        axis = "x" if heading in (0, 180) else "y"
        sign = 1 if heading in (0, 90) else -1
        sensor_position = pose[axis] + sign * config.LIGHT_SENSOR_OFFSET
        for index, on_tape in enumerate(dark):
            if on_tape and self.tape_hits[index] is None:
                self.tape_hits[index] = sensor_position
        if None in self.tape_hits:
            return
        self.tape_armed = False
        if abs(self.tape_hits[0] - self.tape_hits[1]) > TRAVERSAL_TAPE_PAIR_WINDOW_CM:
            return
        line = round(sensor_position / config.TILE_SIZE)
        correction = line * config.TILE_SIZE - sensor_position
        if abs(correction) > config.LINE_SEARCH_MAX_CM:
            return
        pose[axis] += correction
        self.odom.reset(**pose)
        self.event("traversal_tape_fix", axis=axis, line=line, correction_cm=round(correction, 2))

    def _opening_target(self, sensed_heading, incoming_heading):
        delta = movement.heading_error(sensed_heading, incoming_heading)
        if abs(abs(delta) - 90.) <= TURN_TOLERANCE_DEG:
            # Left and right corners both change course by the requested angle.
            # Keep the true sensor ray and measured odometry; do not relabel 70 as 90.
            return (incoming_heading + math.copysign(self.corner_turn_deg, delta)) % 360
        return sensed_heading

    def _check_side_clearance(self):
        if self.phase not in ("forward", "backing_up"):
            # Eight centimetres is the forward wall-following target, not a
            # condition that a rotating sonar ray must satisfy. Still sample
            # range health and the bumper throughout every turn.
            if len(self.samples)==RANGE_SAMPLES:
                self.last_side_clearance_cm=self.left_cm=sorted(self.samples)[1]
            return
        if len(self.samples) != RANGE_SAMPLES:
            return
        self.last_side_clearance_cm = self.left_cm = sorted(self.samples)[1]
        close = all(value < SIDE_BUFFER_CM for value in self.samples)
        if close and not self.correcting:
            self.correcting = True
            self.correction_start = self.odom.pose()
            self.correction_initial_range = self.left_cm
            self.event("steering_away_from_left_wall", clearance_cm=self.left_cm,
                       target_cm=SIDE_BUFFER_CM)
        elif self.correcting and all(value >= SIDE_BUFFER_CM for value in self.samples):
            self.correcting = False
            self.event("side_clearance_restored", clearance_cm=self.left_cm)
    def _reset_wall_alignment(self):
        self.wall_follow_state = "acquiring"
        self.wall_visible = False
        self.wall_history = []
        self.wall_stable = []
        self.wall_travel = 0.
        self.last_wall_frame = -math.inf
        self.wall_derivative = 0.

    def _drive_reference(self, direction=1):
        if direction != 1:
            return self.heading
        if self.forward_grid_heading is not None:
            grid_heading = self.forward_grid_heading
            return lambda: (self.odom.pose()["heading"]
                            if self._close_wall_distance() is not None else grid_heading)
        # While aligning, let wall feedback determine the heading instead of
        # fighting it with the old 70-degree turn target. Once parallel, hold
        # the measured heading established by the wall.
        return lambda: (self.odom.pose()["heading"]
                        if (self._close_wall_distance() is not None
                            or self.wall_visible and self.wall_follow_state == "aligning")
                        else self.heading)

    def _close_wall_distance(self):
        if self.samples and self.samples[-1] <= SIDE_BUFFER_CM - CLOSE_WALL_IMMEDIATE_MARGIN_CM:
            return self.samples[-1]
        if self.left_cm is not None and len(self.samples) == RANGE_SAMPLES and self.left_cm < SIDE_BUFFER_CM:
            return self.left_cm
        return None

    def _update_wall_alignment(self):
        if self.last_wall_frame == self.last_sample:
            return
        self.last_wall_frame = self.last_sample
        wall = (len(self.samples) == RANGE_SAMPLES
                and all(0 < value < OPEN_RAY_CM for value in self.samples))
        p = self.odom.pose()
        if not wall:
            if self.wall_visible and self.wall_follow_state == "aligning":
                self.heading = p["heading"] % 360
            self.wall_visible = False
            self.wall_history = []
            self.wall_stable = []
            self.wall_derivative = 0.
            if self.wall_follow_state != "cruising":
                self.wall_follow_state = "acquiring"
            return
        self.wall_visible = True
        distance = self.left_cm
        in_band = SIDE_BUFFER_CM <= distance <= SIDE_BUFFER_CM + WALL_STEERING_DEADBAND_CM
        if self.wall_follow_state == "cruising" and in_band:
            return
        if self.wall_follow_state != "aligning":
            self.wall_follow_state = "aligning"
            self.wall_history = []
            self.wall_stable = []
            self.wall_travel = 0.
            self.event("aligning_with_left_wall", target_cm=WALL_TARGET_CM)
        if self.wall_history:
            last = self.wall_history[-1]["pose"]
            self.wall_travel += math.hypot(p["x"]-last["x"],p["y"]-last["y"])
        point = {"time":self.last_sample,"range":distance,"pose":p,"travel":self.wall_travel}
        self.wall_history.append(point)
        while len(self.wall_history) > RANGE_SAMPLES and (
            self.wall_travel-self.wall_history[1]["travel"] >= BACKUP_MIN_CM
        ):
            self.wall_history.pop(0)
        # Least-squares range trend damps approach to the wall. The existing
        # backup length supplies a spatial smoothing window, not a route.
        self.wall_derivative = 0.
        if len(self.wall_history) >= RANGE_SAMPLES:
            t0=self.wall_history[0]["time"]
            times=[v["time"]-t0 for v in self.wall_history]
            mean_t=sum(times)/len(times)
            mean_r=sum(v["range"] for v in self.wall_history)/len(times)
            denominator=sum((t-mean_t)**2 for t in times)
            if denominator > 0:
                self.wall_derivative=sum((t-mean_t)*(v["range"]-mean_r)
                                         for t,v in zip(times,self.wall_history))/denominator
        if not in_band:
            self.wall_stable = []
            return
        self.wall_stable.append(point)
        while len(self.wall_stable) > RANGE_SAMPLES and (
            self.wall_travel-self.wall_stable[1]["travel"] >= config.TRACK_WIDTH_CM
        ):
            self.wall_stable.pop(0)
        if len(self.wall_stable) < RANGE_SAMPLES:
            return
        span=self.wall_travel-self.wall_stable[0]["travel"]
        angles=[movement.heading_error(v["pose"]["heading"],p["heading"]) for v in self.wall_stable]
        if (span >= config.TRACK_WIDTH_CM
            and max(angles)-min(angles) <= config.MAP_HEADING_TOLERANCE_DEG):
            # This transition uses the robot's geometric baseline and existing
            # angular tolerance; physical parallelism still needs validation.
            self.heading=p["heading"] % 360
            self.wall_follow_state="cruising"
            self.wall_history=[]
            self.wall_stable=[]
            self.event("wall_buffer_established", clearance_cm=distance,
                       heading_deg=self.heading, observed_travel_cm=span)

    def _steering_bias(self, direction=1):
        self._sample_left()
        if direction < 0:
            return 0.  # Back straight; side ranges never steer reverse motion.
        self._check_side_clearance()
        close_distance = self._close_wall_distance()
        if self.left_cm is None or len(self.samples) != RANGE_SAMPLES:
            if close_distance is None:
                return 0.
        else:
            self._update_wall_alignment()
        if close_distance is not None:
            # Prioritize steering away over normal wall acquisition and damping.
            return max(-WALL_STEERING_MAX_DPS, WALL_STEERING_KP * (close_distance - WALL_TARGET_CM))
        if not self.wall_visible or self.wall_follow_state != "aligning":
            return 0.
        error=self.left_cm-WALL_TARGET_CM
        # Damping from the differential-drive small-angle model. This is a
        # starting controller setting, not a measured guarantee of stability.
        speed=FORWARD_DPS*math.pi*config.WHEEL_RADIUS_CM/180.
        yaw_per_dps=2*config.WHEEL_RADIUS_CM/config.TRACK_WIDTH_CM*math.pi/180.
        damping=2*math.sqrt(WALL_STEERING_KP/(speed*yaw_per_dps))
        bias=WALL_STEERING_KP*error+damping*self.wall_derivative
        return max(-WALL_STEERING_MAX_DPS,min(WALL_STEERING_MAX_DPS,bias))

    def drive_until_contact(self, **kwargs):
        self._straighten_after_corner()
        self.forward_grid_heading = (
            side_to_heading(heading_to_side(self.heading)) if self.timed_exit_enabled else None
        )
        self.tape_armed = False
        self.tape_hits = [None, None]
        self.open_start = None
        self.open_started_at = None
        self.correcting = False
        self.correction_start = None
        self._reset_wall_alignment()
        return super().drive_until_contact(**kwargs)

    def _straighten_after_corner(self):
        target = self.post_turn_heading
        self.post_turn_heading = None
        if target is None or POST_TURN_BACKUP_CM <= 0:
            return
        self.phase = "post_turn_backup"
        self.event("post_turn_backup", distance_cm=POST_TURN_BACKUP_CM, speed_dps=POST_TURN_BACKUP_DPS,
                   target_heading_deg=target)
        movement.drive_distance(
            -POST_TURN_BACKUP_CM, self.odom, speed_dps=POST_TURN_BACKUP_DPS,
            heading_reference_deg=target,
            ramp_dps_per_cm=POST_TURN_BACKUP_RAMP_DPS_PER_CM,
            timeout=max(config.CONTROL_DT, self.deadline - self.clock()),
            stop_when=self.guard,
        )
        self.heading = target
        self.event("post_turn_backup_complete", actual_heading_deg=self.odom.update()["heading"])

    def _extra_forward_stop(self, start):
        if self.timed_exit_enabled:
            return self._timed_exit_detected()
        if len(self.samples) != RANGE_SAMPLES:
            self.open_start = None
            return False
        if not all(value >= OPEN_RAY_CM for value in self.samples):
            self.open_start = None
            return False
        p = self.odom.pose()
        if self.open_start is None:
            self.open_start = p
        distance = math.hypot(p["x"] - self.open_start["x"], p["y"] - self.open_start["y"])
        if distance < config.TILE_SIZE:
            return False
        self.side_opening_found = True
        config.stop_motors()
        self.event("wide_opening_probe_due", open_distance_cm=distance)
        return True

    def _timed_exit_detected(self):
        # The forward drive handles bumper contact before this check. An
        # invalid reading clears the sample window and restarts the timer.
        if (not self.side_wall_seen or len(self.samples) != RANGE_SAMPLES
                or not all(value >= END_OPEN_RANGE_CM for value in self.samples)):
            self.open_started_at = None
            return False
        now = self.clock()
        if self.open_started_at is None:
            self.open_started_at = now
        if now - self.open_started_at < END_NO_WALL_SECONDS:
            return False
        self.side_opening_found = True
        config.stop_motors()
        self.event("street_end_detected", open_seconds=round(now - self.open_started_at, 2),
                   minimum_range_cm=END_OPEN_RANGE_CM)
        return True

    def back_up(self, known_forward_cm, *, heading_reference=None):
        """Retreat along the incoming leg, correcting toward a cardinal heading."""
        distance_cm = self._corner_backup_cm()
        speed_dps = LEFT_CORNER_BACKUP_DPS if self.contact_corner_direction() == "left" else CORNER_BACKUP_DPS
        self.phase = "backing_up"
        start = self.odom.update()
        # During turn recovery keep the known retreat heading. For an ordinary
        # bump use wheel odometry to align while backing away from the wall.
        measured_heading = start["heading"]
        reference = (side_to_heading(heading_to_side(measured_heading))
                     if heading_reference is None else heading_reference)
        self.heading = reference % 360
        self.correcting = False
        released_since = None
        released = False
        distance = 0.
        self.event("backing_up", distance_cm=distance_cm, speed_dps=speed_dps,
                   from_heading_deg=measured_heading, target_heading_deg=reference)

        def check():
            nonlocal released_since, released, distance
            pressed = self.guard(allow_contact=True)
            self._sample_left()  # Observe the side; do not steer or extend backup.
            now = self.clock()
            released_since = None if pressed else (now if released_since is None else released_since)
            released = (released_since is not None
                        and now-released_since >= config.TOUCH_MIN_PRESS_S)
            p = self.odom.pose()
            distance = math.hypot(p["x"]-start["x"],p["y"]-start["y"])
            return (distance >= distance_cm
                    or math.isclose(distance,distance_cm,abs_tol=1e-9))

        movement.drive_distance(
            -(distance_cm+config.POSITION_TOLERANCE_CM), self.odom,
            speed_dps=speed_dps,
            ramp_dps_per_cm=(LEFT_CORNER_BACKUP_RAMP_DPS_PER_CM
                             if self.contact_corner_direction() == "left"
                             else CORNER_BACKUP_RAMP_DPS_PER_CM),
            timeout=max(config.CONTROL_DT,self.deadline-self.clock()),
            heading_reference_deg=reference, stop_when=check,
        )
        config.stop_motors()
        check()
        self.reverse_available = max(0.,known_forward_cm-distance)
        if not released:
            raise RuntimeError("Front bumper stayed pressed after the backup.")
        self.heading = self.odom.pose()["heading"] % 360
        self.event("backup_complete",distance_cm=round(distance,3),
                   clearance_cm=self.left_cm, actual_heading_deg=self.heading,
                   target_heading_deg=reference)
        return distance

    def _turn(self, target):
        if self.attempt_turns is not None:
            self.attempt_turns.append(self.odom.pose()["heading"])
        return super()._turn(target)

    def _restore_turns(self, headings):
        # Reverse the exact sequence of already traversed rotations; never
        # translate from an arbitrary partial-turn heading.
        self.phase = "undoing_tight_turn"
        def check():
            # Undo the rotations already traversed to get off a contacted
            # obstacle; requiring bumper release before undoing would deadlock.
            self.guard(allow_contact=True)
            self._sample_left()
            return False
        for heading in reversed(headings):
            movement.turn_to(heading, self.odom, speed_dps=self.turn_speed_dps,
                             tolerance_deg=TURN_TOLERANCE_DEG, stop_when=check,
                             timeout=max(config.CONTROL_DT, self.deadline - self.clock()))
        self.heading = self.odom.pose()["heading"] % 360

    def _with_turn_recovery(self, action):
        original_heading = self.heading
        while True:
            self.attempt_turns = []
            try:
                return action()
            except FrontContact:
                headings = self.attempt_turns
                self.attempt_turns = None
                self._restore_turns(headings)
                self.heading = original_heading
                if self.reverse_available < self._corner_backup_cm():
                    raise RuntimeError("Bumper recovery exhausted the previously travelled retreat space.")
                self.event("recovering_turn_contact", known_retreat_cm=self.reverse_available)
                self.back_up(self.reverse_available,heading_reference=original_heading)
            finally:
                self.attempt_turns = None

    def contact_corner_direction(self):
        """Classify direct turns from the readings taken at bumper contact."""
        if self.blocked_heading is None:
            return None
        if self.left_open_at_contact:
            return "left"
        if self.left_range_at_contact is not None and self.left_range_at_contact < OPEN_RAY_CM / 2:
            return "right"
        return None

    def _corner_backup_cm(self):
        return LEFT_CORNER_BACKUP_CM if self.contact_corner_direction() == "left" else CORNER_BACKUP_CM

    def turn_corner(self, target, *, radius_cm=None, guard=None, outer_dps=CORNER_OUTER_DPS):
        start = self.odom.update()["heading"]
        delta = movement.heading_error(target, start)
        if abs(delta) <= TURN_TOLERANCE_DEG:
            return
        direction = 1 if delta > 0 else -1
        half_track = config.TRACK_WIDTH_CM / 2
        radius = radius_cm if radius_cm is not None else (
            LEFT_CORNER_RADIUS_CM if direction > 0 else CORNER_RADIUS_CM
        )
        check_motion = self.guard if guard is None else guard
        if not math.isfinite(radius) or radius <= half_track:
            raise ValueError("Corner radius must exceed half the track width.")
        inner = outer_dps * (radius - half_track) / (radius + half_track)
        left_dps, right_dps = (inner, outer_dps) if direction > 0 else (outer_dps, inner)
        left, right = config.get_left_motor(), config.get_right_motor()
        self.event("forward_corner_arc", radius_cm=radius, target_heading_deg=target,
                   relative_turn_deg=delta, left_dps=left_dps, right_dps=right_dps)
        best_progress, last_progress = 0.0, self.clock()
        try:
            while True:
                heading = self.odom.update()["heading"]
                check_motion()
                self._sample_left()  # Check sensor health without wall steering during the arc.
                progress = direction * movement.heading_error(heading, start)
                if progress >= abs(delta) - TURN_TOLERANCE_DEG:
                    break
                now = self.clock()
                if progress >= best_progress + 0.5:
                    best_progress, last_progress = progress, now
                elif now - last_progress >= ARC_STALL_TIMEOUT_S:
                    raise RuntimeError("The forward arc stopped making heading progress.")
                left.set_dps(left_dps)
                right.set_dps(right_dps)
                self.sleep(config.CONTROL_DT)
        except FrontContact as exc:
            # Pivot recovery cannot undo an arc that translated the chassis.
            raise RuntimeError("Front bumper contacted during the forward arc.") from exc
        finally:
            config.stop_motors()
        self.heading = self.odom.update()["heading"] % 360
        self.event("corner_arc_complete", actual_turn_deg=movement.heading_error(self.heading, start))
        if guard is None:
            self.post_turn_heading = side_to_heading(heading_to_side(target))

    def _face_scanned_opening(self, target, incoming_heading):
        delta = movement.heading_error(target, incoming_heading)
        if abs(abs(delta) - self.corner_turn_deg) > TURN_TOLERANCE_DEG:
            self._turn(target)
            return
        # A scan can leave the body facing backward. Start the arc from the
        # backed-up position and incoming heading used for the calibrated turn.
        self._turn(incoming_heading)
        start = self.odom.update()["heading"]
        reference = side_to_heading(heading_to_side(incoming_heading)) if delta > 0 else start
        self.turn_corner((reference + delta) % 360)

    def scan_and_face_opening(self):
        direction = self.contact_corner_direction()
        if direction is not None:
            delta = self.corner_turn_deg if direction == "left" else -self.corner_turn_deg

            def face_corner():
                start = self.odom.update()["heading"]
                reference = side_to_heading(heading_to_side(self.blocked_heading)) if direction == "left" else start
                target = (reference + delta) % 360
                self.phase = "facing_opening"
                self.event(f"turning_{direction}_at_contact", target_heading_deg=target,
                           start_heading_deg=start, relative_turn_deg=movement.heading_error(target, start),
                           left_range_cm=self.left_range_at_contact)
                self.turn_corner(target)
                self.phase = "ready"
                self.samples.clear()
                self.left_cm = None
                self.last_valid = self.clock()
                self.event("facing_opening", heading_deg=self.heading)
                return self.heading

            return self._with_turn_recovery(face_corner)
        return self._with_turn_recovery(super().scan_and_face_opening)

    def inspect_open_area(self, known_forward_cm):
        self.reverse_available = known_forward_cm
        heading = self.heading
        def inspect():
            self.phase = "checking_open_area"
            readings, clear = {}, {}
            clear["left"], readings["left"] = self._read_clear_direction()
            self._turn(heading - 90.)
            clear["front"], readings["front"] = self._read_clear_direction()
            self._turn(heading - 180.)
            clear["right"], readings["right"] = self._read_clear_direction()
            opened = all(clear.values())
            if not opened:
                # Resume facing along the course only when traversal continues.
                self._turn(heading - 90.)
                self._turn(heading)
            self.event("open_area_observation", ranges_cm=readings, open_area=opened)
            return opened
        return self._with_turn_recovery(inspect)


class TraversalRun(ContactMappingRun):
    """One continuous course run; no predetermined turn count or layout.

    Steering bends the path. Retain the measured trace rather than handing a
    curved chord to the old straight-leg reverse controller. This traversal
    detects a sustained opening and can return to the origin grid intersection
    when the run used the tape-aligned entrance approach.
    """
    def __init__(self, *, on_update=None, trajectory_path=TRAJECTORY_PATH, s1=None, s2=None,
                 time_limit=PHASE_LIMIT_S):
        super().__init__(on_update=on_update, time_limit=time_limit)
        self.trajectory_path = trajectory_path
        self.trajectory_recorder = None
        self.last_result = None
        self.exit_pose_cm = None
        self.exit_points = None
        self.odometry_path = []
        self.map_anchor_cm = None
        self.map_heading_bias_deg = MAP_HEADING_BIAS_DEG
        self.visited_tiles = set()
        self.drawing_street = False
        self.approach = LeftSonarBackend(s1, s2) if s1 is not None or s2 is not None else None

    def snapshot(self, status, summary):
        callback, self.on_update = self.on_update, None
        try:
            data = super().snapshot(status, summary)
        finally:
            self.on_update = callback
        data.update(scenario="continuous-traversal", continuous_traversal=True,
                    path_legs=[], path_representation="measured_pose_trace",
                    automatic_return=self.approach is not None,
                    exit_confirmed=self.exit_pose_cm is not None,
                    corner_turn_deg=self.navigator.corner_turn_deg if self.navigator else CORNER_TURN_DEG,
                    wall_follow_state=self.navigator.wall_follow_state if self.navigator else "acquiring",
                    wall_target_cm=WALL_TARGET_CM,
                    limitation="Reactive traversal; open-area observation is not proof of full junction coverage or the official exit.")
        data["trajectory_file"] = str(self.trajectory_path) if self.trajectory_path is not None else None
        if self.approach is not None:
            data.update(s1=self.approach.s1, s2=self.approach.s2, entry_cell=self.approach.entry)
        if self.exit_pose_cm is not None:
            data["opening_pose_cm"] = self.exit_pose_cm
        if self.exit_points is not None:
            data["exit_points"] = self.exit_points
        data.update(
            tiles=[{"x": x, "y": y, "kind": "visited", "visited": True}
                   for x, y in sorted(self.visited_tiles)],
            walls=[],
            odometry_path=list(self.odometry_path),
            map_heading_bias_deg=self.map_heading_bias_deg,
        )
        for cell in self.visited_tiles:
            for axis, coordinate in zip(("x", "y"), cell):
                lower, upper = f"min_{axis}", f"max_{axis}"
                data["bounds"][lower] = min(data["bounds"][lower], coordinate)
                data["bounds"][upper] = max(data["bounds"][upper], coordinate)
        self.last_result = data
        if callback:
            callback(data)
        return data

    def _observe_odometry(self, pose, left, right):
        phase = self.navigator.phase if self.navigator else ("entrance_approach" if self.approach else "origin")
        if self.trajectory_recorder is not None:
            self.trajectory_recorder.observe(pose, left, right, phase)
        if self.drawing_street and self._append_street_pose(pose) and self.last_result is not None:
            self.snapshot(self.last_result["status"], self.last_result["summary"])

    def _map_point(self, pose):
        tile = config.TILE_SIZE
        if self.map_anchor_cm is None:
            self.map_anchor_cm = (pose["x"], pose["y"])
        anchor_x, anchor_y = self.map_anchor_cm
        dx, dy = pose["x"] - anchor_x, pose["y"] - anchor_y
        angle = math.radians(self.map_heading_bias_deg)
        x = (anchor_x + dx * math.cos(angle) - dy * math.sin(angle)) / tile
        y = (anchor_y + dx * math.sin(angle) + dy * math.cos(angle)) / tile
        return x, y

    def _append_street_pose(self, pose):
        tile = config.TILE_SIZE
        x, y = self._map_point(pose)
        cell = (math.floor(x), math.floor(y))
        newly_visited = cell not in self.visited_tiles
        self.visited_tiles.add(cell)
        point = {"x": round(x - .5, 3), "y": round(y - .5, 3)}
        previous = self.odometry_path[-1] if self.odometry_path else None
        if previous is None or newly_visited or math.hypot(point["x"] - previous["x"], point["y"] - previous["y"]) >= 1 / tile:
            self.odometry_path.append(point)
        return newly_visited

    def _save_measured_trajectory(self):
        recorder = self.trajectory_recorder
        if recorder is None:
            return
        try:
            self.odom.update()
            if len(recorder.points) >= 2:
                data = recorder.finish(self.last_result or {}, rebase_to_encoders=self.approach is not None)
                save_trajectory(data, path=self.trajectory_path)
                print(f"Saved trajectory: {self.trajectory_path} ({len(data['points'])} measured points).", flush=True)
        finally:
            self.trajectory_recorder = None

    def _trim_street_at_exit(self):
        """Drop the final stretch in the exit row or column before returning."""
        pose = self.odom.pose()
        side = heading_to_side(pose["heading"])
        axis = 0 if side in ("E", "W") else 1
        exit_band = math.floor(self._map_point(pose)[axis])
        cells = [
            (math.floor(p["x"] + .5), math.floor(p["y"] + .5))
            for p in self.odometry_path
        ]
        end = len(cells)
        while end and cells[end - 1][axis] == exit_band:
            end -= 1
        if end == 0 or end == len(cells):
            return
        del self.odometry_path[end:]
        self.visited_tiles = set(cells[:end])
        x, y = cells[end - 1]
        e1, e2 = {
            "E": ((x + 1, y + 1), (x + 1, y)),
            "N": ((x, y + 1), (x + 1, y + 1)),
            "W": ((x, y), (x, y + 1)),
            "S": ((x + 1, y), (x, y)),
        }[side]
        self.exit_points = {"e1": e1, "e2": e2}

    def _return_to_origin(self):
        self.drawing_street = False
        self._trim_street_at_exit()
        self.navigator.phase = "returning"
        self.exit_pose_cm = self.odom.pose()
        self.snapshot("traversal_open_area", "End of street detected. Saving the route and returning to (0,0).")
        self._save_measured_trajectory()
        self.approach.return_direct_to_origin(
            exit_turn=lambda target, guard: self.navigator.turn_corner(
                target, radius_cm=EXIT_RIGHT_TURN_RADIUS_CM, guard=guard,
                outer_dps=CORNER_OUTER_DPS * MAPPING_RETURN_SPEED_SCALE,
            ),
        )
        self.returned = True
        self.navigator.phase = "paused"
        return self.snapshot("complete", "Aligned at (0,0), then backed up for the next start. Phase 1 stopped.")

    def run(self):
        self.started = time.monotonic()
        try:
            if config.ULTRASONIC_MOUNT_ANGLE_DEG != 90:
                raise RuntimeError("The ultrasonic sensor must face left.")
            devices = config.initialize(phase="mapping")["sensors"]
            self.odom = Odometer(x=0., y=0., heading=90.)
            deadline = self.started + self.time_limit
            if self.trajectory_path is not None:
                self.trajectory_recorder = TrajectoryRecorder()
            self.odom.set_update_observer(self._observe_odometry)
            entry_heading = 90.0
            if self.approach is not None:
                self.odom.update()
                self.snapshot("running", "Navigating from (0,0) into the supplied entrance.")
                self.approach.start(deadline, odom=self.odom, sensors=devices)
                entry_heading = self.approach.face_into_street()
            self.navigator = TraversalNavigator(
                self.odom, devices, deadline,
                on_event=lambda event: self.snapshot("running", event["event"].replace("_", " ")))
            self.navigator.heading = entry_heading
            self.navigator.timed_exit_enabled = self.approach is not None
            self.navigator.guard()
            self.drawing_street = True
            self._append_street_pose(self.odom.pose())
            self.snapshot("running", "Inside the street. Starting continuous traversal." if self.approach
                          else "Continuous traversal from (0,0): correct left clearance and follow live openings.")
            known_before = 0.
            while True:
                report = self.navigator.contact_and_turn(known_forward_before=known_before)
                if report.get("side_opening"):
                    if self.approach is not None:
                        return self._return_to_origin()
                    self.navigator.event("checking_for_open_area")
                    if self.navigator.inspect_open_area(report["forward_cm"]):
                        self.drawing_street = False
                        self._trim_street_at_exit()
                        self.exit_pose_cm = self.odom.pose()
                        self.navigator.phase = "paused"
                        return self.snapshot(
                            "traversal_open_area",
                            "Traversed to a sustained open area and stopped. Route trace saved; exit identity and branch coverage remain unverified.")
                    known_before = self.navigator.reverse_available
                    self.navigator.event("junction_or_bounded_gap_continue")
                    continue
                self.turns.append(report)
                known_before = 0.
                self.snapshot("running", "Turn completed; continuing through the course.")
        except SideClearanceStop as exc:
            return self.snapshot("clearance_stop", str(exc))
        except TimeoutError as exc:
            config.stop_motors()
            return self.snapshot("traversal_time_limit", str(exc))
        except KeyboardInterrupt:
            self.snapshot("interrupted", "Operator stopped traversal; measured route saved.")
            raise
        except (RuntimeError, OSError, ValueError) as exc:
            return self.snapshot("failed", str(exc))
        finally:
            self.drawing_street = False
            config.stop_motors()
            try:
                self._save_measured_trajectory()
            finally:
                if self.odom is not None:
                    self.odom.set_update_observer(None)
