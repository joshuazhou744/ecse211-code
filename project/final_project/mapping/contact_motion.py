"""Contact-led motion: forward -> bumper -> reverse -> scan left -> face opening.

No map or sequence of turns is supplied. The start pose is (0, 0), north.
The ultrasound scan uses cardinal headings on the square grid; once the LEFT
sensor sees a clear direction, a 90-degree LEFT turn points the front there.
"""
from __future__ import annotations

import math
import json
from pathlib import Path
import statistics
import time

from final_project import config, movement
from final_project.odometer import Odometer
from final_project.mapping.grid import Pose, StreetGrid
from final_project.mapping.recorded_route import RecordedRoute, drive_seconds, turn_seconds

# Retained robot motion settings from the original corridor mapper.
FORWARD_DPS = 205.0
BACKUP_DPS = 180.0
BACKUP_RAMP_DPS_PER_CM = 24.0
BACKUP_MIN_CM = 7.0
BACKUP_MAX_CM = 30.0
TURN_DPS = 75.0
TURN_TOLERANCE_DEG = 2.0
RANGE_SAMPLES = 3
RANGE_SAMPLE_S = 0.08
PHASE_LIMIT_S = 120.0

# A ray must be clear for a whole tile, not merely beyond the old 15 cm
# side-wall threshold. After reversing, the wall just bumped is farther away.
# This geometric starting value still needs physical calibration.
OPEN_RAY_CM = config.TILE_SIZE
SIDE_BUFFER_CM = 7.5  # Existing robot wall-follow target, measured at the sensor face.


class FrontContact(RuntimeError):
    """A physical bumper contact that continuous traversal can recover from."""


class SideClearanceStop(RuntimeError):
    """A measured side-buffer breach; do not silently retry the same path."""



class ContactNavigator:
    """Motor primitive; can be tested with injected odometry and sensors."""

    def __init__(self, odom, sensors, deadline, *, clock=time.monotonic,
                 sleep=time.sleep, on_event=None):
        self.odom = odom
        self.sensors = sensors
        self.deadline = deadline
        self.clock, self.sleep = clock, sleep
        self.on_event = on_event
        self.events = []
        self.trace = []
        self.return_due = False
        self.side_opening_found = False
        self.side_wall_seen = False
        self.left_open_at_contact = False
        self.left_range_at_contact = None
        self.blocked_heading = None
        self.return_when = None
        self.drive_scale = 1.0
        self.turn_scale = 1.0
        self.turn_speed_dps = TURN_DPS
        self.heading = 90.0
        self.samples = []
        self.last_sample = -math.inf
        self.last_valid = clock()
        self.left_cm = None
        self.gap_active = False
        self.phase = "ready"
        self.last_side_clearance_cm = None

    def event(self, name, **details):
        event = {"event": name, "pose_cm": self.odom.pose(),
                 "monotonic_s": self.clock(), **details}
        self.events.append(event)
        print(name.replace("_", " ") + (": " + str(details) if details else ""), flush=True)
        if self.on_event:
            self.on_event(event)

    def guard(self, *, allow_contact=False, check_side=False):
        if self.clock() >= self.deadline:
            raise TimeoutError("Phase 1 time limit reached; motors stopped.")
        p = self.odom.pose()
        # The current placement defines a relative origin, not a known location
        # on the board. Fixed global board edges are therefore NOT observed
        # obstacles. Forward travel remains bounded by its distance/deadline.
        if any(not math.isfinite(p[key]) for key in ("x", "y", "heading")):
            raise RuntimeError("Odometry is unavailable; stopped.")
        value = self.sensors["touch"].read_raw()
        if value is None:
            raise RuntimeError("Front bumper reading unavailable.")
        if value and not allow_contact:
            raise FrontContact("Bumper contact during a turn; stopped before continuing.")
        if check_side and not value:
            self._sample_left()
            self._check_side_clearance()
        return value

    def _sample_left(self):
        now = self.clock()
        if now - self.last_sample < RANGE_SAMPLE_S:
            return
        self.last_sample = now
        value = self.sensors["ultrasonic"].read_cm()
        sample = {"pose_cm": self.odom.pose(), "left_range_cm": value if value is not None and math.isfinite(value) else None, "phase": self.phase}
        for name in ("left_line", "right_line"):
            sensor = self.sensors.get(name)
            if sensor is not None:
                intensity = sensor.read_intensity()
                sample[name] = intensity if intensity is not None and math.isfinite(intensity) else None
        self.trace.append(sample)
        if value is None or not math.isfinite(value) or not 0 < value <= 255:
            self.samples.clear()
            self.left_cm = None
        else:
            self.samples.append(value)
            self.samples = self.samples[-RANGE_SAMPLES:]
            self.last_valid = now
            if len(self.samples) == RANGE_SAMPLES:
                self.left_cm = statistics.median(self.samples)
        if now - self.last_valid >= 0.75:  # Original mapper's sensor-loss limit.
            raise RuntimeError("Left ultrasonic reading unavailable; stopped.")

    def _prime_side_clearance(self):
        # Stay stopped until a complete, fresh batch is available. Sensor loss
        # is bounded by guard/deadline and _sample_left's existing loss timeout.
        self.samples.clear()
        self.left_cm = None
        self.last_sample = -math.inf
        self.last_valid = self.clock()
        while len(self.samples) < RANGE_SAMPLES:
            self.guard(check_side=True)
            if len(self.samples) < RANGE_SAMPLES:
                self.sleep(RANGE_SAMPLE_S)

    def _check_side_clearance(self):
        if len(self.samples) != RANGE_SAMPLES:
            return
        self.last_side_clearance_cm = statistics.median(self.samples)
        if all(value < SIDE_BUFFER_CM for value in self.samples):
            config.stop_motors()
            self.event("side_buffer_breach", clearance_cm=self.last_side_clearance_cm,
                       buffer_cm=SIDE_BUFFER_CM, motion_phase=self.phase)
            raise SideClearanceStop(
                "Left clearance %.1f cm is below the %.1f cm buffer during %s. Stopped."
                % (self.last_side_clearance_cm, SIDE_BUFFER_CM, self.phase)
            )

    def _recover_straight_clearance(self, start, problem):
        """Back away once along this known straight leg, remeasure, then pause.

        Backing along a parallel wall may not improve lateral clearance. Do not
        automatically retry or turn into unobserved space to compensate.
        """
        config.stop_motors()
        p = self.odom.update()
        known_distance = math.hypot(p["x"] - start["x"], p["y"] - start["y"])
        backup = min(BACKUP_MIN_CM, known_distance)
        self.phase = "clearance_backoff"
        self.event("side_clearance_backoff", distance_cm=backup,
                   note="Limited to the path just travelled.")

        def check_backoff():
            self.guard(allow_contact=True)
            self._sample_left()  # Continue logging; low clearance is expected during retreat.
            return False

        if backup > config.POSITION_TOLERANCE_CM:
            movement.drive_distance(-backup, self.odom, speed_dps=BACKUP_DPS,
                                    ramp_dps_per_cm=BACKUP_RAMP_DPS_PER_CM,
                                    heading_reference_deg=self.heading, stop_when=check_backoff)
        config.stop_motors()
        backed = math.hypot(self.odom.pose()["x"] - p["x"], self.odom.pose()["y"] - p["y"])
        _, distance = self._read_clear_direction()
        self.last_side_clearance_cm = distance
        self.phase = "paused"
        self.event("side_clearance_remeasured", clearance_cm=distance,
                   buffer_cm=SIDE_BUFFER_CM, backed_cm=backed)
        raise SideClearanceStop(
            "Side buffer triggered. Backed %.1f cm along the known path and remeasured %.1f cm "
            "(buffer %.1f cm). Paused for realignment; backing straight does not create "
            "lateral clearance." % (backed, distance, SIDE_BUFFER_CM)
        ) from problem

    def _drive_reference(self, direction=1):
        return self.heading

    def _steering_bias(self, direction=1):
        return 0.0

    def _backup_clearance_ready(self):
        return True

    def _extra_forward_stop(self, start):
        return False

    def drive_until_contact(self, *, stop_when_left_open=False):
        """Stop at front contact, a requested confirmed side opening, or time reserve."""
        self.phase = "forward"
        start = self.odom.update()
        self.event("driving_forward", heading_deg=self.heading)
        touched = False
        self.return_due = False
        self.side_opening_found = False
        self.side_wall_seen = False
        self.left_open_at_contact = False
        self.left_range_at_contact = None
        self.blocked_heading = None
        # Each leg needs fresh readings in its new orientation.
        self.samples.clear()
        self.left_cm = None
        self.last_sample = -math.inf
        self.last_valid = self.clock()
        self.gap_active = False
        began = self.clock()

        def check():
            nonlocal touched
            touched = self.guard(allow_contact=True)
            if touched:
                config.stop_motors()
                return True
            self._sample_left()
            self._check_side_clearance()
            if self.left_cm is not None:
                opened = self.left_cm >= OPEN_RAY_CM
                if opened != self.gap_active:
                    self.gap_active = opened
                    self.event("left_opening" if opened else "left_wall_reacquired",
                               range_cm=self.left_cm)
            if len(self.samples) == RANGE_SAMPLES:
                if all(value < OPEN_RAY_CM for value in self.samples):
                    self.side_wall_seen = True
                elif stop_when_left_open and all(value >= OPEN_RAY_CM for value in self.samples):
                    p = self.odom.pose()
                    travelled = math.hypot(p["x"] - start["x"], p["y"] - start["y"])
                    # After a left turn the sensor can point into the corridor
                    # just left behind. Allow up to one street width to acquire
                    # the new side wall before stopping in unclassified open space.
                    if self.side_wall_seen or travelled >= config.TILE_SIZE:
                        self.side_opening_found = True
                        config.stop_motors()
                        return True
            if self._extra_forward_stop(start):
                return True
            if not touched and self.return_when and self.return_when(self.odom.pose(), False):
                self.return_due = True
                return True
            return touched

        span = config.TILE_SIZE * math.hypot(9, 5)
        # A near wall at startup must not cause a blind reverse behind the origin.
        if not self.guard(allow_contact=True):
            self._prime_side_clearance()
        try:
            movement.drive_distance(
                span, self.odom, speed_dps=FORWARD_DPS,
                timeout=max(config.CONTROL_DT, self.deadline - self.clock()),
                heading_reference_deg=self._drive_reference(1), stop_when=check,
                steering_dps=lambda: self._steering_bias(1),
            )
        except SideClearanceStop as problem:
            self._recover_straight_clearance(start, problem)
            raise
        config.stop_motors()
        hit = self.odom.update()
        distance = math.hypot(hit["x"] - start["x"], hit["y"] - start["y"])
        estimated = drive_seconds(distance, FORWARD_DPS)
        if estimated > 0:
            self.drive_scale = max(self.drive_scale, (self.clock() - began) / estimated)
        if self.side_opening_found:
            self.event("left_wall_ended" if self.side_wall_seen else "no_left_wall_at_leg_start",
                       left_range_cm=self.left_cm)
            return distance
        if self.return_due:
            self.event("return_time_reserved")
            return distance
        if not touched:
            raise RuntimeError("Travel limit reached without bumper contact.")
        self.blocked_heading = hit["heading"] % 360
        # Read LEFT while stationary at contact, before either reversing or
        # turning. Bumper contact is permitted only for this stopped read.
        self.left_open_at_contact, contact_range = self._read_clear_direction(allow_contact=True)
        self.left_range_at_contact = contact_range
        self.event("front_contact", left_range_cm=contact_range,
                   left_open=self.left_open_at_contact, blocked_heading_deg=self.blocked_heading)
        return distance

    def back_up(self, known_forward_cm):
        """Reverse straight; require distance AND a released bumper before a turn."""
        self.phase = "backing_up"
        preserve_left_gap = False  # Always retain the user-confirmed full 8 cm backup.
        if known_forward_cm <= 0 or (not preserve_left_gap and known_forward_cm < BACKUP_MIN_CM):
            raise RuntimeError("Not enough previously travelled space to back up for a turn.")
        start = self.odom.update()
        # Never reverse farther than the path just travelled in this direction.
        limit = min(BACKUP_MAX_CM, known_forward_cm)
        ready = False
        gap_lost = False
        released_since = None
        if preserve_left_gap:
            self.samples.clear()
            self.left_cm = None
            self.last_sample = -math.inf
            self.last_valid = self.clock()
        self.event("backing_up", minimum_cm=0.0 if preserve_left_gap else BACKUP_MIN_CM,
                   maximum_cm=limit, preserve_left_gap=preserve_left_gap)

        def check():
            nonlocal ready, released_since, gap_lost
            pressed = self.guard(allow_contact=True)
            self._sample_left()  # Keep measuring during the required contact retreat.
            now = self.clock()
            released_since = None if pressed else (now if released_since is None else released_since)
            p = self.odom.pose()
            distance = math.hypot(p["x"] - start["x"], p["y"] - start["y"])
            released = (released_since is not None
                        and now - released_since >= config.TOUCH_MIN_PRESS_S)
            if preserve_left_gap:
                self._sample_left()
                have_batch = len(self.samples) == RANGE_SAMPLES
                gap_lost = have_batch and all(value < OPEN_RAY_CM for value in self.samples)
                ready = (distance > 0 and released and have_batch
                         and all(value >= OPEN_RAY_CM for value in self.samples))
                return ready or gap_lost
            ready = distance >= BACKUP_MIN_CM and released and self._backup_clearance_ready()
            return ready

        movement.drive_distance(
            -limit, self.odom, speed_dps=BACKUP_DPS,
            ramp_dps_per_cm=BACKUP_RAMP_DPS_PER_CM,
            timeout=max(config.CONTROL_DT, self.deadline - self.clock()),
            heading_reference_deg=self.heading, stop_when=check,
            steering_dps=lambda: self._steering_bias(-1),
        )
        config.stop_motors()
        # The movement primitive may stop at its own endpoint before its callback.
        if not ready:
            check()
        if gap_lost:
            raise RuntimeError("The left gap disappeared during backup; stopped before any turn.")
        if not ready:
            raise RuntimeError("Backup ended without the required distance and released bumper.")
        p = self.odom.update()
        backed = math.hypot(p["x"] - start["x"], p["y"] - start["y"])
        self.event("backup_complete", distance_cm=round(backed, 3))
        return backed

    def _turn(self, target):
        self.guard()
        angle = abs(movement.heading_error(target, self.odom.pose()["heading"]))
        if angle <= TURN_TOLERANCE_DEG:
            self.heading = target % 360
            return
        self._prime_side_clearance()
        began = self.clock()
        movement.turn_to(
            target, self.odom, speed_dps=self.turn_speed_dps,
            tolerance_deg=TURN_TOLERANCE_DEG,
            stop_when=lambda: self.guard(check_side=True),
        )
        self.guard(check_side=True)
        if abs(movement.heading_error(target, self.odom.pose()["heading"])) > TURN_TOLERANCE_DEG:
            raise RuntimeError("Turn did not reach its requested heading.")
        self.heading = target % 360
        estimated = turn_seconds(angle, self.turn_speed_dps, TURN_TOLERANCE_DEG)
        if estimated > 0:
            self.turn_scale = max(self.turn_scale, (self.clock() - began) / estimated)

    def _read_clear_direction(self, *, allow_contact=False):
        """Read while stopped; a failed read is UNKNOWN, never an opening."""
        values = []
        for _ in range(RANGE_SAMPLES):
            self.guard(allow_contact=allow_contact)
            value = self.sensors["ultrasonic"].read_cm()
            if value is None or not math.isfinite(value) or not 0 < value <= 255:
                raise RuntimeError("Ultrasonic scan failed; no opening selected.")
            values.append(value)
            self.sleep(RANGE_SAMPLE_S)
        # Require every sample to clear one tile rather than trusting one spike.
        return all(value >= OPEN_RAY_CM for value in values), statistics.median(values)

    def _opening_target(self, sensed_heading, incoming_heading):
        return sensed_heading

    def _face_scanned_opening(self, target, incoming_heading):
        self._turn(target)

    def scan_and_face_opening(self):
        self.phase = "scanning"
        if self.left_open_at_contact and self.blocked_heading is not None:
            # The side sensor may move behind the opening during the required
            # long backup. Keep the direction observed at the actual contact.
            sensed_heading = (self.blocked_heading + config.ULTRASONIC_MOUNT_ANGLE_DEG) % 360
            target = self._opening_target(sensed_heading, self.blocked_heading)
            self.event("using_left_gap_seen_at_contact", target_heading_deg=target)
            self.phase = "facing_opening"
            self._turn(target)
            self.phase = "ready"
            self.samples.clear()
            self.left_cm = None
            self.last_valid = self.clock()
            self.event("facing_opening", heading_deg=self.heading)
            return self.heading
        base_heading = self.heading
        # Clockwise search: left, previous front, right, back. This is a search
        # order, not a route; the live ranges decide which heading is selected.
        for index in range(4):
            target_body = base_heading - 90 * index
            target_ray = (target_body + config.ULTRASONIC_MOUNT_ANGLE_DEG) % 360
            if index:
                # Two explicit 90-degree steps preserve clockwise search even
                # when odometry is slightly off a cardinal heading. A single
                # 180 target can otherwise choose the opposite shortest arc.
                self._turn(target_body)
            if (self.blocked_heading is not None and
                abs(movement.heading_error(target_ray, self.blocked_heading)) <= TURN_TOLERANCE_DEG):
                # The bumper is stronger evidence than a longer range after
                # backing away. Never re-select the wall just contacted.
                self.event("skip_known_front_wall", ray_heading_deg=target_ray)
                continue
            clear, distance = self._read_clear_direction()
            ray_heading = (self.heading + config.ULTRASONIC_MOUNT_ANGLE_DEG) % 360
            self.event("scan_left", range_cm=distance, clear=clear,
                       robot_heading_deg=self.heading, ray_heading_deg=ray_heading)
            if index == 0 and self.left_open_at_contact and not clear:
                raise RuntimeError("The previously open left gap is not clear after backup; stopped before turning.")
            if not clear:
                continue
            self.phase = "facing_opening"
            target = self._opening_target(ray_heading, base_heading)
            self.event("turning_left_into_opening", target_heading_deg=target,
                       sensed_ray_heading_deg=ray_heading)
            self._face_scanned_opening(target, base_heading)
            self.phase = "ready"
            self.samples.clear()
            self.left_cm = None
            self.last_valid = self.clock()
            self.event("facing_opening", heading_deg=self.heading)
            return self.heading
        raise RuntimeError("No clear direction found after checking all four sides.")

    def contact_and_turn(self, return_when=None, known_forward_before=0.0,
                         stop_when_left_open=False):
        self.return_when = return_when
        forward = known_forward_before + self.drive_until_contact(
            stop_when_left_open=stop_when_left_open)
        if self.side_opening_found:
            return {"forward_cm": forward, "backup_cm": 0.,
                    "next_heading_deg": self.heading, "return_due": False,
                    "side_opening": True, "side_wall_seen": self.side_wall_seen}
        if self.return_due:
            return {"forward_cm": forward, "backup_cm": 0., "next_heading_deg": self.heading,
                    "return_due": True}
        backed = self.back_up(forward)
        # At contact, back away first even if time is now short. Returning from
        # the clearance point does not require finding another opening.
        if return_when and return_when(self.odom.pose(), True):
            self.return_due = True
            self.event("return_time_reserved")
            return {"forward_cm": forward, "backup_cm": backed,
                    "next_heading_deg": self.heading, "return_due": True}
        heading = self.scan_and_face_opening()
        return {"forward_cm": forward, "backup_cm": backed, "next_heading_deg": heading,
                "return_due": False}


def load_straight_resume(path, *, time_limit=PHASE_LIMIT_S):
    """Accept only the saved, stopped initial straight leg; never guess a pose.

    The operator must leave the robot unmoved after this checkpoint.
    A resumed trial is diagnostic: repair/pause time is not a valid demo clock.
    """
    data = json.loads(Path(path).read_text())
    if not (
        data.get("mode") == "hardware" and data.get("scenario") == "contact-mapping"
        and data.get("status") == "failed" and data.get("phase") == "forward"
        and data.get("summary") == "Reached the board edge margin; stopped."
        and not data.get("turns") and not data.get("path_legs")
    ):
        raise ValueError("Resume requires the saved initial straight-leg board-limit stop.")
    pose = data.get("pose_cm", {})
    if not all(isinstance(pose.get(k), (int, float)) and math.isfinite(pose[k])
               for k in ("x", "y", "heading")):
        raise ValueError("Resume checkpoint has no finite measured pose.")
    if (pose["y"] <= 0 or abs(pose["x"]) > config.MAP_POSITION_TOLERANCE_CM
        or abs(movement.heading_error(90., pose["heading"])) > TURN_TOLERANCE_DEG):
        raise ValueError("Checkpoint is not on the initial northbound straight leg.")
    if data.get("origin_cm") != {"x": 0., "y": 0., "heading": 90.}:
        raise ValueError("Checkpoint origin does not match the recorded run.")
    elapsed = data.get("elapsed_s")
    if not isinstance(elapsed, (int, float)) or not 0 <= elapsed < time_limit:
        raise ValueError("Checkpoint has no remaining diagnostic motion time.")
    events = data.get("observations", [])
    if not any(e.get("event") == "driving_forward" and
               e.get("pose_cm") == {"x": 0., "y": 0., "heading": 90.} for e in events):
        raise ValueError("Checkpoint lacks its observed initial departure.")
    if not data.get("trace"):
        raise ValueError("Checkpoint has no recorded forward trace.")
    return data


class ContactMappingRun:
    """Record contact-led surveying without claiming unvisited branches are mapped.

    This motion route is deliberately separate from the tile-centre planner:
    the physical turn/backup behaviour must work before its observations can be
    used to certify junction coverage or a complete Phase 1 map.
    """

    def __init__(self, *, check_one_corner=False, return_after_turns=None,
                 stop_at_side_opening=False, resume_from=None, on_update=None,
                 time_limit=PHASE_LIMIT_S):
        self.time_limit = time_limit
        self.check_one_corner = check_one_corner
        self.stop_at_side_opening = stop_at_side_opening
        self.on_update = on_update
        self.navigator = None
        self.odom = None
        self.started = None
        self.turns = []
        self.snapshots = []
        self.route = RecordedRoute()
        self.returned = False
        self.return_after_turns = return_after_turns
        self.return_estimate = 0.
        self.resume_from = str(resume_from) if resume_from is not None else None
        self.resume_data = load_straight_resume(resume_from, time_limit=time_limit) if resume_from is not None else None

    def snapshot(self, status, summary):
        p = self.odom.pose() if self.odom else {"x": 0., "y": 0., "heading": 90.}
        grid = StreetGrid(pose=Pose(p["x"] / config.TILE_SIZE - .5,
                                   p["y"] / config.TILE_SIZE - .5, p["heading"]))
        for coord in [p] + [e["pose_cm"] for e in self.navigator.events if "pose_cm" in e] if self.navigator else [p]:
            grid.min_x = min(grid.min_x, math.floor(coord["x"] / config.TILE_SIZE))
            grid.max_x = max(grid.max_x, math.floor(coord["x"] / config.TILE_SIZE))
            grid.min_y = min(grid.min_y, math.floor(coord["y"] / config.TILE_SIZE))
            grid.max_y = max(grid.max_y, math.floor(coord["y"] / config.TILE_SIZE))
        # Raw odometry/sensor observations are retained. Do not fabricate walls
        # in grid cells without knowing the bumper/sensor mounting offsets.
        data = grid.to_dict(status=status, summary=summary,
                            mode="hardware", scenario="contact-mapping")
        data.update(
            origin={"x": -.5, "y": -.5},
            origin_cm={"x": 0., "y": 0., "heading": 90.},
            pose_cm=p,
            phase=self.navigator.phase if self.navigator else "preparing",
            elapsed_s=round(time.monotonic() - self.started, 3),
            phase_limit_s=self.time_limit,
            motion_check=self.check_one_corner,
            side_opening_check=self.stop_at_side_opening,
            side_wall_seen=self.navigator.side_wall_seen if self.navigator else False,
            side_buffer_cm=SIDE_BUFFER_CM,
            last_side_clearance_cm=self.navigator.last_side_clearance_cm if self.navigator else None,
            opening_pose_cm=p if self.navigator and self.navigator.side_opening_found else None,
            mapping_complete=False,
            returned_to_origin=self.returned,
            awaiting_phase_2=False,
            turns=self.turns,
            observations=list(self.navigator.events) if self.navigator else [],
            path_legs=self.route.legs,
            trace=list(self.navigator.trace) if self.navigator else [],
            return_estimate_s=round(self.return_estimate, 3),
            timing_estimate_validated=False,
            resumed_from=self.resume_from,
            diagnostic_resume=self.resume_data is not None,
            prior_active_elapsed_s=self.resume_data["elapsed_s"] if self.resume_data else 0.,
            limitation="Contact survey: full junction coverage and calibrated wall geometry remain unresolved.",
        )
        if self.on_update:
            self.on_update(data)
        return data

    def run(self):
        prior = self.resume_data["elapsed_s"] if self.resume_data else 0.
        self.started = time.monotonic() - prior
        try:
            if config.ULTRASONIC_MOUNT_ANGLE_DEG != 90:
                raise RuntimeError("The ultrasonic sensor must face left.")
            devices = config.initialize(phase="mapping")["sensors"]
            initial = self.resume_data["pose_cm"] if self.resume_data else {"x": 0., "y": 0., "heading": 90.}
            self.odom = Odometer(**initial)
            self.navigator = ContactNavigator(
                self.odom, devices, self.started + self.time_limit,
                on_event=lambda event: self.snapshot("running", event["event"].replace("_", " ")),
            )
            if self.resume_data:
                self.navigator.events = list(self.resume_data["observations"])
                self.navigator.trace = list(self.resume_data["trace"])
            self.navigator.guard(allow_contact=self.resume_data is not None)
            self.snapshot("running", "Resuming the saved straight leg with the original origin."
                          if self.resume_data else "Starting straight from (0,0), facing north.")
            pending_resume = self.resume_data is not None
            while True:
                measured_start = self.odom.update()
                start = {"x": 0., "y": 0., "heading": 90.} if pending_resume else measured_start
                known_before = math.hypot(measured_start["x"], measured_start["y"]) if pending_resume else 0.
                pending_resume = False
                leg_heading = self.navigator.heading

                def should_return(pose, include_scan):
                    nav = self.navigator
                    model = self.route.estimate_home(
                        pose, nav.heading, active_start=start, active_heading=leg_heading,
                        drive_speed=FORWARD_DPS, turn_speed=TURN_DPS,
                        turn_tolerance=TURN_TOLERANCE_DEG,
                    )
                    # Keep the slowest observed model scaling from this run.
                    model *= max(nav.drive_scale, nav.turn_scale)
                    # Leave time to release the bumper if it is hit at the
                    # boundary of the time reserve.
                    model += drive_seconds(BACKUP_MIN_CM, BACKUP_DPS)
                    if include_scan:
                        model += (4 * turn_seconds(90, TURN_DPS, TURN_TOLERANCE_DEG) * nav.turn_scale
                                  + 4 * RANGE_SAMPLES * RANGE_SAMPLE_S)
                    self.return_estimate = model
                    return nav.clock() + model >= nav.deadline

                try:
                    report = self.navigator.contact_and_turn(
                        None if self.check_one_corner else should_return,
                        known_forward_before=known_before,
                        stop_when_left_open=self.stop_at_side_opening and bool(self.turns))
                except SideClearanceStop:
                    self.route.append(start, self.odom.pose(), leg_heading)
                    raise
                self.turns.append(report)
                self.route.append(start, self.odom.pose(), leg_heading)
                if report.get("side_opening"):
                    self.navigator.phase = "paused"
                    description = ("The left wall ended" if report["side_wall_seen"]
                                   else "The left side was already open at the start of this leg")
                    return self.snapshot(
                        "side_opening_check_complete",
                        description + ". Stopped at the sensed opening; position and route saved. "
                        "This could be a junction or the street exit."
                    )
                if self.check_one_corner:
                    return self.snapshot(
                        "motion_check_complete",
                        "Contact, backup and sensor-selected turn completed. Stopped for inspection."
                    )
                if report["return_due"] or (
                    self.return_after_turns is not None and len(self.turns) >= self.return_after_turns
                ):
                    self.route.go_home(self.navigator, drive_speed=FORWARD_DPS)
                    self.returned = True
                    checked_return = self.return_after_turns is not None and not report["return_due"]
                    return self.snapshot(
                        "return_check_complete" if checked_return else "incomplete",
                        ("Corner and return check completed. " if checked_return else "") +
                        "Returned to the origin and stopped. Route saved; full junction coverage "
                        "is not yet established. Phase 2 will not start automatically."
                    )
                self.snapshot("running", "Facing a sensed opening; continuing forward.")
        except SideClearanceStop as exc:
            if self.navigator:
                self.navigator.phase = "paused"
            return self.snapshot("clearance_stop", str(exc))
        except KeyboardInterrupt:
            self.snapshot("interrupted", "Operator stopped the run; observations saved.")
            raise
        except (RuntimeError, TimeoutError, OSError, ValueError) as exc:
            return self.snapshot("failed", str(exc))
        finally:
            config.stop_motors()
