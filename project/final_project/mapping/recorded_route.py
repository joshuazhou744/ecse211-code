"""Record traversed straight legs and reverse them without guessing a route."""
from __future__ import annotations
import math
from final_project import config, movement


def controlled_seconds(distance, maximum, minimum, gain, units_per_motor_degree, tolerance):
    """Integral of the configured speed controller, not a measured time bound."""
    distance = abs(distance)
    upper = min(distance, maximum / gain)
    lower = max(tolerance, minimum / gain)
    seconds = max(0., distance - maximum / gain) / (maximum * units_per_motor_degree)
    if upper > lower:
        seconds += math.log(upper / lower) / (gain * units_per_motor_degree)
    seconds += max(0., min(distance, minimum / gain) - tolerance) / (minimum * units_per_motor_degree)
    return seconds


def drive_seconds(distance, speed):
    return controlled_seconds(distance, speed, min(speed, config.MIN_DRIVE_SPEED_DPS),
                              config.DRIVE_KP, math.pi * config.WHEEL_RADIUS_CM / 180,
                              config.POSITION_TOLERANCE_CM)


def turn_seconds(angle, speed, tolerance):
    return controlled_seconds(angle, speed, min(speed, config.MIN_TURN_SPEED_DPS),
                              config.TURN_KP, 2 * config.WHEEL_RADIUS_CM / config.TRACK_WIDTH_CM,
                              tolerance)


def point(p):
    return {"x": float(p["x"]), "y": float(p["y"])}


class RecordedRoute:
    def __init__(self, origin=None):
        self.origin = point(origin or {"x": 0., "y": 0.})
        self.legs = []

    def append(self, start, end, heading):
        if math.hypot(end["x"] - start["x"], end["y"] - start["y"]) <= config.POSITION_TOLERANCE_CM:
            return
        expected = self.legs[-1]["end"] if self.legs else self.origin
        if math.hypot(expected["x"] - start["x"], expected["y"] - start["y"]) > config.MAP_POSITION_TOLERANCE_CM:
            raise RuntimeError("Recorded path is discontinuous; refusing to invent a connection.")
        self.legs.append({"start": point(start), "end": point(end), "heading_deg": heading % 360})

    def estimate_home(self, pose, heading, *, active_start=None, active_heading=None,
                      drive_speed, turn_speed, turn_tolerance):
        legs = list(self.legs)
        if active_start is not None:
            legs.append({"start": point(active_start), "end": point(pose),
                         "heading_deg": active_heading})
        seconds = 0.
        for leg in reversed(legs):
            distance = math.hypot(leg["end"]["x"] - leg["start"]["x"],
                                  leg["end"]["y"] - leg["start"]["y"])
            target = leg["heading_deg"]
            seconds += turn_seconds(movement.heading_error(target, heading), turn_speed, turn_tolerance)
            seconds += drive_seconds(distance, drive_speed)
            heading = target
        seconds += turn_seconds(movement.heading_error(90., heading), turn_speed, turn_tolerance)
        return seconds

    def go_home(self, navigator, *, drive_speed):
        """Backtrack each known leg; undo turns at the already used corner points.

        Reversing keeps the same body orientation on each straight leg. The
        front-facing bumper cannot detect new objects behind the robot; the
        previously travelled route must remain clear.
        """
        navigator.phase = "returning"
        navigator.event("returning_to_origin", recorded_legs=len(self.legs))
        for leg in reversed(self.legs):
            p = navigator.odom.update()
            if math.hypot(p["x"] - leg["end"]["x"], p["y"] - leg["end"]["y"]) > config.MAP_POSITION_TOLERANCE_CM:
                raise RuntimeError("Robot is not at the recorded return waypoint; stopped.")
            navigator._turn(leg["heading_deg"])
            navigator.phase = "returning"
            p = navigator.odom.update()
            theta = math.radians(leg["heading_deg"])
            dx, dy = p["x"] - leg["start"]["x"], p["y"] - leg["start"]["y"]
            distance = dx * math.cos(theta) + dy * math.sin(theta)
            cross_track = -dx * math.sin(theta) + dy * math.cos(theta)
            if distance < 0 or abs(cross_track) > config.MAP_POSITION_TOLERANCE_CM:
                raise RuntimeError("Return leg is not aligned with the recorded clear path.")
            navigator.event("reversing_recorded_leg", distance_cm=round(distance, 3),
                            destination_cm=leg["start"])
            navigator._prime_side_clearance()
            movement.drive_distance(
                -distance, navigator.odom, speed_dps=drive_speed,
                heading_reference_deg=leg["heading_deg"],
                timeout=max(config.CONTROL_DT, navigator.deadline - navigator.clock()),
                stop_when=lambda: navigator.guard(check_side=True),
            )
            navigator.guard(check_side=True)
            p = navigator.odom.update()
            if math.hypot(p["x"] - leg["start"]["x"], p["y"] - leg["start"]["y"]) > config.MAP_POSITION_TOLERANCE_CM:
                raise RuntimeError("Return did not reach the recorded waypoint; stopped.")
            navigator.event("return_waypoint_reached", destination_cm=leg["start"])
        navigator._turn(90.)
        p = navigator.odom.update()
        if math.hypot(p["x"] - self.origin["x"], p["y"] - self.origin["y"]) > config.MAP_POSITION_TOLERANCE_CM:
            raise RuntimeError("Return did not reach the origin.")
        config.stop_motors()
        navigator.phase = "paused"
        navigator.event("returned_to_origin")
