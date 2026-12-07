"""Follow the wall to one corner, back up straight, then turn while driving forward."""
from __future__ import annotations

import argparse
import math
from functools import partial

from final_project import config, movement
from final_project.mapping.contact_motion import FrontContact, TURN_TOLERANCE_DEG
from final_project.mapping.traversal import TraversalNavigator, TraversalRun

# Edit these defaults for each trial. Radius is measured from the axle midpoint.
BACKUP_CM = 18.0
TURN_RADIUS_CM = 18.0
ARC_SPEED_DPS = 105.0  # Outer wheel speed.
ARC_ANGLE_DEG = 90.0
ARC_STALL_TIMEOUT_S = 2.0


class ForwardTurnNavigator(TraversalNavigator):
    def __init__(self, *args, backup_cm, radius_cm, **kwargs):
        super().__init__(*args, corner_turn_deg=ARC_ANGLE_DEG, **kwargs)
        self.backup_cm = backup_cm
        self.radius_cm = radius_cm

    def back_up(self, known_forward_cm, *, heading_reference=None):
        return super().back_up(
            known_forward_cm, heading_reference=heading_reference, distance_cm=self.backup_cm
        )

    def scan_and_face_opening(self):
        if self.contact_corner_direction() is None:
            raise RuntimeError("No clear corner classification from the contact readings. Stopped before turning.")
        return super().scan_and_face_opening()

    def inspect_open_area(self, known_forward_cm):
        raise RuntimeError("Reached an open area before a confirmed corner. Calibration stopped.")

    def turn_corner(self, target):
        start = self.odom.update()["heading"]
        delta = movement.heading_error(target, start)
        direction = 1 if delta > 0 else -1
        half_track = config.TRACK_WIDTH_CM / 2
        inner = ARC_SPEED_DPS * (self.radius_cm - half_track) / (self.radius_cm + half_track)
        left_dps, right_dps = (inner, ARC_SPEED_DPS) if direction > 0 else (ARC_SPEED_DPS, inner)
        left, right = config.get_left_motor(), config.get_right_motor()
        self.event("calibration_forward_arc", radius_cm=self.radius_cm,
                   relative_turn_deg=delta, left_dps=left_dps, right_dps=right_dps)
        best_progress, last_progress = 0.0, self.clock()
        try:
            while True:
                heading = self.odom.update()["heading"]
                self.guard()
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
        self.event("calibration_arc_complete", actual_turn_deg=movement.heading_error(self.heading, start))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--hardware", action="store_true", help="Enable robot motion.")
    parser.add_argument("--backup-cm", type=float, default=BACKUP_CM, help="Straight reverse distance.")
    parser.add_argument("--radius-cm", type=float, default=TURN_RADIUS_CM, help="Forward arc radius at the axle midpoint.")
    args = parser.parse_args(argv)
    if not args.hardware:
        parser.error("Select --hardware to run the motion test.")
    if not math.isfinite(args.backup_cm) or args.backup_cm <= 0:
        parser.error("Backup distance must be positive and finite.")
    if not math.isfinite(args.radius_cm) or args.radius_cm <= config.TRACK_WIDTH_CM / 2:
        parser.error(f"Radius must be greater than {config.TRACK_WIDTH_CM / 2:g} cm so both wheels drive forward.")
    if not math.isfinite(ARC_SPEED_DPS) or ARC_SPEED_DPS <= 0 or not TURN_TOLERANCE_DEG < ARC_ANGLE_DEG < 180:
        parser.error("Set a positive outer wheel speed and an arc angle between the turn tolerance and 180°.")

    def log(result):
        print(result["summary"], flush=True)

    run = TraversalRun(
        on_update=log, trajectory_path=None, stop_after_corner=True,
        navigator_factory=partial(ForwardTurnNavigator, backup_cm=args.backup_cm, radius_cm=args.radius_cm),
    )
    return 0 if run.run()["status"] == "motion_check_complete" else 1


if __name__ == "__main__":
    raise SystemExit(main())
