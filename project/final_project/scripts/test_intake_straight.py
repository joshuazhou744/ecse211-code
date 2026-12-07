"""Drive straight with the intake at its collection setting."""
from __future__ import annotations

import argparse
import math

from final_project import config, movement
from final_project.intake import Intake
from final_project.mapping.collection import COLLECTION_SPEED_DPS

STRAIGHT_TEST_DISTANCE_CM = 60.0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--distance-cm", type=float, default=STRAIGHT_TEST_DISTANCE_CM,
                        help="Forward travel distance in centimeters.")
    args = parser.parse_args(argv)
    if not math.isfinite(args.distance_cm) or args.distance_cm <= 0:
        parser.error("--distance-cm must be positive and finite.")

    intake = Intake()
    try:
        config.initialize(phase="collection", wait_sensors=False)
        print(f"Driving {args.distance_cm:g} cm at up to {COLLECTION_SPEED_DPS:g} DPS "
              f"with intake at {abs(config.INTAKE_POWER):g}% power.", flush=True)
        intake.start()
        movement.drive_distance(args.distance_cm, speed_dps=COLLECTION_SPEED_DPS)
    finally:
        config.stop_motors()


if __name__ == "__main__":
    main()
