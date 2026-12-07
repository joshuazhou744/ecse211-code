"""Drive forward until stopped and plot wheel odometry in the workbench."""
from __future__ import annotations

import argparse
import json
import time

from final_project import config
from final_project.mapping.left_sonar import LeftSonarBackend
from final_project.mapping.results import ODOMETRY_CALIBRATION_PATH, save_result
from final_project.mapping.traversal import TraversalRun

FORWARD_SPEED_DPS = 150.0
MAP_UPDATE_INTERVAL_S = 0.5
ALIGNMENT_TIMEOUT_S = 20.0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--hardware", action="store_true", help="Enable robot motion.")
    args = parser.parse_args(argv)
    if not args.hardware:
        parser.error("--hardware is required to move the robot.")

    def publish(result):
        result["scenario"] = "odometry-calibration"
        save_result(result, ODOMETRY_CALIBRATION_PATH)
        print("@robot " + json.dumps({"pose": result["pose"]}), flush=True)

    route = TraversalRun(trajectory_path=None, on_update=publish)
    route.started = time.monotonic()
    summary = f"Driving forward. Map bias: {route.map_heading_bias_deg:+g}°. Press Stop to finish."
    status, exit_code = "complete", 0
    try:
        alignment = LeftSonarBackend()
        route.snapshot("running", "Aligning on the origin tape.")
        alignment.start(time.monotonic() + ALIGNMENT_TIMEOUT_S, origin_only=True)
        touch = alignment.sensors["touch"]
        route.odom = alignment.odom
        route.odom.reset(heading=90.)
        route.drawing_street = True
        route.odom.set_update_observer(route._observe_odometry)
        route.snapshot("running", summary)
        print(summary, flush=True)
        next_update = time.monotonic() + MAP_UPDATE_INTERVAL_S
        config.get_left_motor().set_dps(FORWARD_SPEED_DPS)
        config.get_right_motor().set_dps(FORWARD_SPEED_DPS)

        while True:
            bumper = touch.read_raw()
            if bumper is None:
                raise RuntimeError("Bumper reading unavailable during the test drive.")
            if bumper:
                summary = "Stopped on bumper contact."
                break
            route.odom.update()
            now = time.monotonic()
            if now >= next_update:
                route.snapshot("running", summary)
                next_update = now + MAP_UPDATE_INTERVAL_S
            time.sleep(config.CONTROL_DT)
    except KeyboardInterrupt:
        status, exit_code, summary = "interrupted", 130, "Stopped by operator."
    except (RuntimeError, OSError, ValueError) as exc:
        status, exit_code, summary = "failed", 1, str(exc)
    finally:
        config.stop_motors()
        if route.odom is not None:
            route.odom.set_update_observer(None)

    route.snapshot(status, summary)
    print(summary, flush=True)
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
