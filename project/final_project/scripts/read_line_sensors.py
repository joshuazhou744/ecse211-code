"""Read and print live values from the configured line/color sensors."""

from __future__ import annotations

import argparse
import sys
import time
from typing import Optional

from final_project import config
from final_project.sensors import ColorSensor, wait_ready_sensors


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Sample left and right line sensors and print RGB/intensity readings."
    )
    parser.add_argument(
        "--samples",
        type=int,
        default=20,
        help="Number of samples to read (0 for continuous until stopped).",
    )
    parser.add_argument(
        "--interval",
        type=float,
        default=2.0,
        help="Delay in seconds between samples (default: 2).",
    )
    parser.add_argument(
        "--threshold",
        type=float,
        default=None,
        help="Optional dark-line intensity threshold override.",
    )
    return parser


def main(argv: Optional[list[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    if args.samples < 0:
        parser.error("--samples must be >= 0")
    if args.interval <= 0:
        parser.error("--interval must be > 0")

    sensors = {
        "left": (
            ColorSensor(config.LEFT_LIGHT_LINE_SENSOR_PORT, lazy=False),
            0, config.LEFT_LINE_THRESHOLD,
        ),
        "right": (
            ColorSensor(config.RIGHT_COLOR_LINE_SENSOR_PORT, nxt=True, lazy=False),
            1, config.RIGHT_LINE_THRESHOLD,
        ),
    }

    wait_ready_sensors(sensor for sensor, _, _ in sensors.values())

    count = 0
    try:
        while args.samples == 0 or count < args.samples:
            count += 1
            parts: list[str] = [f"sample={count}"]
            for name, (sensor, channel, configured_threshold) in sensors.items():
                rgb = sensor.read_rgb()
                if rgb is None:
                    parts.append(f"{name}=None")
                else:
                    intensity = rgb[channel]
                    threshold = configured_threshold if args.threshold is None else args.threshold
                    dark_tag = " [DARK]" if intensity <= threshold else " [LIGHT]"
                    rgb_str = f"rgb=({rgb[0]:.0f},{rgb[1]:.0f},{rgb[2]:.0f})"
                    parts.append(f"{name}: {rgb_str} intensity={intensity:.1f}{dark_tag}")
            print(" | ".join(parts), flush=True)
            if args.samples == 0 or count < args.samples:
                time.sleep(args.interval)
    finally:
        config.stop_motors()
    return 0


if __name__ == "__main__":
    sys.exit(main())
