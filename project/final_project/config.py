"""Robot hardware configuration, calibration constants, and lifecycle helpers.

This module intentionally avoids importing ``utils.brick`` or ``brickpi3`` at
import time so it can be inspected and imported safely on development machines
without BrickPi3 hardware.
"""

from __future__ import annotations

import math
from typing import Any, Optional

# Hardware ports
LEFT_MOTOR_PORT = "C"
RIGHT_MOTOR_PORT = "B"
INTAKE_MOTOR_PORT = "D"
OUTTAKE_MOTOR_PORT = "A"
LEFT_LIGHT_LINE_SENSOR_PORT = 3
RIGHT_COLOR_LINE_SENSOR_PORT = 2
ULTRASONIC_SENSOR_PORT = 4
TOUCH_SENSOR_PORT = 1

# Sensor settings to calibrate on the assembled robot.
TOUCH_MIN_PRESS_S = 0.04  # Minimum stable press and release duration.
ULTRASONIC_MOUNT_ANGLE_DEG = 90.0  # Counterclockwise from forward, toward the left wall.
SENSOR_READY_TIMEOUT_S = 8.0

# Measured drive geometry and motor direction.
WHEEL_RADIUS_CM = 2.15
TRACK_WIDTH_CM = 20  # Left-to-right distance between wheel centers.
LEFT_MOTOR_INVERTED = True
RIGHT_MOTOR_INVERTED = True
INTAKE_POWER = -75
OUTTAKE_POWER = -50
OUTTAKE_SPEED_DPS = 405.0  # Outtake speed during collection drop-off.
OUTTAKE_DISCHARGE_TURNS = 9
INTAKE_MOTOR_INVERTED = INTAKE_POWER < 0
OUTTAKE_MOTOR_INVERTED = OUTTAKE_POWER < 0
OUTTAKE_ANGLE_DEG = 90  # Travel at the motor shaft, from closed to open.
OUTTAKE_POLL_INTERVAL_S = 0.005
OUTTAKE_POSITION_TOLERANCE_DEG = 2.0
OUTTAKE_SLOW_ZONE_DEG = 20.0
OUTTAKE_MIN_MOVING_POWER = 20.0
OUTTAKE_MOVE_TIMEOUT_S = 8.0
OUTTAKE_STALL_TIMEOUT_S = 1.5

# Line calibration (EV3 red on the left, NXT green on the right).
LEFT_LINE_THRESHOLD = 85
RIGHT_LINE_THRESHOLD = 360
WALL_DISTANCE_CM = 22.0  # Wall cutoff used by the legacy forward-facing mapper.
LIGHT_SENSOR_OFFSET = 2.5  # cm ahead of wheel axle; both light sensors must match
ULTRASONIC_FORWARD_OFFSET = 13.5  # Previous forward-facing mount.
MAP_MIN_SENSOR_CLEARANCE_CM = 1.0  # Remaining space ahead of the sensor at the target

# Ultrasonic batches: 10 readings at 10 Hz, then reject outliers and average.
US_SAMPLE_COUNT = 10
US_SAMPLE_INTERVAL_S = 0.1
US_MIN_INLIERS = 6
US_OUTLIER_TOLERANCE_CM = 2.0
US_MAD_MULTIPLIER = 3.0
US_MAX_STDDEV_CM = 3.0

# Mapping tolerances.
MAP_POSITION_TOLERANCE_CM = 2.0
MAP_HEADING_TOLERANCE_DEG = 2.0
LINE_APPROACH_MARGIN_CM = 0.7  # Start creeping this far before subsequent lines.
LINE_SEARCH_MAX_CM = 9.0  # Maximum distance from the expected grid line.
LINE_ALIGNMENT_POWER = 12
LINE_ALIGNMENT_TIMEOUT_S = 6.0
LINE_ALIGNMENT_MAX_ANGLE_DEG = 15.0
LINE_DARK_READINGS = 3

TILE_SIZE = 30.48  # cm, specified by the final-project handout

# Drive and turn controller settings.
DRIVE_MAX_POWER = 30
DRIVE_MIN_POWER = 20
HEADING_GAIN = 0.5
MAX_HEADING_CORRECTION = 6
DRIVE_SLOW_DISTANCE = 10.0
POSITION_TOLERANCE = 0.5
RIGHT_POWER_SCALE = 1.0
TURN_MAX_POWER = 20
TURN_MIN_POWER = 15
TURN_SLOW_ANGLE = 30.0
ANGLE_TOLERANCE = 0.5

# Defaults for the current encoder-speed controller.
DRIVE_SPEED_DPS = 240.0
TURN_SPEED_DPS = 160.0
MIN_DRIVE_SPEED_DPS = 60.0
MIN_TURN_SPEED_DPS = 45.0
DRIVE_POWER = DRIVE_MAX_POWER
TURN_POWER = TURN_MAX_POWER
CONTROL_DT = 0.02
POSITION_TOLERANCE_CM = POSITION_TOLERANCE
HEADING_TOLERANCE_DEG = ANGLE_TOLERANCE
HEADING_HOLD_KP = 3.5
DRIVE_KP = 22.0
TURN_KP = 3.0

# ---------------------------------------------------------------------------
# Runtime hardware state (populated lazily by initialize())
# ---------------------------------------------------------------------------
_REQUIRED_DRIVE_CONSTANTS = (
    "LEFT_MOTOR_PORT",
    "RIGHT_MOTOR_PORT",
    "WHEEL_RADIUS_CM",
    "TRACK_WIDTH_CM",
)

_phase: str | None = None
_left_motor: Any = None
_right_motor: Any = None
_intake_motor: Any = None
_outtake_motor: Any = None
_sensors: dict[str, Any] = {}


def missing_constants(names: Optional[tuple[str, ...]] = None) -> list[str]:
    """Return names of configuration constants that are still ``None``."""
    target_names = names if names is not None else _REQUIRED_DRIVE_CONSTANTS
    return [name for name in target_names if globals().get(name) is None]


def is_initialized() -> bool:
    """Return True if robot hardware has been initialized."""
    return _phase is not None


def active_phase() -> str | None:
    """Return the hardware mode selected for this run."""
    return _phase


def require_initialized() -> None:
    """Raise ``RuntimeError`` if :func:`initialize` has not been called."""
    if not is_initialized():
        raise RuntimeError(
            "Robot hardware is not initialized. Call final_project.config.initialize() first."
        )


def get_left_motor() -> Any:
    """Return the initialized left :class:`DriveMotor`."""
    require_initialized()
    return _left_motor


def get_right_motor() -> Any:
    """Return the initialized right :class:`DriveMotor`."""
    require_initialized()
    return _right_motor


def get_intake_motor() -> Any:
    """Return the initialized intake :class:`DriveMotor`, or ``None`` if unconfigured."""
    require_initialized()
    return _intake_motor


def get_outtake_motor() -> Any:
    """Return the initialized outtake :class:`DriveMotor`, or ``None`` if unconfigured."""
    require_initialized()
    return _outtake_motor


def get_sensors() -> dict[str, Any]:
    """Return dictionary of initialized sensor wrappers."""
    require_initialized()
    return dict(_sensors)


def initialize(
    *,
    phase: str = "drive",
    reset_encoders: bool = True,
    wait_sensors: bool = True,
    require_drive: bool = True,
    mapping_line_sensors: bool = True,
) -> dict[str, Any]:
    """Connect the devices for drive, mapping, or collection in a fresh run."""
    global _phase, _left_motor, _right_motor, _intake_motor, _outtake_motor, _sensors

    if phase not in ("drive", "mapping", "collection"):
        raise ValueError(f"Unknown hardware phase: {phase!r}")
    if _phase is not None and _phase != phase:
        raise RuntimeError(f"Hardware is already initialized for {_phase}. Start a new run for {phase}.")

    if _phase is None:
        motor_ports = {"left_motor": LEFT_MOTOR_PORT, "right_motor": RIGHT_MOTOR_PORT}
        if not require_drive:
            motor_ports = {name: port for name, port in motor_ports.items() if port is not None}
        if phase == "collection":
            motor_ports.update(intake_motor=INTAKE_MOTOR_PORT, outtake_motor=OUTTAKE_MOTOR_PORT)

        sensor_ports = {}
        if phase == "mapping":
            sensor_ports = {
                "ultrasonic": ULTRASONIC_SENSOR_PORT,
                "touch": TOUCH_SENSOR_PORT,
            }
        if phase == "collection":
            # Collection reuses the floor tape sensors for the origin-to-entry
            # approach, but deliberately leaves the touch sensor disconnected.
            sensor_ports = {
                "left_line": LEFT_LIGHT_LINE_SENSOR_PORT,
                "right_line": RIGHT_COLOR_LINE_SENSOR_PORT,
            }
            if ULTRASONIC_SENSOR_PORT is not None and ULTRASONIC_MOUNT_ANGLE_DEG == 90:
                sensor_ports["ultrasonic"] = ULTRASONIC_SENSOR_PORT
        elif phase == "mapping" and mapping_line_sensors:
            sensor_ports.update(left_line=LEFT_LIGHT_LINE_SENSOR_PORT, right_line=RIGHT_COLOR_LINE_SENSOR_PORT)

        _validate_ports(motor_ports, ("A", "B", "C", "D"))
        _validate_ports(sensor_ports, (1, 2, 3, 4))
        if require_drive and any(
            value is None or not math.isfinite(value) or value <= 0
            for value in (WHEEL_RADIUS_CM, TRACK_WIDTH_CM)
        ):
            raise RuntimeError("Set positive WHEEL_RADIUS_CM and TRACK_WIDTH_CM in config.py.")

        from utils import brick
        from final_project.drive import DriveMotor
        from final_project.sensors import LineSensor, UltrasonicSensor, wait_ready_sensors
        from final_project.touch import TouchSensor

        if type(brick.BP).__module__.endswith("dummy"):
            raise RuntimeError("Real BrickPi hardware is unavailable")

        inversions = {
            "left_motor": LEFT_MOTOR_INVERTED,
            "right_motor": RIGHT_MOTOR_INVERTED,
            "intake_motor": INTAKE_MOTOR_INVERTED,
            "outtake_motor": OUTTAKE_MOTOR_INVERTED,
        }
        motors = {
            name: DriveMotor(port, inverted=inversions[name], lazy=False)
            for name, port in motor_ports.items()
        }
        if reset_encoders:
            for name in ("left_motor", "right_motor"):
                if name in motors:
                    motors[name].reset_encoder()

        sensors = {}
        if sensor_ports:
            if "ultrasonic" in sensor_ports:
                sensors["ultrasonic"] = UltrasonicSensor(sensor_ports["ultrasonic"], lazy=False)
            if "touch" in sensor_ports:
                sensors["touch"] = TouchSensor(sensor_ports["touch"], lazy=False)
            if "left_line" in sensor_ports:
                sensors["left_line"] = LineSensor(
                    sensor_ports["left_line"], channel=0, threshold=LEFT_LINE_THRESHOLD, lazy=False
                )
                sensors["right_line"] = LineSensor(
                    sensor_ports["right_line"], nxt=True, channel=1,
                    threshold=RIGHT_LINE_THRESHOLD, lazy=False
                )
            if wait_sensors:
                wait_ready_sensors(sensors.values())

        _left_motor = motors.get("left_motor")
        _right_motor = motors.get("right_motor")
        _intake_motor = motors.get("intake_motor")
        _outtake_motor = motors.get("outtake_motor")
        _sensors = sensors
        _phase = phase

    return {
        "left_motor": _left_motor,
        "right_motor": _right_motor,
        "intake_motor": _intake_motor,
        "outtake_motor": _outtake_motor,
        "sensors": dict(_sensors),
    }


def _validate_ports(ports: dict, allowed: tuple) -> None:
    for device, port in ports.items():
        if type(port) is not type(allowed[0]) or port not in allowed:
            raise RuntimeError(f"Invalid port for {device}: {port!r}. Expected one of {allowed}.")
    if len(set(ports.values())) != len(ports):
        raise RuntimeError(f"Devices must use distinct ports: {ports}")


def stop_motors() -> None:
    """Safely stop all initialized motors.

    Always safe to call in ``finally`` blocks, including in simulation/demo
    mode or on machines without BrickPi3 hardware.
    """
    for motor in (_left_motor, _right_motor, _intake_motor, _outtake_motor):
        if motor is None:
            continue
        try:
            motor.stop()
        except Exception:
            try:
                motor.float_motor()
            except Exception:
                pass


def reset_state() -> None:
    """Stop motors and clear cached hardware handles (primarily for tests)."""
    global _phase, _left_motor, _right_motor, _intake_motor, _outtake_motor, _sensors
    stop_motors()
    _phase = None
    _left_motor = None
    _right_motor = None
    _intake_motor = None
    _outtake_motor = None
    _sensors = {}
