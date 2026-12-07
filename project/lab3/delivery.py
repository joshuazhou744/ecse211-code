import time
import config


def rotate_arm(degrees):
    """Rotate relative to the arm's current encoder position."""
    target = config.arm_motor.get_position() + degrees

    try:
        while True:
            current = config.arm_motor.get_position()
            error = target - current

            if abs(error) <= config.ARM_ANGLE_TOLERANCE:
                break

            fraction = min(abs(error) / config.ARM_SLOW_ANGLE, 1.0)
            power = (
                config.ARM_MIN_POWER
                + (config.ARM_MAX_POWER - config.ARM_MIN_POWER)
                * fraction
            )

            config.arm_motor.set_power(power if error > 0 else -power)
            time.sleep(0.01)

    finally:
        config.stop_arm_motor()


def drop_cube(drop_number):
    """drop_number is 0, 1, 2, or 3."""
    if not 0 <= drop_number < len(config.ARM_DROP_ROTATIONS):
        raise ValueError("Invalid cube number")

    config.stop_motors()
    rotate_arm(config.ARM_DROP_ROTATIONS[drop_number])
    time.sleep(config.DELIVERY_SETTLE_TIME)
