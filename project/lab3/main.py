import config
from odometer import Odometer
from navigation import navigate_and_deliver

# Edit waypoints here only.
WAYPOINTS = [(2, 2), (1, 1), (0, 1), (0, 2)]
USE_SAFEST = False


def main():
    try:
        config.initialize()
        config.stop_motors()
        config.stop_arm_motor()

        # Start at (0,0), facing +y, with four cubes loaded
        # and the delivery mechanism in its tested starting position.
        odom = Odometer(
            config.left_motor,
            config.right_motor,
            config.WHEEL_RADIUS,
            config.TRACK_WIDTH,
        )

        navigate_and_deliver(WAYPOINTS, odom, safest=True)
        odom.print_position()

    finally:
        config.stop_motors()
        config.stop_arm_motor()


if __name__ == "__main__":
    main()
