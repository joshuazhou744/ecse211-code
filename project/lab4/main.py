import config
from odometer import Odometer
from navigation import navigate_and_deliver
from movement import drive_distance, turn_to
from navigation import navigate_shortest, navigate_safest
from delivery import drop_cube
import time
'''
WAYPOINTS = [
	(0, 1),
	(1, 1), 
	(1, 2), 
	(2, 2)
]
'''

def main():
	try:
#		if len(WAYPOINTS) != 4:
#			raise ValueError("need correct number of waypoints")

		config.initialize()
		config.stop_motors()
		config.stop_arm_motor()

		odom = Odometer(
			config.left_motor,
			config.right_motor,
			config.WHEEL_RADIUS,
			config.TRACK_WIDTH
			)
		
#		navigate_and_deliver(WAYPOINTS, odom)
		navigate_shortest([(2,2)], odom)
		drive_distance(8, odom)
		drop_cube(0)
		time.sleep(3)

		navigate_shortest([(1, 1)], odom)
		drive_distance(18, odom)
		drop_cube(1)
		time.sleep(3)
		#turn_to(110, odom, timeout=300)
		navigate_shortest([(0, 1)], odom)
		drive_distance(16, odom)
		drop_cube(2)
		time.sleep(3)
                
		navigate_shortest([(0, 2)], odom)
		drive_distance(15, odom)
		drop_cube(3)
		time.sleep(3)
		#drive_distance(15, odom)
		#turn_to(90, odom)

		x, y, theta = odom.get_position()
		print(f"Final: x={x:.2f} cm, y={y:.2f} cm, theta={theta:.2f}°")
	finally:
		config.stop_motors()
		config.stop_arm_motor()

if __name__ == "__main__":
    main()
