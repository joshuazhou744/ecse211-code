import config
import time

def rotate_arm(degrees, timeout=10):
	#rotates arm
	target = config.arm_motor.get_position() + degrees
	deadline = time.monotonic() + timeout
	
	try:
		while True:
			position = config.arm_motor.get_position()
			error = target - position
			
			if abs(error) <= config.ARM_ANGLE_TOLERANCE:
				break

			if time.monotonic() >= deadline:
				raise TimeoutError("rotation did not complrete")

			fraction = min(abs(error) / config.ARM_SLOW_ANGLE, 1.0)
			power = config.ARM_MIN_POWER + (
				config.ARM_MAX_POWER - config.ARM_MIN_POWER
			) * fraction

			if error < 0:
				power = -power
			
			config.arm_motor.set_power(power)
			time.sleep(0.01)
	finally:
		config.stop_arm_motor()
		time.sleep(0.1)

def drop_cube(drop_number):
	#drops cube
	if drop_number < 0 or drop_number >= len(config.ARM_DROP_ROTATIONS):
		raise ValueError("invalid drop number")

	rotate_arm(config.ARM_DROP_ROTATIONS[drop_number])
