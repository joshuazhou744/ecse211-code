from utils.brick import configure_ports, Motor, wait_ready_sensors, EV3ColorSensor, NXTColorSensor
from utils.audio import play_object                                                                                                               
import time
import math

left_motor = Motor('C')
right_motor = Motor('B')
left_sensor = EV3ColorSensor(4)
right_sensor = NXTColorSensor(3)

WHEEL_RADIUS = 2.1
WHEEL_RADIUS_FLOAT = 2.16
TRACK_WIDTH_FLOAT = 12.25
TRACK_WIDTH = 12.25
LEFT_TRIM = 1.025

SENSOR_OFFSET = 5.0
TILE_SIZE = 30.48

LINE_THRESHOLD = 25
DRIVE_SPEED = 100
TURN_SPEED = 80
ALIGN_SPEED = 30

print("Ititializing sensors...")
wait_ready_sensors(True)
time.sleep(0.5)
print("Sensors Ready")

x_pos = 0.0
y_pos = 0.0
theta_deg = 0.0

prev_left_deg = 0.0
prev_right_deg = 0.0
encoders_initialized = False

def update_odometer():
	global x_pos, y_pos, theta_deg, prev_left_deg, prev_right_deg, encoders_initialized
	
	cur_left_deg = left_motor.get_position()
	cur_right_deg = right_motor.get_position()

	if not encoders_initialized:
		prev_left_deg = cur_left_deg
		prev_right_deg = cur_right_deg
		encoders_initialized = True
		return
	
	d_left_deg = cur_left_deg - prev_left_deg
	d_right_deg = cur_right_deg - prev_right_deg
	
	prev_left_deg = cur_left_deg
	prev_right_deg = cur_right_deg

	d_left = (math.pi * WHEEL_RADIUS * d_left_deg) / 180.0
	d_right = (math.pi * WHEEL_RADIUS * d_right_deg) / 180.0

	d_center = (d_left + d_right) / 2.0

	d_theta_rad = (d_left - d_right) / TRACK_WIDTH
	
	current_theta_rad = math.radians(theta_deg)
	mid_theta_rad = current_theta_rad + (d_theta_rad / 2.0)

	x_pos += d_center * math.sin(mid_theta_rad)
	y_pos += d_center * math.cos(mid_theta_rad)

	theta_deg = (theta_deg + math.degrees(d_theta_rad)) % 360.0

	print("X: ", x_pos, " cm")
	print("Y: ", y_pos, " cm")
	print("Theta:", theta_deg)
	
	
	#print(f"L: {left_sensor.get_value()} | R: {right_sensor.get_value()}")

def print_odometer():
	print("X:", x_pos, " Y:", y_pos, "Theta:", theta_deg)

def float_motors():
	left_motor.float_motor()
	right_motor.float_motor()
	
	try:
		while(True):
			update_odometer()
			time.sleep(1.0)
	except KeyboardInterrupt:
		print("\nExiting float_motors")

def is_line(sensor, side):
	val = sensor.get_value()
	if not isinstance(val, (list,tuple)):
		return False
	
	if side == "left":
		#if val[1] < 30 or val[1] > 900:
			#return False
		return (val[0] < 130)

	elif side == "right":
		#if val[0] < 30 or val[0] > 900:
			#return False
		return (val[1] < 510)
	
	return False

def drive_distance(distance_cm, speed=DRIVE_SPEED, expected_theta=None):
	global theta_deg, x_pos, y_pos

	target_deg_right = int((distance_cm / (math.pi * WHEEL_RADIUS)) * 180.0)	
	target_deg_left = int(target_deg_right * LEFT_TRIM)
	
	start_left = left_motor.get_position()
	start_right = right_motor.get_position()

	left_motor.set_limits(dps=speed * LEFT_TRIM)
	right_motor.set_limits(dps=speed)

	left_motor.set_position_relative(target_deg_left)
	right_motor.set_position_relative(target_deg_right)

	max_duration = (max(target_deg_right, target_deg_left) / float(speed)) + 1.5
	start_time = time.time()
	last_line_time = 0.0

	while (time.time() - start_time) < max_duration:
		update_odometer()
	
		rem_l = abs(left_motor.get_position() - (start_left + target_deg_left))
		rem_r = abs(right_motor.get_position() - (start_right + target_deg_right))
	
		if rem_l <= 12 and rem_r <= 12:
			break

		if (time.time() - last_line_time) > 1:
		#if True:
			left_hit = is_line(left_sensor, side="left")
			right_hit = is_line(right_sensor, side="right")
	
			if left_hit != right_hit:	
				print("BLACK SEEN")
				left_motor.set_power(0)
				right_motor.set_power(0)
				time.sleep(0.3)
				update_odometer()

				left_motor.set_limits(dps=ALIGN_SPEED)
				right_motor.set_limits(dps=ALIGN_SPEED)
				align_timeout = time.time() + 0.8
				aligned = False
				if left_hit and not right_hit:
					print("LEFT SEEN")
					left_motor.set_power(0)
					right_motor.set_power(12)
					while time.time() < align_timeout:
						update_odometer()
						if is_line(right_sensor, side="right"):
							aligned = True
							break
						time.sleep(0.005)
				elif right_hit and not left_hit:
					print("RIGHT SEEN")
					left_motor.set_power(12)
					right_motor.set_power(0)
					while time.time() < align_timeout:
						update_odometer()
						if is_line(left_sensor, side="left"):
							aligned = True
							break
						time.sleep(0.005)
	
	
				left_motor.set_power(0)
				right_motor.set_power(0)
				time.sleep(0.1)
				update_odometer()

				if aligned and expected_theta is not None:
					theta_deg = float(expected_theta)

				if expected_theta is not None:
					theta_deg = float(expected_theta)
					if expected_theta in [0.0, 360.0]:
						grid_y = round((y_pos + SENSOR_OFFSET) / TILE_SIZE) * TILE_SIZE
						y_pos = grid_y - SENSOR_OFFSET
					elif expected_theta == 90.0:
						grid_x = round((x_pos + SENSOR_OFFSET) / TILE_SIZE) * TILE_SIZE
						x_pos = grid_x - SENSOR_OFFSET
					elif expected_theta == 180.0:
						grid_y = round((y_pos - SENSOR_OFFSET) / TILE_SIZE) * TILE_SIZE
						y_pos = grid_y + SENSOR_OFFSET
					elif expected_theta == 270.0:
						grid_x = round((x_pos - SENSOR_OFFSET) / TILE_SIZE) * TILE_SIZE
						x_pos = grid_x + SENSOR_OFFSET

				last_line_time = time.time()

			left_motor.set_limits(dps=int(speed * LEFT_TRIM))
			right_motor.set_limits(dps=speed)
			left_motor.set_position(start_left + target_deg_left)
			right_motor.set_position(start_right + target_deg_right)

			#last_line_time = time.time()

		time.sleep(0.01)
	
	left_motor.set_power(0)
	right_motor.set_power(0)
	time.sleep(0.01)
	update_odometer()


def turn_in_place(turn_angle_deg, speed=TURN_SPEED):
	arc_len = (math.pi * TRACK_WIDTH * abs(turn_angle_deg)) / 360.0
	motor_deg = (arc_len / (math.pi * WHEEL_RADIUS)) * 180.0

	start_left = left_motor.get_position()
	start_right = right_motor.get_position()
	
	if turn_angle_deg > 0:
		direction = 1
	else:
		direction = -1

	left_motor.set_limits(dps=speed)
	right_motor.set_limits(dps=speed)
	left_motor.set_position(start_left + (direction * motor_deg))
	right_motor.set_position(start_right - (direction * motor_deg))

	max_duration = (motor_deg / float(speed)) + 1.5
	start_time = time.time()
	
	while (time.time() -start_time) < max_duration:
		update_odometer()
	
		rem_l = abs(left_motor.get_position() - (start_left + direction * motor_deg))
		rem_r = abs(right_motor.get_position() - (start_right - direction * motor_deg))

		if rem_l <= 12 and rem_r <= 12:
			break
		time.sleep(0.01)

	left_motor.set_power(0)
	right_motor.set_power(0)
	time.sleep(0.3)
	update_odometer()


def square_drive():
	side = 0
	state = "DRIVE"
	side_length = 3 * TILE_SIZE
	cardinal_angles = [0.0, 90.0, 180.0, 270.0]	

	while side < 4:
		if state =="DRIVE":
			print(f"\n---Side: {side + 1}/4 ---")
			
			drive_distance(side_length, expected_theta=cardinal_angles[side])
			state = "TURN"
		
		elif state == "TURN":
			turn_in_place(90.0)
			side += 1
			state = "DRIVE"

	print_odometer()
	time.sleep(0.05)


if __name__ == "__main__":
	try:
		#while True:
			#left_val = left_sensor.get_value()
			#right_val = right_sensor.get_value()
			#print(f"L: {left_val} | R: {right_val}")
			#time.sleep(0.1)

		print("\nSelect Mode:")
		print("1: Float Motors")
		print("2: Square")
		choice = input("enter 1 or 2: ".strip())

		if choice == "1":
			TRACK_WIDTH = TRACK_WIDTH_FLOAT
			WHEEL_RADIUS = WHEEL_RADIUS_FLOAT
			float_motors()
		elif choice == "2":
			square_drive()
		else:
			print("invalid input")
	
	except KeyboardInterrupt:
		left_motor.set_power(0)
		right_motor.set_power(0)
		print("\nprogram end")


