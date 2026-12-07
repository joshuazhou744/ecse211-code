from utils.brick import configure_ports, Motor, wait_ready_sensors, EV3ColorSensor
from utils.audio import play_object                                                                                                               
import  time
import math

WHEEL_RADIUS = 2.3
TRACK_WIDTH = 12.1

def float_motors():
	#play_obj = play_object("style.wav", 25.0, 3.0)
	#if not play_obj.is_playing():
		#play_obj = play_obj.play()
	motor_left.float_motor()
	motor_right.float_motor()

	motor_right.reset_encoder()
	motor_right.reset_position()
	motor_left.reset_encoder()
	motor_left.reset_position()
	
	
	while(True):
		print("color")
		print(color.get_rgb())
		print("light")
		print(light.get_rgb())
		right = float(motor_right.get_encoder())
		left = float(motor_left.get_encoder())
		print("right encoder: ", right)
		print("left encoder: ", left)
		update_odometer(right, left)
		time.sleep(1)

def update_odometer(current_right, current_left):
	global theta, prev_left, prev_right
	if prev_left is None or prev_right is None:
		prev_left = current_left
		prev_right = current_right
		return

	d_left = current_left - prev_left
	d_right = current_right - prev_right
	prev_left = current_left
	prev_right = current_right

	delta_theta = (WHEEL_RADIUS / TRACK_WIDTH) * (d_left - d_right)
	theta = (theta + delta_theta) % 360.0
	print(theta)

def square_driver():
	motor_left.set_power(40)
	motor_right.set_power(40)
	time.sleep(0.1)

if __name__ == "__main__":
	color = EV3ColorSensor(3)
	light = EV3ColorSensor(4)
	motor_right, motor_left = Motor('B'), Motor('C')
	
	prev_left, prev_right, theta = None, None, 0.0
	#float_motors()
	while True:
		square_driver()

