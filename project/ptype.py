from utils.brick import configure_ports, Motor, EV3UltrasonicSensor, wait_ready_sensors
from utils.audio import play_object
import time

ultra = EV3UltrasonicSensor(1)
motor_right, motor_left = Motor('B'), Motor('C') # outer, inner

BAND_CENTER = 35
POWER = 25
MAX_POWER = 35
HARD_TURN_THRESHOLD = 15

wait_ready_sensors()
play_obj = play_object("style.wav", 20.0, 0.25)

while True:
	if not play_obj.is_playing():
		play_obj = play_obj.wave_obj.play()
	distance = ultra.get_cm()
	error = distance - BAND_CENTER
	error_abs = min(BAND_CENTER, abs(error))
	new_power = min(MAX_POWER, POWER*(1+error_abs/20))
	print("distance: ", distance)
	#print("error: ", error_abs)
	#print("new power: ",  new_power)
	
	if error < 0: # within band cente
		print("too close to wall")
		if distance < HARD_TURN_THRESHOLD: # way too close to wall
		    print("WAY TOO CLOSE")
		    motor_left.set_power(-1*POWER)
		    motor_right.set_power(-1*POWER)
		    time.sleep(0.4)
		    motor_left.set_power(POWER)
		    motor_right.set_power(-1*POWER)
		    time.sleep(0.3)
		else:
		    motor_left.set_power(new_power)
		    motor_right.set_power(POWER)
	else: # outside of band center
		print("too far from wall")
		motor_right.set_power(new_power)
		motor_left.set_power(POWER)

	time.sleep(0.05)
