from utils.brick import configure_ports, Motor, EV3UltrasonicSensor, wait_ready_sensors
from utils.audio import play_object
import time

ultra = EV3UltrasonicSensor(1)
motor_right, motor_left = Motor('B'), Motor('C') # outer, inner


BAND_CENTER = 35
BAND_WIDTH = 2
MOTOR_LOW = 17
MOTOR_HIGH = 28
HARD_TURN_THRESHOLD = 6

wait_ready_sensors()
#play_obj = play_object("bangbang.wav", 0.0, 3.0)

while True:
    #if not play_obj.is_playing():
    	#play_obj = play_obj.play()
    distance = ultra.get_cm()
    print("distance: ", distance)
    if distance < BAND_CENTER - BAND_WIDTH: # too close to wall
        print("close to wall")
        if distance < HARD_TURN_THRESHOLD: # way too close to wall
            print("WAY TOO CLOSE")
            motor_left.set_power(-1*MOTOR_LOW)
            motor_right.set_power(-1*MOTOR_LOW)
            time.sleep(0.4)
            motor_left.set_power(MOTOR_LOW)
            motor_right.set_power(-1*MOTOR_LOW)
            time.sleep(0.3)
        else:
            motor_left.set_power(MOTOR_HIGH)
            motor_right.set_power(MOTOR_LOW)
            time.sleep(0.8)    
    elif distance > BAND_CENTER + BAND_WIDTH: # too far from wall
        print("far from wall, get closer")
        motor_right.set_power(MOTOR_HIGH)
        motor_left.set_power(MOTOR_LOW)
    else:
        print("at good distance")
        motor_left.set_power(MOTOR_LOW)
        motor_right.set_power(MOTOR_LOW)

    time.sleep(0.1)
       
