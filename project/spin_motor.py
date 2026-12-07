from utils.brick import configure_ports, Motor, reset_brick
import time

if __name__ == "__main__":
	try:
		motor = Motor('B')
		print("motor inited")
		while True:
			motor.set_power(-50)
			print(str(motor.get_power()))
			time.sleep(0.1)
	except KeyboardInterrupt:
		print("\nprogram end")

