import config
from delivery import drop_cube

def main():
	config.initialize()
	config.stop_motors()
	config.stop_arm_motor()

	drop_number = 0

	print("testing")
	print("pres space then enter to rotat, type q then enter to stop")

	try:
		while drop_number < len(config.ARM_DROP_ROTATIONS):
			command = input(">")
			
			if command == " " or command.isspace():
				degrees = config.ARM_DROP_ROTATIONS[drop_number]
				print(
					f"rotation {drop_number +1}/4: "
					f"moving {degrees:.1f} degrees"
				)
				drop_cube(drop_number)
				drop_number += 1
				print("Doney boy")

			elif command.lower() == "q":
				break
			else:
				print("Continue with space")

		if drop_number == len(config.ARM_DROP_ROTATIONS):
			print("Done")
	finally:
		config.stop_arm_motor()
		config.stop_motors()

if __name__ == "__main__":
	main()
