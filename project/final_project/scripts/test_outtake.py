"""Run collection's encoder-counted outtake discharge and drive-wheel jog."""
from final_project import config
from final_project.mapping.collection import discharge_with_jog
from final_project.odometer import Odometer


def main():
    try:
        config.initialize(phase="collection", wait_sensors=False)
        print(f"Testing outtake for {config.OUTTAKE_DISCHARGE_TURNS} turns at "
              f"{config.OUTTAKE_SPEED_DPS:g} DPS.", flush=True)
        discharge_with_jog(Odometer())
        print("Outtake test complete.", flush=True)
    finally:
        config.stop_motors()


if __name__ == "__main__":
    main()
