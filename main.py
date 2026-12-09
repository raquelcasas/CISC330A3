from Needle_Calibration.needle_calibration import main as run_needle_calibration
from Robot_Kinematics.robot_kinematics import main as run_robot_kinematics


def main() -> None:
    run_robot_kinematics()
    run_needle_calibration()


if __name__ == "__main__":
    main()