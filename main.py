from Needle_Calibration.needle_calibration import main as run_needle_calibration
from Robot_Kinematics.robot_kinematics import main as run_robot_kinematics


def main() -> None:
    run_robot_kinematics()
    run_needle_calibration()


if __name__ == "__main__":
    main()


#
# from MRI_to_Robot_Transform.main import main as run_mri_to_robot_transform
# from Workspace.main import main as run_workspace
# from Maximum_Targeting_Error.main import main as run_maximum_targeting_error
# from Marker_Localization.main import main as run_marker_localization
# from Targeting_Error_Simulation.main import main as run_targeting_error_simulation
# from Phantom_Targeting_Workflow.main import main as run_phantom_targeting_workflow
#
# run_mri_to_robot_transform()
# run_workspace()
# run_maximum_targeting_error()
# run_marker_localization()
# run_targeting_error_simulation()
# run_phantom_targeting_workflow()