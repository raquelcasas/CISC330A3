import numpy as np
from utils.config import MARKER_POSITIONS_ROBOT_MM
from utils.math_and_transforms import (rigid_transform_from_points)

def mri_to_robot(markers_mri_mm):
    """
    Calculate the homogeneous transformation
    from the MRI frame to the robot frame.

    Input:
        markers_mri_mm: 3x3 array containing
        M1, M2 and M3 observed in MRI coordinates.

    Output:
        4x4 homogeneous MRI-to-robot
        transformation matrix.
    """

    markers_mri_mm = np.asarray(markers_mri_mm, dtype = float)

    if markers_mri_mm.shape != (3, 3):
        raise ValueError("Exactly three 3D markers are required.")

    T_robot_mri = rigid_transform_from_points(
        markers_mri_mm,
        MARKER_POSITIONS_ROBOT_MM
    )

    return T_robot_mri
