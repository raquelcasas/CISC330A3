import numpy as np
from mri_to_robot_transform.mri_to_robot import mri_to_robot
from utils.config import MARKER_POSITIONS_ROBOT_MM
from utils.math_and_transforms import transform_points

def test_translation():
    """This function tests pure translation. It assigns
    a starting configuration in which the MRI and 
    robot coordinate frames coincide. Therefore, the same
    physical marker has the same coordinates in both frames:

        ([0.0, -60.0, -100.0],     # M1
         [0.0,    0.0, -100.0],    # M2
         [0.0,  -10.0,  -20.0])    # M3
    
    If we translate the robot by:
        t = [10, 
            -20,
             30] mm,
    the MRI coordinate system remains stationary, therefore the
    markers' MRI coordinates change. The robot coordinate system 
    moves along with the robot and the markers, so the markers'
    robot coordinates remain the same. The new markers are observed 
    in the MRI coordinate frame as:

        ([10.0, -80.0, -70.0],     # M1
         [10.0,  -20.0, -70.0],    # M2
         [10.0,  -30.0,  10.0])    # M3

    Since we want to undo this translation, the expected MRI-to-robot
    transformation matrix is:

       [[1, 0, 0, -10]
    T = [0, 1, 0,  20],
        [0, 0, 1, -30],
        [0, 0, 0,   1]]
    """

    markers_mri = np.array([
        [10.0, -80.0, -70.0],
        [10.0, -20.0, -70.0],
        [10.0, -30.0, 10.0]
    ])

    expected_T = np.array([
        [1, 0, 0, -10],
        [0, 1, 0,  20],
        [0, 0, 1, -30],
        [0, 0, 0,   1]
    ])

    calculated_T = mri_to_robot(markers_mri)

    print("\nExpected transformation:")
    print(expected_T)
    print("\nCalculated transformation")
    print(np.round(calculated_T, 6))

    assert np.allclose(calculated_T, expected_T, atol = 1e-8)

    # verify that the recovered rotation matrix is valid
    R = calculated_T[:3, :3]
    
    # verify orthogonality
    assert np.allclose(R.T @ R, np.eye(3), atol=1e-8)
    
    # verify that the rotation is proper (no reflection)
    assert np.isclose(np.linalg.det(R), 1.0, atol=1e-8)

    # verify that the markers are correctly transformed
    transformed_markers = transform_points(markers_mri, calculated_T)

    assert np.allclose(transformed_markers, MARKER_POSITIONS_ROBOT_MM, atol=1e-8)

    print("\nTranslation test passed!")

def test_rotation():
    """This function tests pure rotation. It assigns
    a starting configuration in which the MRI and 
    robot coordinate frames coincide. Therefore, the same
    physical marker has the same coordinates in both frames:

        ([0.0, -60.0, -100.0],     # M1
         [0.0,    0.0, -100.0],    # M2
         [0.0,  -10.0,  -20.0])    # M3
    
    If we first rotate the robot by 90 degrees around the z-axis:
            R(90) = [[0, -1, 0],
                     [1,  0, 0],
                     [0,  0, 1]],
    the MRI coordinate system remains stationary, therefore the
    markers' MRI coordinates change. The robot coordinate 
    system rotates with the robot and the markers, so the markers'
    robot coordinates remain the same. The new markers are observed 
    in the MRI coordinate frame as:

        ([60.0, 0.0, -100.0],    # M1
         [0.0,  0.0, -100.0],    # M2
         [10.0, 0.0,  -20.0])    # M3
               
    Since we want to undo this translation, the expected MRI-to-robot
    transformation matrix is:
           [[0,  1, 0, 0]
        T = [-1, 0, 0, 0]
            [0,  0, 1, 0],
            [0,  0, 0, 1]]
    """
    markers_mri = np.array([
        [60.0, 0.0, -100.0],
        [0.0,  0.0, -100.0],
        [10.0, 0.0,  -20.0]
    ])
    
    expected_T = np.array([
        [0,  1, 0, 0],
        [-1, 0, 0, 0],
        [0,  0, 1, 0],
        [0,  0, 0, 1]
    ])
    
    calculated_T = mri_to_robot(markers_mri)
    
    print("\nExpected transformation:")
    print(expected_T)
    print("\nCalculated transformation")
    print(np.round(calculated_T, 6))
    
    assert np.allclose(calculated_T, expected_T, atol = 1e-8)

    # verify that the recovered rotation matrix is valid
    R = calculated_T[:3, :3]
    
    # verify orthogonality
    assert np.allclose(R.T @ R, np.eye(3), atol=1e-8)
    
    # verify that the rotation is proper (no reflection)
    assert np.isclose(np.linalg.det(R), 1.0, atol=1e-8)
    
    # verify that the markers are correctly transformed
    transformed_markers = transform_points(markers_mri, calculated_T)
    
    assert np.allclose(
        transformed_markers,
        MARKER_POSITIONS_ROBOT_MM,
        atol=1e-8
    )
    
    print("\nRotation test passed!")

def test_rotation_and_translation():
    """This function tests rotation and translation. It assigns
    a starting configuration in which the MRI and robot coordinate 
    frames coincide. Therefore, the same physical marker has the 
    same coordinates in both frames:
    
        ([0.0, -60.0, -100.0],     # M1
         [0.0,    0.0, -100.0],    # M2
         [0.0,  -10.0,  -20.0])    # M3
        
    If we rotate the robot by 90 degrees around the z-axis:
            R(90) = [[0, -1, 0],
                     [1,  0, 0],
                     [0,  0, 1]],
    then translate the roboy by:
            t = [10, 
                -20,
                 30] mm,
    the robot-to-MRI transformation, in homogenous form, is:

       [[0, -1, 0,  10],
    T = [1,  0, 0, -20],
        [0,  0, 1,  30],
        [0,  0, 0,   1]]
               
    Applying this transformation to each marker (mri_point = R(robot_point) + t),
    the marker MRI coordinates are:
               
        ([70.0, -20.0, -70.0],    # M1
         [10.0, -20.0, -70.0],    # M2
         [20.0, -20.0,  10.0])    # M3
               
    Rearranging and expanding the equation mri_point = R(robot_point) + t to isolate
    for robot_point, we see that the inverse homogenous transformation has the general
    form:
               
        T = [[R^T, -R^Tt],
             [0,       1]]
               
    The expected mri-to-robot transformation matrix is:
               
       [[0,  1, 0,  20]
    T = [-1, 0, 0,  10],
        [0,  0, 1, -30],
        [0,  0, 0,  1]]
    """

    markers_mri = np.array([
        [70.0, -20.0, -70.0],
        [10.0, -20.0, -70.0],
        [20.0, -20.0,  10.0]
    ])
    
    expected_T = np.array([
        [0,  1, 0,  20],
        [-1, 0, 0,  10],
        [0,  0, 1, -30],
        [0,  0, 0,   1]
    ])

    calculated_T = mri_to_robot(markers_mri)
        
    print("\nExpected transformation:")
    print(expected_T)
    print("\nCalculated transformation")
    print(np.round(calculated_T, 6))

    # verify that the calculated transformation matches the expected one
    assert np.allclose(calculated_T, expected_T, atol = 1e-8)

    # verify that the recovered rotation matrix is valid
    R = calculated_T[:3, :3]

    # verify orthogonality
    assert np.allclose(R.T @ R, np.eye(3), atol=1e-8)

    # verify that the rotation is proper (no reflection)
    assert np.isclose(np.linalg.det(R), 1.0, atol=1e-8)

    # verify that the markers are correctly transformed
    transformed_markers = transform_points(markers_mri, calculated_T)
        
    assert np.allclose(
        transformed_markers,
        MARKER_POSITIONS_ROBOT_MM,
        atol=1e-8
    )
        
    print("\nCombination test passed!")


if __name__ == "__main__":
    test_translation()
    test_rotation()
    test_rotation_and_translation()