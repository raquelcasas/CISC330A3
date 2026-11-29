
import numpy as np


# ============================================================
# VECTOR UTILITIES
# ============================================================

def normalize(vector):
    """
    Return a unit vector in the same direction.
    """

    vector = np.asarray(vector, dtype=float)

    magnitude = np.linalg.norm(vector)

    if magnitude < 1e-12:
        raise ValueError("Cannot normalize a zero-length vector.")

    return vector / magnitude


# ============================================================
# ROTATION MATRICES
# ============================================================

def rotation_matrix_x(angle):
    """
    Rotation around the X-axis.

    Angle is in radians.
    """

    c = np.cos(angle)
    s = np.sin(angle)

    return np.array([
        [1.0, 0.0, 0.0],
        [0.0, c, -s],
        [0.0, s, c]
    ])


def rotation_matrix_y(angle):
    """
    Rotation around the Y-axis.

    Angle is in radians.
    """

    c = np.cos(angle)
    s = np.sin(angle)

    return np.array([
        [c, 0.0, s],
        [0.0, 1.0, 0.0],
        [-s, 0.0, c]
    ])


def rotation_matrix_z(angle):
    """
    Rotation around the Z-axis.

    Angle is in radians.
    """

    c = np.cos(angle)
    s = np.sin(angle)

    return np.array([
        [c, -s, 0.0],
        [s, c, 0.0],
        [0.0, 0.0, 1.0]
    ])


# ============================================================
# HOMOGENEOUS TRANSFORMATION MATRICES
# ============================================================

def homogeneous_rotation(rotation):
    """
    Convert a 3x3 rotation matrix into a 4x4
    homogeneous rotation matrix.

    The final row and column are padded as shown
    in the course slides.
    """

    T = np.eye(4)

    T[:3, :3] = rotation

    return T


def homogeneous_translation(translation):
    """
    Create a 4x4 homogeneous translation matrix.

    The translation is stored in the final column.
    """

    T = np.eye(4)

    T[:3, 3] = translation

    return T


def homogeneous_transform(rotation, translation):
    """
    Combine rotation and translation into one
    homogeneous transformation matrix.

    The transformation is:

        p_new = R * p_old + t

    Equivalent homogeneous form:

        T = Translation * Rotation
    """

    T_rotation = homogeneous_rotation(rotation)
    T_translation = homogeneous_translation(translation)

    return T_translation @ T_rotation


def transform_points(points, transformation):
    """
    Transform 3D points using a 4x4 homogeneous matrix.

    Each point is padded with a 1, transformed,
    and converted back to 3D coordinates.
    """

    points = np.asarray(points, dtype=float)

    transformed_points = []

    for point in points:

        # Convert the point into homogeneous coordinates.
        point_homogeneous = np.append(point, 1.0)

        # Apply the transformation.
        transformed_homogeneous = (
            transformation @ point_homogeneous
        )

        # Keep the first three coordinates.
        transformed_points.append(
            transformed_homogeneous[:3]
        )

    return np.array(transformed_points)


# ============================================================
# CONSTRUCT COORDINATE FRAME FROM THREE MARKERS
# ============================================================

def frame_from_three_markers(markers):
    """
    Construct a 4x4 coordinate frame from three markers.

    Marker 1 defines the origin.
    Marker 1 -> Marker 2 defines the X-axis.
    Marker 1 -> Marker 3 helps define the Y-axis.

    Gram-Schmidt orthogonalization ensures the resulting
    axes are perpendicular and have unit length.

    Input:
        markers: 3x3 array containing marker positions.

    Output:
        4x4 homogeneous transformation describing
        the marker frame in the coordinate system
        where the markers were measured.
    """

    markers = np.asarray(markers, dtype=float)

    if markers.shape != (3, 3):
        raise ValueError("Exactly three 3D markers are required.")

    M1 = markers[0]
    M2 = markers[1]
    M3 = markers[2]

    # Define the X-axis using M1 -> M2.
    x_axis = normalize(M2 - M1)

    # Calculate the initial Y direction using M1 -> M3.
    y_direction = M3 - M1

    # Remove any component of the Y direction
    # that is parallel to the X-axis.
    y_direction = (
        y_direction - np.dot(y_direction, x_axis) * x_axis
    )

    y_axis = normalize(y_direction)

    # Calculate the Z-axis using the cross product.
    z_axis = normalize(np.cross(x_axis, y_axis))

    # Recalculate Y to ensure a perfectly orthogonal frame.
    y_axis = np.cross(z_axis, x_axis)

    # Construct the rotation matrix.
    # Each column represents one coordinate axis.
    R = np.column_stack((
        x_axis,
        y_axis,
        z_axis
    ))

    # Construct the homogeneous transformation.
    T = homogeneous_transform(R, M1)

    return T


# ============================================================
# RIGID TRANSFORMATION FROM CORRESPONDING MARKERS
# ============================================================

def rigid_transform_from_points(source_points, target_points):
    """
    Calculate the transformation from the source coordinate
    system to the target coordinate system.

    The corresponding point sets may contain three or more
    markers. The rotation is the least-squares optimal proper
    rotation for the observed correspondences.

    The transformation is:

        target = T_target_source * source

    Uses the Arun/Kabsch SVD method.
    """

    source_points = np.asarray(source_points, dtype=float)
    target_points = np.asarray(target_points, dtype=float)

    if (
        source_points.ndim != 2
        or target_points.ndim != 2
        or source_points.shape != target_points.shape
        or source_points.shape[1] != 3
        or source_points.shape[0] < 3
    ):
        raise ValueError(
            "Source and target must contain at least three "
            "corresponding 3D points."
        )

    source_centroid = np.mean(source_points, axis=0)
    target_centroid = np.mean(target_points, axis=0)

    centered_source = source_points - source_centroid
    centered_target = target_points - target_centroid

    # The second singular value must be nonzero for the point
    # configuration to define a unique 3D rotation.
    covariance = centered_source.T @ centered_target
    _, singular_values, _ = np.linalg.svd(covariance)

    if singular_values[1] < 1e-12:
        raise ValueError(
            "Point configuration must contain at least "
            "three non-collinear points."
        )

    U, _, Vt = np.linalg.svd(covariance)
    rotation = Vt.T @ U.T

    # Correct the reflection case while preserving the least-squares fit.
    if np.linalg.det(rotation) < 0:
        Vt[-1, :] *= -1.0
        rotation = Vt.T @ U.T

    translation = target_centroid - rotation @ source_centroid

    transformation = homogeneous_transform(
        rotation,
        translation
    )

    return transformation


# ============================================================
# PLANE NORMAL FROM MARKER TRAJECTORY
# ============================================================

def fit_oriented_plane_normal(points):
    """
    Fit a plane to a marker's trajectory and calculate
    its unit normal.

    SVD finds the normal of the best-fitting plane.
    Ordered observations determine the normal's sign.
    """

    points = np.asarray(points, dtype=float)

    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError("Points must have shape (N, 3).")

    if points.shape[0] < 3:
        raise ValueError("At least three observations are required.")

    # Centre the point cloud.
    center = np.mean(points, axis=0)
    centered_points = points - center

    # Fit the plane using SVD.
    _, singular_values, Vt = np.linalg.svd(
        centered_points,
        full_matrices=False
    )

    if singular_values[1] < 1e-10:
        raise ValueError("Marker trajectory does not define a plane.")

    normal = Vt[-1, :]

    # Determine the normal's sign using the ordered motion.
    area_vector = np.sum(
        np.cross(
            centered_points,
            np.roll(centered_points, -1, axis=0)
        ),
        axis=0
    )

    if np.linalg.norm(area_vector) < 1e-10:
        raise ValueError("Marker trajectory has insufficient rotational motion.")

    if np.dot(normal, area_vector) < 0:
        normal = -normal

    return normalize(normal)