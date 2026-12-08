import numpy as np
from utils.config import(MAX_PROSTATE_RADIUS_MM, PROSTATE_CENTRE_DISTANCE_MM, NEEDLE_ANGLE_DEG)

# ============================================================
# AXIAL ROTATION
# ============================================================

def rotation_range():
    """Calculare the required rotation about the robot's z-axis 
    to reach all points within the prostate.
    
    The maximum rotation occurs when the projection of the needle
    pnto the xy-plane is tangent to the prostate.
    
    The prostate is assumed to be symmetric about the needle's 
    zero-rotaton direction.
    
    Returns:
        Minimum rotation (degrees)
        Maximum rotation (degrees)
        Total rotaton range (degrees)"""

    R = MAX_PROSTATE_RADIUS_MM
    D = PROSTATE_CENTRE_DISTANCE_MM

    theta_max = np.degrees(np.arcsin(R / D))
    theta_min = -theta_max

    total_range = theta_max - theta_min

    return theta_min, theta_max, total_range

# ============================================================
# NEEDLE INSERTION
# ============================================================

def insertion_range():
    """Calculate the required physical needle insertion lengths to
    reach the closest and farthest points of the prostate.

    The needle is incluned at 45 degrees relative to the robot's 
    central axis.

    Insertion lengths are measured from the robot's central axis, 
    consisent with the needle-tip origin in the assignment diagram.

    Returns:
        Minimum insertion length (mm)
        Maximum insertion length (mm)
        Total inserton range (mm)
    """

    R = MAX_PROSTATE_RADIUS_MM
    D = PROSTATE_CENTRE_DISTANCE_MM
    alpha = np.radians(NEEDLE_ANGLE_DEG)

    # minimum and maximum radial distances
    d_min = D - R
    d_max = D + R

    # convert radial distances into physical needle lengths
    L_min = d_min / np.sin(alpha)
    L_max = d_max / np.sin(alpha)

    total_range = L_max - L_min

    return L_min, L_max, total_range

# ============================================================
# LONGITUDINAL TRANSLATION
# ============================================================

def translation_range(z_c = 0.0):
    """Calculate the required longitudinal translaton along the
    robot's z-axis to reach the entire prostate.
    
    Since the needle is inclined at 45 degrees, its radial and
    longitudinal displacements are equal. Therefore, the required
    robot translation is t = z - d.
    
    The minimum and maximum translation settings occur at diagonally
    opposite points on the prostate boundary.
    
    Input:
        z_c: Longitudinal coordinate of the prostate centre relative
        to the robot's home frame (mm).
        
        Defaults to 0 because the assignment does not specify this
        coordinate.
        
    Returns:
        Minimum translation (mm)
        Maximum translation (mm)
        Total translation range (mm)
    """

    R = MAX_PROSTATE_RADIUS_MM
    D = PROSTATE_CENTRE_DISTANCE_MM

    # radial and longitudinal offsets from the prostate centre
    delta_d = R / np.sqrt(2)
    delta_z = R / np.sqrt(2)

    # target requiring minimum translation
    d_min_translation = D + delta_d
    z_min_translation = z_c - delta_z

    # target requiring maximum translation
    d_max_translation = D - delta_d
    z_max_translation = z_c + delta_z

    # calculate the corresponding robot translations
    t_min = z_min_translation - d_min_translation
    t_max = z_max_translation - d_max_translation

    total_range = t_max - t_min

    return t_min, t_max, total_range

# ============================================================
# WORKSPACE RESULTS
# ============================================================

def print_workspace_results():

    theta_min, theta_max, theta_range = rotation_range()
    L_min, L_max, L_range = insertion_range()
    t_min, t_max, t_range = translation_range()

    print("WORKSPACE GEOMETRY")
    print(f"Prostate radius: {MAX_PROSTATE_RADIUS_MM:.2f} mm")
    print(f"Centre distance: {PROSTATE_CENTRE_DISTANCE_MM:.2f} mm")
    print(f"Needle angle: {NEEDLE_ANGLE_DEG:.2f} degrees")

    print("\nAXIAL ROTATION")
    print(f"Minimum rotation: {theta_min:.2f} degrees")
    print(f"Maximum rotation: {theta_max:.2f} degrees")
    print(f"Total rotation range: {theta_range:.2f} degrees")

    print("\nNEEDLE INSERTION")
    print(f"Minimum insertion: {L_min:.2f} mm")
    print(f"Maximum insertion: {L_max:.2f} mm")
    print(f"Total insertion range: {L_range:.2f} mm")

    print("\nLONGITUDINAL TRANSLATION")
    print("Translation limits relative to prostate centre:")
    print(f"Minimum translation: {t_min:.2f} mm")
    print(f"Maximum translation: {t_max:.2f} mm")
    print(f"Total translation range: {t_range:.2f} mm")


if __name__ == "__main__":
    print_workspace_results()