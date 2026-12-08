import numpy as np
from workspace.workspace import(rotation_range, insertion_range, translation_range)
from utils.config import(MAX_PROSTATE_RADIUS_MM, PROSTATE_CENTRE_DISTANCE_MM, NEEDLE_ANGLE_DEG)

def test_workspace_coverage():

    # workspace geometry (mm)

    R = MAX_PROSTATE_RADIUS_MM
    D = PROSTATE_CENTRE_DISTANCE_MM
    alpha = np.radians(NEEDLE_ANGLE_DEG)
    z_c = 0.0

    grid_spacing = 1.0
    tolerance = 1e-8

    # calculate theoretical joint limits
    theta_min, theta_max, _ = rotation_range()
    L_min, L_max, _ = insertion_range()
    t_min, t_max, _ = translation_range(z_c)

    # generate coordinates throughout the prostate
    coordinates = np.arange(-R, R + grid_spacing, grid_spacing)

    X, Y, Z = np.meshgrid(coordinates, coordinates, coordinates, indexing = "ij")

    # keep only points inside the spherical prostate
    inside = X**2 + Y**2 + Z**2 <= R**2

    x = X[inside]
    y = Y[inside] - D
    z = Z[inside] + z_c

    # calculate required joint parameters
    theta = np.degrees(np.arctan2(x, -y))
    d = np.sqrt(x**2 + y**2)
    L = d / np.sin(alpha)
    t = z - d

    # verify rotation limits (degrees)
    rotation_valid = ((theta >= theta_min - tolerance) & (theta <= theta_max + tolerance))

    # verify physical needle insertion limits (mm)
    insertion_valid = ((L >= L_min - tolerance) & (L <= L_max + tolerance))

    # verify longitudinal translation limits (mm)
    translation_valid = ((t >= t_min - tolerance) & (t <= t_max + tolerance))

    # a target is reachable if all three conditions are met
    reachable = (rotation_valid & insertion_valid & translation_valid)

    num_targets = len(x)
    num_reachable = np.sum(reachable)

    coverage = 100 * num_reachable / num_targets

    # display results
    print("WORKSPACE COVERAGE TEST")
    print(f"Grid spacing: {grid_spacing:.1f} mm")
    print(f"Number of targets: {num_targets}")
    print(f"Reachable targets: {num_reachable}")
    print(f"Unreachable targets: {num_targets - num_reachable}")
    print(f"Workspace coverage: {coverage:.2f}%")

    # display individual joint failures
    print("\nINDIVIDUAL JOINT FAILURES")
    print(f"Rotation: {np.sum(~rotation_valid)}")
    print(f"Insertion: {np.sum(~insertion_valid)}")
    print(f"Translation: {np.sum(~translation_valid)}")

    # verify that every sampled target is reachable
    assert np.all(rotation_valid), "Rotation limits exceeded"
    assert np.all(insertion_valid), "Insertion limits exceeded"
    assert np.all(translation_valid), "Translation limits exceeded"

    print("\nWorkspace coverage test passed!")


if __name__ == "__main__":
    test_workspace_coverage()