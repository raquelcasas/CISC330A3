import numpy as np
import matplotlib.pyplot as plt
from pathlib import Path
from utils.config import(
    MARKER_POSITIONS_ROBOT_MM,
    MAX_PROSTATE_RADIUS_MM,
    PROSTATE_CENTRE_DISTANCE_MM,
    PROSTATE_CENTRE_Z_MM,
    RANDOM_SEED,
    NUM_TRIALS,
    NUM_WORKSPACE_TRIALS,
    CONFIDENCE_LEVEL,
    WORKSPACE_GRID_SPACING_MM, 
    INITIAL_SIGMA_MM,
    SIGMA_STEP_MM)
from mri_to_robot_transform.mri_to_robot import mri_to_robot
from maximum_targeting_error.maximum_targeting_error import maximum_targeting_error

# ============================================================
# GENERATE WORKSPACE TARGETS
# ============================================================

def generate_workspace_targets():
    """Generate a 3D grid of target points within the spherical
    prostate.
    
    The prostate is assumed to be immediately adjacent to the
    rectal wall, with its centre at (0, -D, z_c).
    
    Returns:
        Array of target positions in the robot frame (mm)."""

    R = MAX_PROSTATE_RADIUS_MM
    D = PROSTATE_CENTRE_DISTANCE_MM

    centre = np.array([0.0, -D, PROSTATE_CENTRE_Z_MM])

    coordinates = np.arange(-R, R + WORKSPACE_GRID_SPACING_MM, WORKSPACE_GRID_SPACING_MM)

    X, Y, Z = np.meshgrid(coordinates, coordinates, coordinates, indexing = "ij")

    points = np.column_stack([X.ravel(), Y.ravel(), Z.ravel()])

    inside = np.linalg.norm(points, axis = 1) <= R

    targets = points[inside] + centre

    return targets

# ============================================================
# SIMULATE MARKER LOCALIZATION ERRORS
# ============================================================

def simulate_transformations(sigma, standard_noise):
    """Simulate MRI marker localization errors and estimate the
    corresponding MRI-to-robot transformations.
    
    The true MRI and robot frames are assumed to coincide.
    
    Inputs:
        sigma: Standard deviation of Gaussian localization error
               in each coordinate (mm).
               
        standard_noise: Independent standard normal samples with
                        shape (num_trials, 3, 3).
                        
    Returns:
        Array of estimated 4x4 transformation matrices."""

    markers_true = MARKER_POSITIONS_ROBOT_MM

    transformations = []

    for noise in standard_noise:

        # scale the noise by the current standard deviation
        marker_error = sigma * noise

        # simulate observed MRI marker coordinates
        markers_noisy = markers_true + marker_error

        # estimate the MRI-to-robot transformation
        T = mri_to_robot(markers_noisy)

        transformations.append(T)

    return np.array(transformations)

# ============================================================
# CALCULATE TARGETING ERRORS
# ============================================================

def calculate_TRE(transformations, targets):
    """Calculate the targeting errors produced by estimated
    MRI-to-robot transformations.
    
    Inputs:
        transformations: Array of 4x4 transformation matrices.
        targets: Array of true target positions (mm).
        
    Returns:
        Array of the TRE values with shape (num_trials, num_targets.)"""

    rotations = transformations[:, :3, :3]
    translations = transformations[:, :3, 3]

    # calculate the displacement caused by rotation
    rotation_errors = rotations - np.eye(3)

    displacements = np.einsum("nij, kj->nki", rotation_errors, targets)

    # add the translational component of the error
    displacements += translations[:, None, :]

    # calculate euclidean targeting error
    TRE = np.linalg.norm(displacements, axis = 2)

    return TRE # array of shape (2000, num of targets)

# ============================================================
# BEST AND WORST TARGET LOCATIONS
# ============================================================

def find_best_and_worst_targets(rng):
    """Identify the sampled workspace locations with the
    smallest and largest 95th-percentile TRE.
    
    A small Gaussian localization error is simulated repeatedly
    across the workspace.
    
    Returns:
        Best target position (mm).
        Worst target position (mm)."""

    targets = generate_workspace_targets()

    standard_noise = rng.standard_normal((NUM_WORKSPACE_TRIALS, 3, 3))

    transformations = simulate_transformations(INITIAL_SIGMA_MM, standard_noise)

    percentile_TRE = np.zeros(len(targets))

    # process targets in batches to reduce memory usage
    batch_size = 128

    for start in range(0, len(targets), batch_size):

        end = min(start + batch_size, len(targets))

        TRE = calculate_TRE(transformations, targets[start:end])

        percentile_TRE[start:end] = np.percentile(TRE, CONFIDENCE_LEVEL * 100, axis = 0)
        # ^ shape (128, )

    best_index = np.argmin(percentile_TRE)
    worst_index = np.argmax(percentile_TRE)

    best_target = targets[best_index]
    worst_target = targets[worst_index]

    print("BEST AND WORST TARGET LOCATIONS")
    print(f"Number of targets evaluated: {len(targets)}")

    print(f"\nBest target: {best_target} mm")
    print(
        f"95th-percentile TRE: "
        f"{percentile_TRE[best_index]:.4f} mm")

    print(f"\nWorst target: {worst_target} mm")
    print(
        f"95th-percentile TRE: "
        f"{percentile_TRE[worst_index]:.4f} mm")

    return best_target, worst_target

# ============================================================
# MAXIMUM MARKER LOCALIZATION ERROR
# ============================================================
def simulate_targeting_error(best_target, worst_target, rng):
    """Progressively increase marker localization uncertainty
    until the 95th-percentile TRE at the worst target exceeds
    the maximum permissible targeting error.
    
    Returns:
        Tested sigma values.
        95th-percentile TRE at the best target.
        95th-percentile TRE at the worst target."""

    max_TRE = maximum_targeting_error()

    targets = np.array([best_target, worst_target])

    standard_noise = rng.standard_normal((NUM_TRIALS, 3, 3))

    sigma_values = []
    best_TRE_values = []
    worst_TRE_values = []

    max_MLE = None # will store the largest tested value of sigma
                   # that satisfies the targeting error critera 
    step = 0

    while True:

        sigma = step * SIGMA_STEP_MM

        transformations = simulate_transformations(sigma, standard_noise)
        # ^array shape is (10000, 4, 4)

        TRE = calculate_TRE(transformations, targets)
        # ^array shape is (10000, 2)

        percentile_TRE = np.percentile(TRE, CONFIDENCE_LEVEL * 100, axis = 0)
        # ^output shape is (2,)

        best_TRE = percentile_TRE[0]
        worst_TRE = percentile_TRE[1]

        sigma_values.append(sigma)
        best_TRE_values.append(best_TRE)
        worst_TRE_values.append(worst_TRE)

        print(
            f"Sigma: {sigma:.2f} mm | "
            f"Best TRE: {best_TRE:.4f} mm | "
            f"Worst TRE: {worst_TRE:.4f} mm")

        # Stop once the maximum allowable TRE is exceeded.
        if worst_TRE > max_TRE:
            break

        # Retain the largest acceptable tested sigma.
        max_MLE = sigma

        step += 1

    print(f"\nMaximum allowable TRE: {max_TRE:.2f} mm")
    print(f"Maximum tolerable MLE: {max_MLE:.2f} mm")

    return (
        np.array(sigma_values),
        np.array(best_TRE_values),
        np.array(worst_TRE_values),
        max_MLE)

# ============================================================
# VISUALIZE TARGETING ERROR
# ============================================================
def plot_targeting_error(sigma_values, best_TRE_values, worst_TRE_values, max_MLE):
    """Plot the 95th-percentile TRE against the standard
    deviation of marker localization error."""

    max_TRE = maximum_targeting_error()

    plt.figure(figsize = (9, 6))

    plt.plot(
        sigma_values,
        best_TRE_values,
        marker = "o",
        label = "Best target location")

    plt.plot(
        sigma_values,
        worst_TRE_values,
        marker = "o",
        label = "Worst target location")

    plt.axhline(
        y = max_TRE,
        color = "red",
        linestyle = "--",
        label = f"Maximum allowable TRE ({max_TRE} mm)")

    plt.axvline(
        x = max_MLE,
        color = "gray",
        linestyle = "--",
        label = f"Maximum tested MLE ({max_MLE:.2f} mm)")

    plt.xlabel("Marker localization error σ (mm)")
    plt.ylabel("95th-percentile TRE (mm)")
    plt.title("Effect of Marker Localization Error on TRE")

    plt.legend()
    plt.grid(alpha = 0.3)
    plt.tight_layout()

    # Save figure in the repo figures folder
    figures_dir = (Path(__file__).resolve().parent.parent / "figures" / "targeting-error-simulation")
    figures_dir.mkdir(parents = True, exist_ok = True)

    plt.savefig(figures_dir / "targeting_error_simulation.png", dpi=300, bbox_inches="tight")


# ============================================================
# MAIN
# ============================================================

if __name__ == "__main__":

    rng = np.random.default_rng(RANDOM_SEED)

    best_target, worst_target = find_best_and_worst_targets(rng)

    print("\nTARGETING ERROR SIMULATION")

    (sigma_values, best_TRE_values, worst_TRE_values, max_MLE) = simulate_targeting_error(
        best_target,
        worst_target,
        rng)

    plot_targeting_error(
        sigma_values,
        best_TRE_values,
        worst_TRE_values,
        max_MLE)