# AI Declaration

**Raquel**

***Prompt 1:*** How should I approach determining the range of motion for translation along the z-axis of the robot? if t is z-axis translation, I can get to t = z-d but how do i minimize and maximize z-d

***Response:*** Since the needle is inserted at a 45° angle, the required longitudinal translation is:
\[
t=z-d
\]

To minimize and maximize \(t\), consider the circular cross-section of the prostate in the plane containing the needle trajectory and the z-axis.

You cannot simply subtract the maximum insertion depth from the minimum z-coordinate because these extremes occur at different points on the prostate.

Instead, consider lines of constant translation:
\[
z=d+t
\]

These are parallel lines with a slope of 1. The minimum and maximum translations occur where these lines are tangent to opposite sides of the prostate.

At these tangency points, the radial and longitudinal displacements from the prostate centre are:
\[
\Delta d=\Delta z=R\cos45^\circ
=\frac{R}{\sqrt{2}}
\]

Let \(D=55\) mm be the radial distance from the robot axis to the prostate centre, \(R=30\) mm be the prostate radius, and assume \(z_c=0\).

Minimum translation: maximize \(d\) while minimizing \(z\).
\[
t_{\min}=\left(z_c-\frac{R}{\sqrt2}\right)
-\left(D+\frac{R}{\sqrt2}\right)
\]

\[
t_{\min}=z_c-D-R\sqrt2
=-97.43\text{ mm}
\]

Maximum translation: minimize \(d\) while maximizing \(z\).
\[
t_{\max}=\left(z_c+\frac{R}{\sqrt2}\right)
-\left(D-\frac{R}{\sqrt2}\right)
\]

\[
t_{\max}=z_c-D+R\sqrt2
=-12.57\text{ mm}
\]

Therefore, the required total longitudinal range of motion is:
\[
\boxed{\Delta t=t_{\max}-t_{\min}
=84.85\text{ mm}}
\]

***Prompt 2:*** What is the best statistical test to use for the targeting simeulation

***Response:*** The most appropriate statistical approach is to use the 95th percentile of the Target Registration Error (TRE) distribution obtained through Monte Carlo simulation, rather than a traditional hypothesis test such as a t-test or ANOVA.

For each marker localization uncertainty, \(\sigma\):
1. Generate multiple sets of Gaussian marker localization errors.
2. Calculate the MRI-to-robot transformation and resulting TRE for each trial.
3. Calculate the 95th-percentile TRE at both the best and worst target locations.
4. Compare the worst target's 95th-percentile TRE against the maximum permissible TRE of 3 mm.
The acceptance criterion is:
\[
TRE_{95,\text{worst}}\leq 3\text{ mm}
\]

The maximum allowable marker localization error (maxMLE) is the largest tested value of \(\sigma\) satisfying this criterion.

The 95th percentile is preferable to the mean because it accounts for relatively large targeting errors. It is also preferable to the absolute maximum because it is less sensitive to individual extreme observations.

A traditional hypothesis test is unnecessary because the objective is to establish an acceptable error threshold rather than determine whether two populations differ significantly.

***Prompt 3:*** how can i most efficiently implement this tre code? like computationally efficient. vectorization?

***Response:*** Yes, NumPy vectorization combined with batch processing is a good approach for computational efficiency because you need to calculate TRE for thousands of transformations across thousands of target locations. Vectorization reduces Python loop overhead, while batch processing prevents excessive memory consumption.

Recall that:
\[
TRE=\|(\hat R-I)P+\hat t\|
\]

A vectorized implementation would be:
def calculate_TRE(transformations, targets):    rotations = transformations[:, :3, :3]    translations = transformations[:, :3, 3]    rotation_errors = rotations - np.eye(3)    displacements = np.einsum(        "nij,kj->nki", rotation_errors, targets    )    displacements += translations[:, None, :]    TRE = np.linalg.norm(displacements, axis=2)    return TRE

Here:
- np.einsum() calculates the rotational displacement for every transformation-target combination.
- Broadcasting adds the corresponding translation vectors.
- np.linalg.norm() calculates the Euclidean magnitude of each displacement.
The resulting array has dimensions (number_of_trials, number_of_targets).

Batch processing: Rather than calculating TRE for all workspace targets simultaneously, process targets in smaller batches (e.g., 128 targets at a time). This retains the computational benefits of vectorization while reducing memory consumption.

Batch processing can be implemented by dividing the workspace targets into smaller groups and calculating the TRE for each group using the vectorized calculate_TRE() function.
percentile_TRE = np.zeros(len(targets))batch_size = 128for start in range(0, len(targets), batch_size):    end = min(start + batch_size, len(targets))    TRE = calculate_TRE(        transformations,        targets[start:end]    )    percentile_TRE[start:end] = np.percentile(        TRE, 95, axis=0    )

Here:
- batch_size = 128 limits each calculation to 128 target locations.
- targets[start:end] selects the current batch of targets.
- calculate_TRE() vectorizes the TRE calculations across all transformations and targets within that batch.
- np.percentile() calculates the 95th-percentile TRE for each target.
- percentile_TRE[start:end] stores the results before proceeding to the next batch.
Once all batches have been processed, the best and worst target locations can be identified:
best_index = np.argmin(percentile_TRE)worst_index = np.argmax(percentile_TRE)best_target = targets[best_index]worst_target = targets[worst_index]

Why use batch processing?
With 2,000 transformations and 14,147 workspace targets, calculating all displacements simultaneously would require a large three-dimensional array.
	Without batching	With batching
Displacement array dimensions	(2000, 14147, 3)	(2000, 128, 3)
Number of elements	84,882,000	768,000
Memory (float64)	679.1 MB	6.1 MB

Batch processing reduces the peak memory required for the displacement array by approximately 110 times, while retaining the computational benefits of vectorization and producing the same numerical results.

***Prompt 4:*** give me code that will plot the targeting error simulation work i uploaded

***Response:*** You can use Matplotlib to plot the 95th-percentile TRE against the marker localization uncertainty (\(\sigma\)) for both the best and worst target locations.

Assuming your simulation returns sigma_values, best_TRE_values, worst_TRE_values, and max_MLE, you can implement the following plotting function:

import matplotlib.pyplot as plt

def plot_targeting_error(
    sigma_values, best_TRE_values, worst_TRE_values, max_MLE
):
    plt.figure(figsize=(8, 6))

    plt.plot(
        sigma_values, best_TRE_values,
        "o-", label="Best target"
    )

    plt.plot(
        sigma_values, worst_TRE_values,
        "o-", label="Worst target"
    )

    # Maximum permissible targeting error
    plt.axhline(
        y=3.0, color="black", linestyle="--",
        label="Maximum allowable TRE (3 mm)"
    )

    # Maximum allowable marker localization uncertainty
    plt.axvline(
        x=max_MLE, color="red", linestyle="--",
        label=f"maxMLE = {max_MLE:.2f} mm"
    )

    plt.xlabel("Marker Localization Error σ (mm)")
    plt.ylabel("95th Percentile TRE (mm)")
    plt.title("Targeting Error vs. Marker Localization Error")

    plt.legend()
    plt.grid(alpha=0.25)
    plt.tight_layout()

    plt.savefig("targeting_error_simulation.png", dpi=300)
    plt.show()

Call this function after completing the simulation:

plot_targeting_error(
    sigma_values,
    best_TRE_values,
    worst_TRE_values,
    max_MLE
)

The resulting plot will show:
- The TRE curves for the best and worst target locations.
- A horizontal dashed line representing the maximum permissible TRE of 3 mm.
- A vertical dashed line identifying the maximum allowable tested marker localization uncertainty.
This follows the structure of the available simulation plot, with an additional vertical line to clearly identify maxMLE.

***Prompt 5:*** create me a function to test my workspace values and make sure they cover all of the prostate and ONLY the prostate

***Response:*** You can test your workspace limits numerically by performing two checks:
1. Prostate coverage: Verify that every sampled point inside the prostate can be reached using the calculated joint limits.
2. Workspace exclusivity: Verify that the robot cannot reach points outside the prostate using those joint limits.

import numpy as np

from workspace.workspace import (
    rotation_range,
    insertion_range,
    translation_range
)

from utils.config import (
    MAX_PROSTATE_RADIUS_MM,
    PROSTATE_CENTRE_DISTANCE_MM,
    NEEDLE_ANGLE_DEG
)

def test_workspace_coverage():
    R = MAX_PROSTATE_RADIUS_MM
    D = PROSTATE_CENTRE_DISTANCE_MM
    alpha = np.radians(NEEDLE_ANGLE_DEG)
    z_c = 0.0
    tolerance = 1e-8

    # Calculate joint limits
    theta_min, theta_max, _ = rotation_range()
    L_min, L_max, _ = insertion_range()
    t_min, t_max, _ = translation_range()

    # CHECK 1: Can all points inside the prostate be reached?
    coordinates = np.arange(-R, R + 1, 1.0)

    X, Y, Z = np.meshgrid(
        coordinates, coordinates, coordinates,
        indexing="ij"
    )

    inside = X**2 + Y**2 + Z**2 <= R**2

    x = X[inside]
    y = Y[inside] - D
    z = Z[inside] + z_c

    # Calculate required joint parameters
    theta = np.degrees(np.arctan2(x, -y))
    d = np.sqrt(x**2 + y**2)
    L = d / np.sin(alpha)
    t = z - d / np.tan(alpha)

    # Check whether each joint is within its limits
    reachable = (
        (theta >= theta_min - tolerance) &
        (theta <= theta_max + tolerance) &
        (L >= L_min - tolerance) &
        (L <= L_max + tolerance) &
        (t >= t_min - tolerance) &
        (t <= t_max + tolerance)
    )

    coverage = 100 * np.mean(reachable)

    print("PROSTATE COVERAGE")
    print(f"Total prostate points: {len(x)}")
    print(f"Reachable points: {np.sum(reachable)}")
    print(f"Unreachable points: {np.sum(~reachable)}")
    print(f"Coverage: {coverage:.2f}%")

    # CHECK 2: Do the joint limits permit targets outside the prostate?
    theta_samples = np.radians(
        np.linspace(theta_min, theta_max, 50)
    )
    L_samples = np.linspace(L_min, L_max, 50)
    t_samples = np.linspace(t_min, t_max, 50)

    Theta, L, T = np.meshgrid(
        theta_samples, L_samples, t_samples,
        indexing="ij"
    )

    # Calculate resulting needle-tip positions
    d = L * np.sin(alpha)

    x = d * np.sin(Theta)
    y = -d * np.cos(Theta)
    z = T + L * np.cos(alpha)

    # Check whether reachable positions lie inside the prostate
    inside_prostate = (
        x**2 + (y + D)**2 + (z - z_c)**2
        <= R**2 + tolerance
    )

    print("\nWORKSPACE EXCLUSIVITY")
    print(f"Total joint configurations: {Theta.size}")
    print(f"Positions inside prostate: {np.sum(inside_prostate)}")
    print(f"Positions outside prostate: {np.sum(~inside_prostate)}")
    print(f"Percentage inside: {100 * np.mean(inside_prostate):.2f}%")

    assert np.all(reachable), "Incomplete prostate coverage"

    return np.all(reachable), np.all(inside_prostate)


if __name__ == "__main__":
    test_workspace_coverage()

***Additional uses of AI:*** AI was additionally used to assist with editing and improving the clarity of my written report, as well as integrating the write up into the existing README alongside other group members’ contributions. AI was also used to review the code across different assignment sections to ensure consistent use of shared constants, identify redundant functions, and maintain a modular and cohesive codebase.

***Hugh***

I came up with the ideas for my work on Assignment 3 and decided how to approach it.

I used AI to help turn those ideas into Python code, clean up my write-up, and create graphs that show the results of my work.

**Example prompts for this work**

1. “Help me implement `detect_peaks` and `associate_markers` in Python. Estimate each MRI peak center using $\hat{u}=\frac{\sum_k u_k w_k}{\sum_k w_k}$ over samples within ±5 mm of the peak, where $u_k$ is the sample position and $w_k=\max(S_k-b,0)$ is the smoothed signal $S_k$ above the median baseline $b$, clipped at zero. Build candidate 3D marker positions from the X, Y and Z peak centers. Compare their pairwise distances $d_{ij}=\lVert\mathbf{p}_i-\mathbf{p}_j\rVert_2$ with the known distances between M1, M2 and M3. Allow multiple markers to share a peak and use the peak areas to help rank the candidate matches.”
2. “Help me implement `inverse_kinematics` for each phantom target $(x,y,z)$. For the 45° needle, use $r=\sqrt{x^2+y^2}$ for the radial distance, $\theta=\operatorname{atan2}(x,-y)$ for the shaft rotation, $s=r/\sin(45^\circ)$ for the insertion distance, and $t=z-s\cos(45^\circ)$ for the shaft translation. Report the rotation in degrees. Use `forward_tip` to check the result with $\mathbf{p}_{\mathrm{tip}}=R_z(\theta)(0,-s\sin(45^\circ),s\cos(45^\circ))^\top+(0,0,t)^\top$ and report the tip error $\lVert\mathbf{p}_{\mathrm{tip}}-\mathbf{p}_{\mathrm{target}}\rVert_2$ in millimetres.”
3. “Help me clean up the write-up and make the figures in Matplotlib. For the four MRI scans, plot the raw and smoothed X, Y and Z signals with the detected marker peaks labeled and the predicted coordinates marked. For the phantom, make a four-panel 3D figure for home and T1–T3. Plot the shaft markers after rotation and translation using $\mathbf{p}'_i=R_z(\theta)\mathbf{p}_{i,\mathrm{home}}+(0,0,t)^\top$ and show the calculated tip and target for each insertion.”
   
