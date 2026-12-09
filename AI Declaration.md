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
   

**Riley**:
I used ChatGPT to help me understand and develop the mathematical approach for the needle-calibration portion of the assignment. The assistance focused on explaining the relationships between needle insertion depth, the central needle trajectory, needle rotation, lateral deflection, and what the implementation would generally look like. I used these explanations to guide my own implementation and to better understand the reasoning behind the calculations.

*Prompt (copied from site):*
"Help me better understand what is required for the calibration portion of this assignment. I have a solid foundation in the math, but am having a hard time connecting it with this specific example."

*Response (similarly copied from site):*
# **Needle calibration: mathematical derivation and implementation**

The purpose of needle calibration is to determine two properties of the needle experimentally:

1. **Central trajectory angle:** the angle between the needle's ideal straight-line trajectory and the robot's central Z-axis.
2. **Lateral deflection:** how far the actual needle tip deviates from its ideal straight-line trajectory as a function of insertion depth.

The assignment provides a simulated ground truth: a nominal needle angle of \\(45^\circ\\), with deflection following

\\[ \delta(d)=0.001d^2 \\]

where \\(d\\) is insertion depth in millimetres and \\(\delta\\) is lateral deflection in millimetres.

The calibration method should use simulated marker observations to recover these two properties, rather than simply assuming their known values.

## **1. Establish the ideal needle trajectory**

Begin by defining the coordinate system. The needle lies in the YZ plane, with the robot's central axis running along Z. At its home orientation, the needle exits the end effector at an angle \\(\alpha\\) relative to the positive Z-axis, directed toward negative Y.

The ideal needle direction is therefore

\\[ \mathbf{u}= \begin{bmatrix} 0\\\ -\sin\alpha\\\ \cos\alpha \end{bmatrix}. \\]

This is a unit vector because

\\[ \\|\mathbf{u}\\| =\sqrt{\sin^2\alpha+\cos^2\alpha} =1. \\]

For an insertion depth \\(d\\), the ideal needle-tip position is

\\[ \mathbf{p}\_{ideal}(d) = \mathbf{p}\_{exit}+d\mathbf{u}, \\]

where \\(\mathbf{p}\_{exit}\\) is the position at which the needle exits the end effector.

This gives the ideal straight-line trajectory against which the actual needle-tip observations can be compared.

An implementation might begin with:

```
unit_direction = np.array([    0.0,    -np.sin(angle),    np.cos(angle)])expected_position = exit_position + depth * unit_direction
```

The important distinction is that this represents the *ideal* trajectory. The actual needle may deviate from it because of bending during insertion.

## **2. Account for needle rotation during insertion**

The assignment specifies that the needle rotates as it advances, completing one full revolution for every 5 mm of forward motion.

This means that the needle's rotational angle depends on insertion depth:

\\[ \phi(d)=2\pi\frac{d}{5}. \\]

Here, \\(2\pi\\) represents one complete revolution, and the denominator represents the distance required for that revolution.

For example:

| Insertion depth | Needle rotation  |
| --------------- | ---------------- |
| 0 mm            | \\(0^\circ\\)    |
| 5 mm            | \\(360^\circ\\)  |
| 10 mm           | \\(720^\circ\\)  |
| 15 mm           | \\(1080^\circ\\) |
| 50 mm           | \\(3600^\circ\\) |

This rotation is important because the needle does not necessarily bend in one fixed lateral direction. Instead, its lateral deflection rotates around the ideal needle trajectory, producing a widening helical path.

It is important to distinguish this needle rotation from the robot's positioning rotation. The latter changes the orientation of the entire robot, while the former occurs as the needle advances.

## **3. Model the rotating lateral deflection**

To represent lateral deflection mathematically, first establish a direction perpendicular to the ideal needle trajectory.

Since the needle initially lies in the YZ plane, the positive X direction is perpendicular to its ideal trajectory:

\\[ \mathbf{e}\_x= \begin{bmatrix} 1\\\0\\\0 \end{bmatrix}. \\]

A second perpendicular direction can be found using the cross product:

\\[ \mathbf{e}\_2=\mathbf{u}\times\mathbf{e}\_x. \\]

Substituting the ideal direction vector gives

\\[ \mathbf{e}\_2= \begin{bmatrix} 0\\\ \cos\alpha\\\ \sin\alpha \end{bmatrix}. \\]

These two perpendicular vectors define a plane normal to the ideal needle trajectory.

As the needle rotates, the direction of its lateral deflection rotates within this plane. This can be represented as

\\[ \mathbf{v}(d) = \cos(\phi(d))\mathbf{e}\_x + \sin(\phi(d))\mathbf{e}\_2. \\]

This expression is equivalent to rotating the initial lateral direction around the ideal needle axis.

The assignment's quadratic deflection model is

\\[ \delta(d)=cd^2, \\]

where \\(c\\) is the unknown deflection coefficient.

Combining the ideal trajectory and lateral deflection produces the complete needle-tip model:

\\[ \boxed{ \mathbf{p}\_{tip}(d) = \mathbf{p}\_{exit} +d\mathbf{u} +cd^2\mathbf{v}(d) } \\]

The first displacement term describes forward insertion, while the second describes the lateral bending.

A simplified implementation might calculate the rotating direction and deflection separately:

```
phase = 2 * np.pi * depth / rotation_distancelateral_direction = (    np.cos(phase) * initial_lateral    + np.sin(phase) * secondary_lateral)offset = coefficient * depth**2 * lateral_direction
```

Separating these calculations makes it easier to understand and validate the individual components of the model.

## **4. Generate and process simulated marker observations**

The assignment specifies that three markers (M1–M3) are fixed to the robot, while M4 is positioned at the needle tip for calibration.

At each robot configuration and insertion depth, simulated MRI observations are generated for the markers.

The fixed markers can be used to establish the relationship between the MRI coordinate frame and the robot coordinate frame. Once the observations have been transformed into robot coordinates, M4 can be compared directly against the predicted needle trajectory.

For each observation, define the displacement from the needle exit point:

\\[ \Delta\mathbf{p}\_i = \mathbf{p}\_{M4,i}-\mathbf{p}\_{exit}. \\]

This displacement contains both the forward movement along the needle's ideal direction and the lateral deflection.

The calibration problem is now to separate these two contributions and estimate their respective parameters.

## **5. Estimate the central needle angle**

The first quantity to estimate is the angle between the central needle trajectory and the robot's Z-axis.

The ideal trajectory is

\\[ \Delta\mathbf{p}(d)=d\mathbf{u}. \\]

Expanding into individual coordinates gives

\\[ \Delta x=0, \\]

\\[ \Delta y=-d\sin\alpha, \\]

\\[ \Delta z=d\cos\alpha. \\]

Therefore, the Y and Z displacements should vary linearly with insertion depth.

### **Least-squares estimation**

Rather than estimating the angle from one observation, use all available measurements to fit a line through the origin.

For the Y coordinate, assume

\\[ \Delta y_i=m_y d_i. \\]

The least-squares objective is

\\[ S(m_y)=\sum\_{i=1}^{N} (\Delta y_i-m_y d_i)^2. \\]

Differentiate with respect to \\(m_y\\):

\\[ \frac{dS}{dm_y} = -2\sum\_{i=1}^{N}d_i(\Delta y_i-m_y d_i). \\]

Set the derivative equal to zero:

\\[ \sum\_{i=1}^{N}d_i\Delta y_i = m_y\sum\_{i=1}^{N}d_i^2. \\]

Rearranging gives

\\[ \boxed{ m_y= \frac{\sum_i d_i\Delta y_i} {\sum_i d_i^2} } \\]

The same procedure applied to the Z coordinate gives

\\[ \boxed{ m_z= \frac{\sum_i d_i\Delta z_i} {\sum_i d_i^2} } \\]

From the ideal trajectory equations,

\\[ m_y=-\sin\alpha,\qquad m_z=\cos\alpha. \\]

Consequently, the angle can be recovered using

\\[ \boxed{ \hat{\alpha}= \operatorname{atan2}(-m_y,m_z) } \\]

The two-argument inverse tangent is useful because it determines the angle from both components while accounting for the correct quadrant.

An illustrative implementation might look like:

```
slope_y = np.sum(depths * displacement_y) / np.sum(depths**2)slope_z = np.sum(depths * displacement_z) / np.sum(depths**2)estimated_angle = np.arctan2(-slope_y, slope_z)
```

### **Why the insertion increments matter**

The assignment specifies one complete needle revolution per 5 mm of insertion. If measurements are collected in 5 mm increments, then every sampled depth corresponds to an integer number of revolutions:

\\[ d_i=5n \\]

and therefore

\\[ \phi(d_i)=2\pi n. \\]

At these sampled depths,

\\[ \cos(\phi)=1,\qquad \sin(\phi)=0. \\]

Thus,

\\[ \mathbf{v}(d_i)=\mathbf{e}\_x. \\]

The lateral deflection is consequently directed along X at the sampled positions and does not contribute to the Y or Z displacement.

This is a useful property of the chosen sampling sequence: the central angle can be estimated from the Y and Z coordinates without the rotating lateral deflection biasing the fitted slopes.

## **6. Estimate the quadratic deflection coefficient**

Once the central trajectory has been established, the remaining task is to estimate how far the actual needle deviates from that trajectory.

For each measured insertion depth, calculate the ideal needle-tip position:

\\[ \mathbf{p}\_{ideal,i} = \mathbf{p}\_{exit}+d_i\mathbf{u}. \\]

The residual displacement is

\\[ \mathbf{r}\_i = \mathbf{p}\_{M4,i}-\mathbf{p}\_{ideal,i}. \\]

However, not all of this residual necessarily represents lateral deflection. Any component parallel to the ideal needle direction should be excluded.

The component parallel to the needle is obtained through projection:

\\[ \mathbf{r}\_{parallel,i} = (\mathbf{r}\_i\cdot\mathbf{u})\mathbf{u}. \\]

Subtracting it from the full residual gives the perpendicular component:

\\[ \boxed{ \mathbf{r}\_{perp,i} = \mathbf{r}\_i- (\mathbf{r}\_i\cdot\mathbf{u})\mathbf{u} } \\]

The magnitude of this perpendicular component represents the lateral deflection:

\\[ \boxed{ \delta_i=\\|\mathbf{r}\_{perp,i}\\| } \\]

This approach is useful because it measures the distance from the ideal trajectory, rather than simply measuring the difference in one coordinate direction.

### **Least-squares coefficient estimation**

The assignment specifies the model

\\[ \delta_i=cd_i^2. \\]

To estimate \\(c\\), minimize the sum of squared errors:

\\[ S(c)=\sum\_{i=1}^{N}(\delta_i-cd_i^2)^2. \\]

Differentiating with respect to \\(c\\):

\\[ \frac{dS}{dc} = -2\sum\_{i=1}^{N}d_i^2(\delta_i-cd_i^2). \\]

Setting the derivative to zero and rearranging:

\\[ \sum_i d_i^2\delta_i = c\sum_i d_i^4. \\]

Therefore,

\\[ \boxed{ \hat{c} = \frac{\sum_i d_i^2\delta_i} {\sum_i d_i^4} } \\]

The estimated coefficient can then be used to calculate the predicted deflection at any insertion depth:

\\[ \boxed{ \hat{\delta}(d)=\hat{c}d^2 } \\]

An illustrative implementation might be:

```
residual = observed_position - ideal_positionperpendicular_residual = (    residual - np.dot(residual, direction) * direction)measured_deflection = np.linalg.norm(perpendicular_residual)
```

The coefficient can subsequently be calculated using the least-squares expression:

```
estimated_coefficient = (    np.sum(depths**2 * deflections)    / np.sum(depths**4))
```

## **7. Validate the calibration results**

The final step is to compare the estimated parameters against the known simulation ground truth.

The expected results are:

| Parameter              | Ground truth                |
| ---------------------- | --------------------------- |
| Central needle angle   | \\(45^\circ\\)              |
| Deflection coefficient | \\(0.001\ \text{mm}^{-1}\\) |
| Deflection at 25 mm    | 0.625 mm                    |
| Deflection at 50 mm    | 2.5 mm                      |

Two graphs are particularly useful:

**Figure 1 – Needle trajectory angle**

Plot the measured Y and Z displacements against insertion depth, together with their fitted straight lines. The fitted slopes should correspond to the expected \\(45^\circ\\) central trajectory.

**Figure 2 – Lateral deflection**

Plot measured lateral deflection against insertion depth, alongside the quadratic ground-truth curve and the fitted quadratic model. This demonstrates whether the estimated coefficient accurately reproduces the prescribed bending behaviour.

The estimated parameters should be close to the known ground truth. Differences may arise from simulated measurement noise or localization uncertainty, if these are included in the simulation.

**Overall, the calibration method has two independent estimation stages:** first, determine the central direction of the needle using its Y and Z displacement; second, determine the magnitude of its lateral bending by measuring the perpendicular residual from the ideal trajectory. The known insertion-dependent rotation explains the changing direction of the bending, while the quadratic model describes how its magnitude increases with insertion depth.