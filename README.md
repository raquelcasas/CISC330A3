# CISC/CMPE 330 Assignment 3

**MRI-guided robotic focal laser ablation of prostate cancer**

## Overview

This project develops and evaluates an MRI-guided robotic targeting workflow for focal laser ablation of prostate cancer. The robot has three decoupled degrees of freedom: longitudinal translation along its central axis, axial rotation about that axis, and needle insertion at a fixed angle of 45°. The workflow includes MRI-to-robot registration, workspace analysis, robot kinematics, targeting error analysis, needle calibration, MRI marker localization and phantom targeting.

## Contents

| Section | Marks | Implementation |
|---|---:|---|
| [1. MRI-to-Robot Transform](#1-mri-to-robot-transform-13-marks) | 13 | [mri_to_robot.py](mri_to_robot_transform/mri_to_robot.py) |
| [2. Workspace](#2-workspace-5-marks) | 5 | [workspace.py](workspace/workspace.py) |
| [3. Forward and Inverse Kinematics](#3-forward-and-inverse-kinematics-18-marks) | 18 | Pending integration |
| [4. Maximum Targeting Error](#4-maximum-targeting-error-6-marks) | 6 | [maximum_targeting_error.py](maximum_targeting_error/maximum_targeting_error.py) |
| [5. Needle Calibration](#5-needle-calibration-19-marks) | 19 | Pending integration |
| [6. MRI Marker Localization](#6-mri-marker-localization-19-marks) | 19 | [marker_localization.py](marker_localization/marker_localization.py) |
| [7. Targeting Error Simulation](#7-targeting-error-simulation-10-marks) | 10 | [targeting_error_simulation.py](targeting_error_simulation/targeting_error_simulation.py) |
| [8. Phantom Targeting Workflow](#8-phantom-targeting-workflow-10-marks) | 10 | [targeting_workflow.py](targeting_workflow/targeting_workflow.py) |
| **Total** | **100** | |

## Repository organization

Each assignment section is implemented in a separate module. Shared physical constants and robot geometry are defined in [`utils/config.py`](utils/config.py). Reusable mathematical operations, including rotation matrices, homogeneous transformations and Arun rigid registration, are implemented in [`utils/math_and_transforms.py`](utils/math_and_transforms.py). Shared plotting and formatting utilities are in [`utils/display.py`](utils/display.py). The `data/` directory contains the four supplied MRI readouts, and `figures/` contains the diagrams and results.

## Installation and execution

Run the following commands from the project root. Python 3.10 or newer is recommended for the supplied marker localization and targeting workflow modules.

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
```

On Windows, create the environment with `py -m venv .venv` and activate it in PowerShell with `.\.venv\Scripts\Activate.ps1`.

Run the currently integrated modules and tests from the repository root:

```bash
python -m mri_to_robot_transform.mri_to_robot
python -m mri_to_robot_transform.test_mri_to_robot
python -m workspace.workspace
python -m workspace.test_workspace
python -m maximum_targeting_error.maximum_targeting_error
python -m marker_localization.marker_localization
python -m targeting_error_simulation.targeting_error_simulation
python -m targeting_workflow.targeting_workflow
python -m unittest -v test_sections
```

<!-- TODO: Add the execution commands for Sections 3 and 5 once their modules are integrated. Verify all commands against the final repository. -->

### Shared coordinate and insertion conventions

Coordinates and translations are expressed in millimetres. The robot's central axis is the $z$-axis, and the needle points toward negative $y$ and positive $z$ at zero rotation. Positive rotation about $z$ follows the right-hand rule. The shared rotation-matrix utilities accept radians. The phantom workflow's `rotation_deg` field is in degrees.

The insertion depth parameter $d$ in the assignment's expression $M_4=(0,-d,d)$ is the radial displacement from the robot axis, while the physical needle travel $L$ (denoted $s$ in Section 8) is the distance along the needle. At a 45° exit angle, $L=s=\sqrt{2}d$. These quantities must not be interchanged.

### Using the localization and phantom modules

Other modules can import the functions directly from another script in the project root. This example recovers the measured markers from the home scan, then calculates the expected shaft markers and tip for T1.

```python
from utils.config import DATA
from marker_localization.marker_localization import localize, read_scan
from targeting_workflow.targeting_workflow import TARGETS, forward_tip, inverse_kinematics, predicted_markers

positions, signals = read_scan(DATA / "Case-1-ideal_home.csv")
tracking = localize(positions, signals, known_origin=(0, 0, 0))
measured_markers = tracking.markers

joints = inverse_kinematics(TARGETS["T1"])
expected_markers = predicted_markers(joints)
tip = forward_tip(joints)
```

Both marker arrays have shape `(3, 3)`. Rows are M1, M2, M3 and columns are X, Y, Z in mm. Measured coordinates use the scanner frame. The phantom targets, predicted markers, and tip use the home robot frame, which coincides with the scanner frame for this experiment. Pass `known_origin` only for a known scanner pivot, as in the four supplied scans. For an unknown pivot, omit the argument and inspect `tracking.alternatives` before relying on a near-tied labeling. The joint fields are `translation_mm`, `rotation_deg`, and `insertion_mm`.


## 1. MRI-to-Robot Transform (13 marks)

### 1.1 Frame and marker geometry

To enable MRI-guided robotic targeting, a rigid transformation from the MRI coordinate frame ($F_{\mathrm{MRI}}$) to the robot coordinate frame ($F_{\mathrm{rob}}$) must be determined. This allows target locations identified in MRI to be expressed relative to the robot for subsequent needle placement.

The robot has three tracking markers (M1, M2, M3) whose positions are fixed and known in the robot coordinate frame (Table 1). The robot frame is defined with its origin at the central reference point of the end effector, its $z$-axis aligned with the longitudinal axis of the robot, and its $y$-axis oriented so that the needle lies within the $yz$-plane at zero rotation.

**Table 1. Known tracking marker coordinates in the robot frame.**

| Marker | x (mm) | y (mm) | z (mm) |
|---|---:|---:|---:|
| M1 | 0 | -60 | -100 |
| M2 | 0 | 0 | -100 |
| M3 | 0 | -10 | -20 |

The marker coordinates remain constant in the robot frame, but in the MRI frame they depend on the position and orientation of the robot relative to the MRI scanner. Registering the observed MRI marker coordinates to their known robot-frame coordinates recovers the relative transformation.

### 1.2 Rigid transformation computation

The MRI-to-robot transformation was computed using the Arun rigid registration algorithm implemented in Assignment 2. The algorithm determines the rotation matrix $R$ and translation vector $t$ that minimize the sum of squared distances between corresponding markers following transformation:

$$
\min_{R,t}\sum_{i=1}^{3}\left\|R M_{\mathrm{MRI},i}+t-M_{\mathrm{rob},i}\right\|^2,\qquad R^TR=I,\quad\det(R)=1.
$$

The resulting homogeneous transformation is

```math
T_{\mathrm{rob}\leftarrow\mathrm{MRI}}=\begin{bmatrix}
R&t \\
0&1
\end{bmatrix}.
```

The algorithm was implemented in [`mri_to_robot.py`](mri_to_robot_transform/mri_to_robot.py) by importing `rigid_transform_from_points()` from [`math_and_transforms.py`](utils/math_and_transforms.py), avoiding duplication of previously developed mathematical functions. The known marker coordinates are imported from `config.py`.

### 1.3 Ground-truth testing and software validation

Three ground-truth test cases were constructed to independently evaluate translation, rotation, and combined rotation and translation. For each case, the MRI and robot coordinate frames were initially assumed to coincide, such that the marker coordinates were identical in both frames. Known rigid transformations were subsequently applied to the robot relative to the stationary MRI frame to generate simulated MRI marker observations. The expected MRI-to-robot transformation matrices were calculated by hand and then compared against those calculated by the software.

#### Test 1: Pure translation

The robot was translated by $t=(10,-20,30)$ mm relative to the MRI frame without any rotation. The simulated MRI marker coordinates were calculated using:

$$p_{\mathrm{MRI}}=p_{\mathrm{rob}}+t.$$

**Table 2. Simulated MRI marker coordinates following pure translation.**

| Marker | x (mm) | y (mm) | z (mm) |
|---|---:|---:|---:|
| M1 | 10 | -80 | -70 |
| M2 | 10 | -20 | -70 |
| M3 | 10 | -30 | 10 |

To recover the robot-frame coordinates, the applied translation must be reversed:

$$p_{\mathrm{rob}}=p_{\mathrm{MRI}}-t.$$

Therefore, the expected MRI-to-robot transformation is:

```math
T_{\mathrm{rob}\leftarrow\mathrm{MRI}}=\begin{bmatrix}
1&0&0&-10 \\
0&1&0&20 \\
0&0&1&-30 \\
0&0&0&1
\end{bmatrix}.
```

A translation with nonzero components along all three axes was selected to independently verify translation recovery in each spatial dimension.

#### Test 2: Pure rotation

The robot was rotated by +90° about the $z$-axis of the MRI frame without any translation. The applied rotation matrix was:

```math
R_z(90^\circ)=\begin{bmatrix}
0&-1&0 \\
1&0&0 \\
0&0&1
\end{bmatrix}.
```

The simulated MRI marker coordinates were calculated using:

$$p_{\mathrm{MRI}}=R_z(90^\circ)p_{\mathrm{rob}}.$$

**Table 3. Simulated MRI marker coordinates following pure rotation.**

| Marker | x (mm) | y (mm) | z (mm) |
|---|---:|---:|---:|
| M1 | 60 | 0 | -100 |
| M2 | 0 | 0 | -100 |
| M3 | 10 | 0 | -20 |

Since the inverse of a rotation matrix is its transpose, the expected transformation was obtained by reversing the applied rotation:

$$R^{-1}=R^T=R_z(-90^\circ).$$

```math
T_{\mathrm{rob}\leftarrow\mathrm{MRI}}=\begin{bmatrix}
0&1&0&0 \\
-1&0&0&0 \\
0&0&1&0 \\
0&0&0&1
\end{bmatrix}.
```

A 90° rotation was selected to simplify the analytical calculations while independently evaluating the rotational component of the registration algorithm.

#### Test 3: Combined rotation and translation

The robot was first rotated by +90° about the $z$-axis of the MRI frame and subsequently translated by $t=(10,-20,30)$ mm. The simulated MRI marker coordinates were calculated using:

$$p_{\mathrm{MRI}}=Rp_{\mathrm{rob}}+t.$$

**Table 4. Simulated MRI marker coordinates following combined rotation and translation.**

| Marker | x (mm) | y (mm) | z (mm) |
|---|---:|---:|---:|
| M1 | 70 | -20 | -70 |
| M2 | 10 | -20 | -70 |
| M3 | 20 | -20 | 10 |

Rearranging the transformation equation to isolate $p_{\mathrm{rob}}$:

```math
\begin{aligned}
p_{\mathrm{rob}}&=R^T(p_{\mathrm{MRI}}-t)\\
&=R^Tp_{\mathrm{MRI}}-R^Tt.
\end{aligned}
```

The inverse homogeneous transformation was therefore:

```math
T_{\mathrm{rob}\leftarrow\mathrm{MRI}}=\begin{bmatrix}
R^T&-R^Tt \\
0&1
\end{bmatrix}.
```

Substituting the known rotation and translation:

```math
T_{\mathrm{rob}\leftarrow\mathrm{MRI}}=\begin{bmatrix}
0&1&0&20 \\
-1&0&0&10 \\
0&0&1&-30 \\
0&0&0&1
\end{bmatrix}.
```

The same rotation and translation used in the previous two test cases were selected to simplify the analytical calculations while verifying that the algorithm correctly recovered both components of a combined rigid transformation.

#### Software validation

The three ground-truth test cases were implemented in [`test_mri_to_robot.py`](mri_to_robot_transform/test_mri_to_robot.py). The simulated MRI marker coordinates for each test case were supplied to the `mri_to_robot()` function. Four checks were performed for each recovered transformation:

- Agreement between the hand-calculated and computationally recovered transformation matrices.
- Orthogonality of the recovered rotation matrix ($R^TR=I$).
- A determinant of +1 for the recovered rotation matrix ($\det(R)=1$), ensuring that no reflection was introduced.
- Agreement between the transformed MRI marker coordinates and the known robot-frame marker coordinates.

All three ground-truth test cases successfully recovered the expected MRI-to-robot transformation matrices within numerical precision. These results demonstrate that the implemented registration algorithm correctly recovers translation, rotation, and combined rigid transformations from three corresponding marker observations under ideal localization conditions.

## 2. Workspace (5 marks)

### 2.1 Workspace geometry and assumptions

The robot must be capable of positioning the needle tip at any location within the largest expected prostate volume. The robot has three degrees of freedom: (1) longitudinal translation along its central axis, (2) axial rotation about this axis, and (3) needle insertion. The required range of each motion was determined geometrically using the dimensions of the robot and the surrounding anatomical structures.

The robot coordinate frame was defined with the $z$-axis aligned with the central longitudinal axis of the robot. At zero axial rotation, the needle travels within the $yz$-plane towards the prostate in the negative $y$-direction and positive $z$-direction.

| Parameter | Symbol | Value |
|---|---|---:|
| Robot diameter | $D_{\mathrm{rob}}$ | 30 mm |
| Robot radius | $r_{\mathrm{rob}}$ | 15 mm |
| Rectal wall thickness | $w$ | 10 mm |
| Maximum prostate radius | $R$ | 30 mm |
| Needle exit angle | $\alpha$ | 45° |

The following assumptions were made:

- The prostate is spherical, with a maximum radius of 30 mm.
- The rectal wall has a uniform thickness of 10 mm.
- The robot shaft is cylindrical and lies directly adjacent to the inner rectal wall.
- The prostate is directly adjacent to the outer rectal wall, with no additional separation.
- The needle follows an ideal straight-line trajectory at a fixed angle of 45° relative to the robot's longitudinal axis.
- The prostate is centred laterally at $x=0$, and tissue deformation, needle deflection, and mechanical interference are neglected.
- The three robot motions are independent and can be combined to reach a desired target.

The radial distance $D$ between the robot's central axis and the centre of the prostate was calculated as:

$$D=r_{\mathrm{rob}}+w+R=15+10+30=55\ \mathrm{mm}.$$

Consequently, the prostate centre can be expressed in the robot's coordinate frame as:

$$C=(0,-55,z_c),$$

where $z_c$ represents the longitudinal position of the prostate centre. Since this position was not numerically specified in the assignment, $z_c=0$ mm was assumed for the numerical calculations. This assumption affects the absolute longitudinal translation limits but not the required total translation range.

The spherical target volume is therefore defined by:

$$x^2+(y+55)^2+z^2\leq30^2.$$

![Robot and prostate geometry viewed along the z-axis](figures/workspace/geometry.png)

### 2.2 Required axial rotation

The required axial rotation was determined by examining the prostate in the $xy$-plane. At zero rotation, the needle is directed towards the centre of the prostate along the negative $y$-axis. The maximum required rotation occurs when the projected needle trajectory is tangent to the prostate boundary.

Since the radius of a circle is perpendicular to its tangent, a right-angled triangle can be constructed between the robot axis, the prostate centre and the tangency point:

$$\sin\theta_{\max}=\frac{R}{D},\qquad \theta_{\max}=\sin^{-1}\left(\frac{30}{55}\right)=33.06^\circ.$$

By symmetry, the required rotation range is $-33.06^\circ\leq\theta\leq33.06^\circ$, with a total angular range of 66.11° (computed before rounding).

![Tangency construction for the required axial rotation](figures/workspace/axial_rotation.png)

### 2.3 Required needle insertion

The required needle insertion range was determined by identifying the closest and farthest points of the prostate relative to the central axis ($z$-axis) of the robot. At zero axial rotation, the insertion depth $d$ corresponds to the magnitude of the needle tip's $y$-coordinate. With axial rotation, the needle tip extends radially away from this axis in both the $x$ and $y$ directions. Therefore, for any target point $P=(x,y,z)$, the general expression for insertion depth is:

$$d=\sqrt{x^2+y^2}.$$

The minimum and maximum insertion depths are therefore:

```math
\begin{aligned}
d_{\min}&=D-R=55-30=25\ \mathrm{mm},\\
d_{\max}&=D+R=55+30=85\ \mathrm{mm}.
\end{aligned}
```

Thus, the required insertion depth range is $25.00\leq d\leq85.00$ mm, with $\Delta d=60.00$ mm.

Since the needle is inserted at a fixed angle of 45° relative to the robot's longitudinal axis, the insertion depth $d$ differs from the distance travelled along the needle trajectory $L$. Considering the plane containing the needle trajectory and the $z$-axis, this relationship is determined using trigonometry. This plane rotates with the needle during axial rotation and coincides with the $yz$-plane at zero rotation:

$$L=\frac{d}{\sin\alpha}=\sqrt{2}d.$$

![Minimum and maximum needle trajectories](figures/workspace/needle_insertion.png)

Therefore, the required needle trajectory length ranges from $35.36\leq L\leq120.21$ mm. The total required needle travel between the nearest and farthest targets is:

$$\Delta L=L_{\max}-L_{\min}=84.85\ \mathrm{mm}.$$

### 2.4 Required longitudinal translation

The required longitudinal translation depends on both the longitudinal coordinate of the desired target and the displacement along the $z$-axis introduced by needle insertion. As established in Section 2.3, the needle is inserted at a fixed angle of 45° relative to the robot's longitudinal axis. Therefore, advancing the needle produces both radial and longitudinal displacement.

Using trigonometry, the longitudinal displacement caused by needle insertion, $\Delta z_{\mathrm{needle}}$, can be expressed in terms of the insertion depth $d$. The longitudinal translation of the robot from its home position, $t$, can then be determined:

$$\Delta z_{\mathrm{needle}}=\frac{d}{\tan\alpha}=d,\qquad t=z-d.$$

![Longitudinal translation and needle insertion geometry](figures/workspace/longitudinal_translation_geometry.png)

To determine the required translation range, three needle trajectories were considered: a central trajectory passing through the prostate centre and two limiting trajectories tangent to opposite sides of the prostate boundary in the $yz$-plane. The central trajectory requires $t_c=z_c-D$. The limiting trajectories give:

```math
\begin{aligned}
t_{\min}&=z_c-D-R\sqrt{2}=z_c-97.43\ \mathrm{mm},\\
t_{\max}&=z_c-D+R\sqrt{2}=z_c-12.57\ \mathrm{mm}.
\end{aligned}
```

These are also the extrema over the full spherical target volume: for any target, the pair $(d-D,z-z_c)$ lies within a disk of radius $R$ by the reverse triangle inequality, and the two extrema of $z-d$ are attained in the $yz$-plane.

![Central and limiting tangent trajectories](figures/workspace/longitudinal_translation_limits.png)

Although the absolute translation limits depend on the longitudinal position of the prostate centre, the total required translation range remains unchanged:

$$\Delta t=2R\sqrt{2}=84.85\ \mathrm{mm}.$$

### 2.5 Workspace coverage and results

The analytical equations derived in Sections 2.2–2.4 were implemented in [`workspace.py`](workspace/workspace.py) to calculate the required axial rotation, needle insertion, and longitudinal translation ranges. The resulting limits are summarized in Table 5.

**Table 5. Required robot motion ranges to achieve complete geometric coverage of a spherical prostate with a radius of 30 mm.**

| Robot motion | Minimum | Maximum | Total range |
|---|---:|---:|---:|
| Axial rotation | -33.06° | 33.06° | 66.11° |
| Insertion depth parameter | 25.00 mm | 85.00 mm | 60.00 mm |
| Physical needle trajectory length | 35.36 mm | 120.21 mm | 84.85 mm |
| Longitudinal translation (relative to home, assuming $z_c=0$) | -97.43 mm | -12.57 mm | 84.85 mm |

To numerically validate the analytically derived joint limits, a workspace coverage test was implemented in [`test_workspace.py`](workspace/test_workspace.py). A three-dimensional grid with a spacing of 1 mm was generated throughout the spherical prostate volume. The required joint parameters were calculated for each target and compared against the corresponding limits obtained from `workspace.py`. All 113,081 sampled targets were reachable within the calculated joint limits, resulting in 100% coverage of the sampled prostate volume and supporting the manual derivation.

## 3. Forward and Inverse Kinematics (18 marks)

**Pending integration:** insert the kinematics derivations, implementation, three ground-truth cases and round-trip validation here.

## 4. Maximum Targeting Error (6 marks)

The maximum permissible targeting error (maxTRE) was determined to ensure complete ablation of a prostate cancer lesion despite inaccuracies in needle-tip positioning. As specified in the assignment, the GreenLight laser produces a spherical ablation volume with a diameter of 12 mm, while the lesion to be treated has a diameter of 6 mm.

The following assumptions were made:

- The lesion and ablation volume are both perfectly spherical.
- The intended target is located at the centre of the lesion.
- The ablation volume is centred at the actual needle-tip position.
- The size and shape of the ablation volume are independent of needle orientation and surrounding tissue properties.
- Complete ablation requires the entire lesion to be contained within the ablation volume.

**Table 6. Geometric parameters for determining the maximum permissible targeting error.**

| Parameter | Symbol | Value |
|---|---|---:|
| Ablation diameter | $D_A$ | 12 mm |
| Ablation radius | $R_A$ | 6 mm |
| Lesion diameter | $D_L$ | 6 mm |
| Lesion radius | $R_L$ | 3 mm |

The targeting error is defined as the Euclidean distance between the intended target position, $P_{\mathrm{target}}$, and the actual needle-tip position, $P_{\mathrm{actual}}$:

$$\mathrm{TRE}=\left\|P_{\mathrm{actual}}-P_{\mathrm{target}}\right\|.$$

Under ideal targeting conditions, the centres of the lesion and ablation volume coincide. However, in the presence of targeting error, the centre of the ablation volume is displaced relative to the centre of the lesion.

The maximum permissible targeting error occurs when the lesion boundary is internally tangent to the ablation boundary, so the entire lesion remains contained within the ablation volume:

$$\mathrm{TRE}+R_L\leq R_A.$$

$$\mathrm{maxTRE}=R_A-R_L=6-3=3\ \mathrm{mm}.$$

![Perfect targeting and maximum permissible targeting error](figures/maximum_targeting_error/max_tre_geometry.png)

Therefore, the maximum permissible targeting error is **3 mm**. Due to the assumed spherical geometry, this tolerance is independent of the direction of the targeting error. Any targeting error exceeding 3 mm would result in a portion of the lesion falling outside the ablation volume, resulting in incomplete geometric coverage.

This calculation was implemented in [`maximum_targeting_error.py`](maximum_targeting_error/maximum_targeting_error.py) and subsequently used as the targeting error threshold in the targeting error simulation to determine the maximum allowable marker localization error.

## 5. Needle Calibration (19 marks)

**Pending integration:** insert the calibration motion sequence, angle and deflection estimation, simulated marker observations and numerical and graphical validation here.

## 6. MRI Marker Localization (19 marks)

**Where are the three robot markers in the MRI scanner?** Each CSV in [data](data/) gives three signal traces, one along each scanner axis. The tracker estimates a labeled (X, Y, Z) position in millimetres for M1, M2 and M3.

### Marker localization rubric

| Rubric criterion | Marks | Where in the code | Evidence for grading |
|---|---:|---|---|
| Frequency-encoding approach | 3 | [Detect and center peaks](marker_localization/marker_localization.py) | [How one peak per axis gives a 3D coordinate](#frequency-encoding-approach--3-marks) · [Annotated X, Y and Z traces](figures/mri-marker-localization/case-1-ideal-home.png) |
| Software module for marker identification and coordinate reconstruction | 5 | [Reconstruct M1–M3](marker_localization/marker_localization.py) · [Score candidate assignments](marker_localization/marker_localization.py) | [How the tracker handles shared peaks, unequal brightness and competing labels](#marker-identification-and-reconstruction--5-marks) |
| Case 1 · Ideal home | 2 | [Home case](marker_localization/marker_localization.py) | [Predicted vs. measured M1–M3 and their errors](#case-1-results) · [Shared X and Z peaks](figures/mri-marker-localization/case-1-ideal-home.png) |
| Case 2 · X +30° | 3 | [X rotation case](marker_localization/marker_localization.py) | [Predicted vs. measured M1–M3 and their errors](#case-2-results) · [Shared M1/M3 Y peak](figures/mri-marker-localization/case-2-x30.png) |
| Case 3 · X +30°, then Z +15° | 3 | [X–Z rotation case](marker_localization/marker_localization.py) · [Fit the scanner origin](marker_localization/marker_localization.py) | [Coordinate errors and comparison of all three near-tied labelings](#case-3-results) · [Readout plot](figures/mri-marker-localization/case-3-x30-z15.png) |
| Case 4 · X +30°, then Y +30° | 3 | [X–Y rotation case](marker_localization/marker_localization.py) | [Predicted vs. measured M1–M3 and their errors](#case-4-results) · [Three distinct X peaks](figures/mri-marker-localization/case-4-x30-y30.png) |

For each case, the module rotates the home geometry to get the expected positions, run the same tracker on the matching CSV, and calculate the 3D distance between each expected and measured point. [Ground-truth calculation](marker_localization/marker_localization.py) · [Measurement and error calculation](marker_localization/marker_localization.py)

### Frequency-encoding approach · 3 marks

A magnetic-field gradient makes the resonance frequency change with position along the selected axis. This means a peak near −60 mm on the Y trace tells us that a marker is close to the plane Y = −60 mm. We can then match it with peaks on the X and Z traces to recover a 3D position. If multiple markers have the same coordinate on one axis, their signals can combine into a single peak. The CSV already gives the position of each sample in millimetres.

The detector ([`detect_peaks`](marker_localization/marker_localization.py)) first smooths each trace with a Gaussian of width σ = 0.9 samples. The median is used to estimate the background and 1.4826 times the median absolute deviation is used to estimate the noise. A peak has to clear four noise scales in both prominence and height, with a minimum threshold of 0.01. The detector then uses a signal-weighted average within ±5 mm to estimate the centre between samples. Neighbouring windows are split at their midpoint. This was enough to recover the weak home Y peak for M3 at −10.51 mm.

### Marker identification and reconstruction · 5 marks

The main difficulty is that the scanner gives us peaks on each axis, but it does not say which marker produced each peak. The tracker ([`associate_markers`](marker_localization/marker_localization.py), called from [`localize`](marker_localization/marker_localization.py)) tries different combinations of the X, Y and Z peaks and checks whether the three reconstructed points match the robot's known triangle. The tracker also allows one peak to belong to more than one marker. For example, all three home markers have X = 0, so the same measured X peak has to be used for all three.

The known distances are 60.00 mm for M1–M2, 94.34 mm for M1–M3, and 80.62 mm for M2–M3. The tracker rejects a candidate if any distance is off by more than 10 mm. The tracker ranks the remaining candidates using both their distance errors and how well they explain the measured peak areas. This matters because each marker can have a different brightness, while markers that overlap on one axis contribute to the same peak ([`signal_residual`](marker_localization/marker_localization.py)). The score uses 2.5 mm for the distance scale and 0.15 for the per-axis area fractions. These are heuristic values that worked consistently across the four supplied scans.

If two scores are within one unit, The tracker retains both assignments instead of pretending the choice is certain. Since all four supplied poses rotate around the scanner origin, the robot pose can be fitted for each assignment ([`inferred_origin`](marker_localization/marker_localization.py)) using the shared Arun/Kabsch rigid registration function in [math_and_transforms.py](utils/math_and_transforms.py) to identify which one gives an origin closest to zero. This information is only used to break a tie when the difference is larger than one sample, or 1 mm. The tracker can still be used when the pivot is unknown; in that case it reports the competing assignments for the user to inspect.

### The four cases · 2 + 3 + 3 + 3 marks

The prediction ([`ground_truth`](marker_localization/marker_localization.py)) starts from the home positions defined in [config.py](utils/config.py): M1 = (0, −60, −100), M2 = (0, 0, −100) and M3 = (0, −10, −20) mm and applies the prescribed rotations about fixed scanner axes in order using the shared rotation matrix functions. **3D error** is the straight-line distance between the predicted and measured position of a marker.

**Case numbering follows the PDF.** Its Case 3 is the X-then-Z scan in `Case-4-rx30_rz15.csv`, and its Case 4 is the X-then-Y scan in `Case-3-rx30_ry30.csv` ([`CASES`](marker_localization/marker_localization.py)). The signals support the rotation names on the files: the Z peaks stay in place when the second rotation is about Z and shift when it is about Y.

<a name="case-1-results"></a>

#### Case 1 · Ideal home · 2 marks

| Marker | Predicted XYZ (mm) | Measured XYZ (mm) | 3D error (mm) |
|---|---|---|---:|
| M1 | (0.00, -60.00, -100.00) | (1.39, -60.24, -98.85) | 1.82 |
| M2 | (0.00, 0.00, -100.00) | (1.39, -0.13, -98.85) | 1.81 |
| M3 | (0.00, -10.00, -20.00) | (1.39, -10.51, -18.98) | 1.80 |

All three markers share the X peak at 1.39 mm, and M1/M2 share the Z peak at −98.85 mm. The distinct Y peaks separate the three labels.

![Case 1 annotated X, Y and Z readouts](figures/mri-marker-localization/case-1-ideal-home.png)

<a name="case-2-results"></a>

#### Case 2 · X +30° · 3 marks

| Marker | Predicted XYZ (mm) | Measured XYZ (mm) | 3D error (mm) |
|---|---|---|---:|
| M1 | (0.00, -1.96, -116.60) | (1.40, -1.67, -115.07) | 2.09 |
| M2 | (0.00, 50.00, -86.60) | (1.40, 49.65, -85.65) | 1.72 |
| M3 | (0.00, 1.34, -22.32) | (1.40, -1.67, -22.13) | 3.32 |

All three markers share the X peak at 1.40 mm. M1 and M3 lie close enough in Y to produce one shared peak at −1.67 mm, which is why M3 has the largest error.

![Case 2 annotated X, Y and Z readouts](figures/mri-marker-localization/case-2-x30.png)

<a name="case-3-results"></a>

#### Case 3 · X +30°, then Z +15° · 3 marks

| Marker | Predicted XYZ (mm) | Measured XYZ (mm) | 3D error (mm) |
|---|---|---|---:|
| M1 | (0.51, -1.89, -116.60) | (1.78, -1.60, -115.10) | 2.00 |
| M2 | (-12.94, 48.30, -86.60) | (-12.24, 48.29, -85.66) | 1.18 |
| M3 | (-0.35, 1.29, -22.32) | (1.78, -1.60, -22.14) | 3.60 |

M1 and M3 share both the X peak (1.78 mm) and the Y peak (−1.60 mm). Three labelings explain the signals nearly equally well, and the known scanner pivot resolves the tie:

| Labeling | Fitted origin, distance from scanner zero (mm) |
|---|---:|
| Selected (table above) | 3.54 |
| M3 at (-12.24, -1.60, -22.14) | 15.62 |
| M2 at (1.78, 48.29, -85.66) and M3 at (-12.24, -1.60, -22.14) | 15.89 |

![Case 3 annotated X, Y and Z readouts](figures/mri-marker-localization/case-3-x30-z15.png)

<a name="case-4-results"></a>

#### Case 4 · X +30°, then Y +30° · 3 marks

| Marker | Predicted XYZ (mm) | Measured XYZ (mm) | 3D error (mm) |
|---|---|---|---:|
| M1 | (-58.30, -1.96, -100.98) | (-56.94, -1.17, -99.32) | 2.29 |
| M2 | (-43.30, 50.00, -75.00) | (-41.82, 49.72, -74.22) | 1.70 |
| M3 | (-11.16, 1.34, -19.33) | (-12.14, -1.17, -18.67) | 2.78 |

The second rotation preserves Y and separates all three X peaks. M1 and M3 still share the Y peak at −1.17 mm.

![Case 4 annotated X, Y and Z readouts](figures/mri-marker-localization/case-4-x30-y30.png)

**Across all 12 marker observations** the 3D RMS error is 2.28 mm and the largest individual error is 3.60 mm.

## 7. Targeting Error Simulation (10 marks)

### 7.1 Simulation setup and assumptions

In practice, the positions of the robot's tracking markers cannot be localized perfectly in the MRI coordinate frame. These localization errors introduce inaccuracies into the calculated MRI-to-robot transformation, which propagate into the transformed target positions. The resulting target registration error (TRE) varies throughout the robot's workspace depending on the location of the target relative to the markers.

A Monte Carlo simulation was implemented in [`targeting_error_simulation.py`](targeting_error_simulation/targeting_error_simulation.py) to identify the target locations associated with the smallest and largest TRE and determine the maximum marker localization error (maxMLE) that can be tolerated while satisfying the maximum permissible TRE of 3 mm established in Section 4.

The following assumptions were made:

- The prostate geometry is consistent with that defined in the workspace section, with a radius of 30 mm and a centre located at (0, -55, 0) mm in the robot frame.
- The true MRI and robot coordinate frames initially coincide, such that the ground-truth MRI-to-robot transformation is the identity matrix.
- The known robot-frame coordinates of markers M1–M3 are exact.
- Marker localization errors are independent, zero-mean Gaussian random variables with equal standard deviations along all three coordinate axes.
- Marker correspondences are known and correctly identified.
- Target locations in the MRI frame are known exactly.
- Other sources of targeting error are neglected.

**Table 7. Parameters used in the targeting error simulation.**

| Parameter | Value |
|---|---|
| Prostate radius | 30 mm |
| Prostate centre | (0, -55, 0) mm |
| Workspace grid spacing | 2 mm |
| Initial $\sigma$ for workspace search | 0.1 mm |
| Number of trials for workspace search | 2,000 |
| Number of trials per $\sigma$ in error sweep | 10,000 |
| $\sigma$ increment | 0.01 mm |
| Statistical criterion | 95th-percentile TRE |
| Maximum allowable TRE | 3 mm |
| Random seed (ensures reproducibility) | 42 |

### 7.2 Marker localization error and propagation

#### Simulation of marker localization errors

Marker localization uncertainty was simulated by independently adding Gaussian noise to each of the $x$, $y$, and $z$ coordinates of the three tracking markers.

For marker $i$, the observed position in the MRI frame was calculated as:

$$M_{\mathrm{MRI},i}^{\mathrm{obs}}=M_{\mathrm{MRI},i}^{\mathrm{true}}+\epsilon_i,$$

where $\epsilon_i$ represents the three-dimensional localization error. Each component of the error was independently sampled from a zero-mean Gaussian distribution with standard deviation $\sigma$:

$$\epsilon_i\sim\mathcal{N}(0,\sigma^2I_3).$$

Since the true MRI and robot coordinate frames were assumed to coincide, the ground-truth MRI marker coordinates were equal to the known robot-frame marker coordinates. For each simulation trial, a different set of localization errors was generated, producing three noisy MRI marker observations.

#### Propagation through rigid registration

The simulated MRI marker coordinates were supplied to the `mri_to_robot()` function implemented in Section 1. The Arun rigid registration algorithm was used to register the noisy MRI marker positions to the known robot-frame marker positions, producing an estimated MRI-to-robot transformation.

The ground-truth transformation is the identity matrix, but the localization errors introduce inaccuracies into the recovered rotation and translation components:

```math
\widehat{T}_{\mathrm{rob}\leftarrow\mathrm{MRI}}=\begin{bmatrix}
\widehat R&\widehat t \\
0&1
\end{bmatrix}.
```

For a target point $P_{\mathrm{MRI}}$, its estimated position in the robot frame was calculated as:

$$\widehat P_{\mathrm{rob}}=\widehat RP_{\mathrm{MRI}}+\widehat t.$$

The TRE was calculated as the Euclidean distance between the estimated and true robot-frame target positions:

$$\mathrm{TRE}(P)=\left\|\widehat P_{\mathrm{rob}}-P_{\mathrm{rob}}^{\mathrm{true}}\right\|.$$

Since the true frames coincide, $P_{\mathrm{rob}}^{\mathrm{true}}=P_{\mathrm{MRI}}$. This calculation captures the propagation of rotational and translational registration errors into the transformed target position.

### 7.3 Identification of best and worst target locations

To determine the spatial dependence of TRE, a three-dimensional grid with a spacing of 2 mm was generated throughout the spherical prostate volume. Only positions satisfying the equation of the prostate were retained:

$$x^2+(y+55)^2+z^2\leq30^2.$$

This resulted in 14,147 sampled target locations. An initial marker localization uncertainty of $\sigma=0.1$ mm was selected to introduce a small but nonzero registration error. A nonzero standard deviation was required because perfect marker localization would result in zero TRE throughout the workspace, preventing identification of the best and worst target locations.

A total of 2,000 sets of noisy marker observations were generated. For each set, the estimated MRI-to-robot transformation was calculated and applied to every sampled target. Consequently, 2,000 TRE measurements were obtained for each target location, resulting in a total of 28,294,000 TRE calculations.

#### Statistical criterion

The 95th percentile of the TRE distribution was calculated for each target location:

$$\mathrm{TRE}_{95}(P)=Q_{0.95}\left(\{\mathrm{TRE}_j(P)\}_{j=1}^{2000}\right),$$

where $\mathrm{TRE}_j(P)$ represents the target error at location $P$ during simulation trial $j$, and $Q_{0.95}$ represents the 95th percentile.

The 95th percentile was selected to characterize relatively large targeting errors rather than average performance, while reducing sensitivity to individual extreme observations.

The best target location was identified as the point with the smallest 95th-percentile TRE in the sampled prostate workspace. Similarly, the worst target location was identified as the point with the largest 95th-percentile TRE.

This approach was implemented in the `find_best_and_worst_targets()` function. To reduce memory consumption, target locations were processed in batches of 128, with the same 2,000 estimated transformations applied to every batch.

#### Best and worst target results

The identified best and worst target locations and their corresponding 95th-percentile TRE values at $\sigma=0.1$ mm are presented in Table 8.

**Table 8. Best and worst target locations within the prostate workspace at a marker localization uncertainty of 0.1 mm.**

| Parameter | Best target | Worst target |
|---|---:|---:|
| x-coordinate (mm) | 0 | 0 |
| y-coordinate (mm) | -37 | -77 |
| z-coordinate (mm) | -24 | 20 |
| 95th-percentile TRE (mm) | 0.2558 | 0.5221 |

The best target was located on the side of the prostate closest to the tracking marker configuration, while the worst target was located farther from the markers. This is consistent with the spatial dependence of rigid registration errors, where rotational inaccuracies generally produce larger positional displacements at targets farther from the marker configuration.

### 7.4 Maximum allowable marker localization error

Following identification of the best and worst target locations, a second Monte Carlo simulation was performed to determine the maximum tolerable marker localization uncertainty.

The simulation began at $\sigma=0$ mm, or perfect marker localization. The standard deviation was subsequently increased in increments of 0.01 mm. At each value of $\sigma$, 10,000 sets of noisy marker observations were generated, and the corresponding MRI-to-robot transformations were calculated. Each transformation was applied to the previously identified best and worst targets, producing 10,000 TRE measurements at each location. The 95th-percentile TRE was then calculated for both targets. The same underlying Gaussian noise samples were scaled by the current value of $\sigma$ at each iteration to eliminate changes in TRE resulting from variation between independently generated noise samples.

#### Acceptance criterion

The maximum permissible targeting error calculated in Section 4 was 3 mm. To account for the worst-case sampled target location and the statistical variability of localization errors, a value of $\sigma$ was considered acceptable if:

$$\mathrm{TRE}_{95}(P_{\mathrm{worst}},\sigma)\leq3\ \mathrm{mm}.$$

This criterion requires approximately 95% or more of the simulated targeting errors at the identified worst target location to remain within the maximum permissible TRE.

The maximum allowable marker localization uncertainty was therefore defined as:

$$\mathrm{maxMLE}=\max_{\sigma\in S}\{\sigma:\mathrm{TRE}_{95}(P_{\mathrm{worst}},\sigma)\leq\mathrm{maxTRE}\},$$

where $S$ represents the tested values of $\sigma$.

The simulation continued until the 95th-percentile TRE at the worst target exceeded 3 mm. The largest tested value of $\sigma$ satisfying the acceptance criterion was retained as maxMLE.

This procedure was implemented in the `simulate_targeting_error()` function.

![Monte Carlo simulation workflow for determining maxMLE](figures/targeting_error_simulation/monte_carlo_workflow.png)

### 7.5 Results and discussion

#### Relationship between marker localization error and TRE

The relationship between marker localization uncertainty and the 95th-percentile TRE at the best and worst target locations is illustrated below:

![95th-percentile TRE versus marker localization uncertainty at the best and worst targets](figures/targeting_error_simulation/tre_vs_sigma_from_writeup.png)

At $\sigma=0$ mm, the TRE was approximately zero at both target locations, confirming that perfect marker localization resulted in accurate recovery of the MRI-to-robot transformation.

As marker localization uncertainty increased, TRE increased approximately linearly at both locations. However, the worst target consistently exhibited a greater 95th-percentile TRE than the best target, with the difference between the two targets increasing as localization uncertainty increased.

**Table 9. Comparison of 95th-percentile TRE at the best and worst target locations for increasing marker localization uncertainty.**

| $\sigma$ (mm) | Best TRE95 (mm) | Worst TRE95 (mm) |
|---:|---:|---:|
| 0.00 | 0.0000 | 0.0000 |
| 0.10 | 0.2577 | 0.5037 |
| 0.20 | 0.5151 | 1.0090 |
| 0.30 | 0.7715 | 1.5162 |
| 0.40 | 1.0288 | 2.0224 |
| 0.50 | 1.2862 | 2.5292 |
| 0.55 | 1.4152 | 2.7824 |
| **0.59** | **1.5183** | **2.9855** |
| 0.60 | 1.5441 | 3.0366 |

At $\sigma=0.59$ mm, the 95th-percentile TRE at the worst target was 2.9855 mm, satisfying the maximum permissible TRE criterion. Increasing $\sigma$ to 0.60 mm resulted in a 95th-percentile TRE of 3.0366 mm at the worst target, exceeding the allowable threshold.

Therefore, the maximum allowable tested marker localization uncertainty was:

$$\boxed{\mathrm{maxMLE}=0.59\ \mathrm{mm}}.$$

At this uncertainty, the 95th-percentile TRE at the worst target was approximately 1.97 times greater than that at the best target. These results demonstrate that the effect of marker localization errors on targeting accuracy is spatially dependent, emphasizing the importance of considering the entire workspace when establishing marker localization requirements.

#### Limitations

Several simplifying assumptions should be considered when interpreting these findings. Marker localization errors were assumed to be independent, isotropic, and zero-mean Gaussian random variables. In practice, MRI localization errors may exhibit systematic biases, correlations, or different magnitudes along different coordinate axes, potentially altering the resulting TRE distribution.

Additionally, only marker localization errors were considered. Other sources of targeting error, such as target localization and tissue deformation, may further reduce targeting accuracy. Consequently, the calculated maxMLE considers only marker-localization-induced TRE, rather than the complete targeting error budget of the robotic system.

The best and worst target locations were determined using a discrete grid with a spacing of 2 mm and a finite number of simulation trials. Therefore, the identified locations represent numerical estimates rather than exact extrema of the continuous workspace. Furthermore, these locations were identified at $\sigma=0.1$ mm and were assumed to remain representative throughout the subsequent error sweep.

Lastly, the maximum allowable marker localization uncertainty was determined using increments of 0.01 mm. The estimated threshold therefore lies between the last acceptable and first unacceptable tested values of $\sigma$. The 95th-percentile criterion also allows a small proportion of targeting errors to exceed 3 mm and does not guarantee complete lesion coverage in every trial.

Despite these limitations, the simulation demonstrates the spatial dependence of registration-induced targeting errors and provides an estimate of the marker localization accuracy required to satisfy the specified targeting error tolerance.

The 0.59 mm maxMLE is a per-coordinate Gaussian standard deviation under the stated assumptions, whereas the localization results in Section 6 report Euclidean 3D marker errors. These are different statistical quantities and should not be directly compared.

## 8. Phantom Targeting Workflow (10 marks)

**How should the robot move to reach each lesion, and where does the needle tip land?** For each of the three targets supplied in the assignment, the simulation computes the robot settings, predicts the shaft marker positions, and checks the resulting tip against the target.

### Targeting workflow rubric

| Rubric criterion | Marks | Where in the code | Evidence for grading |
|---|---:|---|---|
| Experimental frame and targets | 2 | [Home marker coordinates](utils/config.py) · [T1–T3 and home needle direction](targeting_workflow/targeting_workflow.py) | [Coincident home frames and axis conventions](#experimental-frame-and-targets--2-marks) · [Target XYZ column](#target-specific-inverse-kinematics--2-marks) |
| Target-specific inverse kinematics | 2 | [Calculate the three joint settings](targeting_workflow/targeting_workflow.py) | [Equations and the translation, rotation and insertion for each lesion](#target-specific-inverse-kinematics--2-marks) |
| Predicted marker positions | 2 | [Apply shaft motion](targeting_workflow/targeting_workflow.py) · [Predict M1–M3](targeting_workflow/targeting_workflow.py) | [Nine post-motion positions in the MRI frame](#predicted-marker-positions--2-marks) |
| 3D scene and configurations | 2 | [Draw one configuration](targeting_workflow/targeting_workflow.py) · [Assemble the four panels](targeting_workflow/targeting_workflow.py) | [Home and the three inserted-needle configurations](figures/targeting-workflow/home-and-three-targets.png) |
| Verification narrative | 2 | [Calculate the forward tip](targeting_workflow/targeting_workflow.py) · [Check tip against target](targeting_workflow/targeting_workflow.py) | [Pre-insertion marker check and post-insertion MRI check](#verification-narrative--2-marks) · [Simulated tip errors for T1–T3](#target-specific-inverse-kinematics--2-marks) |

### Experimental frame and targets · 2 marks

A phantom is a physical model used to test the targeting procedure. Here it is represented by a schematic prostate with three fixed lesions ([`TARGETS`](targeting_workflow/targeting_workflow.py)). At home, the robot and MRI coordinate frames coincide. The needle starts at the shaft center labeled Ctr and points toward −Y and +Z at 45°. Positive translation moves along +Z, positive rotation follows the right-hand rule about +Z, and insertion is distance along the needle.

### Target-specific inverse kinematics · 2 marks

For the targeting section, we used inverse kinematics ([`inverse_kinematics`](targeting_workflow/targeting_workflow.py)) to work backward from the desired tip position to the three robot settings. Rotation points the needle toward the lesion, insertion covers the radial distance from the shaft, and translation handles the remaining distance along Z.

For target $(x,y,z)$, let $r=\sqrt{x^2+y^2}$ be its perpendicular distance from the shaft. The rotation $\theta$, insertion $s$, and translation $t$ satisfy

$$
\theta=\operatorname{atan2}(x,-y),\qquad
s=\frac{r}{\sin 45^\circ},\qquad
t=z-s\cos 45^\circ.
$$

The table reports insertion $s$ as distance along the needle. The page 2 handout diagram writes the unrotated tip as M4 = $(0,-d,d)$. At 45°, its per-axis depth is $d=s/\sqrt{2}$. For T1, 72.11 mm of needle travel gives a depth of 50.99 mm.

| Target | Target XYZ (mm) | Translation (mm) | Rotation (°) | Insertion along needle (mm) | Forward tip XYZ (mm) | Tip error (mm) |
|---|---|---:|---:|---:|---|---:|
| T1 | (-10.00, -50.00, 55.00) | 4.01 | -11.31 | 72.11 | (-10.00, -50.00, 55.00) | 7.11e-15 |
| T2 | (10.00, -60.00, 55.00) | -5.83 | 9.46 | 86.02 | (10.00, -60.00, 55.00) | 1.78e-15 |
| T3 | (10.00, -55.00, 40.00) | -15.90 | 10.30 | 79.06 | (10.00, -55.00, 40.00) | 1.78e-15 |

T2 and T3 need positive rotation because they lie on the other side of the home needle plane from T1.

### Predicted marker positions · 2 marks

M1, M2 and M3 are attached to the shaft, so insertion does not move them. For each target, the module rotates their home coordinates around Z and then shifts them by the shaft translation along Z using the shared homogeneous transformation and point transformation functions ([`predicted_markers`](targeting_workflow/targeting_workflow.py)). The needle tip then advances by the insertion distance while the markers stay in the aimed shaft position. All coordinates are reported in the fixed MRI frame.

| Target | M1 XYZ (mm) | M2 XYZ (mm) | M3 XYZ (mm) |
|---|---|---|---|
| T1 | (-11.77, -58.83, -95.99) | (0.00, 0.00, -95.99) | (-1.96, -9.81, -15.99) |
| T2 | (9.86, -59.18, -105.83) | (0.00, 0.00, -105.83) | (1.64, -9.86, -25.83) |
| T3 | (10.73, -59.03, -115.90) | (0.00, 0.00, -115.90) | (1.79, -9.84, -35.90) |

### 3D scene and configurations · 2 marks

The first panel shows the robot at home, and the other three show the needle after insertion for T1, T2 and T3 from the same viewpoint ([`plot_phantom`](targeting_workflow/targeting_workflow.py)). The teal dots are the shaft markers, the open circles are the targets, and the filled orange point is the tip calculated from the joint settings. We used a 30 mm radius and a centre of (0, −55, 50) mm for the prostate wireframe; it is there to make the geometry easier to understand rather than to represent patient data. The longitudinal centre differs from the $z_c=0$ assumption in Sections 2 and 7 because this is a separate phantom configuration.

![Home and three targeting configurations with labeled markers and needle tips](figures/targeting-workflow/home-and-three-targets.png)

### Verification narrative · 2 marks

We would use two MRI acquisitions during the phantom experiment because they answer two different questions.

1. **Before insertion, verify the shaft pose.** After rotating and translating, acquire the three frequency-encoded marker readouts. Reconstruct M1–M3 and compare their scanner coordinates with the predicted marker positions for that target.
2. **After insertion, verify the needle tip.** Advance the planned distance, acquire a new cross-sectional MRI image, identify the tip and the lesion, and measure their 3D separation.

As a final check, the module calculates the tip again from the joint settings ([`forward_tip`](targeting_workflow/targeting_workflow.py)) and measures its distance from the requested target. The largest error is about 7.1 × 10⁻¹⁵ mm, which is just floating-point rounding. This confirms that the inverse and forward calculations agree for the ideal straight-needle model. It does not prove that a real insertion would be this accurate, since the assignment does not include a post-insertion phantom scan.

### Discussion and limitations

Overall, the marker tracker recovered all 12 supplied marker positions with an RMS 3D error of 2.28 mm. Remaining errors may reflect finite sampling, noise and overlapping peaks when markers share, or nearly share, a coordinate. Consistent offsets in some directions also suggest possible systematic localization bias. The targeting calculations reach all three targets exactly in the simulation, but that result assumes a rigid robot, perfect joint motion and a straight needle. A real experiment could also include calibration error, needle bending and movement of the phantom. The two-step MRI check described above would be needed to measure the actual placement error.
