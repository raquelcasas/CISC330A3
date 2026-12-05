# CISC330A3 · Tracking and visualization

This repo covers the two sections I worked on, worth 29 marks altogether. There is one main script for each section, and this README explains what I did, why I did it, and what results I got.

| Section | Marks | Code | Result |
|---|---:|---|---|
| [MRI Marker Localization](#1-mri-marker-localization--19-marks) | 19 | [marker_localization.py](marker_localization.py) | 12 marker positions recovered, 2.28 mm RMS 3D error, 3.60 mm worst case |
| [Targeting Workflow](#2-targeting-workflow--10-marks) | 10 | [targeting_workflow.py](targeting_workflow.py) | All three needle tips land on their targets (error below 10⁻¹⁰ mm in the ideal model) |

The mark breakdowns follow pages 8–9 of the assignment rubric. [MRI Marker Localization breakdown](#marker-localization-rubric) · [Targeting Workflow breakdown](#targeting-workflow-rubric)

## Run it

From the project root, create a virtual environment with Python 3.10 or newer. On macOS or Linux, run the two commands below. On Windows, create the environment with `py -m venv .venv` and activate it in PowerShell with `.\.venv\Scripts\Activate.ps1`.

```sh
python3 -m venv .venv
source .venv/bin/activate
```

Then install the dependencies and run the checks inside the active environment.

```sh
python -m pip install -r requirements.txt
python marker_localization.py     # prints the case tables, writes figures/mri-marker-localization/
python targeting_workflow.py      # prints the target tables, writes the figure in figures/targeting-workflow/
python -m unittest -v             # four regression checks
```

The tables below come directly from the output of the two scripts. [Figures by assignment question](figures/README.md)

I generated the saved plots with Python 3.14.2, NumPy 2.4.0, SciPy 1.16.3, and Matplotlib 3.10.8. I also tested a fresh install and reproduced all 18 numerical rows with the versions selected by pip. The plots may look slightly different with other Matplotlib versions.

### Using the functions in another section

A teammate can import the functions directly from another script in the project root. This example recovers the measured markers from the home scan, then calculates the expected shaft markers and tip for T1.

```python
from marker_localization import DATA, localize, read_scan
from targeting_workflow import TARGETS, forward_tip, inverse_kinematics, predicted_markers

positions, signals = read_scan(DATA / "Case-1-ideal_home.csv")
tracking = localize(positions, signals, known_origin=(0, 0, 0))
measured_markers = tracking.markers

joints = inverse_kinematics(TARGETS["T1"])
expected_markers = predicted_markers(joints)
tip = forward_tip(joints)
```

Both marker arrays have shape `(3, 3)`. Rows are M1, M2, M3 and columns are X, Y, Z in mm. Measured coordinates use the scanner frame. The phantom targets, predicted markers, and tip use the home robot frame, which coincides with the scanner frame for this experiment. Pass `known_origin` only for a known scanner pivot, as in the four supplied scans. For an unknown pivot, omit the argument and inspect `tracking.alternatives` before relying on a near-tied labeling. The joint fields are `translation_mm`, `rotation_deg`, and `insertion_mm`.

## 1. MRI Marker Localization · 19 marks

**Where are the three robot markers in the MRI scanner?** Each CSV in [data](data/) gives three signal traces, one along each scanner axis. The tracker estimates a labeled (X, Y, Z) position in millimetres for M1, M2 and M3.

### Marker localization rubric

| Rubric criterion | Marks | Where in the code | Evidence for grading |
|---|---:|---|---|
| Frequency-encoding approach | 3 | [Detect and center peaks](marker_localization.py#L66) | [How one peak per axis gives a 3D coordinate](#frequency-encoding-approach--3-marks) · [Annotated X, Y and Z traces](figures/mri-marker-localization/case-1-ideal-home.png) |
| Software module for marker identification and coordinate reconstruction | 5 | [Reconstruct M1–M3](marker_localization.py#L146) · [Score candidate assignments](marker_localization.py#L109) | [How the tracker handles shared peaks, unequal brightness and competing labels](#marker-identification-and-reconstruction--5-marks) |
| Case 1 · Ideal home | 2 | [Home case](marker_localization.py#L163) | [Predicted vs. measured M1–M3 and their errors](#case-1-results) · [Shared X and Z peaks](figures/mri-marker-localization/case-1-ideal-home.png) |
| Case 2 · X +30° | 3 | [X rotation case](marker_localization.py#L164) | [Predicted vs. measured M1–M3 and their errors](#case-2-results) · [Shared M1/M3 Y peak](figures/mri-marker-localization/case-2-x30.png) |
| Case 3 · X +30°, then Z +15° | 3 | [X–Z rotation case](marker_localization.py#L165) · [Fit the scanner origin](marker_localization.py#L101) | [Coordinate errors and comparison of all three near-tied labelings](#case-3-results) · [Readout plot](figures/mri-marker-localization/case-3-x30-z15.png) |
| Case 4 · X +30°, then Y +30° | 3 | [X–Y rotation case](marker_localization.py#L166) | [Predicted vs. measured M1–M3 and their errors](#case-4-results) · [Three distinct X peaks](figures/mri-marker-localization/case-4-x30-y30.png) |

For each case, I rotate the home geometry to get the expected positions, run the same tracker on the matching CSV, and calculate the 3D distance between each expected and measured point. [Ground-truth calculation](marker_localization.py#L170) · [Measurement and error calculation](marker_localization.py#L219)

### Frequency-encoding approach · 3 marks

A magnetic-field gradient makes the resonance frequency change with position along the selected axis. This means a peak near −60 mm on the Y trace tells us that a marker is close to the plane Y = −60 mm. We can then match it with peaks on the X and Z traces to recover a 3D position. If multiple markers have the same coordinate on one axis, their signals can combine into a single peak. The CSV already gives the position of each sample in millimetres.

My detector ([`detect_peaks`](marker_localization.py#L66)) first smooths each trace with a Gaussian of width σ = 0.9 samples. I used the median to estimate the background and 1.4826 times the median absolute deviation to estimate the noise. A peak has to clear four noise scales in both prominence and height, with a minimum threshold of 0.01. I then use a signal-weighted average within ±5 mm to estimate the centre between samples. Neighbouring windows are split at their midpoint. This was enough to recover the weak home Y peak for M3 at −10.51 mm.

### Marker identification and reconstruction · 5 marks

The main difficulty is that the scanner gives us peaks on each axis, but it does not say which marker produced each peak. My tracker ([`associate_markers`](marker_localization.py#L109), called from [`localize`](marker_localization.py#L146)) tries different combinations of the X, Y and Z peaks and checks whether the three reconstructed points match the robot's known triangle. I also allow one peak to belong to more than one marker. For example, all three home markers have X = 0, so the same measured X peak has to be used for all three.

The known distances are 60.00 mm for M1–M2, 94.34 mm for M1–M3, and 80.62 mm for M2–M3. I reject a candidate if any distance is off by more than 10 mm. I rank the remaining candidates using both their distance errors and how well they explain the measured peak areas. This matters because each marker can have a different brightness, while markers that overlap on one axis contribute to the same peak ([`signal_residual`](marker_localization.py#L91)). The score uses 2.5 mm for the distance scale and 0.15 for the per-axis area fractions. These are heuristic values that worked consistently across the four supplied scans.

If two scores are within one unit, I keep both assignments instead of pretending the choice is certain. Since all four supplied poses rotate around the scanner origin, I can fit the robot pose for each assignment ([`inferred_origin`](marker_localization.py#L101)) and see which one gives an origin closest to zero. I only use that to break a tie when the difference is larger than one sample, or 1 mm. The tracker can still be used when the pivot is unknown; in that case it reports the competing assignments for the user to inspect.

### The four cases · 2 + 3 + 3 + 3 marks

The prediction ([`ground_truth`](marker_localization.py#L170)) starts from the home positions M1 = (0, −60, −100), M2 = (0, 0, −100) and M3 = (0, −10, −20) mm and applies the prescribed rotations about fixed scanner axes in order. **3D error** is the straight-line distance between the predicted and measured position of a marker.

**Case numbering follows the PDF.** Its Case 3 is the X-then-Z scan in `Case-4-rx30_rz15.csv`, and its Case 4 is the X-then-Y scan in `Case-3-rx30_ry30.csv` ([`CASES`](marker_localization.py#L162)). The signals support the rotation names on the files: the Z peaks stay in place when the second rotation is about Z and shift when it is about Y.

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

## 2. Targeting Workflow · 10 marks

**How should the robot move to reach each lesion, and where does the needle tip land?** For each of the three targets supplied in the assignment, the simulation computes the robot settings, predicts the shaft marker positions, and checks the resulting tip against the target.

### Targeting workflow rubric

| Rubric criterion | Marks | Where in the code | Evidence for grading |
|---|---:|---|---|
| Experimental frame and targets | 2 | [Home marker coordinates](marker_localization.py#L24) · [T1–T3 and home needle direction](targeting_workflow.py#L15) | [Coincident home frames and axis conventions](#experimental-frame-and-targets--2-marks) · [Target XYZ column](#target-specific-inverse-kinematics--2-marks) |
| Target-specific inverse kinematics | 2 | [Calculate the three joint settings](targeting_workflow.py#L27) | [Equations and the translation, rotation and insertion for each lesion](#target-specific-inverse-kinematics--2-marks) |
| Predicted marker positions | 2 | [Apply shaft motion](targeting_workflow.py#L36) · [Predict M1–M3](targeting_workflow.py#L41) | [Nine post-motion positions in the MRI frame](#predicted-marker-positions--2-marks) |
| 3D scene and configurations | 2 | [Draw one configuration](targeting_workflow.py#L51) · [Assemble the four panels](targeting_workflow.py#L103) | [Home and the three inserted-needle configurations](figures/targeting-workflow/home-and-three-targets.png) |
| Verification narrative | 2 | [Calculate the forward tip](targeting_workflow.py#L45) · [Check tip against target](targeting_workflow.py#L143) | [Pre-insertion marker check and post-insertion MRI check](#verification-narrative--2-marks) · [Simulated tip errors for T1–T3](#target-specific-inverse-kinematics--2-marks) |

### Experimental frame and targets · 2 marks

A phantom is a physical model used to test the targeting procedure. Here it is represented by a schematic prostate with three fixed lesions ([`TARGETS`](targeting_workflow.py#L15)). At home, the robot and MRI coordinate frames coincide. The needle starts at the shaft center labeled Ctr and points toward −Y and +Z at 45°. Positive translation moves along +Z, positive rotation follows the right-hand rule about +Z, and insertion is distance along the needle.

### Target-specific inverse kinematics · 2 marks

For the targeting section, I used inverse kinematics ([`inverse_kinematics`](targeting_workflow.py#L27)) to work backward from the desired tip position to the three robot settings. Rotation points the needle toward the lesion, insertion covers the radial distance from the shaft, and translation handles the remaining distance along Z.

For target $(x,y,z)$, let $r=\sqrt{x^2+y^2}$ be its perpendicular distance from the shaft. The rotation $\theta$, insertion $s$, and translation $t$ satisfy

$$
\theta=\operatorname{atan2}(x,-y),\qquad
s=\frac{r}{\sin 45^\circ},\qquad
t=z-s\cos 45^\circ.
$$

The table reports insertion $s$ as distance along the needle. The page 2 handout diagram writes the unrotated tip as M4 = $(0,-d,d)$. At 45°, its per-axis depth is $d=s/\sqrt{2}$. For T1, 72.11 mm of needle travel gives a depth of 50.99 mm.

| Target | Target XYZ (mm) | Translation (mm) | Rotation (°) | Insertion along needle (mm) | Forward tip XYZ (mm) | Tip error (mm) |
|---|---|---:|---:|---:|---|---:|
| T1 | (-10.00, -50.00, 55.00) | 4.01 | -11.31 | 72.11 | (-10.00, -50.00, 55.00) | 7.32e-15 |
| T2 | (10.00, -60.00, 55.00) | -5.83 | 9.46 | 86.02 | (10.00, -60.00, 55.00) | 0.00e+00 |
| T3 | (10.00, -55.00, 40.00) | -15.90 | 10.30 | 79.06 | (10.00, -55.00, 40.00) | 1.78e-15 |

T2 and T3 need positive rotation because they lie on the other side of the home needle plane from T1.

### Predicted marker positions · 2 marks

M1, M2 and M3 are attached to the shaft, so insertion does not move them. For each target, I rotate their home coordinates around Z and then shift them by the shaft translation along Z ([`predicted_markers`](targeting_workflow.py#L41)). The needle tip then advances by the insertion distance while the markers stay in the aimed shaft position. All coordinates are reported in the fixed MRI frame.

| Target | M1 XYZ (mm) | M2 XYZ (mm) | M3 XYZ (mm) |
|---|---|---|---|
| T1 | (-11.77, -58.83, -95.99) | (0.00, 0.00, -95.99) | (-1.96, -9.81, -15.99) |
| T2 | (9.86, -59.18, -105.83) | (0.00, 0.00, -105.83) | (1.64, -9.86, -25.83) |
| T3 | (10.73, -59.03, -115.90) | (0.00, 0.00, -115.90) | (1.79, -9.84, -35.90) |

### 3D scene and configurations · 2 marks

The first panel shows the robot at home, and the other three show the needle after insertion for T1, T2 and T3 from the same viewpoint ([`plot_phantom`](targeting_workflow.py#L103)). The teal dots are the shaft markers, the open circles are the targets, and the filled orange point is the tip calculated from the joint settings. I used a 30 mm radius and a centre of (0, −55, 50) mm for the prostate wireframe; it is there to make the geometry easier to understand rather than to represent patient data.

![Home and three targeting configurations with labeled markers and needle tips](figures/targeting-workflow/home-and-three-targets.png)

### Verification narrative · 2 marks

I would use two MRI acquisitions during the phantom experiment because they answer two different questions.

1. **Before insertion, verify the shaft pose.** After rotating and translating, acquire the three frequency-encoded marker readouts. Reconstruct M1–M3 and compare their scanner coordinates with the predicted marker positions for that target.
2. **After insertion, verify the needle tip.** Advance the planned distance, acquire a new cross-sectional MRI image, identify the tip and the lesion, and measure their 3D separation.

As a final check, I calculate the tip again from the joint settings ([`forward_tip`](targeting_workflow.py#L45)) and measure its distance from the requested target. The largest error is about 7.3 × 10⁻¹⁵ mm, which is just floating-point rounding. This confirms that the inverse and forward calculations agree for the ideal straight-needle model. It does not prove that a real insertion would be this accurate, since the assignment does not include a post-insertion phantom scan.

### Discussion and limitations

Overall, the marker tracker recovered all 12 supplied marker positions with an RMS 3D error of 2.28 mm. Most of the remaining error comes from the finite sampling of the traces and from peaks that overlap when markers share, or nearly share, a coordinate. The targeting calculations reach all three targets exactly in the simulation, but that result assumes a rigid robot, perfect joint motion and a straight needle. A real experiment could also include calibration error, needle bending and movement of the phantom. The two-step MRI check described above would be needed to measure the actual placement error.
