# Figures by assignment question

## MRI Marker Localization

Each graph compares the predicted M1–M3 coordinates with the peaks measured along scanner X, Y, and Z. Case numbers follow the assignment PDF. The CSV filenames reverse the numbers for Cases 3 and 4.

| Rubric question | What to look for | Graph | Results |
|---|---|---|---|
| Case 1 · Ideal home (2 marks) | Can the tracker recover three markers when all three share an X peak and two share a Z peak? | [Home readouts](mri-marker-localization/case-1-ideal-home.png) | [Case 1 table](../README.md#case-1-results) |
| Case 2 · X +30° (3 marks) | After the X rotation, how closely do the detected coordinates match the predictions when M1 and M3 share a Y peak? | [X rotation readouts](mri-marker-localization/case-2-x30.png) | [Case 2 table](../README.md#case-2-results) |
| Case 3 · X +30°, then Z +15° (3 marks) | Which markers share X and Y peaks, and how does the known scanner pivot resolve the competing labels? | [X then Z readouts](mri-marker-localization/case-3-x30-z15.png) | [Case 3 table and competing labels](../README.md#case-3-results) |
| Case 4 · X +30°, then Y +30° (3 marks) | Does the tracker recover the three distinct X coordinates after the second rotation? | [X then Y readouts](mri-marker-localization/case-4-x30-y30.png) | [Case 4 table](../README.md#case-4-results) |

The home graph also illustrates the **frequency-encoding approach (3 marks)**. Read one coordinate from each axis. A label such as M1/M2 identifies a peak shared by both markers. [Method and code](../README.md#frequency-encoding-approach--3-marks)

## Targeting Workflow

| Rubric question | What to look for | Figure | Results |
|---|---|---|---|
| 3D scene and configurations (2 marks) | Where is the needle at home, and does its tip reach each lesion after insertion? The four panels show home, T1, T2, and T3. Compare the filled tip with the open target circle. | [Home and three targeting configurations](targeting-workflow/home-and-three-targets.png) | [Forward tip coordinates and errors](../README.md#target-specific-inverse-kinematics--2-marks) |
