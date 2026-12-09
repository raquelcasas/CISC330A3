"""Configuration and data types for needle calibration."""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path

import numpy as np
from numpy.typing import NDArray


GROUND_TRUTH_ANGLE_DEG = 45.0
GROUND_TRUTH_DEFLECTION_COEFFICIENT_PER_MM = 0.001
INSERTION_STEP_MM = 5.0
MAX_CALIBRATION_DEPTH_MM = 50.0
# Needle spin follows insertion depth, independently of robot axial positioning.
# Reusing the scan step keeps the one-revolution-per-step model in sync with sampling.
NEEDLE_REVOLUTION_DISTANCE_MM = INSERTION_STEP_MM
NEEDLE_REVOLUTION_DEG = 360.0
# Each pair is the robot's Z translation and axial rotation for one scan pass.
CALIBRATION_POSES = (
    (0.0, 0.0),
    (0.0, 90.0),
    (10.0, 180.0),
    (-10.0, 270.0),
)
FIGURE_PATH = (
    Path(__file__).resolve().parents[1]
    / "figures"
    / "needle-calibration"
    / "needle-deflection-calibration.png"
)

# M1-M3 are fixed to the robot, so they let us undo each robot pose later.
# Coordinates are the documented home positions in robot-frame millimetres.
HOME_MARKERS_ROBOT_MM = np.array(
    [
        [0.0, -60.0, -100.0],
        [0.0, 0.0, -100.0],
        [0.0, -10.0, -20.0],
    ],
    dtype=float,
)
# The needle exits at the robot origin before insertion starts.
NEEDLE_EXIT_ROBOT_MM = np.array([0.0, 0.0, 0.0], dtype=float)


@dataclass(frozen=True)
class CalibrationStep:
    """One robot pose and insertion depth during the calibration scan."""

    translation_mm: float
    rotation_deg: float
    insertion_depth_mm: float

    @property
    def needle_rotation_deg(self) -> float:
        """Cumulative needle rotation caused by insertion, not robot pose."""
        return (
            NEEDLE_REVOLUTION_DEG
            * self.insertion_depth_mm
            / NEEDLE_REVOLUTION_DISTANCE_MM
        )

    def __post_init__(self) -> None:
        # Reject invalid robot-joint and insertion values at construction time.
        values = (self.translation_mm, self.rotation_deg, self.insertion_depth_mm)
        if not all(math.isfinite(value) for value in values):
            raise ValueError("Calibration motion settings must be finite.")
        if self.insertion_depth_mm < 0.0:
            raise ValueError("Calibration insertion depth cannot be negative.")


@dataclass(frozen=True)
class CalibrationObservations:
    """MRI-localized M1-M4 positions paired with each known insertion depth."""

    steps: tuple[CalibrationStep, ...]
    marker_positions_mri_mm: NDArray[np.float64]

    def __post_init__(self) -> None:
        positions = np.asarray(self.marker_positions_mri_mm, dtype=float)
        expected_shape = (len(self.steps), 4, 3)
        if positions.shape != expected_shape:
            raise ValueError(
                "marker_positions_mri_mm must have shape "
                f"{expected_shape}, got {positions.shape}."
            )
        if not np.all(np.isfinite(positions)):
            raise ValueError("MRI marker positions must all be finite.")
        object.__setattr__(self, "marker_positions_mri_mm", positions)


@dataclass(frozen=True)
class CalibrationFit:
    """Estimated needle angle and quadratic deflection from marker observations."""

    central_angle_deg: float
    deflection_coefficient_per_mm: float
    insertion_depths_mm: NDArray[np.float64]
    observed_deflections_mm: NDArray[np.float64]
    predicted_deflections_mm: NDArray[np.float64]
    marker_positions_robot_mm: NDArray[np.float64]
