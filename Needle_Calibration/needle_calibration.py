"""Simulate and estimate the needle angle and insertion-dependent deflection."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Sequence

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from numpy.typing import NDArray

from .config_needle_calibration import (
    CALIBRATION_POSES,
    FIGURE_PATH,
    GROUND_TRUTH_ANGLE_DEG,
    GROUND_TRUTH_DEFLECTION_COEFFICIENT_PER_MM,
    HOME_MARKERS_ROBOT_MM,
    INSERTION_STEP_MM,
    MAX_CALIBRATION_DEPTH_MM,
    NEEDLE_EXIT_ROBOT_MM,
    CalibrationFit,
    CalibrationObservations,
    CalibrationStep,
)


def design_calibration_sequence() -> tuple[CalibrationStep, ...]:
    """Plan a repeatable scan that samples depth and changes the robot pose.

    The first pass is at home. Later passes change robot translation and
    rotation to check that marker-based frame registration removes pose changes.
    The four robot poses are independent positioning configurations; the
    needle's cumulative rotation is derived separately from each insertion
    depth. Each 5 mm depth increment adds one full needle revolution.
    """
    # Include both zero insertion and the maximum calibration depth.
    depths_mm = np.arange(
        0.0,
        MAX_CALIBRATION_DEPTH_MM + INSERTION_STEP_MM,
        INSERTION_STEP_MM,
    )
    # Repeat the same insertion sweep at each distinct robot pose.
    return tuple(
        CalibrationStep(translation, rotation, float(depth))
        for translation, rotation in CALIBRATION_POSES
        for depth in depths_mm
    )


def _rotation_z(rotation_deg: float) -> NDArray[np.float64]:
    # This is the robot's axial positioning joint, not needle spin.
    angle_rad = math.radians(rotation_deg)
    cosine = math.cos(angle_rad)
    sine = math.sin(angle_rad)
    return np.array(
        [
            [cosine, -sine, 0.0],
            [sine, cosine, 0.0],
            [0.0, 0.0, 1.0],
        ],
        dtype=float,
    )


def _needle_direction(angle_deg: float) -> NDArray[np.float64]:
    # The ideal needle path lies in the robot YZ plane, angled from +Z.
    angle_rad = math.radians(angle_deg)
    return np.array([0.0, -math.sin(angle_rad), math.cos(angle_rad)])


def simulate_calibration_observations(
    steps: Sequence[CalibrationStep] | None = None,
) -> CalibrationObservations:
    """Generate ideal MRI-frame M1-M4 positions for the assignment's needle.

    The assignment gives a scalar deflection law but not its lateral direction.
    For a 3D simulation, the initial deflection direction is robot +X,
    perpendicular to the home needle trajectory, and spins around that
    trajectory once per 5 mm of insertion.
    """
    motion_steps = tuple(design_calibration_sequence() if steps is None else steps)
    if not motion_steps:
        raise ValueError("At least one calibration step is required.")

    # Store one row of four marker locations for each requested motion step.
    marker_observations = np.empty((len(motion_steps), 4, 3), dtype=float)
    reference_lateral = np.array([1.0, 0.0, 0.0])
    needle_direction = _needle_direction(GROUND_TRUTH_ANGLE_DEG)

    for index, step in enumerate(motion_steps):
        # Apply the robot pose to all markers after computing robot-frame M4.
        rotation = _rotation_z(step.rotation_deg)
        translation = np.array([0.0, 0.0, step.translation_mm])

        # M1-M3 undergo only rigid robot positioning, not needle spin.
        marker_observations[index, :3] = (
            HOME_MARKERS_ROBOT_MM @ rotation.T + translation
        )

        # Rotate the lateral bend direction around the ideal needle axis.
        # Since the reference is perpendicular to the axis, Rodrigues'
        # formula reduces to the cosine/cross-product expression below.
        spin_rad = math.radians(step.needle_rotation_deg)
        lateral_direction = (
            math.cos(spin_rad) * reference_lateral
            + math.sin(spin_rad) * np.cross(needle_direction, reference_lateral)
        )

        # The bend magnitude follows the assignment's quadratic model.
        depth_mm = step.insertion_depth_mm
        deflection_mm = (
            GROUND_TRUTH_DEFLECTION_COEFFICIENT_PER_MM * depth_mm**2
        )
        tip_robot_mm = (
            NEEDLE_EXIT_ROBOT_MM
            + depth_mm * needle_direction
            + deflection_mm * lateral_direction
        )
        # Convert the simulated tip from robot coordinates to MRI coordinates.
        marker_observations[index, 3] = rotation @ tip_robot_mm + translation

    return CalibrationObservations(motion_steps, marker_observations)


def _marker_frame(
    marker_positions_mm: NDArray[np.float64],
) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
    """Return a right-handed frame basis and centroid from three markers.

    This follows Math Primer, Part 1, p. 42: make a unit axis from A to B,
    cross it with AC for the normal, then form the remaining orthogonal axis.
    The basis vectors are columns, consistent with the Part 2 transform notes.
    """
    if marker_positions_mm.shape != (3, 3):
        raise ValueError("A marker frame must be defined by exactly 3 points.")

    # Construct an orthonormal, right-handed basis from the marker triangle.
    point_a, point_b, point_c = marker_positions_mm
    axis_i = point_b - point_a
    axis_i_length = float(np.linalg.norm(axis_i))
    if axis_i_length == 0.0:
        raise ValueError("The first two tracking markers cannot coincide.")
    axis_i = axis_i / axis_i_length

    axis_k = np.asarray(
        np.cross(axis_i, point_c - point_a), dtype=np.float64
    )
    axis_k_length = float(np.linalg.norm(axis_k))
    if axis_k_length == 0.0:
        raise ValueError("The three tracking markers cannot be collinear.")
    axis_k = axis_k / axis_k_length
    axis_j = np.asarray(np.cross(axis_k, axis_i), dtype=np.float64)
    basis = np.column_stack((axis_i, axis_j, axis_k)).astype(np.float64, copy=False)
    # Centroid supplies the origin for the marker-defined coordinate frame.
    centroid = np.mean(marker_positions_mm, axis=0)
    return basis, centroid


def _register_m4_to_robot_frame(
    marker_positions_mri_mm: NDArray[np.float64],
) -> NDArray[np.float64]:
    """Map one MRI-frame M1-M4 observation back into the home robot frame."""
    # Compare the known home marker frame with the observed MRI marker frame.
    reference_basis, reference_center = _marker_frame(HOME_MARKERS_ROBOT_MM)
    observed_basis, observed_center = _marker_frame(marker_positions_mri_mm[:3])

    # The primer's frame-change rule is R = B_observed B_reference^T;
    # translation then aligns the marker-triangle centroids.
    robot_to_mri_rotation = observed_basis @ reference_basis.T
    robot_to_mri_translation = (
        observed_center - robot_to_mri_rotation @ reference_center
    )
    # Invert the rigid transform and apply it to all four observed markers.
    mri_to_robot_rotation = robot_to_mri_rotation.T
    return (
        mri_to_robot_rotation
        @ (marker_positions_mri_mm - robot_to_mri_translation).T
    ).T


def estimate_needle_calibration(
    observations: CalibrationObservations,
) -> CalibrationFit:
    """Estimate central angle and lateral quadratic deflection from M1-M4.

    M1-M3 recover the robot pose for each MRI observation. The central angle
    uses the constraint that lateral deflection is perpendicular to the ideal
    needle direction, so the registered displacement projected onto that
    direction equals the known insertion depth.
    """
    depths_mm = np.array(
        [step.insertion_depth_mm for step in observations.steps], dtype=float
    )
    positive_depths = depths_mm > 0.0
    if np.count_nonzero(np.unique(depths_mm[positive_depths])) < 2:
        raise ValueError("At least two distinct positive depths are required.")

    # Remove robot translation/rotation from every MRI observation using M1-M3.
    robot_markers = np.stack(
        [
            _register_m4_to_robot_frame(marker_positions)
            for marker_positions in observations.marker_positions_mri_mm
        ]
    )
    tip_positions = robot_markers[:, 3]
    tip_displacements = tip_positions - NEEDLE_EXIT_ROBOT_MM

    # Perpendicular deflection implies Delta_p dot u = depth. For
    # u = [0, -sin(alpha), cos(alpha)], solve for [sin(alpha), cos(alpha)].
    direction_system = np.column_stack(
        (-tip_displacements[:, 1], tip_displacements[:, 2])
    )
    direction_components, *_ = np.linalg.lstsq(
        direction_system, depths_mm, rcond=None
    )
    direction_magnitude = float(np.linalg.norm(direction_components))
    if np.isclose(direction_magnitude, 0.0):
        raise ValueError("Unable to estimate a non-zero central needle direction.")
    direction_components /= direction_magnitude
    central_angle_deg = math.degrees(
        math.atan2(direction_components[0], direction_components[1])
    )

    direction = _needle_direction(central_angle_deg)
    straight_tip_positions = depths_mm[:, np.newaxis] * direction
    # The remaining component perpendicular to the axis is lateral bend.
    # Removing any along-axis residual keeps the bend estimate independent
    # of small errors in the fitted central direction.
    residuals = tip_displacements - straight_tip_positions
    lateral_residuals = residuals - (
        residuals @ direction
    )[:, np.newaxis] * direction
    observed_deflections_mm = np.linalg.norm(lateral_residuals, axis=1)

    # Fit deflection = c * depth^2 through the origin, as specified by the
    # assignment; c = (d^2 · deflection) / (d^2 · d^2).
    depth_squared = depths_mm**2
    denominator = float(np.dot(depth_squared, depth_squared))
    if denominator == 0.0:
        raise ValueError("The observations must include a positive insertion depth.")
    # Least squares estimates the quadratic coefficient through the origin.
    coefficient = float(np.dot(depth_squared, observed_deflections_mm) / denominator)
    predicted_deflections_mm = coefficient * depth_squared

    return CalibrationFit(
        central_angle_deg=central_angle_deg,
        deflection_coefficient_per_mm=coefficient,
        insertion_depths_mm=depths_mm,
        observed_deflections_mm=observed_deflections_mm,
        predicted_deflections_mm=predicted_deflections_mm,
        marker_positions_robot_mm=robot_markers,
    )


def create_calibration_figure(
    fit: CalibrationFit,
    output_path: Path = FIGURE_PATH,
) -> Path:
    """Save measured and fitted deflection against insertion depth."""
    # Create the output folder here so this also works from a clean checkout.
    output_path.parent.mkdir(parents=True, exist_ok=True)
    figure, axes = plt.subplots(figsize=(7.5, 5.0), constrained_layout=True)
    axes.scatter(
        fit.insertion_depths_mm,
        fit.observed_deflections_mm,
        color="tab:blue",
        label="Registered M4 observations",
        zorder=3,
    )
    plot_depths = np.linspace(
        0.0, float(np.max(fit.insertion_depths_mm)), 200
    )
    axes.plot(
        plot_depths,
        GROUND_TRUTH_DEFLECTION_COEFFICIENT_PER_MM * plot_depths**2,
        color="tab:green",
        linestyle="--",
        label="Simulation ground truth: 0.001 d²",
    )
    # Showing the assignment model and fitted curve together makes bias easy
    # to spot, rather than relying only on the printed coefficient.
    axes.plot(
        plot_depths,
        fit.deflection_coefficient_per_mm * plot_depths**2,
        color="tab:red",
        label=f"Least-squares fit: {fit.deflection_coefficient_per_mm:.6f} d²",
    )
    axes.set_title(f"Needle calibration (estimated central angle {fit.central_angle_deg:.3f}°)")
    axes.set_xlabel("Insertion depth (mm)")
    axes.set_ylabel("Lateral deflection from ideal trajectory (mm)")
    axes.grid(True, alpha=0.3)
    axes.legend()
    figure.savefig(output_path, dpi=180)
    plt.close(figure)
    return output_path


def main() -> None:
    """Run the reproducible MRI-marker simulation and print fit results."""
    observations = simulate_calibration_observations()
    fit = estimate_needle_calibration(observations)
    angle_error_deg = abs(fit.central_angle_deg - GROUND_TRUTH_ANGLE_DEG)
    coefficient_error = abs(
        fit.deflection_coefficient_per_mm
        - GROUND_TRUTH_DEFLECTION_COEFFICIENT_PER_MM
    )

    print("\nNeedle Calibration")
    print(f"Simulated M1-M4 MRI observations: {len(observations.steps)}")
    print(
        f"Central angle: estimated {fit.central_angle_deg:.6f} deg; "
        f"ground truth {GROUND_TRUTH_ANGLE_DEG:.6f} deg; "
        f"absolute error {angle_error_deg:.3e} deg"
    )
    print(
        f"Deflection coefficient: estimated "
        f"{fit.deflection_coefficient_per_mm:.9f} mm^-1; "
        f"ground truth {GROUND_TRUTH_DEFLECTION_COEFFICIENT_PER_MM:.9f} mm^-1; "
        f"absolute error {coefficient_error:.3e} mm^-1"
    )
    print(
        "At 50 mm insertion: "
        f"estimated {fit.deflection_coefficient_per_mm * 50.0**2:.6f} mm; "
        "ground truth 2.500000 mm"
    )
    print(f"Saved figure: {create_calibration_figure(fit)}")


if __name__ == "__main__":
    main()
