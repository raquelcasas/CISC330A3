"""Forward and inverse kinematics for the MRI-guided robot."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Sequence

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from numpy.typing import NDArray

from .config_robot_kinematics import (
    FIGURE_PATH,
    GROUND_TRUTH_CASES,
    NEEDLE_ANGLE_DEG,
    GroundTruthCase,
    JointConfiguration,
)


def _point3(point_mm: Sequence[float], name: str) -> NDArray[np.float64]:
    # Validate once at the API boundary, before any indexing or geometry.
    point = np.asarray(point_mm, dtype=float)
    if point.shape != (3,):
        raise ValueError(f"{name} must contain exactly three coordinates.")
    if not np.all(np.isfinite(point)):
        raise ValueError(f"{name} coordinates must all be finite.")
    return point


def _home_needle_direction(rotation_deg: float) -> NDArray[np.float64]:
    """Return the unit needle direction after rotation about the robot +Z axis."""
    rotation_rad = math.radians(rotation_deg)
    needle_angle_rad = math.radians(NEEDLE_ANGLE_DEG)

    # Math Primer, Part 2, pp. 55 and 59-66: use column vectors and left-multiply
    # by rotations. Rz(theta) Rx(alpha) [0, 0, 1]^T gives this direction.
    return np.array(
        [
            math.sin(rotation_rad) * math.sin(needle_angle_rad),
            -math.cos(rotation_rad) * math.sin(needle_angle_rad),
            math.cos(needle_angle_rad),
        ],
        dtype=float,
    )


def forward_kinematics(joints: JointConfiguration) -> NDArray[np.float64]:
    """Return the needle-tip XYZ in the home robot frame, in millimetres.

    Translation moves the needle origin along +Z. Rotation follows the
    right-hand rule about +Z. Insertion is signed distance along the needle,
    which points toward -Y and +Z at the home angle.
    """
    # The translation stage moves the needle's origin; insertion then starts
    # at that point and follows the rotated unit direction.
    needle_origin_mm = np.array([0.0, 0.0, joints.translation_mm])
    return needle_origin_mm + joints.insertion_mm * _home_needle_direction(
        joints.rotation_deg
    )


def inverse_kinematics(target_mm: Sequence[float]) -> JointConfiguration:
    """Return translation, rotation, and insertion for a reachable XYZ target.

    The fixed 45-degree needle angle follows the assignment's robot diagram.
    At the robot axis (x=y=0), insertion is zero and rotation is set to zero,
    since rotation is not observable from that target.
    """
    x_mm, y_mm, z_mm = _point3(target_mm, "target_mm")
    needle_angle_rad = math.radians(NEEDLE_ANGLE_DEG)
    radial_distance_mm = math.hypot(x_mm, y_mm)

    if radial_distance_mm == 0.0:
        # On the Z axis there is no inserted-needle component to infer, and
        # rotation cannot be recovered from a point on the axis.
        return JointConfiguration(z_mm, 0.0, 0.0)

    # The projection of the needle has length insertion * sin(angle).
    insertion_mm = radial_distance_mm / math.sin(needle_angle_rad)
    # atan2 follows this model's +X / -Y rotation convention.
    rotation_deg = math.degrees(math.atan2(x_mm, -y_mm))
    # Remove the needle's Z contribution to recover the translation stage.
    translation_mm = z_mm - insertion_mm * math.cos(needle_angle_rad)
    return JointConfiguration(translation_mm, rotation_deg, insertion_mm)


def create_ground_truth_figure(output_path: Path = FIGURE_PATH) -> Path:
    """Save a 3D visualization of the three precomputed kinematics cases."""
    output_path.parent.mkdir(parents=True, exist_ok=True)
    figure = plt.figure(figsize=(14, 4.8), constrained_layout=True)

    for panel_index, case in enumerate(GROUND_TRUTH_CASES, start=1):
        axes = figure.add_subplot(1, 3, panel_index, projection="3d")
        translation_origin = np.array([0.0, 0.0, case.joints.translation_mm])
        target = np.asarray(case.target_mm, dtype=float)

        axes.plot(
            [0.0, translation_origin[0]],
            [0.0, translation_origin[1]],
            [0.0, translation_origin[2]],
            color="tab:orange",
            linestyle="--",
            label="Translation stage",
        )
        axes.plot(
            [translation_origin[0], target[0]],
            [translation_origin[1], target[1]],
            [translation_origin[2], target[2]],
            color="tab:blue",
            marker="o",
            label="Inserted needle",
        )
        axes.text(target[0], target[1], target[2], " tip")
        axes.set_title(case.name)
        axes.set_xlabel("X (mm)")
        axes.set_ylabel("Y (mm)")
        axes.set_zlabel("Z (mm)")
        axes.legend(fontsize=8, loc="best")
        axes.set_box_aspect((1, 1, 1))

    figure.suptitle("Robot kinematics: assignment ground-truth cases")
    figure.savefig(output_path, dpi=180)
    plt.close(figure)
    return output_path


def main() -> None:
    """Run the paper-computed kinematics examples and save their figure."""
    print("\nRobot Kinematics")
    print(
        f"{'Case':43} {'Expected tip (mm)':34} "
        f"{'Inverse settings (t, theta, s)':38} {'FK error (mm)':>14}"
    )
    for case in GROUND_TRUTH_CASES:
        recovered_joints = inverse_kinematics(case.target_mm)
        recovered_tip = forward_kinematics(recovered_joints)
        error_mm = float(
            np.linalg.norm(recovered_tip - np.asarray(case.target_mm, dtype=float))
        )
        print(
            f"{case.name:43} {str(tuple(round(v, 3) for v in case.target_mm)):34} "
            f"({recovered_joints.translation_mm:7.3f}, "
            f"{recovered_joints.rotation_deg:7.3f}, "
            f"{recovered_joints.insertion_mm:7.3f}) "
            f"{error_mm:14.3e}"
        )
    print(f"Saved figure: {create_ground_truth_figure()}")


if __name__ == "__main__":
    main()
