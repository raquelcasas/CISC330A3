"""Configuration and data types for robot kinematics."""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path


NEEDLE_ANGLE_DEG = 45.0
FIGURE_PATH = (
    Path(__file__).resolve().parents[1]
    / "figures"
    / "robot-kinematics"
    / "kinematics-ground-truth-tests.png"
)


@dataclass(frozen=True)
class JointConfiguration:
    """Robot settings, with translation and insertion in mm and rotation in degrees."""

    translation_mm: float
    rotation_deg: float
    insertion_mm: float

    def __post_init__(self) -> None:
        values = (self.translation_mm, self.rotation_deg, self.insertion_mm)
        if not all(math.isfinite(value) for value in values):
            raise ValueError("Joint settings must all be finite numbers.")


@dataclass(frozen=True)
class GroundTruthCase:
    """A paper-computed target used to check inverse and forward kinematics."""

    name: str
    joints: JointConfiguration
    target_mm: tuple[float, float, float]


# The first two cases isolate translation and rotation relative to a fixed
# inserted needle. The third uses all three stages. Values follow the assignment
# convention: the home needle points toward -Y and +Z at 45 degrees.
GROUND_TRUTH_CASES = (
    GroundTruthCase(
        "Pure translation",
        JointConfiguration(10.0, 0.0, 0.0),
        (0.0, 0.0, 10.0),
    ),
    GroundTruthCase(
        "Pure rotation (20 mm insertion held fixed)",
        JointConfiguration(0.0, 90.0, 20.0),
        (20.0 / math.sqrt(2.0), 0.0, 20.0 / math.sqrt(2.0)),
    ),
    GroundTruthCase(
        "Combined motion",
        JointConfiguration(12.0, -30.0, 50.0),
        (
            -50.0 / (2.0 * math.sqrt(2.0)),
            -50.0 * math.sqrt(3.0) / (2.0 * math.sqrt(2.0)),
            12.0 + 50.0 / math.sqrt(2.0),
        ),
    ),
)
