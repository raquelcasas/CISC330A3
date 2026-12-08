"""Regression tests for the assignment's robot kinematics examples."""

import math
import unittest

import numpy as np

from Robot_Kinematics.robot_kinematics import (
    GROUND_TRUTH_CASES,
    JointConfiguration,
    forward_kinematics,
    inverse_kinematics,
)


class RobotKinematicsTests(unittest.TestCase):
    def test_pure_translation_matches_hand_computed_tip(self) -> None:
        case = GROUND_TRUTH_CASES[0]
        expected_tip = np.array([0.0, -55.0, -5.0])
        np.testing.assert_allclose(case.target_mm, expected_tip, atol=1e-12)
        np.testing.assert_allclose(
            forward_kinematics(case.joints), expected_tip, atol=1e-12
        )
        recovered = inverse_kinematics(case.target_mm)
        self.assertAlmostEqual(recovered.translation_mm, -60.0)
        self.assertAlmostEqual(recovered.rotation_deg, 0.0)
        self.assertAlmostEqual(recovered.insertion_mm, 55.0 * math.sqrt(2.0))

    def test_pure_rotation_matches_hand_computed_tip(self) -> None:
        case = GROUND_TRUTH_CASES[1]
        expected_tip = np.array(
            [27.5, -55.0 * math.sqrt(3.0) / 2.0, 0.0]
        )
        np.testing.assert_allclose(case.target_mm, expected_tip, atol=1e-12)
        np.testing.assert_allclose(
            forward_kinematics(case.joints), expected_tip, atol=1e-12
        )
        recovered = inverse_kinematics(case.target_mm)
        self.assertAlmostEqual(recovered.translation_mm, -55.0)
        self.assertAlmostEqual(recovered.rotation_deg, 30.0)
        self.assertAlmostEqual(recovered.insertion_mm, 55.0 * math.sqrt(2.0))

    def test_combined_motion_matches_hand_computed_tip(self) -> None:
        case = GROUND_TRUTH_CASES[2]
        np.testing.assert_allclose(
            forward_kinematics(case.joints), case.target_mm, atol=1e-12
        )
        recovered = inverse_kinematics(case.target_mm)
        self.assertAlmostEqual(recovered.translation_mm, -60.0)
        self.assertAlmostEqual(recovered.rotation_deg, -20.0)
        self.assertAlmostEqual(recovered.insertion_mm, 80.0)

    def test_forward_inverse_round_trip_for_multiple_targets(self) -> None:
        # Check the two functions against each other across all three cases.
        for case in GROUND_TRUTH_CASES:
            with self.subTest(case=case.name):
                recovered = inverse_kinematics(case.target_mm)
                np.testing.assert_allclose(
                    forward_kinematics(recovered), case.target_mm, atol=1e-12
                )

    def test_axis_target_uses_zero_insertion_and_rotation(self) -> None:
        # Rotation is underdetermined at the axis, so inverse kinematics uses
        # the documented zero-rotation convention there.
        recovered = inverse_kinematics((0.0, 0.0, 27.5))
        self.assertEqual(recovered, JointConfiguration(27.5, 0.0, 0.0))

    def test_invalid_target_coordinates_are_rejected(self) -> None:
        for target in ((1.0, 2.0), (1.0, 2.0, 3.0, 4.0), (0.0, math.nan, 0.0)):
            with self.subTest(target=target), self.assertRaises(ValueError):
                inverse_kinematics(target)

    def test_non_finite_joint_setting_is_rejected(self) -> None:
        with self.assertRaises(ValueError):
            JointConfiguration(0.0, math.inf, 0.0)


if __name__ == "__main__":
    unittest.main()
