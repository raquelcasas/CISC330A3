"""Regression tests for the needle calibration simulation and estimator."""

import unittest

import numpy as np

from Needle_Calibration.needle_calibration import (
    GROUND_TRUTH_ANGLE_DEG,
    GROUND_TRUTH_DEFLECTION_COEFFICIENT_PER_MM,
    HOME_MARKERS_ROBOT_MM,
    CalibrationObservations,
    CalibrationStep,
    _marker_frame,
    design_calibration_sequence,
    estimate_needle_calibration,
    simulate_calibration_observations,
)


class NeedleCalibrationTests(unittest.TestCase):
    def test_sequence_samples_depth_in_five_mm_steps_at_multiple_poses(self) -> None:
        sequence = design_calibration_sequence()
        # Four robot poses times eleven depths (including both endpoints).
        self.assertEqual(len(sequence), 44)
        first_pose = sequence[:11]
        self.assertEqual(first_pose[0], CalibrationStep(0.0, 0.0, 0.0))
        self.assertEqual(first_pose[-1], CalibrationStep(0.0, 0.0, 50.0))
        self.assertTrue(
            all(
                right.insertion_depth_mm - left.insertion_depth_mm == 5.0
                for left, right in zip(first_pose, first_pose[1:])
            )
        )
        self.assertEqual(
            {(step.translation_mm, step.rotation_deg) for step in sequence},
            {(0.0, 0.0), (0.0, 90.0), (10.0, 180.0), (-10.0, 270.0)},
        )

    def test_needle_rotation_tracks_insertion_depth(self) -> None:
        expected_rotations = {
            0.0: 0.0,
            1.0: 72.0,
            2.0: 144.0,
            5.0: 360.0,
            10.0: 720.0,
            50.0: 3600.0,
        }

        for depth, expected in expected_rotations.items():
            with self.subTest(depth=depth):
                step = CalibrationStep(0.0, 0.0, depth)
                self.assertAlmostEqual(step.needle_rotation_deg, expected)

    def test_deflection_direction_rotates_during_insertion(self) -> None:
        # One millimetre is intentionally between scan endpoints, so the 72°
        # spin is visible instead of wrapping back to the same direction.
        observations = simulate_calibration_observations(
            (CalibrationStep(0.0, 0.0, 1.0),)
        )

        tip = observations.marker_positions_mri_mm[0, 3]
        alpha = np.radians(45.0)
        phi = np.radians(72.0)
        depth = 1.0
        deflection = 0.001 * depth**2
        expected = np.array(
            [
                deflection * np.cos(phi),
                -depth * np.sin(alpha)
                + deflection * np.sin(phi) * np.cos(alpha),
                depth * np.cos(alpha)
                + deflection * np.sin(phi) * np.sin(alpha),
            ]
        )

        np.testing.assert_allclose(tip, expected, atol=1e-12)

    def test_robot_rotation_is_separate_from_needle_spin(self) -> None:
        home, rotated = simulate_calibration_observations(
            (
                CalibrationStep(0.0, 0.0, 1.0),
                CalibrationStep(0.0, 90.0, 1.0),
            )
        ).marker_positions_mri_mm

        # Both observations have identical insertion spin; the robot pose
        # independently rotates the complete marker configuration about +Z.
        robot_rotation_z = np.array(
            [
                [0.0, -1.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0],
            ]
        )
        np.testing.assert_allclose(rotated, home @ robot_rotation_z.T, atol=1e-12)

    def test_simulator_places_all_four_markers_in_mri_frame(self) -> None:
        step = CalibrationStep(10.0, 90.0, 50.0)
        observations = simulate_calibration_observations((step,))
        self.assertEqual(observations.marker_positions_mri_mm.shape, (1, 4, 3))

        # M4 is 50 mm along the 45-degree ideal path plus 2.5 mm in local +X,
        # then the robot pose rotates it 90 degrees about +Z and shifts +10 in Z.
        expected_m4 = np.array(
            [
                50.0 / np.sqrt(2.0),
                2.5,
                10.0 + 50.0 / np.sqrt(2.0),
            ]
        )
        np.testing.assert_allclose(
            observations.marker_positions_mri_mm[0, 3], expected_m4, atol=1e-12
        )

    def test_estimator_recovers_angle_and_quadratic_bend_after_registration(self) -> None:
        observations = simulate_calibration_observations()
        fit = estimate_needle_calibration(observations)

        # These checks make sure pose registration has not changed either fit.
        self.assertAlmostEqual(fit.central_angle_deg, GROUND_TRUTH_ANGLE_DEG, places=10)
        self.assertAlmostEqual(
            fit.deflection_coefficient_per_mm,
            GROUND_TRUTH_DEFLECTION_COEFFICIENT_PER_MM,
            places=12,
        )
        np.testing.assert_allclose(
            fit.marker_positions_robot_mm[:, :3],
            np.broadcast_to(HOME_MARKERS_ROBOT_MM, (44, 3, 3)),
            atol=1e-10,
        )
        at_50_mm = fit.deflection_coefficient_per_mm * 50.0**2
        self.assertAlmostEqual(at_50_mm, 2.5, places=10)

    def test_single_home_pose_also_recovers_ground_truth(self) -> None:
        home_steps = tuple(
            step
            for step in design_calibration_sequence()
            if step.translation_mm == 0.0 and step.rotation_deg == 0.0
        )
        fit = estimate_needle_calibration(simulate_calibration_observations(home_steps))
        self.assertAlmostEqual(fit.central_angle_deg, 45.0, places=10)
        self.assertAlmostEqual(fit.deflection_coefficient_per_mm, 0.001, places=12)

    def test_intermediate_depths_recover_angle_with_rotating_deflection(self) -> None:
        depths_mm = (1, 2, 3, 7, 11, 13, 17)
        home_steps = tuple(
            CalibrationStep(0.0, 0.0, float(depth)) for depth in depths_mm
        )
        observations = simulate_calibration_observations(home_steps)
        fit = estimate_needle_calibration(observations)

        self.assertAlmostEqual(fit.central_angle_deg, 45.0, places=10)
        self.assertAlmostEqual(fit.deflection_coefficient_per_mm, 0.001, places=12)

    def test_marker_frame_rejects_collinear_markers(self) -> None:
        with self.assertRaises(ValueError):
            _marker_frame(np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]]))

    def test_observations_reject_wrong_marker_array_shape(self) -> None:
        with self.assertRaises(ValueError):
            CalibrationObservations(
                (CalibrationStep(0.0, 0.0, 0.0),),
                np.zeros((1, 3, 3)),
            )

    def test_estimator_requires_at_least_two_distinct_positive_depths(self) -> None:
        observation = simulate_calibration_observations(
            (CalibrationStep(0.0, 0.0, 0.0), CalibrationStep(0.0, 0.0, 10.0))
        )
        invalid_observation = CalibrationObservations(
            (observation.steps[1], observation.steps[1]),
            np.repeat(observation.marker_positions_mri_mm[1:2], 2, axis=0),
        )
        with self.assertRaises(ValueError):
            estimate_needle_calibration(invalid_observation)

    def test_estimator_rejects_zero_central_direction_estimate(self) -> None:
        steps = (CalibrationStep(0.0, 0.0, 1.0), CalibrationStep(0.0, 0.0, 2.0))
        observations = simulate_calibration_observations(steps)
        marker_positions = observations.marker_positions_mri_mm.copy()
        marker_positions[:, 3, 1:] = 0.0
        zero_yz_displacements = CalibrationObservations(steps, marker_positions)

        with self.assertRaisesRegex(ValueError, "non-zero central needle direction"):
            estimate_needle_calibration(zero_yz_displacements)


if __name__ == "__main__":
    unittest.main()
