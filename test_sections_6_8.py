"""Regression checks for both sections. Run with `python3 -m unittest -v`."""

import unittest

import numpy as np

from marker_localization.marker_localization import CASES, DATA, HOME_MARKERS, ground_truth, localize, read_scan
from targeting_phantom_test.targeting_workflow import Joints, TARGETS, forward_tip, inverse_kinematics, predicted_markers


class MarkerLocalizationChecks(unittest.TestCase):
    def test_rotation_order_and_case_mapping(self):
        x_only, x_then_z, x_then_y = [ground_truth(c) for c in CASES[1:]]
        self.assertIn("rz15", CASES[2].filename)
        self.assertIn("ry30", CASES[3].filename)
        np.testing.assert_allclose(x_only[1], [0, 50, -50*np.sqrt(3)], atol=1e-12)
        np.testing.assert_allclose(x_then_z[:, 2], x_only[:, 2])
        np.testing.assert_allclose(x_then_y[:, 1], x_only[:, 1])
        np.testing.assert_allclose(x_then_y[1], [-25*np.sqrt(3), 50, -75], atol=1e-12)

    def test_labeled_markers_in_all_four_files(self):
        for case in CASES:
            with self.subTest(case=case.number):
                result = localize(*read_scan(DATA / case.filename), known_origin=np.zeros(3))
                errors = np.linalg.norm(result.markers - ground_truth(case), axis=1)
                # Dataset regression bound slightly above the observed maximum.
                self.assertTrue(np.all(errors < 4.0), errors)
                if case.number == 1:
                    np.testing.assert_array_equal(result.peak_ids[:, 0], [0, 0, 0])
                    self.assertAlmostEqual(result.markers[2, 1], -10, delta=1)
                    self.assertEqual(result.peak_ids[0, 2], result.peak_ids[1, 2])

    def test_unresolved_xz_association_without_pivot(self):
        positions, signals = read_scan(DATA / CASES[2].filename)
        free = localize(positions, signals)
        self.assertTrue(free.alternatives)
        self.assertFalse(free.resolved_by_origin)
        fixed = localize(positions, signals, known_origin=np.zeros(3))
        self.assertTrue(fixed.resolved_by_origin)
        self.assertAlmostEqual(fixed.markers[1, 0], -13, delta=1)


class TargetingWorkflowChecks(unittest.TestCase):
    def test_phantom_frames_and_joint_units(self):
        np.testing.assert_allclose(predicted_markers(Joints(0, 0, 0)), HOME_MARKERS)
        np.testing.assert_allclose(forward_tip(Joints(0, 0, 0)), [0, 0, 0])
        for name, (x, y, z) in TARGETS.items():
            with self.subTest(target=name):
                joints = inverse_kinematics((x, y, z))
                np.testing.assert_allclose(forward_tip(joints), [x, y, z], atol=1e-10, rtol=0)
                radius = np.hypot(x, y)
                self.assertAlmostEqual(joints.insertion_mm, np.sqrt(2)*radius)
                # A home point (0, -b, z0) moves radially toward (x,y).
                b = -HOME_MARKERS[:, 1]
                expected = np.column_stack((b*x/radius, b*y/radius,
                                            HOME_MARKERS[:, 2] + z - radius))
                np.testing.assert_allclose(predicted_markers(joints), expected, atol=1e-10)


if __name__ == "__main__":
    unittest.main()
