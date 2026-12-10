import math
import unittest
from collections import Counter

import numpy as np
import phan_tich_bag as analysis


class BagAnalysisTests(unittest.TestCase):
    def test_world_to_body_with_quarter_turn(self):
        q = [0,0,math.sin(math.pi/4),math.cos(math.pi/4)]
        # Body di toi khi quay 90 do: vector the gioi la (0,1,0).
        body = analysis.body_rotation(q).T @ np.array([0,1,0])
        np.testing.assert_allclose(body,[1,0,0],atol=1e-12)

    def test_select_only_unique_body_link(self):
        self.assertEqual(analysis.choose_link(["ground_plane::link","iris_opt_flow::iris::base_link"]),
                         "iris_opt_flow::iris::base_link")
        self.assertIsNone(analysis.choose_link(["iris0::base_link","iris1::base_link"]))
        self.assertIsNone(analysis.choose_link(["ground_plane::link"]))

    def test_duplicate_time_and_clock_reset(self):
        rows,count = analysis.clean_times([[1,2],[1,3],[2,4]])
        self.assertEqual(count,1)
        np.testing.assert_equal(rows,[[1,3],[2,4]])
        with self.assertRaises(ValueError):
            analysis.clean_times([[2,1],[1,2]])

    def test_bracketed_interpolation_and_reject_gaps(self):
        ref = np.array([[1,0,0,0],[1.02,2,4,6],[2,9,9,9]],float)
        valid,values = analysis.match_reference([1.01,1.5,0.9],ref)
        np.testing.assert_equal(valid,[True,False,False])
        np.testing.assert_allclose(values[0],[1,2,3])

    def test_metrics_keep_true_axis_signs(self):
        truth = np.array([[1,2,3],[2,3,4]],float)
        bias = np.array([0.1,-0.2,0.3])
        result = analysis.error_metrics(truth+bias,truth)
        np.testing.assert_allclose(result["bias"],bias)
        np.testing.assert_allclose(result["rmse"],np.abs(bias))
        np.testing.assert_allclose(result["p95_absolute_error"],np.abs(bias))

    def test_missing_reference_never_returns_a_fake_rmse(self):
        data = self.fixture()
        data["reference"] = []
        result,comparison = analysis.analyse(data)
        self.assertNotIn("metrics",result)
        self.assertIsNone(comparison)
        self.assertIn("reference_error",result)

    @staticmethod
    def fixture():
        return {"odom":[[1.01,1.11,0.1,0,0],[1.02,1.12,0.1,0,0]],
                "reference":[[1,0,0,0,0,0,1],[1.01,0,0,0,0,0,1],
                             [1.02,0,0,0,0,0,1],[1.03,0,0,0,0,0,1]],
                "image_times":[1,1.01,1.02],"range":[[1,0.95],[1.02,0.95]],
                "bag_duration":0.1,"counts":Counter({analysis.ODOM:2}),
                "modes":Counter({"armed=True, mode=AUTO.LOITER":2}),
                "flight":Counter({"2":2}),"status":[{"status":"OK","send_to_px4":False}],
                "selected":"iris_opt_flow::base_link","links":[],"models":[]}

    def test_end_to_end_metrics_csv_and_hover_limitation(self):
        report,comparison = analysis.analyse(self.fixture())
        self.assertEqual(report["matched_samples"],2)
        np.testing.assert_allclose(report["metrics"]["rmse"],[0.1,0,0])
        self.assertAlmostEqual(report["age_to_recorder_seconds"]["median"],0.1)
        self.assertEqual(comparison.shape,(2,11))
        self.assertTrue(any("Chuyen dong ngang nho" in note for note in report["notes"]))


if __name__ == "__main__":
    unittest.main(verbosity=2)
