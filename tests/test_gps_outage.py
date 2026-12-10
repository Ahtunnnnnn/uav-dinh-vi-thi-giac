"""Kiem tra bo doc native va luong khoi phuc GPS; khong can ROS/PX4."""
import unittest

import thu_ngat_gps_30s as trial


SELECTOR = """
 estimator_selector_status
    timestamp: 445036000 (0.560000 seconds ago)
    primary_instance: 0
    instances_available: 1
    healthy: [True, False, False, False, False, False, False, False, False]
"""
FLAGS = """
 estimator_status_flags
    timestamp: 445212000 (0.384000 seconds ago)
    cs_in_air: True
    cs_gps: True
    cs_gps_hgt: True
    cs_gps_yaw: False
    cs_baro_hgt: True
    cs_opt_flow: False
    cs_ev_vel: True
    cs_fake_pos: False
    cs_fake_hgt: False
    cs_inertial_dead_reckoning: False
"""
AID = """
 estimator_aid_src_ev_vel
    timestamp: 445812000 (0.144000 seconds ago)
    timestamp_sample: 445727842 (84158 us before timestamp)
    time_last_fuse: 445732000
    observation: [-0.01300, 0.00004, 0.02191]
    test_ratio: [0.00103, 0.00002, 0.00573]
    estimator_instance: 0
    fusion_enabled: True
    innovation_rejected: False
    fused: True
"""


def fixture():
    return {"selector": trial.parse_listener(SELECTOR),
            "flags": trial.parse_listener(FLAGS), "ev_vel": trial.parse_listener(AID)}


class FakeOperations:
    def __init__(self, failure=None):
        self.calls, self.clock, self.gps, self.failure = [], 0.0, 7, failure

    def capture(self, phase, gps):
        self.calls.append(("capture", phase))
        if self.failure == phase:
            raise RuntimeError("fusion lost")
        self.clock += 1.0
        row = fixture()
        row.update(ros_time=self.clock, gt_xyz=[0.0, 0.0, 1.5])
        if self.gps == 0:
            row["flags"].update(cs_gps=False, cs_gps_hgt=False)
        elif self.gps == 5:
            row["flags"]["cs_gps_hgt"] = False
        trial.check_snapshot(row, gps)
        return row

    def set_gps(self, value):
        self.calls.append(("set", value))
        self.gps = value
        if self.failure == "set_timeout":
            raise TimeoutError("uncertain parameter response")

    def restore(self):
        self.calls.append(("restore", 7))
        self.gps = 7
        return True

    def reference(self, xyz):
        self.calls.append(("reference", xyz))

    def wait(self):
        pass


class NativeTests(unittest.TestCase):
    def test_supplied_native_output_passes_and_identifies_primary(self):
        row = fixture()
        trial.check_snapshot(row, True)
        self.assertEqual(row["ev_vel"]["timestamp"], 445812000)
        self.assertEqual(row["ev_vel"]["time_last_fuse"], 445732000)
        self.assertAlmostEqual(row["selector"]["timestamp_age_s"], .56)

    def test_empty_advertised_instances_do_not_overwrite_instance_zero(self):
        row = trial.parse_listener(AID + "\nInstance 1:\n\nInstance 2:\n")
        self.assertTrue(row["fused"])
        with self.assertRaisesRegex(ValueError, "nhieu instance"):
            trial.parse_listener(AID + AID)

    def test_stale_fusion_and_wrong_primary_are_rejected(self):
        row = fixture()
        row["ev_vel"]["time_last_fuse"] -= 600000
        with self.assertRaisesRegex(RuntimeError, "0.5"):
            trial.check_snapshot(row)

    def test_one_hz_status_flags_age_is_allowed(self):
        row = fixture()
        row["flags"]["timestamp_age_s"] = .98
        trial.check_snapshot(row, True)
        row = fixture()
        row["ev_vel"]["estimator_instance"] = 1
        with self.assertRaisesRegex(RuntimeError, "instance"):
            trial.check_snapshot(row)
        row = fixture()
        row["ev_vel"]["timestamp_age_s"] = 2
        with self.assertRaisesRegex(RuntimeError, "da cu"):
            trial.check_snapshot(row)

    def test_gps_altitude_still_active_is_not_a_pass(self):
        row = fixture()
        row["flags"]["cs_gps"] = False
        with self.assertRaisesRegex(RuntimeError, "cs_gps_hgt"):
            trial.check_snapshot(row, False)
        row["flags"]["cs_gps_hgt"] = False
        trial.check_snapshot(row, False)

    def test_recent_fusion_allows_an_isolated_rejected_observation(self):
        row = fixture()
        row["ev_vel"].update(fused=False, innovation_rejected=True)
        trial.check_snapshot(row, True)

    def test_complete_interval_restores_gps(self):
        ops, journal = FakeOperations(), {}
        trial.execute_outage(ops, journal)
        self.assertTrue(journal["interval_completed"])
        self.assertEqual(journal["gps_off_seconds_sampled"], 30)
        self.assertEqual(ops.calls[-1], ("restore", 7))
        self.assertEqual(ops.gps, 7)
        self.assertEqual([value for action, value in ops.calls if action == "set"], [5, 0])
        self.assertLess(ops.calls.index(("capture", "WAIT_GPS_HEIGHT_OFF")), ops.calls.index(("set", 0)))

    def test_fusion_failure_or_uncertain_parameter_write_restores_gps(self):
        for failure in ("GPS_OFF", "set_timeout", "WAIT_GPS_OFF", "WAIT_GPS_HEIGHT_OFF"):
            with self.subTest(failure=failure):
                ops, journal = FakeOperations(failure), {}
                with self.assertRaises((RuntimeError, TimeoutError)):
                    trial.execute_outage(ops, journal)
                self.assertEqual(ops.calls[-1], ("restore", 7))
                self.assertTrue(journal["gps_restored"])

    def test_height_must_be_off_before_whole_gps_switch(self):
        class DelayedHeight(FakeOperations):
            def __init__(self):
                super().__init__()
                self.height_samples = 0

            def capture(self, phase, gps):
                row = super().capture(phase, gps)
                if phase == "WAIT_GPS_HEIGHT_OFF":
                    self.height_samples += 1
                    row["flags"]["cs_gps_hgt"] = self.height_samples < 3
                return row

            def set_gps(self, value):
                if value == 0:
                    self.assert_height_samples()
                super().set_gps(value)

            def assert_height_samples(self):
                if self.height_samples != 3:
                    raise AssertionError("GPS 0 before height flag cleared")

        ops, journal = DelayedHeight(), {}
        trial.execute_outage(ops, journal)
        self.assertTrue(journal["interval_completed"])
        self.assertEqual(ops.height_samples, 3)

    def test_baro_loss_during_height_transition_restores_gps(self):
        class NoBaro(FakeOperations):
            def capture(self, phase, gps):
                row = super().capture(phase, gps)
                if phase == "WAIT_GPS_HEIGHT_OFF":
                    row["flags"]["cs_baro_hgt"] = False
                return row
        ops, journal = NoBaro(), {}
        with self.assertRaisesRegex(RuntimeError, "Barometer"):
            trial.execute_outage(ops, journal)
        self.assertEqual([value for action, value in ops.calls if action == "set"], [5])
        self.assertEqual(ops.calls[-1], ("restore", 7))

    def test_preflight_failure_never_changes_gps(self):
        ops = FakeOperations("GPS_ON")
        with self.assertRaises(RuntimeError):
            trial.execute_outage(ops, {})
        self.assertFalse(any(action in ("set", "restore") for action, _ in ops.calls))


if __name__ == "__main__":
    unittest.main()
