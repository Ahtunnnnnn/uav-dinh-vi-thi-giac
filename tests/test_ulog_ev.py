import copy
from pathlib import Path
import struct
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import kiem_tra_ulog_ev as reader


def record(kind, data):
    return struct.pack("<HB", len(data), ord(kind)) + data


def example_log():
    output = b"ULog\x01\x125" + bytes([1]) + struct.pack("<Q", 0)
    fields = "uint64_t timestamp;bool cs_gps;bool cs_gps_hgt;bool cs_ev_vel;bool cs_opt_flow;uint8_t[3] _padding0;"
    output += record("F", ("estimator_status_flags:" + fields).encode())
    output += record("A", struct.pack("<BH", 0, 1) + b"estimator_status_flags")
    for t, ev in [(540000000, True), (558400000, False)]:
        output += record("D", struct.pack("<HQ????", 1, t, False, False, ev, False))
    output += record("F", b"vehicle_visual_odometry:uint64_t timestamp;uint64_t timestamp_sample;float[3] velocity;")
    output += record("A", struct.pack("<BH", 0, 2) + b"vehicle_visual_odometry")
    for t in (557800000, 558100000, 558300000):
        output += record("D", struct.pack("<HQQfff", 2, t, t-150000, 0, 0, 0))
    output += record("L", bytes([4]) + struct.pack("<Q", 558400000) + b"[ekf2] vision data stopped")
    output += b"\x20\x00D\x01"  # mot ban tin dang ghi do; phai bo qua, khong che ra so lieu.
    return output


def journal():
    return {"samples": [{"ros_time": 558.456, "selector": {"primary_instance": 0},
            "flags": {"timestamp": 558400000, "cs_gps": False, "cs_gps_hgt": False, "cs_ev_vel": False},
            "ev_vel": {"timestamp": 558300000, "timestamp_sample": 558150000,
                       "time_last_fuse": 558220000, "fused": True}}]}


class ULogTests(unittest.TestCase):
    def parse(self, low=538, high=562):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "example.ulg"
            path.write_bytes(example_log())
            return reader.read_ulog(path, low, high)

    def test_padding_arrays_incomplete_record_and_messages(self):
        parsed = self.parse()
        self.assertEqual(len(parsed["rows"][("vehicle_visual_odometry", 0)]), 3)
        self.assertFalse(parsed["rows"][("estimator_status_flags", 0)][-1]["cs_ev_vel"])
        self.assertIn("chua ghi xong", parsed["warnings"][0])
        self.assertEqual(parsed["messages"][0]["time_s"], 558.4)

    def test_exact_session_match_and_native_age(self):
        result = reader.summarize(self.parse(), journal())
        self.assertEqual(result["exact_native_matches"], 1)
        self.assertEqual(result["EV_GPS_transitions"][-1]["EV"], False)
        self.assertAlmostEqual(result["FCU_visual_odometry_last_3s"]["arrival_gap_max_s"], .3)
        self.assertAlmostEqual(result["FCU_visual_odometry_last_3s"]["measurement_age_max_s"], .15)

    def test_wrong_session_rejected_even_if_same_duration(self):
        data = copy.deepcopy(journal())
        data["samples"][0]["flags"]["timestamp"] += 4000
        with self.assertRaisesRegex(ValueError, "chua khop"):
            reader.summarize(self.parse(), data)

    def test_time_window_limits_retained_data(self):
        parsed = self.parse(558.25, 558.5)
        self.assertEqual(len(parsed["rows"][("vehicle_visual_odometry", 0)]), 1)
        self.assertEqual(len(parsed["rows"][("estimator_status_flags", 0)]), 1)

    def test_live_server_directory_has_priority_over_old_build_file(self):
        with tempfile.TemporaryDirectory() as folder:
            home = Path(folder)
            build = home / "PX4-Autopilot/build/px4_sitl_default"
            (build / "bin").mkdir(parents=True)
            (build / "bin/px4-logger").touch()
            live = home / ".ros/log/2026-12-07/current.ulg"
            stale = build / "rootfs/log/2026-12-07/current.ulg"
            for path in (live, stale):
                path.parent.mkdir(parents=True, exist_ok=True)
                path.touch()
            status = SimpleNamespace(returncode=0, stdout="INFO [logger] Log file: ./log/2026-12-07/current.ulg\n")
            with patch.object(reader.Path, "home", return_value=home), \
                 patch.object(reader, "px4_workdirs", return_value=[home / ".ros"]), \
                 patch.object(reader.subprocess, "run", return_value=status):
                path, method = reader.find_ulog()
            self.assertEqual(path, live.resolve())
            self.assertIn("cwd", method)

    def test_logger_not_logging_does_not_silently_use_old_log(self):
        with tempfile.TemporaryDirectory() as folder:
            home = Path(folder)
            binary = home / "PX4-Autopilot/build/px4_sitl_default/bin/px4-logger"
            binary.parent.mkdir(parents=True)
            binary.touch()
            status = SimpleNamespace(returncode=0, stdout="INFO [logger] Not logging\n")
            with patch.object(reader.Path, "home", return_value=home), \
                 patch.object(reader.subprocess, "run", return_value=status):
                with self.assertRaisesRegex(ValueError, "chua xac nhan"):
                    reader.find_ulog()


def completed_interval():
    journal = {"sampled_interval_passed": True, "gps_restored": True,
               "gps_off_start_ros": 10., "gps_off_seconds_sampled": 30.136}
    flags, selectors, aid = [], [], []
    for tick in range(9, 43):
        stamp = tick * 1000000
        flags.append(dict(timestamp=stamp, cs_ev_vel=True, cs_gps=False,
                          cs_gps_hgt=False, cs_gps_yaw=False, cs_opt_flow=False,
                          cs_in_air=True, cs_fake_pos=False, cs_fake_hgt=False,
                          cs_inertial_dead_reckoning=False))
        selectors.append({"timestamp": stamp, "primary_instance": 0, "healthy[0]": True})
    for tick in range(90, 423):
        stamp = tick * 100000
        aid.append(dict(timestamp=stamp, time_last_fuse=stamp-236000,
                        estimator_instance=0, fusion_enabled=True, fused=True,
                        innovation_rejected=False))
    return {"rows": {("estimator_status_flags", 0): flags,
                     ("estimator_selector_status", 0): selectors,
                     ("estimator_aid_src_ev_vel", 0): aid}, "warnings": []}, journal


class IntervalTests(unittest.TestCase):
    def test_complete_covered_interval_and_gps_restoration_at_end(self):
        parsed, journal = completed_interval()
        flags = parsed['rows'][('estimator_status_flags', 0)]
        flags.append(dict(flags[0], timestamp=40136000, cs_gps=True, cs_gps_hgt=True))
        result = reader.assess_interval(parsed, journal, 0)
        self.assertEqual(result['verdict'], 'PASS_LOGGED_INTERVAL')
        self.assertAlmostEqual(result['duration_s'], 30.136)

    def test_short_ev_drop_between_native_samples_is_not_hidden(self):
        parsed, journal = completed_interval()
        flags = parsed['rows'][('estimator_status_flags', 0)]
        flags += [dict(flags[0], timestamp=15500000, cs_ev_vel=False),
                  dict(flags[0], timestamp=15520000)]
        result = reader.assess_interval(parsed, journal, 0)
        self.assertEqual(result['verdict'], 'FAIL_LOGGED_INTERVAL')
        self.assertTrue(any('cs_ev_vel=False' in s for s in result['failures']))

    def test_gps_height_or_native_flow_active_is_not_a_pass(self):
        for key in ('cs_gps_hgt', 'cs_opt_flow'):
            parsed, journal = completed_interval()
            parsed['rows'][('estimator_status_flags', 0)][15][key] = True
            self.assertEqual(reader.assess_interval(parsed, journal, 0)['verdict'], 'FAIL_LOGGED_INTERVAL')

    def test_missing_end_or_large_gaps_cannot_pass(self):
        parsed, journal = completed_interval()
        key = ('estimator_status_flags', 0)
        parsed['rows'][key] = [r for r in parsed['rows'][key] if r['timestamp'] < 40000000]
        self.assertEqual(reader.assess_interval(parsed, journal, 0)['verdict'], 'UNVERIFIED')
        parsed, journal = completed_interval()
        parsed['rows'][key] = [r for r in parsed['rows'][key] if not 18000000 <= r['timestamp'] <= 22000000]
        self.assertEqual(reader.assess_interval(parsed, journal, 0)['verdict'], 'UNVERIFIED')

    def test_dropout_or_selector_change_requires_more_evidence(self):
        parsed, journal = completed_interval()
        parsed['warnings'] = ['ULog co dropout']
        self.assertEqual(reader.assess_interval(parsed, journal, 0)['verdict'], 'UNVERIFIED')
        parsed, journal = completed_interval()
        parsed['rows'][('estimator_selector_status', 0)][10]['primary_instance'] = 1
        self.assertEqual(reader.assess_interval(parsed, journal, 0)['verdict'], 'UNVERIFIED')

    def test_missing_native_completion_or_fuse_updates_cannot_pass(self):
        parsed, journal = completed_interval()
        journal['sampled_interval_passed'] = False
        self.assertEqual(reader.assess_interval(parsed, journal, 0)['verdict'], 'UNVERIFIED')
        parsed, journal = completed_interval()
        parsed['rows'][('estimator_aid_src_ev_vel', 0)][100]['time_last_fuse'] = 1
        self.assertEqual(reader.assess_interval(parsed, journal, 0)['verdict'], 'FAIL_LOGGED_INTERVAL')


if __name__ == "__main__":
    unittest.main()
