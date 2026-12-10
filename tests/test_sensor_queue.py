"""Ghep muon du lieu cam bien; khong can ROS/OpenCV, khong ra lenh bay."""
from collections import deque
from types import SimpleNamespace
import threading
import unittest
from unittest.mock import patch

import camera_velocity_check_sync as sync


class QueueTests(unittest.TestCase):
    def test_recorded_failure_waits_for_range_twenty_ms_later(self):
        queue = sync.SensorFrameQueue()
        ranges = deque([(1332.264, 1.817184329)])
        stamp = 1332.428

        def ready(frame):
            try:
                sync.v2.sample(ranges, frame, .15)
            except ValueError:
                return False
            return True

        queue.put(stamp, 1332.436, 100.0)
        self.assertIsNone(queue.take(1332.436, 100.0, ready))
        ranges.append((1332.432, 1.784564614))
        frame, waited, expired = queue.take(1332.456, 100.05, ready)
        self.assertEqual(frame, stamp)
        self.assertAlmostEqual(waited, .02)
        self.assertFalse(expired)
        self.assertAlmostEqual(sync.v2.sample(ranges, frame, .15)[1], .004)
        self.assertIsNone(queue.take(1332.46, 100.06, ready))

    def test_newer_image_replaces_pending_without_extending_deadline(self):
        queue = sync.SensorFrameQueue()
        queue.put("old", 1.0, 10.0)
        queue.put("new", 1.04, 10.1)
        self.assertIsNone(queue.take(1.05, 10.2, lambda frame: False))
        frame, waited, expired = queue.take(1.061, 10.3, lambda frame: False)
        self.assertEqual(frame, "new")
        self.assertTrue(expired)
        self.assertAlmostEqual(waited, .061)

    def test_paused_clock_cannot_wait_forever(self):
        queue = sync.SensorFrameQueue()
        queue.put("frame", 1.0, 10.0)
        self.assertTrue(queue.take(1.0, 10.8, lambda frame: False)[2])

    def test_clock_reset_and_invalid_deadlines(self):
        queue = sync.SensorFrameQueue()
        queue.put("frame", 20.0, 10.0)
        self.assertTrue(queue.take(1.0, 10.1, lambda frame: False)[2])
        for value in (0.0, -.1, .11, float('nan')):
            with self.assertRaises(ValueError):
                sync.SensorFrameQueue(ros_limit=value)

    def test_timeout_still_rejects_stale_range_in_original_v2(self):
        queue = sync.SensorFrameQueue()
        queue.put(1.3, 1.31, 10.0)
        frame, _, expired = queue.take(1.38, 10.1, lambda frame: False)
        self.assertTrue(expired)
        with self.assertRaisesRegex(ValueError, 'khong cung thoi diem'):
            sync.v2.sample(deque([(1.0, 2.0)]), frame, .15)

    def test_sensor_ready_keeps_original_imu_and_range_tolerances(self):
        node = sync.CameraVelocitySync.__new__(sync.CameraVelocitySync)
        node.lock, node.max_age = threading.RLock(), .4
        node.ros = SimpleNamespace(Time=SimpleNamespace(
            now=lambda: SimpleNamespace(to_sec=lambda: 1.3)))
        msg = SimpleNamespace(header=SimpleNamespace(
            stamp=SimpleNamespace(to_sec=lambda: 1.25)))
        node.imu = deque([(1.25, [0, 0, 0, 1])])
        node.ranges = deque([(1.0, 2.0)])
        self.assertFalse(node._inputs_ready(msg))
        node.ranges.append((1.25, 2.0))
        self.assertTrue(node._inputs_ready(msg))
        node.imu = deque([(1.0, [0, 0, 0, 1])])
        self.assertFalse(node._inputs_ready(msg))

    def test_reports_preserve_error_and_algorithm_version(self):
        node = sync.CameraVelocitySync.__new__(sync.CameraVelocitySync)
        node._wait_ros, node._wait_expired = .06, True
        with patch.object(sync.v2.CameraVelocity, 'report') as report:
            node.report("Du lieu khoang cach khong cung thoi diem anh")
        args, kwargs = report.call_args
        self.assertEqual(args[0], "Du lieu khoang cach khong cung thoi diem anh")
        self.assertEqual(kwargs['pipeline'], 'v2_sensor_queue')
        self.assertTrue(kwargs['sensor_wait_expired'])


if __name__ == '__main__':
    unittest.main(verbosity=2)
