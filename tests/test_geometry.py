"""Kiem thu hinh hoc bang phep chieu cac diem dat da biet; khong thay the bay thu."""
import math
import unittest
from collections import deque

import numpy as np
import camera_velocity_check as module


def attitude(roll, pitch, yaw):
    sr, cr = math.sin(roll/2), math.cos(roll/2)
    sp, cp = math.sin(pitch/2), math.cos(pitch/2)
    sy, cy = math.sin(yaw/2), math.cos(yaw/2)
    return np.array([sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy,
                     cr*cp*sy-sr*sp*cy, cr*cp*cy+sr*sp*sy])


def euler_matrix(roll, pitch, yaw):
    c, s = math.cos, math.sin
    return np.array([
        [c(yaw)*c(pitch), c(yaw)*s(pitch)*s(roll)-s(yaw)*c(roll),
         c(yaw)*s(pitch)*c(roll)+s(yaw)*s(roll)],
        [s(yaw)*c(pitch), s(yaw)*s(pitch)*s(roll)+c(yaw)*c(roll),
         s(yaw)*s(pitch)*c(roll)-c(yaw)*s(roll)],
        [-s(pitch), c(pitch)*s(roll), c(pitch)*c(roll)]])


def observations(body_position, angles):
    """Forward projection doc lap tu scene mat phang z=0."""
    R = euler_matrix(*angles)
    # Vi tri diem dat the gioi, khong dung ground_vectors cua bo uoc luong.
    points = np.array([[x,y,0.0] for x in (-0.08,0,0.08,0.12)
                       for y in (-0.07,0,0.07)])
    camera_position = body_position + R @ np.array([0.05,0,-0.05])
    local = (points-camera_position) @ R
    optical = local * np.array([1,-1,-1])
    normalized = optical[:,:2]/optical[:,2:3]
    range_origin = body_position + R @ np.array([0,0,-0.05])
    # Giao diem tia do -Z body voi z=0.
    range_value = range_origin[2]/R[2,2]
    return normalized, attitude(*angles), range_value


class GeometryTests(unittest.TestCase):
    def run_scene(self, delta, angles1=(0,0,0), angles2=(0,0,0)):
        p1 = np.array([0.0,0.0,1.55])
        p2 = p1+np.asarray(delta)
        old, q1, r1 = observations(p1, angles1)
        new, q2, r2 = observations(p2, angles2)
        v, cov, _, _ = module.estimate_velocity(old,new,q1,q2,r1,r2,0.1)
        middle = module.rotation(module.slerp(q1,q2,0.5))
        np.testing.assert_allclose(middle@v, np.asarray(delta)/0.1, atol=1e-10)
        np.testing.assert_allclose(cov, cov.T, atol=1e-12)
        self.assertGreater(np.linalg.eigvalsh(cov).min(), 0)

    def test_stationary(self):
        self.run_scene([0,0,0])

    def test_forward_backward_left_right(self):
        for delta in ([0.02,0,0],[-0.02,0,0],[0,0.03,0],[0,-0.03,0]):
            with self.subTest(delta=delta):
                self.run_scene(delta)

    def test_vertical_velocity_is_not_faked_zero(self):
        self.run_scene([0,0,0.06])
        self.run_scene([0,0,-0.04])

    def test_yaw_only_does_not_become_translation(self):
        self.run_scene([0,0,0], (0,0,0.5), (0,0,0.65))

    def test_roll_pitch_only_and_camera_offset(self):
        self.run_scene([0,0,0], (0,0,0), (0.08,-0.05,0.03))

    def test_translation_with_rotation_and_height_change(self):
        self.run_scene([0.025,-0.04,0.03], (0.03,-0.02,0.1), (0.07,0.06,0.2))

    def test_quaternion_rotation_against_euler_matrix(self):
        angles = (0.12,-0.06,0.8)
        np.testing.assert_allclose(module.rotation(attitude(*angles)), euler_matrix(*angles), atol=1e-12)

    def test_camera_mount_from_sdf(self):
        gazebo_flu_from_optical = np.array([[0,0,1],[-1,0,0],[0,-1,0]])
        actual = euler_matrix(-math.pi/2,math.pi/2,0) @ gazebo_flu_from_optical
        np.testing.assert_allclose(actual, module.R_OPTICAL_TO_BODY, atol=1e-12)

    def test_timestamp_bracketing_and_reject_stale(self):
        history = deque([(1.0,1.0),(1.1,1.2)])
        value, skew = module.sample(history,1.05,0.15)
        self.assertAlmostEqual(value,1.1)
        self.assertLess(skew,0.051)
        with self.assertRaises(ValueError):
            module.sample(history,3.0,0.15)

    def test_reject_unobservable_tilt_and_invalid_orientation(self):
        with self.assertRaises(ValueError):
            module.camera_height(1.0,euler_matrix(0.5,0,0))
        with self.assertRaises(ValueError):
            module.rotation([0,0,0,0])
        with self.assertRaises(ValueError):
            module.rotation([float('nan'),0,0,1])


if __name__ == "__main__":
    unittest.main(verbosity=2)
