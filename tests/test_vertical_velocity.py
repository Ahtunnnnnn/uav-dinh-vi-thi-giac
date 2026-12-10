import math
import unittest

import numpy as np
import kiem_tra_van_toc_dung as module


def make_inputs(height, noisy=False, tilt=False):
    random = np.random.default_rng(20261207)
    imu = []
    for t in np.arange(1,10.01,0.02):
        roll = 0.1*math.sin(t) if tilt else 0.0
        imu.append((float(t),np.array([math.sin(roll/2),0,0,math.cos(roll/2)])))
    ranges = []
    for t in np.arange(1,10.01,0.1):
        roll = 0.1*math.sin(t) if tilt else 0.0
        distance = height(t)/math.cos(roll)-0.05
        if noisy:
            distance += float(random.normal(0,0.02))
        ranges.append((float(t),distance))
    return imu,ranges


class VerticalVelocityTests(unittest.TestCase):
    def test_stationary_with_tilting_range_sensor(self):
        imu,ranges = make_inputs(lambda t:1.55,tilt=True)
        velocity,variance,details = module.fit_vertical_velocity(imu,ranges,4.55)
        self.assertLess(abs(velocity),1e-4)
        self.assertGreaterEqual(variance,0.01)
        self.assertGreaterEqual(details["samples"],6)

    def test_constant_climb_and_descent_sign(self):
        for speed in (0.15,-0.08):
            imu,ranges = make_inputs(lambda t:1.55+speed*(t-1))
            velocity,_,_ = module.fit_vertical_velocity(imu,ranges,4.55)
            self.assertAlmostEqual(velocity,speed,places=10)

    def test_derivative_at_requested_time_for_acceleration(self):
        imu,ranges = make_inputs(lambda t:1.55+0.08*(t-1)+0.5*0.04*(t-1)**2)
        target = 4.55
        velocity,_,_ = module.fit_vertical_velocity(imu,ranges,target)
        self.assertAlmostEqual(velocity,0.08+0.04*(target-1),places=10)

    def test_future_ranges_are_not_used(self):
        imu,ranges = make_inputs(lambda t:1.55)
        target = 4.55
        baseline = module.fit_vertical_velocity(imu,ranges,target)[0]
        modified = [(t,r if t<=target else 100000.0) for t,r in ranges]
        changed = module.fit_vertical_velocity(imu,modified,target)[0]
        self.assertAlmostEqual(baseline,changed,places=12)

    def test_missing_or_stale_measurements_are_rejected(self):
        imu,ranges = make_inputs(lambda t:1.55)
        with self.assertRaises(ValueError):
            module.fit_vertical_velocity(imu,ranges[:3],1.25)
        with self.assertRaises(ValueError):
            module.fit_vertical_velocity(imu,ranges[:30],5.0)
        with self.assertRaises(ValueError):
            module.fit_vertical_velocity([],ranges,5.0)

    def test_reduces_noise_without_clamping_to_zero(self):
        speed = 0.07
        imu,ranges = make_inputs(lambda t:1.55+speed*(t-1),noisy=True)
        times = np.array([row[0] for row in ranges])
        raw_error,new_error = [],[]
        for target in np.arange(2.1,8.9,1/13):
            velocity,_,_ = module.fit_vertical_velocity(imu,ranges,float(target))
            index = np.searchsorted(times,target,side="right")-1
            previous = np.searchsorted(times,target-1/13,side="right")-1
            raw_velocity = (ranges[index][1]-ranges[previous][1])*13
            raw_error.append(raw_velocity-speed)
            new_error.append(velocity-speed)
        old_rmse = np.sqrt(np.mean(np.square(raw_error)))
        new_rmse = np.sqrt(np.mean(np.square(new_error)))
        self.assertLess(new_rmse,old_rmse*0.6)
        self.assertGreater(new_rmse,0)  # Van con nhieu, khong tu nhan sai so bang 0.


if __name__ == "__main__":
    unittest.main(verbosity=2)
