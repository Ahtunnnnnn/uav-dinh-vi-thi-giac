import copy
import unittest

from ghi_chuyen_khong_gps import FlightProgress, position_ready


def row(t, armed=False, landed=1, mode='ALTCTL'):
    return dict(ros_time=t, armed=armed, landed_state=landed, mode=mode)


class FullFlightRecordingTests(unittest.TestCase):
    def test_complete_ground_arm_fly_land_disarm_sequence(self):
        progress = FlightProgress()
        for observation in [row(1), row(2, True), row(5, True, 2),
                            row(40, True, 4), row(43, True, 1), row(44), row(45)]:
            self.assertFalse(progress.update(observation)[1])
        phase, complete = progress.update(row(46))
        self.assertEqual(phase, 'LANDED_DISARMED')
        self.assertTrue(complete)
        self.assertEqual(progress.summary(), dict(arm_ros=2, takeoff_ros=5, landed_ros=43, disarm_ros=44))

    def test_arm_disarm_on_ground_does_not_count_as_flight(self):
        progress = FlightProgress()
        for observation in [row(1), row(2, True), row(5), row(100)]:
            self.assertFalse(progress.update(observation)[1])
        self.assertIsNone(progress.takeoff_ros)

    def test_must_start_before_arming_and_before_takeoff(self):
        for observation in [row(1, True, 1), row(1, True, 2), row(1, False, 2)]:
            with self.subTest(observation=observation), self.assertRaises(ValueError):
                FlightProgress().update(observation)

    def test_airborne_disarm_does_not_count_as_landing(self):
        progress = FlightProgress()
        progress.update(row(1))
        progress.update(row(2, True, 2))
        self.assertFalse(progress.update(row(10, False, 2))[1])
        self.assertFalse(progress.update(row(100, False, 2))[1])

    def test_rearming_interrupts_the_ground_completion_timer(self):
        progress = FlightProgress()
        for observation in [row(1), row(2, True, 2), row(10), row(11, True)]:
            self.assertFalse(progress.update(observation)[1])
        self.assertIsNone(progress.disarm_ros)
        self.assertFalse(progress.update(row(20))[1])
        self.assertTrue(progress.update(row(22))[1])

    def test_clock_rewind_cannot_form_a_complete_recording(self):
        progress = FlightProgress()
        progress.update(row(10))
        with self.assertRaises(ValueError):
            progress.update(row(1))

    def test_position_guidance_needs_fresh_ev_and_valid_local_position(self):
        current = dict(row(10, True, 2), range_m=2, odometry_age_ros_s=0.15,
                       vision=dict(status='OK', send_to_px4=True))
        snapshot = dict(ros_time=9.9, gps_ctrl=0,
                        flags=dict(cs_gps=False, cs_gps_hgt=False, cs_gps_yaw=False,
                                   cs_opt_flow=False, cs_fake_pos=False, cs_fake_hgt=False,
                                   cs_ev_vel=True),
                        ev_vel=dict(fusion_enabled=True, fused=True, innovation_rejected=False,
                                    timestamp=10000000, time_last_fuse=9800000),
                        local_position=dict(xy_valid=True, v_xy_valid=True, z_valid=True))
        self.assertTrue(position_ready(current, snapshot))
        mutations = [dict(ros_time=8), dict(gps_ctrl=7)]
        for edit in mutations:
            self.assertFalse(position_ready(current, dict(snapshot, **edit)))
        for group, key, value in [('flags', 'cs_gps', True), ('flags', 'cs_ev_vel', False),
                                  ('flags', 'cs_fake_pos', True), ('ev_vel', 'fused', False),
                                  ('ev_vel', 'innovation_rejected', True),
                                  ('ev_vel', 'time_last_fuse', 100),
                                  ('local_position', 'xy_valid', False)]:
            mutated = copy.deepcopy(snapshot)
            mutated[group][key] = value
            with self.subTest(group=group, key=key):
                self.assertFalse(position_ready(current, mutated))
        for edit in [dict(range_m=0.3), dict(odometry_age_ros_s=1),
                     dict(vision=dict(status='range invalid', send_to_px4=True)), dict(armed=False)]:
            self.assertFalse(position_ready(dict(current, **edit), snapshot))


if __name__ == '__main__':
    unittest.main(verbosity=2)
