import copy
import unittest
from kiem_tra_toan_chuyen_khong_gps import assess, flight_segments


def fixture():
    rows={}
    rows['vehicle_status',0]=[dict(timestamp=t*1000000,arming_state=2 if 5<=t<56 else 1,
        nav_state=2 if 10<=t<50 else 1) for t in range(60)]
    rows['vehicle_land_detected',0]=[dict(timestamp=t*1000000,landed=not 7<=t<53) for t in range(60)]
    rows['estimator_selector_status',0]=[dict(timestamp=t*1000000,primary_instance=0,**{'healthy[0]':True}) for t in range(60)]
    rows['estimator_status_flags',0]=[dict(timestamp=t*1000000,cs_gps=False,cs_gps_hgt=False,
        cs_gps_yaw=False,cs_opt_flow=False,cs_ev_vel=9<=t<53,cs_in_air=7<=t<53,
        cs_fake_pos=not 9<=t<53,cs_fake_hgt=False,cs_inertial_dead_reckoning=False) for t in range(60)]
    rows['estimator_aid_src_ev_vel',0]=[dict(timestamp=t*100000,time_last_fuse=t*100000-232000,
        fusion_enabled=True,estimator_instance=0,fused=True,innovation_rejected=False) for t in range(90,540)]
    parsed=dict(rows=rows,params={'EKF2_GPS_CTRL':[0],'EKF2_EV_CTRL':[4],'EKF2_HGT_REF':[0],
                                 'SDLOG_MODE':[2]},counts={},warnings=[])
    journal=dict(status='RECORDED_REQUIRES_ULOG_ASSESSMENT',bag_closed=True,ros_observed_full_flight=True,
                 ground_check=dict(status='GROUND_SETUP_VERIFIED_ONLY',gps_topics={'sensor_gps':'never published'},
                    params={'EKF2_OF_CTRL':0},model_manifest={'model':'uav_iris_no_gps_v1','removed':{'include_uri':'model://gps'}}),
                 gps_check_after={'sensor_gps':'never published'},gps_ctrl_after=0,
                 range_source='/mavros/distance_sensor/lidar_down')
    trace=[dict(ros_time=0,armed=False,landed_state=1)]
    trace += [dict(ros_time=t,native={'gps_ctrl':0,'flags':rows['estimator_status_flags',0][t]}) for t in (10,25,45)]
    trace += [dict(ros_time=58,armed=False,landed_state=1)]
    return parsed,journal,trace


class FullFlightAssessmentTests(unittest.TestCase):
    def test_complete_gps_free_flight_with_whole_40s_hold(self):
        p,j,t=fixture();r=assess(p,j,t)
        self.assertEqual(r['verdict'],'PASS_LOGGED_GPS_FREE_FULL_FLIGHT',r)
        self.assertEqual(r['hold_intervals'][0]['duration_ros_s'],40)

    def test_individual_outlier_is_reported_while_fusion_stays_enabled(self):
        p,j,t=fixture();p['rows']['estimator_aid_src_ev_vel',0][200].update(fused=False,innovation_rejected=True)
        r=assess(p,j,t)
        self.assertTrue(r['full_flight_without_gps_proven'])
        self.assertEqual(r['hold_intervals'][0]['rejected_rows'],1)

    def test_gps_measurements_or_enabled_parameters_cannot_pass(self):
        for change in ('parameter','raw','flag'):
            p,j,t=fixture()
            if change=='parameter':p['params']['EKF2_GPS_CTRL']=[7,0]
            if change=='raw':p['counts']['sensor_gps:0']=1
            if change=='flag':p['rows']['estimator_status_flags',0][20]['cs_gps']=True
            with self.subTest(change=change):self.assertFalse(assess(p,j,t)['full_flight_without_gps_proven'])

    def test_ev_loss_anywhere_in_whole_hold_cannot_be_hidden_by_selecting_30s(self):
        p,j,t=fixture();p['rows']['estimator_status_flags',0][11]['cs_ev_vel']=False
        self.assertFalse(assess(p,j,t)['full_flight_without_gps_proven'])

    def test_stale_fusion_and_insufficient_hold_fail(self):
        for change in ('stale','short'):
            p,j,t=fixture()
            if change=='stale':p['rows']['estimator_aid_src_ev_vel',0][200]['time_last_fuse']=1
            else:
                for r in p['rows']['vehicle_status',0]:
                    if r['timestamp']>=30e6:r['nav_state']=1
            with self.subTest(change=change):self.assertFalse(assess(p,j,t)['full_flight_without_gps_proven'])

    def test_missing_boundary_gap_clock_rewind_and_wrong_log_are_unverified(self):
        for change in ('boundary','gap','rewind','wrong_log','source'):
            p,j,t=fixture()
            if change=='boundary':p['rows']['estimator_status_flags',0]=p['rows']['estimator_status_flags',0][8:]
            if change=='gap':p['rows']['vehicle_land_detected',0]=[r for r in p['rows']['vehicle_land_detected',0] if not 15<=r['timestamp']/1e6<20]
            if change=='rewind':p['rows']['estimator_selector_status',0][20]['timestamp']=1000000
            if change=='wrong_log':
                for r in t[1:-1]:r['native']['flags']=dict(r['native']['flags'],timestamp=999999999)
            if change=='source':j['ground_check']['model_manifest']={}
            with self.subTest(change=change):self.assertFalse(assess(p,j,t)['full_flight_without_gps_proven'])

    def test_incomplete_recorder_cannot_pass(self):
        p,j,t=fixture();j['status']='INCOMPLETE_RECORDING'
        self.assertFalse(assess(p,j,t)['full_flight_without_gps_proven'])

    def test_arm_only_ground_test_is_not_misidentified_as_a_flight(self):
        p,j,t=fixture()
        p['rows']['vehicle_status',0][2]['arming_state']=2
        flights,events=flight_segments(p['rows']['vehicle_status',0],p['rows']['vehicle_land_detected',0])
        self.assertEqual(len(flights),1)
        self.assertEqual(flights[0]['arm_s'],5)
        self.assertEqual(len(events),5)


if __name__=='__main__':unittest.main(verbosity=2)
