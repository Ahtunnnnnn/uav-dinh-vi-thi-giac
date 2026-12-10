from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import json
import unittest

import cau_hinh_ev as config


def baseline():
    values = {name:(0 if kind=='int' else 0.0) for name,kind in config.TYPES.items()}
    values.update(EKF2_GPS_CTRL=7,EKF2_EV_CTRL=6,EKF2_HGT_REF=3,
                  EKF2_BARO_CTRL=1,EKF2_OF_CTRL=1,SDLOG_MODE=0,SDLOG_PROFILE=257,
                  EKF2_EVV_NOISE=0.1)
    return values


class FakeClient:
    def __init__(self,values,fail=None):
        self.values,self.fail = values.copy(),fail
        self.writes = []
    def grounded(self):
        config.require_ground(SimpleNamespace(connected=True,armed=False),SimpleNamespace(landed_state=1))
    def write(self,name,value):
        self.grounded()
        if name==self.fail:
            raise ValueError('simulated parameter failure')
        self.writes.append(name)
        self.values[name] = value
    def read(self,name):
        return self.values[name]
    def refresh(self):
        pass
    def await_filter_update(self):
        self.grounded()


class EVConfigTests(unittest.TestCase):
    def test_profile_preserves_gps_and_existing_log_bits(self):
        before = baseline()
        profile = config.target_profile(before)
        self.assertNotIn('EKF2_GPS_CTRL',profile)
        self.assertNotIn('EKF2_EVV_NOISE',profile)
        self.assertEqual(profile['SDLOG_PROFILE'],385)
        self.assertEqual(profile['EKF2_EV_CTRL'],4)
        self.assertLess(list(profile).index('EKF2_HGT_REF'),list(profile).index('EKF2_EV_CTRL'))
        with self.assertRaises(ValueError):
            config.target_profile(dict(before,EKF2_GPS_CTRL=0))

    def test_refuses_airborne_or_armed_vehicle(self):
        for armed,landed in [(True,1),(True,2),(False,2),(False,0)]:
            with self.subTest(armed=armed,landed=landed):
                with self.assertRaises(ValueError):
                    config.require_ground(SimpleNamespace(connected=True,armed=armed),
                                          SimpleNamespace(landed_state=landed))

    def test_apply_readback_and_restore_keep_gps_untouched(self):
        before = baseline()
        client = FakeClient(before)
        with TemporaryDirectory() as folder:
            path = Path(folder)/'snapshot.json'
            journal = {'schema':1,'before':before,'changed':[],'pending':None}
            self.assertTrue(config.apply_changes(client,config.target_profile(before),before,journal,path))
            self.assertEqual(client.values['EKF2_GPS_CTRL'],7)
            self.assertNotIn('EKF2_GPS_CTRL',client.writes)
            config.restore(client,path)
            self.assertEqual(client.values,before)

    def test_partial_failure_records_pending_parameter(self):
        before = baseline()
        # Can thay doi BARO_CTRL de kiem tra loi xay ra o giua giao dich.
        before['EKF2_BARO_CTRL'] = 0
        client = FakeClient(before,fail='EKF2_EV_CTRL')
        with TemporaryDirectory() as folder:
            path = Path(folder)/'snapshot.json'
            journal = {'schema':1,'before':before,'changed':[],'pending':None}
            self.assertFalse(config.apply_changes(client,config.target_profile(before),before,journal,path))
            recorded = json.loads(path.read_text(encoding='utf-8'))
            self.assertEqual(recorded['pending'],'EKF2_EV_CTRL')
            self.assertEqual(recorded['changed'],['EKF2_BARO_CTRL','EKF2_HGT_REF','EKF2_OF_CTRL'])
            self.assertEqual(recorded['status'],'failed')
            self.assertEqual(client.values['EKF2_GPS_CTRL'],7)


if __name__=='__main__':
    unittest.main(verbosity=2)
