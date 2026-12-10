from pathlib import Path
import unittest

import numpy as np
import camera_velocity_check_v2 as v2
from test_geometry import attitude
from tao_ban_v2 import build_v2


class V2IntegrationTests(unittest.TestCase):
    def test_replace_vertical_in_world_not_body_axis(self):
        q = attitude(0.16,-0.12,0.7)
        R = v2.rotation(q)
        original_world = np.array([0.3,-0.2,1.2])
        original_cov = np.diag([0.04,0.09,0.36])
        velocity,cov = v2.replace_vertical_component(R.T@original_world,R.T@original_cov@R,
                                                     q,q,0.08,0.025)
        np.testing.assert_allclose(R@velocity,[0.3,-0.2,0.08],atol=1e-12)
        np.testing.assert_allclose(R@cov@R.T,np.diag([0.04,0.09,0.025]),atol=1e-12)
        self.assertGreater(np.linalg.eigvalsh(cov).min(),0)

    def test_invalid_vertical_measurement_is_not_published_as_zero(self):
        q = [0,0,0,1]
        with self.assertRaises(ValueError):
            v2.replace_vertical_component(np.ones(3),np.eye(3),q,q,float('nan'),0.1)
        with self.assertRaises(ValueError):
            v2.replace_vertical_component(np.ones(3),np.eye(3),q,q,0.1,-1)

    def test_builder_keeps_original_and_rejects_unknown_source(self):
        path = Path(__file__).parent/'camera_velocity_check.py'
        original = path.read_text(encoding='utf-8')
        result = build_v2(original)
        self.assertIn('"version": "v2_vertical_fit"',result)
        self.assertIn('rospy.get_param("~send_to_px4", False)',result)
        self.assertEqual(original,path.read_text(encoding='utf-8'))
        with self.assertRaises(ValueError):
            build_v2('print("not the original camera program")')


if __name__ == '__main__':
    unittest.main(verbosity=2)
