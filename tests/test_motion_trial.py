import ast
import math
from pathlib import Path
import unittest

import numpy as np
import thu_chuyen_dong_nho as motion


class MotionTrialTests(unittest.TestCase):
    def test_phase_continuity_and_returns_to_start(self):
        elapsed = 0.0
        for name,duration,start,end,axis in motion.PLAN:
            before,_ = motion.trajectory(elapsed+1e-7)
            after,_ = motion.trajectory(elapsed+duration-1e-7)
            np.testing.assert_allclose(before,start,atol=1e-10)
            np.testing.assert_allclose(after,end,atol=1e-10)
            elapsed += duration
        final,stage = motion.trajectory(elapsed+0.1)
        np.testing.assert_equal(final,[0,0,0])
        self.assertEqual(stage["phase"],"DONE")
        self.assertEqual(motion.TOTAL_SECONDS,58.0)

    def test_speed_limits_and_displacement_bounds(self):
        times = np.arange(0,motion.TOTAL_SECONDS+0.001,0.001)
        points = np.array([motion.trajectory(t)[0] for t in times])
        speed = np.linalg.norm(np.diff(points,axis=0),axis=1)/0.001
        self.assertLess(speed.max(),0.12)
        self.assertLessEqual(points[:,0].max(),0.50000001)
        self.assertLessEqual(points[:,1].max(),0.50000001)
        self.assertLessEqual(points[:,2].max(),0.30000001)
        self.assertGreaterEqual(points.min(),-1e-10)

    def test_body_directions_to_map(self):
        np.testing.assert_allclose(motion.world_offset([0.5,0,0],math.pi/2),[0,0.5,0],atol=1e-12)
        np.testing.assert_allclose(motion.world_offset([0,0.5,0],math.pi/2),[-0.5,0,0],atol=1e-12)
        np.testing.assert_allclose(motion.world_offset([0,0,0.3],1.3),[0,0,0.3],atol=1e-12)

    def test_no_arm_parameter_write_or_external_velocity_publisher(self):
        path = Path(motion.__file__)
        tree = ast.parse(path.read_text(encoding='utf-8'))
        control = next(node for node in tree.body if isinstance(node,ast.ClassDef) and node.name=='Trial')
        source = ast.get_source_segment(path.read_text(encoding='utf-8'),control)
        self.assertNotIn('CommandBool',source)
        self.assertNotIn('ParamSet',source)
        self.assertNotIn('/mavros/odometry/out',source)
        self.assertNotIn('/gazebo/link_states',source)
        self.assertNotIn('/gazebo/model_states',source)


if __name__=='__main__':
    unittest.main(verbosity=2)
