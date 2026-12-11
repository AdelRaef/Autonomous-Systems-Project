import math, unittest
from navigation_fusion import GyroCalibration, observed_y, endpoint_world_distance
class FusionTests(unittest.TestCase):
    def test_stationary_bias(self):
        c=GyroCalibration()
        for i in range(40):
            b=c.observe(i*.02,.015+(.003 if i%2 else -.003),0.,0.)
        self.assertAlmostEqual(b,.015,delta=.001)
    def test_motion_rejects_calibration(self):
        c=GyroCalibration()
        for i in range(50): self.assertIsNone(c.observe(i*.02,.015,.12,.12))
    def test_camera_plane(self):
        d=endpoint_world_distance(28,80,240,320,0.)
        self.assertTrue(.9<d<1.2)
        self.assertAlmostEqual(observed_y(0.,0.,-.2),-.2,delta=.001)
if __name__=='__main__': unittest.main()
