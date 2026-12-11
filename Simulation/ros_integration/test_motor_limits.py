import math
import unittest
from motor_limits import wheel_rpm, clamp_twist, linear_limit
class MotorLimitTests(unittest.TestCase):
    def test_nominal_straight(self):
        self.assertAlmostEqual(linear_limit(0.,250), .8901179185)
    def test_turn_saturation(self):
        v,w=clamp_twist(.8,1.5,200)
        self.assertAlmostEqual(v/w,.8/1.5)
        self.assertAlmostEqual(max(map(abs,wheel_rpm(v,w))),200)
        self.assertLess(linear_limit(1.5,200),linear_limit(0.,200))
    def test_legacy(self):
        self.assertEqual(clamp_twist(1.,.3,0),(1.,.3))
if __name__ == '__main__':
    unittest.main()
