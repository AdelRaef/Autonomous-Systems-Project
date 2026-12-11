import unittest, math
from wheel_feedback import DualWheelPI
from motor_limits import wheel_rpm, TRACK_WIDTH_M
class WheelFeedbackTests(unittest.TestCase):
    def test_motor_mismatch(self):
        controller=DualWheelPI(); l=r=0.
        for i in range(150):
            v,w=controller.compute(.70,0.,l,r,.1,220)
            l=.85*(v-.5*TRACK_WIDTH_M*w)
            r=v+.5*TRACK_WIDTH_M*w
            self.assertLessEqual(max(map(abs,wheel_rpm(v,w))),220.00001)
        self.assertLess(abs(l-r),.015)
        self.assertAlmostEqual(controller.left.gain,.85,delta=.02)
        self.assertAlmostEqual(controller.right.gain,1.,delta=.02)
    def test_reverse_and_stop(self):
        c=DualWheelPI()
        v,w=c.compute(0.,.5,0.,0.,.1,220)
        self.assertAlmostEqual(v,0.)
        self.assertGreater(w,0.)
        self.assertEqual(c.compute(0.,0.,0.,0.,.1,220),(0.,0.))
if __name__=='__main__': unittest.main()
