import math
import unittest
from dataclasses import replace
from adaptive_speed import SpeedSettings, ramp_reference, target_speed

class SpeedScheduleTests(unittest.TestCase):
    def speed(self, mode='cruise', distance=math.inf, remaining=5., error=0., heading=0., cfg=None):
        return target_speed(.55, mode, error, heading, 0., distance, remaining, .60, cfg)

    def test_defaults(self):
        self.assertAlmostEqual(self.speed(), .55)
        self.assertAlmostEqual(self.speed(mode='lane_change'), .14)
        self.assertAlmostEqual(self.speed(error=.22), .10)
        self.assertAlmostEqual(self.speed(distance=.55), .12)
        self.assertAlmostEqual(self.speed(distance=.44), .06)
        self.assertEqual(self.speed(distance=.20), 0.)
        self.assertAlmostEqual(self.speed(remaining=1.), .12)
        self.assertAlmostEqual(self.speed(remaining=.01), math.sqrt(.006))

    def test_editable_settings(self):
        cfg = replace(SpeedSettings(), lane_change_speed=.17, finish_speed=.09,
                      obstacle_slow_distance=1.5, obstacle_approach_speed=.15)
        cfg.validate(.60)
        self.assertAlmostEqual(self.speed(mode='lane_change', cfg=cfg), .17)
        self.assertAlmostEqual(self.speed(remaining=1., cfg=cfg), .09)
        self.assertLess(self.speed(distance=1.3, cfg=cfg), .55)
        self.assertAlmostEqual(self.speed(distance=.55, cfg=cfg), .15)

    def test_independent_finish_slowdown(self):
        cfg = replace(SpeedSettings(), finish_slow_distance=.60, finish_speed=.20)
        cfg.validate(.60)
        self.assertAlmostEqual(target_speed(.8, 'finish', 0., 0., 0., math.inf, .80, .60, cfg), math.sqrt(.16))
        self.assertAlmostEqual(target_speed(.8, 'finish', 0., 0., 0., math.inf, .60, .60, cfg), .2)
        self.assertAlmostEqual(target_speed(.8, 'finish', 0., 0., 0., math.inf, .01, .60, cfg), math.sqrt(.006))

    def test_braking_ramp_and_envelope(self):
        self.assertAlmostEqual(ramp_reference(.8,.1,.1,.6,.5), .75)
        self.assertEqual(ramp_reference(.8,0.,.1,.6,.5), 0.)
        cfg = replace(SpeedSettings(), finish_slow_distance=.4, finish_speed=.3, finish_deceleration=.5)
        self.assertLess(target_speed(1., 'finish', 0., 0., 0., math.inf, .6, .60, cfg), 1.)

    def test_expanded_correction_speed(self):
        cfg = replace(SpeedSettings(), correction_speed=.8)
        cfg.validate(.60)
        self.assertAlmostEqual(self.speed(error=.22, cfg=cfg), .55)
        self.assertAlmostEqual(target_speed(1., 'cruise', .22, 0., 0., math.inf, 5., .6, cfg), .8)
        with self.assertRaises(ValueError):
            replace(cfg, correction_speed=1.1).validate(.60)

    def test_expanded_maneuver_speed(self):
        cfg = replace(SpeedSettings(), lane_change_speed=.6, finish_speed=.7)
        cfg.validate(.6)
        self.assertAlmostEqual(self.speed(mode='lane_change', cfg=cfg), .55)
        self.assertAlmostEqual(target_speed(1., 'lane_change', 0., 0., 0., math.inf, 5., .6, cfg), .6)
        self.assertAlmostEqual(target_speed(1., 'finish', 0., 0., 0., math.inf, 1., .6, cfg), .7)
        with self.assertRaises(ValueError):
            replace(cfg, finish_speed=1.1).validate(.6)

    def test_guardrails(self):
        with self.assertRaises(ValueError):
            replace(SpeedSettings(), obstacle_slow_distance=.5).validate(.60)
        with self.assertRaises(ValueError):
            replace(SpeedSettings(), emergency_stop_distance=.1).validate(.60)

if __name__ == '__main__':
    unittest.main()
