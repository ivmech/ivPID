"""Run from the repository root: python -m unittest discover tests"""
import unittest

from PID import PID


class ControllerTest(unittest.TestCase):

    def test_terms(self):
        pid = PID(2, 3, 4, current_time=0)
        pid.SetPoint = 10
        pid.update(6, current_time=2)
        # P: 2 * 4, I: 3 * (4 * 2), D: 4 * (4 / 2)
        self.assertEqual(pid.output, 8 + 24 + 8)

    def test_sample_time_skips_early_updates(self):
        pid = PID(1, current_time=0)
        pid.setSampleTime(1)
        pid.update(-5, current_time=0.5)
        self.assertEqual(pid.output, 0)
        pid.update(-5, current_time=1)
        self.assertEqual(pid.output, 5)

    def test_windup_guard(self):
        pid = PID(0, 1, 0, current_time=0)
        pid.setWindup(3)
        pid.update(-100, current_time=1)
        self.assertEqual(pid.output, 3)
        pid.update(100, current_time=2)
        self.assertEqual(pid.output, -3)

    def test_clear_keeps_settings(self):
        pid = PID(1, 1, 1, current_time=0)
        pid.SetPoint = 7
        pid.setWindup(5)
        pid.setOutputLimits(0, 50)
        pid.update(0, current_time=1)
        pid.clear()
        self.assertEqual((pid.output, pid.ITerm), (0, 0))
        self.assertEqual((pid.SetPoint, pid.windup_guard), (7, 5))
        self.assertEqual((pid.output_min, pid.output_max), (0, 50))

    def test_clear_does_not_integrate_the_pause(self):
        pid = PID(1, 1, 1, current_time=0)
        pid.setSampleTime(1)
        pid.SetPoint = 2
        pid.update(0, current_time=1)
        pid.clear()
        pid.update(0, current_time=1000)
        self.assertEqual(pid.output, 2)     # P only
        pid.update(0, current_time=1001)
        self.assertEqual(pid.output, 4)     # P + one second of I

    def test_output_limits(self):
        pid = PID(10, current_time=0)
        pid.setOutputLimits(0, 100)
        pid.SetPoint = 50
        pid.update(0, current_time=1)
        self.assertEqual(pid.output, 100)
        pid.update(90, current_time=2)
        self.assertEqual(pid.output, 0)
        with self.assertRaises(ValueError):
            pid.setOutputLimits(1, 1)

    def test_integral_stops_at_output_limit(self):
        for sign in (1, -1):        # direct and reverse acting (cooling)
            pid = PID(sign, sign, 0, current_time=0)
            pid.setOutputLimits(-10, 10)
            pid.SetPoint = 20
            for t in range(1, 10):
                pid.update(0, current_time=t)
            self.assertEqual(pid.output, 10 * sign)
            self.assertEqual(pid.ITerm, 0)

    def test_derivative_kick(self):
        for on_measurement, expected in ((False, 5), (True, 0)):
            pid = PID(0, 0, 1, current_time=0)
            pid.setDerivativeOnMeasurement(on_measurement)
            pid.update(0, current_time=1)
            pid.SetPoint = 5
            pid.update(0, current_time=2)
            self.assertEqual(pid.output, expected)
            pid.update(2, current_time=3)
            self.assertEqual(pid.output, -2)    # same in both modes


if __name__ == "__main__":
    unittest.main()
