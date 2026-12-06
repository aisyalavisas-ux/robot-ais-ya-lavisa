import unittest

from pid import PIDController


class TestPIDController(unittest.TestCase):

    def test_basic_pid_output(self):

        pid = PIDController(2.0, 0.5, 0.0)

        result = pid.compute(10.0, 0.0, 1.0)

        self.assertAlmostEqual(result, 25.0)

    def test_invalid_dt(self):

        pid = PIDController(2.0, 0.5, 0.0)

        with self.assertRaises(ValueError):
            pid.compute(10.0, 0.0, 0.0)

    def test_output_limit(self):

        pid = PIDController(
            kp=1.0,
            ki=1.0,
            kd=0.0,
            output_limit=10.0
        )

        result = pid.compute(100.0, 0.0, 1.0)

        self.assertAlmostEqual(result, 10.0)

    def test_anti_windup(self):

        pid = PIDController(
            kp=1.0,
            ki=1.0,
            kd=0.0,
            output_limit=10.0
        )

        pid.compute(100.0, 0.0, 1.0)

        self.assertAlmostEqual(pid.integral, 0.0)


if __name__ == "__main__":
    unittest.main()
