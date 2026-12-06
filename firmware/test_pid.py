import unittest

from pid import PIDController


class TestPIDController(unittest.TestCase):

    def test_basic_pid_output(self):

        pid = PIDController(
            kp=2.0,
            ki=0.5,
            kd=0.0
        )

        result = pid.compute(
            setpoint=10.0,
            measurement=0.0,
            dt=1.0
        )

        self.assertAlmostEqual(result, 25.0)

    def test_invalid_dt(self):

        pid = PIDController(2.0, 0.5, 0.0)

        with self.assertRaises(ValueError):

            pid.compute(10.0, 0.0, 0.0)


if __name__ == "__main__":
    unittest.main()
