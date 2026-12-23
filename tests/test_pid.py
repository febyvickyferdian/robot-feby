import unittest
from src.pid_controller import PIDController


class TestPIDController(unittest.TestCase):

    def setUp(self):
        self.pid = PIDController(
            kp=1.0,
            ki=0.1,
            kd=0.05
        )

    def test_pid_output(self):
        output = self.pid.compute(100, 80, 0.1)
        self.assertAlmostEqual(output, 30.2)

    def test_zero_error(self):
        output = self.pid.compute(50, 50, 0.1)
        self.assertEqual(output, 0.0)

    def test_invalid_dt(self):
        with self.assertRaises(ValueError):
            self.pid.compute(100, 80, 0)

    def test_reset(self):
        self.pid.compute(100, 80, 0.1)
        self.pid.reset()

        self.assertEqual(self.pid.integral, 0.0)
        self.assertEqual(self.pid.previous_error, 0.0)

    def test_integral_clamping(self):
        pid = PIDController(1.0, 0.1, 0.05, integral_limit=5.0)

        for _ in range(100):
            pid.compute(100, 0, 0.1)

        self.assertEqual(pid.integral, 5.0)

    def test_negative_integral_clamping(self):
        pid = PIDController(1.0, 0.1, 0.05, integral_limit=5.0)

        for _ in range(100):
            pid.compute(0, 100, 0.1)

        self.assertEqual(pid.integral, -5.0)


if __name__ == "__main__":
    unittest.main()
