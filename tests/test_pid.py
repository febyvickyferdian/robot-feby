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
        output = self.pid.compute(
            setpoint=100,
            measured_value=80,
            dt=0.1
        )

        self.assertAlmostEqual(output, 30.2)

    def test_zero_error(self):
        output = self.pid.compute(
            setpoint=50,
            measured_value=50,
            dt=0.1
        )

        self.assertEqual(output, 0.0)

    def test_invalid_dt(self):
        with self.assertRaises(ValueError):
            self.pid.compute(100, 80, 0)

    def test_reset(self):
        self.pid.compute(100, 80, 0.1)
        self.pid.reset()

        self.assertEqual(self.pid.integral, 0.0)
        self.assertEqual(self.pid.previous_error, 0.0)


if __name__ == "__main__":
    unittest.main()
