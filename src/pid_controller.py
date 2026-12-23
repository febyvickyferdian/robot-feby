class PIDController:
    """
    Basic PID Controller.

    Parameters:
        kp: Proportional gain.
        ki: Integral gain.
        kd: Derivative gain.
    """

    def __init__(self, kp, ki, kd):
        self.kp = kp
        self.ki = ki
        self.kd = kd

        self.integral = 0.0
        self.previous_error = 0.0

    def compute(self, setpoint, measured_value, dt):
        """Calculate PID controller output."""

        if dt <= 0:
            raise ValueError("dt must be greater than zero")

        error = setpoint - measured_value

        # Proportional
        proportional = self.kp * error

        # Integral
        self.integral += error * dt
        integral = self.ki * self.integral

        # Derivative
        derivative = (
            (error - self.previous_error) / dt
        )
        derivative *= self.kd

        # PID Output
        output = proportional + integral + derivative

        self.previous_error = error

        return output

    def reset(self):
        """Reset PID controller state."""

        self.integral = 0.0
        self.previous_error = 0.0


if __name__ == "__main__":
    pid = PIDController(kp=1.0, ki=0.1, kd=0.05)

    setpoint = 100.0
    measured_value = 80.0
    dt = 0.1

    output = pid.compute(setpoint, measured_value, dt)

    print("PID Controller Simulation")
    print("-------------------------")
    print(f"Setpoint       : {setpoint}")
    print(f"Measured Value : {measured_value}")
    print(f"PID Output     : {output:.2f}")
