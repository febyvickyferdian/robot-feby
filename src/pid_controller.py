class PIDController:
    """PID Controller with Integral Anti-Windup."""

    def __init__(self, kp, ki, kd, integral_limit=100.0):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.integral_limit = abs(integral_limit)

        self.integral = 0.0
        self.previous_error = 0.0

    def compute(self, setpoint, measured_value, dt):
        """Calculate PID output with integral clamping."""

        if dt <= 0:
            raise ValueError("dt must be greater than zero")

        error = setpoint - measured_value

        # Proportional
        proportional = self.kp * error

        # Integral with Anti-Windup
        self.integral += error * dt

        self.integral = max(
            -self.integral_limit,
            min(self.integral, self.integral_limit)
        )

        integral = self.ki * self.integral

        # Derivative
        derivative = (
            (error - self.previous_error) / dt
        ) * self.kd

        # PID Output
        output = proportional + integral + derivative

        self.previous_error = error

        return output

    def reset(self):
        """Reset PID controller state."""
        self.integral = 0.0
        self.previous_error = 0.0


if __name__ == "__main__":
    pid = PIDController(
        kp=1.0,
        ki=0.1,
        kd=0.05,
        integral_limit=10.0
    )

    setpoint = 100.0
    measured_value = 80.0
    dt = 0.1

    output = pid.compute(setpoint, measured_value, dt)

    print("PID Controller with Anti-Windup")
    print("--------------------------------")
    print(f"Setpoint       : {setpoint}")
    print(f"Measured Value : {measured_value}")
    print(f"PID Output     : {output:.2f}")
    print(f"Integral       : {pid.integral:.2f}")
    print(f"Integral Limit : {pid.integral_limit:.2f}")
