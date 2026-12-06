class PIDController:

    def __init__(self, kp, ki, kd):

        self.kp = kp
        self.ki = ki
        self.kd = kd

        self.integral = 0.0
        self.previous_error = None

    def compute(self, setpoint, measurement, dt):

        if dt <= 0:
            raise ValueError("dt must be greater than zero")

        error = setpoint - measurement

        self.integral += error * dt

        if self.previous_error is None:
            derivative = 0.0
        else:
            derivative = (
                (error - self.previous_error) / dt
            )

        output = (
            self.kp * error
            + self.ki * self.integral
            + self.kd * derivative
        )

        self.previous_error = error

        return output
