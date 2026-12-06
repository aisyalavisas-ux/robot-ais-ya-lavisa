class PIDController:

    def __init__(self, kp, ki, kd, output_limit=None):

        if output_limit is not None and output_limit <= 0:
            raise ValueError("Output limit must be positive")

        self.kp = kp
        self.ki = ki
        self.kd = kd

        self.integral = 0.0
        self.previous_error = None
        self.output_limit = output_limit

    def compute(self, setpoint, measurement, dt):

        if dt <= 0:
            raise ValueError("dt must be greater than zero")

        error = setpoint - measurement

        if self.previous_error is None:
            derivative = 0.0
        else:
            derivative = (error - self.previous_error) / dt

        candidate_integral = self.integral + error * dt

        # Anti-windup using conditional integration
        if self.output_limit is not None:

            candidate_output = (
                self.kp * error
                + self.ki * candidate_integral
                + self.kd * derivative
            )

            pushing_high = (
                candidate_output > self.output_limit and error > 0
            )

            pushing_low = (
                candidate_output < -self.output_limit and error < 0
            )

            if pushing_high or pushing_low:
                candidate_integral = self.integral

        self.integral = candidate_integral

        output = (
            self.kp * error
            + self.ki * self.integral
            + self.kd * derivative
        )

        # Output saturation
        if self.output_limit is not None:
            output = max(
                -self.output_limit,
                min(self.output_limit, output)
            )

        self.previous_error = error

        return output
