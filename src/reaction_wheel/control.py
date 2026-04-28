from __future__ import annotations

from dataclasses import dataclass, field


def clamp(value: float, minimum: float, maximum: float) -> float:
    return max(minimum, min(maximum, value))


@dataclass
class SetpointSlewLimiter:
    max_rate_rpm_per_s: float
    current_value: float = 0.0

    def reset(self, value: float = 0.0) -> None:
        self.current_value = value

    def step(self, target_value: float, dt: float) -> float:
        if dt <= 0:
            return self.current_value
        max_delta = self.max_rate_rpm_per_s * dt
        delta = clamp(target_value - self.current_value, -max_delta, max_delta)
        self.current_value += delta
        return self.current_value


@dataclass
class PIController:
    kp: float
    ki: float
    kd: float
    max_output: float
    integral: float = 0.0
    previous_error: float = 0.0
    last_output: float = 0.0
    last_error: float = 0.0
    _derivative_initialized: bool = field(default=False, init=False)

    def reset(self) -> None:
        self.integral = 0.0
        self.previous_error = 0.0
        self.last_output = 0.0
        self.last_error = 0.0
        self._derivative_initialized = False

    def update(self, setpoint: float, measurement: float, dt: float) -> tuple[float, float]:
        if dt <= 0:
            return self.last_output, self.last_error

        error = setpoint - measurement
        derivative = 0.0
        if self.kd > 0 and self._derivative_initialized:
            derivative = (error - self.previous_error) / dt

        proportional = self.kp * error
        derivative_term = self.kd * derivative
        tentative_integral = self.integral + error * dt
        unsaturated = proportional + (self.ki * tentative_integral) + derivative_term
        output = clamp(unsaturated, -self.max_output, self.max_output)

        should_accept_integral = (
            output == unsaturated
            or (output >= self.max_output and error < 0)
            or (output <= -self.max_output and error > 0)
        )
        if should_accept_integral:
            self.integral = tentative_integral
            unsaturated = proportional + (self.ki * self.integral) + derivative_term
            output = clamp(unsaturated, -self.max_output, self.max_output)

        self.previous_error = error
        self.last_error = error
        self.last_output = output
        self._derivative_initialized = True
        return output, error
