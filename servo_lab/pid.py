"""PID position controller with velocity feedforward and saturation.

Output is a signed PWM duty in percent, saturated to +/-limit.
Derivative acts on the measurement (not the error) so a step in the
setpoint does not cause a derivative kick.  Anti-windup is conditional
integration: the integral is frozen while the output is saturated and
the error would push it deeper into saturation.

Velocity feedforward: holding speed omega_ref needs approximately
V = Ke*omega_ref + R*b*omega_ref/Kt, i.e. a duty of
kff * omega_ref with kff = 100/Vsupply * (Ke + R*b/Kt)  [% per rad/s].
Feedforward does the bulk of the work during a profiled move; the PID
only corrects the residual, which is why tracking error stays small.
"""
from __future__ import annotations

from .motor import DCMotorParams


def velocity_feedforward_gain(params: DCMotorParams) -> float:
    """Duty percent per (rad/s) of reference velocity."""
    return (100.0 / params.supply_voltage
            * (params.ke + params.resistance * params.viscous / params.kt))


class PIDController:
    def __init__(self, kp: float, ki: float = 0.0, kd: float = 0.0,
                 output_limit: float = 100.0,
                 feedforward_gain: float = 0.0) -> None:
        if output_limit <= 0:
            raise ValueError("output_limit must be positive")
        self.kp, self.ki, self.kd = kp, ki, kd
        self.output_limit = output_limit
        self.feedforward_gain = feedforward_gain
        self._integral = 0.0
        self._prev_measurement: float | None = None

    def reset(self) -> None:
        self._integral = 0.0
        self._prev_measurement = None

    @property
    def integral(self) -> float:
        return self._integral

    def update(self, setpoint: float, measurement: float, dt: float,
               velocity_ref: float = 0.0) -> float:
        """One control step; returns saturated duty percent."""
        if dt <= 0:
            raise ValueError("dt must be positive")
        error = setpoint - measurement
        if self._prev_measurement is None:
            measurement_rate = 0.0
        else:
            measurement_rate = (measurement - self._prev_measurement) / dt
        self._prev_measurement = measurement

        candidate_integral = self._integral + error * dt
        output = (self.kp * error
                  + self.ki * candidate_integral
                  - self.kd * measurement_rate
                  + self.feedforward_gain * velocity_ref)
        saturated = max(-self.output_limit, min(self.output_limit, output))

        # Conditional integration anti-windup.
        pushing_deeper = (output != saturated
                          and (error > 0) == (output > 0))
        if not pushing_deeper:
            self._integral = candidate_integral
        return saturated
