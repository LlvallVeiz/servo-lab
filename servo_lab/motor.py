"""DC-motor model (output-shaft equivalent of a small 12 V geared servo).

Equations (SI units throughout)
--------------------------------
Electrical:   V = R*i + L*di/dt + Ke*omega      (back-EMF = Ke*omega)
Mechanical:   J*domega/dt = Kt*i - b*omega - tau_load
Kinematics:   dtheta/dt = omega

In SI units an ideal DC machine has Kt == Ke numerically; the defaults
below honour that.  The defaults describe the *output shaft* of a small
12 V geared motor (gear ratio already folded into Ke/Kt/J/b):

    R  = 4.0 ohm        winding resistance      -> stall current 12/4 = 3 A
    L  = 1.2 mH         winding inductance      -> electrical tau = L/R = 0.3 ms
    Ke = 0.35 V.s/rad   back-EMF constant       -> no-load ~33 rad/s (~315 rpm)
    Kt = 0.35 N.m/A     torque constant         -> stall torque 1.05 N.m
    J  = 2.0e-3 kg.m^2  reflected inertia
    b  = 1.0e-3 N.m.s/rad viscous friction

These are representative catalogue-order values for a 12 V gearmotor of
roughly 30 W electrical input at stall, not a claim about one specific
product.  Every parameter is overridable.
"""
from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class DCMotorParams:
    resistance: float = 4.0          # ohm
    inductance: float = 1.2e-3       # H
    ke: float = 0.35                 # V.s/rad
    kt: float = 0.35                 # N.m/A
    inertia: float = 2.0e-3          # kg.m^2
    viscous: float = 1.0e-3          # N.m.s/rad
    supply_voltage: float = 12.0     # V (PWM rail)

    def __post_init__(self) -> None:
        for name in ("resistance", "inductance", "ke", "kt", "inertia",
                     "supply_voltage"):
            if getattr(self, name) <= 0:
                raise ValueError(f"{name} must be positive")
        if self.viscous < 0:
            raise ValueError("viscous must be >= 0")

    # -- closed-form steady states (di/dt = domega/dt = 0) -------------
    def steady_state_speed(self, voltage: float, load_torque: float = 0.0) -> float:
        """omega_ss = (Kt*V/R - tau_load) / (Kt*Ke/R + b)   [rad/s]."""
        return ((self.kt * voltage / self.resistance - load_torque)
                / (self.kt * self.ke / self.resistance + self.viscous))

    def steady_state_current(self, voltage: float, load_torque: float = 0.0) -> float:
        """i_ss from torque balance Kt*i = b*omega_ss + tau_load."""
        omega = self.steady_state_speed(voltage, load_torque)
        return (self.viscous * omega + load_torque) / self.kt

    @property
    def stall_current(self) -> float:
        return self.supply_voltage / self.resistance

    @property
    def stall_torque(self) -> float:
        return self.kt * self.stall_current

    @property
    def electrical_time_constant(self) -> float:
        return self.inductance / self.resistance

    @property
    def mechanical_time_constant(self) -> float:
        """J / (Kt*Ke/R + b): dominant speed-response time constant."""
        return self.inertia / (self.kt * self.ke / self.resistance + self.viscous)

    def voltage_for_speed(self, omega: float, load_torque: float = 0.0) -> float:
        """Voltage needed to *hold* speed omega against friction + load.

        i = (b*omega + tau)/Kt and V = R*i + Ke*omega.  This is the basis
        of the velocity feedforward term in the controller.
        """
        current = (self.viscous * omega + load_torque) / self.kt
        return self.resistance * current + self.ke * omega


def duty_to_voltage(duty_percent: float, supply_voltage: float = 12.0) -> float:
    """Average voltage from a signed PWM duty cycle in [-100, 100] %.

    Sign encodes H-bridge direction; magnitude is the duty fraction.
    Out-of-range duties are saturated, as a real driver would do.
    """
    duty = max(-100.0, min(100.0, duty_percent))
    return duty / 100.0 * supply_voltage


def voltage_to_duty(voltage: float, supply_voltage: float = 12.0) -> float:
    if supply_voltage <= 0:
        raise ValueError("supply_voltage must be positive")
    return max(-100.0, min(100.0, voltage / supply_voltage * 100.0))


class DCMotor:
    """Stateful motor integrated with classical RK4 at a fixed step.

    RK4 (rather than forward Euler) keeps the stiff electrical pole
    (tau ~ 0.3 ms) stable and accurate at the 1 ms steps used here.
    """

    def __init__(self, params: DCMotorParams | None = None) -> None:
        self.params = params or DCMotorParams()
        self.theta = 0.0    # rad
        self.omega = 0.0    # rad/s
        self.current = 0.0  # A
        self.time = 0.0     # s

    def reset(self) -> None:
        self.theta = self.omega = self.current = self.time = 0.0

    def _derivatives(self, state, voltage, load_torque):
        _theta, omega, current = state
        p = self.params
        di = (voltage - p.resistance * current - p.ke * omega) / p.inductance
        domega = (p.kt * current - p.viscous * omega - load_torque) / p.inertia
        return (omega, domega, di)

    def step(self, voltage: float, dt: float, load_torque: float = 0.0) -> None:
        if dt <= 0:
            raise ValueError("dt must be positive")
        # The electrical pole (tau = L/R ~ 0.3 ms) makes explicit RK4
        # unstable for dt >~ 2.78*tau, so substep at <= tau/3 internally
        # while callers keep their (e.g. 1 ms) control period.
        max_h = self.params.electrical_time_constant / 3.0
        n = max(1, math.ceil(dt / max_h))
        h = dt / n
        for _ in range(n):
            self._rk4(voltage, h, load_torque)
        self.time += dt

    def _rk4(self, voltage: float, dt: float, load_torque: float) -> None:
        state = (self.theta, self.omega, self.current)
        k1 = self._derivatives(state, voltage, load_torque)
        s2 = tuple(s + 0.5 * dt * k for s, k in zip(state, k1))
        k2 = self._derivatives(s2, voltage, load_torque)
        s3 = tuple(s + 0.5 * dt * k for s, k in zip(state, k2))
        k3 = self._derivatives(s3, voltage, load_torque)
        s4 = tuple(s + dt * k for s, k in zip(state, k3))
        k4 = self._derivatives(s4, voltage, load_torque)
        self.theta, self.omega, self.current = (
            s + dt / 6.0 * (a + 2 * b + 2 * c + d)
            for s, a, b, c, d in zip(state, k1, k2, k3, k4)
        )

    def step_duty(self, duty_percent: float, dt: float,
                  load_torque: float = 0.0) -> None:
        self.step(duty_to_voltage(duty_percent, self.params.supply_voltage),
                  dt, load_torque)

    @property
    def rpm(self) -> float:
        return self.omega * 60.0 / (2.0 * math.pi)
