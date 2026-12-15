"""Closed-loop and open-loop simulations tying the pieces together."""
from __future__ import annotations

from dataclasses import dataclass, field

from .encoder import Encoder
from .metrics import StepMetrics, step_metrics
from .motor import DCMotor, DCMotorParams
from .nonlinear import Backlash, apply_deadband
from .pid import PIDController, velocity_feedforward_gain
from .profile import TrapezoidalProfile


@dataclass
class Trace:
    times: list[float] = field(default_factory=list)
    theta: list[float] = field(default_factory=list)       # load angle [rad]
    omega: list[float] = field(default_factory=list)       # rad/s
    current: list[float] = field(default_factory=list)     # A
    duty: list[float] = field(default_factory=list)        # %
    reference: list[float] = field(default_factory=list)   # rad


def simulate_open_loop(duty_percent: float = 50.0, duration: float = 1.0,
                       dt: float = 0.001, load_torque: float = 0.0,
                       params: DCMotorParams | None = None) -> Trace:
    motor = DCMotor(params)
    trace = Trace()
    steps = int(round(duration / dt))
    for k in range(steps + 1):
        trace.times.append(k * dt)
        trace.theta.append(motor.theta)
        trace.omega.append(motor.omega)
        trace.current.append(motor.current)
        trace.duty.append(duty_percent)
        trace.reference.append(0.0)
        if k < steps:
            motor.step_duty(duty_percent, dt, load_torque)
    return trace


def simulate_position_step(target: float = 1.0, duration: float = 2.0,
                           dt: float = 0.001,
                           kp: float = 140.0, ki: float = 60.0, kd: float = 6.0,
                           load_torque: float = 0.0,
                           encoder_counts: int | None = None,
                           deadband_percent: float = 0.0,
                           backlash_width: float = 0.0,
                           params: DCMotorParams | None = None,
                           ) -> tuple[Trace, StepMetrics]:
    """PID position step (no profile); feedback optionally quantised,
    command optionally deadbanded, load optionally behind backlash."""
    motor = DCMotor(params)
    pid = PIDController(kp, ki, kd)
    encoder = Encoder(encoder_counts) if encoder_counts else None
    backlash = Backlash(backlash_width) if backlash_width > 0 else None
    trace = Trace()
    steps = int(round(duration / dt))
    for k in range(steps + 1):
        load_angle = backlash.output if backlash else motor.theta
        measured = encoder.measure(load_angle) if encoder else load_angle
        duty = pid.update(target, measured, dt) if k < steps else 0.0
        trace.times.append(k * dt)
        trace.theta.append(load_angle)
        trace.omega.append(motor.omega)
        trace.current.append(motor.current)
        trace.duty.append(duty)
        trace.reference.append(target)
        if k < steps:
            motor.step_duty(apply_deadband(duty, deadband_percent),
                            dt, load_torque)
            if backlash:
                backlash.update(motor.theta)
    return trace, step_metrics(trace.times, trace.theta, target)


def simulate_profile_move(distance: float = 2.0, vmax: float = 1.5,
                          amax: float = 3.0, settle_time: float = 0.8,
                          dt: float = 0.001,
                          kp: float = 140.0, ki: float = 60.0, kd: float = 6.0,
                          use_feedforward: bool = True,
                          load_torque: float = 0.0,
                          params: DCMotorParams | None = None,
                          ) -> tuple[Trace, TrapezoidalProfile, float]:
    """Track a trapezoidal profile with PID + velocity feedforward.

    Returns (trace, profile, max_abs_tracking_error_during_move)."""
    params = params or DCMotorParams()
    profile = TrapezoidalProfile(distance, vmax, amax)
    motor = DCMotor(params)
    kff = velocity_feedforward_gain(params) if use_feedforward else 0.0
    pid = PIDController(kp, ki, kd, feedforward_gain=kff)
    duration = profile.duration + settle_time
    steps = int(round(duration / dt))
    trace = Trace()
    max_error = 0.0
    for k in range(steps + 1):
        t = k * dt
        ref = profile.position(t)
        ref_vel = profile.velocity(t)
        duty = pid.update(ref, motor.theta, dt, velocity_ref=ref_vel) \
            if k < steps else 0.0
        trace.times.append(t)
        trace.theta.append(motor.theta)
        trace.omega.append(motor.omega)
        trace.current.append(motor.current)
        trace.duty.append(duty)
        trace.reference.append(ref)
        if t <= profile.duration:
            max_error = max(max_error, abs(ref - motor.theta))
        if k < steps:
            motor.step_duty(duty, dt, load_torque)
    return trace, profile, max_error
