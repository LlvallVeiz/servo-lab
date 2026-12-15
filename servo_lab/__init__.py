"""servo-lab: servo + DC-motor control toolkit (pure stdlib simulation)."""
from .encoder import Encoder
from .metrics import StepMetrics, step_metrics
from .motor import DCMotor, DCMotorParams, duty_to_voltage, voltage_to_duty
from .nonlinear import Backlash, apply_deadband
from .pid import PIDController, velocity_feedforward_gain
from .profile import TrapezoidalProfile
from .simulate import (Trace, simulate_open_loop, simulate_position_step,
                       simulate_profile_move)

__version__ = "0.1.0"
__all__ = [
    "Backlash", "DCMotor", "DCMotorParams", "Encoder", "PIDController",
    "StepMetrics", "Trace", "TrapezoidalProfile", "apply_deadband",
    "duty_to_voltage", "simulate_open_loop", "simulate_position_step",
    "simulate_profile_move", "step_metrics", "velocity_feedforward_gain",
    "voltage_to_duty",
]
