"""Two classic servo non-linearities: deadband and backlash."""
from __future__ import annotations


def apply_deadband(duty_percent: float, deadband_percent: float) -> float:
    """Static-friction / driver deadband on a signed duty command.

    Commands with |duty| <= deadband produce no motion (0).  Above the
    deadband the remaining range is rescaled so 100 % still maps to
    100 %:  out = sign * (|duty| - db) / (100 - db) * 100.
    """
    if not 0.0 <= deadband_percent < 100.0:
        raise ValueError("deadband_percent must be in [0, 100)")
    magnitude = abs(duty_percent)
    if magnitude <= deadband_percent:
        return 0.0
    scaled = (magnitude - deadband_percent) / (100.0 - deadband_percent) * 100.0
    return scaled if duty_percent > 0 else -scaled


class Backlash:
    """Gear backlash (play) between motor angle and load angle.

    ``width`` is the total lost motion [rad]; the load only moves once
    the motor has traversed the half-gap on either side.  While the
    motor is inside the gap the load angle is unchanged -- which is why
    backlash causes limit cycles in tightly tuned position loops.
    """

    def __init__(self, width: float = 0.02) -> None:
        if width < 0:
            raise ValueError("width must be >= 0")
        self.width = width
        self.output = 0.0

    @property
    def half_gap(self) -> float:
        return self.width / 2.0

    def reset(self, output: float = 0.0) -> None:
        self.output = output

    def update(self, input_angle: float) -> float:
        if input_angle > self.output + self.half_gap:
            self.output = input_angle - self.half_gap
        elif input_angle < self.output - self.half_gap:
            self.output = input_angle + self.half_gap
        # else: inside the gap, load does not move
        return self.output
