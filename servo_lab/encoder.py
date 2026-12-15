"""Incremental-encoder quantisation.

A quadrature encoder with N counts/rev can only report angles on the
grid k * (2*pi/N).  A counter that increments at each edge reports the
floor of the true angle on that grid, so the measurement error lies in
[0, step) for positive rotation (and (-step, 0] for negative) -- it is
always within one count of the truth.
"""
from __future__ import annotations

import math


class Encoder:
    def __init__(self, counts_per_rev: int = 1024) -> None:
        if counts_per_rev <= 0:
            raise ValueError("counts_per_rev must be positive")
        self.counts_per_rev = int(counts_per_rev)

    @property
    def step(self) -> float:
        """Angular size of one count [rad]."""
        return 2.0 * math.pi / self.counts_per_rev

    @property
    def resolution_degrees(self) -> float:
        return 360.0 / self.counts_per_rev

    def counts(self, angle: float) -> int:
        """Counter value for a true shaft angle [rad] (floor on the grid)."""
        return math.floor(angle / self.step)

    def measure(self, angle: float) -> float:
        """Quantised angle the controller would see [rad]."""
        return self.counts(angle) * self.step

    def measure_rounded(self, angle: float) -> float:
        """Nearest-count reading; error bounded by half a step."""
        return round(angle / self.step) * self.step
