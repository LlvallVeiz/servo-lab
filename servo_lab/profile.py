"""Trapezoidal (and triangular) point-to-point motion profiles.

Given a signed distance D, a velocity limit vmax and an acceleration
limit amax, the fastest rest-to-rest move is:

  * accelerate at amax to vmax, cruise, decelerate at amax
    (trapezoid), or
  * if the move is too short to reach vmax, accelerate then immediately
    decelerate (triangle) with peak velocity sqrt(|D| * amax).

Distances: each ramp covers 0.5*amax*t_acc^2; cruise covers the rest.
"""
from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class TrapezoidalProfile:
    distance: float   # signed [rad]
    vmax: float       # rad/s, > 0
    amax: float       # rad/s^2, > 0

    def __post_init__(self) -> None:
        if self.vmax <= 0 or self.amax <= 0:
            raise ValueError("vmax and amax must be positive")

    # -- shape ----------------------------------------------------------
    @property
    def _sign(self) -> float:
        return 1.0 if self.distance >= 0 else -1.0

    @property
    def is_triangular(self) -> bool:
        """True when the move is too short to reach vmax."""
        ramp_distance = self.vmax ** 2 / self.amax  # accel + decel distance
        return abs(self.distance) < ramp_distance

    @property
    def t_accel(self) -> float:
        if self.is_triangular:
            return math.sqrt(abs(self.distance) / self.amax)
        return self.vmax / self.amax

    @property
    def peak_velocity(self) -> float:
        """Signed peak velocity [rad/s]."""
        return self._sign * self.amax * self.t_accel

    @property
    def t_cruise(self) -> float:
        if self.is_triangular:
            return 0.0
        ramp_distance = self.vmax ** 2 / self.amax
        return (abs(self.distance) - ramp_distance) / self.vmax

    @property
    def duration(self) -> float:
        return 2.0 * self.t_accel + self.t_cruise

    # -- evaluation -----------------------------------------------------
    def position(self, t: float) -> float:
        """Signed position offset from the start at time t [rad]."""
        if t <= 0:
            return 0.0
        if t >= self.duration:
            return self.distance
        a, ta, tc = self.amax, self.t_accel, self.t_cruise
        if t < ta:                                   # accelerating
            s = 0.5 * a * t * t
        elif t < ta + tc:                            # cruising
            s = 0.5 * a * ta * ta + a * ta * (t - ta)
        else:                                        # decelerating
            td = t - ta - tc
            s = (0.5 * a * ta * ta + a * ta * tc
                 + a * ta * td - 0.5 * a * td * td)
        return self._sign * s

    def velocity(self, t: float) -> float:
        if t <= 0 or t >= self.duration:
            return 0.0
        ta, tc = self.t_accel, self.t_cruise
        if t < ta:
            v = self.amax * t
        elif t < ta + tc:
            v = self.amax * ta
        else:
            v = self.amax * (self.duration - t)
        return self._sign * v

    def acceleration(self, t: float) -> float:
        if t <= 0 or t >= self.duration:
            return 0.0
        if t < self.t_accel:
            return self._sign * self.amax
        if t < self.t_accel + self.t_cruise:
            return 0.0
        return -self._sign * self.amax

    def sample(self, dt: float) -> list[tuple[float, float, float]]:
        """(t, position, velocity) samples including both endpoints."""
        if dt <= 0:
            raise ValueError("dt must be positive")
        n = max(1, math.ceil(self.duration / dt))
        rows = []
        for k in range(n + 1):
            t = min(k * dt, self.duration)
            rows.append((t, self.position(t), self.velocity(t)))
        return rows
