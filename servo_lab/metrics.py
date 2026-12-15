"""Step-response metrics from a recorded time series."""
from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class StepMetrics:
    rise_time: float | None        # 10% -> 90% of the step [s]
    overshoot_percent: float       # % beyond target (0 if none)
    settling_time: float | None    # last exit from the +/-2% band [s]
    steady_state_error: float      # target - mean of last 10% of samples
    peak: float                    # extreme value reached in step direction
    final_value: float             # mean of last 10% of samples


def step_metrics(times, values, target: float,
                 initial: float = 0.0) -> StepMetrics:
    if len(times) != len(values) or len(times) < 2:
        raise ValueError("times/values must have equal length >= 2")
    step = target - initial
    if step == 0:
        raise ValueError("target must differ from initial")
    direction = 1.0 if step > 0 else -1.0
    # Normalised progress: 0 at initial, 1 at target.
    progress = [(v - initial) / step for v in values]

    def first_crossing(level: float):
        for t, p in zip(times, progress):
            if p >= level:
                return t
        return None

    t10, t90 = first_crossing(0.1), first_crossing(0.9)
    rise = (t90 - t10) if (t10 is not None and t90 is not None) else None

    peak_progress = max(progress)
    overshoot = max(0.0, (peak_progress - 1.0) * 100.0)
    peak = initial + peak_progress * step

    band = 0.02  # +/-2% of step size, in normalised units
    settling = None
    for t, p in zip(times, progress):
        if abs(p - 1.0) > band:
            settling = t  # last time outside the band
    # Settling time is when it enters for good: the sample after the
    # last excursion.  If it never leaves after t=0-ish, report that.
    if settling is not None:
        idx = list(times).index(settling)
        settling = times[idx + 1] if idx + 1 < len(times) else None
        if abs(progress[-1] - 1.0) > band:
            settling = None  # never settled within the record

    tail = values[max(1, int(len(values) * 0.9)):]
    final = sum(tail) / len(tail)
    return StepMetrics(
        rise_time=rise,
        overshoot_percent=overshoot,
        settling_time=settling,
        steady_state_error=target - final,
        peak=peak,
        final_value=final,
    )
