# servo-lab

A servo + DC-motor control toolkit built from scratch in pure Python
(standard library only, no dependencies). It models the plant, the
sensor, the non-linearities, and the controller, so a position loop can
be simulated and tuned end to end before touching hardware.

## What's inside

| Module | Contents |
|---|---|
| `servo_lab/motor.py` | DC-motor model (RK4, internally substepped for the stiff electrical pole), PWM duty ↔ average voltage, closed-form steady states |
| `servo_lab/encoder.py` | Incremental-encoder quantisation (counts/rev, floor + rounded readings) |
| `servo_lab/nonlinear.py` | Driver/static-friction deadband and gear backlash (lost motion) |
| `servo_lab/pid.py` | PID position controller: output saturation, derivative on measurement, conditional-integration anti-windup, velocity feedforward |
| `servo_lab/profile.py` | Trapezoidal / triangular point-to-point motion profiles |
| `servo_lab/metrics.py` | Step-response metrics: rise time (10–90 %), overshoot %, 2 % settling time, steady-state error |
| `servo_lab/simulate.py` | Open-loop step, PID position step, and profile-tracking simulations |
| `servo_lab/cli.py` | `simulate` / `profile` / `tune` / `demo` subcommands |

## The model

Electrical and mechanical equations (SI units):

```
V = R·i + L·di/dt + Ke·ω          (back-EMF = Ke·ω)
J·dω/dt = Kt·i − b·ω − τ_load
dθ/dt = ω
```

Default parameters describe the **output shaft** of a small 12 V geared
DC motor (gear ratio folded into Ke/Kt/J/b), representative
catalogue-order values, all overridable via `DCMotorParams`:

| Parameter | Value | Consequence |
|---|---|---|
| R (winding resistance) | 4.0 Ω | stall current 12/4 = 3.0 A |
| L (winding inductance) | 1.2 mH | electrical τ = L/R = 0.30 ms |
| Ke (back-EMF constant) | 0.35 V·s/rad | no-load speed ≈ 33 rad/s ≈ 315 rpm |
| Kt (torque constant) | 0.35 N·m/A | stall torque 1.05 N·m (Kt = Ke in SI) |
| J (reflected inertia) | 2.0×10⁻³ kg·m² | mechanical τ ≈ 63 ms |
| b (viscous friction) | 1.0×10⁻³ N·m·s/rad | |

Steady state (di/dt = dω/dt = 0) has the closed form used as ground
truth in the tests:

```
ω_ss = (Kt·V/R − τ_load) / (Kt·Ke/R + b)
```

**PWM:** a signed duty in [−100, 100] % maps to average voltage
`duty/100 × V_supply` (sign = H-bridge direction, saturated like a real
driver).

**Encoder:** N counts/rev quantises the measured angle onto the grid
k·2π/N; a floor counter's error is always within one count.

**PID + feedforward:** output is duty %, saturated to ±100. Holding a
reference speed ω_ref needs about `V = Ke·ω_ref + R·b·ω_ref/Kt`, so the
velocity feedforward gain is `kff = 100/V_supply · (Ke + R·b/Kt)`
% per rad/s; the PID then only corrects the residual.

**Profiles:** rest-to-rest moves accelerate at `amax` to `vmax`, cruise,
and decelerate (trapezoid); moves too short to reach `vmax` become
triangular with peak velocity `√(|D|·amax)`.

**Deadband / backlash:** commands inside the deadband produce no motion
(the rest of the range is rescaled so 100 % still means 100 %); backlash
is a play width between motor and load angle — the load only moves once
the half-gap is traversed.

Integration note: explicit RK4 is unstable for step sizes above
≈2.78·τ_elec ≈ 0.83 ms, so `DCMotor.step` substeps internally at
≤ τ_elec/3 while callers keep a 1 ms control period.

## Run it

```bash
python3 -m servo_lab demo                                  # everything
python3 -m servo_lab simulate --duty 50 --duration 1       # open loop
python3 -m servo_lab simulate --duty 100 --load 0.2        # with load torque
python3 -m servo_lab profile --distance 2 --vmax 1.5 --amax 3
python3 -m servo_lab profile --distance 0.3                # triangular move
python3 -m servo_lab tune                                  # Kp/Kd grid search
python3 -m unittest discover -s tests -v                   # 40 tests
```

Example output (`python3 -m servo_lab demo`, abridged):

```
== servo-lab demo ==
motor: 12 V geared DC, R=4.0 ohm, L=1.2 mH, Ke=Kt=0.35, J=0.002 kg.m^2, b=0.001 N.m.s/rad
stall: 3.0 A / 1.05 N.m; tau_elec=0.30 ms, tau_mech=63 ms

-- open loop, 50% duty, 1 s --
duty            : 50.0 %  (6.00 V average)
final speed     : 16.601 rad/s (158.5 rpm)
theory omega_ss : 16.601 rad/s
final current   : 0.047 A (theory 0.047 A)
angle turned    : 15.551 rad (891.0 deg)

-- PID position step to 1.0 rad (Kp=140 Ki=60 Kd=6) --
rise time       : 0.098 s
overshoot       : 2.48 %
settling (2%)   : 0.498 s
steady-state err: -0.01078 rad

-- trapezoidal move 2.0 rad, vmax=1.5, amax=3.0 --
move            : 2.000 rad, vmax=1.5 rad/s, amax=3.0 rad/s^2  (trapezoidal)
t_accel=0.500 s  t_cruise=0.833 s  duration=1.833 s
peak velocity   : 1.500 rad/s
closed loop     : final=2.0188 rad, max tracking error during move=0.0582 rad

-- gain grid search (top 5) --
best: Kp=200, Ki=60.0, Kd=9
```

## Tests

40 `unittest` tests cover: simulated steady-state speed vs the
closed-form ω_ss (no load, loaded, reversed), PWM saturation,
profile distance = ∫velocity for trapezoid/triangle/negative moves with
known peak velocities, PID step settling (including under load),
saturation + anti-windup, feedforward reducing tracking error, encoder
quantisation bounds, deadband/backlash behaviour, metrics on a known
series, and CLI smoke tests for every subcommand.

## Library use

```python
from servo_lab import simulate_position_step, TrapezoidalProfile

trace, metrics = simulate_position_step(target=1.0, encoder_counts=1024,
                                        deadband_percent=5.0,
                                        backlash_width=0.02)
print(metrics.settling_time, metrics.overshoot_percent)

profile = TrapezoidalProfile(distance=2.0, vmax=1.5, amax=3.0)
print(profile.duration, profile.peak_velocity, profile.position(0.5))
```
