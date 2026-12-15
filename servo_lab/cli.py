"""Command line: python3 -m servo_lab {simulate,profile,tune,demo}"""
from __future__ import annotations

import argparse
import math

from .motor import DCMotorParams, duty_to_voltage
from .profile import TrapezoidalProfile
from .simulate import (simulate_open_loop, simulate_position_step,
                       simulate_profile_move)


def _cmd_simulate(args) -> int:
    params = DCMotorParams()
    voltage = duty_to_voltage(args.duty, params.supply_voltage)
    trace = simulate_open_loop(args.duty, args.duration,
                               load_torque=args.load, params=params)
    theory = params.steady_state_speed(voltage, args.load)
    print(f"duty            : {args.duty:.1f} %  ({voltage:.2f} V average)")
    print(f"load torque     : {args.load:.3f} N.m")
    print(f"final speed     : {trace.omega[-1]:.3f} rad/s "
          f"({trace.omega[-1] * 60 / (2 * math.pi):.1f} rpm)")
    print(f"theory omega_ss : {theory:.3f} rad/s")
    print(f"final current   : {trace.current[-1]:.3f} A "
          f"(theory {params.steady_state_current(voltage, args.load):.3f} A)")
    print(f"angle turned    : {trace.theta[-1]:.3f} rad "
          f"({math.degrees(trace.theta[-1]):.1f} deg)")
    return 0


def _cmd_profile(args) -> int:
    profile = TrapezoidalProfile(args.distance, args.vmax, args.amax)
    kind = "triangular" if profile.is_triangular else "trapezoidal"
    print(f"move            : {args.distance:.3f} rad, vmax={args.vmax} rad/s, "
          f"amax={args.amax} rad/s^2  ({kind})")
    print(f"t_accel={profile.t_accel:.3f} s  t_cruise={profile.t_cruise:.3f} s  "
          f"duration={profile.duration:.3f} s")
    print(f"peak velocity   : {profile.peak_velocity:.3f} rad/s")
    for t, pos, vel in profile.sample(max(profile.duration / 8, 1e-9)):
        print(f"  t={t:6.3f} s  pos={pos:8.4f} rad  vel={vel:7.3f} rad/s")
    trace, _, max_err = simulate_profile_move(
        args.distance, args.vmax, args.amax)
    print(f"closed loop     : final={trace.theta[-1]:.4f} rad, "
          f"max tracking error during move={max_err:.4f} rad")
    return 0


def _cmd_tune(args) -> int:
    """Small deterministic grid search over Kp/Kd for a 1 rad step.

    Cost = settling time + 0.02 * overshoot% + 10 * |steady-state error|;
    unsettled responses are penalised heavily.  Ki is fixed.
    """
    results = []
    for kp in (30.0, 60.0, 90.0, 140.0, 200.0):
        for kd in (0.0, 2.0, 4.0, 6.0, 9.0):
            _, m = simulate_position_step(
                target=args.target, duration=2.0,
                kp=kp, ki=args.ki, kd=kd)
            settle = m.settling_time if m.settling_time is not None else 10.0
            cost = (settle + 0.02 * m.overshoot_percent
                    + 10.0 * abs(m.steady_state_error))
            results.append((cost, kp, kd, m))
    results.sort(key=lambda r: r[0])
    print(f"grid search: target={args.target} rad, Ki={args.ki} (fixed)")
    print(f"{'Kp':>7} {'Kd':>5} {'settle s':>9} {'overshoot %':>12} "
          f"{'ss err rad':>11} {'cost':>7}")
    for cost, kp, kd, m in results[:5]:
        settle = f"{m.settling_time:.3f}" if m.settling_time else "  never"
        print(f"{kp:7.0f} {kd:5.0f} {settle:>9} {m.overshoot_percent:12.2f} "
              f"{m.steady_state_error:11.5f} {cost:7.3f}")
    best = results[0]
    print(f"best: Kp={best[1]:.0f}, Ki={args.ki}, Kd={best[2]:.0f}")
    return 0


def _cmd_demo(_args) -> int:
    params = DCMotorParams()
    print("== servo-lab demo ==")
    print(f"motor: 12 V geared DC, R={params.resistance} ohm, "
          f"L={params.inductance * 1e3:.1f} mH, Ke=Kt={params.ke}, "
          f"J={params.inertia} kg.m^2, b={params.viscous} N.m.s/rad")
    print(f"stall: {params.stall_current:.1f} A / {params.stall_torque:.2f} N.m; "
          f"tau_elec={params.electrical_time_constant * 1e3:.2f} ms, "
          f"tau_mech={params.mechanical_time_constant * 1e3:.0f} ms")
    print("\n-- open loop, 50% duty, 1 s --")
    _cmd_simulate(argparse.Namespace(duty=50.0, duration=1.0, load=0.0))
    print("\n-- PID position step to 1.0 rad (Kp=140 Ki=60 Kd=6) --")
    _, m = simulate_position_step()
    print(f"rise time       : {m.rise_time:.3f} s")
    print(f"overshoot       : {m.overshoot_percent:.2f} %")
    print(f"settling (2%)   : {m.settling_time:.3f} s")
    print(f"steady-state err: {m.steady_state_error:.5f} rad")
    print("\n-- trapezoidal move 2.0 rad, vmax=1.5, amax=3.0 --")
    _cmd_profile(argparse.Namespace(distance=2.0, vmax=1.5, amax=3.0))
    print("\n-- gain grid search (top 5) --")
    _cmd_tune(argparse.Namespace(target=1.0, ki=60.0))
    return 0


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(
        prog="servo_lab",
        description="Servo + DC-motor control toolkit (simulation).")
    sub = parser.add_subparsers(dest="command", required=True)

    p = sub.add_parser("simulate", help="open-loop duty step")
    p.add_argument("--duty", type=float, default=50.0, help="%% in [-100,100]")
    p.add_argument("--duration", type=float, default=1.0)
    p.add_argument("--load", type=float, default=0.0, help="load torque N.m")
    p.set_defaults(func=_cmd_simulate)

    p = sub.add_parser("profile", help="trapezoidal move + tracking")
    p.add_argument("--distance", type=float, default=2.0)
    p.add_argument("--vmax", type=float, default=1.5)
    p.add_argument("--amax", type=float, default=3.0)
    p.set_defaults(func=_cmd_profile)

    p = sub.add_parser("tune", help="Kp/Kd grid search for a position step")
    p.add_argument("--target", type=float, default=1.0)
    p.add_argument("--ki", type=float, default=60.0)
    p.set_defaults(func=_cmd_tune)

    p = sub.add_parser("demo", help="run everything with defaults")
    p.set_defaults(func=_cmd_demo)

    args = parser.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    raise SystemExit(main())
