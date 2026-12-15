import math
import unittest

from servo_lab import (DCMotor, DCMotorParams, duty_to_voltage,
                       simulate_open_loop, voltage_to_duty)


class TestMotorTheory(unittest.TestCase):
    def setUp(self):
        self.p = DCMotorParams()

    def test_steady_state_formula(self):
        # omega_ss = (Kt*V/R - tau) / (Kt*Ke/R + b), computed by hand here.
        for voltage, tau in [(12.0, 0.0), (6.0, 0.0), (12.0, 0.2), (-6.0, 0.0)]:
            expected = ((0.35 * voltage / 4.0 - tau)
                        / (0.35 * 0.35 / 4.0 + 0.001))
            self.assertAlmostEqual(
                self.p.steady_state_speed(voltage, tau), expected, places=12)

    def test_simulated_speed_matches_theory_no_load(self):
        trace = simulate_open_loop(duty_percent=50.0, duration=1.0)
        theory = self.p.steady_state_speed(6.0)
        self.assertAlmostEqual(trace.omega[-1], theory, delta=0.01 * theory)

    def test_simulated_speed_matches_theory_with_load(self):
        trace = simulate_open_loop(duty_percent=100.0, duration=1.0,
                                   load_torque=0.2)
        theory = self.p.steady_state_speed(12.0, 0.2)
        self.assertAlmostEqual(trace.omega[-1], theory, delta=0.01 * theory)
        self.assertAlmostEqual(
            trace.current[-1],
            self.p.steady_state_current(12.0, 0.2), delta=0.01)

    def test_reverse_duty_reverses_speed(self):
        trace = simulate_open_loop(duty_percent=-50.0, duration=1.0)
        self.assertLess(trace.omega[-1], 0)
        self.assertAlmostEqual(trace.omega[-1],
                               self.p.steady_state_speed(-6.0), delta=0.2)

    def test_stall_and_time_constants(self):
        self.assertAlmostEqual(self.p.stall_current, 3.0)
        self.assertAlmostEqual(self.p.stall_torque, 1.05)
        self.assertAlmostEqual(self.p.electrical_time_constant, 0.0003)
        self.assertAlmostEqual(self.p.mechanical_time_constant,
                               0.002 / (0.35 * 0.35 / 4.0 + 0.001), places=12)

    def test_voltage_for_speed_inverts_steady_state(self):
        for omega in (0.0, 5.0, 16.6, 30.0):
            v = self.p.voltage_for_speed(omega, load_torque=0.1)
            self.assertAlmostEqual(
                self.p.steady_state_speed(v, 0.1), omega, places=9)

    def test_pwm_duty_voltage_round_trip_and_saturation(self):
        self.assertEqual(duty_to_voltage(50.0, 12.0), 6.0)
        self.assertEqual(duty_to_voltage(-100.0, 12.0), -12.0)
        self.assertEqual(duty_to_voltage(250.0, 12.0), 12.0)   # saturated
        self.assertEqual(voltage_to_duty(6.0, 12.0), 50.0)
        self.assertEqual(voltage_to_duty(-99.0, 12.0), -100.0)

    def test_motor_integrates_angle(self):
        motor = DCMotor()
        for _ in range(1000):
            motor.step(6.0, 0.001)
        self.assertAlmostEqual(motor.time, 1.0, places=9)
        self.assertGreater(motor.theta, 10.0)
        self.assertAlmostEqual(motor.rpm,
                               motor.omega * 60 / (2 * math.pi), places=9)

    def test_invalid_params_rejected(self):
        with self.assertRaises(ValueError):
            DCMotorParams(resistance=0.0)
        with self.assertRaises(ValueError):
            DCMotor().step(6.0, 0.0)


if __name__ == "__main__":
    unittest.main()
