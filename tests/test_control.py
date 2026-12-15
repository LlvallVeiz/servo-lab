import unittest

from servo_lab import (DCMotorParams, PIDController, simulate_position_step,
                       simulate_profile_move, step_metrics,
                       velocity_feedforward_gain)


class TestPIDStep(unittest.TestCase):
    def test_position_step_settles(self):
        trace, m = simulate_position_step(target=1.0, duration=2.0)
        self.assertIsNotNone(m.settling_time)
        self.assertLess(m.settling_time, 1.0)
        self.assertLess(m.overshoot_percent, 10.0)
        self.assertAlmostEqual(trace.theta[-1], 1.0, delta=0.02)
        self.assertLess(abs(m.steady_state_error), 0.02)

    def test_negative_step_settles(self):
        trace, m = simulate_position_step(target=-0.8, duration=2.0)
        self.assertAlmostEqual(trace.theta[-1], -0.8, delta=0.02)
        self.assertIsNotNone(m.settling_time)

    def test_step_under_load_still_settles(self):
        # Integral action must cancel a constant load torque.
        trace, _ = simulate_position_step(target=1.0, duration=3.0,
                                          load_torque=0.15)
        self.assertAlmostEqual(trace.theta[-1], 1.0, delta=0.03)

    def test_output_saturation(self):
        pid = PIDController(kp=1000.0, ki=0.0, kd=0.0, output_limit=100.0)
        self.assertEqual(pid.update(10.0, 0.0, 0.001), 100.0)
        self.assertEqual(pid.update(-10.0, 0.0, 0.001), -100.0)

    def test_anti_windup_freezes_integral_in_saturation(self):
        pid = PIDController(kp=1000.0, ki=50.0, kd=0.0)
        for _ in range(100):
            pid.update(10.0, 0.0, 0.001)   # deeply saturated, error > 0
        self.assertEqual(pid.integral, 0.0)

    def test_feedforward_gain_matches_voltage_for_speed(self):
        params = DCMotorParams()
        kff = velocity_feedforward_gain(params)
        for omega in (1.0, 1.5, 10.0):
            duty = kff * omega
            voltage = duty / 100.0 * params.supply_voltage
            self.assertAlmostEqual(voltage,
                                   params.voltage_for_speed(omega), places=9)

    def test_feedforward_reduces_tracking_error(self):
        _, _, err_ff = simulate_profile_move(use_feedforward=True)
        _, _, err_no = simulate_profile_move(use_feedforward=False)
        self.assertLess(err_ff, err_no)

    def test_profile_move_reaches_target(self):
        trace, profile, max_err = simulate_profile_move(distance=2.0)
        self.assertAlmostEqual(trace.theta[-1], 2.0, delta=0.03)
        self.assertLess(max_err, 0.15)


class TestMetrics(unittest.TestCase):
    def test_metrics_on_known_series(self):
        # Ramp 0 -> 1.1 (peak) -> settle at 1.0.
        times = [i * 0.1 for i in range(21)]
        values = [min(0.2 * i, 1.1) if i <= 6 else 1.0 for i in range(21)]
        m = step_metrics(times, values, target=1.0)
        self.assertAlmostEqual(m.overshoot_percent, 10.0, places=6)
        self.assertAlmostEqual(m.peak, 1.1)
        self.assertAlmostEqual(m.final_value, 1.0)
        self.assertAlmostEqual(m.steady_state_error, 0.0)
        self.assertIsNotNone(m.rise_time)
        self.assertIsNotNone(m.settling_time)

    def test_unsettled_series_reports_none(self):
        times = [i * 0.1 for i in range(11)]
        values = [0.05 * i for i in range(11)]  # only reaches 0.5
        m = step_metrics(times, values, target=1.0)
        self.assertIsNone(m.settling_time)
        self.assertIsNone(m.rise_time)


if __name__ == "__main__":
    unittest.main()
