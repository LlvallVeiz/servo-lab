import math
import unittest

from servo_lab import Backlash, Encoder, apply_deadband, simulate_position_step


class TestEncoder(unittest.TestCase):
    def test_resolution(self):
        enc = Encoder(1024)
        self.assertAlmostEqual(enc.step, 2 * math.pi / 1024)
        self.assertAlmostEqual(enc.resolution_degrees, 360 / 1024)

    def test_quantisation_bounds(self):
        enc = Encoder(1024)
        for k in range(-200, 201):
            angle = k * 0.037  # arbitrary angles, both directions
            measured = enc.measure(angle)
            # Floor quantisation: error within one count, never above truth
            # by more than floating-point noise.
            self.assertLessEqual(measured, angle + 1e-12)
            self.assertLess(angle - measured, enc.step)
            # Rounded reading: within half a count.
            self.assertLessEqual(abs(enc.measure_rounded(angle) - angle),
                                 enc.step / 2 + 1e-12)

    def test_counts_per_revolution(self):
        enc = Encoder(360)
        self.assertEqual(enc.counts(0.0), 0)
        self.assertEqual(enc.counts(math.radians(359.9)), 359)
        self.assertEqual(enc.counts(2 * math.pi), 360)
        self.assertEqual(enc.counts(-math.radians(0.5)), -1)

    def test_coarse_encoder_still_settles_near_target(self):
        # 256 counts/rev -> step 0.0245 rad; loop must land within ~2 steps.
        enc = Encoder(256)
        trace, _ = simulate_position_step(target=1.0, duration=2.0,
                                          encoder_counts=256)
        self.assertAlmostEqual(trace.theta[-1], 1.0, delta=3 * enc.step)


class TestDeadband(unittest.TestCase):
    def test_inside_deadband_is_zero(self):
        self.assertEqual(apply_deadband(5.0, 8.0), 0.0)
        self.assertEqual(apply_deadband(-8.0, 8.0), 0.0)
        self.assertEqual(apply_deadband(0.0, 8.0), 0.0)

    def test_outside_deadband_rescaled(self):
        self.assertAlmostEqual(apply_deadband(100.0, 8.0), 100.0)
        self.assertAlmostEqual(apply_deadband(-100.0, 8.0), -100.0)
        self.assertAlmostEqual(apply_deadband(54.0, 8.0), 50.0)

    def test_deadband_loop_still_reaches_target(self):
        trace, _ = simulate_position_step(target=1.0, duration=3.0,
                                          deadband_percent=8.0)
        self.assertAlmostEqual(trace.theta[-1], 1.0, delta=0.05)


class TestBacklash(unittest.TestCase):
    def test_load_waits_inside_gap(self):
        bl = Backlash(width=0.04)          # half-gap 0.02
        self.assertEqual(bl.update(0.01), 0.0)    # inside gap: no motion
        self.assertAlmostEqual(bl.update(0.05), 0.03)  # contact, follows
        self.assertAlmostEqual(bl.update(0.04), 0.03)  # reversing: gap
        self.assertAlmostEqual(bl.update(0.0), 0.02)   # other flank
        self.assertAlmostEqual(bl.update(-0.05), -0.03)

    def test_zero_width_is_rigid(self):
        bl = Backlash(width=0.0)
        for angle in (0.1, -0.2, 0.7):
            self.assertAlmostEqual(bl.update(angle), angle)

    def test_output_never_leads_input_by_more_than_half_gap(self):
        bl = Backlash(width=0.1)
        for k in range(200):
            angle = math.sin(k * 0.1) * 0.5
            out = bl.update(angle)
            self.assertLessEqual(abs(angle - out), 0.05 + 1e-12)


if __name__ == "__main__":
    unittest.main()
