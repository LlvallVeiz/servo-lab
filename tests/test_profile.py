import math
import unittest

from servo_lab import TrapezoidalProfile


def integrate_velocity(profile, dt=0.0005):
    """Trapezoidal-rule integral of velocity = distance travelled."""
    n = int(profile.duration / dt)
    total = 0.0
    prev = profile.velocity(0.0)
    for k in range(1, n + 1):
        v = profile.velocity(k * dt)
        total += 0.5 * (prev + v) * dt
        prev = v
    return total


class TestTrapezoidalProfile(unittest.TestCase):
    def test_trapezoid_known_case(self):
        # D=2, vmax=1.5, amax=3: t_acc=0.5, ramps cover 0.75, cruise
        # covers 1.25 at 1.5 -> t_cruise=0.8333, duration=1.8333.
        p = TrapezoidalProfile(2.0, vmax=1.5, amax=3.0)
        self.assertFalse(p.is_triangular)
        self.assertAlmostEqual(p.t_accel, 0.5)
        self.assertAlmostEqual(p.t_cruise, 1.25 / 1.5)
        self.assertAlmostEqual(p.duration, 1.0 + 1.25 / 1.5)
        self.assertAlmostEqual(p.peak_velocity, 1.5)

    def test_triangular_known_case(self):
        # D=0.3, amax=3: t_acc=sqrt(0.3/3)=sqrt(0.1), v_peak=3*t_acc.
        p = TrapezoidalProfile(0.3, vmax=1.5, amax=3.0)
        self.assertTrue(p.is_triangular)
        self.assertAlmostEqual(p.t_accel, math.sqrt(0.1))
        self.assertAlmostEqual(p.peak_velocity, 3.0 * math.sqrt(0.1))
        self.assertLess(p.peak_velocity, 1.5)
        self.assertEqual(p.t_cruise, 0.0)
        self.assertAlmostEqual(p.duration, 2 * math.sqrt(0.1))

    def test_velocity_integrates_to_distance(self):
        for distance, vmax, amax in [(2.0, 1.5, 3.0), (0.3, 1.5, 3.0),
                                     (-1.2, 2.0, 4.0), (5.0, 1.0, 0.5)]:
            p = TrapezoidalProfile(distance, vmax, amax)
            self.assertAlmostEqual(integrate_velocity(p), distance,
                                   delta=1e-3)
            self.assertAlmostEqual(p.position(p.duration), distance)
            self.assertAlmostEqual(p.position(0.0), 0.0)

    def test_position_monotonic_and_velocity_bounded(self):
        p = TrapezoidalProfile(-2.0, vmax=1.5, amax=3.0)
        rows = p.sample(0.01)
        positions = [r[1] for r in rows]
        self.assertTrue(all(b <= a + 1e-12
                            for a, b in zip(positions, positions[1:])))
        self.assertTrue(all(abs(r[2]) <= 1.5 + 1e-12 for r in rows))
        self.assertAlmostEqual(p.peak_velocity, -1.5)

    def test_midpoint_of_symmetric_move(self):
        p = TrapezoidalProfile(2.0, vmax=1.5, amax=3.0)
        self.assertAlmostEqual(p.position(p.duration / 2), 1.0, places=9)

    def test_zero_distance(self):
        p = TrapezoidalProfile(0.0, vmax=1.5, amax=3.0)
        self.assertEqual(p.duration, 0.0)
        self.assertEqual(p.position(1.0), 0.0)
        self.assertEqual(p.velocity(0.5), 0.0)

    def test_invalid_limits_rejected(self):
        with self.assertRaises(ValueError):
            TrapezoidalProfile(1.0, vmax=0.0, amax=3.0)
        with self.assertRaises(ValueError):
            TrapezoidalProfile(1.0, vmax=1.5, amax=-1.0)


if __name__ == "__main__":
    unittest.main()
