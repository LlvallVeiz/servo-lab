import contextlib
import io
import unittest

from servo_lab.cli import main


def run(argv):
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        code = main(argv)
    return code, buf.getvalue()


class TestCLI(unittest.TestCase):
    def test_simulate(self):
        code, out = run(["simulate", "--duty", "50"])
        self.assertEqual(code, 0)
        self.assertIn("theory omega_ss", out)
        self.assertIn("16.601", out)

    def test_profile(self):
        code, out = run(["profile", "--distance", "2", "--vmax", "1.5",
                         "--amax", "3"])
        self.assertEqual(code, 0)
        self.assertIn("trapezoidal", out)
        self.assertIn("peak velocity", out)

    def test_profile_triangular(self):
        code, out = run(["profile", "--distance", "0.3"])
        self.assertEqual(code, 0)
        self.assertIn("triangular", out)

    def test_tune(self):
        code, out = run(["tune"])
        self.assertEqual(code, 0)
        self.assertIn("best: Kp=", out)


if __name__ == "__main__":
    unittest.main()
