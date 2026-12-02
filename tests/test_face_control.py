# -*- coding: utf-8 -*-
"""Controller tests runnable without a ROS installation."""
import ast
import os
import unittest


ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SOURCE = os.path.join(ROOT, 'src', 'arrest', 'scripts', 'face_rec.py')
with open(SOURCE, 'rb') as stream:
    tree = ast.parse(stream.read(), filename=SOURCE)
functions = [node for node in tree.body
             if isinstance(node, (ast.FunctionDef, ast.ClassDef))
             and node.name in ('clamp', 'AngularPD', 'control_law')]
namespace = {}
exec(compile(ast.Module(body=functions, type_ignores=[]), SOURCE, 'exec'), namespace)
AngularPD = namespace['AngularPD']
control_law = namespace['control_law']


class ControlTest(unittest.TestCase):
    def setUp(self):
        self.cfg = dict(dead_zone=0.06, angular_gain=1.8, angular_kd=0.03,
                        derivative_tau=0.15, max_angular=0.4, max_linear=0.1,
                        reverse_speed=0.06, far_ratio=0.12, near_ratio=0.34,
                        turn_only_err=0.55)
        self.pd = AngularPD(self.cfg)

    def test_first_sample_and_derivative_damping(self):
        self.assertAlmostEqual(self.pd.update(0.3, 1.0), -0.216)
        # Error moving toward zero should reduce the commanded turn.
        damped = self.pd.update(0.2, 1.1)
        self.assertGreater(damped, -0.144)
        self.assertLess(damped, 0.0)

    def test_disabled_derivative_matches_original_proportional(self):
        self.cfg['angular_kd'] = 0
        for i, err in enumerate([0.1, 0.2, -0.9, 0.01]):
            actual = self.pd.update(err, float(i) / 10)
            expected = 0 if abs(err) <= 0.06 else max(-0.4, min(0.4, -0.72 * err))
            self.assertAlmostEqual(actual, expected)

    def test_deadzone_reset_and_stale_time(self):
        self.pd.update(0.4, 1.0)
        self.assertEqual(self.pd.update(0.0, 1.1), 0)
        self.assertAlmostEqual(self.pd.update(-0.2, 1.2), 0.144)
        self.assertAlmostEqual(self.pd.update(0.2, 3.0), -0.144)
        self.assertAlmostEqual(self.pd.update(-0.2, 2.0), 0.144)

    def test_reset_on_loss_and_velocity_bounds(self):
        self.pd.update(0.4, 1.0)
        self.pd.reset()
        self.assertAlmostEqual(self.pd.update(-0.2, 1.05), 0.144)
        self.assertEqual(self.pd.update(5.0, 1.06), -0.4)
        for area, err, expected_linear in [(0.06, 0.1, 0.05), (0.5, 0.1, -0.048),
                                           (0.2, 0.1, 0), (0.01, 0.8, 0)]:
            v, w = control_law(area, err, self.cfg, self.pd, 4.0)
            self.assertAlmostEqual(v, expected_linear)
            self.assertLessEqual(abs(w), 0.4)


if __name__ == '__main__':
    unittest.main()
