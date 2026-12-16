"""Tests for pipeline.gbp_core: diagonal-loaded GBP reaches the same fixed point as plain synchronous GBP."""
import copy
import math
import unittest

import numpy as np

from pipeline import gbp_core as G


def loop_graph():
    """Four poses around a square: odometry with a small error, a loop closure, a gauge prior."""
    g = G.Graph()
    truth = [np.array([0, 0, 0.0]), np.array([1, 0, math.pi / 2]), np.array([1, 1, math.pi]), np.array([0, 1, -math.pi / 2])]
    for i, t in enumerate(truth):
        g.add_var(i, t + np.array([0.05 * i, -0.03 * i, 0.02 * i]))
    W = np.diag([1e4, 1e4, 1e4])
    for i in range(4):
        j = (i + 1) % 4
        z = np.array([1.0, 0.0, math.pi / 2]) + (np.array([0.01, 0.0, 0.0]) if i == 0 else 0)
        g.add(G.Between([i, j], z, W, kind="odometry"))
    g.add(G.Prior([0], truth[0], np.eye(3) * 1e6, kind="gauge"))
    return g


class Loading(unittest.TestCase):
    def test_loaded_gbp_matches_plain_gbp_fixed_point(self):
        plain, loaded = loop_graph(), loop_graph()
        a = plain.solve(max_iters=2000, damping=0.5, tol=1e-9, beta=0.0)
        b = loaded.solve(max_iters=2000, damping=0.5, tol=1e-9, beta=0.0, loading=0.2, outer_iters=500, outer_tol=1e-9)
        self.assertTrue(a["converged"]); self.assertTrue(b["converged"]); self.assertGreater(b["outer_iterations"], 1)
        for v in plain.mu:
            np.testing.assert_allclose(loaded.mu[v], plain.mu[v], atol=1e-6)

    def test_adaptive_loading_same_fixed_point_fewer_outer_rounds(self):
        plain, fixed, adapt = loop_graph(), loop_graph(), loop_graph()
        plain.solve(max_iters=2000, damping=0.5, tol=1e-9, beta=0.0)
        b = fixed.solve(max_iters=2000, damping=0.5, tol=1e-9, beta=0.0, loading=0.2, outer_iters=500, outer_tol=1e-9)
        c = adapt.solve(max_iters=2000, damping=0.5, tol=1e-9, beta=0.0, loading=0.2, outer_iters=500, outer_tol=1e-9,
                        loading_adapt=True)
        self.assertTrue(c["converged"]); self.assertLessEqual(c["outer_iterations"], b["outer_iterations"])
        self.assertLess(c["loading_final"], 0.2)
        for v in plain.mu:
            np.testing.assert_allclose(adapt.mu[v], plain.mu[v], atol=1e-6)

    def test_loading_priors_are_removed_after_solve(self):
        g = loop_graph(); n = len(g.factors)
        g.solve(max_iters=200, tol=1e-6, loading=0.1, outer_iters=20)
        self.assertEqual(len(g.factors), n)
        self.assertFalse(any(f.kind == "loading" for f in g.factors))
        self.assertEqual(sum(len(v) for v in g.adj.values()), sum(len(f.vars) for f in g.factors))


class RobotHeading(unittest.TestCase):
    def test_face_normal_is_shifted_into_both_keyframe_frames(self):
        observed = 0.3
        anchor_motion = 0.2
        floating_motion = -0.1
        measured = G.face_yaw_in_keyframes(observed, anchor_motion, floating_motion)
        self.assertAlmostEqual(measured, 0.6, places=12)

    def test_quarter_turn_ambiguity_resolves_to_nearest_hypothesis(self):
        expected = math.radians(32)
        observed_normal = expected + math.pi / 2
        yaw, margin = G.resolve_quarter_turn_yaw(observed_normal, expected + math.radians(4), math.radians(15))
        self.assertAlmostEqual(G.wrap(yaw - expected), 0.0, places=12)
        self.assertGreater(margin, math.radians(15))

    def test_quarter_turn_ambiguity_rejects_near_tie(self):
        observed_normal = math.radians(45)
        yaw, margin = G.resolve_quarter_turn_yaw(observed_normal, 0.0, math.radians(15))
        self.assertIsNone(yaw)
        self.assertAlmostEqual(margin, 0.0, places=12)

    def test_yaw_between_jacobian_and_wrapped_residual(self):
        factor = G.YawBetween(["a", "b"], [-math.pi + 0.02], np.eye(1))
        x = np.array([1.0, 2.0, math.pi - 0.01, 3.0, 4.0, 0.0])
        np.testing.assert_allclose(factor.residual(x), [0.01], atol=1e-12)
        expected = np.array([[0, 0, -1, 0, 0, 1]], dtype=float)
        np.testing.assert_allclose(factor.jac(x), expected)

    def test_heading_factor_corrects_pose_toward_resolved_face(self):
        g = G.Graph()
        g.add_var("a", [0.0, 0.0, 0.0])
        g.add_var("b", [1.0, 0.0, 0.4])
        g.add(G.Prior(["a"], [0.0, 0.0, 0.0], np.eye(3) * 1e9))
        g.add(G.Prior(["b"], [1.0, 0.0, 0.4], np.eye(3) * 1e-6))
        yaw, _ = G.resolve_quarter_turn_yaw(0.2 + math.pi / 2, 0.4, math.radians(15))
        g.add(G.YawBetween(["a", "b"], [yaw], np.eye(1) * 1e4))
        result = g.solve(max_iters=1000, tol=1e-9, beta=0.0)
        self.assertTrue(result["converged"])
        self.assertAlmostEqual(g.mu["b"][2], 0.2, places=6)


if __name__ == "__main__":
    unittest.main()
