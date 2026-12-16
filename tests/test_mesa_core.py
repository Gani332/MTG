"""MESA (pipeline.mesa_core) reaches the centralised solution of the same robust pose graph."""
import math
import unittest

import numpy as np

from pipeline import admm_core as A, gbp_core as G, mesa_core as M
from test_admm_core import centralised, se2_align, two_robot_graph


def three_robot_graph():
    """two_robot_graph plus robot c on a third track, linked to b by two relative poses and to the shared landmark,
    so the landmark is held by three robots and the edges a-b, b-c, a-c all exist."""
    g, truth = two_robot_graph()
    rng = np.random.default_rng(1)
    for k in range(8):
        truth[("c", k)] = np.array([0.3 * k, 2.0, 0.15 * k])
    rel = lambda i, j: np.array([*(G.rot(truth[i][2]).T @ (truth[j][:2] - truth[i][:2])), G.wrap(truth[j][2] - truth[i][2])])
    off = np.array([-0.5, 0.3, math.radians(-20)])
    for k in range(8):
        p = truth[("c", k)]; g.add_var(("c", k), np.array([*(p[:2] + off[:2]), p[2] + off[2]]))
    for k in range(7):
        g.add(G.Between([("c", k), ("c", k + 1)], rel(("c", k), ("c", k + 1)) + rng.normal(0, [0.01, 0.01, 0.005]),
                        np.diag([1e4, 1e4, 4e4]), robust_k=3.0, kind="odometry"))
    for kc, kb in ((1, 1), (6, 5)):
        g.add(G.Between([("c", kc), ("b", kb)], rel(("c", kc), ("b", kb)) + rng.normal(0, [0.02, 0.02, 0.01]),
                        np.diag([2500, 2500, 1e4]), robust_k=3.0, kind="lidar"))
    g.add(G.Between([("c", 6), ("L", 7)], rel(("c", 6), ("L", 7)), np.diag([1e3, 1e3, 100]), robust_k=3.0, kind="landmark"))
    for k in range(8):
        g.add(G.Prior([("c", k)], g.mu[("c", k)], np.eye(3) * 1e-6, kind="weak"))
    return g, truth


class SE2(unittest.TestCase):
    def test_log_exp_round_trip(self):
        rng = np.random.default_rng(0)
        for _ in range(200):
            T = np.array([*rng.normal(0, 2, 2), rng.uniform(-math.pi, math.pi)])
            self.assertTrue(np.allclose(M.se2_exp(M.se2_log(T)), T, atol=1e-9))

    def test_residual_zero_iff_equal(self):
        T = np.array([0.4, -1.2, 3.0])
        self.assertLess(np.abs(M.q(T, T)).max(), 1e-12)
        U = M.se2_compose(T, np.array([0.0, 0.0, 0.3]))
        self.assertTrue(np.allclose(M.q(U, T), [0, 0, 0.3]))

    def test_split_midpoint_across_pi(self):
        m = M.split_mid(np.array([0, 0, math.pi - 0.1]), np.array([2, 0, -math.pi + 0.1]))
        self.assertTrue(np.allclose(m[:2], [1, 0]) and abs(abs(m[2]) - math.pi) < 1e-9)


class MESA(unittest.TestCase):
    def check(self, make, agents, **kw):
        g, truth = make()
        ref = centralised(make()[0])
        res = M.solve(g, agents, max_rounds=400, tol=1e-6, **kw)
        self.assertTrue(res["converged"], res)
        al = se2_align(g.mu, ref, list(truth))
        for v in truth:
            d = A._diff(al[v], ref[v])
            self.assertLess(float(np.abs(d).max()), 1e-3, (v, d, res))
        return res

    def test_matches_centralised_solution(self):
        res = self.check(two_robot_graph, ["a", "b"])
        self.assertEqual(res["edges"], 1)

    def test_headings_across_pi(self):
        self.check(lambda: two_robot_graph(math.pi - 0.5), ["a", "b"])

    def test_three_robots_shared_landmark(self):
        res = self.check(three_robot_graph, ["a", "b", "c"])
        self.assertEqual(res["edges"], 3)

    def test_robots_without_shared_variables_are_still_solved(self):
        """Two robots that never link (S4 2-robot 2 Dec run): each must reach its own centralised solution, not
        keep its initial (front-end) value."""
        def make():
            g, truth = two_robot_graph()
            g.factors = [f for f in g.factors if len({v[0] for v in f.vars}) == 1 and "L" not in {v[0] for v in f.vars}]
            del g.mu[("L", 7)]; del truth[("L", 7)]
            for r in ("a", "b"):    # a loop closure that disagrees with the odometry, so the solution must move
                g.add(G.Between([(r, 0), (r, 7)], np.array([2.05, 0.1, 1.02]), np.diag([1e4, 1e4, 4e4]), kind="lidar"))
            g.add(G.Prior([("b", 0)], g.mu[("b", 0)], np.eye(3), kind="gauge"))
            return g, truth
        g, _ = make(); init = {v: m.copy() for v, m in g.mu.items()}
        ref = centralised(make()[0])
        res = M.solve(g, ["a", "b"], max_rounds=400, tol=1e-6)
        self.assertEqual(res["edges"], 0)
        self.assertTrue(res["converged"], res)
        self.assertGreater(max(float(np.abs(A._diff(g.mu[v], init[v])).max()) for v in g.mu), 1e-2)
        for v in g.mu:
            self.assertLess(float(np.abs(A._diff(g.mu[v], ref[v])).max()), 1e-3, v)


if __name__ == "__main__":
    unittest.main()
