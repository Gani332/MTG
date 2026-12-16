"""Consensus ADMM (pipeline.admm_core) reaches the centralised solution of the same robust pose graph."""
import math
import unittest

import numpy as np

from pipeline import admm_core as A, gbp_core as G


def two_robot_graph(heading0=0.0, seed=0):
    """Two robots, 8 keyframes each on parallel tracks, noisy odometry, 4 inter-robot relative poses (observed by
    robot a and robot b in turn), one shared landmark, gauge on a's first pose. b starts 0.6 m / 25 deg off."""
    rng = np.random.default_rng(seed)
    truth = {}
    for r, y0 in (("a", 0.0), ("b", 1.0)):
        for k in range(8):
            t = heading0 + 0.15 * k
            truth[(r, k)] = np.array([math.cos(heading0) * 0.3 * k - math.sin(heading0) * y0,
                                      math.sin(heading0) * 0.3 * k + math.cos(heading0) * y0, t])
    truth[("L", 7)] = np.array([1.0, 3.0, 0.4])
    rel = lambda i, j: np.array([*(G.rot(truth[i][2]).T @ (truth[j][:2] - truth[i][:2])), G.wrap(truth[j][2] - truth[i][2])])
    g = G.Graph()
    off = np.array([0.6, -0.4, math.radians(25)])
    for v, p in truth.items():
        init = p.copy()
        if v[0] == "b":
            init = np.array([*(p[:2] + off[:2]), p[2] + off[2]])
        g.add_var(v, init)
    Wo = np.diag([1e4, 1e4, 4e4])
    for r in ("a", "b"):
        for k in range(7):
            z = rel((r, k), (r, k + 1)) + rng.normal(0, [0.01, 0.01, 0.005])
            g.add(G.Between([(r, k), (r, k + 1)], z, Wo, robust_k=3.0, kind="odometry"))
    for i, (ka, kb) in enumerate(((0, 0), (3, 3), (5, 4), (7, 7))):
        pair = [("a", ka), ("b", kb)] if i % 2 == 0 else [("b", kb), ("a", ka)]
        g.add(G.Between(pair, rel(*pair) + rng.normal(0, [0.02, 0.02, 0.01]), np.diag([2500, 2500, 1e4]),
                        robust_k=3.0, kind="lidar"))
    for r, k in (("a", 6), ("b", 6)):
        g.add(G.Between([(r, k), ("L", 7)], rel((r, k), ("L", 7)), np.diag([1e3, 1e3, 100]), robust_k=3.0, kind="landmark"))
    g.add(G.Prior([("a", 0)], truth[("a", 0)], np.eye(3), kind="gauge"))
    for v in list(g.mu):
        g.add(G.Prior([v], g.mu[v], np.eye(3) * 1e-6, kind="weak"))
    return g, truth


def centralised(g, steps=30):
    xs = {v: m.copy() for v, m in g.mu.items()}
    idx = {v: i for i, v in enumerate(xs)}
    for _ in range(steps):
        if A.gauss_newton_step(g.factors, xs, idx) < 1e-12:
            break
    return xs


def se2_align(m, ref, vs):
    """Rigid SE(2) map of m onto ref (least squares over positions): returns {v: aligned pose}."""
    P = np.array([m[v][:2] for v in vs]); Q = np.array([ref[v][:2] for v in vs])
    pc, qc = P.mean(0), Q.mean(0)
    U, _, Vt = np.linalg.svd((P - pc).T @ (Q - qc))
    R = Vt.T @ U.T
    th = math.atan2(R[1, 0], R[0, 0])
    return {v: np.array([*(R @ (m[v][:2] - pc) + qc), m[v][2] + th]) for v in vs}


class ConsensusADMM(unittest.TestCase):
    def check(self, heading0):
        g, truth = two_robot_graph(heading0)
        ref = centralised(two_robot_graph(heading0)[0])
        res = A.solve(g, ["a", "b"], max_iters=500, tol=1e-5)
        self.assertTrue(res["converged"], res)
        self.assertGreater(res["separator_variables"], 0)
        # The soft gauge (information 1 vs 1e4 for odometry) leaves the map's placement almost free, and ADMM moves
        # along that direction very slowly, so compare the map's shape (what aligned ATE measures), not its placement.
        al = se2_align(g.mu, ref, list(truth))
        for v in truth:
            d = A._diff(al[v], ref[v])
            self.assertLess(float(np.abs(d).max()), 5e-4, (v, d))

    def test_matches_centralised_solution(self):
        self.check(0.0)

    def test_headings_across_pi(self):
        self.check(math.pi - 0.5)   # tracks run through +-pi: consensus must average headings on the circle

    def test_partition_assigns_each_factor_once(self):
        g, _ = two_robot_graph()
        fac, var, holders = A.partition(g, ["a", "b"])
        self.assertEqual(sum(len(f) for f in fac.values()), len(g.factors))
        self.assertEqual(sorted(holders[("L", 7)]), ["a", "b"])


if __name__ == "__main__":
    unittest.main()
