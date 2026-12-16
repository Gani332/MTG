"""gbp_fast must reproduce gbp_core.Graph.solve: same iteration counts, same means, same channel accounting."""
import copy
import math
import unittest

import numpy as np

from pipeline import comm as CM
from pipeline import gbp_core as G
from pipeline import gbp_fast as GF

AGENTS = ["a", "b", "c"]


def random_graph(seed, n_poses=12, n_landmarks=3, robust=True):
    rng = np.random.default_rng(seed)
    g = G.Graph()
    truth = {}
    for r in AGENTS:
        x = np.array([rng.uniform(-2, 2), rng.uniform(-2, 2), rng.uniform(-math.pi, math.pi)])
        for t in range(n_poses):
            truth[(r, t)] = x.copy()
            g.add_var((r, t), x + rng.normal(0, [0.3, 0.3, 0.2]))
            x = x + np.array([0.3 * math.cos(x[2]), 0.3 * math.sin(x[2]), rng.normal(0, 0.2)])
    for k in range(n_landmarks):
        truth[("L", k)] = np.array([rng.uniform(-3, 3), rng.uniform(-3, 3), rng.uniform(-math.pi, math.pi)])
        g.add_var(("L", k), truth[("L", k)] + rng.normal(0, 0.3, 3))
    k = 3.0 if robust else None
    for r in AGENTS:
        g.add(G.Prior([(r, 0)], truth[(r, 0)], np.diag([100, 100, 100.0]), kind="prior"))
        for t in range(n_poses - 1):
            xi, xj = truth[(r, t)], truth[(r, t + 1)]
            d = G.rot(xi[2]).T @ (xj[:2] - xi[:2])
            z = np.array([d[0], d[1], G.wrap(xj[2] - xi[2])]) + rng.normal(0, 0.02, 3)
            g.add(G.Between([(r, t), (r, t + 1)], z, np.diag([400, 400, 900.0]), robust_k=k, kind="odom"))
    for _ in range(4 * len(AGENTS)):                                    # inter-robot sightings + yaw
        r1, r2 = rng.choice(AGENTS, 2, replace=False)
        t1, t2 = rng.integers(0, n_poses, 2)
        xi, xj = truth[(r1, t1)], truth[(r2, t2)]
        m = rng.normal(0, 0.1, 2)
        z = G.rot(xi[2]).T @ (xj[:2] + G.rot(xj[2]) @ m - xi[:2]) + rng.normal(0, 0.03, 2)
        g.add(G.PointInFrame([(r1, t1), (r2, t2)], z, np.diag([100, 100.0]), m, robust_k=k))
        g.add(G.YawBetween([(r1, t1), (r2, t2)], [G.wrap(xj[2] - xi[2]) + rng.normal(0, 0.05)], np.diag([50.0]),
                           robust_k=k, kind="yaw"))
    for k_ in range(n_landmarks):                                       # landmark seen by two robots
        for r in rng.choice(AGENTS, 2, replace=False):
            t = int(rng.integers(0, n_poses))
            xi, xl = truth[(r, t)], truth[("L", k_)]
            d = G.rot(xi[2]).T @ (xl[:2] - xi[:2])
            g.add(G.Between([(r, t), ("L", k_)], np.array([d[0], d[1], G.wrap(xl[2] - xi[2])]),
                            np.diag([200, 200, 100.0]), robust_k=k, kind="tag"))
    return g


def run_both(g, **kw):
    ch_kw = kw.pop("channel_kw", None)
    g1, g2 = copy.deepcopy(g), copy.deepcopy(g)
    c1 = c2 = None
    if ch_kw is not None:
        c1, c2 = CM.Channel(**ch_kw), CM.Channel(**ch_kw)
    log1, log2 = [], []
    r1 = g1.solve(channel=c1, agents=AGENTS if c1 else None, log=log1.append, **kw)
    r2 = GF.solve(g2, channel=c2, agents=AGENTS if c2 else None, log=log2.append, **kw)
    return g1, g2, r1, r2, c1, c2, log1, log2


class FastMatchesCore(unittest.TestCase):
    def check(self, g1, g2, r1, r2, c1, c2, log1, log2, atol=1e-6):
        self.assertEqual(r1["iterations"], r2["iterations"])
        self.assertEqual(r1["relinearisations"], r2["relinearisations"])
        self.assertEqual(r1["converged"], r2["converged"])
        self.assertEqual(r1.get("outer_iterations"), r2.get("outer_iterations"))
        mu1 = np.array([g1.mu[v] for v in g1.mu]); mu2 = np.array([g2.mu[v] for v in g1.mu])
        np.testing.assert_allclose(mu2, mu1, atol=atol, rtol=0)
        self.assertEqual(len(g1.factors), len(g2.factors))
        for f1, f2 in zip(g1.factors, g2.factors):
            self.assertAlmostEqual(f1.weight, f2.weight, places=9)
        self.assertAlmostEqual(g1.chi2(), g2.chi2(), delta=1e-6 * (1 + g1.chi2()))
        self.assertEqual([l.split(", mean")[0] for l in log1 if "outer" in l],
                         [l.split(", mean")[0] for l in log2 if "outer" in l])
        if c1 is not None:
            s1, s2 = c1.stats(), c2.stats()
            for key in ("rounds", "counts", "bytes_sent", "bytes_received", "messages_sent", "messages_received",
                        "messages_lost", "bytes_total", "median_bytes_per_link_round", "active_link_rounds", "links",
                        "delivered_age_rounds", "round_busiest_link_bytes_hist", "unsettled_at_end"):
                self.assertEqual(s1[key], s2[key], key)

    # Unloaded GBP is only compared on loop-free graphs (one robot, odometry chain): on loopy graphs with
    # nearly singular factor blocks it is chaotic, and 1e-16 rounding differences between batched and per-matrix
    # LAPACK grow without bound (both engines then disagree with themselves under any reordering). Every reported
    # run uses diagonal loading (METHODOLOGY), which is compared on the full loopy graphs below.
    def test_plain_chain(self):
        for seed in range(3):
            g = random_graph(seed)
            keep = [f for f in g.factors if all(v[0] == "a" for v in f.vars)]
            h = G.Graph()
            for v, m in g.mu.items():
                if v[0] == "a":
                    h.add_var(v, m)
            for f in keep:
                h.add(f)
            with self.subTest(seed=seed):
                self.check(*run_both(h, max_iters=300, beta=0.05))
                self.check(*run_both(h, max_iters=300, relinearise=False))

    def test_loading(self):
        for seed in range(3):
            with self.subTest(seed=seed):
                self.check(*run_both(random_graph(seed + 10), max_iters=200, beta=0.05, loading=0.1,
                                     outer_iters=15, outer_tol=1e-4))

    def test_channel_profiles(self):
        g = random_graph(21)
        for prof in ("C0", "C1", "C3", "C4", "C2"):
            p = CM.PROFILES[prof]
            cap = None if p["cap_fraction"] is None else max(1, int(p["cap_fraction"] * 900))
            kw = dict(cap_bytes=cap, loss=p["loss"], delay_rounds=math.ceil(p["delay_ms"] / 1000 / CM.ROUND_S - 1e-12),
                      seed=3, profile=prof)
            with self.subTest(profile=prof):
                self.check(*run_both(g, max_iters=150, beta=0.05, loading=0.1, outer_iters=6, channel_kw=kw))


if __name__ == "__main__":
    unittest.main()
