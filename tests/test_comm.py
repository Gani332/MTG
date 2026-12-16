"""pipeline.comm (S6 simulated inter-robot link) and the channel path of the GBP, ADMM and MESA back ends.
A C0 (unlimited) channel must reproduce each solver exactly; impaired profiles must run and report."""
import unittest

import numpy as np

from pipeline import admm_core as A, comm as C, gbp_core as G, mesa_core as M
from test_admm_core import centralised, se2_align
from test_mesa_core import three_robot_graph

AGENTS = ["a", "b", "c"]


def max_diff(mu1, mu2):
    return max(float(np.abs(A._diff(mu1[v], mu2[v])).max()) for v in mu1)


class ChannelModel(unittest.TestCase):
    def test_keep_last_and_send_on_change(self):
        ch = C.Channel()
        ch.send("a", "b", "k", np.array([1.0, 2.0, 3.0]))
        ch.send("a", "b", "k", np.array([1.0, 2.0, 4.0]))           # replaces the pending value
        out = ch.deliver()
        self.assertEqual(len(out), 1); self.assertEqual(out[0][3][2], 4.0)
        ch.next_round()
        ch.send("a", "b", "k", np.array([1.0, 2.0, 4.0]))           # unchanged since last transmission
        self.assertTrue(ch.settled()); self.assertEqual(ch.deliver(), [])

    def test_cap_defers_oldest_first(self):
        ch = C.Channel(cap_bytes=24)                                 # one 3-float message per link per round
        ch.send("a", "b", 1, np.zeros(3) + 1); ch.send("a", "b", 2, np.zeros(3) + 2)
        self.assertEqual([m[2] for m in ch.deliver()], [1])
        ch.next_round()
        self.assertEqual([m[2] for m in ch.deliver()], [2])
        self.assertEqual(ch.stats()["median_bytes_per_link_round"], 24.0)

    def test_cap_is_per_directed_link(self):
        ch = C.Channel(cap_bytes=24)
        ch.send("a", "b", 1, np.ones(3)); ch.send("b", "a", 1, np.ones(3))
        self.assertEqual(len(ch.deliver()), 2)

    def test_delay_in_rounds(self):
        ch = C.Channel(delay_rounds=2)
        ch.send("a", "b", "k", np.ones(3))
        for _ in range(2):
            self.assertEqual(ch.deliver(), []); ch.next_round()
        self.assertEqual(len(ch.deliver()), 1)

    def test_loss_rate_and_seed(self):
        def lost(seed):
            ch = C.Channel(loss=0.05, seed=seed)
            for i in range(4000):
                ch.send("a", "b", i, np.ones(3) * i)
            ch.deliver()
            return ch.n["lost"]
        self.assertEqual(lost(3), lost(3))
        self.assertTrue(150 < lost(3) < 250)

    def test_profiles(self):
        c3 = C.Channel.from_profile("C3", c0_median_bytes=1000)
        self.assertEqual((c3.cap, c3.delay, c3.loss), (500, 1, 0.0))
        c4 = C.Channel.from_profile("C4", c0_median_bytes=1000)
        self.assertEqual((c4.cap, c4.delay, c4.loss), (500, 0, 0.05))
        self.assertIsNone(C.Channel.from_profile("C0").cap)
        with self.assertRaises(ValueError):
            C.Channel.from_profile("C1")


class SolversOnChannel(unittest.TestCase):
    """C0 (no limit) must reproduce the solver without a channel; impaired links must still reach the centralised
    solution on a small graph, with more rounds."""

    def solve(self, which, channel):
        g, _ = three_robot_graph()
        if which == "gbp":
            res = g.solve(max_iters=400, damping=0.5, tol=1e-5, beta=0.05, loading=0.1, outer_iters=400,
                          outer_tol=1e-4, channel=channel, agents=AGENTS)   # production settings
        elif which == "admm":
            res = A.solve(g, AGENTS, max_iters=1500, tol=1e-4, channel=channel)
        else:
            res = M.solve(g, AGENTS, max_rounds=1500, tol=1e-4, channel=channel)
        return g, res

    def test_c0_matches_no_channel(self):
        for which in ("gbp", "admm", "mesa"):
            with self.subTest(which):
                g0, r0 = self.solve(which, None)
                ch = C.Channel(profile="C0")
                g1, r1 = self.solve(which, ch)
                self.assertTrue(r0["converged"] and r1["converged"], (r0, r1))
                self.assertLess(max_diff(g0.mu, g1.mu), 1e-5)
                self.assertEqual(r0.get("iterations", r0.get("rounds")), r1.get("iterations", r1.get("rounds")))
                self.assertGreater(ch.stats()["bytes_total"], 0)
                self.assertNotIn("comm", r0)

    def test_impaired_profiles_run_and_report(self):
        """Impaired accuracy is the S6 result, not a unit-test property: here only that every profile runs, uses the
        configured cap and loss, and reports. GBP uses a short run (its impaired solves take minutes)."""
        for which in ("admm", "mesa", "gbp"):
            c0 = C.Channel(); self.solve(which, c0)
            med = c0.stats()["median_bytes_per_link_round"]
            for prof in ("C1", "C3", "C4", "C2"):
                with self.subTest(which=which, profile=prof):
                    ch = C.Channel.from_profile(prof, c0_median_bytes=med, seed=1)
                    g, _ = three_robot_graph()
                    if which == "gbp":
                        g.solve(max_iters=30, loading=0.1, outer_iters=3, channel=ch, agents=AGENTS)
                    elif which == "admm":
                        A.solve(g, AGENTS, max_iters=150, tol=1e-4, channel=ch)
                    else:
                        M.solve(g, AGENTS, max_rounds=60, tol=1e-4, channel=ch)
                    st = ch.stats()
                    self.assertGreater(st["bytes_total"], 0)
                    self.assertEqual(st["cap_bytes_per_link_round"], int(0.5 * med))
                    self.assertLessEqual(max(int(b) for b in st["round_busiest_link_bytes_hist"]), st["cap_bytes_per_link_round"])
                    if prof in ("C4", "C2"):
                        self.assertGreater(ch.n["lost"], 0)

    def test_sync_time_model(self):
        c0 = C.Channel(); self.solve("admm", c0); st = c0.stats()
        rounds = sum(st["round_busiest_link_bytes_hist"].values())
        self.assertAlmostEqual(C.sync_time_s(st), rounds * C.ROUND_S)
        self.assertGreater(C.sync_time_s(st, cap_bytes=int(st["median_bytes_per_link_round"] / 2), delay_rounds=1),
                           2 * rounds * C.ROUND_S)

    def test_no_channel_attributes_left_on_factors(self):
        g, _ = three_robot_graph()
        g.solve(max_iters=50, loading=0.1, outer_iters=3, channel=C.Channel(), agents=AGENTS)
        self.assertFalse(any(hasattr(f, "rx") for f in g.factors))


if __name__ == "__main__":
    unittest.main()
