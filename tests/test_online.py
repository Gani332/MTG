"""pipeline.fleet.online (causal incremental replay, S6).

The unit tests run anywhere. The causality tests (Riyaadh, 9 Dec) need a recording:
  ORKAR_ONLINE_TEST_DATA=<results dir with rtabmap_vo/<robot>/ and inputs/<robot>/>
They use the first ~100 s of three robots of S4 N=10 and take a few minutes. Without the variable they are skipped.
  * Truncation: cutting every input file at T gives the same snapshots, events and merges up to T as a longer cut.
  * Delayed message: holding back one robot's messages changes nobody else's estimate before the first of those
    messages is delivered in the normal run.
  * Determinism: the same seed gives identical outputs.
"""
import copy
import json
import math
import os
import shutil
import tempfile
import unittest
from pathlib import Path

import numpy as np

from pipeline import gbp_core as G
from pipeline.fleet import online as O, online_mesa as OM

DATA = os.environ.get("ORKAR_ONLINE_TEST_DATA")
ROBOTS = ["agv103", "agv109", "agv112"]


class Transforms(unittest.TestCase):
    def test_gaussian_frame_change_matches_relinearised_factor(self):
        rng = np.random.default_rng(1)
        xi, xj = np.array([0.3, -0.2, 0.4]), np.array([1.1, 0.5, 1.2])
        z = O.relative(xi, xj) + rng.normal(0, 0.05, 3)
        f = G.Between([0, 1], z, np.diag([100.0, 100.0, 400.0]))
        f.linearise(np.concatenate([xi, xj]))
        D = np.array([2.0, -1.0, 0.7])
        eta, Lam = O.xf_gauss(f._eta, f._Lam, D)
        g = G.Between([0, 1], z, np.diag([100.0, 100.0, 400.0]))
        g.linearise(np.concatenate([O.compose(D, xi), O.compose(D, xj)]))
        np.testing.assert_allclose(Lam, g._Lam, atol=1e-9)
        np.testing.assert_allclose(eta, g._eta, atol=1e-9)

    def test_gaussian_mean_moves_with_the_frame(self):
        L = np.diag([4.0, 9.0, 16.0]); x = np.array([0.5, 1.0, 0.3]); D = np.array([1.0, 2.0, -0.8])
        e2, L2 = O.xf_gauss(L @ x, L, D)
        np.testing.assert_allclose(np.linalg.solve(L2, e2), O.compose(D, x), atol=1e-12)

    def test_views_do_not_depend_on_arrival_order(self):
        names = ["a", "b", "c"]
        ms = [{"id": 0, "decider": "a", "from": "b", "to": "a", "D": [1.0, 0.0, 0.1], "t_issue": 5},
              {"id": 1, "decider": "a", "from": "c", "to": "a", "D": [0.0, 2.0, -0.2], "t_issue": 9},
              {"id": 2, "decider": "b", "from": "c", "to": "b", "D": [-1.0, 1.9, 0.6], "t_issue": 9}]   # inconsistent
        ref = O.build_view(names, ms)
        for order in ([2, 0, 1], [1, 2, 0], [2, 1, 0]):
            v = O.build_view(names, [ms[i] for i in order])
            for r in names:
                self.assertEqual(v.find(r)[0], ref.find(r)[0])
                np.testing.assert_allclose(v.find(r)[1], ref.find(r)[1], atol=1e-12)
        self.assertEqual(ref.find("c")[0], "a")
        np.testing.assert_allclose(ref.find("c")[1], ms[1]["D"])          # merge 1 wins (decider a before b)


def truncate(src, dst, robots, t_cut):
    """Copy a results dir keeping only samples with time <= t_cut (trajectories, AprilTags, scans)."""
    for r in robots:
        (dst / "rtabmap_vo" / r).mkdir(parents=True)
        shutil.copy(src / "rtabmap_vo" / r / "trajectory.json", dst / "rtabmap_vo" / r)
        lines = (src / "rtabmap_vo" / r / "trajectory.tum").read_text().splitlines()
        keep = [l for l in lines if l.startswith("#") or not l.strip() or O.tum_time_ns(l) <= t_cut]
        (dst / "rtabmap_vo" / r / "trajectory.tum").write_text("\n".join(keep) + "\n")
        (dst / "inputs" / r).mkdir(parents=True)
        shutil.copy(src / "inputs" / r / "inputs.json", dst / "inputs" / r)
        rows = [l for l in (src / "inputs" / r / "apriltags.jsonl").read_text().splitlines()
                if json.loads(l)["host_stamp_ns"] <= t_cut]
        (dst / "inputs" / r / "apriltags.jsonl").write_text("\n".join(rows) + "\n")
        s = dict(np.load(src / "inputs" / r / "scans.npz"))
        k = s["t_ns"] <= t_cut
        s["t_ns"], s["ranges"] = s["t_ns"][k], s["ranges"][k]
        np.savez(dst / "inputs" / r / "scans.npz", **s)


def run(root, cfg_over=None, t_end=None, link_delay=None, mod=O):
    cfg = {**mod.DEFAULTS, "landmark_ids": [0, 1, 2, 3], **(cfg_over or {})}
    cand = O.candidates(root, ROBOTS, cfg, log=lambda m: None)
    ch = O.make_channel(cfg)
    ch.link_delay = link_delay or {}
    e = (OM.MesaEngine if mod is OM else O.Engine)(cand, cfg, ch, log=lambda m: None)
    return e.run(t_end)


def snaps_upto(e, T):
    return {r: [row for row in e.snap[r] if row[0] <= T] for r in e.names}


@unittest.skipUnless(DATA, "set ORKAR_ONLINE_TEST_DATA to run the causality tests on a recording")
class Causality(unittest.TestCase):
    MOD = O

    @classmethod
    def setUpClass(cls):
        cls.src = Path(DATA)
        t0 = min(O.first_time_ns(cls.src, r) for r in ROBOTS)
        cls.tmp = Path(tempfile.mkdtemp(prefix="online_test_"))
        cls.T_short, cls.T_long = t0 + 70 * 10**9, t0 + 100 * 10**9
        truncate(cls.src, cls.tmp / "short", ROBOTS, cls.T_short)
        truncate(cls.src, cls.tmp / "long", ROBOTS, cls.T_long)
        cls.long = run(cls.tmp / "long", t_end=cls.T_long, mod=cls.MOD)

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.tmp, ignore_errors=True)

    def test_truncation_leaves_everything_before_the_cut_unchanged(self):
        short = run(self.tmp / "short", t_end=self.T_short, mod=self.MOD)
        T = min(self.T_short, max(int(short.R[r].t[-1]) for r in short.names))
        self.assertGreater(len(self.long.merges), 0, "the window should contain a merge")
        ev_s = [e for e in short.c["events"] if e["t_avail"] <= T]
        ev_l = [e for e in self.long.c["events"] if e["t_avail"] <= T]
        self.assertEqual(len(ev_s), len(ev_l))
        for a, b in zip(ev_s, ev_l):
            self.assertEqual((a["kind"], a["a"], a.get("b"), a.get("ka"), a.get("kb"), a["t_avail"]),
                             (b["kind"], b["a"], b.get("b"), b.get("ka"), b.get("kb"), b["t_avail"]))
            if a.get("z") is not None:
                np.testing.assert_array_equal(a["z"], b["z"])
        self.assertEqual(snaps_upto(short, T), snaps_upto(self.long, T))
        ms = [m for m in short.merges if m["t_issue"] <= T]
        ml = [m for m in self.long.merges if m["t_issue"] <= T]
        self.assertEqual([(m["from"], m["to"], m["D"]) for m in ms], [(m["from"], m["to"], m["D"]) for m in ml])

    def test_held_back_messages_cannot_act_before_delivery(self):
        # A message can be delivered without affecting an estimate. Use the
        # sender of the first observed merge for a guaranteed positive control.
        self.assertTrue(self.long.merges)
        quiet = self.long.merges[0]["decider"]
        self.assertTrue(any(r != quiet for r in self.long.merges[0]["delivered"]))
        self.check_sender(quiet, require_effect=True)
        if quiet != "agv109":
            self.check_sender("agv109", require_effect=False)

    def check_sender(self, quiet, require_effect):
        held = run(self.tmp / "long", t_end=self.T_long,
                   link_delay={(quiet, r): 10**6 for r in ROBOTS if r != quiet}, mod=self.MOD)
        first = self.long.first_rx[quiet]                       # tick of the first delivery from this sender (normal run)
        T_first = self.long.t_ns(first)
        others = [r for r in ROBOTS if r != quiet]
        for r in others:
            a = [row for row in self.long.snap[r] if row[0] < T_first]
            b = [row for row in held.snap[r] if row[0] < T_first]
            self.assertEqual(a, b, r)
        self.assertNotIn(quiet, held.first_rx)
        later = any(x != y for r in others for x, y in zip(self.long.snap[r], held.snap[r]) if x[0] >= T_first)
        if require_effect:
            self.assertTrue(later, f"{quiet}'s merge must affect other estimates after delivery")

    def test_same_seed_same_result(self):
        again = run(self.tmp / "long", t_end=self.T_long, mod=self.MOD)
        self.assertEqual(snaps_upto(again, self.T_long), snaps_upto(self.long, self.T_long))
        self.assertEqual(json.dumps(again.merges, default=float), json.dumps(self.long.merges, default=float))


@unittest.skipUnless(DATA, "set ORKAR_ONLINE_TEST_DATA to run the causality tests on a recording")
class MesaCausality(Causality):
    """The same causality checks for online MESA (pipeline.fleet.online_mesa)."""
    MOD = OM


if __name__ == "__main__":
    unittest.main()
