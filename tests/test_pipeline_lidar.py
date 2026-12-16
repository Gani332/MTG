"""Synthetic tests for pipeline.lidar: global scan matching, ambiguity gate, ICP."""
import math
import unittest

import numpy as np

from pipeline import lidar as L

BEAMS = 230
ANG = -math.pi + 2 * math.pi / BEAMS * np.arange(BEAMS)


def segments(boxes):
    seg = []
    for x0, y0, x1, y1 in boxes:
        c = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
        seg += [(c[i], c[(i + 1) % 4]) for i in range(4)]
    return seg


def cast(pose, seg, noise=0.0, rng=None):
    """Ranges seen from pose (x, y, theta) against wall segments."""
    out = np.full(BEAMS, np.nan)
    o = np.array(pose[:2])
    for k, a in enumerate(ANG):
        d = np.array([math.cos(a + pose[2]), math.sin(a + pose[2])])
        best = np.inf
        for p, q in seg:
            p, q = np.array(p), np.array(q); e = q - p
            M = np.array([d, -e]).T
            if abs(np.linalg.det(M)) < 1e-12:
                continue
            t, u = np.linalg.solve(M, p - o)
            if t > 0.05 and 0 <= u <= 1:
                best = min(best, t)
        if np.isfinite(best):
            out[k] = best + (rng.normal(0, noise) if rng is not None else 0.0)
    return out


def scans_of(r):
    return {"ranges": r[None, :], "angle_min": -math.pi, "angle_increment": 2 * math.pi / BEAMS}


ROOM = [(0, 0, 6, 4)]
CLUTTER = [(1.0, 0.0, 1.6, 0.5), (4.6, 3.2, 6.0, 4.0), (0.0, 2.6, 0.4, 3.4)]   # breaks the room's symmetry


class LidarMatch(unittest.TestCase):
    def test_calibration_rejects_gross_rotation_outliers(self):
        errors = np.radians(np.tile([-0.5, 0.0, 0.5], 40).tolist() + [8.0, -9.0, 12.0, -15.0])
        keep, _center, _threshold = L.calibration_rotation_inliers(
            np.zeros(len(errors)), errors, dict(L.DEFAULTS)
        )
        self.assertEqual(int(keep.sum()), 120)
        self.assertFalse(keep[-4:].any())
        rms_deg = math.degrees(float(np.sqrt(np.mean(errors[keep] ** 2))))
        self.assertLess(rms_deg, 1.2)

    def test_calibration_retains_systematic_rotation_bias(self):
        errors = np.radians([1.3, 1.4, 1.5, 1.4, 1.3, 1.5])
        keep, _center, _threshold = L.calibration_rotation_inliers(
            np.zeros(len(errors)), errors, dict(L.DEFAULTS)
        )
        self.assertTrue(keep.all())
        rms_deg = math.degrees(float(np.sqrt(np.mean(errors[keep] ** 2))))
        self.assertGreater(rms_deg, 1.2)

    def test_recovers_relative_pose_in_asymmetric_room(self):
        rng = np.random.default_rng(1)
        seg = segments(ROOM + CLUTTER)
        a, b = np.array([2.0, 1.5, 0.3]), np.array([4.0, 2.2, 2.0])
        pa = L.points(scans_of(cast(a, seg, 0.01, rng)), 0, 8.0)
        pb = L.points(scans_of(cast(b, seg, 0.01, rng)), 0, 8.0)
        m = L.match(pa, pb, dict(L.DEFAULTS))
        truth = L.relative(b, a)          # A in B's frame
        self.assertTrue(m["accepted"], m)
        self.assertLess(np.linalg.norm(m["T"][:2] - truth[:2]), 0.05)
        self.assertLess(abs(L.wrap(m["T"][2] - truth[2])), math.radians(1.5))

    def test_rejects_symmetric_room(self):
        seg = segments(ROOM)               # bare rectangle: 180-degree twin solution
        a, b = np.array([3.0, 2.0, 0.0]), np.array([3.0, 2.0, 1.0])
        pa = L.points(scans_of(cast(a, seg)), 0, 8.0)
        pb = L.points(scans_of(cast(b, seg)), 0, 8.0)
        self.assertFalse(L.match(pa, pb, dict(L.DEFAULTS))["accepted"])


    def test_self_radius_drops_own_chassis(self):
        r = np.full(BEAMS, 3.0); r[:20] = 0.15                   # robot body at 15 cm on 20 beams
        self.assertEqual(len(L.points(scans_of(r), 0, 8.0, min_range=0.30)), BEAMS - 20)
        sh = L.self_hits({"ranges": np.tile(r, (5, 1)), "angle_min": -math.pi, "angle_increment": 2 * math.pi / BEAMS})
        self.assertEqual(sh["beams"], 20); self.assertAlmostEqual(sh["max_range_m"], 0.15)


class FixedHeading(unittest.TestCase):
    def test_fixed_calibration_replaces_the_per_run_fit(self):
        """factors(fixed=...) takes the given heading and beam order and never fits the run against its front end."""
        from types import SimpleNamespace
        from unittest import mock
        n = 20
        t = np.arange(n, dtype=np.int64) * 100_000_000
        robot = SimpleNamespace(t=t, pose=np.zeros((n, 3)), kf=np.arange(0, n, 5))
        r = cast((3.0, 2.0, 0.0), segments(ROOM + CLUTTER))
        scans = {"t_ns": t, "ranges": np.tile(r, (n, 1)).astype(np.float32), "angle_min": -math.pi,
                 "angle_increment": 2 * math.pi / BEAMS}
        fixed = {"agv1": {"phi_rad": math.radians(176.0), "mirror": False, "source": "test calibration"}}
        with mock.patch.object(L.LidarRobot, "calibrate", side_effect=AssertionError("per-run fit must not run")):
            _, _, rep = L.factors({"agv1": robot}, {"agv1": scans}, {"agv1": (0.18, 0.0)}, {}, inter=False,
                                  loops=False, log=lambda m: None, fixed=fixed)
        c = rep["calibration"]["agv1"]
        self.assertAlmostEqual(c["phi_rad"], math.radians(176.0)); self.assertTrue(c["usable"])
        self.assertEqual(c["source"], "test calibration"); self.assertEqual(rep["excluded"], [])


if __name__ == "__main__":
    unittest.main()
