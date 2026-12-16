"""Tests for the GBP initialisation helpers: circular mean of landmark yaw; PCM map-to-map fits."""
import math
import unittest

import numpy as np

from pipeline.fleet import gbp as M


class MeanPose(unittest.TestCase):
    def test_yaw_from_different_laps_averages_as_an_angle(self):
        # the same heading 0.1 rad seen on laps 0, 1 and 3 of an unwrapped front end
        poses = [[1.0, 2.0, 0.1], [1.2, 2.0, 0.1 + 2 * math.pi], [1.1, 2.0, 0.1 + 6 * math.pi]]
        m = M.mean_pose(poses)
        self.assertAlmostEqual(m[2], 0.1, places=9)
        self.assertAlmostEqual(m[0], 1.1, places=9)


def _flat_drift():
    return (lambda s: 0.0), (lambda s: 0.0)


def _unit(px, py, t, sig=0.05):
    px, py = np.atleast_2d(px).astype(float), np.atleast_2d(py).astype(float)
    return {"kind": "sight", "n": 1, "px": px, "py": py, "sig": np.full(len(px), sig), "tx": t, "ty": t}


class PcmFit(unittest.TestCase):
    def setUp(self):
        th = 0.7; self.R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]]); self.t = np.array([2.0, -1.0])
        self.to_x = lambda p: self.R @ np.asarray(p, float) + self.t   # y's map -> x's map (the truth)

    def test_recovers_transform_and_rejects_outliers(self):
        pts = [[0, 0], [3, 0], [0, 4], [2, 2], [-1, 3]]
        units = [_unit(self.to_x(p), p, i * 30.0) for i, p in enumerate(pts)]
        units += [_unit(self.to_x([5, 5]) + [2.0, -3.0], [5, 5], 200.0), _unit(self.to_x([-4, 1]) + [-2.5, 1.0], [-4, 1], 230.0)]
        Rm, t, n, clique = M.pcm_fit(units, _flat_drift(), _flat_drift(), 3.0)
        self.assertEqual(n, 5); self.assertEqual(clique, [0, 1, 2, 3, 4])
        np.testing.assert_allclose(Rm, self.R, atol=1e-9); np.testing.assert_allclose(t, self.t, atol=1e-9)

    def test_drift_widens_the_consistency_gate(self):
        # two units 4 m apart whose distance disagrees by 0.5 m: inconsistent without drift, consistent with 0.3 m
        # accumulated translation sigma on each robot between their times
        a = _unit(self.to_x([0, 0]), [0, 0], 0.0); b = _unit(self.to_x([4.5, 0]), [4, 0], 100.0)
        self.assertIsNone(M.pcm_fit([a, b], _flat_drift(), _flat_drift(), 3.0))   # one single-point unit: no fit
        drift = ((lambda s: 0.09 * s / 100.0), (lambda s: 0.0))
        _, _, n, _ = M.pcm_fit([a, b], drift, drift, 3.0)
        self.assertEqual(n, 2)

    def test_burst_counts_once(self):
        class Rob:   # minimal front end: keyframe i at t = i s, pose (i * 0.1, 0, 0)
            def __init__(self):
                self.kf = list(range(600)); self.t = np.arange(600) * 1e9
                self.pose = np.column_stack([np.arange(600) * 0.1, np.zeros(600), np.zeros(600)])
        R = {"agv1": Rob(), "agv2": Rob()}
        cfg = {**M.DEFAULTS}
        # five sightings 2 s apart (one burst), then one 100 s later (a second burst)
        sightings = [("agv1", k, "agv2", k, np.array([1.0, 0.0]), np.zeros(2), 1.0) for k in (10, 12, 14, 16, 18, 120)]
        units = M._evidence_units(["agv1", "agv2"], R, sightings, [], [], cfg)[("agv1", "agv2")]
        self.assertEqual([u["n"] for u in units], [5, 1])


if __name__ == "__main__":
    unittest.main()
