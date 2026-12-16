"""pipeline.drift: KITTI-style drift is zero for a perfect estimate and recovers a known scale and heading-rate error."""
import math
import unittest

import numpy as np

from pipeline import drift as D


def circle(n=1200, r=1.0, w=0.1):
    """10 Hz poses on a circle of radius r at angular rate w (rad/s), heading along the path."""
    th = w * np.arange(n) / 10.0
    xy = np.stack([r * np.cos(th), r * np.sin(th)], 1)
    return xy, th + math.pi / 2


class DriftTest(unittest.TestCase):
    def test_perfect_estimate_has_no_drift(self):
        xy, yaw = circle()
        s = D.summarise(D.segment_errors(xy, yaw, xy.copy(), yaw.copy(), np.ones(len(xy), bool)))
        self.assertAlmostEqual(s["mean_over_lengths"]["trans_pct"], 0.0, places=9)
        self.assertAlmostEqual(s["mean_over_lengths"]["rot_deg_per_m"], 0.0, places=9)

    def test_rigid_offset_has_no_drift(self):
        xy, yaw = circle()
        a = 0.7
        R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
        s = D.summarise(D.segment_errors(xy, yaw, xy @ R.T + [3.0, -2.0], yaw + a, np.ones(len(xy), bool)))
        self.assertAlmostEqual(s["mean_over_lengths"]["trans_pct"], 0.0, places=9)

    def test_scale_error_reads_as_translational_drift(self):
        xy, yaw = circle()
        s = D.summarise(D.segment_errors(xy, yaw, 1.1 * xy, yaw.copy(), np.ones(len(xy), bool)))
        # chords scale by 1.1 -> |error| = 0.1 * chord; a segment ends at the first grid sample past L (as KITTI,
        # divided by the nominal L), so ~10 % give or take one 1 cm grid step
        self.assertAlmostEqual(s["per_length"]["0.5m"]["trans_pct"], 10.0, delta=0.3)

    def test_heading_rate_error_reads_as_rotational_drift(self):
        xy, yaw = circle(w=0.1)   # truth turns 1 rad per metre on a 1 m circle
        s = D.summarise(D.segment_errors(xy, yaw, xy.copy(), 1.05 * yaw, np.ones(len(xy), bool)))
        self.assertAlmostEqual(s["per_length"]["1m"]["rot_deg_per_m"], math.degrees(0.05), delta=0.15)

    def test_segments_never_cross_a_gap(self):
        xy, yaw = circle(n=400)
        valid = np.ones(len(xy), bool); valid[200] = False
        est = xy.copy(); est[201:] += [5.0, 0.0]      # a jump hidden inside the gap
        s = D.summarise(D.segment_errors(xy, yaw, est, yaw.copy(), valid))
        self.assertAlmostEqual(s["mean_over_lengths"]["trans_pct"], 0.0, places=9)
        self.assertGreater(s["mean_over_lengths"]["segments"], 0)


if __name__ == "__main__":
    unittest.main()
