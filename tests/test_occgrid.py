"""occgrid: poses equal to MoCap (up to one rigid SE(2)) give the reference grid; a heading drift does not."""
import math
import shutil
import tempfile
import unittest
from pathlib import Path

import numpy as np

from pipeline import occgrid as O
from test_map2d import ROBOT, scene


def layout(tmp, **kw):
    """test_map2d's square-room scene rearranged as <method>/<robot>/ and <inputs>/<robot>/scans.npz."""
    tmp = Path(tmp)
    traj, truth, reg, scans = scene(tmp, **kw)
    (tmp / "method").mkdir(); shutil.move(str(traj), tmp / "method" / ROBOT)
    (tmp / "inputs" / ROBOT).mkdir(parents=True); shutil.move(str(scans), tmp / "inputs" / ROBOT / "scans.npz")
    return tmp / "method", tmp / "inputs", truth, reg


class OccGridTest(unittest.TestCase):
    def test_truth_equivalent_poses_reproduce_the_reference_grid(self):
        with tempfile.TemporaryDirectory() as d:
            m, i, t, reg = layout(d, shift=(2.0, -1.0, 0.7))
            r = O.build(m, i, t, registry=reg, out=Path(d) / "out", calibration=O.M.DEFAULT_CAL, scan_step=2, rmax=8.0)
            self.assertEqual(r["status"], "ok")
            self.assertGreater(r["occupied_precision"]["within_5cm"], 0.97)
            self.assertGreater(r["occupied_recall"]["within_5cm"], 0.97)
            self.assertLess(r["conflict_rate"], 0.01)
            for name in ("estimate.pgm", "estimate.yaml", "reference.pgm", "reference.yaml", "occgrid.json"):
                self.assertTrue((Path(d) / "out" / name).is_file(), name)

    def test_heading_drift_degrades_the_grid(self):
        with tempfile.TemporaryDirectory() as d:
            m, i, t, reg = layout(d, yaw_bias=math.radians(10))
            r = O.build(m, i, t, registry=reg, out=Path(d) / "out", calibration=O.M.DEFAULT_CAL, scan_step=2, rmax=8.0)
            self.assertLess(r["occupied_precision"]["within_5cm"], 0.7)
            self.assertGreater(r["conflict_rate"], 0.01)

    def test_ray_casting_marks_free_then_occupied(self):
        cfg = dict(O.DEFAULTS)
        G = O.Grid([-1.0, -1.0], [2.0, 1.0], cfg)
        for _ in range(3):
            G.add_scan(np.array([0.0, 0.0]), np.array([[1.0, 0.0]]))
        c = G.classes()
        cell = lambda x, y: c[int((y - G.origin[1]) // G.res), int((x - G.origin[0]) // G.res)]  # noqa: E731
        self.assertEqual(cell(1.01, 0.01), 1)
        self.assertEqual(cell(0.5, 0.01), 0)
        self.assertEqual(cell(1.5, 0.01), -1)
        self.assertLessEqual(G.L.max(), cfg["l_max"])


if __name__ == "__main__":
    unittest.main()
