"""link_check: synthetic truth for two robots; edges built from that truth must score as correct, a corrupted one
as wrong, and kept/proposed must follow the factor weights."""
import json
import math
import tempfile
import unittest
from pathlib import Path

import numpy as np

from pipeline import link_check as L


def truth_csv(path, poses):
    rows = ["slot,clock_s,x_m,y_m,yaw_rad"]
    for robot, track in poses.items():
        for t, (x, y, yaw) in track:
            rows.append(f"{robot},{t // 10**9}.{t % 10**9:09d},{x},{y},{yaw}")
    path.write_text("\n".join(rows) + "\n")


class LinkCheckTest(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())
        self.lever = {"agv1": (0.05, 0.01), "agv2": (-0.10, 0.0)}
        reg = {"robots": {r: {"lever_arm_from_pivot_m": {"camera": list(v)}} for r, v in self.lever.items()}}
        (self.tmp / "robots.json").write_text(json.dumps(reg))
        t0 = 1_700_000_000 * 10**9
        ts = [t0 + k * 10**8 for k in range(50)]
        self.pivot = {"agv1": [(t, (0.01 * k, 0.0, 0.02 * k)) for k, t in enumerate(ts)],
                      "agv2": [(t, (2.0, 1.0 + 0.01 * k, 1.5)) for k, t in enumerate(ts)]}
        truth_csv(self.tmp / "truth_floor.csv", self.pivot)
        self.t = ts

    def sensor(self, robot, k):
        x, y, yaw = self.pivot[robot][k][1]
        dx, dy = self.lever[robot]
        return np.array([x + math.cos(yaw) * dx - math.sin(yaw) * dy, y + math.sin(yaw) * dx + math.cos(yaw) * dy, yaw])

    def graph(self, factors):
        return {"robots": ["agv1", "agv2"], "frame": {"agv1": "camera", "agv2": "camera"},
                "variables": [{"id": ["agv1", 0], "t_ns": self.t[10]}, {"id": ["agv2", 0], "t_ns": self.t[20]}],
                "factors": factors}

    def test_scores(self):
        a, b = self.sensor("agv1", 10), self.sensor("agv2", 20)
        r = L.rel(a, b)
        m = np.array([0.1, -0.05])
        c, s = math.cos(r[2]), math.sin(r[2])
        point = r[:2] + np.array([c * m[0] - s * m[1], s * m[0] + c * m[1]])
        v = [["agv1", 0], ["agv2", 0]]
        f = [{"kind": "sighting", "type": "PointInFrame", "vars": v, "z": point.tolist(), "offset_in_second": m.tolist(), "weight": 1.0},
             {"kind": "sighting", "type": "PointInFrame", "vars": v, "z": (point + [0.5, 0]).tolist(), "offset_in_second": m.tolist(), "weight": 0.2},
             {"kind": "sighting_heading", "type": "YawBetween", "vars": v, "z": [r[2] + math.radians(2)], "weight": 1.0},
             {"kind": "lidar", "type": "Between", "vars": v, "z": (r + [0.03, 0, math.radians(1)]).tolist(), "weight": 1.0}]
        rep = L.check(self.graph(f), self.tmp, self.tmp / "robots.json", [(0.10, 5.0)])
        key = "correct@0.1m_5deg"
        s = rep["by_kind"]["sighting"]
        self.assertEqual(s["proposed"][key]["correct"], 1)
        self.assertEqual(s["proposed"][key]["of"], 2)
        self.assertEqual(s["kept"][key], {"correct": 1, "of": 1, "fraction": 1.0})
        self.assertAlmostEqual(rep["edges"][0]["err_m"], 0.0, places=6)
        self.assertAlmostEqual(rep["edges"][1]["err_m"], 0.5, places=6)
        self.assertAlmostEqual(rep["edges"][2]["err_deg"], 2.0, places=4)
        self.assertAlmostEqual(rep["edges"][3]["err_m"], 0.03, places=6)
        self.assertEqual(rep["by_kind"]["lidar"]["kept"][key]["correct"], 1)
        self.assertEqual(rep["pairs_linked"]["by_correct_kept_edges"], ["agv1-agv2"])
        self.assertEqual(rep["pairs_possible"], 1)

    def test_unscorable_outside_truth(self):
        g = self.graph([{"kind": "lidar", "type": "Between", "vars": [["agv1", 0], ["agv2", 0]], "z": [0, 0, 0], "weight": 1.0}])
        g["variables"][0]["t_ns"] = self.t[-1] + 10**10
        rep = L.check(g, self.tmp, self.tmp / "robots.json", [(0.1, 5.0)])
        self.assertFalse(rep["edges"][0]["scorable"])
        self.assertEqual(rep["pairs_linked"]["by_correct_kept_edges"], [])


if __name__ == "__main__":
    unittest.main()
