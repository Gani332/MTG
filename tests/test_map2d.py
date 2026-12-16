"""map2d: a trajectory equal to MoCap (up to a rigid SE(2)) gives a zero-error map; a heading error does not."""
import json
import math
import tempfile
import unittest
from pathlib import Path

import numpy as np

from pipeline import evaluate as E, map2d as M, tum

ROBOT = "agv100"
T0 = 1_800_000_000 * 10**9


def scene(tmp, yaw_bias=0.0, shift=(0.0, 0.0, 0.0)):
    """Robot drives a 1 m circle for 60 s in a square room; returns paths for map2d.score."""
    tmp = Path(tmp)
    reg = json.loads((M.REPO / "publication/pipeline/robots.json").read_text())
    t = T0 + np.arange(0, 60_000_000_000, 10_000_000, dtype=np.int64)          # MoCap 100 Hz
    a = (t - T0) / 1e9 * 2 * math.pi / 30
    yaw = a + math.pi / 2
    piv = np.stack([np.cos(a), np.sin(a)], 1)
    truth = tmp / "truth"; truth.mkdir()
    with open(truth / "truth_floor.csv", "w") as f:
        f.write("clock_s,scenario_s,slot,x_m,y_m,yaw_rad\n")
        for k in range(len(t)):
            f.write(f"{t[k] // 10**9}.{t[k] % 10**9:09d},0,{ROBOT},{piv[k, 0]:.9f},{piv[k, 1]:.9f},{yaw[k]:.9f}\n")
    (truth / "evaluation_window.json").write_text(json.dumps(
        {"evaluation_window": {"start_epoch": (T0 + 5e9) / 1e9, "end_epoch": (T0 + 55e9) / 1e9}}))
    arms = E.reference_arms(reg, ROBOT, truth)   # the offset the scorer uses for this recording's date
    # estimate in the camera frame, optionally rigidly moved and with a heading bias that grows over time
    cam, _ = M.to_base(piv, yaw, [0.0, 0.0], arms["camera"])
    eyaw = yaw + yaw_bias * (t - T0) / 60e9
    R = M.rot(np.array(shift[2]))
    exy = cam @ R.T + np.array(shift[:2]); eyaw = eyaw + shift[2]
    rows = [(int(t[k]), exy[k, 0], exy[k, 1], 0.0, *tum.yaw_to_quat(eyaw[k])) for k in range(0, len(t), 5)]
    traj = tmp / "traj"
    tum.write(traj, rows, {"algorithm": "test", "robot": ROBOT, "frame": "camera", "up_axis": [0, 0, 1],
                           "forward_axis": [1, 0, 0], "metric": True, "planar": True})
    # 10 Hz scans of a 6 m square room, computed from the true base pose and the calibrated lidar mount
    cal = json.loads(M.DEFAULT_CAL.read_text())["robots"][ROBOT]
    mount = np.asarray(reg["cad_base_to_sensor"]["laser"]["xyz"][:2])
    ts = T0 + np.arange(0, 60_000_000_000, 100_000_000, dtype=np.int64)
    n_beams = 360; ang = np.linspace(-math.pi, math.pi, n_beams, endpoint=False)
    ranges = np.zeros((len(ts), n_beams), np.float32)
    bxy, byaw = M.to_base(piv, yaw, [0.0, 0.0], arms["base"])
    for k, tk in enumerate(ts):
        j = min(int((tk - T0) // 10_000_000), len(t) - 1)
        heading = byaw[j] + cal["heading_rad"]
        origin = bxy[j] + M.rot(np.array(byaw[j])) @ mount
        b = heading + (-ang if cal["mirror"] else ang)
        d = np.stack([np.cos(b), np.sin(b)], 1)
        with np.errstate(divide="ignore"):
            tx = np.where(d[:, 0] > 0, (3 - origin[0]) / d[:, 0], (-3 - origin[0]) / d[:, 0])
            ty = np.where(d[:, 1] > 0, (3 - origin[1]) / d[:, 1], (-3 - origin[1]) / d[:, 1])
        ranges[k] = np.minimum(np.abs(tx), np.abs(ty))
    np.savez(tmp / "scans.npz", t_ns=ts, ranges=ranges, angle_min=np.float64(-math.pi),
             angle_increment=np.float64(2 * math.pi / n_beams))
    return traj, truth, M.REPO / "publication/pipeline/robots.json", tmp / "scans.npz"


class Map2DTest(unittest.TestCase):
    def test_truth_equivalent_trajectory_gives_zero_error(self):
        with tempfile.TemporaryDirectory() as d:
            r = M.score(*scene(d, shift=(2.0, -1.0, 0.7)), out=Path(d) / "out", rmax=8.0)
            self.assertEqual(r["status"], "ok")
            self.assertLess(r["point_error_m"]["rmse"], 0.005)
            self.assertGreater(r["occupancy_iou_5cm"], 0.95)

    def test_heading_drift_degrades_the_map(self):
        with tempfile.TemporaryDirectory() as d:
            r = M.score(*scene(d, yaw_bias=math.radians(10)), out=Path(d) / "out", rmax=8.0)
            self.assertGreater(r["point_error_m"]["rmse"], 0.1)
            self.assertLess(r["occupancy_iou_5cm"], 0.8)


if __name__ == "__main__":
    unittest.main()
