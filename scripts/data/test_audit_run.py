"""audit_run detectors on synthetic streams: each fault is caught at the right level, the clean stream passes."""
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import audit_run as A  # noqa: E402

T0 = 1_800_000_000 * 10**9


def levels(items):
    return {i["check"]: i["level"] for i in items}


class StreamTest(unittest.TestCase):
    def stream(self, hz=15.0, dur=60.0, latency=0.03):
        t = T0 + (np.arange(0, dur, 1 / hz) * 1e9).astype(np.int64)
        return t, t + int(latency * 1e9)

    def test_clean_stream_passes(self):
        t, l = self.stream()
        self.assertEqual(set(levels(A.stream_checks("color", t, l, t[0], t[-1])).values()), {A.PASS})

    def gap_level(self, n):
        t, l = self.stream(); keep = np.ones(len(t), bool); keep[300:300 + n] = False
        return levels(A.stream_checks("color", t[keep], l[keep], t[0], t[-1]))["color_gaps"]

    def test_short_drop_warns(self):
        self.assertEqual(self.gap_level(10), A.WARN)                                  # ~0.7 s missing

    def test_long_drop_fails(self):
        self.assertEqual(self.gap_level(20), A.FAIL)                                  # ~1.4 s missing

    def test_clock_step_is_caught(self):
        t, l = self.stream(); t[450:] += 110_000_000                                  # camera clock jumps 110 ms
        self.assertEqual(levels(A.stream_checks("color", t, l, t[0], t[-1]))["color_clock"], A.FAIL)

    def test_backward_stamp_fails(self):
        t, l = self.stream(); t[100], t[101] = t[101], t[100]
        self.assertEqual(levels(A.stream_checks("color", t, l, t[0], t[-1]))["color_stamp_order"], A.FAIL)

    def test_late_start_coverage(self):
        t, l = self.stream()
        self.assertEqual(levels(A.stream_checks("color", t[30:], l[30:], t[0], t[-1]))["color_coverage"], A.WARN)   # 2 s
        self.assertEqual(levels(A.stream_checks("color", t[120:], l[120:], t[0], t[-1]))["color_coverage"], A.FAIL)  # 8 s


class MocapTest(unittest.TestCase):
    def track(self, offset_deg=-30.0):
        """Straight back-and-forth driving at 0.1 m/s, 120 Hz, Motive yaw = robot yaw - offset."""
        t = T0 + (np.arange(0, 120, 1 / 120) * 1e9).astype(np.int64)
        s = (t - T0) / 1e9
        x = np.where((s // 20) % 2 == 0, 0.1 * (s % 20), 2.0 - 0.1 * (s % 20))
        heading = np.pi * sum(np.clip(s - 20 * k, 0, 1) for k in range(1, 6))       # 1 s turn at each end
        raw = heading - np.radians(offset_deg)
        q = np.stack([np.zeros_like(raw), np.zeros_like(raw), np.sin(raw / 2), np.cos(raw / 2)], 1)
        return np.column_stack([t, x, np.zeros_like(x), np.full_like(x, 0.30), q])

    def test_offset_matches_manifest(self):
        G = self.track(-30.0); st = {}
        r = levels(A.gt_checks(G, None, None, st, manifest_offset=-30.0))
        self.assertEqual(r["gt_yaw_offset"], A.PASS)
        self.assertAlmostEqual(st["gt_yaw_offset_measured_deg"], -30.0, delta=0.5)

    def test_wrong_manifest_offset(self):
        G = self.track(-30.0)
        self.assertEqual(levels(A.gt_checks(G, None, None, {}, manifest_offset=-33.0))["gt_yaw_offset"], A.WARN)
        self.assertEqual(levels(A.gt_checks(G, None, None, {}, manifest_offset=-36.0))["gt_yaw_offset"], A.FAIL)

    def test_pose_jumps(self):
        G = self.track(); G[5000:5003, 1] += 0.2                                      # one glitch: in and out
        self.assertEqual(levels(A.gt_checks(G, None, None, {}))["gt_jumps"], A.WARN)
        for k in (6000, 7000, 8000):
            G[k:k + 3, 1] += 0.2
        self.assertEqual(levels(A.gt_checks(G, None, None, {}))["gt_jumps"], A.FAIL)

    def test_frozen_pose(self):
        G = self.track(); G[3000:3060, 1:] = G[3000, 1:]                              # 0.5 s
        self.assertEqual(levels(A.gt_checks(G, None, None, {}))["gt_frozen"], A.WARN)
        G[4000:4200, 1:] = G[4000, 1:]                                                # 1.7 s
        self.assertEqual(levels(A.gt_checks(G, None, None, {}))["gt_frozen"], A.FAIL)


class LidarPairsTest(unittest.TestCase):
    def scans(self, G, blocked=False):
        """17 Hz scans of a 6 x 4 m room seen from the MoCap track; blocked = only returns 0.32 m from the lidar."""
        rng = np.random.default_rng(0)
        u = rng.uniform(0, 1, 400)
        walls = np.concatenate([np.column_stack([-2 + 6 * u[:100], np.full(100, -2.0)]), np.column_stack([-2 + 6 * u[100:200], np.full(100, 2.0)]),
                                np.column_stack([np.full(100, -2.0), -2 + 4 * u[200:300]]), np.column_stack([np.full(100, 4.0), -2 + 4 * u[300:]])])
        out = []
        for t in np.arange(G[0, 0], G[-1, 0], 1e9 / 17).astype(np.int64):
            x, y = np.interp(t, G[:, 0], G[:, 1]), np.interp(t, G[:, 0], G[:, 2])
            th = np.interp(t, G[:, 0], np.unwrap(A.yaw_of(G[:, 4:8])))
            if blocked:
                a = np.linspace(-1, 1, 30); p = 0.32 * np.column_stack([np.cos(a), np.sin(a)])
            else:
                c, s = np.cos(th), np.sin(th); d = walls - [x, y]; p = d @ np.array([[c, -s], [s, c]])
            out.append((int(t), p.astype(np.float32)))
        return out

    def test_clear_lidar_passes_blocked_fails(self):
        G = MocapTest().track()
        self.assertEqual(A.lidar_pairs_check(self.scans(G), G, None, None, {})["level"], A.PASS)
        self.assertEqual(A.lidar_pairs_check(self.scans(G, blocked=True), G, None, None, {})["level"], A.FAIL)
        st = {}                                                                     # with a record window
        self.assertEqual(A.lidar_pairs_check(self.scans(G), G, int(G[100, 0]), int(G[-100, 0]), st)["level"], A.PASS)
        self.assertGreater(st["lidar_points_beyond_body_median"], 100)


class NewChecksTest(unittest.TestCase):
    def test_second_publisher_fails_rate(self):
        t = T0 + (np.arange(0, 60, 1 / 30) * 1e9).astype(np.int64)             # colour at 30 Hz = two 15 Hz sources
        self.assertEqual(levels(A.stream_checks("color", t, t + 30_000_000, t[0], t[-1]))["color_rate"], A.FAIL)

    def test_lost_frames_and_pairing(self):
        info = T0 + (np.arange(0, 60, 1 / 15) * 1e9).astype(np.int64)
        T = {"color": (list(info[::4]), []), "color_info": (list(info), []), "depth": (list(info), []), "depth_info": (list(info), [])}
        r = levels(A.camera_checks(T, {"color_info": {1}, "depth_info": {1, 2}}, {"color": {(720, 1280, "rgb8")}, "depth": {(480, 848, "16UC1")}},
                                   None, None, {}))
        self.assertEqual(r["color_complete"], A.PASS)       # 25% of frames: reported only, the rate floor judges
        self.assertEqual(r["depth_format"], A.FAIL)         # intrinsics changed mid-run
        self.assertEqual(r["color_depth_paired"], A.PASS)

    def test_tf_static_needs_lidar_imu_camera(self):
        self.assertEqual(A.tf_check({"laser_frame": 0, "imu_link": 0, "camera_link": 0}, {})["level"], A.PASS)
        self.assertEqual(A.tf_check({"laser_frame": 0}, {})["level"], A.FAIL)

    def test_run_level_clock_and_collision(self):
        g = T0 + np.arange(0, 100) * 100_000_000
        tr = lambda x: np.column_stack([g, np.full(len(g), x), np.zeros(len(g))])
        per = [("agv1", [], {"gt_receive_minus_stamp_ms": 10.0, "_track": tr(0.0)}),
               ("agv2", [], {"gt_receive_minus_stamp_ms": 150.0, "_track": tr(0.25)})]
        r = levels(A.run_level(per, Path("/nonexistent"), ["agv1", "agv2", "agv3"]))
        self.assertEqual(r["robots_present"], A.FAIL)
        self.assertEqual(r["robot_clocks"], A.FAIL)
        self.assertEqual(r["robot_separation"], A.FAIL)


class SensorFaultTest(unittest.TestCase):
    def test_fault_counts_only_when_the_bag_shows_a_gap(self):
        ev = [{"epoch": 0.0, "phase": "record", "state": "RUNNING"},
              {"epoch": 1.0, "phase": "record", "state": "GT_HOLD", "reason": "x", "sensor_fault": "external IMU callback stale"},
              {"epoch": 1.5, "phase": "record", "state": "RUNNING"}, {"epoch": 9.0, "phase": "done", "state": "DONE"}]
        lv = lambda imu: levels(A.log_checks(Path("/nonexistent"), ev, None, None, {"imu_gaps": imu}))["sensor_faults"]
        self.assertEqual(lv(A.PASS), A.PASS)
        self.assertEqual(lv(A.WARN), A.WARN)


if __name__ == "__main__":
    unittest.main()
