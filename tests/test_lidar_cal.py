"""lidar_cal: a run uses its own MoCap session's lidar heading, never a value fitted on itself."""
import json
import math
import tempfile
import unittest
from pathlib import Path

from pipeline import lidar_cal as LC

DAY = 86400.0


def cal_dir(tmp):
    d = Path(tmp)
    (d / "a.json").write_text(json.dumps({"robots": {
        "agv1": {"status": "ok", "mirror": False, "heading_deg": 178.0, "heading_rad": math.radians(178.0), "pairs": 200,
                 "runs": {"A1": {"leave_this_run_out_heading_deg": 177.5}, "A2": {"leave_this_run_out_heading_deg": 178.4}}},
        "agv2": {"status": "ok", "mirror": False, "heading_deg": 176.0, "heading_rad": math.radians(176.0), "pairs": 80,
                 "runs": {"A1": {"leave_this_run_out_heading_deg": None}}}}}))
    (d / "b.json").write_text(json.dumps({"robots": {
        "agv1": {"status": "ok", "mirror": False, "heading_deg": 181.0, "heading_rad": math.radians(181.0), "pairs": 150,
                 "runs": {"B1": {"leave_this_run_out_heading_deg": 180.6}, "B2": {"leave_this_run_out_heading_deg": 181.3}}}}}))
    (d / "sessions.json").write_text(json.dumps({"sessions": [
        {"name": "A", "file": "a.json", "valid_epoch_s": [0, 2 * DAY],
         "recording_windows_epoch_s": {"A1": [1000, 1500], "A2": [5000, 5500]}},
        {"name": "B", "file": "b.json", "valid_epoch_s": [5 * DAY, 6 * DAY],
         "recording_windows_epoch_s": {"B1": [5 * DAY + 100, 5 * DAY + 600], "B2": [5 * DAY + 900, 5 * DAY + 1400]}}]}))
    return d


class LidarCalTest(unittest.TestCase):
    def test_new_run_uses_its_sessions_pooled_value(self):
        with tempfile.TemporaryDirectory() as t:
            h = LC.heading("agv1", 9000, 9500, cal_dir(t))
            self.assertAlmostEqual(math.degrees(h["phi_rad"]), 178.0); self.assertEqual(h["session"], "A")
            h = LC.heading("agv1", 5 * DAY + 3000, 5 * DAY + 3500, cal_dir(t))
            self.assertAlmostEqual(math.degrees(h["phi_rad"]), 181.0); self.assertEqual(h["session"], "B")

    def test_contributing_run_gets_its_leave_this_run_out_value(self):
        with tempfile.TemporaryDirectory() as t:
            h = LC.heading("agv1", 1100, 1400, cal_dir(t))
            self.assertAlmostEqual(math.degrees(h["phi_rad"]), 177.5); self.assertEqual(h["left_out"], "A1")

    def test_robot_whose_only_recording_is_this_run_has_no_independent_value(self):
        with tempfile.TemporaryDirectory() as t:
            self.assertIsNone(LC.heading("agv2", 1100, 1400, cal_dir(t)))
            # ...but on another run of the same session its pooled value is independent
            self.assertAlmostEqual(math.degrees(LC.heading("agv2", 5000, 5400, cal_dir(t))["phi_rad"]), 176.0)

    def test_run_outside_every_session_or_uncovered_robot_gets_none(self):
        with tempfile.TemporaryDirectory() as t:
            self.assertIsNone(LC.heading("agv1", 3 * DAY, 3 * DAY + 500, cal_dir(t)))
            self.assertIsNone(LC.heading("agv9", 9000, 9500, cal_dir(t)))

    def test_cross_session_is_the_nearest_other_session_and_flagged(self):
        with tempfile.TemporaryDirectory() as t:
            h = LC.cross_session("agv2", 5 * DAY + 3000, 5 * DAY + 3500, cal_dir(t))
            self.assertAlmostEqual(math.degrees(h["phi_rad"]), 176.0); self.assertIn("CROSS-SESSION", h["source"])

    def test_other_sessions_fallback_pools_lidar_minus_camera(self):
        """A robot whose only recording in its session is this run gets the run-weighted lidar-minus-camera
        difference from its other sessions; the run's own session never contributes."""
        with tempfile.TemporaryDirectory() as t:
            d = cal_dir(t); cam = Path(t) / "cam"; cam.mkdir()
            for name, file, robots in (("A", "ca.json", {"agv2": 4.0}), ("B", "cb.json", {"agv2": 6.0}),
                                       ("C", "cc.json", {"agv2": 5.0})):
                (cam / file).write_text(json.dumps({"front_end": "vo", "robots": {
                    r: {"status": "ok", "mirror": False, "heading_rad": math.radians(v), "pairs": 9} for r, v in robots.items()}}))
            (d / "b.json").write_text(json.dumps({"robots": {"agv2": {
                "status": "ok", "mirror": False, "heading_rad": math.radians(180.0), "pairs": 9,
                "runs": {"B1": {}, "B2": {}, "B3": {}}}}}))
            (d / "c.json").write_text(json.dumps({"robots": {"agv2": {
                "status": "ok", "mirror": False, "heading_rad": math.radians(177.0), "pairs": 9, "runs": {"C1": {}}}}}))
            ss = json.loads((d / "sessions.json").read_text())["sessions"]
            ss.append({"name": "C", "file": "c.json", "valid_epoch_s": [8 * DAY, 9 * DAY]})
            (d / "sessions.json").write_text(json.dumps({"sessions": ss}))
            (cam / "sessions.json").write_text(json.dumps({"sessions": [
                {"name": n, "file": f, "valid_epoch_s": v} for n, f, v in
                (("A", "ca.json", [0, 2 * DAY]), ("B", "cb.json", [5 * DAY, 6 * DAY]), ("C", "cc.json", [8 * DAY, 9 * DAY]))]}))
            self.assertIsNone(LC.lidar_in_front_end("agv2", 1100, 1400, "vo", d, cam))   # only run in session A
            h = LC.lidar_in_front_end_other_sessions("agv2", 1100, 1400, "vo", d, cam)
            # B: 180 - 6 = 174 (3 runs), C: 177 - 5 = 172 (1 run) -> 173.5; session A (176 - 4 = 172) is excluded
            self.assertAlmostEqual(math.degrees(h["phi_rad"]), 173.5, places=1)
            self.assertAlmostEqual(h["spread_deg"], 1.5, places=1)
            self.assertIsNone(LC.lidar_in_front_end_other_sessions("agv2", 1100, 1400, "other_front_end", d, cam))

    def test_repository_sessions(self):
        """The committed files: each run uses its own day's session (7, 8, 10 or 11 Dec), leaving itself out."""
        s1r1 = (1796643293.29, 1796643774.26)            # S1 7 Dec run 1, a contributing recording
        h = LC.heading("agv106", *s1r1)
        self.assertEqual(h["left_out"], "S1/2026-12-07_8robots_run1"); self.assertAlmostEqual(math.degrees(h["phi_rad"]), 178.66, 2)
        s7 = (1796758276.16, 1796758756.16)              # S7 8 Dec run 1: agv103 against the corrected 8 Dec reference
        h = LC.heading("agv103", *s7)
        self.assertEqual(h["session"], "2026-12-08"); self.assertEqual(h["left_out"], "S7/2026-12-08_8robots_run1")
        self.assertAlmostEqual(math.degrees(h["phi_rad"]), 184.34, 2)
        s5 = (1796907310.89, 1796907790.89)              # S5 10 Dec run 2: agv103's rebuilt layout
        h = LC.heading("agv103", *s5); c = LC.camera_yaw("agv103", *s5)
        self.assertEqual(h["session"], "2026-12-10"); self.assertEqual(h["left_out"], "S5/2026-12-10_8robots_run2")
        self.assertAlmostEqual(math.degrees(h["phi_rad"]), 184.32, 2); self.assertAlmostEqual(math.degrees(c["phi_rad"]), 0.25, 2)
        s1r3 = (1796986218.87, 1796986698.87)            # S1 11 Dec run 3
        h = LC.heading("agv111", *s1r3)
        self.assertEqual(h["session"], "2026-12-11"); self.assertAlmostEqual(math.degrees(h["phi_rad"]), 176.70, 2)
        self.assertIsNone(LC.heading("agv111", 1796150085.74, 1796150445.74))   # 1 Dec: no session in the release

def camera_dir(tmp, front_end="rtabmap_vo"):
    """Camera (front-end) heading files with the same sessions as cal_dir: agv1 +2.0 deg pooled, A1 left out +1.5."""
    d = Path(tmp) / "cam"; d.mkdir(exist_ok=True)
    (d / "a.json").write_text(json.dumps({"front_end": front_end, "robots": {
        "agv1": {"status": "ok", "mirror": False, "heading_deg": 2.0, "heading_rad": math.radians(2.0), "pairs": 150,
                 "runs": {"A1": {"leave_this_run_out_heading_deg": 1.5}, "A2": {"leave_this_run_out_heading_deg": 2.6}}}}}))
    (d / "sessions.json").write_text(json.dumps({"sessions": [
        {"name": "A", "file": "a.json", "valid_epoch_s": [0, 2 * DAY],
         "recording_windows_epoch_s": {"A1": [1000, 1500], "A2": [5000, 5500]}}]}))
    return d


class LidarInFrontEndTest(unittest.TestCase):
    def test_lidar_minus_camera_both_left_out_for_a_contributing_run(self):
        with tempfile.TemporaryDirectory() as t:
            h = LC.lidar_in_front_end("agv1", 1100, 1400, "rtabmap_vo", cal_dir(t), camera_dir(t))
            self.assertAlmostEqual(math.degrees(h["phi_rad"]), 177.5 - 1.5)
            self.assertAlmostEqual(math.degrees(h["camera_yaw_rad"]), 1.5)
            self.assertIn("leave-A1-out", h["source"])

    def test_no_value_without_both_calibrations_or_for_another_front_end(self):
        with tempfile.TemporaryDirectory() as t:
            self.assertIsNone(LC.lidar_in_front_end("agv2", 5000, 5400, "rtabmap_vo", cal_dir(t), camera_dir(t)))
            self.assertIsNone(LC.lidar_in_front_end("agv1", 1100, 1400, "orbslam3", cal_dir(t), camera_dir(t)))

    def test_repository_camera_sessions(self):
        """Committed camera files: S1 7 Dec run 1 uses the 7 Dec values with that run left out."""
        s1r1 = (1796643293.29, 1796643774.26)
        lid, cam = LC.heading("agv111", *s1r1), LC.camera_yaw("agv111", *s1r1)
        self.assertEqual(cam["left_out"], "S1/2026-12-07_8robots_run1")
        h = LC.lidar_in_front_end("agv111", *s1r1, "rtabmap_vo")
        self.assertAlmostEqual(h["phi_rad"], (lid["phi_rad"] - cam["phi_rad"]) % (2 * math.pi))
        self.assertLess(abs(math.degrees(cam["phi_rad"])), 6.0)   # a hand-mounted camera, a few degrees at most


if __name__ == "__main__":
    unittest.main()
