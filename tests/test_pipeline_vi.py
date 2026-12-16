"""Tests for the shared ORB-SLAM3 RGB-D-inertial code (pipeline.orbslam3_vi) and the extrinsic sensitivity experiment."""
import json
import math
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import yaml

from pipeline import orbslam3_vi as VI
from pipeline.experiments import extrinsic_sensitivity as ES

T_IC_FILE = np.array([[-0.999951, -0.006991, -0.007036, -0.018526],
                 [-0.00667, -0.051115, 0.99867, 0.206551],
                 [-0.007341, 0.998668, 0.051066, 0.015614],
                 [0.0, 0.0, 0.0, 1.0]])
T_IC = VI.orthonormal(T_IC_FILE)                       # as load_calibration returns it
NOISE = {"gyroscope_noise_density": 1e-3, "accelerometer_noise_density": 2e-2, "gyroscope_random_walk": 1e-6,
         "accelerometer_random_walk": 2e-5, "update_rate": 217.6}


def calib_tree(root, robot="agv999", noise=True):
    (root / "ext_imu" / robot).mkdir(parents=True)
    (root / "ext_imu" / robot / "T.yaml").write_text(yaml.safe_dump(
        {"T_imu_cam": {"matrix": T_IC_FILE.tolist()}, "timeshift_cam_imu_s": -0.0224}))
    if noise:
        (root / "ext_imu" / robot / "imu.yaml").write_text(yaml.safe_dump(NOISE))
    reg = {"robots": {robot: {"kalibr": f"ext_imu/{robot}/T.yaml",
                              "imu_noise": f"ext_imu/{robot}/imu.yaml" if noise else None}}}
    (root / "robots.json").write_text(json.dumps(reg))
    return root / "robots.json"


class Calibration(unittest.TestCase):
    def test_loads_extrinsic_shift_and_noise_from_registry(self):
        with TemporaryDirectory() as tmp:
            reg = calib_tree(Path(tmp))
            T, s, n, src = VI.load_calibration("agv999", {"calib_root": tmp}, reg)
        np.testing.assert_allclose(T, T_IC, atol=1e-12); self.assertAlmostEqual(s, -0.0224)
        np.testing.assert_allclose(T[:3, :3] @ T[:3, :3].T, np.eye(3), atol=1e-12)
        self.assertEqual(n["update_rate"], 217.6); self.assertIn("T.yaml", src["kalibr"])

    def test_robot_without_noise_model_is_blocked(self):
        with TemporaryDirectory() as tmp:
            reg = calib_tree(Path(tmp), noise=False)
            with self.assertRaises(SystemExit):
                VI.load_calibration("agv999", {"calib_root": tmp}, reg)


class Perturbation(unittest.TestCase):
    def test_one_parameter_at_a_time(self):
        T, s = VI.perturb(T_IC, -0.02, {"translation_m": ["z", 0.01]})
        np.testing.assert_allclose(T[:3, 3] - T_IC[:3, 3], [0, 0, 0.01]); np.testing.assert_allclose(T[:3, :3], T_IC[:3, :3])
        T, s2 = VI.perturb(T_IC, -0.02, {"time_s": 0.005})
        np.testing.assert_allclose(T, T_IC); self.assertAlmostEqual(s2, -0.015)
        T, _ = VI.perturb(T_IC, 0.0, {"rotation_rad": ["x", math.radians(1)]})
        np.testing.assert_allclose(T[:3, 3], T_IC[:3, 3])
        ang = math.degrees(math.acos((np.trace(T[:3, :3] @ T_IC[:3, :3].T) - 1) / 2))
        self.assertAlmostEqual(ang, 1.0, places=6)

    def test_camera_pose_conversion_cancels_the_extrinsic(self):
        # the same camera trajectory, reported as IMU-body poses under two different extrinsics, must convert back
        # to the same camera poses: a perturbation cannot change the score through the reporting frame
        Tc = np.eye(4); Tc[:3, 3] = [1.0, 2.0, 0.3]
        host = [1_000_000_000]
        out = []
        for T in (T_IC, VI.perturb(T_IC, 0.0, {"translation_m": ["y", 0.02]})[0]):
            Twb = Tc @ np.linalg.inv(T)
            q = VI.R_to_quat(Twb[:3, :3])
            with TemporaryDirectory() as tmp:
                f = Path(tmp) / "t.txt"
                f.write_text(f"{1e9:.6f} {Twb[0,3]} {Twb[1,3]} {Twb[2,3]} {q[0]} {q[1]} {q[2]} {q[3]}\n")
                rows, _ = VI.camera_rows(f, host, 0.0, T)
            out.append(np.array(rows[0][1:4]))
        np.testing.assert_allclose(out[0], [1.0, 2.0, 0.3], atol=1e-9); np.testing.assert_allclose(out[1], out[0], atol=1e-9)


class Experiment(unittest.TestCase):
    def test_case_grid(self):
        c = ES.cases({"axes": ["z"], "translation_mm": [-20, 20], "rotation_deg": [1], "time_ms": [5]}, 2, 1)
        names = [x[0] for x in c]
        self.assertEqual(names, ["unperturbed_r1", "unperturbed_r2", "tz-20mm_r1", "tz+20mm_r1", "yaw+1deg_r1",
                                 "time+5ms_r1"])
        self.assertEqual(c[2][3], {"translation_m": ["z", -0.02]})

    def test_summary_is_rebuilt_from_disk(self):
        with TemporaryDirectory() as tmp:
            cfg = {"out": tmp, "robots": ["agv999"], "method": "orbslam3_vi", "repeats": 2, "case_repeats": 1,
                   "grid": {"axes": ["x"], "translation_mm": [5], "rotation_deg": [], "time_ms": []}}
            for case, ate in (("unperturbed_r1", 0.011), ("unperturbed_r2", 0.012), ("tx+5mm_r1", 0.013)):
                d = Path(tmp) / "agv999" / case / "eval"; d.mkdir(parents=True)
                (d / "result.json").write_text(json.dumps({"headline": {"ate_rmse_m": ate, "coverage": 0.9}}))
            rows = ES.summarise(cfg)
            self.assertEqual([r["ate_mm"] for r in rows], [11.0, 12.0, 13.0])
            self.assertIn("translation x", (Path(tmp) / "results.md").read_text())


if __name__ == "__main__":
    unittest.main()
