"""Contract checks for shared camera timestamps and optional AprilTag preprocessing."""
import json
import numpy as np
import sys
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).parent))

from pipeline import inputs, vio_input
from pipeline.adapters.openvins import DEFAULTS, patch_config
from pipeline.adapters import wheel_odom_reint


class SharedInputTests(unittest.TestCase):
    def test_openvins_imu_chain_contains_required_neutral_intrinsics(self):
        chain = vio_input.build_imu_chain_config({
            "accelerometer_noise_density": 0.01,
            "accelerometer_random_walk": 0.02,
            "gyroscope_noise_density": 0.03,
            "gyroscope_random_walk": 0.04,
            "update_rate": 219.8,
        })["imu0"]

        identity = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
        zeros = [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]]
        self.assertEqual(chain["Tw"], identity)
        self.assertEqual(chain["R_IMUtoGYRO"], identity)
        self.assertEqual(chain["Ta"], identity)
        self.assertEqual(chain["R_IMUtoACC"], identity)
        self.assertIsNot(chain["Tw"], chain["R_IMUtoGYRO"])
        self.assertIsNot(chain["Tw"], chain["Ta"])
        self.assertIsNot(chain["Tw"], chain["R_IMUtoACC"])
        self.assertEqual(chain["Tg"], zeros)
        self.assertEqual(chain["update_rate"], 219.8)
        self.assertEqual(chain["gyroscope_noise_density"], 0.03)

    def test_openvins_config_patch_keeps_comments_separated_from_values(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            template = root / "template.yaml"
            output = root / "output.yaml"
            template.write_text(
                "use_stereo: true # stereo tracking\n"
                "calib_cam_timeoffset: false # optimize time offset\n"
                "max_cameras: 2\n"
            )

            patch_config(template, output, {"use_stereo": "false", "max_cameras": "1"})

            self.assertEqual(
                output.read_text(),
                "use_stereo: 0 # stereo tracking\n"
                "calib_cam_timeoffset: 0 # optimize time offset\n"
                "max_cameras: 1\n",
            )

    def test_openvins_enables_dynamic_initialization_by_default(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            template = root / "template.yaml"
            output = root / "output.yaml"
            template.write_text("init_dyn_use: 0 # use dynamic initialization\n")

            patch_config(template, output, {"init_dyn_use": DEFAULTS["init_dyn_use"]})

            self.assertEqual(output.read_text(), "init_dyn_use: 1 # use dynamic initialization\n")

    def test_openvins_uses_fixed_kalibr_camera_calibration_by_default(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            template = root / "template.yaml"
            output = root / "output.yaml"
            template.write_text(
                "calib_cam_extrinsics: true\n"
                "calib_cam_intrinsics: true\n"
                "calib_cam_timeoffset: true\n"
            )

            calibration_defaults = {
                key: DEFAULTS[key]
                for key in ("calib_cam_extrinsics", "calib_cam_intrinsics", "calib_cam_timeoffset")
            }
            patch_config(template, output, calibration_defaults)

            self.assertEqual(
                output.read_text(),
                "calib_cam_extrinsics: 0\n"
                "calib_cam_intrinsics: 0\n"
                "calib_cam_timeoffset: 0\n",
            )

    def test_prepare_imu_preserves_all_six_axes_and_drops_duplicate_timestamps(self):
        samples = [
            (1_000_000_000, 1, 2, 3, 4, 5, 6),
            (1_000_000_000, 7, 8, 9, 10, 11, 12),
            (1_010_000_000, 13, 14, 15, 16, 17, 18),
        ]
        with patch("pipeline.inputs.imu_clean.notch", side_effect=lambda _t, x, _fs: (x, [])) as notch:
            t_ns, raw, notched, fs, lines, dropped = inputs.prepare_imu(samples)

        self.assertEqual(t_ns.tolist(), [1_000_000_000, 1_010_000_000])
        self.assertEqual(raw.shape, (2, 6))
        self.assertEqual(raw.tolist(), [[1, 2, 3, 4, 5, 6], [13, 14, 15, 16, 17, 18]])
        self.assertEqual(notched.shape, (2, 6))
        self.assertAlmostEqual(fs, 100.0)
        self.assertEqual(lines, [])
        self.assertEqual(dropped, 1)
        self.assertEqual(notch.call_args.args[1].shape, (2, 6))

    def test_robot_tag_pose_recovers_known_range_and_cube_centre(self):
        cv2 = __import__("cv2")
        if not hasattr(cv2, "aruco"):
            self.skipTest("OpenCV without aruco")
        aruco = cv2.aruco
        dictionary = aruco.getPredefinedDictionary(aruco.DICT_APRILTAG_36h11)
        draw = getattr(aruco, "generateImageMarker", None) or aruco.drawMarker
        # tag 105, 7.6 cm black square, square-on at 0.5 m in a 640x480 rectified camera (fx = 385 px):
        # 0.076 m * 385 / 0.5 = 58.5 px; render the 8-cell code at 4x and scale into place with a white border.
        fx, cx, cy, z = 385.0, 320.0, 240.0, 0.5
        px = 0.076 * fx / z
        code = draw(dictionary, 105, 400)
        img = np.full((480, 640), 255, np.uint8)
        dst = np.array([[cx - px / 2, cy - px / 2], [cx + px / 2, cy - px / 2],
                        [cx + px / 2, cy + px / 2], [cx - px / 2, cy + px / 2]], np.float32)
        H = cv2.getPerspectiveTransform(np.array([[0, 0], [400, 0], [400, 400], [0, 400]], np.float32), dst)
        warped = cv2.warpPerspective(code, H, (640, 480), flags=cv2.INTER_AREA, borderValue=255)
        mask = cv2.warpPerspective(np.full((400, 400), 255, np.uint8), H, (640, 480)) > 0
        img[mask] = warped[mask]
        img = cv2.resize(cv2.resize(img, (1280, 960), interpolation=cv2.INTER_CUBIC), (640, 480), interpolation=cv2.INTER_AREA)
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "rgb").mkdir()
            ns = 1_000_000_000
            cv2.imwrite(str(root / "rgb" / f"{ns}.png"), cv2.cvtColor(img, cv2.COLOR_GRAY2BGR))
            (root / "pairs.txt").write_text(f"1.000000000 rgb/{ns}.png depth/{ns}.png\n")
            (root / "calibration.txt").write_text(f"{fx} {fx} {cx} {cy} 640 480\n")
            inputs.write_host_pairs(root, {"slope_ppm": 0.0, "anchor_header_ns": ns})
            out = root / "tags.jsonl"
            inputs.detect_apriltags(root, out, {"apriltag": {"enabled": True}})
            det = json.loads(out.read_text().splitlines()[0])["detections"]
        self.assertEqual([d["id"] for d in det], [105])
        pose = det[0]["pose"]
        self.assertAlmostEqual(pose["range_m"], 0.5, delta=0.015)      # 3 %: ~1 px corner error at 58 px
        self.assertGreater(abs(pose["normal_cam"][2]), 0.98)          # square-on face
        behind = np.array(pose["cube_centre_cam_m"]) - np.array(pose["t_cam_m"])
        self.assertAlmostEqual(float(np.linalg.norm(behind)), 0.0495, places=4)      # 4.95 cm behind the face
        self.assertGreater(pose["cube_centre_cam_m"][2], pose["t_cam_m"][2])         # ... away from the camera

    def test_tag_range_comes_from_registered_depth(self):
        # tag-size PnP says 0.50 m; the depth image says the face is 0.55 m away -> range from depth, bearing kept
        t = np.array([0.02, 0.0, 0.50])
        corners = np.array([[290, 210], [350, 210], [350, 270], [290, 270]], float)
        depth = np.zeros((480, 640), np.uint16); depth[200:280, 280:360] = 550
        k, frac = inputs.depth_range_scale(depth, corners, t)
        self.assertAlmostEqual(k * t[2], 0.55, places=6); self.assertEqual(frac, 1.0)
        k, frac = inputs.depth_range_scale(np.zeros((480, 640), np.uint16), corners, t)
        self.assertIsNone(k); self.assertEqual(frac, 0.0)                       # no depth -> tag-size fallback

    def test_apriltag_is_enabled_by_default(self):
        self.assertEqual(inputs.preprocessing_config(), {
            "apriltag": {"enabled": True, "every_n_frames": 1, "robot_tag_ids": [100, 199],
                         "tag_size_m": 0.076, "cube_half_width_m": 0.0495,
                         "landmark_tag_ids": [0, 99], "landmark_tag_size_m": 0.077}
        })

    def test_host_pairs_preserve_camera_identity_and_apply_clock_fit_once(self):
        with TemporaryDirectory() as tmp:
            rgbd = Path(tmp)
            camera_ns = 1_000_000_000
            (rgbd / "pairs.txt").write_text(
                f"1.000000000 rgb/{camera_ns}.png depth/{camera_ns}.png\n"
                "2.000000000 rgb/2000000000.png depth/2000000000.png\n"
            )
            clock = {"slope_ppm": 100.0, "anchor_header_ns": camera_ns}

            host_pairs = inputs.write_host_pairs(rgbd, clock)
            mapping = inputs.host_stamps_by_camera(rgbd)

            self.assertEqual(len(host_pairs), 2)
            self.assertEqual(mapping[camera_ns], camera_ns)
            self.assertEqual(mapping[2_000_000_000], 2_000_100_000)
            self.assertIn(f"{camera_ns}.png", host_pairs[0])

    def test_host_time_adds_kalibr_shift_after_drift(self):
        clock = {"slope_ppm": 100.0, "anchor_header_ns": 1_000_000_000}
        self.assertEqual(inputs.to_host(2_000_000_000, clock), 2_000_100_000)          # older inputs: no shift
        clock["camera_time_shift_ns"] = -22_000_000                                     # t_imu = t_cam + shift
        self.assertEqual(inputs.to_host(2_000_000_000, clock), 2_000_100_000 - 22_000_000)

    def test_camera_time_shift_comes_from_registry_candidate(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "c").mkdir()
            (root / "c" / "cand.yaml").write_text("timeshift_cam_imu_s: -0.021429443\n")
            (root / "k.yaml").write_text("cam0:\n  timeshift_cam_imu: -0.0223\n")
            (root / "robots.json").write_text(json.dumps({"robots": {
                "a": {"kalibr": "c/cand.yaml"}, "b": {"kalibr": "k.yaml"}, "c": {"kalibr": None}}}))
            get = lambda r: inputs.camera_time_shift(r, root / "robots.json", root)
            self.assertEqual(get("a"), {"camera_time_shift_ns": -21_429_443, "camera_time_shift_source": "c/cand.yaml"})
            self.assertEqual(get("b")["camera_time_shift_ns"], -22_300_000)
            self.assertEqual(get("c"), {"camera_time_shift_ns": 0, "camera_time_shift_source": None})

    def test_cached_inputs_take_the_shift_without_reexport(self):
        with TemporaryDirectory() as tmp:
            d = Path(tmp); rgbd = d / "rgbd"; rgbd.mkdir()
            (rgbd / "pairs.txt").write_text("1.000000000 rgb/1000000000.png depth/1000000000.png\n")
            clock = {"slope_ppm": 0.0, "anchor_header_ns": 1_000_000_000}
            (d / "clock.json").write_text(json.dumps(clock))
            inputs.write_host_pairs(rgbd, clock)
            (d / "apriltags.jsonl").write_text(json.dumps(
                {"frame_index": 0, "camera_stamp_ns": 1_000_000_000, "host_stamp_ns": 1_000_000_000, "detections": []}) + "\n")
            shift = {"camera_time_shift_ns": -25_000_000, "camera_time_shift_source": "x.yaml"}
            with patch.object(inputs, "camera_time_shift", return_value=shift):
                out = inputs.apply_camera_time_shift(d, "agv0")
                self.assertEqual(inputs.apply_camera_time_shift(d, "agv0"), out)          # idempotent
            self.assertEqual(inputs.host_stamps_by_camera(rgbd)[1_000_000_000], 975_000_000)
            self.assertEqual(json.loads((d / "apriltags.jsonl").read_text())["host_stamp_ns"], 975_000_000)
            self.assertEqual(json.loads((d / "clock.json").read_text())["camera_time_shift_ns"], -25_000_000)

    @staticmethod
    def _rgbd_with_depth(root, valid):
        import cv2
        rgbd = Path(root) / "rgbd"; (rgbd / "depth").mkdir(parents=True)
        lines = []
        for i, v in enumerate(valid):
            ns = 1_000_000_000 + i * 33_000_000
            z = np.zeros((10, 10), np.uint16); z.flat[:int(round(v * 100))] = 1000
            cv2.imwrite(str(rgbd / "depth" / f"{ns}.png"), z)
            lines.append(f"{ns // 10**9}.{ns % 10**9:09d} rgb/{ns}.png depth/{ns}.png")
        (rgbd / "pairs.txt").write_text("\n".join(lines) + "\n")
        (rgbd / "export.json").write_text(json.dumps({"pairs": len(lines)}))
        return rgbd

    def test_depth_warmup_drops_only_leading_pairs_and_their_tags(self):
        with TemporaryDirectory() as tmp:
            rgbd = self._rgbd_with_depth(tmp, [0.0, 0.05, 0.5, 0.5, 0.05, 0.5, 0.5, 0.5])
            rec = inputs.trim_depth_warmup(rgbd)
            self.assertEqual(rec["dropped_leading_pairs"], 2)                       # mid-run 0.05 kept
            self.assertEqual(len((rgbd / "pairs.txt").read_text().split("\n")) - 1, 6)
            self.assertEqual(len((rgbd / "pairs.untrimmed.txt").read_text().split("\n")) - 1, 8)
            self.assertEqual(json.loads((rgbd / "export.json").read_text())["pairs"], 6)
            self.assertEqual(inputs.trim_depth_warmup(rgbd), rec)                    # idempotent
            tags = Path(tmp) / "apriltags.jsonl"
            tags.write_text("".join(json.dumps({"camera_stamp_ns": 1_000_000_000 + i * 33_000_000}) + "\n"
                                    for i in range(8)))
            self.assertEqual(inputs.drop_tags_before(tags, rec["first_kept_camera_ns"]), 2)

    def test_depth_warmup_is_a_no_op_on_normal_starts_and_rejects_dead_depth(self):
        with TemporaryDirectory() as tmp:
            rgbd = self._rgbd_with_depth(tmp, [0.3, 0.5, 0.5, 0.5])
            self.assertEqual(inputs.trim_depth_warmup(rgbd)["dropped_leading_pairs"], 0)
            self.assertFalse((rgbd / "pairs.untrimmed.txt").exists())
        with TemporaryDirectory() as tmp:
            rgbd = self._rgbd_with_depth(tmp, [0.0] * 310 + [0.5] * 400)
            with self.assertRaisesRegex(ValueError, "not a warm-up"):
                inputs.trim_depth_warmup(rgbd)

    def test_apriltag_can_be_disabled_without_aruco_module(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            output = root / "apriltags.jsonl"
            output.write_text("stale\n")
            with patch.dict(sys.modules, {"cv2": SimpleNamespace()}):
                result = inputs.detect_apriltags(
                    root, output, {"apriltag": {"enabled": False}}
                )

            self.assertFalse(output.exists())
            self.assertFalse(result["enabled"])

    def test_enabled_apriltag_records_sampled_frames_including_empty_detections(self):
        class FakeDetector:
            def detectMarkers(self, _image):
                return [], None, []

        fake_aruco = SimpleNamespace(
            DICT_APRILTAG_36h11=1,
            getPredefinedDictionary=lambda _family: object(),
            DetectorParameters=lambda: object(),
            ArucoDetector=lambda _dictionary, _parameters: FakeDetector(),
        )
        fake_cv2 = SimpleNamespace(
            aruco=fake_aruco, IMREAD_COLOR=1, COLOR_BGR2GRAY=2,
            imread=lambda *_args: object(), cvtColor=lambda image, _code: image,
        )
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "rgb").mkdir()
            lines = []
            for camera_ns in (1_000_000_000, 2_000_000_000, 3_000_000_000):
                (root / "rgb" / f"{camera_ns}.png").touch()
                lines.append(
                    f"{camera_ns // 10**9}.000000000 rgb/{camera_ns}.png depth/{camera_ns}.png"
                )
            (root / "pairs.txt").write_text("\n".join(lines) + "\n")
            (root / "calibration.txt").write_text("385.0 385.0 320.0 240.0 640 480\n")
            clock = {"slope_ppm": 0.0, "anchor_header_ns": 1_000_000_000}
            inputs.write_host_pairs(root, clock)
            output = root / "tags.jsonl"

            with patch.dict(sys.modules, {"cv2": fake_cv2}):
                result = inputs.detect_apriltags(
                    root, output,
                    {"apriltag": {"enabled": True, "every_n_frames": 2}},
                )

            rows = [json.loads(line) for line in output.read_text().splitlines()]
            self.assertEqual([row["frame_index"] for row in rows], [0, 2])
            self.assertEqual([row["host_stamp_ns"] for row in rows], [1_000_000_000, 3_000_000_000])
            self.assertEqual([row["detections"] for row in rows], [[], []])
            self.assertEqual(result["frames_sampled"], 2)
            self.assertEqual(result["detections"], 0)

    def test_enabled_apriltag_supports_legacy_opencv_detector_api(self):
        calls = []
        fake_aruco = SimpleNamespace(
            DICT_APRILTAG_36h11=1,
            getPredefinedDictionary=lambda _family: object(),
            DetectorParameters_create=lambda: object(),
            detectMarkers=lambda image, dictionary, parameters: (calls.append(parameters) or [], None, []),
        )
        fake_cv2 = SimpleNamespace(
            aruco=fake_aruco, IMREAD_COLOR=1, COLOR_BGR2GRAY=2,
            imread=lambda *_args: object(), cvtColor=lambda image, _code: image,
        )
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "rgb").mkdir()
            camera_ns = 1_000_000_000
            (root / "rgb" / f"{camera_ns}.png").touch()
            (root / "pairs.txt").write_text(
                f"1.000000000 rgb/{camera_ns}.png depth/{camera_ns}.png\n"
            )
            (root / "calibration.txt").write_text("385.0 385.0 320.0 240.0 640 480\n")
            inputs.write_host_pairs(root, {"slope_ppm": 0.0, "anchor_header_ns": camera_ns})
            output = root / "tags.jsonl"

            with patch.dict(sys.modules, {"cv2": fake_cv2}):
                result = inputs.detect_apriltags(root, output, {"apriltag": {"enabled": True}})

            self.assertTrue(result["enabled"])
            self.assertEqual(result["frames_sampled"], 1)
            self.assertEqual(len(calls), 1)

    def test_cached_inputs_can_disable_apriltag_without_rebuilding_shared_data(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            robot_dir = root / "robot"
            robot_dir.mkdir()
            bag = robot_dir / "sensor.mcap"
            bag.touch()
            cache = root / "inputs"
            (cache / "rgbd").mkdir(parents=True)
            (cache / "topic_map.json").write_text("{}")
            (cache / "clock.json").write_text(json.dumps({
                "slope_ppm": 0.0, "anchor_header_ns": 1_000_000_000
            }))
            (cache / "imu.npz").touch()
            (cache / "odom_reint.tum").touch()
            (cache / "rgbd" / "calibration.txt").touch()
            (cache / "rgbd" / "export.json").write_text("{}")
            (cache / "rgbd" / "pairs.txt").write_text("")
            (cache / "apriltags.jsonl").write_text("stale\n")
            stat = bag.stat()
            source = {"path": str(bag.resolve()), "size_bytes": stat.st_size, "mtime_ns": stat.st_mtime_ns}
            info = {
                "source": source,
                "preprocessing": {"apriltag": {"enabled": True, "every_n_frames": 10}},
            }
            (cache / "inputs.json").write_text(json.dumps(info))

            with patch("pipeline.inputs.robot_bag", return_value=bag):
                result = inputs.build(
                    robot_dir, "robot", cache,
                    {"apriltag": {"enabled": False, "every_n_frames": 10}},
                )

            self.assertFalse((cache / "apriltags.jsonl").exists())
            self.assertTrue((cache / "rgbd" / "pairs_host.txt").is_file())
            self.assertFalse(result["apriltags"]["enabled"])
            self.assertFalse(json.loads((cache / "inputs.json").read_text())["preprocessing"]
                             ["apriltag"]["enabled"])

    def test_removed_wheel_odom_adapter_is_refused_with_its_replacement(self):
        from pipeline import adapters
        with self.assertRaisesRegex(ValueError, "wheel_odom_reint"):
            adapters.load("wheel_odom")

    def test_wheel_odom_reads_shared_reintegrated_trajectory(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            out = root / "results" / "wheel_odom_reint" / "robot"
            inp = root / "results" / "inputs" / "robot"
            inp.mkdir(parents=True)
            (inp / "odom_reint.tum").write_text(
                "1.250000000 1 2 0 0 0 0 1\n"
            )
            with patch("pipeline.adapters.wheel_odom_reint.shared.build") as build, \
                    patch("pipeline.adapters.wheel_odom_reint.tum.write") as write:
                result = wheel_odom_reint.run(Path(tmp) / "robot", "robot", out, {
                    "preprocessing": {"apriltag": {"enabled": False}}
                })

            build.assert_called_once_with(
                Path(tmp) / "robot", "robot", inp,
                {"apriltag": {"enabled": False}},
            )
            self.assertEqual(result, {"poses": 1})
            self.assertEqual(write.call_args.args[1], [(1_250_000_000, 1, 2, 0, 0, 0, 0, 1)])


if __name__ == "__main__":
    unittest.main()
