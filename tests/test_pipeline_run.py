"""Contract checks for scenario-neutral dataset discovery and pipeline inputs."""
import json
import sys
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from mcap_ros2.writer import Writer

sys.path.insert(0, str(Path(__file__).parent))

from pipeline.adapters import resolve_topics, robot_bag
from pipeline.evaluate import window
from pipeline.run import canonical_truth, main, package_robots


class PipelineRunTests(unittest.TestCase):
    def test_reads_ordered_roster_from_run_manifest(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "manifest").mkdir()
            (root / "manifest" / "run.json").write_text(json.dumps({"robots": ["r02", "r01"]}))
            self.assertEqual(package_robots(root), ["r02", "r01"])

    def test_reads_legacy_routes_without_scenario_selection(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "manifest.json").write_text(json.dumps({"routes": {"agv102": [], "agv101": []}}))
            self.assertEqual(package_robots(root), ["agv101", "agv102"])

    def test_requires_canonical_truth_contract(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "truth_floor.csv").write_text("clock_s,slot,x_m,y_m,yaw_rad\n")
            (root / "evaluation_window.json").write_text(json.dumps({
                "evaluation_window": {"start_epoch": 10, "end_epoch": 12}
            }))
            self.assertEqual(canonical_truth(root), root.resolve())
            self.assertEqual(window(root), (10_000_000_000, 12_000_000_000))

    def test_package_optional_only_for_local_runs_with_robots_and_truth(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            truth = root / "truth"
            truth.mkdir()
            (truth / "truth_floor.csv").write_text("clock_s,slot,x_m,y_m,yaw_rad\n")
            (truth / "evaluation_window.json").write_text(json.dumps({
                "evaluation_window": {"start_epoch": 10, "end_epoch": 12}
            }))
            base = {"out": str(root / "out"), "robots": ["agv101"], "truth": str(truth), "algorithms": []}
            cfg = root / "cfg.json"
            for extra in ({}, {"only_runtime": "container"}, {"only_runtime": "vanilla"}):
                cfg.write_text(json.dumps({**base, **extra}))
                with self.assertRaises(SystemExit) as e:
                    main(cfg)
                self.assertIn("package", str(e.exception))
            cfg.write_text(json.dumps({**base, "only_runtime": "local"}))
            main(cfg)
            self.assertTrue((root / "out" / "summary.json").is_file())

    def test_sensor_bag_must_be_unambiguous(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "one.mcap").touch()
            self.assertEqual(robot_bag(root), root / "one.mcap")
            (root / "two.mcap").touch()
            with self.assertRaisesRegex(ValueError, "multiple sensor MCAPs"):
                robot_bag(root)

    def test_resolves_robot_namespaced_sensor_topics(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "sensor.mcap"
            with path.open("wb") as stream:
                writer = Writer(stream)
                schema = writer.register_msgdef("std_msgs/msg/String", "string data\n")
                writer.write_message("/agv102/run42/odom", schema, {"data": "sample"}, 1, 1)
                writer.finish()
            self.assertEqual(resolve_topics(path, ("/odom",), required=("/odom",)),
                             {"/odom": "/agv102/run42/odom"})


if __name__ == "__main__":
    unittest.main()
