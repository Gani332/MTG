"""voxel3d: poses equal to MoCap (up to one rigid SE(2)) give the reference voxel map; a heading drift does not;
the camera mount follows robots.json (upside-down D455) and the RealSense depth -> colour offset."""
import json
import math
import tempfile
import unittest
from pathlib import Path

import numpy as np

from pipeline import evaluate as E, map2d as M, voxel3d as V
from test_map2d import ROBOT
from test_occgrid import layout

K = (40.0, 40.0, 31.5, 23.5, 64, 48)
EXPORT = {"depth_to_color_extrinsics": {"translation_m": [-0.059, 0.0, 0.0]}}


def room_depth_mm(origin, dirs):
    """Depth along unit rays dirs (N,3) from origin: 6 m square room (walls x, y = +-3, 2 m high), floor z = 0,
    and a 0.6 m cube centred at (1.8, 0, 0.3) so the map is three-dimensional."""
    best = np.full(len(dirs), np.inf)
    with np.errstate(divide="ignore", invalid="ignore"):
        for axis, value in ((0, 3), (0, -3), (1, 3), (1, -3), (2, 0)):
            s = (value - origin[axis]) / dirs[:, axis]
            p = origin + dirs * s[:, None]
            ok = (s > 0) & (p[:, 2] >= -1e-6) & (p[:, 2] <= 2.0) & (np.abs(p[:, 0]) <= 3) & (np.abs(p[:, 1]) <= 3)
            best = np.where(ok & (s < best), s, best)
        lo, hi = np.array([1.5, -0.3, 0.0]), np.array([2.1, 0.3, 0.6])
        t1, t2 = (lo - origin) / dirs, (hi - origin) / dirs
        tn, tf = np.nanmax(np.minimum(t1, t2), 1), np.nanmin(np.maximum(t1, t2), 1)
        cube = (tn <= tf) & (tn > 0)
        best = np.where(cube & (tn < best), tn, best)
    return best


def add_rgbd(inputs, truth, reg_path):
    """5 Hz depth images (registered to colour) rendered at the MoCap base poses with voxel3d's own mount."""
    import cv2
    reg = json.loads(Path(reg_path).read_text())
    arms = reg["robots"][ROBOT]["lever_arm_from_pivot_m"]
    tg, gxy, gyaw = E.load_truth(truth, ROBOT)
    gxy, gyaw = M.to_base(gxy, gyaw, [0.0, 0.0], arms["base"])
    Rc, tc = V.camera_mount(reg, EXPORT)
    rgbd = inputs / ROBOT / "rgbd"; (rgbd / "depth").mkdir(parents=True)
    (rgbd / "calibration.txt").write_text(" ".join(map(str, K)) + "\n")
    (rgbd / "export.json").write_text(json.dumps(EXPORT))
    fx, fy, cx, cy, w, h = K
    v, u = np.mgrid[0:h, 0:w]
    rays = np.stack([(u - cx) / fx, (v - cy) / fy, np.ones_like(u, float)], -1).reshape(-1, 3)
    lines = []
    for j in range(0, len(tg), 20):
        c, s = math.cos(gyaw[j]), math.sin(gyaw[j])
        Rw = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        origin = Rw @ tc + np.r_[gxy[j], 0.0]
        unit = rays / np.linalg.norm(rays, axis=1, keepdims=True)
        r = room_depth_mm(origin, unit @ (Rw @ Rc).T)
        z = np.where(np.isfinite(r), r * unit[:, 2], 0.0)          # optical-axis depth
        img = np.round(z * 1000).astype(np.uint16).reshape(h, w)
        name = f"depth/{tg[j]}.png"; cv2.imwrite(str(rgbd / name), img)
        lines.append(f"{tg[j] // 10**9}.{tg[j] % 10**9:09d} rgb/{tg[j]}.png {name}")
    (rgbd / "pairs_host.txt").write_text("\n".join(lines) + "\n")


class Voxel3DTest(unittest.TestCase):
    def run_scene(self, d, **kw):
        m, i, t, reg = layout(d, **kw)
        add_rgbd(i, t, reg)
        return V.build(m, i, t, registry=reg, out=Path(d) / "out", frame_step=1, pixel_step=1, rmax=8.0)

    def test_truth_equivalent_poses_reproduce_the_reference_map(self):
        with tempfile.TemporaryDirectory() as d:
            r = self.run_scene(d, shift=(2.0, -1.0, 0.7))
            self.assertEqual(r["status"], "ok")
            self.assertGreater(r["occupied_precision"]["within_5cm"], 0.97)
            self.assertGreater(r["occupied_recall"]["within_5cm"], 0.97)
            self.assertLess(r["conflict_rate"], 0.01)
            self.assertLess(abs(r["floor_check"]["median_z_m"]), 0.01)
            for name in ("estimate.ply", "reference.ply", "voxel3d.json", "voxel3d.png"):
                self.assertTrue((Path(d) / "out" / name).is_file(), name)

    def test_heading_drift_degrades_the_map(self):
        with tempfile.TemporaryDirectory() as d:
            r = self.run_scene(d, yaw_bias=math.radians(10))
            self.assertLess(r["occupied_precision"]["within_5cm"], 0.8)
            self.assertGreater(r["conflict_rate"], 0.01)

    def test_mount_is_upside_down_forward_looking_with_colour_offset(self):
        reg = json.loads(V.REGISTRY.read_text())
        R, t = V.camera_mount(reg, EXPORT)
        np.testing.assert_allclose(R @ [0, 0, 1], [1, 0, 0], atol=1e-6)    # optical axis looks forward
        np.testing.assert_allclose(R @ [0, 1, 0], [0, 0, 1], atol=1e-6)    # image down is up: camera upside down
        np.testing.assert_allclose(R @ [1, 0, 0], [0, 1, 0], atol=1e-6)    # image right is the robot's left
        link = reg["cad_base_to_sensor"]["camera_link"]["xyz"]
        np.testing.assert_allclose(t, [link[0], 0.059, link[2]], atol=1e-6)   # colour imager 59 mm off camera_link

    def test_measured_camera_yaw_turns_the_optical_axis_left(self):
        reg = json.loads(V.REGISTRY.read_text())
        R, t = V.camera_mount(reg, EXPORT, math.radians(2.0))
        np.testing.assert_allclose(R @ [0, 0, 1], [math.cos(math.radians(2)), math.sin(math.radians(2)), 0], atol=1e-9)
        np.testing.assert_allclose(t, V.camera_mount(reg, EXPORT)[1])   # yaw turns the camera, not its position

    def test_floor_returns_are_not_occupied(self):
        cfg = dict(V.DEFAULTS)
        G = V.Voxels([-1, -1, -0.2], [2, 1, 1], cfg)
        d = np.array([[1.0, 0.0, -0.146]]); n = np.linalg.norm(d); d = d / n
        for _ in range(3):
            G.add_frame(np.array([0.0, 0.02, 0.146]), d, np.array([n]), np.array([False]))
            G.add_frame(np.array([0.0, 0.02, 0.52]), np.array([[1.0, 0.0, 0.0]]), np.array([1.52]), np.array([True]))
        c = G.classes()
        at = lambda x, y, z: c.reshape(-1)[G.index(np.array([[x, y, z]]))[0][0]]  # noqa: E731
        self.assertEqual(at(1.52, 0.02, 0.52), 1)
        self.assertEqual(at(0.8, 0.02, 0.52), 0)
        self.assertNotEqual(at(0.99, 0.02, 0.001), 1)   # the floor end point


if __name__ == "__main__":
    unittest.main()
