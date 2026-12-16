"""ORB-SLAM3 RGB-D (upstream UZ-SLAMLab/ORB_SLAM3 4452a3c, official Examples/RGB-D/rgbd_tum), single robot.

RUNTIME "vanilla". Built in swarmslam.sif (Ubuntu 22.04) by runtime/orbslam3_build.sh: Pangolin v0.6, C++14 and
OpenCV 4.5 build fixes, viewer disabled in the example. No algorithm change; default ORB-SLAM3 RGB-D behaviour
including its own loop closure and bundle adjustment, so it is a complete single-robot SLAM baseline (not a front end).
Input: the shared cleaned RGB-D export, unflipped (ORB features are rotation invariant), colour intrinsics from the
recording, depth in mm. Settings come from sim_bench/orb_input.py (the S1/S3 pilot recipe) with Camera.fps from the
export.
Output: CameraTrajectoryEuRoC.txt (upstream System::SaveTrajectoryEuRoC, added to the example's saves): every tracked
frame of the LARGEST map, final optimised poses (offline result), camera pose in that map's frame, mapped back to the
host clock. MapPoints.ply (optional by-product, needs a build with the map export) holds the sparse 3D landmarks of
that same map. After tracking loss ORB-SLAM3 starts a new
map; frames and landmarks from other maps are excluded. The TUM save is not used: it mixes maps.
cfg: orb (build dir, default $SCR/orbslam3), sif, binds.
"""
import json
import re
import shutil
import subprocess
import sys
from pathlib import Path

from pipeline import inputs as shared, tum
from pipeline.adapters.openvins import SCR, shared_inputs

NAME = "orbslam3"
INPUTS = ("rgbd",)
RUNTIME = "vanilla"
PUB = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PUB / "sim_bench"))
from orb_input import prepare  # noqa: E402


def _fps(rgbd):
    lines = [l.split()[0] for l in (rgbd / "pairs.txt").read_text().splitlines() if l.strip()]
    span = float(lines[-1]) - float(lines[0])
    return max(1, round((len(lines) - 1) / span)) if span > 0 else 15


def _ply_vertices(path):
    """Vertex count of an ASCII PLY header; None if the file is not a usable PLY (the cloud is a by-product, not
    scored, so a bad export is reported rather than failing the run)."""
    with Path(path).open() as f:
        if f.readline().strip() != "ply":
            return None
        for line in f:
            if line.strip() == "end_header":
                return None
            if line.startswith("element vertex "):
                return int(line.split()[2])
    return None


def run(robot_dir: Path, robot: str, out: Path, cfg: dict):
    out = Path(out); out.mkdir(parents=True, exist_ok=True)
    inp, rgbd = shared_inputs(Path(robot_dir), robot, out, cfg)
    host_stamps = shared.host_stamps_by_camera(rgbd)
    orb = Path(cfg.get("orb") or SCR / "orbslam3") / "ORB_SLAM3"
    exe = orb / "Examples" / "RGB-D" / "rgbd_tum"
    vocab = orb / "Vocabulary" / "ORBvoc.txt"
    if not exe.is_file() or not vocab.is_file():
        raise SystemExit(f"ORB-SLAM3 not built at {orb} (run pipeline/runtime/orbslam3_build.sh)")
    sif = Path(cfg.get("sif") or Path.home() / "orkar/sif/swarmslam.sif")
    binds = cfg.get("binds", ["/scratch0"])
    setup = out / "orb_input"
    shutil.rmtree(setup, ignore_errors=True)
    prepare(rgbd, setup)
    s = (setup / "settings.yaml").read_text()
    (setup / "settings.yaml").write_text(s.replace("Camera.fps: 15", f"Camera.fps: {_fps(rgbd)}"))
    run_dir = out / "run"
    traj = run_dir / "CameraTrajectoryEuRoC.txt"
    cloud = run_dir / "MapPoints.ply"
    if not traj.is_file():   # the map cloud is optional: older builds / cached runs without it are kept
        shutil.rmtree(run_dir, ignore_errors=True); run_dir.mkdir()
        cmd = ["singularity", "exec", "--cleanenv"]
        for b in binds:
            cmd.extend(("--bind", b))
        cmd.extend((str(sif), "bash", "-c",
                    f"cd {run_dir} && LD_LIBRARY_PATH={orb}/lib:{orb}/Thirdparty/DBoW2/lib:{orb}/Thirdparty/g2o/lib:"
                    f"{orb.parent}/install/lib:$LD_LIBRARY_PATH {exe} {vocab} {setup / 'settings.yaml'} {rgbd} "
                    f"{setup / 'associations.txt'}"))
        p = subprocess.run(cmd, capture_output=True, text=True)
        (out / "orb.log").write_text(p.stdout + p.stderr)
        if p.returncode != 0 or not traj.is_file():
            raise RuntimeError(f"rgbd_tum exit {p.returncode}: {(p.stdout + p.stderr)[-600:]}")
    log = (out / "orb.log").read_text() if (out / "orb.log").exists() else ""
    new_maps = len(re.findall(r"Creation of new map with id", log))
    resets = len(re.findall(r"(?i)reseting active map|SYSTEM-> Reseting", log))
    cams = sorted(host_stamps)
    import bisect
    rows, unknown, repeated = [], 0, 0
    for line in traj.read_text().splitlines():
        if not line.strip() or line.startswith("#"):
            continue
        v = line.split()
        t_cam = round(float(v[0]))   # EuRoC save: nanoseconds
        i = bisect.bisect_left(cams, t_cam)
        best = min((c for c in cams[max(0, i - 1):i + 1]), key=lambda c: abs(c - t_cam))
        if abs(best - t_cam) > 1_000_000:   # double-precision stamps; frames are >= 30 ms apart
            unknown += 1; continue
        if rows and host_stamps[best] <= rows[-1][0]:
            # upstream Tracking re-appends the previous frame's time and pose for frames it could not track
            # (mlFrameTimes.push_back(mlFrameTimes.back())): no pose of their own, so they count as untracked
            repeated += 1; continue
        rows.append((host_stamps[best], *map(float, v[1:8])))
    if not rows:
        raise RuntimeError("ORB-SLAM3 produced no poses")
    # Recorded upside-down colour optical frame: x = robot-left, y = physical up, z = forward.
    tum.write(out, rows, {"algorithm": NAME, "robot": robot, "frame": "camera", "up_axis": [0, 1, 0],
                          "forward_axis": [0, 0, 1], "metric": True, "planar": False,
                          "source": "ORB-SLAM3 rgbd_tum SaveTrajectoryEuRoC (largest map, final, offline); stamps on host clock"})
    count = _ply_vertices(cloud) if cloud.is_file() else None   # None: build without the map export
    info = {"poses": len(rows), "map_points": count, "map_file": str(cloud) if count else None,
            "frames": len(cams), "unmatched_stamps": unknown,
            "repeated_untracked_dropped": repeated, "new_maps": new_maps,
            "resets": resets}
    (out / "orbslam3.json").write_text(json.dumps(info, indent=1) + "\n")
    return info
