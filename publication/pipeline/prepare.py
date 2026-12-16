"""prepare.py: raw recording -> the fully prepared dataset, in one shot, with no SLAM method run.

  python -m pipeline.prepare RUN_DIR [--robots agv100 agv101 ...] [--jobs 4] [--method-inputs] [--hash-bags]

RUN_DIR/data/<robot>/{events.jsonl, sensors/sensors_0.mcap} is the raw recording (as uploaded from the robots).
Writes RUN_DIR/results/ exactly as the final benchmark run used it:

  truth/                       MoCap ground truth, evaluation window, GT outages (scripts/data/truth_build.py)
  inputs/<robot>/              per-robot prepared inputs (pipeline.inputs.build), then:
    clock.json, rgbd/          camera clock fit to the host clock + the registry's Kalibr camera-IMU time shift;
                               RGB-D export with host-clock pair stamps (pairs_host.txt), depth warm-up trimmed
    imu.npz                    external IMU on the host clock, raw AND lidar-line notched (both kept)
    odom_reint.tum             wheel odometry re-integrated from the /odom twist (recorded pose yaw is doubled)
    apriltags.jsonl            AprilTag 36h11 detections on every frame, host-clock stamps
    scans.npz                  /scan ranges (invalid returns NaN)
  with --method-inputs only (method-specific repackagings of the above, rebuilt on demand by the adapters, so not
  part of the released dataset; Omar, 12 Dec):
    imu_notched.csv            the notched IMU as ORB-SLAM3 RGB-D-inertial reads it
    vio/                       OpenVINS input (rectified mono + IMU, Kalibr chain files); robots without a
                               committed Kalibr candidate are refused, as in the benchmark
  prep_manifest.json           code version, registry and calibration file hashes, every robot's applied time
                               shift and the lidar/camera headings the fleet back ends will use, per-step status

The same functions and settings as the benchmark run are called (AprilTags every frame; the repo's robots.json and
agv2_ws calibration folder, nothing else, so a dataset cannot be prepared with one calibration and evaluated with
another). Steps already done are reused (each step is cached and checks its source bag). Ends with
inputs.check_calibration: the run refuses to finish if any robot's applied time shift differs from the registry.
Nothing here deletes or rewrites raw data.
"""
import argparse
import hashlib
import json
import subprocess
import sys
import time
import traceback
from concurrent.futures import ProcessPoolExecutor, as_completed
from datetime import datetime, timezone
from pathlib import Path

from pipeline import inputs as shared
from pipeline.adapters import robot_bag

PUB = shared.PUB
REPO = PUB.parent
REGISTRY = PUB / "pipeline" / "robots.json"
CALIB = REPO / "agv2_ws" / "src" / "agv_bringup" / "calibration"
TRUTH_BUILD = REPO / "scripts" / "data" / "truth_build.py"
PREPROCESSING = {"apriltag": {"enabled": True, "every_n_frames": 1}}   # as the final run (host_run cfg)
FRONT_END = "rtabmap_vo"                                                # the fleet back ends' front end


def sha256(path, chunk=1 << 22):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for b in iter(lambda: f.read(chunk), b""):
            h.update(b)
    return h.hexdigest()


def code_version():
    try:
        rev = subprocess.run(["git", "-C", str(REPO), "describe", "--always", "--dirty", "--tags"],
                             capture_output=True, text=True, check=True).stdout.strip()
        if rev:
            return rev
    except (OSError, subprocess.CalledProcessError):
        pass
    for f in (REPO / "FARM_ID", REPO.parent / "FARM_ID"):     # deployed copies without .git
        if f.is_file():
            return f.read_text().strip()
    return None


def environment():
    """Interpreter and the library versions whose output lands in the prepared files (images, tags, IMU, scans):
    reproducibility was tested on one environment; another OpenCV/numpy may not be byte-identical."""
    from importlib import metadata
    env = {"python": sys.version.split()[0], "platform": sys.platform}
    for dist in ("numpy", "scipy", "opencv-python", "opencv-python-headless", "opencv-contrib-python",
                 "pupil-apriltags", "mcap", "mcap-ros2-support", "PyYAML"):
        try:
            env[dist] = metadata.version(dist)
        except metadata.PackageNotFoundError:
            pass
    try:
        import cv2
        env["cv2_build"] = cv2.__version__
    except ImportError:
        pass
    return env


def truth(run_dir, log):
    out = run_dir / "results" / "truth"
    if (out / "truth_floor.csv").is_file():
        log("truth: present, reused")
        return {"status": "reused"}
    t0 = time.time()
    p = subprocess.run([sys.executable, str(TRUTH_BUILD), str(run_dir), run_dir.name, str(PUB), str(REGISTRY)],
                       capture_output=True, text=True)
    (run_dir / "results").mkdir(parents=True, exist_ok=True)
    (run_dir / "results" / "truth_build.log").write_text(p.stdout + p.stderr)
    if p.returncode != 0:
        raise SystemExit(f"truth_build failed ({p.returncode}): {(p.stdout + p.stderr)[-600:]}")
    log(f"truth: built in {time.time() - t0:.0f} s")
    return {"status": "built", "seconds": round(time.time() - t0, 1)}


def prepare_robot(run_dir, robot, method_inputs):
    """All per-robot steps; returns a status dict (never raises: failures are recorded)."""
    from pipeline import lidar, orbslam3_vi as VI, vio_input
    robot_dir = run_dir / "data" / robot
    inp = run_dir / "results" / "inputs" / robot
    steps = {}

    def step(name, fn):
        t0 = time.time()
        try:
            res = fn()
            steps[name] = {"status": "ok", "seconds": round(time.time() - t0, 1), **(res or {})}
            return True
        except SystemExit as e:        # a deliberate refusal (e.g. no committed Kalibr candidate)
            steps[name] = {"status": "refused", "reason": str(e)}
        except Exception as e:
            steps[name] = {"status": "FAILED", "error": f"{type(e).__name__}: {e}",
                           "traceback": traceback.format_exc()[-2000:]}
        return False

    if not step("inputs", lambda: {"apriltags": (shared.build(robot_dir, robot, inp, PREPROCESSING) or {})
                                   .get("apriltags", {}).get("detections")}):
        return {"robot": robot, "steps": steps}
    bag = robot_bag(robot_dir)
    step("scans", lambda: {"scans": int(len(lidar.extract(None if (inp / "scans.npz").is_file() else bag,
                                                          inp)["t_ns"]))})
    if method_inputs:
        step("imu_notched_csv", lambda: {"file": str(VI.imu_csv(inp, inp / "imu_notched.csv").name)})
        def make_vio():
            m = inp / "vio" / "vio_input.json"
            if not (m.is_file() and json.loads(m.read_text()).get("format_version") == vio_input.FORMAT_VERSION):
                vio_input.main([str(robot_dir), robot, str(inp), str(CALIB), str(REGISTRY), str(inp / "vio"),
                                "--imu", "notched"])
            return {"format_version": json.loads(m.read_text()).get("format_version")}
        step("vio", make_vio)
    return {"robot": robot, "steps": steps}


def calibration_record(run_dir, robot, window, hash_bags):
    from pipeline import lidar_cal
    reg = json.loads(REGISTRY.read_text())["robots"].get(robot) or {}
    rec = {"registry_entry": reg}
    for key in ("kalibr", "imu_noise"):
        if reg.get(key) and (CALIB / reg[key]).is_file():
            rec[f"{key}_sha256"] = sha256(CALIB / reg[key])
    info_p = run_dir / "results" / "inputs" / robot / "inputs.json"
    if info_p.is_file():
        info = json.loads(info_p.read_text())
        rec["source_bag"] = info.get("source")
        rec["camera_clock_applied"] = info.get("camera_clock")
        rec["imu_notch"] = info.get("imu", {}).get("notch")
    if hash_bags:
        rec["source_bag_sha256"] = sha256(robot_bag(run_dir / "data" / robot))
    if window:
        t0, t1 = window["start_epoch"], window["end_epoch"]
        same = lidar_cal.lidar_in_front_end(robot, t0, t1, FRONT_END)
        rec["lidar_heading_in_front_end"] = same or {
            "same_session": None,
            "other_sessions": lidar_cal.lidar_in_front_end_other_sessions(robot, t0, t1, FRONT_END)}
    return rec


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run_dir")
    ap.add_argument("--robots", nargs="*", help="default: every data/agv* directory")
    ap.add_argument("--jobs", type=int, default=4, help="robots prepared in parallel")
    ap.add_argument("--method-inputs", action="store_true",
                    help="also write the ORB-SLAM3-VI CSV and OpenVINS input (method-specific, not released)")
    ap.add_argument("--hash-bags", action="store_true", help="sha256 every source MCAP into the manifest (slow)")
    a = ap.parse_args(argv)
    run_dir = Path(a.run_dir).resolve()
    data = run_dir / "data"
    robots = a.robots or sorted(p.name for p in data.iterdir() if p.is_dir() and p.name.startswith("agv"))
    log = lambda m: print(f"{datetime.now():%H:%M:%S} {m}", flush=True)
    t_start = time.time()
    manifest = {"run": run_dir.name, "started_utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
                "code": code_version(), "registry": str(REGISTRY.relative_to(REPO)),
                "registry_sha256": sha256(REGISTRY), "calibration_root": str(CALIB.relative_to(REPO)),
                "environment": environment(), "preprocessing": PREPROCESSING, "front_end": FRONT_END,
                "robots": robots}

    manifest["truth"] = truth(run_dir, log)
    window = None
    wp = run_dir / "results" / "truth" / "evaluation_window.json"
    if wp.is_file():
        window = json.loads(wp.read_text())["evaluation_window"]
        manifest["evaluation_window"] = window

    results = {}
    with ProcessPoolExecutor(max_workers=max(1, a.jobs)) as ex:
        futs = {ex.submit(prepare_robot, run_dir, r, a.method_inputs): r for r in robots}
        for f in as_completed(futs):
            r = futs[f]; results[r] = f.result()
            log(f"{r}: " + ", ".join(f"{k} {v['status']}" for k, v in results[r]["steps"].items()))
    manifest["per_robot"] = {r: {**results[r], "calibration": calibration_record(run_dir, r, window, a.hash_bags)}
                             for r in robots}

    failed = sorted(r for r in robots if any(s["status"] == "FAILED" for s in results[r]["steps"].values()))
    manifest["failed_robots"] = failed
    try:
        manifest["calibration_check"] = {"status": "ok", "checked": shared.check_calibration(
            run_dir / "results" / "inputs", robots, REGISTRY, CALIB)}
    except SystemExit as e:
        manifest["calibration_check"] = {"status": "REFUSED", "detail": str(e)}
    manifest["seconds"] = round(time.time() - t_start, 1)
    out = run_dir / "results" / "prep_manifest.json"
    out.write_text(json.dumps(manifest, indent=1, default=str) + "\n")
    log(f"manifest {out}; failed robots: {failed or 'none'}; calibration check {manifest['calibration_check']['status']}")
    if failed or manifest["calibration_check"]["status"] != "ok":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
