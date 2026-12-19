"""Swarm-SLAM (MISTLab, swarmslam.sif) for N robots, sharing on and off — a fleet adapter.

KIND "fleet": receives every robot at once. Front end = the rtabmap_vo adapter's per-robot outputs (RTAB-Map RGB-D
visual odometry on exact pair ids + the mount-flipped RGB-D), as in the S1/S2b setup; Swarm-SLAM does place
recognition, inter-robot loop closure and pose-graph optimisation on top.

cfg keys: conditions (default ["off", "on"]), rate (replay rate, default 0.5), window_margin_s (frames kept around the
scored window, default 5; null = whole bag), max_frames (smoke only), sif, gpu, binds (list, extra Singularity binds).
S6 communication replay: a condition "netns_<profile>" (profile C0..C4 of pipeline.comm.PROFILES) runs sharing-on with
one network namespace per robot and that profile on every robot's link (runtime/swarm_run_netns.sh). Needs cfg
"sandbox" (unpacked swarmslam image) and, for capped profiles, "net_c0_median_Bps" (the C0 run's median bytes per
robot per second with traffic, fleet.json net.median_tx_Bps). Delays are in recording time and are converted to wall
time by the replay rate; the cap is measured and applied in wall time at the same rate. fleet.json gets "net".

Writes <out_root>/swarmslam_<cond>/<robot>/trajectory.{tum,json} (final-graph keyframe poses of the camera optical
frame, host clock) and <out_root>/swarmslam_<cond>/fleet.json (graphs, which robots share a map frame, inter-robot
loop closures accepted/rejected, first accepted closure per robot pair). Robots listed together in a
"shared_frame_groups" entry are in ONE map frame, so the team can be scored with one alignment.
"""
import json
from collections import defaultdict
import os
import shutil
import subprocess
import sys
from pathlib import Path

PUB = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PUB))
from benchmark_swarm_input import agent_inputs  # noqa: E402
from pipeline import inputs as shared, tum  # noqa: E402

NAME = "swarmslam"
KIND = "fleet"
REQUIRES = ("rtabmap_vo",)
INPUTS = ("rgbd",)
RUNTIME = "container"
SC = PUB / "physical_profile" / "slam_comparison"


def _ns(s):
    sec, _, frac = str(s).partition(".")
    return int(sec) * 10**9 + int((frac + "000000000")[:9])


def build_inputs(out_root, robots, data, window, margin):
    data.mkdir(parents=True, exist_ok=True)
    # A previous build's manifest: lets a rerun go ahead after the batch runner has deleted the RTAB-Map
    # intermediates (vo/, rgbd_flipped/), provided the replay view it pointed at is still complete.
    saved = {}
    if (data / "swarm-inputs.json").exists():
        saved = {(a["slot"], a["robot"]): a for a in json.loads((data / "swarm-inputs.json").read_text())["agents"]}
    agents = []
    for idx, r in enumerate(robots):
        rt = out_root / "rtabmap_vo" / r
        vo, work = rt / "vo" / "odometry_ids.csv", rt / "rgbd_flipped"
        slot = f"r{idx:02d}"
        view = data / f"{slot}-input"
        if not vo.exists() or not (work / "mount_flip.json").exists():
            prev = saved.get((slot, r))
            if prev is None or not (view / "pairs.json").exists():
                raise RuntimeError(f"{r}: run the rtabmap_vo adapter first (missing {vo} or flipped RGB-D)")
            agents.append(dict(prev, reused_from_manifest=True))
            continue
        if not (view / "pairs.json").exists():
            shutil.rmtree(view, ignore_errors=True)
            subprocess.run([sys.executable, str(SC / "rgbd_pairs.py"), "replay-view", str(work), str(view)], check=True)
        a = agent_inputs(slot, view, vo, idx)
        if window is not None and margin is not None:
            clock = shared.load(out_root / "inputs" / r)
            lo, hi = window[0] - int(margin * 1e9), window[1] + int(margin * 1e9)
            a["frames"] = [f for f in a["frames"] if lo <= shared.to_host(f["time_ns"], clock) <= hi]
            a["matched_frames"] = len(a["frames"])
        a["robot"] = r
        agents.append(a)
    manifest = {"scope": "pipeline fleet input (sensor-only RGB-D + RTAB-Map VO), estimator not run by this file",
                "pose_source": "RTAB-Map RGB-D visual odometry", "agents": agents}
    (data / "swarm-inputs.json").write_text(json.dumps(manifest, indent=1) + "\n")
    return manifest


def graphs_from(extract):
    stamps = {}
    for a in extract["agents"].values():
        stamps.update(a.get("keyframe_stamps", {}))
    graphs = []
    for rid, a in extract["agents"].items():
        poses = {}
        for k, v in (a.get("vertices") or {}).items():
            r, i = map(int, k.split(":"))
            if k in stamps:
                poses.setdefault(r, []).append((stamps[k], v))
        if poses:
            graphs.append({"owner": int(rid), "poses": poses})
    return graphs


def net_env(profile, cfg):
    """tc settings for one S6 profile, in wall-clock time at the replay rate."""
    from pipeline.comm import PROFILES
    p = PROFILES[profile]
    rate = float(cfg.get("rate", 0.5))
    if not cfg.get("sandbox"):
        raise ValueError("netns conditions need cfg sandbox (an unpacked swarmslam image)")
    out = {"SANDBOX": str(cfg["sandbox"]), "NET_DELAY_MS": str(round(p["delay_ms"] / rate)),
           "NET_LOSS_PCT": str(100 * p["loss"])}
    if p["cap_fraction"] is not None:
        med = cfg.get("net_c0_median_Bps")
        if not med:
            raise ValueError(f"profile {profile} needs cfg net_c0_median_Bps from the C0 run")
        out["NET_RATE"] = f"{max(8, int(8 * p['cap_fraction'] * float(med)))}bit"
    return out


def net_stats(csv_path, robots):
    """Per-robot bytes on its link, and the median bytes per robot per second over seconds with traffic (sent)."""
    import csv
    rows = defaultdict(list)
    with open(csv_path) as fh:
        for r in csv.DictReader(fh):
            rows[int(r["robot"])].append((float(r["t_s"]), int(r["tx_bytes"]), int(r["rx_bytes"])))
    per_robot, rates = {}, []
    for rid, xs in sorted(rows.items()):
        xs.sort()
        per_robot[robots[rid]] = {"tx_bytes": xs[-1][1] - xs[0][1], "rx_bytes": xs[-1][2] - xs[0][2]}
        for (t0, a0, _), (t1, a1, _) in zip(xs, xs[1:]):
            if a1 > a0 and t1 > t0:
                rates.append((a1 - a0) / (t1 - t0))
    rates.sort()
    return {"per_robot": per_robot, "tx_bytes_total": sum(v["tx_bytes"] for v in per_robot.values()),
            "median_tx_Bps": rates[(len(rates) - 1) // 2] if rates else None, "active_robot_seconds": len(rates)}


def run(package: Path, robots, out_root: Path, cfg: dict):
    out_root = Path(out_root)
    truth = out_root / "truth"
    window = None
    if (truth / "s4_timing_recheck.json").exists() or (truth / "evaluation_window.json").exists():
        from pipeline.evaluate import window as eval_window
        window = eval_window(truth)
    data = out_root / NAME / "inputs"
    manifest = build_inputs(out_root, robots, data, window, cfg.get("window_margin_s", 5))
    n = len(robots)
    env = dict(os.environ, RATE=str(cfg.get("rate", 0.5)), BINDS=" ".join(cfg.get("binds", [])))
    if cfg.get("sif"):
        env["SIF"] = cfg["sif"]
    if cfg.get("gpu") is not None:
        env["GPU"] = str(cfg["gpu"])
    report = {}
    for cond in cfg.get("conditions", ["off", "on"]):
        cdir = out_root / f"{NAME}_{cond}"
        run_dir = cdir / "run"
        shutil.rmtree(cdir, ignore_errors=True); cdir.mkdir(parents=True)
        cenv = env
        if cond.startswith("netns_"):
            cenv = dict(env, **net_env(cond[len("netns_"):], cfg))
            cmd = ["bash", str(PUB / "pipeline/runtime/swarm_run_netns.sh"), str(data), str(run_dir), str(n)]
        else:
            cmd = ["bash", str(PUB / "pipeline/runtime/swarm_run.sh"), cond, str(data), str(run_dir), str(n)]
        if cfg.get("max_frames"):
            cmd.append(str(cfg["max_frames"]))
        p = subprocess.run(cmd, capture_output=True, text=True, env=cenv)
        (cdir / "run.log").write_text(p.stdout + p.stderr)
        if p.returncode != 0:
            raise RuntimeError(f"{Path(cmd[1]).name} {cond} exit {p.returncode}: {(p.stdout + p.stderr)[-500:]}")
        ex = json.loads((run_dir / "extract.json").read_text())
        graphs = graphs_from(ex)
        groups, written = [], {}
        for g in sorted(graphs, key=lambda g: -len(g["poses"])):
            members = [robots[r] for r in sorted(g["poses"]) if robots[r] not in written]
            if not members:
                continue
            groups.append({"owner": robots[g["owner"]], "robots": members})
            for r in sorted(g["poses"]):
                name = robots[r]
                if name in written:
                    continue
                clock = shared.load(out_root / "inputs" / name)
                rows = sorted((shared.to_host(t, clock), *v) for t, v in g["poses"][r])
                dedup = [row for k, row in enumerate(rows) if k == 0 or row[0] > rows[k - 1][0]]
                tum.write(cdir / name, dedup, {
                    "algorithm": f"{NAME}_{cond}", "robot": name, "frame": "camera",
                    "up_axis": [0, -1, 0], "forward_axis": [0, 0, 1], "metric": True, "planar": False,
                    "graph_owner": robots[g["owner"]], "graph_robots": [robots[x] for x in sorted(g["poses"])],
                    "source": "Swarm-SLAM final optimised graph keyframes (camera optical frame of the flipped "
                              "camera), stamps on host clock"})
                written[name] = len(dedup)
        loops = ex.get("loop_closures", [])
        first = {}
        for lc in loops:
            if lc["success"]:
                pair = "-".join(sorted((robots[lc["robot0"][0]], robots[lc["robot1"][0]])))
                first[pair] = min(first.get(pair, lc["record_ns"]), lc["record_ns"])
        fleet = {"condition": cond, "robots": robots, "keyframes": written,
                 "shared_frame_groups": [g["robots"] for g in groups if len(g["robots"]) > 1],
                 "graphs": groups, "inter_robot_loops": {"messages": len(loops),
                                                         "accepted": sum(l["success"] for l in loops)},
                 "first_accepted_loop_record_ns": first, "run_env": ex.get("run_env", {}),
                 "missing_robots": [r for r in robots if r not in written]}
        if cond.startswith("netns_"):
            fleet["net"] = {"env": {k: v for k, v in cenv.items() if k.startswith("NET_")},
                            **net_stats(run_dir / "net_bytes.csv", robots)}
        (cdir / "fleet.json").write_text(json.dumps(fleet, indent=1) + "\n")
        report[cond] = {k: fleet[k] for k in ("keyframes", "shared_frame_groups", "inter_robot_loops", "missing_robots")}
    return report
