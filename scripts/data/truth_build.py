"""truth_build.py RUN_DIR RUN_ID PUB_DIR REGISTRY: provisional MoCap truth for one run, Copilot's S1 recipe of
2026-12-04 with ONE change: the forward yaw offsets come from the registry instead of a supervisor manifest
(Omar's decision 2026-12-07/08): the plate-fit heading (mocap_forward_yaw_offset_deg), or, for a robot whose Motive
asset changed, the robots.json `mocap_assets` entry whose UTC validity contains the run's evaluation window
(added 2026-12-10). A window that straddles an asset change is refused.
RUN_DIR/data/<robot>/{events.jsonl, sensors/sensors_0.mcap}; writes RUN_DIR/results/{truth_extract,truth}.
Used for every 7-10 Dec truth (moved into the repo from the rerun tools on 2026-12-10)."""
import hashlib, json, shutil, subprocess, sys
from datetime import datetime, timezone
from pathlib import Path
import numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

run_dir, run_id, pub, registry = Path(sys.argv[1]), sys.argv[2], Path(sys.argv[3]), Path(sys.argv[4])
data, out = run_dir / "data", run_dir / "results"
robots = sorted(p.name for p in data.iterdir() if p.is_dir() and p.name.startswith("agv"))
extract, truth = out / "truth_extract", out / "truth"
if extract.exists() or truth.exists():
    raise SystemExit("refusing to overwrite existing truth output")
extract.mkdir(parents=True)
reg = json.loads(registry.read_text())["robots"]
missing = [r for r in robots if reg.get(r, {}).get("mocap_forward_yaw_offset_deg") is None]
if missing:
    raise SystemExit(f"no plate heading in the registry for {missing}")
reg_hash = hashlib.sha256(registry.read_bytes()).hexdigest()
starts, ends, events_meta = {}, {}, {}
for r in robots:
    rows = [json.loads(l) for l in (data / r / "events.jsonl").read_text().splitlines() if l.strip()]
    rec = [float(x["epoch"]) for x in rows if x.get("phase") == "record" and x.get("state") == "RUNNING" and not x.get("reason")]
    done = [float(x["epoch"]) for x in rows if x.get("phase") == "done"]
    if not rec or not done:
        raise SystemExit(f"{r}: missing record/done transition in events.jsonl")
    starts[r], ends[r] = min(rec), min(done)
    events_meta[r] = {"record_start_epoch_s": starts[r], "done_epoch_s": ends[r],
                      "record_gt_hold_events": sum(x.get("phase") == "record" and x.get("state") == "GT_HOLD" for x in rows)}
t0, t1 = max(starts.values()), min(ends.values())
if t1 <= t0:
    raise SystemExit(f"empty common record window: {t0} .. {t1}")


def utc(v):
    return None if v is None else datetime.fromisoformat(v).replace(tzinfo=timezone.utc).timestamp()


def offset(r):
    """(offset_deg, source) for robot r over [t0, t1]."""
    assets = reg[r].get("mocap_assets")
    if not assets:
        return float(reg[r]["mocap_forward_yaw_offset_deg"]), "mocap_forward_yaw_offset_deg"
    hit = [a for a in assets if (utc(a["valid_utc"][0]) or -1e18) <= t0 and t1 <= (utc(a["valid_utc"][1]) or 1e18)]
    if len(hit) != 1:
        raise SystemExit(f"{r}: window {t0}..{t1} is not inside exactly one mocap_assets interval")
    return float(hit[0]["forward_yaw_offset_deg"]), f"mocap_assets {hit[0]['valid_utc']}"


offsets = {r: offset(r) for r in robots}
manifest = {"source": "MoCap forward offsets from the robot registry (plate fit, or mocap_assets per asset version)",
            "provisional": True, "registry_sha256": reg_hash,
            "config": {"robots": [{"name": r, "forward_yaw_offset_deg": offsets[r][0], "offset_source": offsets[r][1]}
                                  for r in robots]}}
(extract / "supervisor_manifest.json").write_text(json.dumps(manifest, indent=1) + "\n")
window = {"evaluation_window": {"start_epoch": t0, "end_epoch": t1},
          "source": f"intersection of the {len(robots)} robots' event-derived record-start and done intervals",
          "per_robot_events": events_meta}
(extract / "s1_timing_recheck.json").write_text(json.dumps(window, indent=1) + "\n")
stats = {}
for r in robots:
    bag = next(b for b in sorted((data / r / "sensors").glob("*.mcap")) if not b.name.startswith("._"))   # 2026-12-09: skip macOS AppleDouble files on the exFAT archive
    topic = f"/optitrack/rigid_bodies/orkar_{r}"
    dec = []
    with bag.open("rb") as stream:
        for _, _, message, msg in make_reader(stream, decoder_factories=[DecoderFactory()]).iter_decoded_messages(topics=[topic]):
            ns = int(msg.header.stamp.sec) * 10**9 + int(msg.header.stamp.nanosec)
            p, q = msg.pose.position, msg.pose.orientation
            dec.append((ns, int(message.log_time), p.x, p.y, p.z, q.x, q.y, q.z, q.w))
    if not dec:
        raise SystemExit(f"{r}: no decoded MoCap messages on {topic}")
    arr = np.asarray(dec, float)
    nonincr = int((np.diff(arr[:, 0]) <= 0).sum())
    arr = arr[np.argsort(arr[:, 0], kind="stable")]
    inw = (arr[:, 0] / 1e9 >= t0) & (arr[:, 0] / 1e9 <= t1)
    sel = arr[inw]; gaps = np.diff(sel[:, 0]) / 1e9
    np.savez_compressed(extract / f"{r}.npz", gt=arr)
    stats[r] = {"samples_total": int(len(arr)), "samples_in_window": int(len(sel)),
                "window_covered": bool(len(sel) > 0 and sel[:, 0].min() / 1e9 <= t0 + 0.5 and sel[:, 0].max() / 1e9 >= t1 - 0.5),
                "largest_in_window_gap_s": float(gaps.max()) if len(gaps) else None,
                "record_minus_header_ms_median": float(np.median(arr[:, 1] - arr[:, 0]) / 1e6),
                "non_increasing_header_stamps_in_bag_order": nonincr}
    print(f"{r}: decoded {len(arr)} poses, {int(inw.sum())} in common window", flush=True)
(extract / "extract_s1.json").write_text(json.dumps({"run_id": run_id, "window_epoch_s": [t0, t1], "duration_s": t1 - t0,
                                                      "robots": stats, "registry_sha256": reg_hash}, indent=1) + "\n")
subprocess.run([sys.executable, str(pub / "physical_profile/slam_comparison/make_real_truth.py"), str(extract), str(truth)], check=True)
shutil.copy2(extract / "s1_timing_recheck.json", truth / "evaluation_window.json")
src = truth / "truth_sources"; src.mkdir(exist_ok=True)
shutil.copy2(extract / "supervisor_manifest.json", src / "yaw_offsets_plate.json")
(truth / "truth_provenance.json").write_text(json.dumps({
    "run_id": run_id, "status": "PROVISIONAL", "evaluation_window_epoch_s": [t0, t1], "duration_s": t1 - t0,
    "window_source": window["source"], "per_robot_event_windows": events_meta,
    "yaw_offset_source": "plate-fit MoCap headings (Motive marker sets fitted to the lid hole grid; plate_fit.py), from the "
                         "registry mocap_forward_yaw_offset_deg, or mocap_assets for rebuilt assets (per robot in "
                         "truth_sources/yaw_offsets_plate.json); agv106/agv112 forward end from 7 Dec S3B odometry-signed travel",
    "yaw_offset_registry_sha256": reg_hash, "truth_version": "plate_headings_20261208",
    "floor_frame": f"PCA-fitted from this run's MoCap poses; provisional pending the lab floor/axes check.",
    "truth_is_estimator_independent": True,
    "gt_outage_policy": "Scoring excludes per-robot MoCap gaps >0.25 s and concurrent fleet outages as written in gt_outages.json.",
    "builder": "Copilot's S1 recipe of 2026-12-04 with registry offsets (scripts/data/truth_build.py)"}, indent=1) + "\n")
print(f"truth for {len(robots)} robots over {t1 - t0:.1f} s at {truth}", flush=True)
