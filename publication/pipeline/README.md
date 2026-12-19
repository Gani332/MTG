# Modular SLAM pipeline

This is the advanced pipeline for working with recorded robot bags. Some acquisition and native SLAM tools require separate installations. For the self-contained example, see the [quick start](../../README.md).

Session calibration uses motion capture to determine mounting parameters. The evaluation uses the optical reference to score trajectories. The pose graph takes sensor observations and fixed calibration values as inputs.

```sh
python3 pipeline/run.py pipeline/configs/run.example.json        # from publication/, after editing the paths
```

## Configuration

`configs/run.example.json` is the reference config. Relative paths are resolved against the config file.

| Key | Meaning |
|---|---|
| `package` | dataset bundle root (robot data directories, `source.mcap` + `manifest.json` for S4-style truth) |
| `out` | results root (never inside the package) |
| `robots` | optional; default: the roster from the package manifest |
| `algorithms` | per-robot methods (`pipeline/adapters/`) |
| `fleet_algorithms` | collaborative methods (`pipeline/fleet/`), run after the per-robot methods they require |
| `preprocessing.apriltag` | tag detection on the shared frames (`enabled`, `every_n_frames`) |
| `adapter_cfg.<name>` | per-method settings (below) |
| `truth`, `registry`, `only_runtime` | optional: canonical truth directory, robot registry (default `robots.json`), skip other runtimes (`package` may be omitted with `"only_runtime": "local"`, `robots` and `truth`) |

## Shared inputs (`inputs.py`)

Built once per robot and cached in `<out>/inputs/<robot>/`; every method reads the same cache.
- **RGB-D:** the whole bag exported, depth registered to colour with the RealSense `/tf_static` extrinsics, and the start-up stagger dropped.
- **Camera clock:** drift removed (−70 to −80 ppm on the D455), giving host-clock pairs in `pairs_host.txt`.
- **IMU:** the external IMU, raw and with the lidar line notched.
- **Wheel odometry:** re-integrated from the twist (the recorded `/odom` pose doubles yaw).
- **AprilTag detections:** on every frame (36h11), with poses. Tag range comes from the registered depth image, with tag size as the fallback; tag-size range reads 5–11 % long at 10 px tag width.
- **Lidar scans:** cached on first use by `lidar.py`.

**Prepare only (the released prepared dataset):** `python -m pipeline.prepare RUN_DIR [--robots ...] [--jobs 4]
[--method-inputs] [--hash-bags]` takes the raw recording (`RUN_DIR/data/<robot>/`) to `RUN_DIR/results/{truth, inputs}`
with no SLAM method run. It does truth, inputs and lidar scans (plus, with `--method-inputs`, the
ORB-SLAM3-inertial CSV and OpenVINS input),
using the repo's registry and calibration folder only. It writes `prep_manifest.json` (code version, registry and
calibration hashes, applied time shift, the lidar/camera headings the fleet uses, per-step status) and refuses to
finish if the calibration check fails. Tested 12 Dec: S5 run 2 agv100 reproduced all 9,384 input files of the final
run byte for byte, and a second fresh run matched the first.

## Methods

| Name | Kind | What it is |
|---|---|---|
| `wheel_odom`, `wheel_odom_reint` | per robot | recorded / re-integrated wheel odometry (baselines) |
| `rtabmap_vo` | per robot | RTAB-Map RGB-D visual odometry (no loop closure); GBP's front end |
| `orbslam3` | per robot | ORB-SLAM3 RGB-D (upstream 4452a3c), largest map, offline final trajectory; also the sparse 3D landmark cloud `run/MapPoints.ply` when built with the map export (optional, not scored) |
| `orbslam3_vi` | per robot | ORB-SLAM3 RGB-D-inertial; needs the robot's committed Kalibr extrinsic and IMU noise model (else BLOCKED) |
| `openvins` | per robot | OpenVINS v2.7; diverges on this data (kept as a negative result) |
| `slam_toolbox` | per robot | SLAM Toolbox 2D mapping from `/scan` with re-integrated wheel odometry; laser mount uses CAD translation and per-robot scan/odometry hand-eye calibration, never the recorded `/tf_static` |
| `swarmslam` | fleet | Swarm-SLAM, N agents, `conditions` `off` / `on` (inter-robot sharing) |
| `gbp` | fleet | standard synchronous Gaussian Belief Propagation back end (`gbp_core.py`) over the front end's keyframes |
| `admm` | fleet | consensus ADMM (`admm_core.py`) on the same graph as GBP |
| `mesa`, `mesa_gn` | fleet | MESA edge-based consensus ADMM (`mesa_core.py`) on the same graph; local solver Levenberg–Marquardt (`mesa`, the reported variant) or undamped Gauss–Newton (`mesa_gn`) |
| `gtsam` | fleet | centralised GTSAM 4.2 Levenberg–Marquardt on the exact graph the distributed solvers solve, scored the same way; run by `scripts/data/gtsam_reference.py` rather than `run.py` because GTSAM's wheels need a separate environment |

GBP, ADMM and MESA share the front end, factors and initial values built by `fleet/gbp.py`, so their results differ only in the back end, and GTSAM gives the centralised optimum of that same graph.

Lidar hand-eye calibration rejects gross scan-ICP rotation outliers using a median/MAD consensus before computing the
rotation RMS. The RMS acceptance gate is still applied to the retained pairs, so a systematic rotation bias is not
removed by centring the residuals.

**GBP factors:**
- Front-end odometry between keyframes.
- Robot-tag sightings between robots, using both the observed cube centre and face normal. Because all four cube faces
  share one tag ID, GBP resolves the four 90-degree heading hypotheses against the initialized relative pose; factors
  with less than a 15-degree separation between the best and second-best hypotheses are rejected. Heading factors use
  a 10-degree noise sigma by default; `robot_heading`, `sighting_heading_sigma_deg`, and
  `heading_ambiguity_min_margin_deg` in `adapter_cfg.gbp` control this behavior.
- Wall-tag landmarks: the IDs come from the scenario's `landmark_ids` (the lab uses `[0, 1, 2, 3]`). A data-association gate rejects multi-tag boards whose IDs collide with the wall tags.
- Two optional lidar factors:
  - `lidar`: matches between robots (on by default; needs shared places; place recognition is not implemented).
  - `lidar_loops`: loop closures within each robot (on by default).

  The lidar adds a sensor the camera-only methods do not use, so report those runs as "GBP (… + lidar)". Lidar heading is measured per robot from its own odometry; the robot's chassis is masked within 0.30 m. All other GBP settings live in `fleet/gbp.py` `DEFAULTS`.

**GBP convergence:** synchronous GBP can diverge on graphs that are not walk-summable and have many loops. Planar pose graphs are usually not walk-summable, and dense tag sightings between robots add hundreds of loops (S4 six-robot run). Diagonal loading (Johnson, Bickson & Dolev 2009) is therefore **on by default** (`loading` 0.1, up to `outer_iters` 400 outer rounds of at most `max_iters` 400, stopping when the means move less than `outer_tol`). It converges to the same fixed point as plain GBP; `loading` 0 is plain synchronous GBP. The gauge prior on the first robot's first keyframe is soft (`gauge_sigma` 1 m): it only places the map, and a tight gauge pins the sighting-based initial frame, which can be off by metres (S1: agv100 0.39 m with a 1 mm gauge, 0.06 m with 1 m). GBP is pure Python on one core and runs fastest on a recent laptop (S1, 8 robots: 47 min on an Apple-silicon laptop against 2 h 40 min on a shared compute server).

**Calibration:** `orbslam3_vi` and `openvins` read the registry's Kalibr and noise paths under `calib_root`. The default is this repository's `calibration`.

**Where things run:** methods with RUNTIME `container` (RTAB-Map, ORB-SLAM3, OpenVINS, SLAM Toolbox, Swarm-SLAM) need the Singularity image; GBP is `local`. Run in two steps with the same config: (1) on the Singularity host with `"only_runtime": "container"`, (2) `runtime/pull_for_local.sh <host> <remote out> <local out>` (inputs and trajectories, ~40 MB for S1, ~100 MB with its truth; add the remote truth directory and registry as 4th and 5th arguments when they are not in the out folder), then locally with `"only_runtime": "local"`, `"out"` set to the local folder, `package` omitted (GBP reads only the cached inputs), and `truth`, `registry` and `adapter_cfg.gbp.registry` pointing at the pulled copies. Each step reports the other's methods as skipped. Tested on S1: 7 s pull, 98 MB.

**Runtimes:** methods with RUNTIME `container` run in Singularity. The work folder, image and mounted paths default to `$SCR` (else `~/mtg-slam-work`), `$MTG_SIF` (else `$SCR/sif/swarmslam.sif`) and `$MTG_BINDS` (colon-separated, else `$SCR`); the cfg keys `binds`, `sif` and `orb` override them per run, and `orb` also overrides the ORB-SLAM3 build (`runtime/orbslam3_build.sh` builds ORB-SLAM3, its headless example and the offline RGB-D-inertial runner).

**SLAM Toolbox:** requires the ROS 2 Humble `slam_toolbox` package in `swarmslam.sif`. The adapter synthesizes `odom -> base_footprint` from `odom_reint.tum`, reconstructs `base_footprint -> laser` from the robot registry and the recorded scans, then composes the resulting `map -> odom` transforms into a base-frame trajectory. Parallel robot jobs get stable, distinct ROS domains from the registry so their `/clock`, `/tf`, and `/scan` topics cannot mix. Scans are self-masked below 0.30 m by default; adjust `adapter_cfg.slam_toolbox.min_range_m` only if the robot geometry warrants it. The scored trajectory is SLAM Toolbox's **final pose graph**: after playback the runner saves it (`serialize_map`) and `runtime/slam_toolbox_export_graph.cc` (built against the image's karto_sdk) exports each kept scan's loop-closed pose; every scan time takes its nearest graph node's correction along the wheel odometry. Like ORB-SLAM3's offline final trajectory, loop closures therefore correct earlier poses. The online estimate (map->odom TF during the run) is kept in `online/`, not scored; SLAM Toolbox stamps each such transform 0.2 s (`transform_timeout`) after its scan, and the adapter shifts the stamps back. `scan_queue_size` is 10: with 1, about 2 % of scans were dropped while waiting for odometry TF. `slam_toolbox.json` reports `scans_dropped_by_message_filter`.

**OpenVINS:** apply `runtime/openvins_ros2_image_transport.patch` before building v2.7 against the bundled Humble image. It replaces only optional diagnostic image publishers.

## Truth and scoring

Ground truth comes from `config.truth`, from `<package>/truth`, or from an S4-style `source.mcap` + `manifest.json` (imported automatically).
- **Format:** the canonical directory holds `truth_floor.csv` plus `floor_plane.json` or `evaluation_window.json`.
- **Per-robot scoring:** planar ATE after SE(2) alignment, RPE over 1 s, and coverage. The reference point is each robot's colour camera, placed from the MoCap body with the per-layout offset in `robots.json` (see [calibration](../../calibration/README.md)).
- **Collaborative scoring:** each group of robots that shares a map is also scored as a team, with one alignment for the whole group.
- **Outputs:** each job writes `trajectory.tum` + `trajectory.json` and `eval/`; the run writes `summary.json` and `summary.md`.
- **Failures:** failed and blocked jobs stay in the report and make the runner exit non-zero.

## Maps

`pipeline.maps` runs at the end of `run.py` (cfg `"maps": true` by default) and builds, for every method, a 2D occupancy grid from the LiDAR scans and a 3D voxel map from the depth images, each scored against the same map built at the OptiTrack poses. Shared-map methods use one team alignment, the others one alignment per robot. Outputs go to `<out>/maps/`; see [docs/experiments.md](../../docs/experiments.md#rebuild-a-map) for rebuilding a map of a stored recording.

## Experiments

`experiments/extrinsic_sensitivity.py`, configured by `configs/sensitivity.example.json`, re-runs a visual-inertial method with its camera–IMU extrinsic perturbed one parameter at a time:
- translation along each IMU axis;
- rotation about each IMU axis;
- time offset;
- plus unperturbed repeats.

It reuses an existing run's inputs and truth and writes `results.json` and `results.md`.

## Tests

Run `make test` from the repository root with the virtual environment active.
