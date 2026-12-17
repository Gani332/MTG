# Find the files behind a result

[Start here](../README.md) · [Recording index](../catalogue/recordings.csv) · [Communication replays](../catalogue/replays.csv) · [Calibration](../calibration/README.md)

The paper uses **25 physical recordings**. The store holds 28. The three earlier S4 recordings for two, four and six robots remain in the archive. For those team sizes use the 11 December series identified in the catalogue. S6 replays the same measurements under different network conditions and adds no physical recordings.

## 1. Choose a recording

Open `reviewer.html` locally, choose a scenario and click a recording ID. Alternatively run

```sh
python3 mtg.py list
python3 mtg.py show S1-08-01
```

In **S1-08-01**, S1 means encounters, 08 means eight robots and 01 preserves the acquisition number. For example, S4-02-02 is the only two-robot recording in Table 4. Its position in the table is 1 even though the acquisition number is 02.

| Catalogue field | How to use it |
| --- | --- |
| recording_id | Join paper results and calibration records. |
| recording | Append this exact relative path to cleaned_data or results. S3 has a condition folder and S4 has a team-size folder. |
| bag_folder, run_id | Identify the original recording on the separate ROS 2 archive. |
| roster, robots | Use the space-separated IDs for this run. The calibration registry includes additional robots. |
| duration_s, release_epoch_s | Scheduled duration in seconds and start timestamp in Unix seconds. For scoring use the recorded evaluation window and excluded intervals. |
| streams_spanning, streams_expected | Counts of streams spanning the planned interval and expected streams. A spanning stream can still have gaps. |
| reference_coverage_pct | Percentage of reference instants supported on the evaluation grid. |
| table_position | Order within a slash-separated Table 4 cell. |
| *_median_cm | Median of the individual robot errors, with one alignment per robot. |
| *_team_cm, *_status, *_reported_groups | Team error in cm, stopping status and reported group sizes. Keep these together. A blank score is never zero. |

## 2. Open only what you need

For authorised users, STORE is the mounted project root or a local copy preserving its layout. The restricted UCL path is `/cs/research/intelsys/MRSLAM`. For S1-08-01 the folder map is

```text
STORE/
├── calibration/
│   ├── robots.json                         session and robot geometry
│   └── camera/camera_intrinsics.csv        match recording AND robot
├── cleaned_data/S1/2026-12-07_8robots_run1/
│   ├── prep_manifest.json                  source hashes and configuration
│   ├── VERIFY.txt                          preparation comparison
│   ├── inputs/agv100/                      one folder per robot
│   │   ├── rgbd.tar + rgbd.tar.sha256      RGB and registered depth
│   │   ├── imu.npz + clock.json            external IMU and time mapping
│   │   ├── scans.npz + odom_reint.tum      LiDAR and wheel odometry
│   │   └── apriltags.jsonl                 detections per frame
│   └── truth/                              reference poses and exclusions
└── results/
    ├── S1/2026-12-07_8robots_run1/
    │   ├── truth/                          reference used for scoring
    │   ├── per_robot/                      individual trajectories
    │   └── fleet/admm/                     graph.json and fleet.json
    │       └── agv100/trajectory.tum       one estimate per robot
    └── S6/2026-12-08_10robots_run1/
        └── online/gbp_C2/                  one incremental replay
```

**To check Table 4**, use results only. The [replay guide](experiments.md) gives the exact commands. For S4, Table 4 uses full recordings and the fleet-size analysis compares six-minute intervals. For S6, use the matching S4 ten-robot folder name directly under results/S6. The method and mode identify the appropriate link budget.

**To process sensor input**, start with one robot. On Linux, run these commands from the repository root. They verify a private copy before extracting it. Allow space for both the archive and the extracted frames.

```sh
set -e
STORE=/cs/research/intelsys/MRSLAM
SRC="$STORE/cleaned_data/S1/2026-12-07_8robots_run1/inputs/agv100"
mkdir -p work
DEST=$(mktemp -d "$PWD/work/agv100.XXXXXX")
cp "$SRC/rgbd.tar" "$SRC/rgbd.tar.sha256" "$DEST/"
(cd "$DEST" && sha256sum -c rgbd.tar.sha256 && tar -xf rgbd.tar)
echo "$DEST/rgbd"
```

Use the camera intrinsics for the same recording and robot. Check the matched timestamps in rgbd/pairs_host.txt, clock.json and the calibration metadata before fusing sensors. Use truth_floor.csv, evaluation_window.json and gt_outages.json together. Keep the store read-only during analysis.

## 3. Interpret the evidence

**Physical runs.** A single rigid alignment preserves relative positions in a shared map. A disconnected team has no full-team score (NC). D indicates divergence. A dagger marks a finite estimate at the iteration limit. Compare errors alongside coverage and convergence.

**Network replay.** Use [replays.csv](../catalogue/replays.csv) for Figure 18, including ATE_cm, scored_robots, status and the sizes of connected groups. An eight-robot score and a ten-robot score cover different populations. The archival [communication.csv](../catalogue/communication.csv) reports metres with less precision for batch runs. Online rows omit batch convergence. The paper companion contains the time series and milestones for Figure 18.

**Integrity.** Run `python3 scripts/audit_store.py "$STORE"` on a complete mount. This reads metadata, camera entries, file presence, results and replay locations. Add `--images` to stream and hash every paper RGB-D archive. That reads hundreds of gigabytes. To verify the calibration files independently on Linux, run `(cd "$STORE/calibration" && sha256sum -c SHA256SUMS)`.
