# Find the files behind a result

[Start here](../README.md) · [Recording index](../catalogue/recordings.csv) · [Communication replays](../catalogue/replays.csv) · [Calibration](../calibration/README.md)

The paper uses **25 physical recordings**, and the store holds all of them. Every recording has its original robot recordings (raw_data) and benchmark results (results). Six recordings, one per physical scenario, also have prepared sensor inputs (cleaned_data): S1-08-03, S2-08-03, S3B-08-02, S4-10-03, S5-08-02 and S7-08-01. The other inputs can be prepared from the raw recordings with the pipeline. S6 replays the same measurements under different network conditions and adds no physical recordings.

## 1. Choose a recording

Open `reviewer.html` locally, choose a scenario and click a recording ID. Alternatively run

```sh
python3 mtg.py list
python3 mtg.py show S1-08-01
```

In **S1-08-01**, S1 means encounters, 08 means eight robots and 01 preserves the acquisition number. For example, S4-02-02 is the only two-robot recording in Table 3. Its position in the table is 1 even though the acquisition number is 02.

| Catalogue field | How to use it |
| --- | --- |
| recording_id | Join paper results and calibration records. |
| recording | Append this exact relative path to raw_data, cleaned_data or results. S3 has a condition folder and S4 has a team-size folder. |
| bag_folder, run_id | Identify the original recording session; its ROS 2 bags are in raw_data under the `recording` path. |
| roster, robots | Use the space-separated IDs for this run. The calibration registry includes additional robots. |
| duration_s, release_epoch_s | Scheduled duration in seconds and start timestamp in Unix seconds. For scoring use the recorded evaluation window and excluded intervals. |
| streams_spanning, streams_expected | Counts of streams spanning the planned interval and expected streams. A spanning stream can still have gaps. |
| reference_coverage_pct | Percentage of reference instants supported on the evaluation grid. |
| table_position | Order within a slash-separated Table 3 cell. |
| *_median_cm | Median of the individual robot errors, with one alignment per robot. |
| *_team_cm, *_status, *_reported_groups | Team error in cm, stopping status and reported group sizes. Keep these together. A blank score is never zero. |

## 2. Open only what you need

STORE is the root of the data store. Browse or download it at <https://genomicsdata.cs.ucl.ac.uk/MRSLAM/>; inside UCL it is mounted at `/cs/research/intelsys/MRSLAM`. A local copy works if it keeps the layout. For S1-08-03 the folder map is

```text
STORE/
├── calibration/
│   ├── robots.json                         session and robot geometry
│   └── camera/camera_intrinsics.csv        match recording AND robot
├── raw_data/S1/2026-12-11_8robots_run3/
│   └── agv100/                             one folder per robot
│       ├── sensors/                        ROS 2 bag (MCAP)
│       ├── SHA256SUMS                      checksums for the folder
│       └── bag_windows.json, *.log         recording session records
├── cleaned_data/S1/2026-12-11_8robots_run3/
│   ├── prep_manifest.json                  source hashes and configuration
│   ├── VERIFY.txt                          preparation comparison
│   ├── inputs/agv100/                      one folder per robot
│   │   ├── rgbd.tar + rgbd.tar.sha256      RGB and registered depth
│   │   ├── imu.npz + clock.json            external IMU and time mapping
│   │   ├── scans.npz + odom_reint.tum      LiDAR and wheel odometry
│   │   └── apriltags.jsonl                 detections per frame
│   └── truth/                              reference poses and exclusions
└── results/
    ├── trajectory_results.csv              every trajectory score
    ├── maps_results.csv                    every map score
    ├── recording_index.csv                 one row per results folder
    ├── S1/2026-12-11_8robots_run3/
    │   ├── truth/                          reference used for scoring
    │   ├── per_robot/                      individual trajectories
    │   ├── fleet/admm/                     graph.json and fleet.json
    │   │   └── agv100/trajectory.tum       one estimate per robot
    │   └── maps/gtsam/                     2d/ occupancy grid, 3d/ voxel map
    └── S6/2026-12-08_10robots_run1/
        └── online/gbp_C2/                  one incremental replay
```

**To check Table 3**, use results only. The [replay guide](experiments.md) gives the exact commands. For S4, Table 3 uses full recordings and the fleet-size analysis compares six-minute intervals. For S6, use the matching S4 ten-robot folder name directly under results/S6. The method and mode identify the appropriate link budget.

**To check a map result**, use `results/maps_results.csv`, which has one row per recording, method and map type, or open `maps/summary.md` in a recording's results folder. Each method folder under maps holds the map built from the estimated poses (`estimate.*`), the same map built at the OptiTrack poses (`reference.*`), the scores (`occgrid.json` or `voxel3d.json`) and a preview image. `python3 scripts/data/maps_results.py "$STORE/results" out.csv` rebuilds the index from the maps.json files without re-scoring.

**To process sensor input**, start with one robot. On Linux, run these commands from the repository root. They verify a private copy before extracting it. Allow space for both the archive and the extracted frames.

```sh
set -e
STORE=/cs/research/intelsys/MRSLAM
SRC="$STORE/cleaned_data/S1/2026-12-11_8robots_run3/inputs/agv100"
mkdir -p work
DEST=$(mktemp -d "$PWD/work/agv100.XXXXXX")
cp "$SRC/rgbd.tar" "$SRC/rgbd.tar.sha256" "$DEST/"
(cd "$DEST" && sha256sum -c rgbd.tar.sha256 && tar -xf rgbd.tar)
echo "$DEST/rgbd"
```

Use the camera intrinsics for the same recording and robot. Check the matched timestamps in rgbd/pairs_host.txt, clock.json and the calibration metadata before fusing sensors. Use truth_floor.csv, evaluation_window.json and gt_outages.json together. Keep the store read-only during analysis.

## 3. Interpret the evidence

**Physical runs.** A single rigid alignment preserves relative positions in a shared map. A disconnected team has no full-team score (NC). D indicates divergence. A dagger marks a finite estimate at the iteration limit. Compare errors alongside coverage and convergence.

**Network replay.** Use [replays.csv](../catalogue/replays.csv) for Figure 9, including ATE_cm, scored_robots, status and the sizes of connected groups. An eight-robot score and a ten-robot score cover different populations. The archival [communication.csv](../catalogue/communication.csv) reports metres with less precision for batch runs. Online rows omit batch convergence. The paper companion contains the time series and milestones for Figure 9.

**Maps.** The 2D maps are occupancy grids built from the LiDAR scans; the 3D maps are voxel maps built from the D455 depth images. Each is scored against the same map built at the OptiTrack poses: precision and recall of occupied cells within 5 and 10 cm (f1_10cm combines the two), occupied-cell IoU, the rate of cells the two maps label differently, and the area or volume each map observes. Shared-map methods use one alignment for the team, so a broken merge shows up as doubled walls; the other methods use one alignment per robot. A SKIPPED row gives its reason in that recording's maps.json. A map built at the reference poses still depends on sensor range and coverage, so compare methods within one recording.

**Integrity.** Run `python3 scripts/audit_store.py "$STORE"` on a complete mount. It checks every recording's raw folders, results and camera entries, and, for the six recordings with prepared inputs, the manifests, verification reports and input files. It also checks the S6 replay locations. Add `--images` to verify every raw recording against its SHA256SUMS and hash every RGB-D archive; that reads about 1 TB. To verify the calibration files independently on Linux, run `(cd "$STORE/calibration" && sha256sum -c SHA256SUMS)`.
