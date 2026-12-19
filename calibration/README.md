# Calibration

This folder holds every calibration result used by the benchmark, and the evidence behind each one. The robot registry ([robots.json](../publication/pipeline/robots.json)) names the file each robot uses, relative to this folder. The pipeline reads the files from here: `calib_root` defaults to this folder. `prepare.py` records each file's SHA-256 in the cleaned-data manifests, so result files are never edited after use.

## What is calibrated

| Quantity | Where | Method and evidence |
| --- | --- | --- |
| Camera intrinsics | [camera/](camera/) and each recording (`/camera/color/camera_info`) | D455 factory values, exported per robot during preparation. Kalibr's refitted intrinsics did not repeat between clips, so they are not used. |
| External IMU noise (Allan variance) | [ext_imu/](ext_imu/) `<robot>/allan_<date>/` | [Noise characterisation](ext_imu/noise.md), with one row per static recording in [results](ext_imu/results.md) |
| Camera-to-IMU extrinsic and time shift (Kalibr) | [ext_imu/](ext_imu/) `<robot>/kalibr_<date>/` | [Kalibr procedure](ext_imu/kalibr.md), per-robot [results](ext_imu/results.md) and [extrinsic sensitivity](ext_imu/extrinsic_sensitivity.md) |
| Calibration targets | [targets/](targets/) | Kalibr AprilGrid boards (PDF and YAML) |
| Lidar heading per MoCap session | [lidar/](lidar/) | [Lidar README](lidar/README.md) |
| Camera (visual odometry) heading per MoCap session | [camera_yaw/](camera_yaw/) | [Camera heading README](camera_yaw/README.md) |
| Optical reference and camera-to-marker offsets | [mocap/](mocap/), registry `lever_arm_from_pivot_m`, `mocap_assets` | [Below](#mocap-reference-and-camera-to-marker-offsets) |

The tools that produced these results are in [scripts/calibration/](../scripts/calibration/). Some older noise files name `docs/EXT_IMU_KALIBR.md` in their header comment. That procedure is now [ext_imu/kalibr.md](ext_imu/kalibr.md).

## MoCap reference and camera-to-marker offsets

The optical system tracks reflective markers. The mapping graph uses onboard measurements including printed AprilTags. These are separate observations.

### Optical reference

| Motive profile | Cameras | Mean 3D residual | 95th percentile | Geometry matches | Date assignments |
| --- | ---: | ---: | ---: | ---: | ---: |
| 6 November 2026 | 16 | 0.954 mm | 1.652 mm | 0 | 5 |
| 8 December 2026 | 14 | 1.049 mm | 1.052 mm | 14 | 6 |

The residuals come from the triangulation fields in the profiles. Each assignment uses the latest applicable profile before acquisition. When camera snapshots exist, the camera identifiers and all inter-camera distances must also agree to within 0.01 mm. This identifies the arrangement even if the room origin moves. Eleven assignments rely on dates alone. See [the profile table](../catalogue/optitrack.csv) for the source hashes and evidence per recording.

### Camera offsets used for scoring

Each robot's reference trajectory is the position of its colour camera, computed from the Motive body pose and a planar offset from the marker pivot to the camera. The offset depends on how the markers sit on that robot, so the registry stores one per marker layout (`mocap_assets[].reference_lever_arm_from_pivot_m`; robots without an entry use `lever_arm_from_pivot_m`). The offset is used only when scoring against OptiTrack. SLAM inputs keep the sensor and tag geometry of the robot itself. Positions below are in millimetres, forward and left positive.

| Robot | Motive layout | Camera x, y (mm) | Method |
| --- | --- | ---: | --- |
| AGV100 | ID 45 (until 10 Dec) | 67.5, −3.8 | Robot sightings |
| AGV100 | ID 16 (from 10 Dec) | 45.6, 6.3 | Plate fit, 10 Dec definition (0.77 mm residual) |
| AGV101 | ID 17 | 42, 3 | Registered; plate fit 38.4, 2.7 |
| AGV103 | ID 41 (until 8 Dec) | 27.6, −8.1 | Plate fit, 25 Nov definition (0.52 mm) |
| AGV103 | ID 41 (8 Dec layout) | 54.5, 5.7 | Robot sightings |
| AGV103 | ID 39 (from 10 Dec) | 49.3, −4.4 | Plate fit, 10 Dec definition |
| AGV105 | ID 24 | 44.6, −3.4 | Plate fit on four of five markers (1.17 mm) |
| AGV106 | ID 25 | 45.8, −11.7 | Lateral from the 25 Nov plate fit, forward from robot sightings |
| AGV109 | ID 29 | 31.2, −8.1 | Plate fit |
| AGV110 | ID 43 | 64.1, 1.4 | Robot sightings |
| AGV111 | ID 30 | 49, 9 | Registered; plate fit 52.8, 9.9 |
| AGV112 | ID 31 | 47, 0 | Registered; plate fit 45.6, −4.5 |
| AGV114 | ID 38 | 38, −4 | Registered; plate fit 38.4, −4.5 |

**Plate fit.** The markers sit in an 18 mm hole grid on the top plate. Given a Motive model definition ([mocap/](mocap/)), the fit places each body's markers on that grid using the registry heading, a camera centre 168 mm ahead of the chassis centre and a plate centre 126 mm ahead and 0.9 mm left, all from the manufacturer's CAD model. It searches within 5° of the heading at 0.1° steps and keeps hole assignments with a maximum residual below 2 mm. Where a registered offset measured on the robot agrees with the plate fit to within 4.7 mm, the registered value is kept.

**Robot sightings.** Two layouts were rebuilt before their definitions were exported, and AGV110's body changed. For these, [camera_offset_sightings.py](../scripts/calibration/camera_offset_sightings.py) uses sightings of one robot's AprilTag box by another robot's camera. Each box is fixed relative to its camera, so a sighting combined with the OptiTrack poses of both robots constrains both offsets. All offsets in a recording are solved jointly, with AGV112, AGV114 and AGV111 held at their plate values. With any one of those three withheld, the method recovered its offset to within 1–5 mm. It agreed with the plate fit on every other layout except AGV106, where the two differed by 7 mm. Per-recording estimates are in [mocap/camera_offset_sightings.csv](mocap/camera_offset_sightings.csv), including the three hold-out solutions.

**Rotation centre.** An independent check fits the apparent rotation centre from the marker path during turns. At 10 Hz, angular speed is smoothed over 0.5 s, contiguous samples between 0.3 and 2 rad/s outside flagged gaps are kept, and each turn must cover at least 45°. One fixed centre is solved per turn and the median is taken over turns. Translation during a turn and wheel slip bias these estimates, especially laterally, so they serve as a check only. Results for every robot are in [spins.csv](../catalogue/spins.csv).

### Effect on the reported score

The [sensitivity table](../catalogue/sensitivity.csv) holds estimated trajectories, timestamps and headings fixed and substitutes only alternative planar offsets for AGV100 and AGV103 in the reference, refitting one rigid transform per team. Across 43 full-team solutions from 12 recordings, the median absolute change in team error was 0.81 mm and the largest 2.06 mm. The offsets therefore matter at the millimetre level, well below the differences between methods.

### Reproduction

```sh
python scripts/plate_check.py calibration/mocap/modeldef_20261210.bin
python scripts/plate_check.py calibration/mocap/modeldef_20261125.bin
python scripts/calibration/camera_offset_sightings.py "$STORE/cleaned_data/S1/2026-12-11_8robots_run3" --fixed agv112:45.6,-4.5 agv114:38.4,-4.5 agv111:52.8,9.9
python scripts/spin_check.py "$STORE/results"
```

`plate_check.py` takes each body's heading from the definition rather than the registry. For AGV103 ID 41 in the 25 November definition it settles on a different hole assignment (34.8, 13.5 mm); with the registry heading the fit gives the value in the table. The optical-reference check (`scripts/optitrack.py`) and the sensitivity table (`scripts/sensitivity.py`) need the original Motive profiles and results archive, which are not part of the release.
