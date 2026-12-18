# Calibration

This folder holds every calibration result used by the benchmark, and the evidence behind each one. The robot registry ([robots.json](../publication/pipeline/robots.json)) names the file each robot uses, relative to this folder. The pipeline reads the files from here: `calib_root` defaults to this folder. `prepare.py` records each file's SHA-256 in the cleaned-data manifests, so result files are never edited after use.

## What is calibrated

| Quantity | Where | Method and evidence |
| --- | --- | --- |
| Camera intrinsics | Each recording (`/camera/color/camera_info`) | D455 factory values, exported per robot during preparation. Kalibr's refitted intrinsics did not repeat between clips, so they are not used. |
| External IMU noise (Allan variance) | [ext_imu/](ext_imu/) `<robot>/allan_<date>/` | [Noise characterisation](ext_imu/noise.md), with one row per static recording in [results](ext_imu/results.md) |
| Camera-to-IMU extrinsic and time shift (Kalibr) | [ext_imu/](ext_imu/) `<robot>/kalibr_<date>/` | [Kalibr procedure](ext_imu/kalibr.md), per-robot [results](ext_imu/results.md) and [extrinsic sensitivity](ext_imu/extrinsic_sensitivity.md) |
| Calibration targets | [targets/](targets/) | Kalibr AprilGrid boards (PDF and YAML) |
| Lidar heading per MoCap session | [lidar/](lidar/) | [Lidar README](lidar/README.md) |
| Camera (visual odometry) heading per MoCap session | [camera_yaw/](camera_yaw/) | [Camera heading README](camera_yaw/README.md) |
| Optical reference and camera-to-marker offsets | registry `lever_arm_from_pivot_m`, `mocap_assets` | [Below](#mocap-reference-and-camera-to-marker-offsets) |

The tools that produced these results are in [scripts/calibration/](../scripts/calibration/). Some older noise files name `docs/EXT_IMU_KALIBR.md` in their header comment. That procedure is now [ext_imu/kalibr.md](ext_imu/kalibr.md).

## MoCap reference and camera-to-marker offsets

The optical system tracks reflective markers. The mapping graph uses onboard measurements including printed AprilTags. These are separate observations.

### Optical reference

| Motive profile | Cameras | Mean 3D residual | 95th percentile | Geometry matches | Date assignments |
| --- | ---: | ---: | ---: | ---: | ---: |
| 6 November 2026 | 16 | 0.954 mm | 1.652 mm | 0 | 5 |
| 8 December 2026 | 14 | 1.049 mm | 1.052 mm | 14 | 6 |

The residuals come from the triangulation fields in the profiles. Each assignment uses the latest applicable profile before acquisition. When camera snapshots exist, the camera identifiers and all inter-camera distances must also agree to within 0.01 mm. This identifies the arrangement even if the room origin moves. Eleven assignments rely on dates alone. See [the profile table](../catalogue/optitrack.csv) for the source hashes and evidence per recording.

### Rebuilt bodies

On 10 December AGV100 and AGV103 were rebuilt in Motive. The SLAM inputs retain the earlier translations. Headings depend on acquisition time. Check the model definition with the date because Motive can reuse an ID. Positions below are relative to the marker pivot with forward and left positive.

| Robot | Motive ID | Heading correction | Registered x, y (mm) | Plate x, y (mm) | Planar difference |
| --- | ---: | ---: | ---: | ---: | ---: |
| AGV100 | 16 | −92.9° | 69, −1 | 45.6, 6.3 | 24.5 mm |
| AGV103 | 39 | +0.873° | 44, −8 | 49.2, −4.5 | 6.3 mm |

The plate fit uses the 18 mm grid, a nominal camera centre 168 mm ahead of the chassis centre and a plate centre 126 mm ahead and 0.9 mm left. The fit searches within 5° of the registered heading at 0.1° intervals and retains distinct hole assignments with maximum residual below 2 mm. The 10 December model definition from S5-08-01 yields one assignment per rebuilt body. The plate model and registry share chassis dimensions.

An alternative check fits the apparent rotation centre from the marker path over S5 turns. At 10 Hz we smooth angular speed over 0.5 s, retain contiguous samples between 0.3 and 2 rad/s outside flagged gaps, and require at least 45° of net rotation with total span at most 2.15 rad. We solve for one fixed centre per turn and use the median across turns. The estimated forward offset ranges from 46.5 to 50.8 mm for AGV100 and 51.9 to 52.5 mm for AGV103 across the three recordings. Translation during a turn and wheel slip can bias these estimates, especially laterally. Full results for every robot appear in [spins.csv](../catalogue/spins.csv).

### Evaluation reference for Table 3

The 18 December evaluation registry uses the dated marker layouts in [robots.json](../publication/pipeline/robots.json). The physical offsets used to construct the graphs are unchanged. For scoring, use the reference offset valid for the entire evaluation window. See [the comparison](../companion/reference_comparison.csv) for 106 solutions on 23 recordings. The 87 solutions used for shared maps are supplemented by 19 Gauss–Newton MESA runs for this sensitivity check only. The median and maximum absolute changes from the 16 December reference are 0.50 and 1.11 mm.

| Layout | Source of planar camera offset | Limits |
|---|---|---|
| AGV100 before the 10 December rebuild | Robot tag sightings in S2-08-03 and S4-10-01 to 03 | The original definition is unavailable. The later body uses a plate fit. |
| AGV103 on 8 December | Tag sightings from the three S4 ten-robot runs | The earlier and later definitions have separate plate fits. |
| AGV110 on 8 December | Tag sightings from the same S4 recordings | The original definition is unavailable. |
| AGV106 | Forward component from sightings and lateral component from plate geometry | Separate camera and tag-box fits both indicated a forward displacement from nominal geometry. |

Some calibration observations come from evaluation recordings. This comparison measures sensitivity to the offsets. Absolute mount accuracy requires an independent physical survey. The registry documents the dates, fitted offsets, controls and exceptions for individual robots.

### Historical checks before the fleet revision

The 16 December scores use the plate offset for AGV100 (45.6 mm forward, 6.3 mm left) for the rebuilt body in S1-08-02, S1-08-03 and all six S3 and three S5 recordings. AGV103 retains its recorded offset. The correction applies only when scoring against OptiTrack. Keep the original sensor and tag geometry when running SLAM. In the corrected evaluation pipeline the reference comes from `reference_lever_arm_from_pivot_m` for this asset. The results catalogue and reviewer guide use the corrected scores.

### Earlier AGV100 and AGV103 sensitivity check

The [sensitivity table](../catalogue/sensitivity.csv) holds estimated trajectories, timestamps and headings fixed. It substitutes only the two alternative planar offsets in the optical reference and refits one rigid transform per team. The original scores are checked against the archive before comparison. Across 43 finite full-team solutions from 12 recordings, the median absolute change was 0.81 mm and the largest was 2.06 mm. Several solutions share a recording. These are sensitivity checks on existing outputs. An independent measurement of the mounted camera relative to the markers would be needed to establish absolute accuracy, including orientation. This sensitivity experiment uses the original 14 December baseline for both robots.

### Plate diagnostics against the earlier registry

The model definition saved with S3A-08-03 is byte-identical across all six S3 recordings and holds eight bodies. Applying the same plate fit to each gives the table below. AGV106 is absent from that file, so its row uses the 25 November definition, whose body matches the registered heading to 0.1°. For every body present in more than one dated definition (25 November, 10 December, S3), the fitted offsets agree to 0.1 mm.

| Robot | Motive ID | Registered x, y (mm) | Plate x, y (mm) | Planar difference |
| --- | ---: | ---: | ---: | ---: |
| AGV114 | 38 | 38, −4 | 38.4, −4.5 | 0.6 mm |
| AGV101 | 17 | 42, 3 | 38.4, 2.7 | 3.6 mm |
| AGV111 | 30 | 49, 9 | 52.8, 9.9 | 3.9 mm |
| AGV105 | 24 | 45, −5 | 45.6, −4.5 (4.0 mm residual) | 0.8 mm |
| AGV112 | 31 | 47, 0 | 45.6, −4.5 | 4.7 mm |
| AGV106 | 25 Nov | 47, 0 | 38.4, −11.7 | 14.5 mm |
| AGV109 | 29 | 47, 0 | 31.2, −8.1 | 17.8 mm |

AGV111 has a second assignment 36 mm further back. Its spin estimate rejects it. AGV105 has no assignment below the 2 mm acceptance limit, probably because one marker has moved. A diagnostic search with a 6 mm cutoff finds a best candidate with a 4.0 mm residual (45.6, −4.5 mm), which agrees with the registered offset. That candidate is not an accepted fit.

In the earlier registry, offsets measured on the robots agreed with the plate to within 4 mm. AGV106, AGV109 and AGV112 carry the fleet default (47, 0) and differ by 4.7 to 17.8 mm. Table 4 still uses the registered values for these three robots. The sensitivity check above found a median change of 0.81 mm and a maximum of 2.06 mm for the AGV100 and AGV103 offsets it tested. Those figures apply only to that test. For the evaluation revision, use the comparison above. The AGV109 plate value applies to S3A-08-01 to 03 and S3B-08-01 to 03. It probably also applies to S4-10-01 to 03: its registered heading was derived from motion and still lands on this body's grid to within 0.1°. No saved definition proves that. No definition is available for AGV100 ID 45 before 10 December, AGV103 ID 41 before 10 December, or the changed AGV110 body. The current registry records the reconstructed translations and the recovered 7 December definition for AGV103.

### Reproduction

The following checks require the original acquisition records, two Motive exports and the dated results archive. Supply paths to those files from a private copy. The first argument to optitrack.py is the parent of the acquisition folders.

```sh
python scripts/optitrack.py "$ACQUISITIONS" "$NOV_PROFILE" "$DEC_PROFILE"
python scripts/plate_check.py "$ACQUISITIONS/s5_human_pilots/373c7ff9b152/modeldef.bin"
python scripts/plate_check.py "$ACQUISITIONS/s3_collection/3fc4720faa52/modeldef.bin"
python scripts/plate_check.py "$ACQUISITIONS/s3_collection/3fc4720faa52/modeldef.bin" --diagnostic-cutoff 6  # AGV105 diagnostic candidate only
python scripts/spin_check.py "$MTG_RESULTS"
python scripts/sensitivity.py "$ARCHIVE/results_final_20261214.zip"
```

For a further diagnostic, scripts/check_mounts.py fits relative motion from visual odometry and marker poses. It omits poorly constrained fits. A visual motion estimate may drift and cannot provide an independent physical survey.
