# Calibration evidence

The optical system tracks reflective markers. The mapping graph uses onboard measurements including printed AprilTags. These are separate observations.

## Optical reference

| Motive profile | Cameras | Mean 3D residual | 95th percentile | Geometry matches | Date assignments |
| --- | ---: | ---: | ---: | ---: | ---: |
| 6 November 2026 | 16 | 0.954 mm | 1.652 mm | 0 | 5 |
| 8 December 2026 | 14 | 1.049 mm | 1.052 mm | 14 | 6 |

The residuals come from the triangulation fields in the profiles. Each assignment uses the latest applicable profile before acquisition. When camera snapshots exist, the camera identifiers and all inter-camera distances must also agree to within 0.01 mm. This identifies the arrangement even if the room origin moves. Eleven assignments rely on dates alone. See [the profile table](../catalogue/optitrack.csv) for the source hashes and evidence per recording.

## Rebuilt bodies

On 10 December AGV100 and AGV103 were rebuilt in Motive. The SLAM inputs retain the earlier translations. Headings depend on acquisition time. Check the model definition with the date because Motive can reuse an ID. Positions below are relative to the marker pivot with forward and left positive.

| Robot | Motive ID | Heading correction | Registered x, y (mm) | Plate x, y (mm) | Planar difference |
| --- | ---: | ---: | ---: | ---: | ---: |
| AGV100 | 16 | −92.9° | 69, −1 | 45.6, 6.3 | 24.5 mm |
| AGV103 | 39 | +0.873° | 44, −8 | 49.2, −4.5 | 6.3 mm |

The plate fit uses the 18 mm grid, a nominal camera centre 168 mm ahead of the chassis centre and a plate centre 126 mm ahead and 0.9 mm left. The fit searches within 5° of the registered heading at 0.1° intervals and retains distinct hole assignments with maximum residual below 2 mm. The 10 December model definition from S5-08-01 yields one assignment per rebuilt body. The plate model and registry share chassis dimensions.

An alternative check fits the apparent rotation centre from the marker path over S5 turns. At 10 Hz we smooth angular speed over 0.5 s, retain contiguous samples between 0.3 and 2 rad/s outside flagged gaps, and require at least 45° of net rotation with total span at most 2.15 rad. We solve for one fixed centre per turn and use the median across turns. The estimated forward offset ranges from 46.5 to 50.8 mm for AGV100 and 51.9 to 52.5 mm for AGV103 across the three recordings. Translation during a turn and wheel slip can bias these estimates, especially laterally. Full results for every robot appear in [spins.csv](../catalogue/spins.csv).

## Evaluation reference for Table 4

The 16 December scores use the plate offset for AGV100 (45.6 mm forward, 6.3 mm left) for the rebuilt body in S1-08-02, S1-08-03 and all six S3 and three S5 recordings. AGV103 retains its recorded offset. The correction applies only when scoring against OptiTrack. Keep the original sensor and tag geometry when running SLAM. In the corrected evaluation pipeline the reference comes from `reference_lever_arm_from_pivot_m` for this asset. The results catalogue and reviewer guide use the corrected scores.

## Effect on the reported score

The [sensitivity table](../catalogue/sensitivity.csv) holds estimated trajectories, timestamps and headings fixed. It substitutes only the two alternative planar offsets in the optical reference and refits one rigid transform per team. The original scores are checked against the archive before comparison. Across 43 finite full-team solutions from 12 recordings, the median absolute change was 0.81 mm and the largest was 2.06 mm. Several solutions share a recording. These are sensitivity checks on existing outputs. An independent measurement of the mounted camera relative to the markers would be needed to establish absolute accuracy, including orientation. This sensitivity experiment uses the original 14 December baseline for both robots.

## Reproduction

The following checks require the original acquisition records, two Motive exports and the dated results archive. Supply paths to those files from a private copy. The first argument to optitrack.py is the parent of the acquisition folders.

```sh
python scripts/optitrack.py "$ACQUISITIONS" "$NOV_PROFILE" "$DEC_PROFILE"
python scripts/plate_check.py "$ACQUISITIONS/s5_human_pilots/373c7ff9b152/modeldef.bin"
python scripts/spin_check.py "$MTG_RESULTS"
python scripts/sensitivity.py "$ARCHIVE/results_final_20261214.zip"
```

For a further diagnostic, scripts/check_mounts.py fits relative motion from visual odometry and marker poses. It omits poorly constrained fits. A visual motion estimate may drift and cannot provide an independent physical survey.
