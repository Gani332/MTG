# MTG Dataset results

The tables in this directory come from the final results on the data store (results/trajectory_results.csv, SHA-256
bae7b669f21fa8e6e4c291e61ac25948b3d1f7105c2b2081e556bdc7389b248e, and results/S6/s6_results.csv, SHA-256
d657d3a534fe4b0b71bc6b43bfd9c2596d61fc69cb468888d1762dbd89063d5c). Scores are planar errors against the OptiTrack reference, which uses a fitted floor plane and the per-layout camera offsets in [calibration/README.md](../calibration/README.md).

## Calibration checks

optitrack_profiles.csv identifies the two Motive camera profiles by SHA-256 and distinguishes the 14 recordings with matching camera layouts from the 11 assigned by date. Numeric Motive IDs may be reused across sessions.

turn_checks.csv gives the median apparent pivot from turns of at least 45° in S5. Wheel slip and translation can bias this diagnostic. mount_sensitivity.csv holds the sensitivity test described in the calibration guide: estimates, timestamps and headings are held fixed and only the camera offsets of AGV100 and AGV103 are changed. The last column reports the signed change in millimetres.

## Recordings and comparisons

Join tables on recording_id. recording_ids.csv lists bag folders, recording order, roster, duration and recording quality. There are 25 recordings, 194 robot trajectories and 25.2 scheduled robot-hours. S4 uses complete recordings in the main results table. The three rows of s4_360s.csv are the first six minutes of the same ten-robot recordings, for comparison with the shorter S4 team sizes. s6_results.csv lists all 75 communication experiments and their statuses. communication_caps.csv gives the budget in bytes per directed link per 100 ms round.

benchmark_results.csv gives each entry of the main results table in centimetres; it is the same as catalogue/recordings.csv. The table_position column identifies the order within cells. For each recording the four individual methods summarise all robots with the median planar root mean square position error, using robots whose run completed. individual_summary.csv gives the same medians at full precision, with the wheel-odometry baselines and median coverage. Every individual score comes from a robot-specific rigid fit without rescaling. In S4-02-02 the ORB-SLAM3 inertial median of 247.13 cm reflects one robot that tracked well and one that lost tracking.

## Team scores

graph_check.csv verifies the initial states, times and input factors in the distributed graphs, omitting final poses and solver weights. Each GTSAM input hash matched the ADMM graph. The measurements left the two-robot S4 recording disconnected and the four-robot recording in two pairs.

all_outcomes.csv holds every scored row for the 25 recordings, including failed runs, partial results, disconnected groups and scores in metres. A method with no row for a robot has no reported score for it. export_status is the scorer's status. Use assessment and benchmark_results.csv to interpret convergence and divergence before quoting any score. The five standard MESA cases in solver_flags.csv have explicit divergence messages in their run logs and are excluded from performance summaries. The mesa_gn variant is separate. Additional methods such as OpenVINS and Swarm-SLAM have incomplete results or very large errors and require separate validation before interpretation.

## Maps

maps.csv gives the map scores behind the mapping table for ORB-SLAM3, SLAM Toolbox, GTSAM and MESA in all 25 recordings, one row per recording, method and map type (2d occupancy grid from LiDAR, 3d voxel map from depth). It is a subset of results/maps_results.csv on the data store, which covers every method. f1_10cm is the table value: the harmonic mean of the precision and recall of occupied cells within 10 cm of the reference map, which is built from the same scans or depth images at the OptiTrack poses. ORB-SLAM3 and SLAM Toolbox maps align each robot separately (align=robot); GTSAM and MESA align the team as one (align=team). A SKIPPED row is a diverged solution (D in the table). For the disconnected S4-02-02 and S4-04-02 teams the store still scores a map with one alignment across the separate groups; the table reports NC because no shared frame exists.

The figure comparing shared maps uses the GTSAM 2D maps of S4-04-02, S4-10-03, S3B-08-01 and S3B-08-03, and the arena figure uses the GTSAM 3D map of S1-08-01 (maps/gtsam/3d/estimate.ply in each results folder). [docs/experiments.md](../docs/experiments.md#rebuild-a-map) shows how to rebuild a map.

## Scenario analyses

The s1, s2, s3, s4, s5, s6 and s7 folders contain the data behind Figures 2–10. Each subfolder includes a guide. In S4 each selection is initialised from its own retained measurements. In S1, S2, S3 and S7 the graph replays keep the starting poses, weak priors, gauge, odometry, fixed landmarks and laser measurements from each recording. We vary only observations of tags on robots within the motion window. The GTSAM Levenberg–Marquardt fits use the original factor weights and robust losses. We check the custom tag Jacobians numerically, require a non-increasing objective and check that the optimiser returns before the iteration limit. Solutions for each recording use one rigid team alignment per fit at the same camera keyframes with valid reference support. We exclude flagged outages and interpolate reference poses only across intervals up to 250 ms. Table 3 instead reports the exported scores on a regular grid. A controlled replay tests sensitivity to specific measurements in an existing graph. It does not reconstruct when a system would have detected or communicated a match online.
