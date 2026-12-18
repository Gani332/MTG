# Historical notes for the 16 December snapshot

These notes describe the earlier scores and figure numbering. The original directory is preserved in commit 156ed9f. For the current release see the [companion](../../README.md).

# S7 | Coverage and repeated observations

Use recording_ids.csv for the three runs and rosters. Figure 19a uses S7-08-01. The aligned positions and reference coordinates in s7-01-paths.csv are in metres before the common display rotation. We reproduced the ADMM score of 5.47 cm over 38,456 supported 10 Hz positions and plotted the eight-minute motion interval. Missing samples break a path.

## Coverage and observations

distances.csv gives cumulative distance along each measured route. The analysis uses one-second steps, also reporting half-second steps for comparison. Every robot travelled at least 25 m. The 20 m boundary is specific to each robot. It measures distance travelled along its route. The pair test uses tag factors whose two timestamps fall inside the motion interval. In the first20 condition, each endpoint must fall within that robot's first 20 m. links.csv counts unordered pairs and the largest group linked by positional factors. The all condition retains later tag measurements too. The existing_pairs condition admits later measurements only for pairs with at least one initial positional observation. For recordings 2 and 3 that condition is identical to all.

coverage.csv uses laser scans retained in SLAM Toolbox, placed using the recorded scanner transform and interpolated reference poses supported for all eight robots. We omit flagged gaps and interpolation spans over 250 ms. The reported setting uses size 0.10 m, offset 0, range 0.30 to 8 m, a 0.35 m exclusion around each robot and min_scans 2 in each of the two reference recordings. Repeated returns in the same cell in one scan count once. Coverage measures agreement with cells seen in both other recordings. It does not estimate the fraction of the room's physical surface area mapped. Other grid settings are included for sensitivity checks. lane_transits.csv contains per-lane traversals from the acquisition analysis.

## Controlled GTSAM replay

We changed the retained observations of tags mounted on robots while preserving each graph's other factors, priors and initial estimates. interval_scores.csv reports shared error at matched keyframes in centimetres. early_cm and late_cm use the same full team alignment as team_cm and group errors by each robot's distance. Figure 19b uses distance_profile.csv. The final interval runs from 25 m to the end of each route. Percent reductions use first20 as the denominator. Table 4 uses the original trajectories on the regular benchmark grid.
