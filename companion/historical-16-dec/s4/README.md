# Historical notes for the 16 December snapshot

These notes describe the earlier scores and figure numbering. The original directory is preserved in commit 156ed9f. For the current release see the [companion](../../README.md).

# S4 · Physical fleet size and the contribution of additional robots

The recording identifiers refer to ../recording_ids.csv. This analysis uses results_final_20261214.zip (SHA-256 dc7095561f29bf9483d7999663b02c246ead392de8b7ecd06c1d4c90a5a2fb4b). The optical reference uses a fitted floor plane. The camera calibration and marker offset checks in the companion guide do not independently verify the floor by survey.

## Figure 14 · Physical teams

physical10.csv gives matched GTSAM (x, y) and OptiTrack (rx, ry) camera positions in metres and elapsed seconds (t) for S4-10-01. We fit all ten trajectories together and break lines over missing samples. physical.csv reports shared ATE in centimetres at 10 Hz for each connected fleet over the first six minutes. For ten robots we use the N10_360s graphs. Table 4 reports full eight-minute scores for these recordings. See ../s4_360s.csv and ../solver_flags.csv for convergence status. No team score is defined for the two disconnected recordings.

overlap.csv reports pairwise spatial overlap of LiDAR returns. We transform scan endpoints at SLAM Toolbox graph nodes using OptiTrack poses and omit unsupported poses, ranges outside 0.30–8 m and points within 35 cm of tracked robots. A robot observes a 10 cm cell if at least two scans end in it. The percentage is the cell intersection divided by the union, multiplied by 100. We include alternative cell sizes, grid origins and thresholds. Common cells describe spatial overlap and do not establish correct feature matches.

## Figure 15 · Connectivity

For each ten-robot recording, use the rows of counts.csv with window=motion, kind=any and balanced=True. There are 25, 100, 100 and 25 selections of two, four, six and eight robots with equal numbers in each row. We divide connected by total per recording and show the minimum and maximum of the three percentages. The selections overlap and are not independent trials.

subsets.csv describes the selections, edges.csv lists measurement counts and nested.csv gives the selections corresponding to the physical layouts by slot. We check connectivity through measurements between retained robots and through shared fixed landmarks. The result describes links in the recorded graph. It cannot establish the time of an online merge or the correctness of a link.

## Figure 16 · Error of the same six trajectories

The original six in each ten-robot recording are AGVs 101, 105, 100, 112, 109 and 110. The four alternatives add one robot from each row, chosen from AGVs 111 and 114 in one row and 106 and 103 in the other. pair_comparison.csv lists every result by recording and robot identity. retained_6.csv gives the values by route slot. fits.csv gives the nested comparisons, including disconnected selections (NC). The range describes four choices of participants, not a confidence interval.

We optimise measurements from the first six minutes. Feature detection and matching already took place on the original recording. We discard constraints involving excluded robots and initialise each graph from odometry and relative measurements among retained robots and landmarks. The reference frame is anchored to the first retained robot. Initial poses from the full team and OptiTrack poses are excluded from the optimisation. We retain the original weak prior strength and robust losses.

Each solution is scored with one rigid planar alignment over the same six robots at identical supported camera keyframes. The support hash identifies these keyframes and reference positions within each recording. We exclude flagged outages and interpolate only across gaps up to 250 ms. This score differs in scope and sampling from the full-team score in Figure 14. The two- and four-robot physical rosters differ, and identities and spacing can change across physical fleet sizes. Comparisons with fixed robots are always within a single ten-robot recording.
