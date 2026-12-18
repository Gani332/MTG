# Historical notes for the 16 December snapshot

These notes describe the earlier scores and figure numbering. The original directory is preserved in commit 156ed9f. For the current release see the [companion](../../README.md).

# Figure 13 · Single and repeated rendezvous

The 16 December evaluation revision described in the parent guide applies to all six recordings. The archived SLAM inputs are unchanged.

The six S3 recordings use AGV109. The input archive results_final_20261214.zip has SHA-256 dc7095561f29bf9483d7999663b02c246ead392de8b7ecd06c1d4c90a5a2fb4b. The optical reference uses a fitted floor plane. The camera calibration and marker offset checks in the companion guide do not independently verify the floor by survey. Use recording_id to look up the original bag folders in ../recording_ids.csv.

## Panel a · Trajectories

s3b-01-positions.csv contains the aligned GTSAM and OptiTrack positions for S3B-08-01. Team 1 comprises AGV105, AGV112, AGV100 and AGV103. Team 2 comprises AGV101, AGV114, AGV109 and AGV111. AGV103 and AGV101 visit the central viewpoint in succession.

## Panel b · Observations between teams

periods.csv gives the time in seconds from release. Each rendezvous starts at the first departure and ends at the second return. The third S3B rendezvous ends at the recording limit of 480 s before both visits finish.

cross_team.csv lists positional tag, heading and laser measurements between teams. pair_counts.csv and recurrence.csv count each pair in either direction once per recording using positional tags. We exclude pairs seen before the first departure. Both keyframe times must lie in the same interval, including its start and excluding its end. We count how many new pairs were observed again in the 120 s after the second robot returned. These times describe keyframes. They cannot establish when a message arrived or a map merged.

sensitivity.csv varies the time window, boundary and observation rules. Pair counts are clustered within recordings. The percentages describe these recordings.

## Panel c · Contribution of later visits

replays.csv gives 24 replay conditions from 21 distinct GTSAM fits. In S3A, removing the first rendezvous removes all visits. For each recording the fits share starting estimates and scoring keyframes. We keep both endpoints of robot tag factors within the eight-minute window and remove cross-team position and heading measurements only when both endpoints fall within a selected rendezvous. Other measurements and factors spanning a boundary remain fixed.

comparisons.csv reports shared ATE in centimetres at those keyframes. Table 4 uses the regular 10 Hz grid. For panel c, None corresponds to miss_all, Later only to miss_first and All visits to all. The bars show miss_all minus miss_first before rounding. The no_partial and miss_first_no_partial conditions exclude measurements from the unfinished third rendezvous. Comparing miss_all with miss_first_no_partial isolates the second rendezvous.
