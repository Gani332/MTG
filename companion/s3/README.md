# Figure 4 · Single and repeated rendezvous

All scores use the camera offsets in the release registry (publication/pipeline/robots.json) and the SLAM outputs in results/ on the data store.

The six S3 recordings use AGV109. The inputs are the results folders of these recordings on the data store. The optical reference uses a fitted floor plane. The camera calibration and marker offset checks in the companion guide do not independently verify the floor by survey. Use recording_id to look up the original bag folders in ../recording_ids.csv.

## Panel a · Trajectories

s3b-01-positions.csv contains the aligned GTSAM and OptiTrack positions for S3B-08-01. Team 1 comprises AGV105, AGV112, AGV100 and AGV103. Team 2 comprises AGV101, AGV114, AGV109 and AGV111. AGV103 and AGV101 visit the central viewpoint in succession.

## Panel b · Observations between teams

periods.csv gives the time in seconds from release. Each rendezvous starts at the first departure and ends at the second return. The third S3B rendezvous ends at the recording limit of 480 s before both visits finish.

cross_team.csv lists positional tag, heading and laser measurements between teams. pair_counts.csv and recurrence.csv count each pair in either direction once per recording using positional tags. We exclude pairs seen before the first departure. Both keyframe times must lie in the same interval, including its start and excluding its end. We count how many new pairs were observed again in the 120 s after the second robot returned. These times describe keyframes. They cannot establish when a message arrived or a map merged.

sensitivity.csv varies the time window, boundary and observation rules. Pair counts are clustered within recordings. The percentages describe these recordings.

## Panel c · Contribution of later visits

replays.csv gives 24 replay conditions from 21 distinct GTSAM fits. In S3A, removing the first rendezvous removes all visits. For each recording the fits share starting estimates and scoring keyframes. We keep both endpoints of robot tag factors within the eight-minute window and remove cross-team position and heading measurements only when both endpoints fall within a selected rendezvous. Other measurements and factors spanning a boundary remain fixed.

comparisons.csv reports shared ATE in centimetres at those keyframes. Table 3 uses the regular 10 Hz grid. For panel c, None corresponds to miss_all, Later only to miss_first and All visits to all. The bars show miss_all minus miss_first before rounding. The no_partial and miss_first_no_partial conditions exclude measurements from the unfinished third rendezvous. Comparing miss_all with miss_first_no_partial isolates the second rendezvous.

## Tag-face check (Section 2.3, diagnostic)

Each robot shows the same AprilTag identifier on all four faces of its box, so a heading measurement between robots is known only up to a multiple of 90°. The pipeline picks the face from the initial estimate. In three of the six S3 recordings this assigned many heading measurements to the wrong face, which explains their higher shared ATE in Table 3.

face_check.py repeats each graph with OptiTrack used only to pick the closest face for every heading measurement, and changes nothing else. This is a diagnostic. No reported result uses it.

face_check.csv counts the heading measurements and the faces the check changed in each recording. S3A-08-03, S3B-08-02 and S3B-08-03 have 249–441 changes, against 9–47 in the other three. For the four recordings we re-solved, it gives shared ATE in centimetres before and after the correction. These are scored at every graph keyframe, so they differ slightly from the 10 Hz values in Table 3. With the correct faces the three affected recordings give 4.96–5.46 cm.

face_corrected_comparisons.csv repeats comparisons.csv on the face-corrected graphs, with the same columns, conditions and keyframes. With correct faces, later visits reduce shared ATE in S3B by 0.18, 0.52 and 0.34 cm (later_benefit), and retaining every visit gives the lowest error in all three recordings.
