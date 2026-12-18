# Historical notes for the 16 December snapshot

These notes describe the earlier scores and figure numbering. The original directory is preserved in commit 156ed9f. For the current release see the [companion](../../README.md).

# S1 | Repeated encounters at two crossings

The 16 December evaluation revision described in the parent guide applies to recordings 2 and 3 only. The archived SLAM inputs are unchanged.

## Figure 11a

S1-08-01, S1-08-02 and S1-08-03 correspond to a03e9824d9f4, c449c0ebd902 and d730129a6cdf. All inputs are from results_final_20261213.zip (SHA-256 31e8b84721fd0be950728baf598180404103adcf1aa646eef2236acb5bc62824) and the matching local acquisition manifests. The optical reference uses a fitted floor plane. The camera calibration and marker offset checks in the companion guide do not independently verify the floor by survey. For the first recording, matched_positions.csv includes the original ADMM output and optical reference after one team alignment in the plane, using the camera lever arm, a 10 Hz grid and 250 ms tolerance. The 37,431 positions in the benchmark interval reproduce 6.03015 cm. The plot shows all 37,359 matched samples from motion release to 480 s, with breaks across missing grid points, no smoothing and a common 180 degree display rotation. The two insets enlarge the same data. The black dashes trace the measured reference. See provenance.json for input hashes and the transform.

## Figure 11b

The time origin is the motion release. Lap boundaries come from complete revolutions of the measured marker about its surveyed centre, using truth_raw.csv and 10 Hz grid points supported by a bracketing interval of at most 250 ms. A team lap ends when the last robot completes that lap. A crossing visit counts OptiTrack samples within 25 cm of the nominal intersection, grouping samples separated by at most three seconds. The two visits columns in laps.csv count visits to the two crossings. All eight robots completed four revolutions and part of a fifth in every recording.

For the curve, count unordered pairs with at least one positional robot AprilTag factor between circles, with both endpoint times inside the eight minutes. Use the later endpoint as the time of each factor. Events are retrospective. The graph alone does not give the time when a system recognised a match, transmitted data or merged maps. The count includes the full route, with no requirement that an observation occur at the crossing. Connectivity uses just these positional factors, with one vertex per robot. In connectivity.csv, through_lap 5 denotes the final partial lap. Rows starting at the end of lap 1 omit earlier factors. For sensitivity checks only, the extra rows apply a 10 or 20 cm limit on the residual between the relative tag observation and the reference displacement at its two poses. Exclude unscorable positions from these filtered counts. The main results use all retained measurements with no residual filter.

## Figure 11c

Three offline GTSAM Levenberg–Marquardt fits per recording start from identical initial values and retain all poses, gauge, priors, odometry, static landmark and laser factors. The only differences are position and heading factors from tags mounted on robots. Keep both endpoint timestamps within the motion interval and, for the delayed condition, at or beyond the end of lap one. The third condition removes all robot-tag factors. Score the same optically supported camera keyframes from the motion interval with one rotation and translation per team per fit. Optical measurements define timing and evaluation only. These errors differ from Table 4, which scores the original full graph trajectories on a regular grid. These controlled changes assess sensitivity to the availability of recorded measurements. They do not simulate online failure recovery, rerun detection or determine whether robot tags alone establish a correct map.
