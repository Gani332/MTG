# Historical notes for the 16 December snapshot

These notes describe the earlier scores and figure numbering. The original directory is preserved in commit 156ed9f. For the current release see the [companion](../../README.md).

# S2 | Shared observations on separate routes

Use recording_ids.csv for the robots and bags. Each row contains four robots from slots S01–S05 or S06–S10. The manifested assignments, in order of occupied slot, are 101, 105, 106, 114 and 100, 112, 103, 111. Figure 12a uses recording S2-08-03. The other panel uses all three.

## Alignment comparison

alignment.csv gives centimetres at the matched 10 Hz benchmark samples. For each robot, use the nearest trajectory and OptiTrack samples within 250 ms, the camera offset in the archive and the supplied exclusions. The code checks that all four solvers are evaluated at the same instants. The pooled errors use either eight planar fits, two row fits or one team fit. The results in Figure 12b are the last two fits. Changing the alignment does not rerun the solver. s2-03-paths.csv contains the aligned estimates and reference positions in metres for the plotted ADMM and MESA paths. The display rotates all paths together. The positions in the tables remain in the original floor axes.

The counts use positional robot-tag factors whose two timestamps fall within the scoring window. We count an unordered pair once even if both robots observed one another. A recorded tag factor indicates a direct measurement. These counts cannot quantify how much static scene the depth cameras saw in common. The final results archive did not contain the depth frames needed for that analysis.

## Controlled GTSAM replay

interval_scores.csv compares two fits in the eight-minute motion window. The all condition includes observations of tags on robots. The within_rows condition drops position and heading measurements of tags on robots in the opposite row. Laser matches, including six, five and nine across rows, remain in the three graphs along with odometry, fixed landmarks, initial values and priors. Each comparison uses the same eligible camera keyframes for both fits. These keyframe scores differ from the 10 Hz benchmark in Table 4. The columns positions and headings count the retained measurements of each kind. In links.csv, pairs and largest_group use only the retained positional tag observations. They do not describe connectivity through laser matches or fixed landmarks. This test measures sensitivity to the retained measurements in one solver and cannot explain why two other solvers differ.
