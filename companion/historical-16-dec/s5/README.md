# Historical notes for the 16 December snapshot

These notes describe the earlier scores and figure numbering. The original directory is preserved in commit 156ed9f. For the current release see the [companion](../../README.md).

# S5 · Dynamic obstruction

The 16 December evaluation revision described in the parent guide applies to all three S5 recordings. The archived SLAM inputs are unchanged.

Figure 17 uses the second pedestrian recording, S5-08-02, bag f4b44f024b2f. S2 and S5 used the same roster and route assignments on different dates. Acquisition numbers indicate the order within each scenario. The trials are independent.

## Camera sequence

Panel a shows upright images from AGV106 at processed frame indices 1252, 1261 and 1272. The corrected host timestamps in nanoseconds are 1796907421755247616, 1796907422689389312 and 1796907423756979456. Elapsed times use the motion release at 1796907310.888872 seconds. The AprilTag detector identified AGV105 at both endpoints and in none of the 19 intervening frames. The sequence illustrates an obstruction within a row across the aisle. It does not measure the frequency of obstructions or explain the error between rows.

detections.csv summarises frames with robot tag detections during the 480 seconds after release, before graph filtering. The edges files list graph measurements with both keyframes in the evaluation window. Filter on kind equal to sighting for positional tag measurements. Cross-row totals were 42, 34 and 28 for S2 and 58, 18 and 39 for S5. The first row contains AGV101, AGV105, AGV106 and AGV114. AGV100, AGV112, AGV103 and AGV111 form the other row. The walking aisle separates AGV101, AGV105, AGV100 and AGV112 from the other four robots. A detection may contribute to a nearby keyframe at a different timestamp.

## Alignment and replay

Panel b uses the two position tables. Coordinates are in metres before the common display rotation. Lowercase x and y are the raw estimates, uppercase X and Y the team-aligned estimates, and gx and gy the optical reference. Time t is in seconds relative to the evaluation window. Each solution has 37,925 supported positions. alignments.csv gives pooled root mean square position errors in centimetres after fitting each robot, each row, each side of the aisle or the entire team. The angle column gives the absolute difference between the rotations of the two row fits in degrees.

Panel c uses replay_scores.csv. We increased the ADMM cap from 500 to 1,500 with the same measurements, initial conditions and stopping criteria. The 14 December archived ADMM graph has SHA-256 40e120e45723ef275ab6316cc71e686f8a1cfdc8703cb59fd47b0816ac4ee0a0. The solver reproduced the original poses at 500 iterations to within 2e-14 in their native coordinates. Both residuals first fell below 1e-4 at iteration 775. extended.json gives the stopping statistics. Reconstructing all eight trajectories from the recorded visual odometry and rescoring verified a shared ATE of 11.7399 cm. Table 4b retains the original 500-iteration result.
