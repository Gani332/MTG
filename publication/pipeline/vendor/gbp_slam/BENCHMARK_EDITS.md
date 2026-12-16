# GBP SLAM — benchmark copy

Copied from the team's `SLAM/` repository (see `SOURCE.txt`: HEAD `d269b2f` plus the uncommitted 2026-06-01
working-tree changes). `SOURCE_SHA256SUMS` holds the checksums of the files exactly as copied; every change below
is marked in the code with `BENCHMARK EDIT <letter>`. The upstream repository is not modified.

## Rule
The algorithm runs only on robot sensor data. **MoCap / ground truth is never an input.** Evaluation against MoCap
happens only in `publication/pipeline/evaluate.py`.

## Audit (2026-12-01)

Clean — kept unchanged:
- AprilTag 90° face ambiguity (`resolve_yaw.py`): resolved from detections and each robot's own odometry only.
- Monocular ORB-SLAM scaling to wheel-odometry distance (`scale_orb_trajectory`): sensor fusion.
- Room landmark tags (`slam.landmark_tags`): positions averaged from the robots' own sightings, no survey. Note: they
  are then held as anchors in GBP; state this when reporting.

Removed or replaced:

| Edit | Upstream behaviour | Why it is not allowed | Benchmark behaviour |
|---|---|---|---|
| A | When a tag alignment failed a plausibility check, translated the float robot so its trajectory centre coincided with the anchor's ("concentric circles share one center") | Injects the S1 layout, which the robots never measured; wrong for every other scenario | Implausible alignment is rejected; the robot is left unaligned and reported |
| B | Discarded tag sightings beyond 1.3 × (sum of the two robots' orbit radii) | S1 concentric-orbit prior (added because fixed lab tags once shared IDs with robot tags); on S4 it discards almost every real sighting | Generic sensor-range gate `slam.tag_constraints.max_range_m` (default 4.0 m) |
| C | Plot function loaded `mocap.txt` to overlay aligned ground truth | The algorithm must not open ground truth, even for plots | Overlay removed |
| D | Plausibility cap on the alignment: centre offset ≤ r_anchor + r_float + 1.5 m | Same orbit assumption; rejects correct alignments of robots in opposite corners (S4) | Arena-scale bound `slam.tag_constraints.max_alignment_centre_m` (default 12 m) |

Retained heuristics that must be described in the paper (they use only measurements, but the method is more than
"GBP"): spanning-tree Procrustes initialisation of the joint graph from tag sightings, RBA whole-robot bulk shifts
with a 1.5 m skip rule, residual re-filtering, landmark re-estimation passes, per-robot GBP disabled
(`gbp_iterations: 0`, joint GBP only).

Parameters: upstream values were tuned against results on the old sequences (commits "best setup so far",
"chi2 around 90"). For the benchmark, tune once on a pilot (the S4 rehearsal `3dfca8cf339d`), freeze, then run the
final data unchanged.
