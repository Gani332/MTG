# MTG results · 18 December 2026

Start with [the 25 recordings](benchmark_results.csv). Use the recording ID to follow a result across the companion. The first two digits after the scenario denote the team size. The last two retain the acquisition number.

| Question | Files | How to read them |
|---|---|---|
| How accurately were routes and maps estimated? | [Paper results](paper_results.csv), [map metrics](map_metrics.csv), [repeatability](map_repeatability.csv) | Individual trajectory errors in Table 3a are medians across robots. Table 3b aligns the whole team. Tables 4 and 5 give F1 in percent at 10 cm. The detailed map file uses fractions. |
| Which estimates contributed? | [All 2,875 outcomes](all_outcomes.csv), [individual scores](individual_summary.csv), [matched ORB estimates](matched_orb.csv), [shared alignments](shared_alignment.csv) | ATE uses metres in the full export and centimetres in the summaries. Compare ORB configurations at common supported 10 Hz samples within each robot. Refit each trajectory separately, then take medians across robots and recordings. |
| Did the reference change the result? | [Sensitivity](reference_comparison.csv), [offset provenance](../calibration/README.md) | Compare the prior evaluation in commit 156ed9f with the 18 December registry on the same estimates. The 106 solutions include 19 extra MESA Gauss–Newton results used only for sensitivity. |
| What changes with team size? | [Selected streams](s4/README.md), [360-second scores](s4_360s.csv), [physical teams](s4/physical.csv) | The first six minutes support matched physical comparisons. Use the full ten-robot recordings for Table 3. |
| What changes with communication? | [Replay guide](s6/README.md), [75 results](s6/replays.csv), [Figure 9](s6/figure9.csv) | S6 replays S4. Inspect group size and solver status alongside the score. |

A dagger marks a returned estimate at the iteration limit. D indicates divergence and NC denotes a disconnected team. The solver logs can establish divergence even when a process returned successfully. The raw export status and the assessment are separate fields. Individual map scores report how many trajectories contributed.

## Reproduction

From the repository root, run the following commands. The second requires NumPy.

    python3 mtg.py demo
    python3 scripts/check_release.py

The demo fits a single rigid transformation to the eight robots in S1-08-01. The checks independently refit the original six trajectories at identical supported keyframes in 18 S4 selections. They also verify the score tables, map metrics, sensitivity comparisons and replay statuses. They do not rerun perception from the raw recordings.

[Earlier working files](historical-16-dec/README.md) are retained separately. Their scores predate the reference revision. Use the dated tables above for the current manuscript. The current companion does not reproduce every exploratory trace in the figures.

## Source exports

The source hashes refer to the files in the UCL store before filtering to the paper roster. The reference changes affect evaluation only. The physical sensor offsets used to construct the graphs are unchanged.
    bae7b669f21fa8e6e4c291e61ac25948b3d1f7105c2b2081e556bdc7389b248e  results/all_results.csv
    1af300d1755371588baa770a8aac6bb1c3466ca9c734061ab4fa96f124380f16  results/maps_results.csv
    d657d3a534fe4b0b71bc6b43bfd9c2596d61fc69cb468888d1762dbd89063d5c  results/S6/s6_results.csv
    e4bb505fccc2dc0410afd5b816a72724b3a6f1def03116b28cabd3a1eb907945  calibration/robots.json
