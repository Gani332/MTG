# Replaying the experiments

The recording catalogue distinguishes physical recordings from alternative ways of processing their measurements. A blank team score can indicate a disconnected team or a missing or divergent solution. Keep the method status and group sizes with each score. A numerical result from a solver that reached its iteration limit is not evidence of convergence.

## Reproduce or recompute

Start in the repository root with the [Python environment](../README.md#run-the-solver) active. These commands read a mounted or extracted results tree. Change the first line for a local copy. Write new outputs outside that tree.

```sh
export MTG_RESULTS=/cs/research/intelsys/MRSLAM/results
python mtg.py rescore S1-08-01 admm --out work/s1-score
python mtg.py solve S1-08-01 gtsam --out work/s1-solution.json
```

* **rescore** reads the archived reference and trajectories for ADMM, GBP or MESA. The S1 example gives 0.06087 m (6.09 cm) for 37,431 matched positions. It also reports the archived stopping status. Numerical estimates that hit the iteration limit remain flagged.
* **solve** reads fleet/admm/graph.json and writes a new solution for GTSAM, ADMM, GBP or MESA. Graph keyframes and the evaluation grid use different timestamps. The solver objective has different units from trajectory error.

For a full **batch** replay with capped payload and 100 ms delay, run the following only if you have time for a long computation. To inspect the reported scores directly open [replays.csv](../catalogue/replays.csv).

```sh
python mtg.py solve S4-10-01 gbp --profile C3 --out work/s4-delay.json
```

Figure 9 uses **incremental** GBP. The batch command above exercises a different mode. See [online.py](../publication/pipeline/fleet/online.py) and the stored online/gbp_C3 run for the incremental experiment.

## Data checks

Use an authorised mount of the project store. The audit checks the original robots_prepare_96d5456.json against the preparation manifests and verifies the separate evaluation registry robots.json. It checks the raw bags and results for all 25 recordings. For the six prepared examples, it also checks the evaluation start, rosters and verification reports. Add `--images` only when a full read of all RGB-D archives is appropriate.

```sh
STORE=/cs/research/intelsys/MRSLAM
python scripts/audit_store.py "$STORE"
```

## Communication experiments

C0 uses unrestricted delivery. C1 caps payloads by method and recording. C2 adds both delay and loss, C3 adds delay alone and C4 adds loss alone to C1. The limits in catalogue/caps.csv are bytes per directed link per 100 ms. The catalogue separates batch replays from online estimation. Both use a fixed seed of zero.

The optional causality tests require the prepared inputs of S4-10-01 from the earlier export or a local preparation of that recording. The store now includes prepared S4 inputs only for S4-10-03. Set PREPARED_RUN to the S4-10-01 directory containing inputs/ and link the corresponding RTAB-Map visual odometry. These tests use the first part of the recording for AGV103, AGV109 and AGV112. They verify deterministic replay, invariance to future input and delayed delivery. The tests skip automatically without the environment variable.

```sh
STORE=/cs/research/intelsys/MRSLAM
RUN=S4/N10/2026-12-08_10robots_run1
mkdir -p work/online
ln -s "${PREPARED_RUN:?Set PREPARED_RUN to your prepared S4-10-01 directory}/inputs" work/online/inputs
ln -s "$STORE/results/$RUN/per_robot/rtabmap_vo" work/online/rtabmap_vo
ORKAR_ONLINE_TEST_DATA="$PWD/work/online" make test
```

## Provenance

The team pipeline and tests were taken from the ros2-migration branch of osayed11/Distributed-SLAM-AGV-Code at commit 3968af706d6039d008f951abdfaa0d1f84576225. The archived data were prepared separately. The evaluation registry used for this revision has SHA-256 e4bb505fccc2dc0410afd5b816a72724b3a6f1def03116b28cabd3a1eb907945. See the [offset sources](../calibration/README.md) before scoring a different session. Older package names and robot topic identifiers are retained where they are part of the recording format. The original registry also includes robots outside this study. Use the roster in the recording catalogue.

The MTG entry point adds frozen graph replay, a worked score and checks for this release. The causality tests use a sender involved in an observed merge for the positive control. A delayed message from a robot outside that merge may have no measurable effect. Session fit metadata uses relative paths. The original GBP source and edit history are documented under publication/pipeline/vendor/gbp_slam. Access to this research checkout does not grant redistribution rights.
