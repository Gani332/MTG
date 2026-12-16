# Replaying the experiments

The recording catalogue distinguishes physical recordings from alternative ways of processing their measurements. A blank team score can indicate a disconnected team or a missing or divergent solution. Keep the method status and group sizes with each score. A numerical result from a solver that reached its iteration limit is not evidence of convergence.

## Data checks

Use an authorised mount of the project store. The audit reads the manifests, calibration registry hash, evaluation start, verification reports, rosters, expected files and selected graph outputs. Add `--images` only when a full read of all RGB-D archives is appropriate.

```sh
STORE=/cs/research/intelsys/MRSLAM
python scripts/audit_store.py "$STORE"
```

## Communication experiments

C0 uses unrestricted delivery. C1 caps payloads by method and recording. C2 adds both delay and loss, C3 adds delay alone and C4 adds loss alone to C1. The limits in catalogue/caps.csv are bytes per directed link per 100 ms. The catalogue separates batch replays from online estimation. Both use a fixed seed of zero.

For the optional recorded-data causality tests, link the inputs of the first ten-robot recording and the corresponding RTAB-Map visual odometry. These tests use the first part of the recording for AGV103, AGV109 and AGV112. They verify deterministic replay, invariance to future input and delayed delivery. The tests skip automatically without the environment variable.

```sh
STORE=/cs/research/intelsys/MRSLAM
RUN=S4/N10/2026-12-08_10robots_run1
mkdir -p work/online
ln -s "$STORE/cleaned_data/$RUN/inputs" work/online/inputs
ln -s "$STORE/results/$RUN/per_robot/rtabmap_vo" work/online/rtabmap_vo
ORKAR_ONLINE_TEST_DATA="$PWD/work/online" make test
```

## Provenance

The team pipeline and tests were taken from the ros2-migration branch of osayed11/Distributed-SLAM-AGV-Code at commit 3968af706d6039d008f951abdfaa0d1f84576225. The archived data were prepared separately. The registry SHA-256 is 731b1352c7a16376cda5e606a64701d0310162c053d1f4f4781fa23d59971858. Older package names and robot topic identifiers are retained where they are part of the recording format. The original registry also includes robots outside this study. Use the roster in the recording catalogue.

The MTG-SLAM entry point adds frozen graph replay, a worked score and checks for this release. The causality tests use a sender involved in an observed merge for the positive control. A delayed message from a robot outside that merge may have no measurable effect. Session fit metadata uses relative paths. The original GBP source and edit history are documented under publication/pipeline/vendor/gbp_slam. Access to this research checkout does not grant redistribution rights.
