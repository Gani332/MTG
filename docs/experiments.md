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

## Rebuild a map

Maps need the prepared inputs, so use one of the six recordings with cleaned_data. Run from the `publication` folder of this repository; the map code reads the LiDAR calibration from `calibration/` beside it. Point the first argument at the folder that holds the method: `fleet` for the team solvers and `per_robot` for the single-robot methods.

```sh
STORE=/cs/research/intelsys/MRSLAM
RUN=S5/2026-12-10_8robots_run2
cd publication
python -m pipeline.maps "$STORE/results/$RUN/fleet" --methods gtsam --kinds 2d \
  --inputs "$STORE/cleaned_data/$RUN/inputs" --truth "$STORE/results/$RUN/truth" --out ../work/s5-maps
```

This takes under a minute and reproduces the store's 2D GTSAM map for S5-08-02 (f1_10cm 0.9072 in results/maps_results.csv). For a 3D map, copy the recording's inputs folder, extract each robot's rgbd.tar in place so that `inputs/<robot>/rgbd/` exists, pass that copy as `--inputs` and use `--kinds 3d`. 3D maps take much longer than 2D maps and need several gigabytes of memory, so build one method at a time.

## Data checks

Run the audit on a mount or a full local copy of the store. It checks every recording's raw folders and results, and the manifests, preparation registry hash, evaluation start, verification reports and input files of the six prepared recordings. Add `--images` only when a full read of every raw recording and RGB-D archive (about 1 TB) is appropriate.

```sh
STORE=/cs/research/intelsys/MRSLAM
python scripts/audit_store.py "$STORE"
```

## Communication experiments

C0 uses unrestricted delivery. C1 caps payloads by method and recording. C2 adds both delay and loss, C3 adds delay alone and C4 adds loss alone to C1. The limits in catalogue/caps.csv are bytes per directed link per 100 ms. The catalogue separates batch replays from online estimation. Both use a fixed seed of zero.

For the optional recorded-data causality tests, link the inputs of the third ten-robot recording (S4-10-03), whose prepared inputs are on the store, and the corresponding RTAB-Map visual odometry. These tests use the first part of the recording for AGV103, AGV109 and AGV112. They verify deterministic replay, invariance to future input and delayed delivery. The tests skip automatically without the environment variable.

```sh
STORE=/cs/research/intelsys/MRSLAM
RUN=S4/N10/2026-12-08_10robots_run3
mkdir -p work/online
ln -s "$STORE/cleaned_data/$RUN/inputs" work/online/inputs
ln -s "$STORE/results/$RUN/per_robot/rtabmap_vo" work/online/rtabmap_vo
ORKAR_ONLINE_TEST_DATA="$PWD/work/online" make test
```

## Provenance

The team pipeline and tests come from the ros2-migration branch of osayed11/Distributed-SLAM-AGV-Code. The prepared inputs record the SHA-256 of the registry used to prepare them in each prep_manifest.json, and a copy of that registry is on the store (calibration/robots_prepare_96d5456.json). Scoring uses the final registry in this repository, which adds the per-layout camera offsets described in the [calibration guide](../calibration/README.md); its SHA-256 is 5e2f2d2cd21478730fbef7f3a49be0f005bff56a91975c6f476cfce9ea7aa552. Older package names and robot topic identifiers are retained where they are part of the recording format.

The MTG Dataset entry point adds frozen graph replay, a worked score and checks for this release. The causality tests use a sender involved in an observed merge for the positive control. A delayed message from a robot outside that merge may have no measurable effect. Session fit metadata uses relative paths. The original GBP source and edit history are documented under publication/pipeline/vendor/gbp_slam.
