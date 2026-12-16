# MTG-SLAM

**Multi-robot Trajectory Graphs** provides tools for studying how robots combine local trajectories into one map. The catalogue covers 25 indoor recordings with two to ten robots, 194 robot trajectories and 25.2 robot-hours. S6 replays the ten-robot S4 measurements under different communication conditions.

## Reproduce a result in under a minute

Use Python 3.11. The first three commands need only the standard library. They work offline from this checkout.

```sh
python3 mtg.py demo
python3 mtg.py list
python3 mtg.py show S5-08-01
```

Expected output from the demo

```text
S1-08-01 | ADMM | 8 robots | 37,431 matched positions | shared ATE 6.03015 cm
```

The demo reads real, time-matched ADMM and OptiTrack positions. It fits one rotation and translation to the entire team and computes the root mean square position error, known as absolute trajectory error (ATE). A separate fit for each robot would conceal errors in their relative placement.

## Optimise the included graph

The second example starts from the original initial poses and measurements. It solves the S1 graph with GTSAM, checks the derivatives of the tag factors and verifies the final objective. No access to the full dataset is needed.

```sh
python3.11 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python mtg.py example
make test
```

The graph has 2,569 variables and 5,005 measurement factors, excluding weak priors. The reference objective falls from 66,589.28 to 3,198.11. This is a solver objective. Use the trajectory demo for an error in centimetres.

## Work with another recording

The prepared data are held in a restricted UCL project store. Use a mounted copy or an extracted results directory. Set MTG_RESULTS to the directory containing S1, S2, S3 and the other scenario folders. Use new output names on each run.

```sh
export MTG_RESULTS=/cs/research/intelsys/MRSLAM/results
python mtg.py rescore S1-08-01 admm --out work/s1-score
python mtg.py solve S1-08-01 gtsam --out work/s1-solution.json
python mtg.py solve S4-10-01 gbp --profile C3 --out work/s4-delay.json
```

* **rescore** starts from archived trajectories and reference poses. It checks that all robots share a frame, associates times and writes diagnostics and a trajectory overlay. Always read the archived convergence status alongside the score.
* **solve** reads the common graph from fleet/admm/graph.json. Choose gtsam, gbp, admm or mesa. The output contains graph variables and solver diagnostics. A graph solution and a sampled trajectory have different time bases.
* **--profile** applies a batch communication condition to a distributed solver on a ten-robot S4 recording. The online experiments have their own causal replay in publication/pipeline/fleet/online.py. See [the experiment guide](docs/experiments.md).

## Find the supporting material

| Path | Contents |
| --- | --- |
| [Recording catalogue](catalogue/recordings.csv) | Paper ID, original bag folder, roster, reference support and method outcomes |
| [Communication results](catalogue/communication.csv) | All 75 archived replays, including failures |
| [Calibration checks](docs/calibration.md) | Profile matching, rigid-body changes and trajectory sensitivity |
| [Benchmark pipeline](publication/pipeline/) | Input preparation, individual methods, distributed estimation and scoring |
| [Calibration registry](publication/pipeline/robots.json) | Session-specific geometry and paths into agv2_ws |
| [Tests](tests/) | Scoring, algorithms, calibration and communication checks |

The data examples contain derived measurements only. The raw bags, full camera streams, OptiTrack project files and native SLAM installations remain separate. The offline examples have been checked on macOS with Python 3.11. Native ROS 2 and vision adapters require their own runtimes.
