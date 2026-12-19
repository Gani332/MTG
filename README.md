# Mind the Gap · MTG Dataset

**How accurately can a team of robots place its routes in one shared map?** This repository accompanies *Mind the Gap (MTG): A Multi-Robot Trajectory Graph Dataset for Indoor Collaborative SLAM*. The paper studies 25 indoor recordings, 194 robot trajectories and 25.2 robot-hours. Teams range from two to ten robots.

## Start here

Download the repository ZIP and extract it, or clone the repository. Open a terminal in the folder containing `mtg.py`. With Python 3.11, run

```sh
python3 mtg.py demo
```

```text
S1-08-01 | ADMM | 8 robots | 37,431 matched positions | shared ATE 6.08662 cm
```

This reproduces **6.09 cm in Table 3b** from the included ADMM estimates and OptiTrack positions. It works offline with standard Python. The score is the root mean square position error after fitting one rotation and translation to all eight trajectories. A separate fit per robot could hide errors in how the robots are placed relative to each other.

| I want to… | Start with | Access needed |
| --- | --- | --- |
| Browse the paper’s results | Open [docs/reviewer.html](docs/reviewer.html) locally in a browser | This checkout |
| Check Table 3 and Figures 2–10 | [Companion guide](companion/README.md) · [Table 3 scores](companion/benchmark_results.csv) · [All outcomes](companion/all_outcomes.csv) | This checkout |
| Find one recording | `python3 mtg.py show S1-08-01` or [all 25 recordings](catalogue/recordings.csv) | This checkout |
| Optimise the example graph | [Run the solver](#run-the-solver) | Python packages |
| Use the recordings | [Find the right files](docs/data.md) | [Data store](https://genomicsdata.cs.ucl.ac.uk/MRSLAM/) |
| Change a solver or a link condition | [Replay guide](docs/experiments.md) | Packages and selected results |

![Sensors produce the measurement graph. After optimisation the team shares one alignment to an independent optical reference. S6 changes delivery during replay.](docs/workflow.svg)

## Choose the experiment

| Scenario | Question | Physical recordings | Results figure |
| --- | --- | ---: | --- |
| [S1](companion/s1/README.md) · Encounters | Can later laps recover a missed encounter? | 3 | 2 |
| [S2](companion/s2/README.md) · Shared views | What connects robots on separate rows? | 3 | 3 |
| [S3](companion/s3/README.md) · Rendezvous | Does revisiting a shared viewpoint help? | 3 single + 3 repeated | 4 |
| [S4](companion/s4/README.md) · Fleet size | Which additional robots improve the map? | 7 | 5–7 |
| [S5](companion/s5/README.md) · Dynamic obstruction | What changes when a pedestrian crosses the scene? | 3 | 8 |
| [S6](companion/s6/README.md) · Communication | How do bandwidth, delay and loss affect a shared map? | Reuses S4 | 9 |
| [S7](companion/s7/README.md) · Coverage | Do further observations help after most of the room is mapped? | 3 | 10 |

Each row of [recordings.csv](catalogue/recordings.csv) corresponds to one physical run. [communication.csv](catalogue/communication.csv) contains 75 replays of the three ten-robot S4 recordings. Keep solver status with each error. **NC** means the team remained disconnected, **D** indicates divergence and **†** marks a numerical estimate that reached the iteration limit.

## Run the solver

Use a fresh environment with Python 3.11 on macOS or Linux. The first install needs internet access.

```sh
python3.11 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python mtg.py example
```

GTSAM starts from the included S1 graph, checks tag derivatives and verifies the final objective. Expect 2,569 variables and 5,005 factors excluding weak priors. The objective falls from 66,589.28 to 3,198.11. This quantity is a solver cost. The demo reports position error in centimetres.

Run `make verify` to also check dependencies and tests. [Optional data tests](docs/experiments.md) require selected files from the store. Native ROS 2 and visual SLAM programs have separate runtimes. The robot software targets Ubuntu 22.04 on a Raspberry Pi with ROS 2 Humble; `scripts/setup_robot_ros2.sh` installs its dependencies.

## Trace a result

* **Measurements** — [data layout and field definitions](docs/data.md), [calibration](calibration/README.md) and [session registry](publication/pipeline/robots.json).
* **Computation** — [benchmark pipeline](publication/pipeline/), [graph replay](publication/gtsam_replay.py) and [scoring](publication/score.py).
* **Verification** — [test suite](tests/), [store audit](scripts/audit_store.py) and [communication budgets](catalogue/caps.csv).
* **Robots** — [ROS 2 robot software](agv2_ws/src/) with the [lidar SDK](drivers/YDLidar-SDK/) and [base firmware](firmware/myagv_base/), [setup](scripts/setup_robot_ros2.sh) and [pre-run checks](scripts/diagnostics/) ([design](docs/ROBOT_DIAGNOSTIC_PIPELINE.md)), and the [robot assembly](hardware/robot_assembly/) behind the sensor positions.
* **Recording** — [session recorder, MoCap-feedback drivers and bag validator](scripts/logging/), [fleet sessions](scripts/scenarios/), [motion-capture bridge](scripts/mocap/), [network setup](scripts/network/) and [recorder settings](configs/).
* **Calibration and processing** — [calibration](calibration/README.md) (results and evidence for every sensor and the MoCap reference), [calibration tools](scripts/calibration/) and [results processing](scripts/data/).

## Get the data

The recordings are on the data store at <https://genomicsdata.cs.ucl.ac.uk/MRSLAM/>; start with `ABOUT_THE_DATA.html` there. It holds the original ROS 2 bags for all 25 recordings (`raw_data/`), prepared sensor inputs for six of them (`cleaned_data/`), every benchmark result (`results/`) and the calibration files (`calibration/`). This repository contains only small derived examples. [docs/data.md](docs/data.md) explains the layout and [provenance](docs/experiments.md#provenance) records which code and registry produced each result.

## Licence

The code in this repository is released under the [MIT License](LICENSE). Third-party components keep their own licences, for example the [YDLidar SDK](drivers/YDLidar-SDK/LICENSE.txt). The licence covers this repository only, not the recordings on the data store.
