# Mind the Gap · MTG-SLAM

**How accurately can a team of robots place its routes in one shared map?** This repository accompanies *Mind the Gap (MTG): A Multi-Robot Trajectory Graph Dataset for Indoor Collaborative SLAM*. The paper studies 25 indoor recordings, 194 robot trajectories and 25.2 robot-hours. Teams range from two to ten robots.

## Start here

Download the repository ZIP and extract it, or clone the repository. Open a terminal in the folder containing `mtg.py`. With Python 3.11, run

```sh
python3 mtg.py demo
```

```text
S1-08-01 | ADMM | 8 robots | 37,431 matched positions | shared ATE 6.03015 cm
```

This reproduces **6.03 cm in Table 4b** from the included ADMM estimates and OptiTrack positions. It works offline with standard Python. The score is the root mean square position error after fitting one rotation and translation to all eight trajectories. A separate fit per robot could hide errors in how the robots are placed relative to each other.

| I want to… | Start with | Access needed |
| --- | --- | --- |
| Browse the paper’s results | Open [docs/reviewer.html](docs/reviewer.html) locally in a browser | This checkout |
| Check Table 4 and Figures 11–19 | [Companion guide](companion/README.md) · [Table 4 scores](companion/benchmark_results.csv) · [All outcomes](companion/all_outcomes.csv) | This checkout |
| Find one recording | `python3 mtg.py show S1-08-01` or [all 25 recordings](catalogue/recordings.csv) | This checkout |
| Optimise the example graph | [Run the solver](#run-the-solver) | Python packages |
| Use the prepared data | [Find the right files](docs/data.md) | Authorised project store or local copy |
| Change a solver or a link condition | [Replay guide](docs/experiments.md) | Packages and selected results |

![Sensors produce the measurement graph. After optimisation the team shares one alignment to an independent optical reference. S6 changes delivery during replay.](docs/workflow.svg)

## Choose the experiment

| Scenario | Question | Physical recordings | Results figure |
| --- | --- | ---: | --- |
| [S1](companion/s1/README.md) · Encounters | Can later laps recover a missed encounter? | 3 | 11 |
| [S2](companion/s2/README.md) · Shared views | What connects robots on separate rows? | 3 | 12 |
| [S3](companion/s3/README.md) · Rendezvous | Does revisiting a shared viewpoint help? | 3 single + 3 repeated | 13 |
| [S4](companion/s4/README.md) · Fleet size | Which additional robots improve the map? | 7 | 14–16 |
| [S5](companion/s5/README.md) · Dynamic obstruction | What changes when a pedestrian crosses the scene? | 3 | 17 |
| [S6](companion/s6/README.md) · Communication | How do bandwidth, delay and loss affect a shared map? | Reuses S4 | 18 |
| [S7](companion/s7/README.md) · Coverage | Do further observations help after most of the room is mapped? | 3 | 19 |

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

* **Measurements** — [data layout and field definitions](docs/data.md), [calibration evidence](docs/calibration.md) and [session registry](publication/pipeline/robots.json).
* **Computation** — [benchmark pipeline](publication/pipeline/), [graph replay](publication/gtsam_replay.py) and [scoring](publication/score.py).
* **Verification** — [test suite](tests/), [store audit](scripts/audit_store.py) and [communication budgets](catalogue/caps.csv).
* **Robots** — [ROS 2 robot software](agv2_ws/src/) with the [lidar SDK](drivers/YDLidar-SDK/) and [base firmware](firmware/myagv_base/), [setup](scripts/setup_robot_ros2.sh) and [pre-run checks](scripts/diagnostics/) ([design](docs/ROBOT_DIAGNOSTIC_PIPELINE.md)), and the [robot assembly](hardware/robot_assembly/) behind the sensor positions.
* **Recording** — [session recorder, MoCap-feedback drivers and bag validator](scripts/logging/), [fleet sessions](scripts/scenarios/), [motion-capture bridge](scripts/mocap/), [network setup](scripts/network/) and [recorder settings](configs/).
* **Calibration and processing** — [calibration tools](scripts/calibration/) with the [IMU noise](docs/EXT_IMU_NOISE_CHARACTERISATION.md), [Kalibr](docs/EXT_IMU_KALIBR.md), [results](docs/EXT_IMU_CALIBRATION.md) and [sensitivity](docs/EXT_IMU_EXTRINSIC_SENSITIVITY.md) notes, and [results processing](scripts/data/).

This review snapshot includes derived example data. Access to the full recordings and prepared store is restricted. Original ROS 2 bags are archived separately. See [provenance and access](docs/experiments.md#provenance) before redistributing.
