# Camera (visual-odometry front-end) heading calibration

Each file gives one fixed heading per robot: the direction of the RTAB-Map visual odometry's planar forward axis (the
D455's optical axis on the floor) relative to the robot's MoCap forward direction, + to the left. Fitted against MoCap,
so like the lidar calibration there is **one file per MoCap session** (`sessions.json`; same sessions and intervals as
`../lidar/sessions.json`). Produced by `scripts/calibration/camera_yaw_mocap_calib.py`.

## Why it exists

The fleet back ends (GBP, ADMM, MESA) express lidar scan matches in the front end's planar frame. The lidar heading
they need is `lidar heading (../lidar) - this heading`. Both are measured against the same MoCap forward direction,
so the truth heading convention, which can differ between sessions, cancels.

## Sessions

**7 Dec 2026**, `camera_yaw_mocap_session_20261207.json`: S1 runs 1 and 2, S3B, S4 with 10 robots (S4 10-robot
registry, as the lidar file). Only S1 run 1 (S1-08-01) is among the 25 dataset recordings; the other 7 Dec dataset
recordings (S2-08-01 to S2-08-03 and S4-08-01) fall inside this session and use these values.

| Robot | Heading | Pairs | Largest change when one run is left out |
|---|---|---|---|
| agv100 | +0.43° | 209 | 0.96° |
| agv101 | -1.00° | 150 | 0.65° |
| agv103 | +0.67° | 154 | 1.23° |
| agv105 | +1.12° | 101 | 0.17° |
| agv106 | +0.01° | 158 | 0.66° |
| agv109 | +1.17° | 52 | one recording only |
| agv110 | -1.00° | 55 | one recording only |
| agv111 | -2.10° | 156 | 1.07° |
| agv112 | +0.10° | 150 | 0.40° |
| agv114 | -0.57° | 170 | 0.72° |

**8 Dec 2026**, `camera_yaw_mocap_session_20261208.json`: six recordings, S4 with 10 robots runs 1–3 and S7 runs 1–3 (`rtabmap_vo` front end, plate-convention truth from `truth_build.py`). agv103's 8 Dec truths were corrected by +179.5° before this fit (its Motive asset was re-made for 8 Dec), so this file is valid only against those corrected truths.

| Robot | Heading | Pairs | Largest change when one run is left out |
|---|---|---|---|
| agv100 | -1.25° | 364 | 0.33° |
| agv101 | -0.22° | 329 | 0.08° |
| agv103 | +0.64° | 309 | 0.31° |
| agv105 | +1.24° | 316 | 0.49° |
| agv106 | +0.45° | 342 | 0.30° |
| agv109 | +2.29° | 147 | 0.88° |
| agv110 | -1.54° | 187 | 0.29° |
| agv111 | -0.57° | 383 | 0.20° |
| agv112 | -0.59° | 301 | 0.12° |
| agv114 | -0.34° | 325 | 0.34° |

Against 7 Dec, the cameras moved −1.68° to +1.53° (agv103 compared after its truth correction).

**10 Dec 2026**, `camera_yaw_mocap_session_20261210.json`: all nine runs of the day (S5 human-piloted runs 1–3, S3A runs 1–3, S3B runs 1–3; refitted 12 Dec, replacing the first S5-only fit), 9 robots (`rtabmap_vo` front end). Truth built with the rebuilt 10 Dec Motive assets (agv100 −92.9°, agv103 +0.873°; registry `mocap_assets`), so valid only against that truth.

| Robot | Heading | Pairs | Largest change when one run is left out |
|---|---|---|---|
| agv100 | +0.77° | 440 | 0.14° |
| agv101 | -0.32° | 290 | 0.38° |
| agv103 | -0.28° | 258 | 0.97° |
| agv105 | +0.54° | 434 | 0.38° |
| agv106 | -1.28° | 162 | 0.36° |
| agv109 | +0.03° | 239 | 0.05° |
| agv111 | -0.83° | 423 | 0.23° |
| agv112 | +0.45° | 421 | 0.20° |
| agv114 | +0.40° | 427 | 0.11° |

Against the S5-only fit the largest changes are agv103 +2.47°, agv105 +1.74°, agv114 +0.80° and agv100 +0.76°; the S5-only fit had caught the low end of a within-day spread (agv103's own-run fits range −5.50° to +4.13° over the nine runs).

**11 Dec 2026**, `camera_yaw_mocap_session_20261211.json`: five recordings, S1 runs 2 and 3 and S4 with 2, 4 and 6 robots (the 11 Dec series). Truth built with the same rebuilt Motive assets as 10 Dec (registry `mocap_assets`), so valid only against that truth.

| Robot | Heading | Pairs | Largest change when one run is left out |
|---|---|---|---|
| agv100 | +2.17° | 100 | 1.50° |
| agv101 | -1.10° | 187 | 0.63° |
| agv103 | +3.72° | 112 | 0.76° |
| agv105 | +2.10° | 165 | 0.37° |
| agv106 | +0.23° | 137 | 0.20° |
| agv111 | -1.38° | 184 | 0.44° |
| agv112 | +1.05° | 153 | 0.79° |
| agv114 | -1.26° | 104 | 0.49° |

## Use

`publication/pipeline/lidar_cal.py`: `camera_yaw()` picks the session and the leave-this-run-out value by the same
rules as the lidar heading; `lidar_in_front_end()` returns lidar minus camera for a front end, or None if either is
missing or the file was fitted for another front end. `pipeline.fleet.gbp` (`lidar_heading="mocap_session"`, the
default) uses it and falls back per robot to the run's own scan/front-end fit. **Add a session, with its own file,
for every new MoCap session.**

## Method

- Front-end poses are planarised exactly as the fleet back ends do. MoCap is moved to the camera point with the
  registry lever arm, outside outages and inside the evaluation window.
- Pairs are 6 s apart, every 1 s, with at least 0.10 m of travel. A pair is dropped when the front end disagrees with
  MoCap by more than 3° in rotation or more than 5 cm + 10 % in length.
- 2D Procrustes on translations. All runs of the session are pooled, and each run is refitted with that run left out.
- 2, 4 and 6 s pairs give pooled values within about 1°. 6 s has the smallest leave-one-out changes (max 1.2° vs 2.0°
  at 2 s). The pair scatter (SD 4–11°) does not shrink with baseline, so it is not VO jitter.
- MoCap only fixes this mounting constant; no SLAM method sees MoCap.
