# Camera (visual-odometry front-end) heading calibration

Each file gives one fixed heading per robot: the direction of the RTAB-Map visual odometry's planar forward axis (the
D455's optical axis on the floor) relative to the robot's MoCap forward direction, + to the left. Fitted against MoCap,
so like the lidar calibration there is **one file per MoCap session** (`sessions.json`; same sessions and intervals as
`../lidar/sessions.json`). Produced by `scripts/calibration/camera_yaw_mocap_calib.py`.

## Why it exists

The fleet back ends (GBP, ADMM, MESA) express lidar scan matches in the front end's planar frame. The lidar heading
they need is `lidar heading (../lidar) - this heading`. Both are measured against the same MoCap forward direction,
so the truth heading convention, which differed between sessions (METHODOLOGY §2), cancels: lidar minus camera agrees between the two
sessions to within 0.06–1.57° (RMS about 0.9°), while either alone moved by up to 6.1°. See
`publication/METHODOLOGY.md` §4.

## Sessions

**1 Dec 2026**, `camera_yaw_mocap_session_20261201_plate.json`: S4 1 Dec (4 robots), S4 1 Dec (6 robots). Fitted on the 1 Dec truths re-expressed in the plate convention (copies outside the archive). Their offsets were not recorded and differ between the two runs, so they were measured from the truth itself: a robot's travel direction minus its truth heading on straight segments repeats within 0.3 deg between the plate-convention S4 3 Dec and 7 Dec truths, so the 1 Dec difference from that value is the convention offset. After correction the lidar agrees with 3 Dec within 0.88 deg on average. agv103 and agv105 were in one 1 Dec run only (no leave-this-run-out value) and agv102's lidar fails, so those use the per-run fit.

**3 Dec 2026**, `camera_yaw_mocap_session_20261203_plate.json`: S1 3 Dec, S4 3 Dec (8 robots), S5 3 Dec. Fitted on the 3 Dec truths re-expressed in the plate convention (`scripts/data/correct_truth_yaw.py`, 3 Dec supervisor offsets as used; copies outside the archive). The earlier 1–3 Dec file was fitted on uncorrected truth and is superseded; it stays in this folder for provenance.

| Robot | Heading | Pairs | Largest change when one run is left out |
|---|---|---|---|
| agv100 | +0.23° | 187 | 1.82° |
| agv101 | -1.13° | 205 | 0.87° |
| agv102 | +0.35° | 188 | 1.71° |
| agv103 | +0.06° | 179 | 0.73° |
| agv105 | +1.05° | 182 | 0.10° |
| agv108 | -3.06° | 160 | 0.91° |
| agv111 | -1.62° | 217 | 0.85° |
| agv114 | -0.63° | 171 | 0.29° |

Against 7 Dec the mean gap is 0.84° (within 0.61° apart from agv108), against 2.69° before the truth correction. agv108's camera stays 3.6° off while its lidar agrees within 0.65°. Hypothesis: its camera was knocked or remounted between 3 and 7 Dec (not tested); per-session values handle it either way.

**7 Dec 2026**, `camera_yaw_mocap_session_20261207.json`: S1 runs 1 and 2, S3B, S4 with 10 robots (S4 10-robot
registry, as the lidar file).

| Robot | Heading | Pairs | Largest change when one run is left out |
|---|---|---|---|
| agv100 | +0.43° | 209 | 0.96° |
| agv101 | -1.00° | 150 | 0.65° |
| agv103 | +0.67° | 154 | 1.23° |
| agv105 | +1.12° | 101 | 0.17° |
| agv106 | +0.01° | 158 | 0.66° |
| agv108 | +0.51° | 52 | one recording only |
| agv109 | +1.17° | 52 | one recording only |
| agv110 | -1.00° | 55 | one recording only |
| agv111 | -2.10° | 156 | 1.07° |
| agv112 | +0.10° | 150 | 0.40° |
| agv114 | -0.57° | 170 | 0.72° |

**8 Dec 2026**, `camera_yaw_mocap_session_20261208.json`: six recordings, S4 with 10 robots runs 1–3 and S7 runs 1–3 (`rtabmap_vo` front end, plate-convention truth from `truth_build.py`). agv103's 8 Dec truths were corrected by +179.5° before this fit (its Motive asset was re-made for 8 Dec; METHODOLOGY §4), so this file is valid only against those corrected truths.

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

Against the S5-only fit the largest changes are agv103 +2.47°, agv105 +1.74°, agv114 +0.80° and agv100 +0.76°; the S5-only fit had caught the low end of a within-day spread (agv103's own-run fits range −5.50° to +4.13° over the nine runs; METHODOLOGY §3).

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
