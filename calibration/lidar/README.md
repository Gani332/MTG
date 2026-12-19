# Lidar heading calibration

Each file gives one fixed lidar heading per robot: the direction of the scan's zero beam in the robot base frame
(180° means facing backwards). The heading is fitted against MoCap truth, and the truth heading convention differed
between sessions (see "Why per session"), so **there is one file per MoCap session**. `sessions.json` lists the sessions, their
time ranges and files. The files were produced by `scripts/calibration/lidar_mocap_calib.py`.

## Sessions

**7 Dec 2026**, `lidar_heading_mocap_session_20261207.json`: four recordings, S1 runs 1 and 2, S3B, and S4 with
10 robots. Lever arms from `publication/pipeline/robots.json`. Of these, only S1 run 1 (S1-08-01) is among the 25 dataset recordings; the others were repeated on later days. The other 7 Dec dataset recordings (S2-08-01 to S2-08-03 and S4-08-01) fall inside this session, so they use these values.

| Robot | Heading | Scan pairs | Largest change when one run is left out |
|---|---|---|---|
| agv100 | 178.91° | 195 | 0.78° |
| agv101 | 179.59° | 248 | 0.21° |
| agv103 | 184.37° | 221 | 0.40° |
| agv105 | 183.71° | 113 | 0.66° |
| agv106 | 178.72° | 185 | 0.23° |
| agv109 | 183.32° | 96 | one recording only (S4 10-robot) |
| agv110 | 178.50° | 95 | one recording only (S4 10-robot) |
| agv111 | 176.05° | 238 | 0.51° |
| agv112 | 178.96° | 167 | 0.41° |
| agv114 | 183.38° | 238 | 0.37° |

All robots use the normal beam order (no mirror). The lidar position stays at the CAD mount, (0.065, 0) m.

**8 Dec 2026**, `lidar_heading_mocap_session_20261208.json`: six recordings, S4 with 10 robots runs 1–3 and S7 runs 1–3 (`rtabmap_vo` front end, plate-convention truth from `truth_build.py`). agv103's 8 Dec truths were corrected by +179.5° before this fit (its Motive asset was re-made for 8 Dec), so this file is valid only against those corrected truths.

| Robot | Heading | Scan pairs | Largest change when one run is left out |
|---|---|---|---|
| agv100 | 177.72° | 568 | 0.39° |
| agv101 | 179.38° | 741 | 0.29° |
| agv103 | 184.24° | 848 | 0.31° |
| agv105 | 183.05° | 511 | 0.40° |
| agv106 | 178.43° | 557 | 0.17° |
| agv109 | 183.36° | 372 | 0.15° |
| agv110 | 177.63° | 420 | 0.31° |
| agv111 | 176.15° | 482 | 0.30° |
| agv112 | 177.81° | 522 | 0.34° |
| agv114 | 182.73° | 522 | 0.30° |

Against 7 Dec, every robot moved −1.19° to +0.10°. agv109 and agv110 get their first multi-run value here.

**10 Dec 2026**, `lidar_heading_mocap_session_20261210.json`: all nine runs of the day (S5 human-pedestrian runs 1–3, S3A runs 1–3, S3B runs 1–3; refitted 12 Dec, replacing the first S5-only fit). Truth from `scripts/data/truth_build.py` with the rebuilt agv100/agv103 assets' offsets (`robots.json` `mocap_assets`). agv106 drove only S5 and agv109 only S3.

| Robot | Heading | Scan pairs | Largest change when one run is left out |
|---|---|---|---|
| agv100 | 178.78° | 572 | 0.12° |
| agv101 | 179.66° | 359 | 0.46° |
| agv103 | 184.44° | 585 | 0.17° |
| agv105 | 182.80° | 436 | 0.22° |
| agv106 | 178.41° | 103 | 0.65° |
| agv109 | 185.25° | 294 | 0.13° |
| agv111 | 176.82° | 668 | 0.11° |
| agv112 | 178.56° | 493 | 0.16° |
| agv114 | 182.80° | 695 | 0.08° |

Against the S5-only fit every robot moved ≤ 0.81° (agv112 −0.81°, agv111 +0.67°, the rest ≤ 0.48°). Against 8 Dec every robot is within 1.9° (agv109 +1.89°, the rest within 1.06°). agv100 is 178.78° under the travel+crab offset (−92.9°); the S5-only fit read 179.06°, against 175.34° under the controller's −89.177°.

**11 Dec 2026**, `lidar_heading_mocap_session_20261211.json`: five recordings, S1 runs 2 and 3 and S4 with 2, 4 and 6 robots (the 11 Dec series). Truth built with the same rebuilt Motive assets as 10 Dec (registry `mocap_assets`), so valid only against that truth.

| Robot | Heading | Scan pairs | Largest change when one run is left out |
|---|---|---|---|
| agv100 | 178.87° | 43 | 0.20° |
| agv101 | 179.71° | 397 | 0.40° |
| agv103 | 185.54° | 176 | 1.77° |
| agv105 | 184.33° | 235 | 0.70° |
| agv106 | 178.49° | 213 | 0.14° |
| agv111 | 176.13° | 239 | 0.57° |
| agv112 | 178.65° | 152 | 0.07° |
| agv114 | 182.73° | 74 | 0.63° |

**Why per session.** The heading is measured against the MoCap forward direction, which is set by each robot's
Motive rigid body and was re-made for some robots between sessions (agv103 on 8 Dec, agv100 and agv103 on 10 Dec).
Between sessions the fitted headings move by up to about 2°, while leaving any run out moves them by under 1°, so each
session has its own file and a run never uses a value fitted against a different truth convention.

## Use

`publication/pipeline/lidar_cal.py` picks the session whose time range contains the run's scans. If the run is one
of that session's recordings, it uses the robot's leave-this-run-out value, so a run never calibrates itself; a robot
whose only recording in the session is this run gets no value there. The SLAM Toolbox adapter and the map scoring
(`pipeline.occgrid`) then fall back to the run's own scan/odometry fit if it passes the gate, and only then to
another session's value, flagged CROSS-SESSION. **Add a session to `sessions.json`, with its own file, for every new
MoCap session.**

## Method

The same scan-pair hand-eye calibration as `pipeline.lidar`, with three changes:

- **Reference:** MoCap, moved from the pivot to the base point, replaces wheel odometry. Odometry bias can no longer
  enter. MoCap only fixes this mounting constant; no SLAM method sees MoCap.
- **Pair spacing:** pairs are 2 s apart instead of 0.5 s. A 0.5 s pair moves about 4 cm against about 2 cm of
  scan-matching error, which spread per-run headings by 9–11°. At 2 s (about 17 cm), the spread is 3–5°.
- **Pooling:** all recordings of a robot go into one fit, since the lidar is bolted on. Each run is also refitted
  with that run left out. The pooled value moves by at most 1.45°, so it does not depend on any single recording.

Robots really differ by a few degrees (176–181.6°), so the calibration is per robot, not fleet-wide.

## Status

The SLAM Toolbox adapter and the map scoring use these files through `pipeline.lidar_cal`. Since 8 Dec the fleet
back ends (GBP, ADMM, MESA) do too: their scan matching works in the visual-odometry frame, so they use this heading
minus the camera heading from `../camera_yaw` (`lidar_cal.lidar_in_front_end`). Before, each fleet run fitted the
heading against its own visual odometry, and those fits spread by up to 11° between runs of one session.

Odometry was also compared with MoCap on early circle and rectangle recordings. Odometry under-reports distance by 3–8% on every
robot, but the rotation and sideways terms were not identifiable from circle and rectangle runs. Odometry needs a
dedicated MoCap drive (straight lines forward and sideways, spins in place), so no odometry calibration is stored
here.
