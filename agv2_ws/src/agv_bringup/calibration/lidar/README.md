# Lidar heading calibration

Each file gives one fixed lidar heading per robot: the direction of the scan's zero beam in the robot base frame
(180° means facing backwards). The heading is fitted against MoCap truth, and the truth heading convention differed
between sessions (see "Why per session"), so **there is one file per MoCap session**. `sessions.json` lists the sessions, their
time ranges and files. Both files were produced by `scripts/calibration/lidar_mocap_calib.py`.

## Sessions

**1 Dec 2026**, `lidar_heading_mocap_session_20261201_plate.json`: S4 1 Dec (4 robots), S4 1 Dec (6 robots). Fitted on the 1 Dec truths re-expressed in the plate convention (copies outside the archive). Their offsets were not recorded and differ between the two runs, so they were measured from the truth itself: a robot's travel direction minus its truth heading on straight segments repeats within 0.3 deg between the plate-convention S4 3 Dec and 7 Dec truths, so the 1 Dec difference from that value is the convention offset. After correction the lidar agrees with 3 Dec within 0.88 deg on average. agv103 and agv105 were in one 1 Dec run only (no leave-this-run-out value) and agv102's lidar fails, so those use the per-run fit.

**3 Dec 2026**, `lidar_heading_mocap_session_20261203_plate.json`: S1 3 Dec, S4 3 Dec (8 robots), S5 3 Dec. Fitted on the 3 Dec truths re-expressed in the plate convention (`scripts/data/correct_truth_yaw.py`, 3 Dec supervisor offsets as used; copies outside the archive). The earlier 1–3 Dec file was fitted on uncorrected truth and is superseded; it stays in this folder for provenance.

| Robot | Heading | Pairs | Largest change when one run is left out |
|---|---|---|---|
| agv100 | 178.40° | 235 | 0.16° |
| agv101 | 179.57° | 300 | 0.27° |
| agv102 | not calibrated | — | fewer than 10 usable scan pairs over all runs |
| agv103 | 183.01° | 329 | 1.60° |
| agv105 | 184.70° | 223 | 0.31° |
| agv108 | 177.64° | 66 | 0.43° |
| agv111 | 176.98° | 291 | 0.62° |
| agv114 | 184.42° | 187 | 0.71° |

Against 7 Dec the mean gap is 0.90° (every robot within 1.44°), against 2.37° before the truth correction.

**7 Dec 2026**, `lidar_heading_mocap_session_20261207.json`: four recordings, S1 runs 1 and 2, S3B, and S4 with
10 robots. Lever arms from the S4 10-robot registry, which matches `publication/pipeline/robots.json` for every robot
and adds agv110 (provisional).

| Robot | Heading | Scan pairs | Largest change when one run is left out |
|---|---|---|---|
| agv100 | 178.91° | 195 | 0.78° |
| agv101 | 179.59° | 248 | 0.21° |
| agv103 | 184.37° | 221 | 0.40° |
| agv105 | 183.71° | 113 | 0.66° |
| agv106 | 178.72° | 185 | 0.23° |
| agv108 | 178.29° | 34 | one recording only (S4 10-robot) |
| agv109 | 183.32° | 96 | one recording only (S4 10-robot) |
| agv110 | 178.50° | 95 | one recording only (S4 10-robot) |
| agv111 | 176.05° | 238 | 0.51° |
| agv112 | 178.96° | 167 | 0.41° |
| agv114 | 183.38° | 238 | 0.37° |

All robots use the normal beam order (no mirror). The lidar position stays at the CAD mount, (0.065, 0) m.

**8 Dec 2026**, `lidar_heading_mocap_session_20261208.json`: six recordings, S4 with 10 robots runs 1–3 and S7 runs 1–3 (`rtabmap_vo` front end, plate-convention truth from `truth_build.py`). agv103's 8 Dec truths were corrected by +179.5° before this fit (its Motive asset was re-made for 8 Dec; METHODOLOGY §4), so this file is valid only against those corrected truths.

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

Against the S5-only fit every robot moved ≤ 0.81° (agv112 −0.81°, agv111 +0.67°, the rest ≤ 0.48°). Against 8 Dec every robot is within 1.9° (agv109 +1.89°, the rest within 1.06°). agv100 is 178.78° under the travel+crab offset (−92.9°); the S5-only fit read 179.06°, against 175.34° under the controller's −89.177° (METHODOLOGY §4, check 2).

**Why per session.** For the six robots in both sessions, the heading moved by +0.65° (agv100), +1.57° (agv101),
+3.51° (agv103), +4.91° (agv105), −1.93° (agv111) and +1.76° (agv114), while leaving any run out moves it by under
1°. On straight forward driving, MoCap heading against direction of travel shifted between the sessions by the same
sign and similar size (+0.3°, +1.5°, +3.2°, +6.3°, −1.3°, +3.3°). **Corrected 8 Dec:** this is not a MoCap change.
The 1–3 Dec truth uses the 3 Dec supervisor's forward offsets and was never re-expressed; the 7 Dec truth uses the
marker-plate offsets. The difference between them (−0.1, −0.8, −2.4, −6.5, +1.6, −2.7°) accounts for the shift:
re-expressing the 3 Dec per-run fits cuts the mean gap to 7 Dec from 2.3° to 1.2° (camera: 3.0° to 0.9°). See
`publication/METHODOLOGY.md` §2. The 1–3 Dec file is therefore valid only against the uncorrected 1–3 Dec truth.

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

Odometry was also compared with MoCap on the 1–3 Dec recordings. Odometry under-reports distance by 3–8% on every
robot, but the rotation and sideways terms were not identifiable from circle and rectangle runs. Odometry needs a
dedicated MoCap drive (straight lines forward and sideways, spins in place), so no odometry calibration is stored
here.
