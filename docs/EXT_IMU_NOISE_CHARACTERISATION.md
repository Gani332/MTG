# External IMU noise characterisation (ISM330DHCX)

Status (2026-11-27): ten of the twelve in-scope robots have completed eight-hour Allan captures and analysis:
agv100, agv101, agv102, agv104, agv106, agv107, agv108, agv111, agv112 and agv114. agv109 and agv110 do not
have Allan captures yet. agv103, agv105 and agv113 are outside this 12-robot roster.

The external IMU is the Adafruit ISM330DHCX on `/imu`, published by `ext_imu_node` from the kernel
`st_lsm6dsx` driver over software SPI. Its 208 Hz ODR setting runs at 217.6 Hz in host time.

This page covers its stochastic noise model: white noise, bias instability and random walk, from Allan
variance. It also covers the lidar vibration that shows up in it. Camera–IMU extrinsics and time offset are a
separate calibration; see `docs/EXT_IMU_KALIBR.md` for its per-robot status.

Every number here was measured on our robot, unless it says *datasheet* or *hypothesis*.

## Files

| What | Where |
|---|---|
| Recording script, runs on the robot | `scripts/calibration/imu_allan_record.sh [hours] [rate_hz]` |
| Analysis script, runs on a workstation only | `scripts/calibration/imu_allan.py <bag> --robot <name>` |
| Script self-test | `scripts/calibration/imu_allan.py --selftest` |
| **Calibrated values, all robots** (one row per run, with bag duration; updated by the script) | `docs/EXT_IMU_CALIBRATION.md` |
| Per-robot detail and Kalibr file | `agv2_ws/src/agv_bringup/calibration/ext_imu/<robot>/` |
| 2026-11-26 eight-hour bags | Retained on each robot under `~/agv_data/`; source paths are recorded in each report YAML |
| Earlier agv111 8 h bag | robot `~/agv_data/allan_20261121_010429` (only copy; temperature log in `~/agv_data/diagnostics/`) |

Each dated results folder holds `<robot>_imu_noise.yaml` (full report), Kalibr noise YAMLs, Allan curves CSV,
and Allan/PSD plots.

## Procedure for another robot

1. **Fit and verify the external IMU.** The gate requires `/imu` at ≥150 Hz.
2. **Check free space.** the script needs about 280 MB per hour plus 2 GB headroom.
3. **Set the robot down and start the recording.** Robot on a solid floor, base idle, nothing else recording,
   nobody touching it. Start it detached so it survives the SSH session:
   `nohup ~/slam_project/scripts/calibration/imu_allan_record.sh 8 >/dev/null 2>&1 &`
4. **Copy the bag to a workstation.** **Never analyse on the Pi.** A whole-bag load swapped agv111 into hours of
   unresponsiveness. The script refuses to run on machines with less than 4 GB of RAM.
5. **Run the analysis** on the workstation:
   `python3 scripts/calibration/imu_allan.py <bag dir> --robot <name> --note "stationary, lidar spinning"`.
   - It picks up the temperature log that the recording script copies into the bag.
   - An 8 h bag (6.3M messages) takes about 45 s end to end on the Mac.
6. **Commit `docs/EXT_IMU_CALIBRATION.md`** (the script has added the run's row) **and the robot's results folder**.

## Method (what the analysis script does)

1. **Continuity check:** rate, gaps (> 5 sample periods), backwards stamps and zero-accel samples. Allan variance
   assumes uniform sampling, so gaps are reported but not filled.
2. **Spectrum:** Welch PSD over up to 12 chunks spread through the recording, with about 0.03 Hz resolution.
   - In each chunk it finds the strongest narrow line, if it stands more than 100× above the broadband floor.
   - It then checks multiples of that line, including multiples above Nyquist that fold back below it. A
     multiple counts if it peaks more than 10× above the floor in any chunk.
   - Each band is widened while the line stays more than 3× above the floor, by at most 1 Hz per side.
3. **Line removal:** zero-phase, 2nd-order Butterworth band-stops, one per band.
   - Their effect on genuine noise is measured by passing synthetic white noise through the same filters.
   - The Allan deviation at 1 s changes by only 0.2%, because Allan deviation at τ ≥ 0.1 s barely depends on
     frequencies above 16 Hz. The script divides this factor out anyway.
4. **Overlapping Allan deviation** at log-spaced τ, from one sample to T/9.
5. **Parameter extraction:**
   - **N_psd (white noise density, preferred):** from the spectrum's flat floor between 1 and 8 Hz,
     N = √(S/2), using the median one-sided PSD.
     - That band sits below all the vibration and above the bias wander.
     - It is preferred on agv111 because the accel's bias instability (σ ≈ 2.8e-4 m/s²) is almost as large as
       its white noise at τ ≈ 1 s. That cuts the −½-slope region short, and the Allan fit absorbs some of it.
   - **N (Allan fit, kept as a cross-check):** median of σ·√τ over the −½-slope region, between 10 sample
     periods and the minimum. On agv111 it reads 5–10% above N_psd on the gyro and 10–25% above on the accel.
   - **B (bias instability):** the minimum σ divided by 0.664. Its error is reported as 1/√(2(clusters − 1)).
   - **K (random walk):** fitted over τ ≥ 3× the minimum, counted only if the fitted slope is above +0.3.
     Otherwise the script reports the rigorous upper bound, min over τ of σ·√(3/τ).
   - **N_eff (in-operation density):** the total per-sample scatter after removing a 1 s moving mean,
     expressed as a density: std/√fs, floored at N_psd. It includes all the vibration, narrow lines and broadband
     alike. It describes the sample-to-sample scatter the SLAM front end actually sees.
6. **Self-test:** a synthetic IMU with known N and K, plus a drifting 17 Hz line with harmonics.
   - N is recovered within 1% on all axes by both estimators, K within 20%, and N_eff within 1%.
   - Run it after any change to the script.

## agv111 results (8.01 h static, 2026-11-21 01:05–09:05 UTC)

**Recording:**
- Outside the arena (a home floor), assembled robot at rest on the floor, lidar spinning.
- 6,273,624 samples at 217.6 Hz, with no gaps, no backwards stamps and no zero-accel samples.
- The Pi warmed from 38 to 50 °C over the night.

**Gyro (rad/s):**

| Axis | N_psd sensor (rad/s/√Hz) | N Allan fit, lines removed | N raw Allan fit | N_eff in operation | B (τ) | K (rad/s²/√Hz) |
|---|---|---|---|---|---|---|
| x | 1.03e-4 | 1.09e-4 | 1.18e-4 | 2.8e-4 | 1.37e-5 (1330 s, ±16%) | ≤ 3.6e-7 (bound) |
| y | 8.5e-5 | 9.4e-5 | 1.23e-4 | 1.14e-3 | 1.43e-5 (990 s, ±13%) | ≤ 4.7e-7 (bound) |
| z | 7.3e-5 | 7.7e-5 | 7.9e-5 | 7.7e-5 | 2.46e-5 (990 s, ±13%) | ≤ 7.9e-7 (bound) |

**Accel (m/s²):**

| Axis | N_psd sensor (m/s²/√Hz) | N Allan fit, lines removed | N raw Allan fit | N_eff in operation | B (τ) | K (m/s³/√Hz) |
|---|---|---|---|---|---|---|
| x | 4.6e-4 | 5.7e-4 | 2.19e-3 | 2.9e-2 | 4.2e-4 (17 s) | ≤ 1.8e-5 (bound) |
| y | 4.6e-4 | 5.6e-4 | 1.07e-3 | 7.3e-3 | 4.3e-4 (22 s) | ≤ 2.2e-5 (bound) |
| z | 5.2e-4 | 5.6e-4 | 9.4e-4 | 7.8e-3 | 4.0e-4 (30 s) | ≤ 1.8e-5 (bound) |

**Datasheet comparison (*datasheet*, high-performance mode; figures quoted from memory, check them against the ST
PDF before citing):** the gyro is rated at 5 mdps/√Hz, which is 8.7e-5 rad/s/√Hz, and the accel at 60 µg/√Hz,
which is 5.9e-4 m/s²/√Hz.
- N_psd is +19% / −3% / −16% of the datasheet on the gyro and −22% / −22% / −12% on the accel.
- Reading below a "typical" datasheet figure is plausible, but worth checking against the PDF.

**Repeatability (tested):** a second, 6-minute recording from the night before gave N_psd within 4% of the 8 h
values on every axis. The sensor figures are repeatable; the in-operation ones are not (see below).

**Random walk was not reached on any axis within τ = 3200 s:**
- **Gyro:** the curves are still flat at the longest τ, so only upper bounds are possible.
- **Accel:** the curves rise past the minimum with slope about +0.2, not the +0.5 of a true random walk. That is
  a slow drift of unknown cause.

**Temperature:** the bias correlates only weakly with Pi temperature: |r| ≤ 0.22 for the gyro and ≤ 0.30 for the
accel. The ISM330DHCX's own temperature was not logged. The driver doesn't expose it as used, so that's an
open item.

**Measuring a true K would take a much longer static recording.** A recording of T only reaches τ ≈ T/9, so a
24 h run reaches τ ≈ 2.7 h. This is not needed for SLAM: the upper bounds are already small.

## Fleet captures (8.01 h static, 2026-11-26)

The ten completed captures listed in `docs/EXT_IMU_CALIBRATION.md` were all stationary with the lidar spinning.
They contain 6.28–6.40 million samples each at 217.6–222.0 Hz. Every bag passed the continuity checks: no gaps
over five sample periods, backwards timestamps or zero-acceleration samples. The detected narrow vibration
fundamental was 17.39–18.24 Hz across the fleet.

The sensor-only PSD floors are consistent across robots: gyro 6.56e-5–1.08e-4 rad/s/√Hz and accel
4.21e-4–5.76e-4 m/s²/√Hz across all axes. In-operation scatter varies much more; agv107 is the largest observed
outlier (gyro 4.17e-3 and accel 7.26e-2 in the worst axes), with agv100 also elevated (2.89e-3 and 5.28e-2).
Notching the narrow lidar lines brings gyro scatter close to the sensor floor, but does not remove broad
acceleration vibration. Treat the in-operation figures as run-specific, and use the per-run B and K values with
the duration caveat above; several K values remain upper bounds.

## Lidar vibration

**What the spectrum shows (tested):**
- One narrow line at 17.5–17.8 Hz. It varies between chunks, with weaker sidebands down to 17.0 Hz.
- Harmonics of it at 2×, 3× and 4×, and up to 8× counting multiples that fold back below Nyquist.
- At the line, the power is up to about 10⁶× the broadband floor on accel x. Gyro z is nearly free of it.

**The vibration is large (tested):**
- Its RMS, above the sensor noise, is 0.42 m/s² on accel x, 0.11 m/s² on accel y and z, 0.017 rad/s on gyro
  y and 0.004 rad/s on gyro x. Gyro z shows none.
- It inflates the raw Allan deviation at 1 s by up to 10× on accel x.
- It has no effect at τ ≥ 10 s, so bias instability and the random-walk bounds are the same with or without it.

**There is also vibration that isn't a narrow line (tested, see `agv111_psd.png`):**
- Between about 40 and 110 Hz, the accel spectrum is a broad spread of peaks at 10–100× the low-frequency floor.
  This is probably structural resonance excited by the lidar (*hypothesis*).
- accel y also has a hump at 9–14 Hz.
- The band-stops only remove the narrow lines. These broad parts stay in the "lines removed" curves at
  τ < 0.5 s, which is one reason N_psd (1–8 Hz) is the preferred sensor value.

**Attribution (hypothesis, strongly supported):**
- The lidar publishes one scan per revolution. agv111's `/scan` rate was 17.2 Hz in its 9 Nov bag and 17.8 Hz in
  the 21 Nov full session, against the 17.5–17.8 Hz line.
- The robot has no fan, and the base was idle.
- The lidar is the only rotating part.
- Not yet tested directly: slowing the lidar by hand to see the line move.

**It changes between runs (tested):** on the night before the 8 h run, N_eff differed by 2–3.5× on the vibrating
axes. For example, gyro y was 4.4e-4 against 1.14e-3 on the 8 h night, and accel x was 8.0e-3 against 2.9e-2.
The vibration's coupling into the IMU isn't stable, so in-operation noise values from a single night are only
indicative.

**There is no software off switch:** Elephant's GPIO20 switch does nothing on the myAGV 2023, and the plug sits
under the top plate.

## What to use

**For the paper's sensor noise model:**
- Report N_psd as the sensor white noise. Give the Allan-fit N (lines removed) alongside as a cross-check, and
  state the method: the white floor read between 1 and 8 Hz, below the vibration.
- Report B from the lines-removed curves.
- Give K as upper bounds.
- Cite the datasheet values alongside as a consistency check.
- Mention the lidar line and its amplitude.

**Noise on the running robot after filtering the lidar line (tested, 8 h recording, 2026-11-23):**

| Axis | Unfiltered | Lidar line notched | Sensor only (PSD floor) |
|---|---|---|---|
| gyro x / y / z (rad/s/√Hz) | 2.78e-4 / 1.14e-3 / 7.36e-5 | 8.41e-5 / 8.43e-5 / 5.65e-5 | 1.03e-4 / 8.47e-5 / 7.31e-5 |
| accel x / y / z (m/s²/√Hz) | 2.85e-2 / 7.33e-3 / 7.78e-3 | 3.15e-3 / 3.02e-3 / 1.23e-3 | 4.61e-4 / 4.56e-4 / 5.20e-4 |

- Filtering brings the gyro back to the chip's own level (worst axis 13× lower). The accel drops 9× on the worst
  axis but stays 2–7× above the chip level: the broadband 40–110 Hz vibration is not notched.
- `imu_allan.py` now writes this as `noise_density_in_operation_filtered` and `<robot>_kalibr_imu_filtered.yaml`.
- For camera–IMU calibration on filtered data these values are the starting point and are then scaled to Kalibr's
  residuals (agv111: `agv111_kalibr_imu_matched.yaml`, gyro 1.14e-4, accel 4.7e-3); see `docs/EXT_IMU_KALIBR.md`.

**For Kalibr and VIO:**
- `agv111_kalibr_imu.yaml` uses the worst-axis N_eff, which includes the vibration the robot always has: gyro
  1.14e-3 rad/s/√Hz, accel 2.9e-2 m/s²/√Hz. It uses the K bounds for the random walk.
- The vibration is not white noise. It is mostly a 17.7 Hz tone with harmonics, so treating it as white in a
  filter is an approximation.
- The worst-axis sensor-only values are written as a comment in the same file.
- No inflation is applied. Inflating static Allan values for dynamic calibration is common practice, but it is
  a decision still to make. Given the run-to-run variation, use a margin rather than the exact numbers.
- A soft mount, or a lower digital low-pass setting on the chip, would cut the 17.7 Hz line at the source. That
  hasn't been tried.

## Corrections to earlier figures

The first quick analysis (2026-11-21) was superseded. Four things changed:

- **The noise densities posted then were raw σ(1 s) values, with the lidar vibration in them:** gyro 1.2e-4 /
  2.4e-4 / 0.8e-4, accel 5.4e-3 / 1.1e-3 / 1.6e-3. The vibration affects all three accel axes, not just accel x.
  - Sensor-only N_psd is gyro 1.03e-4 / 8.5e-5 / 7.3e-5 and accel 4.6e-4 / 4.6e-4 / 5.2e-4.
- **An intermediate one-hour check gave sensor-only values "within 10–20% of the datasheet".** It read σ at
  τ = 1 s after removing the lines. For the accel, that σ also contains the bias instability, so it ran about
  20% high.
- **The accel random walk** (2.4e-5 / 2.8e-5 / 1.8e-5) was labelled "measured". The curve slope is +0.2, not +0.5,
  so these are upper bounds: ≤ 1.8e-5 / 2.2e-5 / 1.8e-5.
- **A first hand estimate said removing the lines would bias N low by 5–10%.** It doesn't. The measured effect at
  τ = 1 s is 0.2%.

## Open items

- **Slow-the-lidar test**, to prove the attribution.
- **The IMU's own temperature in the recording**, to check the accel drift.
- **Kalibr camera–IMU calibration:** extrinsics and time offset. The IMU is mounted near the centre of the
  robot, not on the camera.
- **The same recording on each robot** once it has an external IMU. Unit-to-unit variation is unknown until then.
