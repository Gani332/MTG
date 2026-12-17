# Camera–IMU extrinsic sensitivity (AGV111, S4 rehearsal)

**Question.** Kalibr places AGV111's camera about 20 mm higher relative to its external IMU than on the rest of the
fleet, which is physically implausible (camera height is the same fleet-wide to within ±2 mm). The mounts were fixed
by hand, so per-robot offsets are real but Kalibr's per-clip translation scatter is ±2–3 mm (1σ). How much does an
error of this size, on any axis, change the result of visual-inertial SLAM on our data?

**Answer.** Within the tested ranges, **no measurable effect of translation on any axis.** With ORB-SLAM3
RGB-D-inertial on AGV111's S4 data, perturbing the Kalibr camera–IMU transform by up to ±20 mm in x, y or z, ±2° in
pitch or yaw, or ±10 ms in time offset keeps the trajectory error at about ORB-SLAM3's own run-to-run spread
(unperturbed: 11.2 ± 1.3 mm ATE over 5 repeats). Roll at ±2° may add a few millimetres, which more repeats would be
needed to resolve; that is well beyond Kalibr's 0.1–0.6° rotation agreement between clips. A physics check on the recorded IMU data agrees: a 1–2 cm lever-arm error produces less spurious
acceleration than the IMU's own noise while the robot is driving.

Tested on 2 Dec 2026. One robot, one recording, one VIO method: see Limitations.

## Data and method

- **Data:** AGV111 from the S4 four-robot rehearsal `ORKAR-S4-4robots-3dfca8cf339d` (360 s scored, about 5 laps):
  D455 RGB-D (registered depth, factory intrinsics) and the external ISM330DHCX IMU at 217.6 Hz, lidar line notched as
  for Kalibr. Camera time: header stamps with the camera clock's drift removed (−70 to −80 ppm, anchored at the first
  frame), the same convention as the Kalibr time offset.
- **Reference calibration:** `calibration/ext_imu/agv111/kalibr_20261123/T_cam_imu_agv111.yaml`. Camera in IMU frame
  (−18.5, 206.6, 15.6) mm (x lateral, y forward, z up), time shift −22.4 ms. IMU noise: AGV111's Kalibr-matched model
  (`agv111_kalibr_imu.yaml`).
- **Estimator:** upstream ORB-SLAM3 (commit 4452a3c) in RGB-D-inertial mode, built on the UCL `vanilla` host. Upstream
  ships this mode only as a live-camera example, so an offline runner was written following upstream's own offline
  mono-inertial example (IMU samples up to each frame passed to `TrackRGBD`). The library is unchanged.
- **Perturbations:** one parameter at a time, applied to the camera pose in the IMU frame:
  - translation along IMU x / y / z: −20, −10, −5, +5, +10, +20 mm;
  - rotation about IMU x / y / z (roll / pitch / yaw): −2, −1, −0.5, +0.5, +1, +2°;
  - time offset: −10, −5, +5, +10 ms;
  - unperturbed Kalibr transform: 5 repeats (ORB-SLAM3 is multithreaded and not deterministic).
- **Scoring:** ORB-SLAM3 reports IMU-body poses in inertial mode. Each run's poses are converted to the camera pose
  with **that run's own** perturbed transform, so a shifted extrinsic cannot change the score through the reporting
  frame alone; only a change in the estimate itself shows. Score: planar ATE (SE(2)-aligned) against MoCap, using the
  pipeline's frozen evaluation. MoCap is used only for scoring.

## Results

ATE in mm (camera frame). Unperturbed Kalibr, 5 repeats: **9.7, 10.1, 11.5, 12.0, 12.8** (mean 11.2, sd 1.3).

| Translation | −20 mm | −10 mm | −5 mm | +5 mm | +10 mm | +20 mm |
|---|---|---|---|---|---|---|
| x (lateral) | 11.2 | 10.2 | 14.2 | 10.9 | 12.6 | 10.9 |
| y (forward) | 10.7 | 11.4 | 10.9 | 10.2 | 12.4 | 12.4 |
| z (height) | 11.0 | 10.2 | 12.0 | 10.6 | 12.2 | 9.9 / 13.5 / 10.7 ¹ |

| Rotation | −2° | −1° | −0.5° | +0.5° | +1° | +2° |
|---|---|---|---|---|---|---|
| roll (about x) | 58.8 / 14.1 / 12.3 ² | 10.8 | 13.0 | 10.3 | 11.8 / 12.4 / 12.0 ¹ | 15.9 |
| pitch (about y) | 13.8 | 10.6 | 11.2 | 11.9 | 11.7 | 12.3 |
| yaw (about z) | 11.7 | 10.6 | 11.5 | 11.5 | 11.8 | 12.8 |

| Time offset | −10 ms | −5 ms | +5 ms | +10 ms |
|---|---|---|---|---|
| ATE | 11.0 | 9.4 | 10.4 | 13.9 |

¹ The first attempt crashed mid-run after successful IMU initialisation (process ended without saving); the three
values are three further runs. ORB-SLAM3 crashes sporadically regardless of input; no perturbed run diverged.
² One run lost tracking and reset four times (58.8 mm); two repeats gave 14.1 and 12.3 mm. Treated as a bad run, not
an effect of the perturbation.

Across all 51 completed runs the median is 11.5 mm. Apart from the single bad run above, every value lies within
9.4–15.9 mm, and no axis shows an error that grows with step size. Translation (all of x, y and z up to ±20 mm),
pitch, yaw and time offset stay within 9.4–14.2 mm. The highest values are single runs: roll +2° (15.9 mm),
x −5 mm (14.2 mm), and the two roll −2° repeats (14.1 and 12.3 mm). Roll at ±2° may therefore carry a small effect of
a few millimetres; resolving it would need more repeats. Kalibr's own rotation agreement between clips is 0.1–0.6°,
well inside this range.

**Coverage.** ORB-SLAM3 resets its map 0–5 times while its IMU initialisation completes, so the share of the scored
window that is tracked varies between runs (68–99 %), unperturbed repeats included (76–99 %). The ATE covers tracked
frames only. Coverage does not trend with the perturbation either.

## Physics check (no SLAM)

A lever-arm error δr makes the IMU sense a spurious acceleration α × δr + ω × (ω × δr) from the robot's own rotation.
Computed from AGV111's recorded gyro over the same 418 s (low-pass filtered, angular acceleration by differentiation),
for δr = 1 cm along each IMU axis:

| 1 cm error along | Spurious acceleration, 0–5 Hz RMS | 0–10 Hz RMS |
|---|---|---|
| x (lateral) | 5.0 mm/s² | 7.7 mm/s² |
| y (forward) | 4.9 mm/s² | 8.1 mm/s² |
| z (height) | 2.9 mm/s² | 6.3 mm/s² |

For comparison, over 0–5 Hz, from AGV111's Allan characterisation:
- the static white noise is 1.3–4.9 mm/s²;
- the in-operation noise, including vibration, is 16–64 mm/s² depending on axis.

The effect scales linearly with δr, so a 2 cm error gives 6–10 mm/s², below the in-operation noise. Height is the
least sensitive axis, but only by about 1.5×: floor bumps and vibration give real roll and pitch rates (angular
acceleration 11–27 °/s² RMS) that couple to a vertical error.

## Limitations

- One robot (AGV111), one recording (S4 rehearsal, flat floor, ≤ 0.1 m/s), one VIO method. A second robot would
  strengthen the claim.
- The conclusion is "no effect above ORB-SLAM3's run-to-run noise (about 1.3 mm sd)". Smaller effects are not
  excluded.
- ORB-SLAM3's IMU initialisation needs resets on this flat-driving data; runs that never initialise would not be
  informative. All 51 runs reported here completed both initialisation stages.
- RGB-D depth constrains scale and much of the motion, so an RGB-D-inertial method is less sensitive to IMU
  extrinsics than a monocular-inertial one would be.

## Reproduce

Code (gazebo-sim worktree, branch `gazebo-sim-profile-review`, not yet committed):
- `publication/pipeline/runtime/orbslam3_rgbd_inertial_offline.cc` (the offline runner);
- `publication/pipeline/runtime/orbslam3_build.sh` (the build);
- `publication/pipeline/experiments/extrinsic_sensitivity.py` (the sweep and scoring).

The per-case run outputs were not kept; the tables above are the record, and the sweep can be rerun with the files listed.
