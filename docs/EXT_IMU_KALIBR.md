# External IMU: camera-to-IMU calibration (Kalibr)

How the transform and time offset between the D455 colour camera and the external ISM330DHCX (`/imu`) are
calibrated, and what agv111 gave. The per-robot results table is in `docs/EXT_IMU_CALIBRATION.md` (section
"Camera-to-IMU (Kalibr)"). The noise model that feeds Kalibr is in `docs/EXT_IMU_NOISE_CHARACTERISATION.md`.

Tested = measured on our robots. Everything else is marked as a hypothesis or a working threshold.

**Method in one line:** the camera is held at its **factory intrinsics** (the `camera_info` the dataset ships) and
Kalibr estimates only the camera-IMU transform and time shift, from two independent hand-held AprilGrid clips per
robot. The lidar line is notch-filtered out of `/imu` first, and Kalibr is given the **filtered** IMU noise, scaled
until its normalised IMU residuals are about 1 ("residual-matched"). This is the standard method from 2026-11-23 on.

## Files

| Path | What |
|---|---|
| `docs/calibration_targets/aprilgrid_6x8_A3_33mm.{pdf,yaml}` | Target used on agv111: Kalibr AprilGrid, 6x8 tags, 33 mm, spacing 0.3, made with Kalibr's own `kalibr_create_target_pdf` (A4 23 mm version alongside). Kalibr's published A0 target download link is dead. |
| `scripts/calibration/kalibr_record.sh` | Robot side. Starts the normal bringup (external IMU on, D455 IMU off, base on a dummy cmd topic), records `/camera/color/image_raw`, `/camera/color/camera_info` and `/imu` for N s, stops everything with SIGINT. |
| `scripts/calibration/kalibr_prepare.py` | Workstation. Finds the lidar line in the clip, notch-filters `/imu` (zero phase), and with `--factory` undistorts the images with the clip's factory `camera_info` and writes a zero-distortion pinhole camchain with the factory K. Output: ROS1 bag (mono8) + camchain for Kalibr, before/after IMU spectrum. |
| `scripts/calibration/kalibr_docker/` | `Dockerfile` (Kalibr, ROS1 noetic, pinned commit), `sitecustomize.py` (arm64 workaround), `run_kalibr.sh` (factory mode: camera-IMU per clip with the factory camchain; comparison mode: Kalibr intrinsics). |
| `agv2_ws/src/agv_bringup/calibration/ext_imu/agv111/kalibr_20261123/` | agv111: `T_cam_imu_agv111.yaml` (final, mean of the clips), `clip2/` `clip3/` (Kalibr yaml/txt/PDF, IMU spectra), and three superseded comparisons: `comparison_unfiltered_noise/`, `comparison_filtered_noise_unscaled/`, `comparison_kalibr_intrinsics/`. |
| `agv2_ws/src/agv_bringup/calibration/ext_imu/agv111/agv111_kalibr_imu_{filtered,matched}.yaml` | IMU noise for lidar-filtered data: `_filtered` = straight from the 8 h recording (written by `imu_allan.py`), `_matched` = scaled to the calibration clips (recommended). `agv111_kalibr_imu.yaml` is for unfiltered data. |

Kalibr only reads ROS1 bags, which is why the workstation step converts. Nothing on the robots runs ROS1.

## Procedure (per robot)

1. **Target.** Print the A3 PDF at 100 % ("actual size"). Measure the 6-column span edge to edge: it must be
   7.5 x tagSize (247.5 mm for 33 mm tags; agv111's print measured 247.5 mm). Also check the 8-row span
   (10.1 x tagSize, 333.3 mm) so the print is not stretched. Correct `tagSize` in the yaml if needed. Mount it flat
   and rigid (foam board on a wall), even light.
2. **Prepare the robot.** Check `apt`/unattended-upgrades are idle (they ruin recordings). Do not run
   `rs-enumerate-devices` or the robot doctor beforehand without replugging the camera (colour drops to ~11 Hz).
3. **Record two clips** (copy the script to `~`, not into the robot's repo):
   ```bash
   scp scripts/calibration/kalibr_record.sh ubuntu@<robot>:~/
   ssh ubuntu@<robot> 'nohup ~/kalibr_record.sh 90 clip2 > ~/agv_data/diagnostics/kalibr_clip2.console 2>&1 &'
   ```
   Bringup takes about 1.5 min; the console prints `RECORDING` when the bag starts. The operator holds the robot
   (motors off) **25-35 cm from the grid** so the grid fills most of the image, holds still ~5 s, then moves
   smoothly through left/right, up/down, near/far and roll/pitch/yaw of about ±20-30 deg while keeping the grid
   in view, and holds still for the last ~5 s. Repeat for a second clip. Leave the lidar plugged in; it is filtered
   afterwards.
4. **Check each clip** before the next one (on the workstation): fraction of frames with at least 4 tags, tags per
   frame, motion per axis. agv111's good clips had 90-96 % of frames with >= 4 tags and a median of 35-38 of 48
   tags.
5. **Prepare** each clip: `python3 scripts/calibration/kalibr_prepare.py <clip_dir> --factory --out <workdir>`.
   Clips recorded before `camera_info` was added to the recorder (agv111's) need the values passed explicitly:
   `--factory-k fx,fy,cx,cy --factory-d=k1,k2,p1,p2,k3` from `/camera/color/camera_info` of a session bag **of the
   same camera serial**. Look at `<clip>_factory_imu_psd.png`: notches only at the lidar line (~17.3 Hz) and its
   harmonics, nothing below 15 Hz changed.
6. **Kalibr**: copy the measured target yaml to `<workdir>/aprilgrid.yaml` and the robot's
   **`<robot>_kalibr_imu_filtered.yaml`** to `<workdir>/imu.yaml` (real files, not symlinks), build the image once
   (see the Dockerfile header), then
   `scripts/calibration/kalibr_docker/run_kalibr.sh <workdir> <clipA>_factory <clipB>_factory`.
7. **Match the noise:** the script prints Kalibr's normalised gyro and accel residuals (mean). Scale the two noise
   densities in `imu.yaml` by those values (gyro by the gyro residual, accel by the accel residual), re-run, and
   repeat until both are about 1 (0.9-1.1). On agv111 one step was enough (x1.35 gyro, x1.5 accel). Save the result
   as `<robot>_kalibr_imu_matched.yaml`. Below 1 means the IMU is trusted too little, above 1 too much.
8. **Accept** only if the two clips agree to under about 0.5 deg rotation, a few mm translation and 1-2 ms time
   shift (working thresholds), and reprojection is well under 1 px. Average the two, store under
   `calibration/ext_imu/<robot>/kalibr_<date>/`, and add a row to `docs/EXT_IMU_CALIBRATION.md`.

## agv111 result (2026-11-23, lab)

Two good clips of ~90 s (`kalibr_clip2_20261123_122501`, `kalibr_clip3_20261123_124016`, still on agv111 under
`~/agv_data/`), colour 640x480 at ~14 Hz, `/imu` 217.6 Hz with no gaps. Camera serial 234222301401 (fw 5.17.3.10);
factory intrinsics from `/camera/color/camera_info` of `agv111_full6_20261121_173730` (same serial, checked in the
clips' bringup logs): fx/fy 385.448/384.998, cx/cy 319.972/238.629, plumb_bob
(-0.05480, 0.06654, -0.00037, 0.00028, -0.02106). All tested:

| | clip 2 | clip 3 | difference |
|---|---|---|---|
IMU noise given to Kalibr: gyro 1.14e-4 rad/s/sqrt(Hz), accel 4.7e-3 m/s^2/sqrt(Hz) (`agv111_kalibr_imu_matched.yaml`).

| | clip 2 | clip 3 | difference |
|---|---|---|---|
| Camera in IMU frame (mm) | -19.6 / 204.4 / 10.6 | -20.2 / 204.2 / 13.5 | 2.9 mm |
| Rotation | | | 0.19 deg |
| `timeshift_cam_imu` | -22.46 ms | -22.19 ms | 0.27 ms |
| Reprojection, mean | 0.34 px | 0.30 px | |
| Normalised gyro / accel residuals, mean | 1.05 / 1.05 | 0.98 / 0.96 | |

**Final (mean of the clips):** camera optical centre at **(-0.0199, 0.2043, 0.0121) m in `imu_link`**, 206 mm from
the chip; **`t_imu = t_cam - 22.32 ms`**, i.e. camera stamps run about 22 ms late relative to the IMU.
**Uncertainty:** rotation about 0.2 deg and time shift about 0.3 ms (clip agreement); translation about ±4 mm (see
below).

- **Repeatable:** re-running Kalibr on the same clip gives identical output.
- **Factory intrinsics fit the images:** with the unfiltered-noise setting, reprojection 0.30/0.28 px against
  0.285/0.273 px when Kalibr fitted its own intrinsics to the same images (1-5 % worse). With the final setting it is
  0.32 px, because the IMU now carries more weight relative to the camera.
- **Time shift:** each clip started the camera from scratch and the offset agreed within 0.2 ms, so it held across
  two camera restarts within one boot; across reboots and across robots it is untested.

### IMU noise setting (comparison, tested)

The same clips with the same factory camera, three IMU noise settings:

| IMU noise given to Kalibr | Camera in IMU frame, mean (mm) | Time shift | Clip agreement | Normalised residuals gyro / accel |
|---|---|---|---|---|
| Unfiltered in-operation (1.14e-3 / 2.85e-2) | (-18.5, 206.6, 15.6) | -22.35 ms | 0.31 deg / 1.7 mm / 0.17 ms | 0.16 / 0.17 |
| Filtered, from the 8 h recording (8.43e-5 / 3.15e-3) | (-20.2, 204.0, 10.2) | -22.33 ms | 0.21 deg / 3.5 mm / 0.27 ms | 1.34 / 1.50 |
| **Filtered, residual-matched (1.14e-4 / 4.7e-3), final** | **(-19.9, 204.3, 12.1)** | **-22.32 ms** | **0.19 deg / 2.9 mm / 0.27 ms** | **1.02 / 1.01** |

- Rotation and time shift barely depend on the setting (at most 0.08 deg and 0.03 ms from the final).
- The translation moves by up to 4.4 mm, mostly in z, so it is known to about ±4 mm. Hand-held calibration
  constrains the lever arm less well than the rotation.
- The unfiltered values told Kalibr the IMU was about 6x noisier than it was in this (filtered) data; the first
  push (59dfeac) used them. The filtered values from the static recording are slightly optimistic because hand-held
  motion adds some vibration; matching the residuals corrects that.

### Why factory intrinsics, not Kalibr's (comparison, tested)

The same clips were first run with intrinsics estimated by Kalibr (kept in `comparison_kalibr_intrinsics/`):

- **Not repeatable.** Per clip, fx came out 382.7 and 393.5 (2.8 % apart, well outside Kalibr's stated
  uncertainty); estimated from both clips together it came out 386.9, and 389.6 on a re-run of the identical command
  (Kalibr's camera calibrator filters outliers in batches). The focal length scales the lever arm: swapping camera
  files between clips moved the translation by about 1 cm, and the re-run moved it by 2-3 mm.
- **Inconsistent with the dataset.** Users get the factory `camera_info`. Kalibr's principal point (cx 322.7 vs
  320.0) tilts the estimated rotation by 0.34 deg relative to the factory result; translation and time shift differ by
  only 1 mm and 0.03 ms.
- Kalibr's radtan model has no k3, so the factory coefficients cannot be passed directly; undistorting the images
  first and declaring a zero-distortion pinhole with the factory K is equivalent.

## What else went wrong on the way (and is now handled)

- **Grid too far.** Clip 1 was held 0.3-0.8 m away: the 33 mm tags were ~25 px wide at the D455's ~90 deg colour
  FOV and only about half the frames had >= 4 tags (median 4 of 48). It is kept on the robot as a spare and not
  used. Hold the camera 25-35 cm away.
- **Lidar detection picked hand motion.** On moving data the first run took the 17.3 Hz line for the 3rd harmonic of
  5.85 Hz and notched 4.8-6.9 and 10.6-12.8 Hz, i.e. real motion. `kalibr_prepare.py` now flattens the spectrum
  below 10 Hz before detection and refuses any notch band below 10 Hz. With that, the line was found at
  17.27 / 17.38 Hz.
- **Camera swaps change the factory intrinsics.** agv111 had D455 224223133587 until at least 2026-11-09 (fx 384.92)
  and has 234222301401 now (fx 385.45). Always take `camera_info` from the same serial as the clips; the recorder
  now saves it in the clip.
- **arm64 Docker.** `cv_bridge` fails to load unless `cv2` is imported first; handled by `sitecustomize.py`.
- **`set -u` and ROS setup files.** The first `kalibr_record.sh` run exited at `source setup.bash`; fixed.

## Caveats and open items

- **No end-to-end check yet.** The two clips agree; that shows repeatability, not correctness in use. Next: a
  MoCap-tracked drive on agv111 with VINS-Fusion/OpenVINS against ground truth (also the first test of the IMU while
  driving).
- **Raw `/imu` in the dataset still contains the lidar line** (~17.3 Hz and harmonics). Disclose it and ship the
  filter; the calibration used notch-filtered IMU.
- **Per robot and per camera.** The transform depends on how each board is mounted, so every robot with an external
  IMU needs its own run, and a camera swap or remount needs a new one. The time offset might be the same fleet-wide
  (it comes from the camera pipeline), untested.
- The `/camera/color/camera_info` recording added to `kalibr_record.sh` on 2026-11-23 has not yet run on a robot;
  the `--factory` path that reads it was tested on a clip with `camera_info` added offline.
