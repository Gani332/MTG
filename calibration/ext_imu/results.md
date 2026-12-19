# External IMU calibration record

One row per analysed static recording, updated by `scripts/calibration/imu_allan.py` (it replaces the row with the
same robot and recording start, and adds new ones). Method, caveats and how to record: [noise.md](noise.md).
Per-robot files: `<robot>/allan_<date>/`. The registry key `imu_noise` names the noise model each robot uses.

- **N sensor**: white noise density from the PSD floor at 1-8 Hz (below the lidar vibration). Gyro rad/s/sqrt(Hz),
  accel m/s^2/sqrt(Hz), axes x / y / z.
- **N in operation**: total per-sample scatter including vibration; worst axis; `<robot>_kalibr_imu.yaml` uses it
  (for unfiltered data).
- **N in operation, lines filtered**: the same after notching the lidar line; `<robot>_kalibr_imu_filtered.yaml`
  uses it as the starting point for calibration on filtered data.
- **B**: bias instability (gyro rad/s, accel m/s^2). **K**: rate / accel random walk; `<=` marks an upper bound
  (the +1/2 slope was not reached within the bag), so longer bags can tighten it.
- Bags differ in length: B and K are only resolved up to about duration/9, so compare rows with the duration in mind.

| Robot | Recorded (UTC) | Bag duration (h) | Rate (Hz) | Gyro N sensor | Accel N sensor | Gyro N in operation (worst) | Accel N in operation (worst) | Gyro / Accel N in operation, lines filtered (worst) | Gyro B | Accel B | Gyro K | Accel K | Vibration line (Hz) | Conditions | Analysed (UTC) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| agv100 | 2026-11-26 19:55 | 8.01 | 220.4 | 9.94e-05 / 8.97e-05 / 7.68e-05 | 4.74e-04 / 4.50e-04 / 5.20e-04 | 2.89e-03 | 5.28e-02 | 7.34e-05 / 1.42e-03 | 3.46e-05 / 1.48e-05 / 2.10e-05 | 4.26e-04 / 4.25e-04 / 4.11e-04 | <=9.78e-07 / 6.29e-07 / <=6.84e-07 | <=1.85e-05 / <=1.28e-05 / <=1.98e-05 | 17.54-17.94 | stationary, lidar spinning; eight-hour fleet Allan capture | 2026-11-27 10:12 |
| agv101 | 2026-11-26 19:55 | 8.01 | 222.0 | 1.02e-04 / 9.04e-05 / 7.07e-05 | 4.67e-04 / 4.41e-04 / 5.16e-04 | 1.12e-03 | 2.65e-02 | 8.35e-05 / 1.85e-03 | 1.44e-05 / 9.37e-06 / 1.27e-05 | 4.33e-04 / 4.13e-04 / 4.79e-04 | 5.61e-07 / <=2.85e-07 / <=3.01e-07 | <=1.20e-05 / <=1.47e-05 / <=9.74e-06 | 17.45-17.59 | stationary, lidar spinning; eight-hour fleet Allan capture | 2026-11-27 10:16 |
| agv103 | 2026-11-27 11:00 | 7.07 | 220.0 | 1.02e-04 / 8.59e-05 / 6.83e-05 | 4.49e-04 / 4.36e-04 / 5.05e-04 | 1.88e-03 | 3.47e-02 | 9.89e-05 / 1.75e-03 | 5.52e-05 / 2.78e-05 / 1.82e-05 | 4.33e-04 / 4.31e-04 / 7.08e-04 | <=1.25e-06 / <=9.95e-07 / <=5.58e-07 | <=1.95e-05 / <=2.99e-05 / 3.09e-05 | 16.94-17.35 | stationary 8 h, lidar spinning, lab (27 Nov, recorded by Riyaadh) | 2026-11-30 11:25 |
| agv105 | 2026-12-09 19:00 | 8.00 | 221.9 | 8.42e-05 / 7.89e-05 / 6.33e-05 | 4.86e-04 / 4.52e-04 / 5.12e-04 | 2.77e-03 | 5.27e-02 | 9.43e-05 / 4.03e-03 | 3.96e-05 / 5.03e-05 / 1.63e-05 | 6.68e-04 / 8.81e-04 / 4.32e-03 | <=9.87e-07 / <=1.33e-06 / <=7.68e-07 | <=2.23e-05 / <=2.02e-05 / <=1.11e-04 | 17.87-17.98 | stationary 8 h static capture 9-10 Dec, lidar spinning | 2026-12-10 11:46 |
| agv106 | 2026-11-26 19:55 | 8.01 | 221.2 | 9.45e-05 / 8.82e-05 / 6.56e-05 | 4.66e-04 / 4.51e-04 / 5.21e-04 | 5.40e-04 | 1.36e-02 | 8.10e-05 / 1.45e-03 | 3.07e-05 / 1.27e-05 / 1.24e-05 | 4.00e-04 / 4.09e-04 / 5.88e-04 | <=7.33e-07 / <=4.60e-07 / <=2.53e-07 | <=1.09e-05 / <=1.33e-05 / <=1.31e-05 | 17.39-17.53 | stationary, lidar spinning; eight-hour fleet Allan capture | 2026-11-27 10:28 |
| agv109 | 2026-11-27 10:58 | 7.11 | 219.1 | 1.15e-04 / 1.01e-04 / 6.95e-05 | 4.89e-04 / 4.69e-04 / 5.59e-04 | 2.28e-03 | 4.29e-02 | 8.96e-05 / 1.55e-03 | 1.87e-05 / 2.00e-05 / 9.10e-06 | 3.48e-04 / 3.96e-04 / 3.98e-04 | 7.71e-07 / <=5.28e-07 / <=3.00e-07 | <=7.51e-06 / <=8.53e-06 / <=9.33e-06 | 17.87-17.95 | stationary 8 h, lidar spinning, lab (27 Nov, recorded by Riyaadh) | 2026-12-02 23:19 |
| agv110 | 2026-11-27 10:59 | 7.09 | 218.7 | 9.60e-05 / 8.89e-05 / 7.37e-05 | 4.63e-04 / 4.59e-04 / 5.00e-04 | 3.76e-04 | 6.74e-03 | 7.84e-05 / 1.66e-03 | 2.94e-05 / 1.24e-05 / 3.58e-05 | 4.44e-04 / 4.64e-04 / 5.97e-04 | <=6.36e-07 / <=2.67e-07 / <=8.73e-07 | 6.22e-05 / <=1.93e-05 / <=1.40e-05 | 17.62-17.70 | stationary 8 h, lidar spinning, lab (27 Nov, recorded by Riyaadh) | 2026-11-30 11:43 |
| agv111 | 2026-11-21 01:04 | 8.01 | 217.6 | 1.03e-04 / 8.47e-05 / 7.31e-05 | 4.61e-04 / 4.56e-04 / 5.20e-04 | 1.14e-03 | 2.85e-02 | 8.43e-05 / 3.15e-03 | 1.37e-05 / 1.43e-05 / 2.46e-05 | 4.23e-04 / 4.26e-04 / 3.99e-04 | <=3.55e-07 / <=4.67e-07 / <=7.86e-07 | <=1.82e-05 / <=2.18e-05 / <=1.76e-05 | 17.51-17.83 | off-site, robot at rest on the floor, base idle, lidar spinning | 2026-11-23 18:18 |
| agv111 | 2026-11-26 19:55 | 8.01 | 217.6 | 1.03e-04 / 8.37e-05 / 7.26e-05 | 4.59e-04 / 4.50e-04 / 5.20e-04 | 4.49e-04 | 1.52e-02 | 8.74e-05 / 3.17e-03 | 1.28e-05 / 1.26e-05 / 2.68e-05 | 3.94e-04 / 4.13e-04 / 4.91e-04 | <=4.07e-07 / <=3.60e-07 / <=7.00e-07 | <=1.44e-05 / <=1.50e-05 / <=1.30e-05 | 17.51-17.85 | stationary, lidar spinning; eight-hour fleet Allan capture | 2026-11-27 10:41 |
| agv112 | 2026-11-26 19:55 | 8.01 | 220.4 | 1.08e-04 / 1.03e-04 / 7.13e-05 | 4.79e-04 / 4.44e-04 / 5.33e-04 | 8.65e-04 | 1.59e-02 | 8.25e-05 / 2.07e-03 | 1.27e-05 / 2.30e-05 / 2.37e-05 | 4.48e-04 / 4.38e-04 / 5.40e-04 | <=2.57e-07 / <=5.24e-07 / <=5.68e-07 | <=1.36e-05 / <=1.46e-05 / <=1.29e-05 | 17.52-17.81 | stationary, lidar spinning; eight-hour fleet Allan capture | 2026-11-27 10:48 |
| agv114 | 2026-11-26 20:05 | 8.01 | 222.0 | 1.00e-04 / 8.76e-05 / 6.99e-05 | 4.63e-04 / 4.21e-04 / 4.70e-04 | 1.54e-03 | 3.09e-02 | 1.08e-04 / 3.43e-03 | 2.42e-05 / 2.11e-05 / 1.76e-05 | 4.42e-04 / 4.29e-04 / 6.74e-04 | <=7.81e-07 / 7.48e-07 / <=5.17e-07 | <=1.60e-05 / <=1.59e-05 / <=1.96e-05 | 17.97-18.24 | stationary, lidar spinning; eight-hour fleet Allan capture | 2026-11-27 10:52 |

## Camera-to-IMU (Kalibr)

The registry ([robots.json](../../publication/pipeline/robots.json), key `kalibr`) names the result each robot uses; the table lists those ten files. Each is the mean of the stated agreeing hand-held clips, solved with `kalibr_calibrate_imu_camera` using the camera's factory intrinsics, `/imu` notch-filtered for the lidar line, and filtered IMU noise scaled until Kalibr's normalised IMU residuals are about 1. The procedure is in [kalibr.md](kalibr.md); every clip's outputs are in the same folder as the registered file.

- **Camera in IMU frame**: position of `camera_color_optical_frame` in `imu_link`, in millimetres.
- **Time shift**: `t_imu = t_cam + shift`; negative means the camera stamps run late relative to the IMU.
- **Clip agreement**: rotation, translation and time-shift difference between the clips. Our working gates were 0.5°, a few millimetres and 2 ms; they are not a published standard.

| Robot | Registered result | Camera in IMU frame x / y / z (mm) | Time shift (ms) | Clip agreement (deg / mm / ms) | Clips |
|---|---|---|---:|---|---|
| AGV100 | [agv100/kalibr_20261127_clockfix/candidate_clip1_clip3.yaml](agv100/kalibr_20261127_clockfix/candidate_clip1_clip3.yaml) | 14.4 / 202.8 / 13.2 | -21.27 | 0.26 / 3.83 / 2.99 | 2 |
| AGV101 | [agv101/kalibr_20261127_rerun/candidate_clip1_clip2.yaml](agv101/kalibr_20261127_rerun/candidate_clip1_clip2.yaml) | -11.4 / 224.8 / -18.4 | -25.95 | 0.36 / 3.17 / 1.53 | 2 |
| AGV103 | [agv103/kalibr_20261130/candidate_targeted2_vertical.yaml](agv103/kalibr_20261130/candidate_targeted2_vertical.yaml) | -18.2 / 207.7 / -9.9 | -21.48 | 0.24 / 0.75 / 1.80 | 2 |
| AGV105 | [agv105/kalibr_20261201/candidate_clip1_clip2_trimStart10.yaml](agv105/kalibr_20261201/candidate_clip1_clip2_trimStart10.yaml) | -17.7 / 206.2 / -5.4 | -25.33 | 0.10 / 1.65 / 2.74 | 2 |
| AGV106 | [agv106/kalibr_20261130/candidate_4clips.yaml](agv106/kalibr_20261130/candidate_4clips.yaml) | -9.4 / 218.0 / -11.1 | -21.60 | 1.36 / 8.58 / 5.69 | 4 |
| AGV109 | [agv109/kalibr_20261130/candidate_clip3_vertical.yaml](agv109/kalibr_20261130/candidate_clip3_vertical.yaml) | -14.5 / 202.1 / -6.2 | -22.68 | 0.21 / 4.13 / 0.03 | 2 |
| AGV110 | [agv110/kalibr_20261130/candidate_clip1_clip2.yaml](agv110/kalibr_20261130/candidate_clip1_clip2.yaml) | -11.7 / 207.9 / -10.7 | -28.02 | 0.23 / 2.87 / 2.24 | 2 |
| AGV111 | [agv111/kalibr_20261123/T_cam_imu_agv111.yaml](agv111/kalibr_20261123/T_cam_imu_agv111.yaml) | -19.9 / 204.3 / 12.1 | -22.32 | 0.19 / 2.93 / 0.27 | 2 |
| AGV112 | [agv112/kalibr_20261125/candidate_clip1_clip2.yaml](agv112/kalibr_20261125/candidate_clip1_clip2.yaml) | -13.6 / 211.1 / -7.9 | -24.81 | 0.35 / 2.81 / 0.38 | 2 |
| AGV114 | [agv114/kalibr_20261130/candidate_clip1b_vertical.yaml](agv114/kalibr_20261130/candidate_clip1b_vertical.yaml) | -12.1 / 206.9 / -9.9 | -21.43 | 0.54 / 1.65 / 1.53 | 2 |

Notes:

- AGV100's IMU board is mounted upside down; its rotation contains the flip, which is why its x and z signs differ.
- AGV106 combines four clips from two days, so its agreement is the spread of four solutions and is wider than the others.
- AGV105 and AGV110 agree in time shift to 2.7 and 2.2 ms, just over the 2 ms gate; AGV114 agrees in rotation to 0.54°, just over 0.5°.
- AGV103's two 25 November clips agreed with each other but shared a bias in z; the registered result uses the 30 November clips with stronger tilt and vertical motion.
- Each file carries a `status` and sometimes a `caveat` written when it was solved, before it was registered. The files are pinned by SHA-256 in the preparation manifests, so they are left unchanged; the registry is the record of what is used.
- The effect of extrinsic errors on a visual-inertial estimate is measured in [extrinsic_sensitivity.md](extrinsic_sensitivity.md).
