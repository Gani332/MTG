# Original LiDAR mount and replay check

The original chassis assembly gives the nominal position of the X2L scanner. The scripts below check beam direction offline. The original bags retain the transforms published at acquisition.

## Geometry

The input was the original `Assembly.step`, SHA-256 `25fd3e746bd4f750a2f1a604d534893bbce9be30889193abe7897eb71896c0ae`. The four wheel centres define the chassis midpoint in plan. The original mounting convention puts the D455 on the negative x side. Thirty concentric cylindrical surfaces on the X2L rotor give the scanner axis at x = −65.26 mm and y = −0.13 mm in that frame. The 100 mm scan height and level scan plane come from the recorded static transform. The rotor alone cannot determine the zero angle of the first beam. No optical-centre survey or measurement of individual print tolerances is available from this calculation.

To reproduce the extraction, run `read_original_mount.py /path/to/Assembly.step` using FreeCAD's Python with the FreeCAD libraries on its import path. The STEP import can also write progress messages to the console. The resulting geometry is in [original_mount.json](original_mount.json).

## Recorded check

The training interval covered the first 180 seconds after release and the held-out interval covered the next 180. Within each interval, non-overlapping scan pairs had at least 4.5 cm of odometry translation or 0.12 rad of rotation. We projected the later scan into the earlier frame and measured the distance to nearby segments between neighbouring returns. Distances were capped at 120 mm and averaged within each pair, with one vote per pair. The check compares two possible directions for the first beam at the same CAD position. The metric includes odometry error, scan timing, moving objects and incomplete returns.

## Reproduction from bags

Use a Python environment with NumPy, SciPy, rosbags and its MCAP decompression dependencies. The first argument is a robot's bag directory, which is `raw_data/<recording>/<robot>/sensors` on the data store. The second is a run directory holding that session's MoCap recording (`source.mcap`) and a `manifest.json` with the release epoch (`record_release_epoch`) and each robot's marker heading (`offset_deg`). These MoCap recordings are not on the data store, so the check can only be repeated with the original capture files. The two runs used are S4-04-02 (`6dfe1edb92b1`) and S4-02-02 (`ab51b7200298`):

```sh
python3 evaluate_mount.py "$STORE/raw_data/S4/N4/2026-12-11_4robots_run2/agv101/sensors" /path/to/6dfe1edb92b1 > four-agv101.json
python3 evaluate_mount.py "$STORE/raw_data/S4/N2/2026-12-11_2robots_run2/agv101/sensors" /path/to/ab51b7200298 --independent four-agv101.json
```

Each output includes the transformation from the laser frame to the chassis frame and the composed transformation from laser to colour optical coordinates. For a column vector, apply `p_color = color_optical_from_laser_nominal @ p_laser` with homogeneous coordinates. When also using an external IMU, the separate per-robot camera–IMU calibration must match the run's installation. No fleet-wide six-axis survey is implied.
