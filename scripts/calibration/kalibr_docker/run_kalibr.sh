#!/usr/bin/env bash
# run_kalibr.sh <workdir> <bagA> <bagB>: Kalibr camera-to-external-IMU calibration for one robot, on a workstation.
#
# <bagA>/<bagB> are bag names without .bag, as written by kalibr_prepare.py into <workdir>, which also holds
# aprilgrid.yaml (measured tagSize) and imu.yaml (the robot's <robot>_kalibr_imu.yaml).
#
# Factory mode (default, used for the published calibration): when kalibr_prepare.py --factory wrote
# <bag>-camchain.yaml next to each bag, the camera is held at its factory intrinsics and only the transform and the
# time shift are estimated. Deterministic (re-runs are identical) and consistent with the camera_info the dataset
# ships.
#
# Comparison mode (no camchain files): intrinsics are estimated by Kalibr from both clips' images together, then the
# transform per clip. Kalibr's intrinsics vary run to run (fx 386.9 vs 389.6 on agv111), so use only to compare.
#
# Outputs: <workdir>/<bag>-results-imucam.txt, -camchain-imucam.yaml, -report-imucam.pdf (comparison mode: in
# <workdir>/joint/). Compare the two clips before accepting (calibration/ext_imu/kalibr.md).
set -euo pipefail
W=$(cd "$1" && pwd); A=$2; B=$3
HERE=$(cd "$(dirname "$0")" && pwd)
for f in "$A.bag" "$B.bag" aprilgrid.yaml imu.yaml; do
  [ -f "$W/$f" ] || { echo "missing $W/$f" >&2; exit 1; }
  # only <workdir> is mounted into the container, so a symlink to elsewhere does not resolve there
  [ -L "$W/$f" ] && { echo "$W/$f is a symlink; copy the file into $W instead" >&2; exit 1; }
done

if [ -f "$W/$A-camchain.yaml" ] && [ -f "$W/$B-camchain.yaml" ]; then
  echo "factory mode: camera held at the intrinsics in $A-camchain.yaml / $B-camchain.yaml"
  docker run --rm -v "$W":/data -v "$HERE":/pyfix:ro -e A="$A" -e B="$B" --entrypoint /bin/bash kalibr:slim -c '
set -e
source /catkin_ws/devel/setup.bash
export PYTHONPATH=/pyfix:$PYTHONPATH MPLBACKEND=Agg
cd /data
for c in "$A" "$B"; do
  rosrun kalibr kalibr_calibrate_imu_camera --bag $c.bag --cam $c-camchain.yaml --imu imu.yaml \
    --target aprilgrid.yaml --dont-show-report > $c.imucam.log 2>&1
  echo "$c done"
done' 2>&1 | grep -v "Gdk\|init server\|^$"
  grep -H -A1 "timeshift" "$W/$A-results-imucam.txt" "$W/$B-results-imucam.txt"
  # Normalised IMU residuals: ~1 means imu.yaml's noise matches this data. Otherwise scale the gyro/accel noise
  # densities by these values and re-run (calibration/ext_imu/kalibr.md, step 7).
  for c in "$A" "$B"; do
    echo "$c normalised residuals: $(grep -E '^(Gyroscope|Accelerometer) error \(imu0\):' "$W/$c-results-imucam.txt" \
      | sed -E 's/ error \(imu0\): +mean ([0-9.]+).*/ \1/' | tr '\n' ' ')"
  done
  exit 0
fi

echo "comparison mode (no <bag>-camchain.yaml): Kalibr estimates intrinsics; NOT repeatable run to run" >&2
python3 - "$W" "$A" "$B" <<'EOF'
import sys
from pathlib import Path
from rosbags.rosbag1 import Reader, Writer
W, names = Path(sys.argv[1]), sys.argv[2:]
out = W / "both_clips_images.bag"
if out.exists():
    out.unlink()
with Writer(out) as w:
    conn = None
    for n in names:
        with Reader(W / f"{n}.bag") as r:
            cs = [c for c in r.connections if c.topic == "/camera/color/image_raw"]
            if conn is None:
                conn = w.add_connection(cs[0].topic, cs[0].msgtype, msgdef=cs[0].msgdef.data, md5sum=cs[0].digest)
            for c, t, raw in r.messages(connections=cs):
                w.write(conn, t, raw)
print("wrote", out)
EOF

docker run --rm -v "$W":/data -v "$HERE":/pyfix:ro -e A="$A" -e B="$B" --entrypoint /bin/bash kalibr:slim -c '
set -e
source /catkin_ws/devel/setup.bash
export PYTHONPATH=/pyfix:$PYTHONPATH MPLBACKEND=Agg KALIBR_MANUAL_FOCAL_LENGTH_INIT=1
cd /data
rosrun kalibr kalibr_calibrate_cameras --bag both_clips_images.bag --topics /camera/color/image_raw \
  --models pinhole-radtan --target aprilgrid.yaml --bag-freq 4 --dont-show-report > intrinsics.log 2>&1
mkdir -p joint
for c in "$A" "$B"; do
  ln -sf ../$c.bag joint/$c.bag
  (cd joint && rosrun kalibr kalibr_calibrate_imu_camera --bag $c.bag --cam ../both_clips_images-camchain.yaml \
     --imu ../imu.yaml --target ../aprilgrid.yaml --dont-show-report > $c.log 2>&1)
  echo "$c done"
done' 2>&1 | grep -v "Gdk\|init server\|^$"
grep -A1 "timeshift" "$W"/joint/*-results-imucam.txt
