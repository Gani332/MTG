#!/usr/bin/env bash
# kalibr_record.sh [seconds] [label]: record one hand-held clip for Kalibr camera-to-external-IMU calibration.
#
# Starts the same bringup a dataset session uses (so colour timestamps are produced the way they are in the data),
# with the external IMU on, the D455 IMU off, and the base listening on a dummy command topic so nothing can drive.
# Records the raw colour image and /imu for <seconds> (default 90), then stops everything with SIGINT
# (never SIGKILL: a killed RealSense node leaves depth unable to start until a hardware reset).
#
# Procedure (Riyaadh's checklist, 20 Nov): AprilGrid flat and fixed on a wall, motors off, robot held by hand.
# Hold still ~5 s, then move smoothly through left/right, up/down, near/far, roll, pitch and yaw while keeping most
# of the grid in view, then hold still ~5 s. Do two independent clips and check that Kalibr agrees between them.
#
# Optional: EXPOSURE=<value> turns colour auto-exposure off and sets rgb_camera.exposure (RealSense units) to cut
# motion blur. Leave it unset to match dataset sessions (auto-exposure), which also keeps the time offset
# representative of the data.
#
# Then copy the bag to a workstation and run scripts/calibration/kalibr_prepare.py (notch-filters the lidar line
# out of /imu and writes a ROS1 bag for Kalibr). Never analyse on the Pi.
set -u
DUR=${1:-90}
LABEL=${2:-clip}
REPO=${REPO:-$HOME/slam_project}
TS=$(date -u +%Y%m%d_%H%M%S)
D=$HOME/agv_data/kalibr_${LABEL}_$TS
LOG=$HOME/agv_data/diagnostics/kalibr_${LABEL}_$TS
mkdir -p "$HOME/agv_data/diagnostics"

die() { echo "kalibr_record: $*" >&2; exit 1; }
grep -qx ism330dhcx_gyro /sys/bus/iio/devices/iio:device*/name 2>/dev/null || die "external IMU (ism330dhcx_gyro) not found"
free_kb=$(df -Pk "$HOME/agv_data" | awk 'NR==2 {print $4}')
need_kb=$(( (DUR * 16 + 2048) * 1024 ))   # raw 640x480 rgb8 at 15 Hz is ~14 MB/s, plus 2 GB headroom
[ "$free_kb" -gt "$need_kb" ] || die "only $((free_kb / 1024)) MB free, need $((need_kb / 1024)) MB"
pgrep -f '[r]os2 bag record' >/dev/null && die "another ros2 bag recorder is running"
pgrep -f '[b]ringup.launch.py' >/dev/null && die "bringup is already running"
pgrep -f '[e]xt_imu_node' >/dev/null && die "ext_imu_node is already running"

set +u   # ROS setup files read unset variables
source /opt/ros/humble/setup.bash
source "$REPO/agv2_ws/install/setup.bash"
set -u
export ROS_LOCALHOST_ONLY=1

stop_group() {  # SIGINT a process group and wait up to $2 s
  kill -INT -- -"$1" 2>/dev/null
  for _ in $(seq 1 "$2"); do kill -0 "$1" 2>/dev/null || return 0; sleep 1; done
  echo "kalibr_record: pid $1 still running after SIGINT; leaving it (do not SIGKILL the camera)" >&2
}

echo "starting bringup (log $LOG.bringup.log)"
setsid ros2 launch agv_bringup bringup.launch.py \
  agv_imu_source:=none agv_ext_imu:=true initial_reset:=true \
  agv_cmd_vel_topic:=/kalibr_no_cmd_vel \
  > "$LOG.bringup.log" 2>&1 < /dev/null &
BP=$!
trap 'stop_group "$BP" 40; exit 130' INT TERM

COLOR=/camera/color/image_raw
ok=0
for _ in $(seq 1 60); do
  sleep 2
  t=$(ros2 topic list 2>/dev/null)
  if echo "$t" | grep -qx "$COLOR" && echo "$t" | grep -qx /imu; then
    timeout 8 ros2 topic echo --once "$COLOR" sensor_msgs/msg/Image --no-arr >/dev/null 2>&1 \
      && timeout 5 ros2 topic echo --once /imu >/dev/null 2>&1 && { ok=1; break; }
  fi
done
[ "$ok" = 1 ] || { stop_group "$BP" 40; die "colour or /imu not publishing after 120 s; see $LOG.bringup.log"; }

if [ -n "${EXPOSURE:-}" ]; then
  CAM=$(ros2 node list 2>/dev/null | grep -m1 '/camera$\|/camera/camera$')
  ros2 param set "$CAM" rgb_camera.enable_auto_exposure false
  ros2 param set "$CAM" rgb_camera.exposure "$EXPOSURE"
  ros2 param get "$CAM" rgb_camera.exposure | tee "$LOG.exposure"
fi

echo "streams up. Recording ${DUR} s starts in 5 s: hold the robot still."
sleep 5
setsid ros2 bag record -s mcap --qos-profile-overrides-path "$REPO/configs/rosbag2_sensor_qos.yaml" \
  -o "$D" "$COLOR" /camera/color/camera_info /imu > "$LOG.rec.log" 2>&1 < /dev/null &
RP=$!
echo "$(date -u +%FT%TZ) RECORDING ${DUR} s -> $D (hold still 5 s, move, hold still 5 s)"
END=$(( $(date +%s) + DUR ))
while [ "$(date +%s)" -lt "$END" ]; do
  kill -0 "$RP" 2>/dev/null || { echo "recorder died early; see $LOG.rec.log" >&2; break; }
  sleep 1
done
stop_group "$RP" 30
echo "$(date -u +%FT%TZ) recording stopped; stopping bringup"
stop_group "$BP" 40
trap - INT TERM
ros2 bag info "$D" 2>/dev/null | grep -E 'Duration|Messages|Topic' | tee "$LOG.info"
echo "bag: $D ($(du -sh "$D" | cut -f1))"
