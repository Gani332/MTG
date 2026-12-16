#!/usr/bin/env bash
# imu_allan_record.sh [hours] [rate_hz]: static recording of the external IMU for Allan-variance analysis.
#
# Runs only ext_imu_node and a /imu recorder (no camera, base or lidar driver; the lidar motor still spins on
# the myAGV 2023 because it has no software off switch). Logs Pi temperature, throttling and load every 60 s
# next to the bag, and stops by itself after <hours> (SIGINT to the recorder, then the node).
#
# Before starting: robot on a solid floor, nobody touching it, nothing else recording, motors idle. Start it
# detached so it survives the SSH session, e.g.
#   nohup ~/slam_project/scripts/calibration/imu_allan_record.sh 8 >/dev/null 2>&1 &
# Then copy the bag to a workstation and run scripts/calibration/imu_allan.py there (never on the Pi).
# 8 h at 208 Hz is ~2.2 GB of MCAP.
set -u
H=${1:-8}
RATE=${2:-208}
REPO=${REPO:-$HOME/slam_project}
TS=$(date -u +%Y%m%d_%H%M%S)
D=$HOME/agv_data/allan_$TS
LOG=$HOME/agv_data/diagnostics/allan_$TS
mkdir -p "$HOME/agv_data/diagnostics"

die() { echo "imu_allan_record: $*" >&2; exit 1; }
grep -qx ism330dhcx_gyro /sys/bus/iio/devices/iio:device*/name 2>/dev/null || die "external IMU (ism330dhcx_gyro) not found"
need_kb=$(( (H * 300 + 2048) * 1024 ))   # ~280 MB/h plus 2 GB headroom
free_kb=$(df -Pk "$HOME/agv_data" | awk 'NR==2 {print $4}')
[ "$free_kb" -gt "$need_kb" ] || die "only $((free_kb / 1024)) MB free, need $((need_kb / 1024)) MB"
pgrep -f '[r]os2 bag record' >/dev/null && die "another ros2 bag recorder is running"
pgrep -f '[e]xt_imu_node' >/dev/null && die "ext_imu_node is already running"

source /opt/ros/humble/setup.bash
source "$REPO/agv2_ws/install/setup.bash"
export ROS_LOCALHOST_ONLY=1

setsid ros2 run agv_bringup ext_imu_node --ros-args -p rate_hz:="${RATE}.0" > "$LOG.node.log" 2>&1 < /dev/null &
NP=$!
sleep 8
setsid ros2 bag record -s mcap --qos-profile-overrides-path "$REPO/configs/rosbag2_sensor_qos.yaml" \
  -o "$D" /imu > "$LOG.rec.log" 2>&1 < /dev/null &
RP=$!
echo "$(date -u +%FT%TZ) start: node $NP recorder $RP bag $D hours $H rate $RATE" > "$LOG.status"

END=$(( $(date +%s) + H * 3600 ))
while [ "$(date +%s)" -lt "$END" ]; do
  echo "$(date -u +%T) $(vcgencmd measure_temp | cut -d= -f2) $(vcgencmd get_throttled | cut -d= -f2) load $(cut -d' ' -f1 /proc/loadavg)" >> "$LOG.temp.log"
  if ! kill -0 "$RP" 2>/dev/null || ! kill -0 "$NP" 2>/dev/null; then
    echo "$(date -u +%FT%TZ) a process died early" >> "$LOG.status"
    break
  fi
  sleep 60
done
kill -INT -- -"$RP" 2>/dev/null
for _ in $(seq 1 30); do kill -0 "$RP" 2>/dev/null || break; sleep 1; done
kill -INT -- -"$NP" 2>/dev/null
for _ in $(seq 1 15); do kill -0 "$NP" 2>/dev/null || break; sleep 1; done
cp "$LOG.temp.log" "$D/" 2>/dev/null
echo "$(date -u +%FT%TZ) stopped; bag $(du -sh "$D" | cut -f1)" >> "$LOG.status"
