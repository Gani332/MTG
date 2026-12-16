#!/usr/bin/env bash
# slam_toolbox_run.sh <job_dir> <rate> <domain_id>: offline SLAM Toolbox mapping in swarmslam.sif.
set -o pipefail
JOB=$1
RATE=${2:-1.0}
DOMAIN_ID=${3:?usage: slam_toolbox_run.sh job_dir rate domain_id}
# 20..67 only: below Linux's ephemeral port range (see ROS_DOMAIN_ID_BASE in adapters/slam_toolbox.py).
if ! [[ "$DOMAIN_ID" =~ ^[0-9]+$ ]] || (( DOMAIN_ID < 20 || DOMAIN_ID > 67 )); then
  echo "ROS_DOMAIN_ID must be an integer from 20 to 67" >&2
  exit 2
fi
. /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID="$DOMAIN_ID"
export ROS_LOG_DIR=$JOB/ros_logs
cd "$JOB"
rm -rf "$JOB/bag"
rm -f "$JOB/map_to_odom.json"
python3 "$(dirname "$0")/slam_toolbox_stream_to_rosbag2.py" "$JOB/ros_input" "$JOB/bag" > convert.log 2>&1 || {
  echo "rosbag conversion failed"; cat convert.log; exit 1;
}
rm -f "$JOB/ros_input/input.mcap"

EXPORT="$JOB/slam_toolbox_export_graph"
ROS_INC=$(for d in /opt/ros/humble/include/*/; do printf -- '-I%s ' "$d"; done)   # Humble: one dir per package
# shellcheck disable=SC2086
g++ -O2 -std=c++17 -o "$EXPORT" "$(dirname "$0")/slam_toolbox_export_graph.cc" -I/opt/ros/humble/include $ROS_INC \
  -I/usr/include/eigen3 -L/opt/ros/humble/lib -Wl,-rpath,/opt/ros/humble/lib \
  -lkartoSlamToolbox -lrclcpp -lrcutils -lboost_serialization -lboost_thread -ltbb \
  > build_export.log 2>&1 || { echo "pose-graph exporter build failed"; cat build_export.log; exit 1; }

SLAM_NODE="$(ros2 pkg prefix slam_toolbox)/lib/slam_toolbox/sync_slam_toolbox_node"
[ -x "$SLAM_NODE" ] || { echo "SLAM Toolbox executable not found: $SLAM_NODE"; exit 1; }
"$SLAM_NODE" --ros-args -r __node:=slam_toolbox \
  --params-file "$JOB/slam_toolbox.yaml" > node.log 2>&1 &
NODE=$!
python3 "$(dirname "$0")/slam_toolbox_capture_tf.py" "$JOB/map_to_odom.json" \
  "$JOB/base_to_laser.json" > capture.log 2>&1 &
CAPTURE=$!
cleanup() {
  stop_process "$NODE" || true
  stop_process "$CAPTURE" || true
}
stop_process() {
  local pid=$1 state
  kill -INT "$pid" 2>/dev/null || { wait "$pid" 2>/dev/null || true; return 0; }
  for _ in $(seq 1 10); do
    state=$(ps -o stat= -p "$pid" 2>/dev/null || true)
    case "$state" in Z*|'') wait "$pid" 2>/dev/null || true; return 0;; esac
    sleep 1
  done
  kill -TERM "$pid" 2>/dev/null || true
  wait "$pid" 2>/dev/null || true
  return 1
}
trap cleanup EXIT
sleep 4
kill -0 "$NODE" 2>/dev/null || { echo "SLAM Toolbox node exited during startup"; tail -40 node.log; exit 1; }
ros2 bag play "$JOB/bag" --clock --rate "$RATE" > play.log 2>&1
PLAY=$?
# Final (loop-closed) pose graph: save it via the node's serialize service and export every processed scan's time,
# corrected and odometric pose. The sync node may still be working through queued scans when playback ends, so
# save until the exported scan count stops changing.
rm -rf "$JOB/graph" && mkdir -p "$JOB/graph"
prev=-1; n=0; misses=0
for _ in $(seq 1 40); do
  sleep 3
  # A call that cannot reach the node used to wait forever (8 Dec: S3B agv106 hung 80 min on a dead DDS domain).
  # Give each call 60 s and stop after 3 unreachable calls in a row, so the job fails instead of blocking the run.
  if ! timeout 60 ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
    "{filename: '$JOB/graph/final'}" >> serialize.log 2>&1; then
    misses=$((misses + 1)); echo "serialize_map call failed or timed out ($misses in a row)" >> serialize.log
    (( misses >= 3 )) && break
    continue
  fi
  misses=0
  "$EXPORT" "$JOB/graph/final.posegraph" "$JOB/graph_nodes.csv" >> serialize.log 2>&1 || continue
  n=$(($(wc -l < "$JOB/graph_nodes.csv") - 1))
  [ "$n" -gt 0 ] && [ "$n" -eq "$prev" ] && break
  prev=$n
done
echo "graph export: $n scans (previous save $prev)" >> serialize.log
stop_process "$NODE" || { echo "SLAM Toolbox node did not stop on SIGINT"; exit 1; }
stop_process "$CAPTURE" || { echo "TF capture did not stop on SIGINT"; exit 1; }
trap - EXIT
if [ "$PLAY" -ne 0 ]; then
  echo "ros2 bag play exit $PLAY"; tail -40 play.log; exit "$PLAY"
fi
if [ ! -s "$JOB/map_to_odom.json" ]; then
  echo "TF capture failed"; cat capture.log; tail -40 node.log; exit 1
fi
if [ ! -s "$JOB/graph_nodes.csv" ] || [ "$n" -le 0 ] || [ "$n" -ne "$prev" ]; then
  echo "final pose-graph export failed or did not settle"; tail -20 serialize.log; exit 1
fi
echo "slam_toolbox complete"
