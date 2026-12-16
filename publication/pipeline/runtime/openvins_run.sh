#!/usr/bin/env bash
# openvins_run.sh <vio_dir> <job_dir> <rate>: OpenVINS (ov_msckf v2.7, ROS 2) on one robot's prepared VIO input.
# Runs INSIDE swarmslam.sif (ROS 2 Humble). Needs OV_WS (built workspace). Isolated ROS domain, localhost only.
# Writes <job_dir>/ov_estimate.txt (save_total_state) and node/play logs.
set -o pipefail
VIO=$1; JOB=$2; RATE=${3:-1.0}
. /opt/ros/humble/setup.bash
. "$OV_WS/install/setup.bash"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-$(( (RANDOM % 18) + 215 ))}  # 215..232: above Linux's ephemeral ports
export ROS_LOG_DIR=$JOB/ros_logs
cd "$JOB"
rm -rf bag && python3 "$(dirname "$0")/stream_to_rosbag2.py" "$VIO" bag > convert.log 2>&1 || { echo "bag conversion failed"; exit 1; }
setsid ros2 run ov_msckf run_subscribe_msckf --ros-args -p config_path:="$JOB/config/estimator_config.yaml" \
  -p verbosity:=INFO -p save_total_state:=true \
  -p filepath_est:="$JOB/ov_estimate.txt" -p filepath_std:="$JOB/ov_estimate_std.txt" > node.log 2>&1 &
NODE=$!   # setsid: the launcher and the estimator it starts share process group $NODE (signals go to the group;
          # signalling the launcher alone left one estimator alive per job, found 9 Dec)
sleep 6
ros2 bag play bag --rate "$RATE" > play.log 2>&1
PLAY=$?
sleep 4
kill -INT -- -$NODE 2>/dev/null
for _ in $(seq 1 20); do kill -0 $NODE 2>/dev/null || break; sleep 1; done
kill -0 $NODE 2>/dev/null && { echo "node did not stop on SIGINT"; kill -TERM -- -$NODE; }
echo "play_exit $PLAY"
[ -s ov_estimate.txt ] || { echo "no ov_estimate.txt"; tail -20 node.log; exit 1; }
