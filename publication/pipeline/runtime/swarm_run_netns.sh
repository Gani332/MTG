#!/usr/bin/env bash
# swarm_run_netns.sh <data_dir> <out_dir> <n_agents> [max_frames]: S6 communication replay of Swarm-SLAM sharing-on,
# with every robot in its own network namespace so its inter-robot traffic can be shaped (tc tbf + netem).
#
# Layout (no root: an unprivileged user namespace on the host, tested on vanilla 9 Dec):
#   hub namespace: bridge br0, one veth h<i> per robot; samples every robot's link byte counters once per second.
#   robot namespace i (10.77.0.<i+1>/24 on e0): its cslam agent, its own sensor publisher (swarm_replay.py --agent i)
#     and its own recorder. Sensor data therefore stays on the robot's loopback; only robot-to-robot DDS traffic
#     (discovery, descriptors, loop closures, pose-graph data) crosses e0. The profile is applied to e0's egress:
#     NET_RATE (tbf, e.g. "200kbit"; empty = no cap), NET_DELAY_MS one-way, NET_LOSS_PCT. All in wall-clock time:
#     the caller converts recording-time values by the replay rate (RATE).
#   DDS: Fast DDS over UDPv4 only (shared memory off, it would bypass the links), not localhost-only, one domain.
#   All publishers start at one wall-clock time (--start-at), so the robots keep one timeline.
# Output as swarm_run.sh (status.txt, run.env, bags/r<i>, cslam_logs/r<i>, logs/, extract.json), plus net_bytes.csv
# (t_s, robot, tx_bytes, rx_bytes, cumulative on e0) and net.env. The inter-robot loop-closure topic is recorded by
# robot 0 only (every robot sees it; one copy keeps the extractor's counts right).
# Env: SANDBOX (unpacked swarmslam image dir), GPU, RATE (0.5), DRAIN (40), DOMAIN (0), NET_RATE, NET_DELAY_MS,
#      NET_LOSS_PCT, NET_BURST (tbf burst, default 32kbit), NET_QUEUE_MS (tbf queue, default 2000), BINDS (extra
#      Singularity binds, space-separated, as swarm_run.sh).
set -uo pipefail
if [ -z "${ORKAR_HUB:-}" ]; then
    DATA=$(cd "${1:?data_dir}" && pwd); OUT=${2:?out_dir}; N=${3:?n_agents}; MAXF=${4:-}
    [ "$N" -ge 2 ] 2>/dev/null || { echo "n_agents must be >= 2" >&2; exit 2; }
    [ -e "$OUT" ] && { echo "$OUT exists; use a fresh output directory" >&2; exit 2; }
    SANDBOX=${SANDBOX:?set SANDBOX to an unpacked swarmslam image (singularity build --sandbox)}
    [ -d "$SANDBOX" ] || { echo "SANDBOX $SANDBOX is not a directory" >&2; exit 2; }
    mkdir -p "$OUT"; OUT=$(cd "$OUT" && pwd)
    HERE=$(cd "$(dirname "$0")" && pwd)
    G=${GPU:-}
    if [ -z "$G" ]; then
      G=$(nvidia-smi --query-gpu=index,memory.free --format=csv,noheader,nounits 2>/dev/null | awk -F', *' -v m="${MIN_GPU_FREE_MB:-6000}" '$2 >= m {print $2" "$1}' | sort -rn | awk '{print $2}' | paste -sd, -)
    fi
    [ -n "$G" ] || { echo "no GPU with enough free memory" >&2; exit 2; }
    cat > "$OUT/run.env" <<EOF
condition=netns
agents=$N
max_frames=${MAXF:-full}
rate=${RATE:-0.5}
host=$(hostname)
started_utc=$(date -u +%FT%TZ)
sandbox=$SANDBOX
gpu=$G
drain_s=${DRAIN:-40}
frames=optical
EOF
    cat > "$OUT/net.env" <<EOF
net_rate=${NET_RATE:-}
net_delay_ms=${NET_DELAY_MS:-0}
net_loss_pct=${NET_LOSS_PCT:-0}
net_burst=${NET_BURST:-32kbit}
net_queue_ms=${NET_QUEUE_MS:-2000}
applied_to=robot egress (e0), wall-clock
EOF
    ORKAR_HUB=1 DATA="$DATA" OUT="$OUT" N="$N" MAXF="$MAXF" HERE="$HERE" GL="$G" exec unshare -rn bash "$0"
fi

# ---- hub (root inside the user namespace)
NG=$(echo "$GL" | tr ',' '\n' | grep -c .)
RATE=${RATE:-0.5}; DRAIN=${DRAIN:-40}; DOMAIN=${DOMAIN:-0}
NET_RATE=${NET_RATE:-}; NET_DELAY_MS=${NET_DELAY_MS:-0}; NET_LOSS_PCT=${NET_LOSS_PCT:-0}
NET_BURST=${NET_BURST:-32kbit}; NET_QUEUE_MS=${NET_QUEUE_MS:-2000}
BINDS=${BINDS:-}; EXTRA=(); for b in $BINDS; do EXTRA+=(--bind "$b"); done   # e.g. where symlinked views really live
mkdir -p "$OUT/logs" "$OUT/bags" "$OUT/config"
ip link set lo up
ip link add br0 type bridge && ip link set br0 up || { echo "bridge failed" >> "$OUT/status.txt"; exit 1; }
declare -a NSP RP
cleanup() { for p in "${NSP[@]:-}"; do kill "$p" 2>/dev/null; done; }
trap cleanup EXIT
for i in $(seq 0 $((N-1))); do
    unshare -n sleep infinity & NSP[$i]=$!
done
sleep 1
for i in $(seq 0 $((N-1))); do
    ip link add h$i type veth peer name e0 netns /proc/${NSP[$i]}/ns/net || { echo "veth $i failed" >> "$OUT/status.txt"; exit 1; }
    ip link set h$i master br0; ip link set h$i up
    nsenter -t ${NSP[$i]} -n --preserve-credentials bash -s <<EOF || { echo "netns $i setup failed" >> "$OUT/status.txt"; exit 1; }
set -e
ip link set lo up
ip addr add 10.77.0.$((i+1))/24 dev e0
ip link set e0 up
ip route add 224.0.0.0/4 dev e0
if [ -n "${NET_RATE:-}" ]; then
    tc qdisc add dev e0 root handle 1: tbf rate ${NET_RATE} burst ${NET_BURST:-32kbit} latency ${NET_QUEUE_MS:-2000}ms
    if [ "${NET_DELAY_MS:-0}" != 0 ] || [ "${NET_LOSS_PCT:-0}" != 0 ]; then
        tc qdisc add dev e0 parent 1:1 handle 10: netem delay ${NET_DELAY_MS:-0}ms loss ${NET_LOSS_PCT:-0}%
    fi
elif [ "${NET_DELAY_MS:-0}" != 0 ] || [ "${NET_LOSS_PCT:-0}" != 0 ]; then
    tc qdisc add dev e0 root netem delay ${NET_DELAY_MS:-0}ms loss ${NET_LOSS_PCT:-0}%
fi
tc qdisc show dev e0 > "$OUT/logs/tc_r$i.txt"
EOF
done
# DDS over UDPv4 only: shared memory would carry robot-to-robot traffic past the shaped links
cat > "$OUT/config/fastdds_udp_only.xml" <<'EOF'
<?xml version="1.0" encoding="UTF-8" ?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors>
    <transport_descriptor><transport_id>udp</transport_id><type>UDPv4</type></transport_descriptor>
  </transport_descriptors>
  <participant profile_name="udp_only" is_default_profile="true">
    <rtps><userTransports><transport_id>udp</transport_id></userTransports><useBuiltinTransports>false</useBuiltinTransports></rtps>
  </participant>
</profiles>
EOF
# per-robot link byte counters, once per second
( echo "t_s,robot,tx_bytes,rx_bytes" > "$OUT/net_bytes.csv"
  while :; do
      t=$(date +%s.%N)
      for i in $(seq 0 $((N-1))); do
          awk -v t="$t" -v i="$i" '$1 == "e0:" {print t "," i "," $10 "," $2}' /proc/${NSP[$i]}/net/dev 2>/dev/null
      done >> "$OUT/net_bytes.csv"
      sleep 1
  done ) & SAMPLER=$!
START_AT=$(( $(date +%s) + 90 + 6*N ))   # model load (20 + 3N s), subscriber wait (<= 30 s) and discovery first
echo "start_at $START_AT" >> "$OUT/status.txt"
IFS=, read -ra GLA <<< "$GL"
for i in $(seq 0 $((N-1))); do
    REC_TL=""; [ "$i" = 0 ] && REC_TL="/cslam/inter_robot_loop_closure"
    nsenter -t ${NSP[$i]} -n --preserve-credentials \
      singularity exec --nv --cleanenv --bind "$DATA:/data:ro" --bind "$OUT:/out" --bind "$HERE:/code:ro" "${EXTRA[@]}" "$SANDBOX" \
      env I=$i N=$N MAXF="$MAXF" DOMAIN=$DOMAIN DRAIN=$DRAIN RATE=$RATE START_AT=$START_AT REC_TL="$REC_TL" \
          GPUI=${GLA[$(( i % NG ))]} bash -s > "$OUT/logs/robot_r$i.log" 2>&1 <<'INNER' &
set -uo pipefail
set +u; . /opt/ros/humble/setup.bash; . /opt/swarmslam/install/setup.bash; set -u
export ROS_LOCALHOST_ONLY=0 ORKAR_NETNS=1 ROS_DOMAIN_ID=$DOMAIN RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
       FASTRTPS_DEFAULT_PROFILES_FILE=/out/config/fastdds_udp_only.xml \
       ROS_HOME=/out/ros_home/r$I ROS_LOG_DIR=/out/ros_log/r$I
unset ROS_STATIC_PEERS ROS_DISCOVERY_SERVER
mkdir -p "$ROS_HOME" "$ROS_LOG_DIR"
cd /out
I=$I N=$N python3 - <<'PY'
import os, yaml
i, n = int(os.environ["I"]), int(os.environ["N"])
src = "/opt/swarmslam/install/cslam_experiments/share/cslam_experiments/config/realsense_rgbd.yaml"
c = yaml.safe_load(open(src))
p = c["/**"]["ros__parameters"]
p["frontend"]["nn_checkpoint"] = "/opt/models/ResNet18_64_cosplace.pth"
p["evaluation"].update(enable_logs=True, enable_pose_timestamps_recording=True, log_folder=f"/out/cslam_logs/r{i}")
p["visualization"]["enable"] = False
yaml.safe_dump(c, open(f"/out/config/cslam_r{i}.yaml", "w"), sort_keys=False)
PY
PIDS=()
CUDA_VISIBLE_DEVICES=$GPUI setsid ros2 launch cslam_experiments cslam_rgbd.launch.py namespace:=/r$I robot_id:=$I \
    max_nb_robots:=$N config:=/out/config/cslam_r$I.yaml > /out/logs/cslam_r$I.log 2>&1 &
PIDS+=($!)
setsid ros2 bag record -s sqlite3 -o /out/bags/r$I /r$I/cslam/keyframe_odom /r$I/cslam/current_pose_estimate \
    /r$I/cslam/optimizer_state $REC_TL > /out/logs/record_r$I.log 2>&1 &
PIDS+=($!)
sleep $((20 + 3*N))   # model load + node discovery, as swarm_run.sh
python3 -O /code/swarm_replay.py /data/swarm-inputs.json /data --agent $I ${MAXF:+--max-frames $MAXF} \
    --odom-frame optical --rate $RATE --start-at $START_AT > /out/sharing-netns-r$I-input.json 2> /out/logs/replay_r$I.log
RC=$?
echo "r$I replay exit $RC at $(date -u +%FT%TZ)" >> /out/status.txt
sleep "$DRAIN"
for p in "${PIDS[@]}"; do kill -INT -- -"$p" 2>/dev/null; done
for k in $(seq 1 30); do
    alive=0; for p in "${PIDS[@]}"; do kill -0 "$p" 2>/dev/null && alive=1; done
    [ $alive = 0 ] && break; sleep 1
done
for p in "${PIDS[@]}"; do kill -0 "$p" 2>/dev/null && echo "r$I pid $p still alive after SIGINT" >> /out/status.txt; done
exit $RC
INNER
    RP[$i]=$!
done
RC=0; for i in $(seq 0 $((N-1))); do wait ${RP[$i]} || RC=1; done
kill $SAMPLER 2>/dev/null
echo "replay exit $RC at $(date -u +%FT%TZ)" >> "$OUT/status.txt"
echo "stopped $(date -u +%FT%TZ)" >> "$OUT/status.txt"
echo "finished_utc=$(date -u +%FT%TZ)" >> "$OUT/run.env"
[ $RC = 0 ] || { echo "replay failed: $(tr '\n' ' ' < "$OUT/status.txt")"; exit 1; }
singularity exec --cleanenv --bind "$OUT:/out" --bind "$HERE:/code:ro" "${EXTRA[@]}" "$SANDBOX" bash -c \
  ". /opt/ros/humble/setup.bash; . /opt/swarmslam/install/setup.bash; python3 /code/swarm_extract.py /out /out/extract.json $N" \
  > "$OUT/extract.log" 2>&1 || { echo "extract failed: $(tail -2 "$OUT/extract.log")"; exit 1; }
[ -s "$OUT/extract.json" ] || { echo "empty extract.json"; exit 1; }
echo "$OUT"
