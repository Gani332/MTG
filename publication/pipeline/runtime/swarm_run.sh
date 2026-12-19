#!/usr/bin/env bash
# swarm_run.sh <on|off> <data_dir> <out_dir> <n_agents> [max_frames]: one Swarm-SLAM arm for N robots.
# N-agent generalisation of runtime/swarmslam/run_swarm_s2b.sh (same isolation, configs, frames and shutdown).
#   data_dir: swarm-inputs.json (pipeline/fleet/swarmslam.py) + <slot>-input/ replay views
#   on : all N cslam launches and one publisher in ONE isolated domain (max_nb_robots = N)
#   off: each agent with its own publisher in its own domain (max_nb_robots = N, so configs match "on")
# FRAMES=optical (the S2b fix): frontend.sensor_base_frame_id left empty and odometry published for the camera
# optical frame, so inter-robot constraints are not rotated by link->optical (found 2026-11-23).
# Host side; ROS runs inside $SIF. Writes status.txt, run.env, bags/, cslam_logs/, logs/ in out_dir.
set -uo pipefail
COND=${1:?on|off}; DATA=$(cd "${2:?data_dir}" && pwd); OUT=${3:?out_dir}; N=${4:?n_agents}; MAXF=${5:-}
[ "$COND" = on ] || [ "$COND" = off ] || { echo "condition must be on or off" >&2; exit 2; }
[ "$N" -ge 1 ] 2>/dev/null || { echo "n_agents must be >= 1" >&2; exit 2; }
SIF=${SIF:-${MTG_SIF:-${SCR:-$HOME/mtg-slam-work}/sif/swarmslam.sif}}
[ -e "$OUT" ] && { echo "$OUT exists; use a fresh output directory" >&2; exit 2; }
mkdir -p "$OUT"; OUT=$(cd "$OUT" && pwd)
HERE=$(cd "$(dirname "$0")" && pwd)
DRAIN=${DRAIN:-40}
RATE=${RATE:-0.5}
# ROS domains BASE..BASE+N must stay in 68..100: below Linux's ephemeral ports (domain d uses UDP 7400+250d and up;
# 32768+ is handed out to other sockets) and clear of SLAM Toolbox's 20..67. Default: one of three 11-domain blocks.
BASES=(68 79 90); BASE=${DOMAIN_BASE:-${BASES[$(( RANDOM % 3 ))]}}   # on: BASE; off: BASE+1 .. BASE+N
if ! [[ "$BASE" =~ ^[0-9]+$ ]] || (( BASE < 68 || BASE + N > 100 )); then
  echo "DOMAIN_BASE must keep BASE..BASE+N inside 68..100 (got base $BASE, N=$N)" >&2; exit 2
fi
# GPU: one index or a comma list. Unset: every GPU with >= MIN_GPU_FREE_MB free (most free first); the N agents' place
# recognition networks are spread round-robin over them (8 agents on one shared GPU ran out of memory on vanilla).
G=${GPU:-}
if [ -z "$G" ]; then
  G=$(nvidia-smi --query-gpu=index,memory.free --format=csv,noheader,nounits 2>/dev/null | awk -F', *' -v m="${MIN_GPU_FREE_MB:-6000}" '$2 >= m {print $2" "$1}' | sort -rn | awk '{print $2}' | paste -sd, -)
  [ -n "$G" ] || G=$(nvidia-smi --query-gpu=index,utilization.gpu,memory.used --format=csv,noheader,nounits 2>/dev/null | sort -t, -k2n -k3n | head -1 | cut -d, -f1 | tr -d ' ')
fi
NG=$(echo "$G" | tr ',' '\n' | grep -c .)
BINDS=${BINDS:-}
cat > "$OUT/run.env" <<EOF
condition=$COND
agents=$N
max_frames=${MAXF:-full}
rate=$RATE
host=$(hostname)
started_utc=$(date -u +%FT%TZ)
sif=$SIF
sif_sha256=$(cut -d' ' -f1 "$SIF.sha256" 2>/dev/null)
gpu=$G
domain_base=$BASE
drain_s=$DRAIN
frames=optical
EOF
export CUDA_VISIBLE_DEVICES=$G
EXTRA=(); for b in $BINDS; do EXTRA+=(--bind "$b"); done
singularity exec --nv --cleanenv --bind "$DATA:/data:ro" --bind "$OUT:/out" --bind "$HERE:/code:ro" "${EXTRA[@]}" "$SIF" \
  env COND="$COND" N="$N" MAXF="$MAXF" BASE="$BASE" DRAIN="$DRAIN" RATE="$RATE" NG="$NG" GL="$G" bash -s <<'INNER'
set -uo pipefail
set +u; . /opt/ros/humble/setup.bash; . /opt/swarmslam/install/setup.bash; set -u
export ROS_LOCALHOST_ONLY=1 ROS_HOME=/out/ros_home ROS_LOG_DIR=/out/ros_log RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset ROS_STATIC_PEERS ROS_DISCOVERY_SERVER FASTRTPS_DEFAULT_PROFILES_FILE
mkdir -p "$ROS_HOME" "$ROS_LOG_DIR" /out/config /out/bags /out/logs
cd /out
N=$N python3 - <<'PY'
import os, yaml
src = "/opt/swarmslam/install/cslam_experiments/share/cslam_experiments/config/realsense_rgbd.yaml"
for i in range(int(os.environ["N"])):
    c = yaml.safe_load(open(src))
    p = c["/**"]["ros__parameters"]
    p["frontend"]["nn_checkpoint"] = "/opt/models/ResNet18_64_cosplace.pth"
    p["evaluation"].update(enable_logs=True, enable_pose_timestamps_recording=True, log_folder=f"/out/cslam_logs/r{i}")
    p["visualization"]["enable"] = False
    yaml.safe_dump(c, open(f"/out/config/cslam_r{i}.yaml", "w"), sort_keys=False)
PY
declare -a PIDS DOM
launch_agent() {  # id domain
    # --cleanenv drops the outer CUDA_VISIBLE_DEVICES (the container sees every GPU under its real index), so each agent
    # is pinned explicitly to a real GPU index from the chosen list, round-robin.
    local gl; IFS=, read -ra gl <<< "$GL"
    CUDA_VISIBLE_DEVICES=${gl[$(( $1 % NG ))]} ROS_DOMAIN_ID=$2 setsid ros2 launch cslam_experiments cslam_rgbd.launch.py namespace:=/r$1 robot_id:=$1 \
        max_nb_robots:=$N config:=/out/config/cslam_r$1.yaml > /out/logs/cslam_r$1.log 2>&1 &
    PIDS+=($!)
}
record() {  # domain name topics...
    local d=$1 n=$2; shift 2
    ROS_DOMAIN_ID=$d setsid ros2 bag record -s sqlite3 -o /out/bags/$n "$@" > /out/logs/record_$n.log 2>&1 &
    PIDS+=($!)
}
topics_for() { echo "/r$1/cslam/keyframe_odom /r$1/cslam/current_pose_estimate /r$1/cslam/optimizer_state"; }
TL="/cslam/inter_robot_loop_closure"
LIM="${MAXF:+--max-frames $MAXF} --odom-frame optical --rate $RATE"
for i in $(seq 0 $((N-1))); do
    if [ "$COND" = on ]; then DOM[$i]=$BASE; else DOM[$i]=$((BASE+1+i)); fi
    launch_agent $i ${DOM[$i]}
done
if [ "$COND" = on ]; then
    ALL=""; for i in $(seq 0 $((N-1))); do ALL="$ALL $(topics_for $i)"; done
    record $BASE all $ALL $TL
else
    for i in $(seq 0 $((N-1))); do record ${DOM[$i]} r$i $(topics_for $i) $TL; done
fi
echo "domains ${DOM[*]}" > /out/domains.txt
sleep $((20 + 3*N))   # model load + node discovery
for d in $(printf '%s\n' "${DOM[@]}" | sort -u); do
    { echo "== domain $d"; ROS_DOMAIN_ID=$d ros2 node list 2>&1; } >> /out/endpoints.txt
done
REPLAY=/code/swarm_replay.py
if [ "$COND" = on ]; then
    ROS_DOMAIN_ID=$BASE python3 -O $REPLAY /data/swarm-inputs.json /data $LIM > /out/sharing-on-input.json 2> /out/logs/replay.log
    RC=$?
else
    RP=(); for i in $(seq 0 $((N-1))); do
        ROS_DOMAIN_ID=${DOM[$i]} python3 -O $REPLAY /data/swarm-inputs.json /data --agent $i $LIM \
            > /out/sharing-off-r$i-input.json 2> /out/logs/replay_r$i.log & RP+=($!)
    done
    RC=0; for p in "${RP[@]}"; do wait $p || RC=1; done
fi
echo "replay exit $RC at $(date -u +%FT%TZ)" >> /out/status.txt
sleep "$DRAIN"
for p in "${PIDS[@]}"; do kill -INT -- -"$p" 2>/dev/null; done
for i in $(seq 1 30); do
    alive=0; for p in "${PIDS[@]}"; do kill -0 "$p" 2>/dev/null && alive=1; done
    [ $alive = 0 ] && break; sleep 1
done
for p in "${PIDS[@]}"; do kill -0 "$p" 2>/dev/null && echo "pid $p still alive after SIGINT" >> /out/status.txt; done
echo "stopped $(date -u +%FT%TZ)" >> /out/status.txt
INNER
echo "finished_utc=$(date -u +%FT%TZ)" >> "$OUT/run.env"
grep -q '^replay exit 0 ' "$OUT/status.txt" 2>/dev/null || { echo "replay failed: $(tr '\n' ' ' < "$OUT/status.txt" 2>/dev/null)"; exit 1; }
singularity exec --cleanenv --bind "$OUT:/out" --bind "$HERE:/code:ro" "${EXTRA[@]}" "$SIF" bash -c \
  ". /opt/ros/humble/setup.bash; . /opt/swarmslam/install/setup.bash; python3 /code/swarm_extract.py /out /out/extract.json $N" \
  > "$OUT/extract.log" 2>&1 || { echo "extract failed: $(tail -2 "$OUT/extract.log")"; exit 1; }
[ -s "$OUT/extract.json" ] || { echo "empty extract.json"; exit 1; }
echo "$OUT"
