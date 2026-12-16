#!/usr/bin/env bash
# pull_for_local.sh <host> <remote_out> <local_out> [remote_truth_dir] [remote_registry.json]
# Copy what the "local" methods (GBP) need from a results folder produced on the compute host: the shared inputs
# GBP reads (tag detections, cached scans, odometry, clock, inputs.json) and every method's trajectory.tum/.json.
# No images, bags or method work folders (S1, 8 robots: ~40 MB). Truth is copied from <remote_out>/truth when the
# run built it there (S4-style packages); otherwise give the remote "truth" directory the run used. Give the
# remote registry if the run did not use the repository's pipeline/robots.json. They land in <local_out>/truth
# and <local_out>/robot_registry.json.
# Then run pipeline/run.py on this machine with the same robots, "out": <local_out>, "only_runtime": "local",
# and "truth" / "registry" / adapter_cfg.gbp.registry pointing at the pulled copies.
set -euo pipefail
[ $# -ge 3 ] && [ $# -le 5 ] || {
  echo "usage: $0 <host> <remote_out> <local_out> [remote_truth_dir] [remote_registry.json]" >&2; exit 2; }
HOST=$1 REMOTE=${2%/} LOCAL=${3%/} TRUTH=${4:-} REGISTRY=${5:-}
mkdir -p "$LOCAL"
rsync -az --copy-links --prune-empty-dirs \
  --include='*/' \
  --include='inputs/*/apriltags.jsonl' --include='inputs/*/scans.npz' --include='inputs/*/inputs.json' \
  --include='inputs/*/clock.json' --include='inputs/*/odom_reint.tum' \
  --include='*/*/trajectory.tum' --include='*/*/trajectory.json' \
  --include='truth/***' --include='robot_registry.json' \
  --exclude='*' \
  "$HOST:$REMOTE/" "$LOCAL/"
[ -z "$TRUTH" ] || rsync -az --copy-links "$HOST:${TRUTH%/}/" "$LOCAL/truth/"
[ -z "$REGISTRY" ] || rsync -az --copy-links "$HOST:$REGISTRY" "$LOCAL/robot_registry.json"
[ -f "$LOCAL/truth/truth_floor.csv" ] || echo "warning: no truth in $LOCAL/truth; pass the remote truth dir" >&2
echo "pulled to $LOCAL: $(du -sh "$LOCAL" | cut -f1)"
