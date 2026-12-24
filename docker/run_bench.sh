#!/bin/bash
# Latency benchmark of the paper's Figs. 8, 9 and 11 inside one container.
# Usage: run_bench.sh <output dir>. Environment: REPEATS, COUNT, PERIOD_MS.
set -euo pipefail
OUT=${1:?output directory}
REPEATS=${REPEATS:-1}
COUNT=${COUNT:-100}
PERIOD_MS=${PERIOD_MS:-100}
LATENCY_SIZES=1024,4096,16384,65536,262144,1048576,4194304
THROUGHPUT_SIZES=100000,1000000,10000000
IDLE=10
mkdir -p "$OUT"
TMP=$(mktemp -d)
export ROS_LOG_DIR="$TMP/ros_log" ROS_HOME="$TMP/ros_home"
export ROS_MASTER_URI=http://127.0.0.1:11311 ROS_IP=127.0.0.1
CORE_PID=""
cleanup() {
  [ -z "$CORE_PID" ] || { kill "$CORE_PID" 2>/dev/null || true; wait "$CORE_PID" 2>/dev/null || true; }
  rm -rf "$TMP"
}
trap cleanup EXIT

cat > "$TMP/pub.yaml" <<YAML
network:
  publisher:
    ip: "ipc://$TMP/bench.sock"
    channels: [bench_channel]
  subscribers: []
YAML
cat > "$TMP/sub.yaml" <<YAML
network:
  publisher:
    ip: "x"
    channels: []
  subscribers:
    - ip: "ipc://$TMP/bench.sock"
      channels: [bench_channel]
YAML

in_env() {  # in_env <tros|noetic|foxy> command...
  local env=$1
  shift
  if [ "$env" = tros ]; then
    "$@"
  else
    # shellcheck disable=SC1090
    (set +u; source "/opt/ros/$env/setup.bash" >/dev/null; set -u; exec "$@")
  fi
}
in_env noetic roscore >"$TMP/roscore.log" 2>&1 &
CORE_PID=$!
sleep 4

intra() {  # intra <repeat> <env> <binary> <label> [options]
  local rep=$1 env=$2 bin=$3 label=$4
  shift 4
  in_env "$env" timeout 300 "$bin" --mode intra --label "$label" --count "$COUNT" \
    --period-ms "$PERIOD_MS" --idle-timeout "$IDLE" --sizes "$LATENCY_SIZES,$THROUGHPUT_SIZES" \
    --csv "$OUT/intra__${label}__r${rep}.csv" "$@" 2>>"$OUT/stderr.log"
}
inter() {  # inter <repeat> <env> <binary> <label> <pub options> <sub options>
  local rep=$1 env=$2 bin=$3 label=$4 pub_opt=$5 sub_opt=$6 pub_pid rc=0
  local common=(--label "$label" --count "$COUNT" --period-ms "$PERIOD_MS"
                --idle-timeout "$IDLE" --sizes "$LATENCY_SIZES")
  # shellcheck disable=SC2086
  in_env "$env" timeout 300 "$bin" --mode pub "${common[@]}" $pub_opt 2>>"$OUT/stderr.log" &
  pub_pid=$!
  # shellcheck disable=SC2086
  in_env "$env" timeout 300 "$bin" --mode sub "${common[@]}" $sub_opt \
    --csv "$OUT/inter__${label}__r${rep}.csv" 2>>"$OUT/stderr.log" || rc=1
  kill "$pub_pid" 2>/dev/null || true
  wait "$pub_pid" 2>/dev/null || true
  return $rc
}

run_one() {  # run_one <repeat> <index>
  case $2 in
    0) intra "$1" tros bench_tros hypergraph ;;
    1) intra "$1" noetic bench_ros1 ros1_nodelet_ptr ;;
    2) intra "$1" foxy bench_ros2 ros2_noipc_ptr ;;
    3) intra "$1" foxy bench_ros2 ros2_ipc_ptr --ipc ;;
    4) intra "$1" noetic bench_ros1 ros1_nodelet_ref --variant ref ;;
    5) intra "$1" foxy bench_ros2 ros2_ipc_ref --ipc --variant ref ;;
    6) inter "$1" tros bench_tros hypergraph "--network $TMP/pub.yaml" "--network $TMP/sub.yaml" ;;
    7) inter "$1" noetic bench_ros1 ros1 "" "" ;;
    8) inter "$1" foxy bench_ros2 ros2 "" "" ;;
  esac
}
failed=0
for ((r = 1; r <= REPEATS; r++)); do
  for ((k = 0; k < 9; k++)); do
    # rotate the order so that no method always runs first
    index=$(((k + 3 * (r - 1)) % 9))
    echo "[bench] repeat $r/$REPEATS, load $(cut -d' ' -f1-3 /proc/loadavg)"
    run_one "$r" "$index" || { echo "[bench] run $index of repeat $r failed"; failed=1; }
  done
done
exit $failed
