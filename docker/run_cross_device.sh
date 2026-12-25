#!/bin/bash
# Host script: cross-device latency (Fig. 10) between two containers over an
# EMULATED link (netem on the publisher side), on an isolated docker network.
# Usage: docker/run_cross_device.sh <output dir> [repeats]
# Environment: IMAGE, NAME (prefix of the containers), LINK (netem arguments), COUNT, PERIOD_MS, ROS_DOMAIN_ID,
#   DOCKER_ARGS (extra docker run arguments, e.g. "--cpus=2 --memory=6g").
set -euo pipefail
OUT=$(realpath -m "${1:?output directory}")
REPEATS=${2:-1}
IMAGE=${IMAGE:-hypergraph-ros:demo}
# From the paper's own HyperGraph ROS curve: 8-10 ms for small messages and
# 64 ms for 4 MB
LINK=${LINK:-delay 8ms rate 600mbit limit 10000}
COUNT=${COUNT:-100}
PERIOD_MS=${PERIOD_MS:-100}
DOMAIN=${ROS_DOMAIN_ID:-94}
SIZES=1024,4096,16384,65536,262144,1048576,4194304
NAME=${NAME:-tros}
NET=${NAME}_net_$$
PUB=${NAME}_pub_$$
SUB=${NAME}_sub_$$
mkdir -p "$OUT"
cleanup() {
  docker rm -f "$PUB" "$SUB" >/dev/null 2>&1 || true
  docker network rm "$NET" >/dev/null 2>&1 || true
}
trap cleanup EXIT

docker network create --internal "$NET" >/dev/null
for name in "$PUB" "$SUB"; do
  # shellcheck disable=SC2086
  docker run -d --rm --name "$name" --network "$NET" --shm-size=1g \
    -e NVIDIA_VISIBLE_DEVICES=void -e "ROS_DOMAIN_ID=$DOMAIN" \
    -e "ROS_MASTER_URI=http://$PUB:11311" -e "ROS_HOSTNAME=$name" \
    ${DOCKER_ARGS:-} "$IMAGE" sleep 3000 >/dev/null
done
# shellcheck disable=SC2086
docker run --rm --user root --cap-add NET_ADMIN --network "container:$PUB" \
  -e NVIDIA_VISIBLE_DEVICES=void "$IMAGE" tc qdisc add dev eth0 root netem $LINK
docker exec "$PUB" bash -c 'printf "network:\n  publisher:\n    ip: \"tcp://*:5553\"\n    channels: [bench_channel]\n  subscribers: []\n" > ~/net.yaml'
docker exec "$SUB" bash -c "printf 'network:\n  publisher:\n    ip: \"x\"\n    channels: []\n  subscribers:\n    - ip: \"tcp://$PUB:5553\"\n      channels: [bench_channel]\n' > ~/net.yaml"
docker exec -d "$PUB" bash -c 'source /opt/ros/noetic/setup.bash; exec roscore'
sleep 5

run_method() {  # run_method <repeat> <label> <setup command> <binary> [options]
  local rep=$1 label=$2 setup=$3 bin=$4 options=${5:-}
  local common="--label $label --count $COUNT --period-ms $PERIOD_MS --idle-timeout 15 --sizes $SIZES $options"
  echo "[cross] $label repeat $rep, link: $LINK, load $(cut -d' ' -f1-3 /proc/loadavg)"
  docker exec -d "$PUB" bash -c "$setup; exec timeout 300 $bin --mode pub $common"
  docker exec "$SUB" bash -c "$setup; exec timeout 300 $bin --mode sub $common --csv ~/out.csv" \
    2>>"$OUT/stderr.log" || echo "[cross] $label repeat $rep failed"
  docker exec "$SUB" cat /home/demo/out.csv >"$OUT/cross__${label}__r${rep}.csv" || true
  docker exec "$SUB" rm -f /home/demo/out.csv
  docker exec "$PUB" pkill -f "mode pub" || true
}
for ((r = 1; r <= REPEATS; r++)); do
  order=(hypergraph ros1 ros2)
  for ((k = 0; k < 3; k++)); do
    case ${order[$(((k + r - 1) % 3))]} in
      hypergraph) run_method "$r" hypergraph true bench_tros "--network /home/demo/net.yaml" ;;
      ros1) run_method "$r" ros1 "source /opt/ros/noetic/setup.bash" bench_ros1 ;;
      ros2) run_method "$r" ros2 "source /opt/ros/foxy/setup.bash" bench_ros2 ;;
    esac
  done
done
