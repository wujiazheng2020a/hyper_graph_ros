#!/bin/bash
# The repository's own checks: gtest suite, then the three mock processes.
# Two tests abort when they close their sockets (see REPLICATION_LOG.md). They
# are run and reported apart, and change the exit code only with STRICT=1.
set -uo pipefail
BUILD=${TROS_BUILD:-/opt/hyper_graph_ros/build}
STRICT=${STRICT:-0}
KNOWN='^(NetworkBridgeTest\.LocalPublishTest|REST_TEST\.MAIN)$'
TMP=$(mktemp -d)
trap 'rm -rf "$TMP"' EXIT
cd "$BUILD" || exit 1
working=0
all=0
# DATA_GRAPH_M2M_TEST contains a sleep of 100 s
ctest --output-on-failure --timeout 180 -E "$KNOWN" || { working=1; all=1; }

known=$KNOWN
if ! hostname -I | grep -qw 192.168.10.4; then
  echo "[tests] REST_TEST.MAIN skipped: tests/data/network_config_test.yaml binds"
  echo "[tests] 192.168.10.4; see the Dockerfile header for a network with that address"
  known='^NetworkBridgeTest\.LocalPublishTest$'
fi
echo "[tests] now the tests that abort at shutdown"
ctest --output-on-failure --timeout 180 -R "$known" || all=1

echo "[tests] mock processes: 2 publishers and 1 subscriber on tcp 5553-5555"
for name in bridge_subscriber bridge_publisher bridge_publisher2; do
  # each sends 100 messages in 10 s, then sleeps 50 s: stop it after 16 s
  GLOG_logtostderr=1 timeout 16 "./$name" >"$TMP/$name.log" 2>&1 &
done
wait
count() { grep -c "data: $2" "$TMP/$1.log" || true; }
from1=$(count bridge_subscriber pub_frame1)
from2=$(count bridge_subscriber pub_frame2)
back1=$(count bridge_publisher sub_frame)
back2=$(count bridge_publisher2 sub_frame)
echo "[tests] subscriber received $from1 + $from2 of 100 + 100; publishers received $back1 and $back2 of 100"
# ZeroMQ PUB drops what is sent before a peer has connected: allow the start-up
for n in "$from1" "$from2" "$back1" "$back2"; do
  [ "$n" -ge 80 ] || { working=1; all=1; }
done
verdict() { if [ "$1" = 0 ]; then echo PASS; else echo FAIL; fi; }
echo "[claim] F all upstream tests pass, mock messages arrive: $(verdict $all)"
echo "[tests] tests that do not abort, and mock messages: $(verdict $working)"
if [ "$STRICT" = 1 ]; then exit $all; fi
exit $working
