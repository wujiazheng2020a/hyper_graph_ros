#!/bin/bash
# Default command: repository tests, then one or more benchmark repeats.
# Prints every criterion as PASS or FAIL. The exit code tells only whether the
# working parts work: the tests that do not abort, the mock processes, and all
# HyperGraph ROS messages correct. STRICT=1 asks for all criteria.
set -uo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
if [ -n "${DEMO_OUT:-}" ]; then OUT=$DEMO_OUT; else OUT=$(mktemp -d); fi
mkdir -p "$OUT"
export STRICT=${STRICT:-0}
status=0
"$HERE/run_tests.sh" || status=1
"$HERE/run_bench.sh" "$OUT" || status=1
python3 "$HERE/compare.py" "$OUT" "${COUNT:-100}" || status=1
if [ "$STRICT" = 1 ]; then what="all criteria"; else what="working parts"; fi
if [ "$status" = 0 ]; then
  echo "[demo] $what: OK"
else
  echo "[demo] $what: FAILED"
fi
exit $status
