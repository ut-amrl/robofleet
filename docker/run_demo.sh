#!/bin/bash
# Robofleet replication demo (headless, self-terminating).
#  1. robofleet_server unit tests (jest)
#  2. robofleet_client unit tests (gtest: Flatbuffers encode/decode)
#  3. fleet exchange: roscore + robofleet_server + two robofleet_client
#     instances (robotA sends, robotB receives / commands) + fleet_check.py
set -u
source /opt/ros/melodic/setup.bash
export ROS_PACKAGE_PATH=/opt/robofleet/client_a/amrl_msgs:${ROS_PACKAGE_PATH}
OUT=${DEMO_OUT:-$(mktemp -d)}
export ROBOFLEET_DB_PATH="$OUT/robofleet-robots"
echo "[demo] logs in $OUT"
pids=()
cleanup() { for p in "${pids[@]}"; do kill "$p" 2>/dev/null; done; wait 2>/dev/null; }
trap cleanup EXIT

echo "[demo] step 1: robofleet_server jest tests"
(cd /opt/robofleet/server && npx jest 2>&1 | tail -n 8)
jest_rc=${PIPESTATUS[0]}
echo "[demo] step 2: robofleet_client gtest"
/opt/robofleet/client_a/build/test_client 2>&1 | tail -n 4
gtest_rc=${PIPESTATUS[0]}

echo "[demo] step 3: two robots exchanging ROS messages through robofleet_server"
roscore -p "${ROS_PORT:-11311}" > "$OUT/roscore.log" 2>&1 & pids+=($!)
until rostopic list > /dev/null 2>&1; do sleep 0.5; done
(cd /opt/robofleet/server && node dist/index.js > "$OUT/server.log" 2>&1) & pids+=($!)
until curl -s http://localhost:8080/echo-ip > /dev/null; do sleep 0.5; done
echo "[demo] server up, echo-ip says: $(curl -s http://localhost:8080/echo-ip)"
ROS_NAMESPACE=robotA /opt/robofleet/client_a/build/client > "$OUT/client_a.log" 2>&1 & pids+=($!)
ROS_NAMESPACE=robotB /opt/robofleet/client_b/build/client > "$OUT/client_b.log" 2>&1 & pids+=($!)
sleep 3
grep -h "Publishing Local\|Receiving Remote" "$OUT/client_a.log" "$OUT/client_b.log" | sed 's/^/[client] /'
python /opt/robofleet/docker/fleet_check.py
check_rc=$?
echo "[demo] server log (last lines):"; tail -n 5 "$OUT/server.log"

echo "[demo] jest rc=$jest_rc gtest rc=$gtest_rc exchange rc=$check_rc"
if [ "$jest_rc" -eq 0 ] && [ "$gtest_rc" -eq 0 ] && [ "$check_rc" -eq 0 ]; then
  echo "[demo] OVERALL: PASS"; exit 0
fi
echo "[demo] OVERALL: FAIL"; exit 1
