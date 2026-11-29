#!/usr/bin/env bash
# Only use on an idle SILS bench; the existing five-PX4 launcher owns these ports.
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
hils=$(cd "$here/../.." && pwd)
case "${1:-}" in control|fixed30|fixed50|burst100) condition=$1;; *) exit 2;; esac
: "${RUN_ID:?set a fresh RUN_ID}" "${REMOTE_SSH_TARGET:?}" "${REMOTE_DOCKER_IMAGE:?}" "${DISCOVERY_IP:?}"
[[ "$RUN_ID" =~ ^[a-zA-Z0-9_-]+$ ]] || exit 2
export ROS2_WS=${ROS2_WS:-/home/hmcl/workspace/swarm-fixed-wing/ros2_ws}
source /opt/ros/humble/setup.bash
source "$ROS2_WS/install/setup.bash"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=0 ROS_DOMAIN_ID=0
export ROS_DISCOVERY_SERVER="$DISCOVERY_IP:11811"
export RUN_DURATION_SECONDS=225 FLOCKING_LAYOUT=${FLOCKING_LAYOUT:-pentagon}
export AMAC_TRAJECTORY_LIBRARY_VERSION=2 ROLL_RESPONSE_TIME_CONSTANT_S=0.415
export STOPPED_STAGE_TIMING_ENABLED=true MASD_DIAGNOSTICS_ENABLED=true GENERATE_VIDEO=false
export REMOTE_CONTAINER_NAME="collision-avoidance-hils-$RUN_ID"
export RESULT_ROOT=${RESULT_ROOT:-$hils/result}
unset FASTRTPS_DEFAULT_PROFILES_FILE RMW_FASTRTPS_USE_QOS_FROM_XML
out="$RESULT_ROOT/summary/$RUN_ID/link_test"
py=${ANALYSIS_PYTHON:-/home/hmcl/workspace/swarm-fixed-wing/.envs/px4/bin/python3}
for proc in gz gzserver gzclient px4 MicroXRCEAgent; do
    if pgrep -x "$proc" >/dev/null; then echo "Other simulation active: $proc"; exit 1; fi
done
if ss -Hlun 'sport = :11811' | grep -q .; then echo "Discovery port in use"; exit 1; fi
if [[ -e "$RESULT_ROOT/log/$RUN_ID" || -e "$RESULT_ROOT/rosbag/$RUN_ID" || -e "$out" ]]; then
    echo "Refusing to reuse run $RUN_ID"; exit 1
fi
ssh -o BatchMode=yes "$REMOTE_SSH_TARGET" docker image inspect "$REMOTE_DOCKER_IMAGE" >/dev/null
if ssh -o BatchMode=yes "$REMOTE_SSH_TARGET" docker inspect "$REMOTE_CONTAINER_NAME" >/dev/null 2>&1; then exit 1; fi
mkdir -p "$out"
relay_pid="" discovery_pid=""
stop_relay() {
    if [[ -n "$relay_pid" ]]; then
        kill -TERM "$relay_pid" 2>/dev/null || true
        wait "$relay_pid" || return 1
        relay_pid=""
    fi
}
cleanup() {
    stop_relay || true
    if [[ -n "$discovery_pid" ]]; then kill -TERM "$discovery_pid" 2>/dev/null || true; wait "$discovery_pid" || true; fi
}
trap cleanup EXIT
fast-discovery-server -i 0 -l "$DISCOVERY_IP" -p 11811 >"$out/discovery.log" 2>&1 &
discovery_pid=$!
sleep 1
kill -0 "$discovery_pid"
sed 's|profile_name="/common/|profile_name="/test/pc_to_pi_delay/|g' \
    "$ROS2_WS/install/collision_avoidance/share/collision_avoidance/config/fastdds_trajectory_5agents.xml" >"$out/relay.xml"
FASTRTPS_DEFAULT_PROFILES_FILE="$out/relay.xml" /usr/bin/python3 -u "$here/relay.py" \
    "$condition" "$RESULT_ROOT/log/$RUN_ID" "$out" >"$out/relay.log" 2>&1 &
relay_pid=$!
for _ in $(seq 1 50); do
    if grep -q "RELAY READY" "$out/relay.log"; then break; fi
    kill -0 "$relay_pid"
    sleep 0.1
done
grep -q "RELAY READY" "$out/relay.log"
"$py" "$hils/analysis/measure_trajectory_transport.py" probe --target "$REMOTE_SSH_TARGET" --output "$out/before.json"
bash "$hils/scripts/run_hybrid_1rpi_4local_case.sh" avoidance
stop_relay
"$py" "$hils/analysis/measure_trajectory_transport.py" probe --target "$REMOTE_SSH_TARGET" --output "$out/after.json"
"$py" "$hils/analysis/measure_trajectory_transport.py" analyze --log-dir "$RESULT_ROOT/log/$RUN_ID" \
    --before "$out/before.json" --after "$out/after.json" --summary "$out/../summary.json" --output "$out/transport.json"
"$py" "$here/score.py" "$RESULT_ROOT" "$RUN_ID"
