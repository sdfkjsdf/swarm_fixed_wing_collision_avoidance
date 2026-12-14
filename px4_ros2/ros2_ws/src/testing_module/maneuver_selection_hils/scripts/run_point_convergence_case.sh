#!/usr/bin/env bash

# Run one headless five-aircraft point-convergence case, record first, then
# generate all metrics and the MP4 from the completed bag.
# A namespace supervisor can pass down an ignored SIGTERM. Bash cannot trap it
# in that process, and its children would ignore the test's own shutdown signal.
if [[ $(trap -p TERM) == "trap -- '' SIGTERM" ]]; then
    exec env --default-signal=TERM bash "${BASH_SOURCE[0]}" "$@"
fi
set -o pipefail

SCRIPT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
HILS_ROOT=$(cd "${SCRIPT_DIR}/.." && pwd)
ROS2_WS=${ROS2_WS:-/home/hmcl/workspace/swarm-fixed-wing/ros2_ws}
# Use the same built workspace for ROS interfaces, the guidance binary, and
# rosbag analysis. Sourcing a second stale in-repository overlay can silently
# mix incompatible ManeuverSelectionDecision schemas.
COLLISION_WS=${COLLISION_WS:-${ROS2_WS}}
FORMATION_HILS=${FORMATION_HILS:-${ROS2_WS}/src/testing_module/formation_hils}
RESULT_ROOT=${RESULT_ROOT:-${HILS_ROOT}/result}
RUN_DURATION_SECONDS=${RUN_DURATION_SECONDS:-55}
MODE=${1:-avoidance}
LOCAL_GUIDANCE_IDS_CSV=${LOCAL_GUIDANCE_IDS_CSV:-0,1,2,3,4}
REMOTE_GUIDANCE_ID=${REMOTE_GUIDANCE_ID:-}
REMOTE_GUIDANCE_LAUNCHER=${REMOTE_GUIDANCE_LAUNCHER:-}
# HILS validation evaluates every configured roll candidate.  The heuristic
# three-candidate reduction remains available only as an explicit comparison.
SEARCH_MODE=${MANEUVER_SEARCH_MODE:-exhaustive}
V4_MODE=${V4_MODE:-shadow}
EXECUTION_POLICY=${AVOIDANCE_EXECUTION_POLICY:-amac_ad_threshold}
V4_CONTROL_ARCHITECTURE=${V4_CONTROL_ARCHITECTURE:-legacy_safe_control_set}
V4_SAFE_CONTROL_ENABLED=${V4_SAFE_CONTROL_ENABLED:-false}
AMAC_POLICY_CONFIG=${AMAC_POLICY_CONFIG:-${HILS_ROOT}/config/amac_dynamic_best.yaml}
AMAC_COMMUNICATION_DELAY_MARGIN_M=${AMAC_COMMUNICATION_DELAY_MARGIN_M:-0.0}
AMAC_INTERACTION_GRAPH_ENABLED=${AMAC_INTERACTION_GRAPH_ENABLED:-false}
AMAC_INTERACTION_GRAPH_AD_SCREEN_M=${AMAC_INTERACTION_GRAPH_AD_SCREEN_M:-0.0}
AMAC_TRAJECTORY_LIBRARY_VERSION=${AMAC_TRAJECTORY_LIBRARY_VERSION:-1}
AMAC_AD_MASD_CONFIG_VERSION=${AMAC_AD_MASD_CONFIG_VERSION:-1}
TRAFFIC_PATTERN=${TRAFFIC_PATTERN:-point_convergence}
# Keep the old names as input aliases only. User-facing scenario/result
# semantics use Formation consistently.
if [[ "${TRAFFIC_PATTERN}" == "flocking" ]]; then
    TRAFFIC_PATTERN=formation
elif [[ "${TRAFFIC_PATTERN}" == "flocking_pentagon" ]]; then
    TRAFFIC_PATTERN=formation_pentagon
fi

if [[ "${MODE}" != "avoidance" && "${MODE}" != "baseline" ]]; then
    echo "Usage: run_point_convergence_case.sh [avoidance|baseline]"
    exit 2
fi
if [[ "${SEARCH_MODE}" != "heuristic" && "${SEARCH_MODE}" != "exhaustive" ]]; then
    echo "MANEUVER_SEARCH_MODE must be heuristic or exhaustive"
    exit 2
fi
if [[ "${V4_MODE}" != "shadow" && "${V4_MODE}" != "cutover" ]]; then
    echo "V4_MODE must be shadow or cutover"
    exit 2
fi
if [[ "${V4_CONTROL_ARCHITECTURE}" != "legacy_safe_control_set" \
        && "${V4_CONTROL_ARCHITECTURE}" != "closed_form_backup_mode_b" ]]; then
    echo "V4_CONTROL_ARCHITECTURE must be legacy_safe_control_set or closed_form_backup_mode_b"
    exit 2
fi
if [[ "${EXECUTION_POLICY}" != "amac_ad_threshold" \
        && "${EXECUTION_POLICY}" != "continuous_v4" \
        && "${EXECUTION_POLICY}" != "horizon_gated_v4" ]]; then
    echo "AVOIDANCE_EXECUTION_POLICY must be amac_ad_threshold, continuous_v4, or horizon_gated_v4"
    exit 2
fi
if [[ "${EXECUTION_POLICY}" == "amac_ad_threshold" \
        && "${V4_MODE}" != "shadow" ]]; then
    echo "amac_ad_threshold comparison requires V4_MODE=shadow"
    exit 2
fi
if [[ "${AMAC_INTERACTION_GRAPH_ENABLED}" == "true" \
        && ("${SEARCH_MODE}" != "exhaustive" \
            || "${EXECUTION_POLICY}" != "amac_ad_threshold") ]]; then
    echo "interaction graph requires exhaustive candidates and amac_ad_threshold"
    exit 2
fi
if [[ ("${EXECUTION_POLICY}" == "continuous_v4" \
        || "${EXECUTION_POLICY}" == "horizon_gated_v4") \
        && "${V4_MODE}" != "cutover" ]]; then
    echo "V4 execution policies require V4_MODE=cutover"
    exit 2
fi
if [[ "${V4_MODE}" == "cutover" && "${SEARCH_MODE}" == "exhaustive" ]]; then
    echo "V4 cutover is incompatible with the legacy exhaustive roll search"
    exit 2
fi
orbit_case=false
layout_pattern=disk
case "${TRAFFIC_PATTERN}" in
    leader_follower_orbit) orbit_case=true ;;
    leader_follower_sweep) orbit_case=true; layout_pattern=${SWEEP_LAYOUT_PATTERN:-parallel_sweep} ;;
    leader_follower_departure) orbit_case=true; layout_pattern=diverging_departure ;;
    leader_follower_three_lap) orbit_case=true; layout_pattern=three_lap_inbound ;;
esac
if [[ "${TRAFFIC_PATTERN}" != "point_convergence" \
        && "${TRAFFIC_PATTERN}" != "opposite_edge_crossing" \
        && "${TRAFFIC_PATTERN}" != "formation" \
        && "${orbit_case}" != true \
        && "${TRAFFIC_PATTERN}" != "leader_follower" \
        && "${TRAFFIC_PATTERN}" != "formation_random" \
        && "${TRAFFIC_PATTERN}" != "formation_pentagon" ]]; then
    echo "TRAFFIC_PATTERN must be point_convergence, opposite_edge_crossing, formation, formation_random, formation_pentagon, leader_follower, leader_follower_orbit, leader_follower_three_lap, leader_follower_departure, or leader_follower_sweep"
    exit 2
fi
if [[ "${TRAFFIC_PATTERN}" != "formation_random" && "${orbit_case}" != true && -n "${FORMATION_PLAN:-}${FORMATION_CASE_ID:-}" ]]; then
    echo "[run] ERROR: a frozen case requires a random formation or leader-follower orbit"
    exit 2
fi

IFS=',' read -r -a LOCAL_GUIDANCE_IDS <<< "${LOCAL_GUIDANCE_IDS_CSV}"
declare -a GUIDANCE_ID_ASSIGNMENT=(0 0 0 0 0)
for vehicle in "${LOCAL_GUIDANCE_IDS[@]}"; do
    if [[ ! "${vehicle}" =~ ^[0-4]$ ]]; then
        echo "LOCAL_GUIDANCE_IDS_CSV must contain unique IDs from 0 to 4"
        exit 2
    fi
    GUIDANCE_ID_ASSIGNMENT[vehicle]=$((GUIDANCE_ID_ASSIGNMENT[vehicle] + 1))
done
if [[ -n "${REMOTE_GUIDANCE_ID}" ]]; then
    if [[ ! "${REMOTE_GUIDANCE_ID}" =~ ^[0-4]$ ]]; then
        echo "REMOTE_GUIDANCE_ID must be empty or an ID from 0 to 4"
        exit 2
    fi
    if [[ -z "${REMOTE_GUIDANCE_LAUNCHER}" \
            || ! -x "${REMOTE_GUIDANCE_LAUNCHER}" ]]; then
        echo "REMOTE_GUIDANCE_LAUNCHER must be executable when REMOTE_GUIDANCE_ID is set"
        exit 2
    fi
    GUIDANCE_ID_ASSIGNMENT[REMOTE_GUIDANCE_ID]=$((
        GUIDANCE_ID_ASSIGNMENT[REMOTE_GUIDANCE_ID] + 1))
fi
for vehicle in 0 1 2 3 4; do
    if (( GUIDANCE_ID_ASSIGNMENT[vehicle] != 1 )); then
        echo "vehicle ${vehicle} must be assigned exactly once across local and remote guidance"
        exit 2
    fi
done

SHADOW_ONLY=true
if [[ "${MODE}" == "avoidance" ]]; then
    SHADOW_ONLY=false
fi
EXHAUSTIVE_TEST_MODE=false
if [[ "${SEARCH_MODE}" == "exhaustive" ]]; then
    EXHAUSTIVE_TEST_MODE=true
fi
V4_SHADOW_ONLY=true
# Keep the Lockheed/AMAC comparison free of the project TC-CBF candidate
# gate.  TC-CBF experiments must opt in explicitly through the environment.
POSITIVE_MARGIN_FILTER_ENABLED=${POSITIVE_MARGIN_FILTER_ENABLED:-false}
if [[ "${V4_MODE}" == "cutover" ]]; then
    V4_SHADOW_ONLY=false
    POSITIVE_MARGIN_FILTER_ENABLED=false
fi
RUN_ID=${RUN_ID:-point_${MODE}_$(date +%Y%m%d_%H%M%S)}
# Common-NED targets and initial courses for the fixed pentagon spawn. The
# opposite-edge pattern sends vehicle i toward the midpoint of the initial
# positions of vehicles i+2 and i+3 (modulo five). Its straight paths cross
# the center but continue toward five distinct destinations.
if [[ "${TRAFFIC_PATTERN}" == "opposite_edge_crossing" ]]; then
    SPAWN_CONFIG=${HILS_ROOT}/config/spawn_point_convergence.yaml
    COORDINATE_CONFIG=${HILS_ROOT}/config/coordinate_point_convergence.yaml
    GUIDANCE_CONFIG=${HILS_ROOT}/config/point_convergence_guidance.yaml
    GUIDANCE_MODE=point_convergence
    SHOW_ASSIGNED_TARGETS=true
    TARGET_NORTHS=(97.746 237.500 463.627 463.627 237.500)
    TARGET_EASTS=(300.000 107.645 181.118 418.882 492.355)
    COURSES=(3.141592654 -1.884955309 -0.628318340 0.628318340 1.884955309)
elif [[ "${TRAFFIC_PATTERN}" == "leader_follower" || "${orbit_case}" == true ]]; then
    SPAWN_CONFIG=${HILS_ROOT}/config/spawn_leader_follower.yaml
    COORDINATE_CONFIG=${HILS_ROOT}/config/coordinate_leader_follower.yaml
    GUIDANCE_CONFIG=${COLLISION_WS}/src/collision_avoidance/config/flocking_params.yaml
    GUIDANCE_MODE=${TRAFFIC_PATTERN}
    SHOW_ASSIGNED_TARGETS=false
    TARGET_NORTHS=(0.0 0.0 0.0 0.0 0.0)
    TARGET_EASTS=(0.0 0.0 0.0 0.0 0.0)
    COURSES=(0.0 0.0 0.0 0.0 0.0)
elif [[ "${TRAFFIC_PATTERN}" == "formation" ]]; then
    SPAWN_CONFIG=${FORMATION_HILS}/config/spawn_config.yaml
    COORDINATE_CONFIG=${COLLISION_WS}/src/collision_avoidance/config/ros_params.yaml
    GUIDANCE_CONFIG=${COLLISION_WS}/src/collision_avoidance/config/flocking_params.yaml
    GUIDANCE_MODE=formation
    SHOW_ASSIGNED_TARGETS=false
    TARGET_NORTHS=(0.0 0.0 0.0 0.0 0.0)
    TARGET_EASTS=(0.0 0.0 0.0 0.0 0.0)
    COURSES=(0.0 0.0 0.0 0.0 0.0)
elif [[ "${TRAFFIC_PATTERN}" == "formation_pentagon" || "${TRAFFIC_PATTERN}" == "formation_random" ]]; then
    SPAWN_CONFIG=${HILS_ROOT}/config/spawn_point_convergence.yaml
    COORDINATE_CONFIG=${HILS_ROOT}/config/coordinate_point_convergence.yaml
    GUIDANCE_CONFIG=${COLLISION_WS}/src/collision_avoidance/config/flocking_params.yaml
    GUIDANCE_MODE=formation
    SHOW_ASSIGNED_TARGETS=false
    TARGET_NORTHS=(0.0 0.0 0.0 0.0 0.0)
    TARGET_EASTS=(0.0 0.0 0.0 0.0 0.0)
    COURSES=(0.0 0.0 0.0 0.0 0.0)
else
    SPAWN_CONFIG=${HILS_ROOT}/config/spawn_point_convergence.yaml
    COORDINATE_CONFIG=${HILS_ROOT}/config/coordinate_point_convergence.yaml
    GUIDANCE_CONFIG=${HILS_ROOT}/config/point_convergence_guidance.yaml
    GUIDANCE_MODE=point_convergence
    SHOW_ASSIGNED_TARGETS=true
    TARGET_NORTHS=(300.000 300.000 300.000 300.000 300.000)
    TARGET_EASTS=(300.000 300.000 300.000 300.000 300.000)
    COURSES=(3.141592654 -1.884955592 -0.628318531 0.628318531 1.884955592)
fi
TARGET_NORTHS_CSV=${TARGET_NORTHS[*]}
TARGET_NORTHS_CSV=${TARGET_NORTHS_CSV// /,}
TARGET_EASTS_CSV=${TARGET_EASTS[*]}
TARGET_EASTS_CSV=${TARGET_EASTS_CSV// /,}
BAG_DIR=${RESULT_ROOT}/rosbag/${RUN_ID}
LOG_DIR=${RESULT_ROOT}/log/${RUN_ID}
mkdir -p "${LOG_DIR}" "$(dirname "${BAG_DIR}")"

if [[ "${orbit_case}" == true && -z "${FORMATION_PLAN:-}" ]]; then
    FORMATION_PLAN=${LOG_DIR}/layout_plan.json
    FORMATION_CASE_ID=${FORMATION_CASE_ID:-1}
    python3 "${SCRIPT_DIR}/random_formation_layout.py" plan --seed "${GAZEBO_SEED:?}" \
        --count 1 --pattern "${layout_pattern}" --output "${FORMATION_PLAN}" || exit 2
fi
if [[ "${TRAFFIC_PATTERN}" == "formation_random" || "${orbit_case}" == true ]]; then
    : "${FORMATION_PLAN:?Set FORMATION_PLAN to the frozen random layout JSON}"
    : "${FORMATION_CASE_ID:?Set FORMATION_CASE_ID to a 1-based case number}"
    if [[ -e "${BAG_DIR}" ]]; then
        echo "[run] ERROR: result already exists: ${BAG_DIR}"
        exit 2
    fi
    python3 "${SCRIPT_DIR}/random_formation_layout.py" prepare \
        --plan "${FORMATION_PLAN}" --case "${FORMATION_CASE_ID}" --pattern "${layout_pattern}" \
        --output "${LOG_DIR}/initial_layout" || exit 2
    if [[ "${layout_pattern}" != disk ]]; then
        course_list=$(python3 -c 'import json,sys; print(*json.load(open(sys.argv[1]))["courses_rad"])' "${LOG_DIR}/initial_layout/case.json") || exit 2
        read -r -a COURSES <<< "$course_list"
    fi
    SPAWN_CONFIG=${LOG_DIR}/initial_layout/spawn.yaml
    COORDINATE_CONFIG=${LOG_DIR}/initial_layout/coordinate.yaml
fi

source /opt/ros/humble/setup.bash
source "${ROS2_WS}/install/setup.bash"
if [[ ! -f "${COLLISION_WS}/install/setup.bash" ]]; then
    echo "[run] ERROR: collision overlay is not built: ${COLLISION_WS}"
    exit 1
fi
source "${COLLISION_WS}/install/setup.bash"

AGENT_BIN=${MICRO_XRCE_AGENT_BIN:-/home/hmcl/workspace/swarm-fixed-wing/tools/micro-xrce-dds-agent/bin/MicroXRCEAgent}
AGENT_LIB_DIR=${MICRO_XRCE_AGENT_LIB_DIR:-$(dirname "${AGENT_BIN}")/../lib}
GUIDANCE_RUNNER=$(ros2 pkg prefix collision_avoidance)/lib/collision_avoidance/run_guidance_vehicle.sh
AGENT_PIDS=()
GUIDANCE_PIDS=()
GUIDANCE_IDS=()
CLOCK_PID=""
SIM_PID=""
BAG_PID=""
TRUTH_PID=""
CLEANED=0

require_running() {
    local label=$1 pid=$2 status=0
    kill -0 "$pid" 2>/dev/null && return 0
    wait "$pid" 2>/dev/null || status=$?
    if [[ "$pid" == "$BAG_PID" ]]; then BAG_PID=""; fi
    echo "[run] ERROR: $label exited before the end of the test (status $status, $(date -Is))." >&2
    exit 1
}

check_processes() {
    local i
    require_running "rosbag recorder" "$BAG_PID"
    require_running "simulation launcher" "$SIM_PID"
    for i in "${!GUIDANCE_PIDS[@]}"; do
        require_running "vehicle ${GUIDANCE_IDS[i]} guidance" "${GUIDANCE_PIDS[i]}"
    done
    for i in "${!AGENT_PIDS[@]}"; do
        require_running "vehicle $i XRCE agent" "${AGENT_PIDS[i]}"
    done
    if [[ -n "$TRUTH_PID" ]]; then require_running "Gazebo position recorder" "$TRUTH_PID"; fi
    if [[ -n "$CLOCK_PID" ]]; then require_running "onboard clock bridge" "$CLOCK_PID"; fi
}

stop_bag() {
    [[ -n "$BAG_PID" ]] || return 0
    local status=0 requested=0
    if kill -INT "$BAG_PID" 2>/dev/null; then requested=1; fi
    wait "$BAG_PID" 2>/dev/null || status=$?
    BAG_PID=""
    if (( !requested || (status != 0 && status != 130) )); then
        echo "[run] ERROR: rosbag recorder did not finish normally (status $status)." >&2
        return 1
    fi
}

cleanup() {
    [[ ${CLEANED} -eq 1 ]] && return
    CLEANED=1
    if [[ -n "${TRUTH_PID}" ]]; then
        kill -TERM "${TRUTH_PID}" 2>/dev/null || true
        wait "${TRUTH_PID}" || true
    fi
    stop_bag
    if [[ -n "${CLOCK_PID}" ]]; then
        kill -TERM "${CLOCK_PID}" 2>/dev/null || true
        wait "${CLOCK_PID}" 2>/dev/null || true
    fi
    for pid in "${GUIDANCE_PIDS[@]}"; do
        kill -TERM "${pid}" 2>/dev/null || true
    done
    for pid in "${GUIDANCE_PIDS[@]}"; do
        wait "${pid}" 2>/dev/null || true
    done
    if [[ -n "${SIM_PID}" ]] && kill -0 "${SIM_PID}" 2>/dev/null; then
        kill -TERM "${SIM_PID}" 2>/dev/null || true
        wait "${SIM_PID}" 2>/dev/null || true
    fi
    for pid in "${AGENT_PIDS[@]}"; do
        kill -TERM "${pid}" 2>/dev/null || true
    done
    for pid in "${AGENT_PIDS[@]}"; do
        wait "${pid}" 2>/dev/null || true
    done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

if [[ ! -x "${AGENT_BIN}" ]]; then
    echo "[run] ERROR: MicroXRCEAgent not executable: ${AGENT_BIN}"
    exit 1
fi
if [[ ! -x "${GUIDANCE_RUNNER}" ]]; then
    echo "[run] ERROR: shared guidance runner not executable: ${GUIDANCE_RUNNER}"
    exit 1
fi
if [[ ! -f "${AMAC_POLICY_CONFIG}" ]]; then
    echo "[run] ERROR: AMAC policy config not found: ${AMAC_POLICY_CONFIG}"
    exit 2
fi
# All five PX4 instances in one Gazebo Classic world share its sensor clock.
# Keep this opt-in and isolate parameter writes from the bench rootfs.
lockstep=$(python3 - "${AMAC_POLICY_CONFIG}" <<'PYCLOCK'
import sys
import yaml
with open(sys.argv[1]) as stream:
    config = yaml.safe_load(stream) or {}
params = config.get("/**", {}).get("ros__parameters", {})
print(int(params.get("amac_sitl_lockstep") is True))
PYCLOCK
) || exit 2
remote_clock=""
if [[ "$lockstep" != 1 ]]; then
    if [[ "${PX4_PARAM_UXRCE_DDS_SYNCT:-1}" != 1 ]]; then
        echo "[run] live evaluation needs real-time PX4 timestamp translation" >&2
        exit 2
    fi
    export PX4_PARAM_UXRCE_DDS_SYNCT=1
    if [[ -n "$REMOTE_GUIDANCE_ID" ]]; then
        remote_clock="/dev/shm/amac-clock-$(cat /proc/sys/kernel/random/uuid)"
    fi
fi
if [[ "${lockstep}" == 1 ]]; then
    if [[ -n "${REMOTE_GUIDANCE_ID}" || "${LOCAL_GUIDANCE_IDS_CSV}" != "0,1,2,3,4" ]]; then
        echo "[run] amac_sitl_lockstep requires five local Gazebo instances" >&2
        exit 2
    fi
    if [[ "${PX4_PARAM_UXRCE_DDS_SYNCT:-0}" != 0 ]]; then
        echo "[run] amac_sitl_lockstep conflicts with PX4_PARAM_UXRCE_DDS_SYNCT" >&2
        exit 2
    fi
    export PX4_PARAM_UXRCE_DDS_SYNCT=0
    PX4_SIM_INSTANCE_ROOT=$(realpath -m "${LOG_DIR}/px4_instances") || exit 2
    export PX4_SIM_INSTANCE_ROOT
    echo "[run] clock=Gazebo lockstep, per-agent timestamp translation off"
fi
if [[ "${GUIDANCE_MODE}" == "point_convergence" ]] \
        && ! grep -Eq 'test_guidance_mode:[[:space:]]*point_convergence' \
            "${GUIDANCE_CONFIG}"; then
    echo "[run] ERROR: HILS guidance config is not point_convergence: ${GUIDANCE_CONFIG}"
    exit 2
fi
if [[ -e "${BAG_DIR}" ]]; then
    echo "[run] ERROR: result already exists: ${BAG_DIR}"
    exit 2
fi

if [[ "${orbit_case}" == true ]]; then
    # Share the guidance profile's level-flight EAS floor with these five local PX4 processes.
    orbit_min_eas=$(python3 - "${GUIDANCE_CONFIG}" "${AMAC_POLICY_CONFIG}" <<'PYCFG'
import math
import os
import sys
import yaml

params = {}
for path in sys.argv[1:]:
    with open(path) as stream:
        params.update(yaml.safe_load(stream).get("/**", {}).get("ros__parameters", {}))
minimum = float(params["airspeed_min"])
if not (math.isfinite(minimum) and 0 < minimum <= float(params["airspeed_max"])):
    raise ValueError(f"invalid orbit airspeed limits: {minimum}")
requested = os.environ.get("PX4_PARAM_FW_AIRSPD_MIN")
if requested is not None and float(requested) != minimum:
    sys.exit(f"PX4_PARAM_FW_AIRSPD_MIN={requested} conflicts with the guidance minimum {minimum}")
print(minimum)
PYCFG
    ) || exit 2
    export PX4_SIM_INSTANCE_ROOT
    PX4_SIM_INSTANCE_ROOT=$(realpath -m "${LOG_DIR}/px4_instances") || exit 2
    export PX4_PARAM_FW_AIRSPD_MIN="${orbit_min_eas}"
    echo "[run] orbit guidance and PX4 FW_AIRSPD_MIN=${orbit_min_eas} m/s"
fi

echo "[run] pattern=${TRAFFIC_PATTERN} mode=${MODE} search=${SEARCH_MODE} v4_enabled=${V4_SAFE_CONTROL_ENABLED} v4=${V4_MODE} v4_architecture=${V4_CONTROL_ARCHITECTURE} policy=${EXECUTION_POLICY} ad_threshold=0m communication_delay_margin=${AMAC_COMMUNICATION_DELAY_MARGIN_M}m interaction_graph=${AMAC_INTERACTION_GRAPH_ENABLED} AD_screen=${AMAC_INTERACTION_GRAPH_AD_SCREEN_M}m active_switch_config=${AMAC_POLICY_CONFIG} local_guidance=${LOCAL_GUIDANCE_IDS_CSV} remote_guidance=${REMOTE_GUIDANCE_ID:-none} run_id=${RUN_ID} duration=${RUN_DURATION_SECONDS}s"
for vehicle in 0 1 2 3 4; do
    port=$((8888 + vehicle))
    pkill -KILL -f "MicroXRCEAgent udp4 -p ${port}" 2>/dev/null || true
    LD_LIBRARY_PATH="${AGENT_LIB_DIR}:${LD_LIBRARY_PATH:-}" \
        "${AGENT_BIN}" udp4 -p "${port}" \
        > "${LOG_DIR}/micro_xrce_${vehicle}.log" 2>&1 &
    AGENT_PIDS+=($!)
done
sleep 2

SPAWN_CONFIG_FILE="${SPAWN_CONFIG}" \
ROS_PARAMS_FILE="${COORDINATE_CONFIG}" \
    bash "${FORMATION_HILS}/scripts/launch_5vtol.sh" noshow \
    > "${LOG_DIR}/simulation.log" 2>&1 &
SIM_PID=$!

echo "[run] waiting for all five PX4 odometry topics"
READY=0
for attempt in $(seq 1 100); do
    if [[ -n "${ROS_DISCOVERY_SERVER:-}" ]]; then
        topic_list=$(ROS_SUPER_CLIENT=TRUE ros2 topic list \
            --no-daemon --spin-time 1 2>/dev/null || true)
    else
        topic_list=$(ros2 topic list --no-daemon --spin-time 1 2>/dev/null || true)
    fi
    ready_count=0
    for vehicle in 0 1 2 3 4; do
        if grep -q "^/px4_${vehicle}/fmu/out/vehicle_odometry$" \
                <<< "${topic_list}"; then
            ready_count=$((ready_count + 1))
        fi
    done
    if [[ ${ready_count} -eq 5 ]]; then
        READY=1
        echo "[run] PX4 topics ready after ${attempt}s"
        break
    fi
    if ! kill -0 "${SIM_PID}" 2>/dev/null; then
        echo "[run] ERROR: simulation launcher exited early"
        tail -80 "${LOG_DIR}/simulation.log" || true
        exit 1
    fi
    sleep 1
done
if [[ ${READY} -ne 1 ]]; then
    echo "[run] ERROR: PX4 topics did not become ready"
    exit 1
fi

if [[ "${TRAFFIC_PATTERN}" == "leader_follower" || "${orbit_case}" == true || "${RECORD_GAZEBO_TRUTH:-false}" == true ]]; then
    truth_options=()
    if [[ "${RECORD_GAZEBO_TRUTH:-false}" == true || "${TRAFFIC_PATTERN}" == leader_follower_three_lap || "${TRAFFIC_PATTERN}" == leader_follower_departure || "${TRAFFIC_PATTERN}" == leader_follower_sweep ]]; then truth_options+=(--headings); fi
    python3 "${HILS_ROOT}/analysis/record_leader_follower_truth.py" "${LOG_DIR}/gazebo_truth.csv" "${truth_options[@]}" &
    TRUTH_PID=$!
fi

if [[ -n "${ROS_DISCOVERY_SERVER:-}" ]]; then
    ROS_SUPER_CLIENT=TRUE \
        bash "${SCRIPT_DIR}/record_point_convergence_bag.sh" "${BAG_DIR}" \
        > "${LOG_DIR}/rosbag.log" 2>&1 &
else
    bash "${SCRIPT_DIR}/record_point_convergence_bag.sh" "${BAG_DIR}" \
        > "${LOG_DIR}/rosbag.log" 2>&1 &
fi
BAG_PID=$!
sleep 2
check_processes

launch_guidance() {
    local vehicle=$1
    local launcher=$2
    shift 2
    env \
        GUIDANCE_MODE="${GUIDANCE_MODE}" \
        POINT_TARGET_NORTH_M="${TARGET_NORTHS[$vehicle]}" \
        POINT_TARGET_EAST_M="${TARGET_EASTS[$vehicle]}" \
        PREFLIGHT_DESIRED_COURSE_RAD="${COURSES[$vehicle]}" \
        PREFLIGHT_DESIRED_GROUND_SPEED_MPS=20.0 \
        COLLISION_AVOIDANCE_SHADOW_ONLY="${SHADOW_ONLY}" \
        AVOIDANCE_EXECUTION_POLICY="${EXECUTION_POLICY}" \
        AMAC_COMMUNICATION_DELAY_MARGIN_M="${AMAC_COMMUNICATION_DELAY_MARGIN_M}" \
        AMAC_INTERACTION_GRAPH_ENABLED="${AMAC_INTERACTION_GRAPH_ENABLED}" \
        AMAC_INTERACTION_GRAPH_AD_SCREEN_M="${AMAC_INTERACTION_GRAPH_AD_SCREEN_M}" \
        AMAC_TRAJECTORY_LIBRARY_VERSION="${AMAC_TRAJECTORY_LIBRARY_VERSION}" \
        AMAC_AD_MASD_CONFIG_VERSION="${AMAC_AD_MASD_CONFIG_VERSION}" \
        MANEUVER_SELECTION_EXHAUSTIVE_TEST_MODE="${EXHAUSTIVE_TEST_MODE}" \
        V4_SAFE_CONTROL_ENABLED="${V4_SAFE_CONTROL_ENABLED}" \
        V4_SHADOW_ONLY="${V4_SHADOW_ONLY}" \
        V4_CONTROL_ARCHITECTURE="${V4_CONTROL_ARCHITECTURE}" \
        POSITIVE_MARGIN_FILTER_ENABLED="${POSITIVE_MARGIN_FILTER_ENABLED}" \
        "$@" "${launcher}" "${vehicle}" 5 \
        > "${LOG_DIR}/guidance_${vehicle}.log" 2>&1 &
    GUIDANCE_PIDS+=($!)
    GUIDANCE_IDS+=("$vehicle")
}

for vehicle in "${LOCAL_GUIDANCE_IDS[@]}"; do
    launch_guidance "${vehicle}" "${GUIDANCE_RUNNER}" AMAC_CLOCK_SOURCE=local \
        GUIDANCE_CONFIG="${GUIDANCE_CONFIG}" \
        AMAC_POLICY_CONFIG="${AMAC_POLICY_CONFIG}"
done
if [[ -n "${REMOTE_GUIDANCE_ID}" ]]; then
    launch_guidance "${REMOTE_GUIDANCE_ID}" "${REMOTE_GUIDANCE_LAUNCHER}" AMAC_CLOCK_SOURCE="$remote_clock" \
        GUIDANCE_CONFIG_NAME="$(basename "${GUIDANCE_CONFIG}")" \
        AMAC_POLICY_CONFIG_NAME="$(basename "${AMAC_POLICY_CONFIG}")"
    if [[ -n "$remote_clock" ]]; then
        python3 "${SCRIPT_DIR}/hybrid_evaluation_clock.py" "${REMOTE_SSH_TARGET}" \
            "${REMOTE_CONTAINER_NAME:-collision-avoidance-hils-agent-${REMOTE_GUIDANCE_ID}}" \
            "$remote_clock" > "${LOG_DIR}/evaluation_clock.log" 2>&1 &
        CLOCK_PID=$!
    fi
fi

echo "[run] waiting for all five guidance nodes to register"
REGISTERED=0
for attempt in $(seq 1 25); do
    check_processes
    registered_count=0
    for vehicle in 0 1 2 3 4; do
        if grep -Fq -e 'doRegister() succeeded' -e 'doRegister() 성공' \
                "${LOG_DIR}/guidance_${vehicle}.log" 2>/dev/null; then
            registered_count=$((registered_count + 1))
        fi
    done
    if [[ ${registered_count} -eq 5 ]]; then
        REGISTERED=1
        echo "[run] all guidance nodes registered after ${attempt}s"
        break
    fi
    sleep 1
done
if [[ ${REGISTERED} -ne 1 ]]; then
    echo "[run] ERROR: guidance registration timed out"
    exit 1
fi

deadline=$((SECONDS + RUN_DURATION_SECONDS))
route_tail=false
while (( SECONDS < deadline )); do
    check_processes
    if [[ "$route_tail" == false ]]; then
        if [[ "$TRAFFIC_PATTERN" == leader_follower_sweep ]] && grep -q 'ellipse lap complete' "$LOG_DIR/guidance_0.log"; then
            deadline=$((SECONDS + 5))
            route_tail=true
        elif [[ "$TRAFFIC_PATTERN" == leader_follower_departure ]] && grep -q 'route=large_orbit' "$LOG_DIR/guidance_0.log"; then
            # A 650 m circle at nominal 20 m/s takes 204 s. Record one full circuit.
            if (( SECONDS + 225 < deadline )); then deadline=$((SECONDS + 225)); fi
            route_tail=true
        fi
    fi
    sleep 1
done
check_processes
stop_bag || exit 1
cleanup
trap - EXIT INT TERM

if [[ ! -f "${BAG_DIR}/metadata.yaml" ]]; then
    echo "[run] ERROR: rosbag was not finalized"
    exit 1
fi

formation_ready_count=0
for vehicle in 0 1 2 3 4; do
    if grep -Fq -e '[Formation] activated' -e '[Formation] 활성화' \
            "${LOG_DIR}/guidance_${vehicle}.log" 2>/dev/null; then
        formation_ready_count=$((formation_ready_count + 1))
    fi
done
if [[ ${formation_ready_count} -ne 5 ]]; then
    echo "[run] ERROR: only ${formation_ready_count}/5 vehicles entered Formation; bag is not a valid avoidance sample"
    exit 1
fi

RESULT_ROOT="${RESULT_ROOT}" \
SCENARIO_LABEL="${TRAFFIC_PATTERN}" \
SHOW_ASSIGNED_TARGETS="${SHOW_ASSIGNED_TARGETS}" \
TARGET_NORTHS_CSV="${TARGET_NORTHS_CSV}" \
TARGET_EASTS_CSV="${TARGET_EASTS_CSV}" \
    bash "${SCRIPT_DIR}/process_point_convergence_bag.sh" "${RUN_ID}"
analysis_rc=$?
echo "[run] results: ${RESULT_ROOT} (analysis_rc=${analysis_rc})"
exit "${analysis_rc}"
