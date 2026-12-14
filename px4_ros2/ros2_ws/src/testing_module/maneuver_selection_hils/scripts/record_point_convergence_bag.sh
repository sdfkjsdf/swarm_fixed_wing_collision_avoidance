#!/usr/bin/env bash

set -o pipefail

OUTPUT_DIR=${1:?Usage: record_point_convergence_bag.sh OUTPUT_DIR}
TOPICS=()
for vehicle in 0 1 2 3 4; do
    TOPICS+=(
        "/common/px4_${vehicle}/trans_vehicle_odometry"
        "/common/px4_${vehicle}/maneuver_selection_decision"
        "/common/px4_${vehicle}/interaction_graph_diagnostics"
        "/common/px4_${vehicle}/trajectory_intent"
        "/common/px4_${vehicle}/trajectory_intent/selected"
        "/common/px4_${vehicle}/trajectory_intent/refresh"
        "/common/px4_${vehicle}/trajectory_intent/plan"
        "/px4_${vehicle}/fmu/out/vehicle_attitude"
        "/px4_${vehicle}/fmu/out/vtol_vehicle_status"
    )
    if [[ "${RECORD_DEPENDENCY_RETURN:-false}" == "true" ]]; then
        TOPICS+=("/common/px4_${vehicle}/return_dependency")
    elif [[ "${RECORD_JOINT_RETURN:-false}" == "true" ]]; then
        TOPICS+=("/common/px4_${vehicle}/return_coordination")
    fi
    if [[ "${MASD_DIAGNOSTICS_ENABLED:-false}" == "true" ]]; then
        TOPICS+=(
            "/common/px4_${vehicle}/maneuver_budget_trace"
            "/common/px4_${vehicle}/trans_estimator_trajectory_belief"
            "/px4_${vehicle}/fmu/out/timesync_status"
            "/px4_${vehicle}/fmu/in/fixed_wing_lateral_setpoint"
            "/px4_${vehicle}/fmu/in/fixed_wing_longitudinal_setpoint"
        )
    fi
done

# A test-only interface overlay must be selected after the workspace setup.
if [[ ( "${RECORD_JOINT_RETURN:-false}" == "true" || "${RECORD_DEPENDENCY_RETURN:-false}" == "true" ) && -n "${JOINT_RETURN_OVERLAY:-}" ]]; then
    export AMENT_PREFIX_PATH="${JOINT_RETURN_OVERLAY}:${AMENT_PREFIX_PATH:-}"
    export LD_LIBRARY_PATH="${JOINT_RETURN_OVERLAY}/lib:${LD_LIBRARY_PATH:-}"
    export PYTHONPATH="${JOINT_RETURN_OVERLAY}/lib/rosidl_generator_py:${PYTHONPATH:-}"
fi

# Keep the recorder off the Fast DDS shared-memory transport used by local flight nodes.
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
# The resilient SQLite profile uses WAL so a read-only progress query can overlap a write.
exec ros2 bag record \
    --storage sqlite3 \
    --storage-preset-profile resilient \
    --output "${OUTPUT_DIR}" \
    --max-cache-size 104857600 \
    "${TOPICS[@]}"
