#!/usr/bin/env bash
set -eu
[[ "${VEHICLE_ID:?}" == 0 && "${TOTAL_AGENT_NUM:?}" == 5 ]] || exit 2
remaps=()
for peer in 1 2 3 4; do
    remaps+=(-r "/common/px4_${peer}/trajectory_intent:=/test/pc_to_pi_delay/px4_${peer}/trajectory_intent")
done
exec "${LINK_TEST_GUIDANCE_EXEC:-/ros2_ws/install/collision_avoidance/lib/collision_avoidance/vtol_guidance_node}" "$@" "${remaps[@]}"
