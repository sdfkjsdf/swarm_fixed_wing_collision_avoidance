#!/usr/bin/env bash
# Local Gazebo preflight only: emulate the single receiving worker on the PC.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
bin="$(ros2 pkg prefix collision_avoidance)/lib/collision_avoidance"
export VEHICLE_ID="$1" TOTAL_AGENT_NUM="$2" GUIDANCE_BIN="$here/guidance_receiver.sh"
export LINK_TEST_GUIDANCE_EXEC="$bin/vtol_guidance_node"
exec "$bin/run_guidance_vehicle.sh" "$@"
