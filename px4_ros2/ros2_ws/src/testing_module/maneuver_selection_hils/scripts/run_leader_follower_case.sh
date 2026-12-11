#!/usr/bin/env bash
# Five local simulated PX4 vehicles, with reproducible initial positions.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
unset DISPLAY
export GAZEBO_MODEL_DATABASE_URI=""

case "${LEADER_FOLLOWER_SCENARIO:-three_lap}" in
    sweep|eastbound_sweep)
        if [[ "${LEADER_FOLLOWER_SCENARIO}" == eastbound_sweep ]]; then
            export SWEEP_LAYOUT_PATTERN=eastbound_sweep
        else
            export SWEEP_LAYOUT_PATTERN=parallel_sweep
        fi
        export TRAFFIC_PATTERN=leader_follower_sweep
        export GAZEBO_SEED=${GAZEBO_SEED:-$(python3 -c 'import secrets; print(secrets.randbits(31))')}
        default_duration=1200
        ;;
    departure)
        export TRAFFIC_PATTERN=leader_follower_departure
        export GAZEBO_SEED=${GAZEBO_SEED:-$(python3 -c 'import secrets; print(secrets.randbits(31))')}
        default_duration=1400
        ;;
    three_lap|orbit)
        if [[ "${LEADER_FOLLOWER_SCENARIO:-three_lap}" == three_lap ]]; then
            export TRAFFIC_PATTERN=leader_follower_three_lap
            default_duration=665
        else
            export TRAFFIC_PATTERN=leader_follower_orbit
            default_duration=255
        fi
        export GAZEBO_SEED=${GAZEBO_SEED:-$(python3 -c 'import secrets; print(secrets.randbits(31))')}
        ;;
    straight)
        export TRAFFIC_PATTERN=leader_follower GAZEBO_SEED=${GAZEBO_SEED:-21301}
        default_duration=130
        ;;
    *) echo "LEADER_FOLLOWER_SCENARIO must be sweep, eastbound_sweep, departure, three_lap, orbit or straight" >&2; exit 2 ;;
esac
export RUN_DURATION_SECONDS=${RUN_DURATION_SECONDS:-$default_duration}
export RUN_ID=${RUN_ID:-${TRAFFIC_PATTERN}_${1:-avoidance}_$(date +%Y%m%d_%H%M%S)}
export AMAC_POLICY_CONFIG=${AMAC_POLICY_CONFIG:-${COLLISION_WS:-${ROS2_WS:-/home/hmcl/workspace/swarm-fixed-wing/ros2_ws}}/src/collision_avoidance/config/amac_distributed_formation.yaml}
export AMAC_INTERACTION_GRAPH_ENABLED=${AMAC_INTERACTION_GRAPH_ENABLED:-true}
export AMAC_TRAJECTORY_LIBRARY_VERSION=${AMAC_TRAJECTORY_LIBRARY_VERSION:-2}
export POSITIVE_MARGIN_FILTER_ENABLED=false V4_SAFE_CONTROL_ENABLED=false GENERATE_VIDEO=false
exec bash "$here/run_point_convergence_case.sh" "${1:-avoidance}"
