#!/usr/bin/env bash
# Run from a context created by build_pi.sh (also usable after extraction).
set -euo pipefail
cd -- "$(dirname -- "$0")/.."
revision=$(cat REVISION)
[[ $revision =~ ^[0-9a-f]{40}$ ]]
image=${1:-collision-avoidance:${revision:0:12}-arm64}
docker build --platform linux/arm64 --label "org.opencontainers.image.revision=$revision" \
    -t "$image" -f docker/Dockerfile .
platform=$(docker image inspect --format '{{.Os}}/{{.Architecture}}' "$image")
[[ $platform == linux/arm64 ]] || { echo "Unexpected image platform: $platform" >&2; exit 1; }

# Check the install in an isolated container. No device access or ROS nodes.
docker run --rm --network none --platform linux/arm64 --entrypoint /bin/bash "$image" -ec '
    source /opt/ros/humble/setup.bash
    source /ros2_ws/install/setup.bash
    ros2 interface show px4_msgs/msg/EstimatorTrajectoryBelief >/dev/null
    ros2 interface show collision_avoidance/msg/TrajectoryIntentPlan >/dev/null
    lib="$(ros2 pkg prefix collision_avoidance)/lib/collision_avoidance"
    test -x "$lib/run_guidance_vehicle.sh"
    test -x "$lib/vtol_guidance_node"
    linked=$(ldd "$lib/vtol_guidance_node")
    if grep -q "not found" <<< "$linked"; then echo "$linked" >&2; exit 1; fi
'
echo "Verified $image ($platform)"
