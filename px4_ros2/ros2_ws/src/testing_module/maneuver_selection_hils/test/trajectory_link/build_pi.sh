#!/usr/bin/env bash
# Build from the committed collision_avoidance tree, never from a dirty overlay.
set -euo pipefail
: "${REMOTE_SSH_TARGET:?}" "${REMOTE_DOCKER_IMAGE:?use a new test-only tag}"
[[ "$REMOTE_DOCKER_IMAGE" =~ ^collision-avoidance:linktest-[a-zA-Z0-9._-]+$ ]] || exit 2
here=$(cd "$(dirname "$0")" && pwd)
ws=$(cd "$here/../../../../.." && pwd)
repo=$(git -C "$ws" rev-parse --show-toplevel)
prefix=$(git -C "$ws" rev-parse --show-prefix)
ctx=$(mktemp -d /tmp/acas-link-build-XXXXXX)
git -C "$repo" archive --format=tar --prefix=src/collision_avoidance/ \
    "HEAD:${prefix}src/collision_avoidance" | tar -xf - -C "$ctx"
cp "$here/Dockerfile" "$here/guidance_receiver.sh" "$ctx/"
printf 'Source %s; staging %s\n' "$(git -C "$repo" rev-parse HEAD)" "$ctx"
tar -cf - -C "$ctx" . | ssh -o BatchMode=yes "$REMOTE_SSH_TARGET" \
    docker build --cpuset-cpus=0,1 -t "$REMOTE_DOCKER_IMAGE" -
