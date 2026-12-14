#!/usr/bin/env bash
# Build just the onboard package and its two pinned ROS dependencies.
set -euo pipefail

usage() {
    echo "Usage: $0 [--revision COMMIT] [--deps-src DIR] [--prepare-only NEW_DIR] [--tag IMAGE]"
}
revision=HEAD
deps=
output=
tag=
while (( $# )); do
    case "$1" in
        -h|--help) usage; exit 0 ;;
        --revision) revision=${2:?Missing revision} ;;
        --deps-src) deps=${2:?Missing dependency source directory} ;;
        --prepare-only) output=${2:?Missing destination} ;;
        --tag) tag=${2:?Missing image tag} ;;
        *) usage >&2; exit 2 ;;
    esac
    shift 2
done

here=$(cd -- "$(dirname -- "$0")" && pwd)
repo=$(git -C "$here" rev-parse --show-toplevel)
commit=$(git -C "$repo" rev-parse --verify --end-of-options "$revision^{commit}")
workspace=px4_ros2/ros2_ws
if [[ -z $output ]]; then
    command -v docker >/dev/null || { echo "Docker is required to build the image." >&2; exit 1; }
fi
scratch=$(mktemp -d)
trap 'rm -rf -- "$scratch"' EXIT
context="$scratch/context"
mkdir -p "$context/docker" "$context/src/collision_avoidance"
cp "$here"/{Dockerfile,entrypoint.sh,build_context.sh} "$context/docker/"
git -C "$repo" archive "$commit:$workspace/src/collision_avoidance" |
    tar -xf - -C "$context/src/collision_avoidance"
git -C "$repo" show "$commit:$workspace/px4_dependencies.repos" > "$scratch/deps.repos"
echo "$commit" > "$context/REVISION"

# Read the two fields from each src/<name> block in px4_dependencies.repos.
field() {
    awk -v key="src/$1:" -v field="$2:" '
        /^  [^ ]/ { active = ($1 == key) }
        active && $1 == field { print $2 }
    ' "$scratch/deps.repos"
}

for name in px4_msgs px4-ros2-interface-lib; do
    url=$(field "$name" url)
    sha=$(field "$name" version)
    if [[ ! $url =~ ^https://github.com/[A-Za-z0-9._/-]+$ || ! $sha =~ ^[0-9a-f]{40}$ ]]; then
        echo "Invalid or missing pin for $name in px4_dependencies.repos" >&2
        exit 1
    fi
    if [[ -n $deps ]]; then
        checkout="$deps/$name"
        export GIT_ALLOW_PROTOCOL=file
    else
        checkout="$scratch/$name"
        git init -q "$checkout"
        git -C "$checkout" fetch -q --no-tags --depth=1 "$url" "$sha"
    fi
    git -C "$checkout" cat-file -e "$sha^{commit}"
    mkdir "$context/src/$name"
    git -C "$checkout" archive "$sha" | tar -xf - -C "$context/src/$name"
    echo "$name $sha" | tee -a "$context/DEPENDENCIES"
done
test -s "$context/src/px4_msgs/msg/EstimatorTrajectoryBelief.msg"
test -s "$context/src/px4-ros2-interface-lib/px4_ros2_cpp/package.xml"
echo "collision_avoidance $commit"
if [[ -n $output ]]; then
    mkdir -- "$output"
    cp -a "$context/." "$output/"
    echo "Prepared $output"
else
    bash "$context/docker/build_context.sh" "$tag"
fi
