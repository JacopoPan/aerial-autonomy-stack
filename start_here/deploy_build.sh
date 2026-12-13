#!/bin/bash

# Note: this script builds for arm64 and is tested on NVIDIA Jetson Orin NX 16GB

# Exit immediately if a command exits with a non-zero status
set -e

# Find the script's path
SCRIPT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)

# Set up the build
BUILD_ADVANCED_ODOM="${BUILD_ADVANCED_ODOM:-false}" # Options: true, false (default), build the ODOM backends
CLEAN_BUILD="${CLEAN_BUILD:-false}" # Options: true, false (default), rebuild everything from scratch
CLONE_ONLY="${CLONE_ONLY:-false}" # Options: true, false (default), clone the repos and skip the Docker builds
PREBUILT_DEPS="${PREBUILT_DEPS:-false}" # Options: true, false (default), use the pre-built stages on ghcr.io for everything (including the steps added by BUILD_ADVANCED_ODOM=true) except aircraft-manifests/aircraft-dev-image
BUILD_OPTS="${BUILD_OPTS:-}" # Extra `docker build` options, e.g. BUILD_OPTS=--progress=plain (default = none)

# Check env variables
source "${SCRIPT_DIR}/tests/check_env_vars.sh"
for v in BUILD_ADVANCED_ODOM CLEAN_BUILD CLONE_ONLY PREBUILT_DEPS; do check_enum "$v" true false; done
print_envvars

if [ "$CLEAN_BUILD" = "true" ]; then
  rm -rf "${SCRIPT_DIR}/../_github_clones"
  BUILD_OPTS="$BUILD_OPTS --no-cache" # If CLEAN_BUILD is "true", rebuild everything from scratch
  docker rmi aircraft-image:latest transitional-deps-image:latest ghcr.io/jacopopan/aircraft-image:deps-arm64 || true
  docker builder prune -f # Remove all dangling build cache to free up space
fi

# Create a folder (ignored by git) to clone GitHub repos
CLONE_DIR="${SCRIPT_DIR}/../_github_clones"
mkdir -p "$CLONE_DIR"

REPOS=( # Format: "URL;BRANCH;LOCAL_DIR_NAME"
  # Aircraft image
  "https://github.com/microsoft/onnxruntime.git;v1.31.1;onnxruntime" # Only for the deployment build
  "https://github.com/PX4/px4_msgs.git;release/1.17;px4_msgs"
  "https://github.com/Auterion/px4-ros2-interface-lib.git;release/1.17;px4-ros2-interface-lib"
  "https://github.com/eProsima/Micro-XRCE-DDS-Agent.git;master;Micro-XRCE-DDS-Agent"
  "https://github.com/Livox-SDK/Livox-SDK2.git;master;Livox-SDK2"
  "https://github.com/Livox-SDK/livox_ros_driver2.git;master;livox_ros_driver2"
)
ODOM_REPOS=( # Only used by the advanced-odom-true stage of aircraft.dockerfile
  "https://github.com/PRBonn/kiss-icp.git;main;kiss-icp"
  "https://github.com/rpng/open_vins.git;master;open_vins"
  "https://github.com/MIT-SPARK/spark-fast-lio.git;main;spark-fast-lio"
  "https://github.com/MIT-SPARK/KISS-Matcher.git;main;KISS-Matcher"
  "https://github.com/superxslam/SuperOdom.git;ros2;SuperOdom"
  "https://github.com/ntnu-arl/mimosa.git;dev/ros2;mimosa"
  "https://github.com/lajoiepy/cslam_interfaces.git;main;cslam_interfaces"
  "https://github.com/lajoiepy/cslam.git;main;cslam"
)
if [ "$BUILD_ADVANCED_ODOM" = "true" ]; then REPOS+=("${ODOM_REPOS[@]}"); fi
if [ "$PREBUILT_DEPS" = "true" ] && [ "$CLONE_ONLY" = "false" ]; then
  REPOS=() # Building with the pre-built stages on ghcr.io does not need the clones
fi

for repo_info in "${REPOS[@]}"; do
  IFS=';' read -r url branch dir <<< "$repo_info" # Split the string into URL, BRANCH, and DIR
  TARGET_DIR="${CLONE_DIR}/${dir}"
  if [ -d "$TARGET_DIR" ]; then
    cd "$TARGET_DIR"
    BRANCH=$(git branch --show-current)
    TAGS=$(git tag --points-at HEAD | paste -sd, -)
    HEAD_INFO=$(git log -1 --format='%h %cs (%cr)')
    printf '%-30s %-20s %-20s %s\n' "$dir" "${BRANCH:-[detached]}" "$TAGS" "$HEAD_INFO"
    # The script does not automatically pull changes for already cloned repos (as they should be on fixed tags)
    # This avoids breaking the Docker cache but it requires manually deleting the _github_clones folder for branch/tag updates
    # git pull
    # git submodule update --init --recursive --depth 1
    cd "$CLONE_DIR"
  else
    echo "Clone not found, cloning ${dir}..."
    TEMP_DIR="${TARGET_DIR}_temp"
    rm -rf "$TEMP_DIR" # Clean up any failed clone from a previous run
    for attempt in 1 2 3; do # Up to 3 tries
      git clone --depth 1 --shallow-submodules --branch "$branch" --recursive "$url" "$TEMP_DIR" && break
      echo "Clone of ${dir} failed (attempt ${attempt}/3), retrying..."
      rm -rf "$TEMP_DIR"
      sleep 2
    done
    [ -d "$TEMP_DIR" ] || { echo "ERROR: could not clone ${dir}"; exit 1; }
    mv "$TEMP_DIR" "$TARGET_DIR"
  fi
done

if [ "$CLONE_ONLY" = "true" ]; then
  echo -e "Skipping Docker build"
else
  if [ "$PREBUILT_DEPS" = "true" ]; then # Pull and tag with a local name all stages up to and including ros2-px4msgs-dds-mavros-yolo-ort-odom-analysis-models-image from ghcr.io
    docker image inspect transitional-deps-image >/dev/null 2>&1 || { docker pull ghcr.io/jacopopan/aircraft-image:deps-arm64 && docker tag ghcr.io/jacopopan/aircraft-image:deps-arm64 transitional-deps-image; }
    BUILD_OPTS="$BUILD_OPTS --build-context ros2-px4msgs-dds-mavros-yolo-ort-odom-analysis-models-image=docker-image://transitional-deps-image"
  else
    # Keep the base image local, so cached builds also work offline
    docker image inspect nvcr.io/nvidia/cuda:13.3.1-tensorrt-devel-ubuntu24.04 >/dev/null 2>&1 || docker pull nvcr.io/nvidia/cuda:13.3.1-tensorrt-devel-ubuntu24.04
  fi
  docker build $BUILD_OPTS --build-arg BUILD_ADVANCED_ODOM="${BUILD_ADVANCED_ODOM}" -t aircraft-image -f "${SCRIPT_DIR}/docker/aircraft.dockerfile" "${SCRIPT_DIR}/.."
fi
