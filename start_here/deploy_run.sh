#!/bin/bash

# Exit immediately if a command exits with a non-zero status
set -e

# Enable starting the aircraft container from SSH with on-screen rendering (i.e. HEADLESS=false, e.g. HITL with a monitor on the Jetson)
if [[ -n "$SSH_CLIENT" ]]; then
  export DISPLAY=":0"
  XAUTHORITY="/run/user/$(id -u)/gdm/Xauthority"
  export XAUTHORITY
  echo "SSH session detected, setting DISPLAY=$DISPLAY and XAUTHORITY=$XAUTHORITY"
  AAS_SSH_OPTS="--volume $XAUTHORITY:$XAUTHORITY:ro --env XAUTHORITY=$XAUTHORITY"
fi

# Set up the aircraft
AUTOPILOT="${AUTOPILOT:-px4}" # Options: px4 (default), ardupilot, betaflight
HEADLESS="${HEADLESS:-true}" # Options: true (default), false 
CAMERA="${CAMERA:-true}" # Options: true (default), false
LIDAR="${LIDAR:-true}" # Options: true (default), false
ODOM="${ODOM:-none}" # Options: none (default), kissicp, openvins, fastlio, superodom, mimosa
CSLAM="${CSLAM:-false}" # Options: true, false (default), Swarm-SLAM across the drones (requires ODOM=fastlio or mimosa), or its results on the ground (GROUND=true)
# TODO: when adding FUSE_ODOM_IN_AP, set bit 10 of SERIAL1_OPTIONS (ArduPilot only)
# to prevent odom_adapter_node's MAVROS ODOMETRY messages (~7KB/s at 30Hz)
# from being forwarded over TELEM1 (the ground station radio link)
# Side effects: prevents QGC from receiving STATUSTEXT and PARAM_SET replies
#
SIM_SUBNET="${SIM_SUBNET:-10.42}" # Simulation subnet (default = 10.42)
AIR_SUBNET="${AIR_SUBNET:-10.22}" # Inter-vehicle subnet (default = 10.22)
SIM_ID="${SIM_ID:-100}" # Last byte of the simulation container IP (default = 100)
GROUND_ID="${GROUND_ID:-101}" # Last byte of the ground container IP (default = 101)
#
DRONE_TYPE="${DRONE_TYPE:-quad}" # Options: quad (default), vtol, tail
DRONE_ID="${DRONE_ID:-1}" # Id of aircraft (default = 1)
#
RECORD_ROSBAG="${RECORD_ROSBAG:-false}" # Options: true, false (default)
RECORD_VIDEO="${RECORD_VIDEO:-false}" # Options: true, false (default)
REMOTE_VIDEO_STREAMS="${REMOTE_VIDEO_STREAMS:-true}" # Options: true (default), false
VIDEO_STREAM_TRANSPORT="${VIDEO_STREAM_TRANSPORT:-tcp}" # Options: tcp (default), udp
DEV="${DEV:-false}" # Options: true, false (default)
HITL="${HITL:-false}" # Options: true, false (default)
GND_CONTAINER="${GND_CONTAINER:-true}" # Options: true (default), false
PX4_ROS2_LIB="${PX4_ROS2_LIB:-false}" # Options: true, false (default)

# Only used by ground-container (i.e., if GROUND is true)
GROUND="${GROUND:-false}" # Options: true, false (default)
QUAD_IDS="${QUAD_IDS:-}" # Comma-separated DRONE_IDs of the quadcopters, e.g. QUAD_IDS=2,3 (default = none)
VTOL_IDS="${VTOL_IDS:-}" # Comma-separated DRONE_IDs of the VTOLs, e.g. VTOL_IDS=5 (default = none)
TAIL_IDS="${TAIL_IDS:-}" # Comma-separated DRONE_IDs of the tailsitters, e.g. TAIL_IDS=7,8 (default = none)

# Find the script's path
SCRIPT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)

# Check env variables
source "${SCRIPT_DIR}/tests/check_env_vars.sh"
check_enum AUTOPILOT px4 ardupilot betaflight
check_enum ODOM none kissicp openvins fastlio superodom mimosa
check_enum DRONE_TYPE quad vtol tail
check_enum VIDEO_STREAM_TRANSPORT tcp udp
check_int DRONE_ID 1 99
for v in HEADLESS CAMERA LIDAR CSLAM RECORD_ROSBAG RECORD_VIDEO REMOTE_VIDEO_STREAMS DEV HITL GND_CONTAINER PX4_ROS2_LIB GROUND; do check_enum "$v" true false; done
if [[ "$ODOM" =~ ^(kissicp|fastlio|superodom|mimosa)$ && "$LIDAR" != "true" ]]; then abort "ODOM=$ODOM requires LIDAR=true"; fi
if [[ "$ODOM" =~ ^(openvins|mimosa)$ && "$CAMERA" != "true" ]]; then abort "ODOM=$ODOM requires CAMERA=true"; fi
if [[ "$CSLAM" == "true" && ! "$ODOM" =~ ^(fastlio|mimosa)$ && "$GROUND" != "true" ]]; then abort "CSLAM=true requires ODOM=fastlio or ODOM=mimosa"; fi
if [[ "$AUTOPILOT" == "betaflight" ]] && [[ "$DRONE_TYPE" != "quad" || "$HITL" == "true" ]]; then abort "AUTOPILOT=betaflight supports DRONE_TYPE=quad only, no HITL"; fi
for v in QUAD_IDS VTOL_IDS TAIL_IDS; do [[ "${!v}" =~ ^([1-9][0-9]?(,[1-9][0-9]?)*)?$ ]] || abort "$v='${!v}', expected comma-separated IDs in 1..99"; done
[[ -z $(echo "$QUAD_IDS,$VTOL_IDS,$TAIL_IDS" | tr ',' '\n' | grep . | sort | uniq -d) ]] || abort "Duplicate IDs in QUAD_IDS, VTOL_IDS, TAIL_IDS"
if [[ "$GROUND" == "true" && -z "$QUAD_IDS$VTOL_IDS$TAIL_IDS" ]]; then abort "GROUND=true requires at least one ID in QUAD_IDS, VTOL_IDS, or TAIL_IDS"; fi
for id in ${QUAD_IDS//,/ } ${VTOL_IDS//,/ } ${TAIL_IDS//,/ } $DRONE_ID; do (( id <= 10 )) || echo "WARNING: ID $id > 10 is not in the Zenoh peers and rosbag topics of aircraft.yml.erb" >&2; done
for v in SIM_ID GROUND_ID; do check_int "$v" 100 101; done
print_envvars

if [[ "$GROUND" == "true" ]]; then
  # This is a bit hacky, but allows using the deploy_run.sh script for the ground container
  # Without GPU requirements: --device /dev/dri --gpus all --env NVIDIA_DRIVER_CAPABILITIES=all
  # Forcing HEADLESS to false, opening REMOTE_VIDEO_STREAMS and SSH_CONNECTIONS
  # GND_TELEM_BAUD=230400 for use with point-to-multipoint Microhard telemetry
  xhost +local:docker # Grant access to the X server
  docker run -it --rm \
    --volume /tmp/.X11-unix:/tmp/.X11-unix:rw \
    --env DISPLAY=$DISPLAY --env QT_X11_NO_MITSHM=1 --env XDG_RUNTIME_DIR=$XDG_RUNTIME_DIR \
    --env HEADLESS=false --env AUTOPILOT=$AUTOPILOT --env CSLAM=$CSLAM \
    --env QUAD_IDS=$QUAD_IDS --env VTOL_IDS=$VTOL_IDS --env TAIL_IDS=$TAIL_IDS \
    --env SIMULATED_TIME=$HITL \
    --env ROS_DOMAIN_ID=$GROUND_ID \
    --env SIM_SUBNET=$SIM_SUBNET --env AIR_SUBNET=$AIR_SUBNET \
    --env HOST_INPUT_GID="$(getent group input | cut -d: -f3)" \
    --env REMOTE_VIDEO_STREAMS=true \
    --env SSH_CONNECTIONS=true \
    --env GND_TELEM_BAUD=230400 \
    --net=host \
    --privileged \
    --name ground-container \
    --volume ~/Downloads/:/aas/mounted_downloads_folder \
    ground-image
  exit 0
fi

# In dev mode, workspaces are mounted from the host
if [[ "$DEV" == "true" ]]; then
  DEV_OPTS="--entrypoint /bin/bash"
  DEV_OPTS+=" -v ${SCRIPT_DIR}/../aircraft/aircraft_ws/src:/aas/aircraft_ws/src:cached"
  DEV_OPTS+=" -v ${SCRIPT_DIR}/../ground/ground_ws/src/ground_system_msgs:/aas/aircraft_ws/src/ground_system_msgs:cached"
fi

if [ "$HEADLESS" = "false" ]; then
  # Grant access to the X server
  xhost +local:docker # Avoid this when building the TensorRT cache for the first time
fi

if [ "$HITL" = "true" ]; then
  DOCKER_RUN_FLAGS="-it --rm" # Interactive mode with auto-remove
else
  DOCKER_RUN_FLAGS="-d -t" # Detached mode
  if [[ "$DEV" == "true" ]]; then
    echo -e "\nWith DEV=true, attach directly to the bash shell:\n"
    echo -e "\t docker exec -it aircraft-container_$DRONE_ID bash\n"
  else
    echo -e "\nAttach to the Tmux session in the running 'aircraft-container':\n"
    echo -e "\t docker exec -it aircraft-container_$DRONE_ID tmux attach\n"
  fi
  echo -e "To stop all containers and remove stopped containers:\n"
  echo -e '\t docker ps -q | xargs -r docker stop && docker container prune -f\n'
fi

# Launch the aircraft container
docker run $DOCKER_RUN_FLAGS \
  --runtime nvidia \
  --volume /tmp/.X11-unix:/tmp/.X11-unix:rw --device /dev/dri --gpus all \
  --volume /tmp/argus_socket:/tmp/argus_socket --volume ~/tensorrt_cache/:/tensorrt_cache --device=/dev/ttyTHS1:/dev/ttyTHS1 \
  --env DISPLAY=$DISPLAY --env QT_X11_NO_MITSHM=1 --env NVIDIA_DRIVER_CAPABILITIES=all --env XDG_RUNTIME_DIR=$XDG_RUNTIME_DIR --env GST_DEBUG=3 \
  --env AUTOPILOT=$AUTOPILOT --env HEADLESS=$HEADLESS --env CAMERA=$CAMERA --env LIDAR=$LIDAR --env ODOM=$ODOM --env CSLAM=$CSLAM --env PX4_ROS2_LIB=$PX4_ROS2_LIB \
  --env HITL=$HITL --env SIMULATED_TIME=$HITL \
  --env DRONE_TYPE=$DRONE_TYPE --env DRONE_ID=$DRONE_ID \
  --env SIM_SUBNET=$SIM_SUBNET --env AIR_SUBNET=$AIR_SUBNET --env SIM_ID=$SIM_ID --env GROUND_ID=$GROUND_ID \
  --env GND_CONTAINER=$GND_CONTAINER \
  --env ROS_DOMAIN_ID=$DRONE_ID \
  --env REMOTE_VIDEO_STREAMS=$REMOTE_VIDEO_STREAMS --env VIDEO_STREAM_TRANSPORT=$VIDEO_STREAM_TRANSPORT \
  --env RECORD_ROSBAG=$RECORD_ROSBAG --env RECORD_VIDEO=$RECORD_VIDEO \
  --net=host \
  --privileged \
  --name aircraft-container_$DRONE_ID \
  --volume ~/Downloads/:/aas/mounted_downloads_folder \
  --volume ~/Downloads/aas_rosbags:/aas/rosbags \
  ${DEV_OPTS} \
  ${AAS_SSH_OPTS} \
  aircraft-image

# Check ONNX runtimes
# DEV=true HEADLESS=false ./deploy_run.sh
# docker exec -it aircraft-container_1 bash
# python3 -c "import onnxruntime as ort; print(ort.__version__); print(ort.get_available_providers())"
# tmuxinator start -p /aas/aircraft.yml.erb
