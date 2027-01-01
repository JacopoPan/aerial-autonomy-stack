#!/bin/bash

# Exit immediately if a command exits with a non-zero status
set -e

# Set up the simulation
AUTOPILOT="${AUTOPILOT:-px4}" # Options: px4 (default), ardupilot, betaflight
HEADLESS="${HEADLESS:-false}" # Options: true, false (default)
CAMERA="${CAMERA:-true}" # Options: true (default), false
LIDAR="${LIDAR:-true}" # Options: true (default), false 
ODOM="${ODOM:-none}" # Options: none (default), kissicp, openvins, fastlio, superodom, mimosa
CSLAM="${CSLAM:-false}" # Options: true, false (default), Swarm-SLAM across the drones (requires ODOM=fastlio or mimosa)
GNSS="${GNSS:-nominal}" # Options: nominal (default), contested, none
#
SIM_SUBNET="${SIM_SUBNET:-10.42}" # Simulation subnet (default = 10.42) Note: this is overridden if INSTANCE != 0
AIR_SUBNET="${AIR_SUBNET:-10.22}" # Inter-vehicle subnet (default = 10.22) Note: this is overridden if INSTANCE != 0
SIM_ID="${SIM_ID:-100}" # Last byte of the simulation container IP (default = 100)
GROUND_ID="${GROUND_ID:-101}" # Last byte of the ground container IP (default = 101)
GND_LAN_IP="${GND_LAN_IP:-}" # Ground container IP on a wired LAN of this computer, e.g. 10.30.90.102 to share its ROS_DOMAIN_ID with another computer on 10.30/16 (default = none)
#
NUM_QUADS="${NUM_QUADS:-1}" # Number of quadcopters (default = 1)
NUM_VTOLS="${NUM_VTOLS:-0}" # Number of VTOLs (default = 0)
NUM_TAILS="${NUM_TAILS:-0}" # Number of tailsitters (default = 0)
WORLD="${WORLD:-impalpable_greyness}" # Options: impalpable_greyness (default), apple_orchard, crematoria, livo_bench, shibuya_crossing, swiss_town, waterworld
#
RECORD_ROSBAG="${RECORD_ROSBAG:-false}" # Options: true, false (default)
DEV="${DEV:-false}" # Options: true, false (default)
HITL="${HITL:-false}" # Options: true, false (default)
GND_CONTAINER="${GND_CONTAINER:-true}" # Options: true (default), false
PX4_ROS2_LIB="${PX4_ROS2_LIB:-false}" # Options: true, false (default)
RTF="${RTF:-1.0}" # Real-time factor (default = 1.0), set to <=0.0 for as fast as possible execution
START_AS_PAUSED="${START_AS_PAUSED:-false}" # Options: true, false (default)
INSTANCE="${INSTANCE:-0}" # Integer ID to make docker network/container names unique as well as offsetting the second byte of the subnets (default = 0)
# Note: the analysis/plotting env variable is used by this script on cleanup and NOT passed to any container
PLOT="${PLOT:-false}" # Options: true, false (default)

# Detect the environment (Ubuntu/GNOME, WSL, etc.)
if echo "$XDG_CURRENT_DESKTOP" | grep -qi "gnome"; then
  DESK_ENV="gnome"
elif grep -qEi "(Microsoft|WSL)" /proc/version &> /dev/null; then
  DESK_ENV="wsl"
else
  echo "Untested (non-GNOME, non-WSL) desktop environment, exiting."
  exit 1
fi
echo "Desktop environment: $DESK_ENV"

# Find the script's path
SCRIPT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)

# Check env variables
source "${SCRIPT_DIR}/tests/check_env_vars.sh"
check_enum AUTOPILOT px4 ardupilot betaflight
check_enum ODOM none kissicp openvins fastlio superodom mimosa
check_enum GNSS nominal contested none
check_enum WORLD impalpable_greyness apple_orchard crematoria livo_bench shibuya_crossing swiss_town waterworld
for v in HEADLESS CAMERA LIDAR CSLAM RECORD_ROSBAG DEV HITL GND_CONTAINER PX4_ROS2_LIB START_AS_PAUSED PLOT; do check_enum "$v" true false; done
if [[ "$ODOM" =~ ^(kissicp|fastlio|superodom|mimosa)$ && "$LIDAR" != "true" ]]; then abort "ODOM=$ODOM requires LIDAR=true"; fi
if [[ "$ODOM" =~ ^(openvins|mimosa)$ && "$CAMERA" != "true" ]]; then abort "ODOM=$ODOM requires CAMERA=true"; fi
if [[ "$CSLAM" == "true" && ! "$ODOM" =~ ^(fastlio|mimosa)$ ]]; then abort "CSLAM=true requires ODOM=fastlio or ODOM=mimosa"; fi
for v in NUM_QUADS NUM_VTOLS NUM_TAILS; do check_int "$v" 0 99; done
if [[ "$AUTOPILOT" == "betaflight" ]] && [[ "$HITL" == "true" || "$PLOT" == "true" || $((NUM_VTOLS + NUM_TAILS)) -gt 0 ]]; then abort "AUTOPILOT=betaflight supports quads only, no HITL, no PLOT"; fi
for v in SIM_ID GROUND_ID; do check_int "$v" 100 101; done
check_int INSTANCE 0 99
check_num RTF
if [[ "$PX4_ROS2_LIB" == "true" && "$RTF" != "1.0" ]]; then echo "WARNING: PX4_ROS2_LIB=true sets RTF=1.0 (was RTF=$RTF)" >&2; RTF=1.0; fi
if [[ "$AUTOPILOT" == "betaflight" && "$RTF" != "1.0" ]]; then echo "WARNING: AUTOPILOT=betaflight sets RTF=1.0 (was RTF=$RTF)" >&2; RTF=1.0; fi
print_envvars

# The autopilots fuse ODOM's odometry when the GNSS is contested or none
FUSE_ODOM_IN_AP=false
if [[ "$ODOM" != "none" && "$GNSS" != "nominal" ]]; then FUSE_ODOM_IN_AP=true; fi

# Set unique subnets and container/network names based on INSTANCE
SIM_BYTE_1=$(echo "$SIM_SUBNET" | cut -d'.' -f1)
SIM_BYTE_2=$(echo "$SIM_SUBNET" | cut -d'.' -f2)
SIM_SUBNET="${SIM_BYTE_1}.$((SIM_BYTE_2 + INSTANCE))"
AIR_BYTE_1=$(echo "$AIR_SUBNET" | cut -d'.' -f1)
AIR_BYTE_2=$(echo "$AIR_SUBNET" | cut -d'.' -f2)
AIR_SUBNET="${AIR_BYTE_1}.$((AIR_BYTE_2 + INSTANCE))"
SIM_NET_NAME="aas-sim-network-inst${INSTANCE}"
AIR_NET_NAME="aas-air-network-inst${INSTANCE}"
SIM_CONT_NAME="simulation-container-inst${INSTANCE}"
GND_CONT_NAME="ground-container-inst${INSTANCE}"

# In dev mode, workspaces are mounted from the host
if [[ "$DEV" == "true" ]]; then
  DEV_SIM_OPTS="--entrypoint /bin/bash"
  DEV_SIM_OPTS+=" -v ${SCRIPT_DIR}/../simulation/simulation_ws/src:/aas/simulation_ws/src:cached"
  DEV_SIM_OPTS+=" -v ~/Downloads/:/aas/mounted_downloads_folder:cached"
  #
  DEV_GND_OPTS="--entrypoint /bin/bash"
  DEV_GND_OPTS+=" -v ${SCRIPT_DIR}/../ground/ground_ws/src:/aas/ground_ws/src:cached"
  DEV_GND_OPTS+=" -v ~/Downloads/:/aas/mounted_downloads_folder:cached"
  #
  DEV_AIR_OPTS="--entrypoint /bin/bash"
  DEV_AIR_OPTS+=" -v ${SCRIPT_DIR}/../aircraft/aircraft_ws/src:/aas/aircraft_ws/src:cached"
  DEV_AIR_OPTS+=" -v ${SCRIPT_DIR}/../ground/ground_ws/src/ground_system_msgs:/aas/aircraft_ws/src/ground_system_msgs:cached"
  DEV_AIR_OPTS+=" -v ~/Downloads/:/aas/mounted_downloads_folder:cached"
fi

# (optional, SITL only) LAN for the ground container (e.g., to play rosbags from a separate computer on the same ROS_DOMAIN_ID)
if [[ "$HITL" == "false" && -n "$GND_LAN_IP" ]]; then
  GND_LAN_INTERFACE=$(ip -o -4 route show match "$GND_LAN_IP" scope link | awk '{print $3; exit}') # Interface that contains GND_LAN_IP, e.g. enx9c69d3441166
  GND_LAN_SUBNET=$(ip -o -4 route show match "$GND_LAN_IP" scope link | awk '{print $1; exit}') # Subnet that contains GND_LAN_IP, e.g. 10.30.0.0/16
  GND_LAN_NET_NAME="aas-lan-network-inst${INSTANCE}"
  [[ -n "$GND_LAN_INTERFACE" ]] || abort "GND_LAN_IP=$GND_LAN_IP is not in the subnet of a network interface of this computer (is the link up?)"
  [[ -z "$(ip -o -4 addr show to "$GND_LAN_IP")" ]] || abort "GND_LAN_IP=$GND_LAN_IP is this computer's own address: use a different one"
  # A macvlan network gives the ground container its own network card on the LAN adapter (own MAC address and GND_LAN_IP), as if it were one more computer on the cable
  # Note: Linux blocks traffic between a macvlan and its own host, so the host computer cannot reach GND_LAN_IP while running this
  docker network inspect $GND_LAN_NET_NAME >/dev/null 2>&1 || docker network create -d macvlan -o parent=$GND_LAN_INTERFACE --subnet=$GND_LAN_SUBNET $GND_LAN_NET_NAME
fi

# Create docker networks for SITL
if [[ "$HITL" == "false" ]]; then
  docker network inspect $SIM_NET_NAME >/dev/null 2>&1 || docker network create --subnet=${SIM_SUBNET}.0.0/16 $SIM_NET_NAME
  docker network inspect $AIR_NET_NAME >/dev/null 2>&1 || docker network create --subnet=${AIR_SUBNET}.0.0/16 $AIR_NET_NAME
fi

# Grant access to the X server
if command -v xhost >/dev/null 2>&1; then 
  xhost +local:docker
fi

# WSL-specific options
WSL_OPTS="--env WAYLAND_DISPLAY=$WAYLAND_DISPLAY --env PULSE_SERVER=$PULSE_SERVER --volume /usr/lib/wsl:/usr/lib/wsl \
--env MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA --env LD_LIBRARY_PATH=/usr/lib/wsl/lib --env LIBGL_ALWAYS_SOFTWARE=0"

# Get display dimensions
resolution=$(xrandr 2>/dev/null | grep " connected primary" | grep -oE '[0-9]+x[0-9]+' | head -1)
if [[ ! "$resolution" =~ ^[0-9]+x[0-9]+$ ]]; then
  resolution=$(xrandr 2>/dev/null | grep " connected" | grep -oE '[0-9]+x[0-9]+' | head -1) # Fallback
fi
if [[ "$resolution" =~ ^[0-9]+x[0-9]+$ ]]; then
  SCREEN_WIDTH=$(echo "$resolution" | cut -d'x' -f1)
  SCREEN_HEIGHT=$(echo "$resolution" | cut -d'x' -f2)
  echo "Detected display: ${SCREEN_WIDTH}x${SCREEN_HEIGHT}"
else
  SCREEN_WIDTH=1920
  SCREEN_HEIGHT=1080
  echo "Fallback resolution to ${SCREEN_WIDTH}x${SCREEN_HEIGHT} default"
fi

# Function to calculate terminal position based on ID
calculate_terminal_position() {
  local xterm_id=$1
  SCREEN_SCALE=$((SCREEN_HEIGHT * 100 / 1080)) # Full HD = 100%
  X_POS=$(( (50 + xterm_id * 50) * SCREEN_SCALE / 100 ))
  Y_POS=$(( (xterm_id * 125) * SCREEN_SCALE / 100 ))
}

# Setup terminal dimensions and enable Shift+Ctrl+c, Shift+Ctrl+v copy-paste in Xterm
TERM_COLS=100
TERM_ROWS=32
FONT_SIZE=10
XTERM_CONFIG_ARGS=(
  -xrm 'XTerm*selectToClipboard: true'
  -xrm 'XTerm*VT100.Translations: #override \
    Ctrl Shift <Key>C: copy-selection(CLIPBOARD) \n\
    Ctrl Shift <Key>V: insert-selection(CLIPBOARD)'
)

# Launch the simulation container
DOCKER_CMD="docker run -it --rm \
  --volume /tmp/.X11-unix:/tmp/.X11-unix:rw --device /dev/dri --gpus all \
  --env DISPLAY=$DISPLAY --env QT_X11_NO_MITSHM=1 --env NVIDIA_DRIVER_CAPABILITIES=all --env XDG_RUNTIME_DIR=$XDG_RUNTIME_DIR --env GST_DEBUG=3 \
  --env __NV_PRIME_RENDER_OFFLOAD=1 --env __GLX_VENDOR_LIBRARY_NAME=nvidia \
  --env AUTOPILOT=$AUTOPILOT --env HEADLESS=$HEADLESS --env CAMERA=$CAMERA --env LIDAR=$LIDAR --env ODOM=$ODOM --env GNSS=$GNSS --env FUSE_ODOM_IN_AP=$FUSE_ODOM_IN_AP \
  --env NUM_QUADS=$NUM_QUADS --env NUM_VTOLS=$NUM_VTOLS --env NUM_TAILS=$NUM_TAILS --env WORLD=$WORLD \
  --env SIMULATED_TIME=true --env RTF=$RTF --env START_AS_PAUSED=$START_AS_PAUSED \
  --env SIM_SUBNET=$SIM_SUBNET --env GROUND_ID=$GROUND_ID \
  --env GND_CONTAINER=$GND_CONTAINER \
  --env ROS_DOMAIN_ID=$SIM_ID \
  --env HOST_INPUT_GID=$(getent group input | cut -d: -f3) \
  --privileged \
  --name $SIM_CONT_NAME"
# Configure network for HITL or SITL
if [[ "$HITL" == "true" ]]; then
  DOCKER_CMD="$DOCKER_CMD --net=host"
else
  DOCKER_CMD="$DOCKER_CMD --network name=$SIM_NET_NAME,ip=${SIM_SUBNET}.90.${SIM_ID}"
fi
# Add WSL-specific options and complete the command
if [[ "$DESK_ENV" == "wsl" ]]; then
  DOCKER_CMD="$DOCKER_CMD $WSL_OPTS"
fi
DOCKER_CMD="$DOCKER_CMD ${DEV_SIM_OPTS} simulation-image"
calculate_terminal_position 0
xterm "${XTERM_CONFIG_ARGS[@]}" -title "Simulation" -fa Monospace -fs $FONT_SIZE -bg black -fg white \
  -geometry "${TERM_COLS}x${TERM_ROWS}+${X_POS}+${Y_POS}" -hold -e bash -c "$DOCKER_CMD" &

if [[ "$HITL" == "false" ]]; then

  if [[ "$GND_CONTAINER" == "true" ]]; then
    sleep 1.0 # Limit resource usage
    # Launch the ground container
    DOCKER_CMD="docker run -it --rm \
      --volume /tmp/.X11-unix:/tmp/.X11-unix:rw --device /dev/dri --gpus all \
      --env DISPLAY=$DISPLAY --env QT_X11_NO_MITSHM=1 --env NVIDIA_DRIVER_CAPABILITIES=all --env XDG_RUNTIME_DIR=$XDG_RUNTIME_DIR --env GST_DEBUG=3 \
      --env __NV_PRIME_RENDER_OFFLOAD=1 --env __GLX_VENDOR_LIBRARY_NAME=nvidia \
      --env HEADLESS=$HEADLESS --env AUTOPILOT=$AUTOPILOT --env CSLAM=$CSLAM \
      --env QUAD_IDS=$(seq -s, 1 $NUM_QUADS) \
      --env VTOL_IDS=$(seq -s, $((NUM_QUADS + 1)) $((NUM_QUADS + NUM_VTOLS))) \
      --env TAIL_IDS=$(seq -s, $((NUM_QUADS + NUM_VTOLS + 1)) $((NUM_QUADS + NUM_VTOLS + NUM_TAILS))) \
      --env SIMULATED_TIME=true \
      --env ROS_DOMAIN_ID=$GROUND_ID --env SIM_SUBNET=$SIM_SUBNET --env AIR_SUBNET=$AIR_SUBNET \
      --env HOST_INPUT_GID=$(getent group input | cut -d: -f3) \
      --network name=$SIM_NET_NAME,ip=${SIM_SUBNET}.90.${GROUND_ID} \
      --network name=$AIR_NET_NAME,ip=${AIR_SUBNET}.90.${GROUND_ID} \
      --privileged \
      --name $GND_CONT_NAME"
    if [[ -n "$GND_LAN_IP" ]]; then
      DOCKER_CMD="$DOCKER_CMD --network name=$GND_LAN_NET_NAME,ip=$GND_LAN_IP"
    fi
    # Add WSL-specific options and complete the command
    if [[ "$DESK_ENV" == "wsl" ]]; then
      DOCKER_CMD="$DOCKER_CMD $WSL_OPTS"
    fi
    DOCKER_CMD="$DOCKER_CMD ${DEV_GND_OPTS} ground-image"
    calculate_terminal_position 1
    xterm "${XTERM_CONFIG_ARGS[@]}" -title "Ground" -fa Monospace -fs $FONT_SIZE -bg black -fg white \
      -geometry "${TERM_COLS}x${TERM_ROWS}+${X_POS}+${Y_POS}" -hold -e bash -c "$DOCKER_CMD" &
  fi

  # Initialize a counter for the drone IDs
  DRONE_ID=1 # 1, 2, .., N drones

  source "${SCRIPT_DIR}/../simulation/simulation_resources/scripts/spawn_points_utils.sh" # For spawn_lla

  # Function to launch the aircraft containers
  launch_aircraft_containers() {
    local drone_type=$1
    local num_drones=$2
    
    for i in $(seq 1 $num_drones); do
      sleep 1.0 # Limit resource usage
      local NAME_AIRCRAFT_CNT="aircraft-container-inst${INSTANCE}_${DRONE_ID}"
      DOCKER_CMD="docker run -it --rm \
        --volume /tmp/.X11-unix:/tmp/.X11-unix:rw --device /dev/dri --gpus all \
        --env DISPLAY=$DISPLAY --env QT_X11_NO_MITSHM=1 --env NVIDIA_DRIVER_CAPABILITIES=all --env XDG_RUNTIME_DIR=$XDG_RUNTIME_DIR --env GST_DEBUG=3 \
        --env __NV_PRIME_RENDER_OFFLOAD=1 --env __GLX_VENDOR_LIBRARY_NAME=nvidia \
        --env AUTOPILOT=$AUTOPILOT --env HEADLESS=$HEADLESS --env CAMERA=$CAMERA --env LIDAR=$LIDAR --env ODOM=$ODOM --env CSLAM=$CSLAM --env PX4_ROS2_LIB=$PX4_ROS2_LIB \
        --env DRONE_TYPE=$drone_type --env DRONE_ID=$DRONE_ID --env FUSE_ODOM_IN_AP=$FUSE_ODOM_IN_AP --env START_LLA=$(spawn_lla "$AUTOPILOT" "$drone_type" "$i" "$WORLD") \
        --env SIMULATED_TIME=true \
        --env SIM_SUBNET=$SIM_SUBNET --env AIR_SUBNET=$AIR_SUBNET --env SIM_ID=$SIM_ID --env GROUND_ID=$GROUND_ID \
        --env GND_CONTAINER=$GND_CONTAINER \
        --env ROS_DOMAIN_ID=$DRONE_ID \
        --env RECORD_ROSBAG=$RECORD_ROSBAG \
        --network name=$SIM_NET_NAME,ip=${SIM_SUBNET}.90.$DRONE_ID \
        --privileged \
        --name $NAME_AIRCRAFT_CNT"
      # Add WSL-specific options and complete the command
      if [[ "$DESK_ENV" == "wsl" ]]; then
        DOCKER_CMD="$DOCKER_CMD $WSL_OPTS"
      fi
      if [[ "$GND_CONTAINER" == "true" ]]; then
        DOCKER_CMD="$DOCKER_CMD --network name=$AIR_NET_NAME,ip=${AIR_SUBNET}.90.$DRONE_ID"
      fi
      DOCKER_CMD="$DOCKER_CMD ${DEV_AIR_OPTS} aircraft-image"
      calculate_terminal_position $(($DRONE_ID + 1))
      xterm "${XTERM_CONFIG_ARGS[@]}" -title "${drone_type^^} $DRONE_ID" -fa Monospace -fs $FONT_SIZE -bg black -fg white \
        -geometry "${TERM_COLS}x${TERM_ROWS}+${X_POS}+${Y_POS}" -hold -e bash -c "$DOCKER_CMD" &
      DRONE_ID=$((DRONE_ID + 1))
    done
  }
  # Launch the Quad containers
  launch_aircraft_containers "quad" $NUM_QUADS
  # Launch the VTOL containers
  launch_aircraft_containers "vtol" $NUM_VTOLS
  # Launch the Tailsitter containers
  launch_aircraft_containers "tail" $NUM_TAILS
fi

echo "Fly, my pretties, fly!"
echo "Press any key to stop all containers and close the terminals..."
read -n 1 -s # Wait for user input

# Cleanup function
cleanup() {
  # Copy autopilot SITL logs to the host
  PLOT_DIR="${SCRIPT_DIR}/logs/postmortem_$(date +%Y-%m-%d_%H-%M-%S)"
  NUM_DRONES=$((NUM_QUADS + NUM_VTOLS + NUM_TAILS))
  echo "Copying the latest log of $NUM_DRONES drone(s) to $PLOT_DIR..."
  mkdir -p "$PLOT_DIR" 2>/dev/null || echo "Could not create $PLOT_DIR"
  for i in $(seq 1 $NUM_DRONES); do
    if [ "$AUTOPILOT" == "ardupilot" ]; then
      LOG_GLOB="/aas/ardu_sitl_${i}/logs/*.BIN" # The SITL runs in /aas/ardu_sitl_${i}, see simulation.yml.erb
    elif [ "$AUTOPILOT" == "px4" ]; then
      LOG_GLOB="/aas/github_apps/PX4-Autopilot/build/px4_sitl_default/rootfs/$((i - 1))/log/*/*.ulg" # px4 -i is 0-based
    elif [ "$AUTOPILOT" == "betaflight" ]; then
      continue # No SITL flight log
    fi
    LATEST_LOG=$(docker exec "$SIM_CONT_NAME" bash -c "ls -t $LOG_GLOB 2>/dev/null | head -n 1" || true)
    if [ -n "$LATEST_LOG" ]; then
      docker cp "${SIM_CONT_NAME}:${LATEST_LOG}" "${PLOT_DIR}/drone_${i}.${LATEST_LOG##*.}" >/dev/null 2>&1 \
        && echo "Copied drone $i log: $(basename "$LATEST_LOG")" || echo "Could not copy the log of drone $i"
    else
      echo "No log found for drone $i"
    fi
  done
  # Copy the aircraft rosbags (if recorded) to the host
  if [[ "$RECORD_ROSBAG" == "true" ]]; then
    for i in $(seq 1 $NUM_DRONES); do
      docker exec "aircraft-container-inst${INSTANCE}_${i}" tmux send-keys -t logging.0 C-c >/dev/null 2>&1 || true
    done
    sleep 2 # Wait for ros2 bag to close the file and write metadata.yaml
    for i in $(seq 1 $NUM_DRONES); do
      AIR_CONT="aircraft-container-inst${INSTANCE}_${i}"
      LATEST_BAG=$(docker exec "$AIR_CONT" bash -c "ls -td /aas/rosbags/* 2>/dev/null | head -n 1" || true)
      if [ -n "$LATEST_BAG" ]; then
        docker cp "${AIR_CONT}:${LATEST_BAG}" "${PLOT_DIR}/drone_${i}_rosbag" >/dev/null 2>&1 \
          && echo "Copied drone $i rosbag: $(basename "$LATEST_BAG")" || echo "Could not copy the rosbag of drone $i"
      else
        echo "No rosbag found for drone $i"
      fi
    done
  fi
  # Cleanup
  DOCKER_PIDS=$(pgrep -f "docker run.*inst${INSTANCE}([^0-9]|$)" 2>/dev/null || true)
  CONTAINER_NAMES=("${SIM_CONT_NAME}" "${GND_CONT_NAME}" "aircraft-container-inst${INSTANCE}")
  echo "Stopping Docker containers (this will take a few seconds)..."
  for name in "${CONTAINER_NAMES[@]}"; do
      CIDS=$(docker ps -a -q --filter name="^${name}(_.*)?$" 2>/dev/null || true)
      for CID in $CIDS; do
        if [ -n "$CID" ]; then
          CNT_NAME=$(docker inspect --format="{{.Name}}" "$CID" | sed 's/^\///')
          echo "Removing $CNT_NAME..."
          docker stop -t 1 $CID >/dev/null 2>&1 || true # If needed, increase timeout -t to avoid NVIDIA driver panic
          docker rm $CID >/dev/null 2>&1 || true
        fi
      done
  done
  if [ -n "$DOCKER_PIDS" ]; then
    for dpid in $DOCKER_PIDS; do
      PARENT_PID=$(ps -o ppid= -p $dpid 2>/dev/null | tr -d ' ') # Determine process pids with a parent pid
      if [ -n "$PARENT_PID" ]; then
        echo "Killing terminal process $dpid"
        kill $dpid
      fi
    done
  fi
  docker network rm $SIM_NET_NAME 2>/dev/null && echo "Removed $SIM_NET_NAME" || echo "Network $SIM_NET_NAME not found or already removed"
  docker network rm $AIR_NET_NAME 2>/dev/null && echo "Removed $AIR_NET_NAME" || echo "Network $AIR_NET_NAME not found or already removed"
  if [[ "$HITL" == "false" && -n "$GND_LAN_IP" ]]; then # Same IF condition under which GND_LAN_NET_NAME is created
    docker network rm $GND_LAN_NET_NAME 2>/dev/null && echo "Removed $GND_LAN_NET_NAME" || echo "Network $GND_LAN_NET_NAME not found or already removed"
  fi
  if command -v xhost >/dev/null 2>&1; then
    sleep 1 && xhost -local:docker >/dev/null
  fi
  echo "All-clear"
  if [[ "$PLOT" == "true" ]]; then
    python3 "${SCRIPT_DIR}/plot_logs.py" "$PLOT_DIR" || echo "Plotting failed: missing logs or dependencies (matplotlib, pymavlink, pyulog, pymap3d), use 'conda activate aas'"
  fi
}
# Set trap to cleanup on script interruption (Ctrl+C, etc.)
trap cleanup EXIT INT TERM
