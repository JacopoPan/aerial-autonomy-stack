# aerial-autonomy-stack

*Aerial autonomy stack* (AAS) is a "batteries included", flight-proven, open software and the simplest way to:

1. **Develop** multi-drone autonomy—with PX4, ArduPilot, Betaflight, and ROS2
2. **Simulate** faster-than-real-time perception and control—with YOLO and 3D LiDAR
3. **Deploy** in real drones—with JetPack, DeepStream, and NVIDIA Orin

For an example bill of materials, read [`BOM.md`](/start_here/docs/BOM.md); for motivation, read [`RATIONALE.md`](/start_here/docs/RATIONALE.md)

https://github.com/user-attachments/assets/57e5bc91-8bee-4bae-8f81-a9aacef471e7

<details>
<summary><b>Features</b> <i>(click to expand)</i></summary>

- **PX4, ArduPilot, and Betaflight multi-vehicle** simulation (**quadrotors, quadplane VTOLs, and tailsitters**)
- ROS2 action-based autopilot interface (*via* XRCE-DDS, MAVROS, or MSP)
- **YOLO** (with ONNX GPU Runtimes) and **LiDAR/visual-inertial odometry** (KISS-ICP, OpenVINS, FAST-LIO, SuperOdom, MIMOSA)
- **GNSS-contested and GNSS-denied** simulation, with the LIVO odometry fused into PX4, ArduPilot, and Betaflight
- 3D worlds for perception-based simulation
- **Steppable** [Gymnasium environment](https://gymnasium.farama.org/index.html) and **faster-than-real-time**, **multi-instance** simulation
- Gazebo's wind effects and [waves](https://github.com/srmainwaring/asv_wave_sim) plugins
- **Dockerized simulation** based on [Ubuntu with CUDA and cuDNN](https://catalog.ngc.nvidia.com/orgs/nvidia/-/containers/cuda/-)
- **Dockerized deployment** based on [Ubuntu with CUDA, cuDNN, TensorRT](https://catalog.ngc.nvidia.com/orgs/nvidia/-/containers/cuda/-) and [DeepStream](https://docs.nvidia.com/metropolis/deepstream/dev-guide/text/DS_Installation.html#platform-and-os-compatibility)
- **Windows 11** compatibility *via* WSL
- Multi-**Jetson-in-the-loop (HITL) simulation** to test NVIDIA- and ARM-based on-board compute
- Dual network to separate simulated sensors (`SIM_SUBNET`) and inter-vehicle comms (`AIR_SUBNET`)
- [Zenoh](https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds) inter-vehicle ROS2 bridge
- [PX4 Offboard](https://docs.px4.io/main/en/flight_modes/offboard.html) interface (e.g. CTBR/`VehicleRatesSetpoint` for agile, GNSS-denied flight)
- [PX4 ROS 2 Interface Library](https://github.com/Auterion/px4-ros2-interface-lib) external flight modes
- [ArduPilot Guided](https://ardupilot.org/copter/docs/ac2_guidedmode.html) interface (i.e. `setpoint_velocity`, `setpoint_accel` references)
- [Betaflight MSP Override](https://betaflight.com/docs/wiki/guides/current/MSP-Companion-Computer-Control) interface (i.e. RC sticks in ACRO, ANGLE, or ALTHOLD + POS HOLD)
- Logs analysis with [`plot_logs.py`](/start_here/plot_logs.py) (`.ulg`, `.bin`); SITL logs and MCAP `rosbag`s (`RECORD_ROSBAG=true`) are copied to the host at the end of each simulation
</details>

## 1. Installation

> AAS is developed with Ubuntu 24.04 and `nvidia-driver-620-open` on an i7-11 with RTX 3060
>
> Read [`REQUIREMENTS_UBUNTU.md`](/start_here/docs/REQUIREMENTS_UBUNTU.md) (or [`REQUIREMENTS_WSL.md`](/start_here/docs/REQUIREMENTS_WSL.md) for Windows 11) to install the requirements

```sh
sudo apt update && sudo apt install -y git xterm xfonts-base wget unzip

git clone https://github.com/JacopoPan/aerial-autonomy-stack.git
cd aerial-autonomy-stack/start_here/

./tests/check_requirements.sh                         # AAS requires nvidia-driver, docker, and nvidia-container-toolkit
./sim_build.sh                                        # The 1st build takes ~45' with good internet (`Ctrl + c` and restart if needed, cached stages will be preserved)

# Build options:
#  BUILD_ADVANCED_ODOM=true, false (add the ODOM backends, kissicp, openvins, fastlio, superodom, mimosa, ~20' longer build)
```

<details>
<summary><b>ghcr.io pre-built images</b> <i>(click to expand)</i>
<a href="https://github.com/JacopoPan/aerial-autonomy-stack/actions/workflows/aas-amd64-build-and-test.yml"><img align="right" src="https://github.com/JacopoPan/aerial-autonomy-stack/actions/workflows/aas-amd64-build-and-test.yml/badge.svg" alt="aas build-and-test amd64"></a>
</summary>

```sh
# ghcr.io images are re-built from `main` every Friday night
for name in aircraft ground simulation; do
  docker pull ghcr.io/jacopopan/${name}-image:latest
  docker tag ghcr.io/jacopopan/${name}-image:latest ${name}-image:latest
done
```
</details>

## 2. Multi-drone Simulation

![workspace](https://github.com/user-attachments/assets/81b6df7f-f85f-4764-acb3-055e37f6419d)

Start AAS:

```sh
cd aerial-autonomy-stack/start_here/

NUM_QUADS=1 NUM_VTOLS=1 WORLD=swiss_town RTF=3 PLOT=true ./sim_run.sh    # Start a simulation, check the script for more options (note: ArduPilot SITL checks take ~30s of simulated time before being ready to arm)

# Simulation options:
#  AUTOPILOT=px4, ardupilot, betaflight
#  HEADLESS/CAMERA/LIDAR/PX4_ROS2_LIB=true, false
#  NUM_QUADS/NUM_VTOLS/NUM_TAILS=0, 1, ...
#  ODOM=none, kissicp, openvins, fastlio, superodom, mimosa (all except "none" require BUILD_ADVANCED_ODOM=true)
#  CSLAM=true, false (Swarm-SLAM across the drones, requires ODOM=fastlio or mimosa)
#  GNSS=nominal, contested, none
#  WORLD=impalpable_greyness, apple_orchard, crematoria, livo_bench, shibuya_crossing, swiss_town, waterworld
#  RTF=1, 2, ... (real-time-factor, use 0 for "as fast as possible", PX4_ROS2_LIB=true or AUTOPILOT=betaflight set RTF=1)
#  INSTANCE=0, 1, ... (integer ID to run multiple parallel simulations)
#  PLOT/RECORD_ROSBAG=true, false (plotting requires pymavlink, pyulog, pymap3d)
```

### 2.A Ways to Fly

There are **3 different ways** to autonomously fly the drones (plus USB gamepad for manual flight and QGroundControl/Betaflight App for operator supervision)

1. From the `Ground`'s terminal, fly all drones in a **synchronized formation** with [`dtc_controller_node`](/ground/ground_ws/src/drone_traffic_controller/drone_traffic_controller/dtc_controller_node.py):
```sh
ros2 run drone_traffic_controller dtc_controller --ros-args -p use_sim_time:=true
```

2. From any `QUAD`/`VTOL`/`TAIL` terminal, fly its own **behavior tree mission** (e.g., [`yalla.yaml`](/aircraft/aircraft_resources/missions/yalla.yaml)):
```sh
ros2 run mission mission --conops yalla.yaml --ros-args -r __ns:=/Drone$DRONE_ID -p use_sim_time:=true
```

3. From any `QUAD`/`VTOL`/`TAIL` terminal, use **ROS2 actions** for [`px4_offboard`](/aircraft/aircraft_ws/src/offboard_control/src/px4_offboard.cpp)/[`ardupilot_guided`](/aircraft/aircraft_ws/src/offboard_control/src/ardupilot_guided.cpp)/[`betaflight_rc_override`](/aircraft/aircraft_ws/src/offboard_control/src/betaflight_rc_override.cpp) controllers:
```sh
cancellable_action "ros2 action send_goal /Drone${DRONE_ID}/takeoff_action \
    autopilot_interface_msgs/action/Takeoff '{takeoff_altitude: 30.0}'"

cancellable_action "ros2 action send_goal /Drone${DRONE_ID}/offboard_action \
    autopilot_interface_msgs/action/Offboard \
    '{controller_name: att-test, max_duration_sec: 10.0}'"
# Add or re-implement offboard controllers in `px4_offboard.cpp`, `ardupilot_guided.cpp`, `betaflight_rc_override.cpp`
```

### 2.B Using [`Auterion/px4-ros2-interface-lib`](https://github.com/Auterion/px4-ros2-interface-lib) (PX4-only)

```sh
PX4_ROS2_LIB=true ./sim_run.sh
# Then, take-off using QGroundControl and switch to one of the "AAS <controller>" modes implemented in px4_offboard.cpp
```

To add and fly more custom modes, from a PX4 `QUAD` terminal run:
```sh
ros2 run px4_custom_mode_template px4_custom_mode_template --ros-args -r __ns:=/Drone${DRONE_ID} -p use_sim_time:=true -p setpoint_type:=goto # Use setpoint_type:=trajectory, attitude, or rates to fly the same mode with a different PX4 control loop
# Then, take-off using QGroundControl and switch to mode "AAS Template" (implemented in aircraft/aircraft_ws/src/px4_custom_mode_template/)
```

### 2.C GNSSless and LiDAR/Visual Odometry Navigation

https://github.com/user-attachments/assets/4e55089d-2a35-4ad0-905d-194cce1f67fe

Building with `BUILD_ADVANCED_ODOM=true ./sim_build.sh` (~20' longer build) adds the `ODOM` backends to the `aircraft-image`: `kissicp` (LiDAR), `openvins` (camera, IMU), `fastlio` and `superodom` (LiDAR, IMU), `mimosa` (LiDAR, IMU, and OpenVINS' odometry)

Evaluate the LiDAR-inertial-visual-odometry (LIVO) performance with:
```sh
ODOM=mimosa WORLD=crematoria RTF=2 ./sim_run.sh

# Then, from the QUAD 1 terminal
ros2 run mission mission --conops crematoria.yaml --ros-args -r __ns:=/Drone$DRONE_ID -p use_sim_time:=true

# Also try `ODOM=kissicp|openvins|fastlio|superodom`
# And `WORLD=livo_bench ./sim_run.sh` with `ros2 run mission mission --conops livo_bench.yaml`

# Add `GNSS=none` to fly on the odometry alone
# Add `GNSS=contested` to fly on odometry fused with noisy GPS
```

Run [Swarm-SLAM](https://github.com/MISTLab/Swarm-SLAM) (LiDAR loop closures and pose graph optimization across the drones, over the Zenoh bridge) on top of `fastlio` or `mimosa`, e.g., in the cave world with [`dtc_crematoria_node`](/ground/ground_ws/src/drone_traffic_controller/drone_traffic_controller/dtc_crematoria_node.py):
```sh
CSLAM=true ODOM=mimosa NUM_QUADS=3 WORLD=crematoria RTF=2 PLOT=true ./sim_run.sh # Also try `ODOM=fastlio`

# Then, from the Ground's terminal
ros2 run drone_traffic_controller dtc_crematoria --ros-args -p use_sim_time:=true

# The Ground's RViz shows each drone's keyframes and scans (one color per drone, as the label) once Swarm-SLAM has merged its map into Drone 1's

# From each of the QUAD terminals, the drone's pose in the merged map (at its latest keyframe) is on /r$DRONE_ID/cslam/current_pose_estimate
```

![worlds](https://github.com/user-attachments/assets/97c736df-eba4-456d-9b44-42e19ba20cd9)

> `WORLD`s:
> *(i)* `apple_orchard`, a GIS world created using [BlenderGIS](https://github.com/domlysz/BlenderGIS)
> / *(ii)* `impalpable_greyness`, an empty world with simple shapes
> / *(iii)* `shibuya_crossing`, a 3D world adapted from [cgtrader](https://www.cgtrader.com/)
> / *(iv)* `swiss_town`, a photogrammetry world courtesy of [Pix4D / pix4d.com](https://support.pix4d.com/hc/en-us/articles/360000235126)
> / *(v)* `waterworld`, a dynamic world using the [`asv_wave_sim`](https://github.com/srmainwaring/asv_wave_sim) wave plugin
> / *(vi)* `crematoria`, based on DARPA SubT's [`simple_cave_02`](https://github.com/osrf/subt) (CC BY 4.0);
> `livo_bench` contains simple textured structures to benchmark the `ODOM` backends

> [!TIP]
> Edit [`sensor_config.yaml`](simulation/simulation_resources/aircraft_sensors/sensor_config.yaml), then run `sim_build.sh`, to customize the sensor parameters
>
> <details>
> <summary>Use ROS2 drone and gimbal <b>control primitives</b> from CLI <i>(click to expand)</i></summary>
>
> ```sh
> # Takeoff action (quads and VTOLs/tailsitters)
> cancellable_action "ros2 action send_goal /Drone${DRONE_ID}/takeoff_action autopilot_interface_msgs/action/Takeoff '{takeoff_altitude: 40.0, vtol_transition_heading: 330.0, vtol_loiter_north: 200.0, vtol_loiter_east: 100.0, vtol_loiter_alt: 120.0}'"
>
> # Land (at home) action (quads and VTOLs/tailsitters), note: on ArduPilot, overwrites params RTL_ALT/Q_RTL_ALT
> cancellable_action "ros2 action send_goal /Drone${DRONE_ID}/land_action autopilot_interface_msgs/action/Land '{landing_altitude: 60.0, vtol_transition_heading: 60.0}'"
>
> # Orbit action (quads and VTOLs/tailsitters), note: on ArduPilot, overwrites param CIRCLE_RATE, not implemented on Betaflight
> cancellable_action "ros2 action send_goal /Drone${DRONE_ID}/orbit_action autopilot_interface_msgs/action/Orbit '{east: 500.0, north: 0.0, altitude: 150.0, radius: 200.0}'"
>
> # Reposition service (quads only)
> ros2 service call /Drone${DRONE_ID}/set_reposition autopilot_interface_msgs/srv/SetReposition '{east: 50.0, north: 100.0, altitude: 60.0}'
>
> # Offboard action (Specify the flight behavior via `controller_name`, e.g., "traj-test" for PX4 or "vel-test" for ArduPilot and Betaflight)
> cancellable_action "ros2 action send_goal /Drone${DRONE_ID}/offboard_action autopilot_interface_msgs/action/Offboard '{controller_name: traj-test, max_duration_sec: 5.0}'"
>
> # SetSpeed service (ephemeral, limited by the autopilot params, for quads applies from the next command, not effective on ArduPilot VTOLs)
> ros2 service call /Drone${DRONE_ID}/set_speed autopilot_interface_msgs/srv/SetSpeed '{speed: 3.0}'
>
> # Gimbal status and position control (in radians)
> ros2 topic echo /gimbal_state
> ros2 topic pub -1 /gimbal_pitch_cmd std_msgs/msg/Float64 "{data: 1.57}"
> ```
> </details>
> <details>
> <summary>Add or disable <b>wind effects</b>, in the <kbd>Simulation</kbd>'s terminal <i>(click to expand)</i></summary>
> 
> ```sh
> python3 /aas/simulation_resources/scripts/set_gz_wind.py --from_west 0.0 --from_south 3.0
> python3 /aas/simulation_resources/scripts/set_gz_wind.py --stop_wind
> # Note: only use with the quadrotor models as the simulated airspeed sensors on VTOLs/tailsitters are not Gazebo wind-aware
> ```
> </details>
> <details>
> <summary>Develop within <b>live containers</b> <i>(click to expand)</i></summary>
> 
> Launching the `sim_run.sh` script with `DEV=true` does **not** start the simulation and mounts folders, `[aircraft|ground]_ws/src` as volumes to more easily track, commit, push changes while building and testing them within the containers:
> 
> ```sh
> cd aerial-autonomy-stack/start_here/
> DEV=true ./sim_run.sh                                                                       # Starts one simulation-image, one ground-image, and one aircraft-image where the *_ws/src/ folders are mounted from the host
> ```
> 
> To build changes—**made on the host**—in the `Ground` or `QUAD` terminal:
> 
> ```sh
> cd /aas/aircraft_ws/                                                                        # Or cd /aas/ground_ws/
> colcon build --symlink-install
> ```
> 
> To start the simulation, in the `QUAD` terminal:
> 
> ```sh
> tmuxinator start -p /aas/aircraft.yml.erb
> ```
> 
> In the `Ground` terminal:
> ```sh
> tmuxinator start -p /aas/ground.yml.erb
> ```
> 
> In the `Simulation` terminal:
> ```sh
> tmuxinator start -p /aas/simulation.yml.erb
> ```
> 
> To end the simulation, in each terminal detach Tmux with `Ctrl + b`, then `d`; kill all lingering processes with `tmux kill-server && pkill -f gz`
> </details>

## 3. Deployment on Jetson

> AAS is tested on a [Holybro Jetson Baseboard](https://holybro.com/products/pixhawk-jetson-baseboard) with Pixhawk 6X and NVIDIA Orin NX 16GB
>
> The default quad is a [Holybro X650](https://holybro.com/collections/multicopter-kit/products/x650-kits?variant=43994378240189) with the [IMX219](https://docs.arducam.com/Nvidia-Jetson-Camera/Native-Camera/imx219/) camera and the [Livox Mid-360S](https://www.livoxtech.com/mid-360s/specs) LiDAR
>
> Read [`SETUP_AVIONICS.md`](/start_here/docs/SETUP_AVIONICS.md) and [`BOM.md`](/start_here/docs/BOM.md) to setup the requirements on the Jetson and configure the Pixhawk/FCU
>
> Read [`SETUP_CHRONY.md`](/start_here/docs/SETUP_CHRONY.md) to let the Jetson timesync to the `ground-image` computer when w/o internet

```sh
git clone https://github.com/JacopoPan/aerial-autonomy-stack.git
cd aerial-autonomy-stack/start_here/

./deploy_build.sh                                     # Build for arm64, on Jetson Orin NX the first build requires ~50' to build onnxruntime-gpu with TensorRT support from source

# Build options:
#  BUILD_ADVANCED_ODOM=true, false (add the ODOM backends, kissicp, openvins, fastlio, superodom, mimosa, ~20' longer build)
#  PREBUILT_DEPS=true, false (use a pre-built image on ghcr.io and only build stages aircraft-manifests/aircraft-dev-image)
```

<a href="https://github.com/JacopoPan/aerial-autonomy-stack/actions/workflows/aircraft-arm64-build.yml"><img align="right" src="https://github.com/JacopoPan/aerial-autonomy-stack/actions/workflows/aircraft-arm64-build.yml/badge.svg" alt="aircraft-image arm64"></a>

On a Jetson Orin, start the `aircraft-image`:

```sh
cd aerial-autonomy-stack/start_here/

DRONE_ID=1 CAMERA=true LIDAR=false AIR_SUBNET=10.223 HEADLESS=true ./deploy_run.sh    # The first run of `./deploy_run.sh` requires ~5-10' to build the TensorRT cache

# Deployment options:
#  DRONE_TYPE=quad, vtol, tail
#  AUTOPILOT=px4, ardupilot, betaflight
#  DRONE_ID=1, 2, ... (ROS_DOMAIN_ID of the drone, matching the MAV_SYS_ID/SYSID_THISMAV of the autopilot)
#  HEADLESS/CAMERA/LIDAR/PX4_ROS2_LIB/RECORD_ROSBAG/RECORD_VIDEO=true, false (recordings are saved on the host's ~/Downloads/ folder)
#  REMOTE_VIDEO_STREAMS=true, false (cam_0 stream to the ground container, toggle at runtime with topic /enable_remote_video_streams)
#  VIDEO_STREAM_TRANSPORT=tcp, udp
#  ODOM=none, kissicp, openvins, fastlio, superodom, mimosa (all except "none" require BUILD_ADVANCED_ODOM=true)
#  CSLAM=true, false (Swarm-SLAM across the drones, requires ODOM=fastlio or mimosa; with GROUND=true, shows its results)
```

On a laptop, start the `ground-image` (QGC, Zenoh, SSH, and GStreamer):

```sh
cd aerial-autonomy-stack/start_here/

./sim_build.sh                                        # Build all images for amd64, including ground-image
GROUND=true QUAD_IDS=1 AIR_SUBNET=10.223 HEADLESS=false ./deploy_run.sh    # Optionally, use offline QGC maps placing file qgcMapCache.qgctiledb in the host's ~/Downloads/ folder
```

<details>
<summary><b>HITL Simulation</b> <i>(click to expand)</i></summary>

> **Note:** HITL simulation validates the Jetson compute and the inter-vehicle network.
> Use USB2.0 ASIX AX88772A Ethernet adapters to add network interfaces (besides the one between Orin and 6X on the board).
> Lock each interface's "MAC Address" under "Network Options" -> "Identity".

Set up a LAN on an arbitrary `SIM_SUBNET` with netmask `255.255.0.0` (e.g. `172.30.x.x`, gateway `172.30.1.1`, using a GL.iNet Flint 2 router) between:

- One simulation computer, with IP `[SIM_SUBNET].90.100`
- One ground computer, with IP `[SIM_SUBNET].90.101`
- `N` Jetson Baseboards with IPs `[SIM_SUBNET].90.1`, ..., `[SIM_SUBNET].90.N`

> **Optionally**, set up the real-world `AIR_SUBNET` with netmask `255.255.0.0` (e.g. `10.223.x.x`, if using Doodle Labs Mesh Rider Nano radios) between:
> 
> - One ground computer, with IP `[AIR_SUBNET].90.101`
> - `N` Jetson Baseboards with IPs `[AIR_SUBNET].90.1`, ..., `[AIR_SUBNET].90.N` 

First, start the ground container:
```sh
# On the computer with IPs ending in 90.101
HITL=true GROUND=true QUAD_IDS=1,2 SIM_SUBNET=172.30 AIR_SUBNET=10.223 HEADLESS=false ./deploy_run.sh
```

Then, start all aircraft containers, one on each Jetson (e.g. *via* SSH from the ground container):
```sh
# On the Jetson with IPs ending in 90.1
HITL=true DRONE_ID=1 SIM_SUBNET=172.30 AIR_SUBNET=10.223 ./deploy_run.sh                      # Add HEADLESS=false if a screen is connected to the Jetson
```

```sh
# On the Jetson with IPs ending in 90.2
HITL=true DRONE_ID=2 SIM_SUBNET=172.30 AIR_SUBNET=10.223 ./deploy_run.sh                      # Add HEADLESS=false if a screen is connected to the Jetson
```

Finally, start the simulation container:
```sh
# On the computer with IPs ending in 90.100
HITL=true NUM_QUADS=2 SIM_SUBNET=172.30 PLOT=true ./sim_run.sh                                # Add the Jetsons' ODOM, if any: it sets livox_sim's LiDAR format
```

> **Note:** running only the last 3 commands with `GND_CONTAINER=false` puts the Zenoh bridge on the `SIM_SUBNET`, removing the need for the optional `AIR_SUBNET` and the computer with IP ending in `90.101`

Once done, detach Tmux (and remove the containers) with `tmux kill-server`
</details>

## 4. Gymnasium RL Environment

<details>
<summary>Using a Python <kbd>venv</kbd> or a <a href="https://docs.conda.io/projects/conda/en/stable/user-guide/install/linux.html"><kbd>conda</kbd></a> environment is optional but recommended <i>(click to expand)</i></summary>

```sh
wget https://repo.anaconda.com/archive/Anaconda3-2025.12-2-Linux-x86_64.sh # Or a newer version in https://repo.anaconda.com/archive/
bash Anaconda3-2025.12-2-Linux-x86_64.sh              # Install; start a new terminal
conda config --set auto_activate_base false           # Turn off auto initialization of (base); start a new terminal
conda update --all -n base -c defaults                # Update to the latest conda version
conda create -n aas python=3.12                       # Latest Python version beyond "bugfix" status https://devguide.python.org/versions/
```
</details>

Install the `aas-gym` package (**after** completing the steps in ["Installation"](#1-installation)):
```sh
conda activate aas                                    # If using Anaconda
cd aerial-autonomy-stack/aas-gym/
pip3 install -e .
```

<a href="https://github.com/JacopoPan/aerial-autonomy-stack/actions/workflows/aas-gym-pip-install.yml"><img align="right" src="https://github.com/JacopoPan/aerial-autonomy-stack/actions/workflows/aas-gym-pip-install.yml/badge.svg" alt="aas-gym pip install"></a>

Examples:
```sh
conda activate aas                                    # If using Anaconda
cd aerial-autonomy-stack/start_here/

python3 gym_run.py --mode step                        # Manually step AAS @1Hz
python3 gym_run.py --mode speedup                     # Speed-up test @50Hz
python3 gym_run.py --mode vectorenv-speedup           # Vectorized speed-up test @50Hz
```

## Appendix A: Citation

```bibtex
@INPROCEEDINGS{panerati2026aas,
    author={Jacopo Panerati and Sina Sajjadi and Sina Soleymanpour and Varunkumar Mehta and Iraj Mantegh},
    booktitle={2026 International Conference on Unmanned Aircraft Systems (ICUAS)},
    title={{aerial-autonomy-stack}---a faster-than-real-time, autopilot-agnostic, {ROS2} framework to simulate and deploy perception-based drones},
    year={2026}}
```

## Appendix B: Architecture

```mermaid
%%{init: {'theme': 'base', 'flowchart': {'wrappingWidth': 200}, 'themeVariables': { 'fontFamily': 'monospace'}}}%%
flowchart TB
    subgraph aas [" "]
        subgraph sim ["#nbsp;simulation#nbsp;container#nbsp;(amd64)"]
            sitl("[N x] PX4 || ArduPilot ||#nbsp;Betaflight#nbsp;SITL"):::resource
            gz(Gazebo Sim):::resource
            subgraph models [Models]
                drones(aircraft_models/):::resource
                sensors(aircraft_sensors/):::resource
                worlds(simulation_worlds/):::resource
            end

            drones --> gz
            sensors --> gz
            sensors ~~~ drones
            sensors ~~~ worlds
            worlds --> gz
            sitl <--> |"gz_bridge || ardupilot_gazebo <br/> || aeroloop_gazebo"| gz
        end

        subgraph gnd ["#nbsp;ground#nbsp;container#nbsp;(amd64)"]
            mlrouter{{mavlink_router}}:::bridge
            ground_system(ground_system):::algo
            dtc_controller(dtc_controller):::algo
            qgc(QGroundControl):::resource
            bf_app("Betaflight#nbsp;App"):::resource
            zenoh_gnd{{zenoh_bridge}}:::bridge

            ground_system --> |"/tracks"| zenoh_gnd
            dtc_controller --> |"/dtc_commands"| zenoh_gnd
            mlrouter <--> qgc
            mlrouter --> ground_system
        end

        subgraph air ["[N#nbsp;x]#nbsp;aircraft#nbsp;container(s)#nbsp;(amd64,#nbsp;arm64)"]
            subgraph perception [Perception]
                yolo_py(yolo_py):::algo
                livo_pkgs("kissicp || openvins || fastlio || superodom || mimosa"):::algo
            end
            zenoh_air{{zenoh_bridge}}:::bridge
            subgraph control [Control]
                dtc_client(dtc_client):::algo
                mission(mission):::algo
                offboard_control(offboard_control):::algo
                autopilot_interface(autopilot_interface):::algo
                state_sharing(state_sharing):::algo
            end
            detection_split( ):::splitNode
            track_split( ):::splitNode

            ap_link{{"uxrce_dds || MAVROS#nbsp;|| MSP"}}:::bridge
            ap_link <--> |"/imu_data, /odom"| livo_pkgs
            livo_pkgs --> |"/odom"| offboard_control
            zenoh_air --> |"/tracks <br/> /state_drone_N"| track_split
            track_split --> offboard_control
            track_split --> mission
            zenoh_air --> |"/dtc_commands"| dtc_client
            ap_link --> state_sharing
            ap_link <--> autopilot_interface
            yolo_py --> |"/detections"| detection_split
            detection_split --> offboard_control
            detection_split --> mission
            offboard_control --> |"/ctrl_ref"| autopilot_interface
            mission --> |"ros2 action"| autopilot_interface
            dtc_client --> |"ros2 action"| autopilot_interface
            zenoh_air <--> |"/state_drone_n"| state_sharing
        end
        camera_split( ):::splitNode
    end

    gz sim4@--> |"gz_gst_bridge <br/> RTP/UDP [SIM_SUBNET]"| camera_split
    camera_split sim6@-->  yolo_py
    camera_split sim5@--> livo_pkgs
    gz sim1@--> |"/livox/lidar <br/> DDS/UDP [SIM_SUBNET]"| livo_pkgs
    sitl sim7@<--> |"XRCE-DDS/UDP || MAVLink/UDP <br/> || MSP/TCP [SIM_SUBNET]"| ap_link
    sitl sim8@<--> |"MAVLink/UDP [SIM_SUBNET]"| mlrouter
    sitl sim9@<--> |"MSP/TCP [SIM_SUBNET]"| bf_app
    zenoh_gnd air1@<-.-> |"Zenoh/TCP <br/> [AIR_SUBNET]"| zenoh_air

    classDef bridge fill:#ffebd6,stroke:#f5a623,stroke-width:2px;
    classDef algo fill:#e1f5fe,stroke:#0277bd,stroke-width:2px;
    classDef resource fill:#e8f5e9,stroke:#2e7d32,stroke-width:2px;
    classDef splitNode fill:#cccccc,stroke:#666666,stroke-width:2px;
    classDef blueStyle  fill:#e1f0ff,stroke:#666,stroke-width:2px; class aas blueStyle;
    classDef whiteStyle fill:#f9f9f9,stroke:#666,stroke-width:1px,stroke-dasharray: 5 5; class air,gnd,sim whiteStyle;
    classDef greyStyle  fill:#eeeeee,stroke:#666,stroke-width:1px,stroke-dasharray: 5 5; class perception,control,models greyStyle;
    classDef simNet stroke:teal,stroke-width:3px; class sim1,sim4,sim5,sim6,sim7,sim8,sim9 simNet;
    classDef airNet stroke:blue,stroke-width:4px; class air1 airNet;
```

<details>
<summary>Repository <b>structure</b> <i>(click to expand)</i></summary>

```sh
aerial-autonomy-stack
│
├── aas-gym
│   └── src
│       └── aas_gym
│           └── aas_env.py                            # aerial-autonomy-stack as a Gymnasium environment
│
├── aircraft
│   ├── aircraft_ws
│   │   └── src
│   │       ├── autopilot_interface                   # Ardupilot/PX4/Betaflight high-level actions (Takeoff, Orbit, Offboard, Land)
│   │       ├── drone_traffic_client                  # Subscriber of topic `/dtc_commands` enforcing high-level actions from the ground
│   │       ├── imu_publisher                         # Multiplexer between PX4/DDS, ArduPilot/MAVROS, and Betaflight/MSP sensor topics
│   │       ├── mission                               # Orchestrator of the actions in `autopilot_interface`
│   │       ├── odom_adapter                          # Publisher of `/odom`, the pose from any `ODOM` backend, for the autopilots to fuse
│   │       ├── offboard_control                      # Low-level references for the Offboard action in `autopilot_interface`
│   │       ├── state_sharing                         # Publisher of the `/state_sharing_drone_N` topic broadcasted by Zenoh
│   │       └── yolo_py                               # GStreamer video acquisition and publisher of YOLO bounding boxes
│   │
│   └── aircraft.yml.erb                              # Aircraft docker tmux entrypoint
│
├── ground
│   ├── ground_ws
│   │   └── src
│   │       ├── drone_traffic_controller              # Publisher of topic `/dtc_commands` broadcasted by Zenoh
│   │       └── ground_system                         # Publisher of topic `/tracks` broadcasted by Zenoh
│   │
│   └── ground.yml.erb                                # Ground docker tmux entrypoint
│
├── simulation
│   ├── simulation_resources
│   │   ├── aircraft_models
│   │   │   ├── alti_transition_quad                  # ArduPilot VTOL model
│   │   │   ├── iris_with_ardupilot                   # ArduPilot quad model
│   │   │   ├── iris_with_betaflight                  # Betaflight quad model
│   │   │   ├── swan_k1_hwing                         # ArduPilot tailsitter model
│   │   │   ├── standard_vtol                         # PX4 VTOL model
│   │   │   ├── x500                                  # PX4 quad model
│   │   │   └── quadtailsitter                        # PX4 tailsitter model
│   │   ├── aircraft_sensors
│   │   │   ├── sensor_camera                         # Camera model
│   │   │   ├── sensor_gimbal                         # 3D gimbal used with sensor_camera
│   │   │   ├── sensor_lidar                          # LiDAR model
│   │   │   └── sensor_config.yaml                    # Intrinsics and extrinsics for all sensor and vehicle models
│   │   └── simulation_worlds
│   │       ├── apple_orchard.sdf
│   │       ├── crematoria.sdf
│   │       ├── impalpable_greyness.sdf
│   │       ├── livo_bench.sdf
│   │       ├── shibuya_crossing.sdf
│   │       ├── swiss_town.sdf
│   │       └── waterworld.sdf
│   │
│   ├── simulation_ws
│   │   └── src
│   │       ├── livox_sim                             # Publisher of `/livox/lidar`, the Gazebo's LiDAR sensor in Mid-360 driver's format
│   │       └── zmq_gz_plugin                         # Gazebo plugin stepping the simulation for `aas_env.py` over ZeroMQ
│   │
│   └── simulation.yml.erb                            # Simulation docker tmux entrypoint
│
└── start_here
    ├── docker
    │   ├── aircraft.dockerfile                       # Docker image for aircraft simulation and deployment
    │   ├── ground.dockerfile                         # Docker image for ground system simulation and deployment
    │   └── simulation.dockerfile                     # Docker image for SITL and HITL simulation
    │
    ├── deploy_build.sh                               # Build `aircraft.dockerfile` for arm64/Orin
    ├── deploy_run.sh                                 # Start the aircraft docker on arm64/Orin or the ground docker on amd64 (deploy or HITL)
    │
    ├── gym_run.py                                    # Examples for the Gymnasium aas-gym package
    │
    ├── sim_build.sh                                  # Build all dockerfiles for amd64/simulation
    └── sim_run.sh                                    # Start the simulation (SITL or HITL)
```
</details>

<details>
<summary><b>Dependencies</b> management <i>(click to expand)</i></summary>

- [x] Host OS: [Ubuntu 24.04/26.04 (LTS, ESM 4/2036)](https://ubuntu.com/about/release-cycle)
- [x] JetPack: [7.2.1 [L4T 39.2.1, Ubuntu 24-based]](https://developer.nvidia.com/embedded/jetpack-archive)
- [x] [`nvidia-driver-620-open`](https://developer.nvidia.com/datacenter-driver-archive)
- [x] [Docker Engine v29](https://docs.docker.com/engine/release-notes/)
- [x] [NVIDIA Container Toolkit 1.20](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/index.html)
- [x] `amd64` base image: [`nvcr.io/nvidia/cuda:13.3.1-cudnn-runtime-ubuntu24.04`](https://catalog.ngc.nvidia.com/orgs/nvidia/-/containers/cuda/-)
- [x] `arm64`/Jetson base image: [`nvcr.io/nvidia/cuda:13.3.1-tensorrt-devel-ubuntu24.04`](https://catalog.ngc.nvidia.com/orgs/nvidia/-/containers/cuda/-)
- [x] [DeepStream 9.1](https://docs.nvidia.com/metropolis/deepstream/dev-guide/text/DS_Installation.html#platform-and-os-compatibility)
- [x] [ROS2 Jazzy (LTS, EOL 5/2029)](https://docs.ros.org/en/lyrical/Releases.html)
- [x] [Gazebo Sim Harmonic (LTS, EOL 9/2028)](https://gazebosim.org/docs/latest/releases/)
- [ ] [PX4 1.17.0](https://github.com/PX4/PX4-Autopilot/releases)
  - **TODO: upgrade to 1.18.0** [release](https://github.com/PX4/PX4-Autopilot/releases/tag/v1.18.0)
- [ ] [ArduPilot 4.6.3](https://github.com/ArduPilot/ardupilot/releases)
  - **TODO: upgrade to 4.7.3** [release notes](https://github.com/ArduPilot/ardupilot/blob/ArduPilot-4.7/ArduCopter/ReleaseNotes.txt), [4.7.0 discussion](https://discuss.ardupilot.org/t/copter-4-7-0-released/144650), [4.7.1 discussion](https://discuss.ardupilot.org/t/copter-4-7-1-released/145385), [4.7.2 discussion](https://discuss.ardupilot.org/t/copter-4-7-2-released/145800) [4.7.3 discussion](https://discuss.ardupilot.org/t/copter-4-7-3-released/146256)
    - Default parameters out of `sim_vehicle.py` [issue](https://github.com/ArduPilot/ardupilot_gazebo/issues/175), [commit](https://github.com/ArduPilot/ardupilot/commit/6787aa3b2036c08905b35b205ed817)
    - Streamrates, sysid, mygcs-sysid, etc moved to MAV_ parameters [PR](https://github.com/ArduPilot/ardupilot/pull/29617)
- [x] [QGroundControl 5.1.5](https://github.com/mavlink/qgroundcontrol/releases)
- [x] [Betaflight 2026.6.2](https://github.com/betaflight/betaflight/releases)
  - **TODO: upgrade to 2026.12.1**
- [x] [Betaflight App 2026.6.2](https://github.com/betaflight/betaflight-configurator/releases)
  - **TODO: upgrade to 2026.12.1**
- [x] [Ultralytics 8.4/YOLO26](https://github.com/ultralytics/ultralytics/releases)
- [x] [ONNX Runtime 1.32.0](https://github.com/microsoft/onnxruntime/releases)

External repositories (cloned by `sim_build.sh` and `deploy_build.sh`):
- [`PX4/PX4-Autopilot`](https://github.com/PX4/PX4-Autopilot) tag/branch: `v1.17.0`
- [`PX4/px4_msgs`](https://github.com/PX4/px4_msgs) tag/branch: `release/1.17`
- [`Auterion/px4-ros2-interface-lib`](https://github.com/Auterion/px4-ros2-interface-lib) tag/branch: `release/1.17`
- [`ArduPilot/ardupilot`](https://github.com/ArduPilot/ardupilot) tag/branch: `Copter-4.6.3`
- [`ArduPilot/ardupilot_gazebo`](https://github.com/ArduPilot/ardupilot_gazebo) tag/branch: `main`
- [`betaflight/betaflight`](https://github.com/betaflight/betaflight) tag/branch: `2026.6.2`
- [`betaflight/aeroloop_gazebo`](https://github.com/betaflight/aeroloop_gazebo) tag/branch: `gz`
- [`srmainwaring/asv_wave_sim`](https://github.com/srmainwaring/asv_wave_sim) tag/branch: `master`
- [`mavlink-router/mavlink-router`](https://github.com/mavlink-router/mavlink-router) tag/branch: `master`
- [`eProsima/Micro-XRCE-DDS-Agent`](https://github.com/eProsima/Micro-XRCE-DDS-Agent) tag/branch: `master`
- [`microsoft/onnxruntime`](https://github.com/microsoft/onnxruntime) tag/branch: `v1.32.0`
- [`Livox-SDK/Livox-SDK2`](https://github.com/Livox-SDK/Livox-SDK2) tag/branch: `master`
- [`Livox-SDK/livox_ros_driver2`](https://github.com/Livox-SDK/livox_ros_driver2) tag/branch: `master`

With `BUILD_ADVANCED_ODOM=true`, also:
- [`PRBonn/kiss-icp`](https://github.com/PRBonn/kiss-icp) tag/branch: `main`
- [`rpng/open_vins`](https://github.com/rpng/open_vins) tag/branch: `master`
- [`MIT-SPARK/spark-fast-lio`](https://github.com/MIT-SPARK/spark-fast-lio) tag/branch: `main`
- [`MIT-SPARK/KISS-Matcher`](https://github.com/MIT-SPARK/KISS-Matcher) tag/branch: `main`
- [`superxslam/SuperOdom`](https://github.com/superxslam/SuperOdom) tag/branch: `ros2`
- [`ntnu-arl/mimosa`](https://github.com/ntnu-arl/mimosa) tag/branch: `dev/ros2`
</details>

---
> You've done a man's job, sir. I guess you're through, huh?

<!--

## RL WIP

```sh
python3 gym_run.py --mode learn
# debug
docker exec -it simulation-container-inst0 tmux attach
docker exec -it aircraft-container-inst0_1 tmux attach
```

## Known Issues

- ArduPilot SITL for Iris uses option -f that also sets "external": True, this is not the case for the Alti Transition from ArduPilot/SITL_Models
- ArduPilot SITL throws a floating point exception when the swan_k1_hwing tailsitter model lands (ignored with SIM_FLOAT_EXCEPT 0)
- Several parameters used in the swan_k1_hwing/quadtailsitter main wing AdvancedLiftDrag plugin are dubious, see:
  - https://github.com/gazebosim/gz-sim/blob/gz-sim8_8.15.0/src/systems/advanced_lift_drag/AdvancedLiftDrag.cc
  - https://github.com/ArduPilot/SITL_Models/issues/159#issuecomment-5447838229
  - https://github.com/PX4/PX4-gazebo-models/issues/157
- Gazebo WindEffects reach all vehicles aerodynamically, but no airspeed sensor (PX4 SENS_EN_ARSPDSIM, ArduPlane SIM_ARSPD_*, gz AirSpeed)
- QGC will only connect to the first 10 ArduPilot vehicles when GND_CONTAINER=false because of settings in QGroundControl.ini
- Command 178 MAV_CMD_DO_CHANGE_SPEED is accepted but not effective in changing speed for ArduPilot VTOL
- QGC does not save roll and pitch in the telemetry bar for PX4 VTOLs (MAV_TYPE 22)
- PX4 quad max tilt is limited by the anti-windup gain (zero it to deactivate it): const float arw_gain = 2.f / _gain_vel_p(0);
- On Jetson, if yolo_py crashes, try run `sudo systemctl restart nvargus-daemon` on the host
- `PX4_ROS2_LIB=true` sets RTF=1: PX4 expects each external mode's arming check reply within 50ms of simulated time (`REQUEST_TIMEOUT` in `externalChecks.hpp`), that is 50ms/RTF of wall time for the XRCE-DDS and ROS2 round trip, and flags modes that keep missing it as unresponsive
- `AUTOPILOT=betaflight` sets RTF=1 and is not supported by `aas-gym` as Betaflight SITL is not lockstepped with Gazebo (its clock is the host's): 1) above 1x its 100 Hz tasks (altitude estimate, ALTHOLD, POS HOLD) fall behind, and 2) it keeps running while Gazebo is paused by `aas-gym`
- Betaflight SITL's barometer and magnetometer are noise-free (derived from Gazebo's altitude and attitude), its GPS is delayed and noisy (by the changes in `betaflight-2026.6.2-gnss.patch`)

## Docker Basics

```sh
# Stop and remove all containers and networks
docker ps -q | xargs -r docker stop && docker container prune -f && docker network prune -f

docker ps -a                          # List containers
docker stop $(docker ps -q)           # Stop all containers
docker container prune -f             # Remove all stopped containers

docker network ls                     # List docker networks
docker network rm <network_name>      # Remove a specific network
docker network prune -f               # Remove all unused networks
docker system df -v                   # Check disk usage by images and cache (verbose)
docker system prune                   # Remove stopped containers, unused networks and cache, dangling images

docker images                         # List images
docker image prune                    # Remove untagged images
docker rmi <image_name_or_id>         # Remove a specific image
docker builder prune --filter "until=24h" # Clear all dangling cache older than 24hrs
```

## Tmux Shortcuts

```sh
tmux list-sessions                    # List all sessions
tmux attach-session -t [session_name] # Reattach a session
tmux kill-session -t [session_name]   # Kill a session
tmux kill-server                      # Kill all sessions

Ctrl + b, then c                      # Add new Tmux bash window
Ctrl + b, then n, p                   # Move between Tmux windows
Ctrl + b, then [arrow keys]           # Move between Tmux panes in a window (or use the mouse)
Ctrl + [, then [arrow keys]           # Enter copy mode (to scroll back in a pane, or simply select-and-drag with the mouse to copy)
Space                                 # Start selecting when in copy mode (move with arrow keys)
y                                     # Yank/copy the selection to clipboard (paste with Ctrl + v or Ctrl + Shit + v)
q                                     # Exit copy mode
Ctrl + b, then "                      # Split a Tmux window horizontally
Ctrl + b, then %                      # Split a Tmux window vertically
Ctrl + b, then d                      # Detach Tmux
```

## Future Work

### Potential for technical spikes/long-term, nice-to-have features

- Develop a "radar" sensor model for Gazebo sim starting from the GpuLidarSensor model
    - https://gazebosim.org/libs/sensors/
    - https://github.com/gazebosim/gz-sensors/blob/main/src/GpuLidarSensor.cc
    - Integrate radar-inertial odometry (e.g, https://github.com/utiasASRL/steam_icp)
- Integrate a GIS world generator (e.g., Cesium)
    - https://github.com/CesiumGS/cesium-native
- Integrate a photorealistic simulator (e.g., IsaacSim)
    - https://github.com/PegasusSimulator/PegasusSimulator
- Integrate more realistic flight dynamics (e.g., JSBSim)
    - https://github.com/JSBSim-Team/jsbsim
- Re-instate Gazebo Sim support for Pixhawk HITL simulation using MAVLink HIL_ interface
    - https://mavlink.io/en/messages/common.html
    - https://github.com/tiiuae/px4-gzsim-plugins/
    - https://docs.px4.io/main/en/simulation/hitl
    - https://ardupilot.org/dev/docs/hitl-simulators.html

## License

Distributed under the MIT License. See `LICENSE` for more information. Copyright (c) 2025 Jacopo Panerati

-->
