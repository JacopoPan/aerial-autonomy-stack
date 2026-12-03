# Setup Avionics

> These instructions are tested on a [Holybro Jetson Baseboard](https://holybro.com/products/pixhawk-jetson-baseboard) with Pixhawk 6X and NVIDIA Orin NX 16GB on an [X650](https://holybro.com/collections/multicopter-kit/products/x650-development-kit)
>
> Alternative hardware options include: [ARK's Jetson PAB Orin NX NDAA Bundle](https://arkelectron.com/product/ark-jetson-orin-nx-ndaa-bundle/),  [ARK's Jetson PAB V3 Orin NX NDAA Bundle](https://arkelectron.com/product/ark-jetson-pab-v3-orin-nx-ndaa-bundle/), and a [Holybro's 6X Pro](https://holybro.com/collections/flight-controllers/products/pixhawk-6x-pro) or [CubePilot Cube Orange+](https://www.cubepilot.org/#/cube/features) paired with a [Seeed Studio's A603](https://www.seeedstudio.com/A603-Carrier-Board-for-Jetson-Orin-NX-Nano-p-5635.html) or [A608](https://www.seeedstudio.com/Jetson-A608-Carrier-Board-for-Orin-NX-Orin-Nano-Series-p-5853.html) Jetson carrier
>
> For the complete bill of materials of an `aerial-autonomy-stack`-enabled quadcopter, read [`BOM.md`](/start_here/docs/BOM.md)

## Flash JetPack 7 to Jetson Orin

Holybro Jetson baseboards normally ship with JetPack 5

To upgrade to JetPack 7, download NVIDIA SDK Manager on an Ubuntu 24 (see [compatibility matrix](https://developer.nvidia.com/sdk-manager#host_os_comp_matrix)) host computer from [here](https://developer.nvidia.com/sdk-manager#installation_get_started)

```sh
cd ~/Downloads
sudo apt install ./sdkmanager_[version]-[build#]_amd64.deb # Currently version 2.4.1, build 13536
sdkmanager                          # Log in with your https://developer.nvidia.com account
```

- Put the Holybro Jetson baseboard in recovery mode with the dedicated switch
- Connect the REC-USB-C port to the computer running `sdkmanager` and power on the board
- On Step 1, fields "Jetson", "Host Machine Ubuntu 2x x86_64", "Target Hardware Jetson Orin NX" are auto-detected
  - Select "SDK Version JetPack 7.2.1" and "Direct Flash", no additional SDKs
- On Step 2, under "Target Components", select all "Jetson Linux" (uncheck all others: Host Components, Jetson Runtime, SDK Components)
- Accept the "terms and conditions" and click "CONTINUE" (if prompted, click "Create" folder and/or input the password to `sudo`)
- Wait for `sdkmanager` to download the necessary software
- On the flash dialog after the download, choose "OEM Pre-config", username, password, and "Storage NVMe", click "Flash"
- On `sdkmanager` click "FINISH AND EXIT" once the process is completed
- Power-off, put the board out of recovery mode, disconnect the USB-C cable, and power-on again
- With a screen, mouse, and keyboard connected to the Jetson baseboard, log in, finish the configuration
- Select an appropriate "Power Mode" (e.g. MAXN or 25W)
- Increase the existing `/swapfile` size from 2G to 16G
```sh
swapon --show                      # Check /swapfile existence, size (2G), and TYPE (file)
sudo swapoff /swapfile
sudo fallocate -l 16G /swapfile    # Avoids out-of-memory process kills during the build
sudo chmod 600 /swapfile
sudo mkswap /swapfile
sudo swapon /swapfile
swapon --show                      # Now 16G (/etc/fstab enables /swapfile at boot)
```
- Under "Settings" -> "System" -> "Users", unlock and enable "Automatic Login"
- If connected to the internet, e.g. with a USB Ethernet adapter, Firefox can be installed from the "Software" application
- To always prioritize SSD over Network/USB Boot: press ESC at boot and go to Device Manager -> NVIDIA Configuration -> Boot Configuration; set "Add new devices to top or bottom of boot order" to Bottom, save with F10, confirm with Y; navigate back to the main page with ESC and select Reset, confirm with Enter; on the next boot, press ESC again, then "Boot Manager" and select the SSD entry to boot from it, finally make the change stick:
```sh
sudo efibootmgr -v                  # Check what Boot000x entry is the SSD, e.g. 0001
sudo efibootmgr -o 0001,000B, etc.  # Copy line BootOrder from the previous command, moving the desired entry to the front
```
- Run "Software Updater" and restart

<!--
- [PX4 documentation](https://github.com/PX4/PX4-Autopilot/blob/main/docs/en/companion_computer/holybro_pixhawk_jetson_baseboard.md#flashing-the-jetson-board)
-->

## Configure Jetson-IO for Mono/Stereo CSI IMX219-200 Camera

```sh
sudo /opt/nvidia/jetson-io/jetson-io.py

# Follow these steps:
#   "Configure Jetson 22pin CSI Connector"
#   -> "Configure for compatible hardware"
#   -> "Camera IMX219 Dual" (whether using one or two)
#   -> "Save pin changes"
#   -> "Save and reboot to reconfigure pins"
#   -> Press any key to reboot

sudo dmesg | grep -i imx219         # After reboot, this will show one or two "subdev imx219 xx-0010 bound" (and also one "error -121" if only one camera is being used)

# Inspect devices resolution and frame rate
sudo apt update && sudo apt install -y v4l-utils
v4l2-ctl --list-formats-ext -d /dev/video0
v4l2-ctl --list-formats-ext -d /dev/video1 # If using two cameras

# With a monitor connected to the Orin, display sensor-id=0 or sensor-id=1 video stream with
xhost +local:
docker run --rm --runtime nvidia \
  -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix -v /tmp/argus_socket:/tmp/argus_socket \
  --entrypoint bash aircraft-image -c \
  'gst-launch-1.0 nvarguscamerasrc sensor-id=0 ! "video/x-raw(memory:NVMM),width=1920,height=1080,framerate=30/1" ! nvvidconv ! nv3dsink sync=false'
xhost -local:
```

## Install Docker Engine on Jetson Orin

```sh
# Based on https://docs.docker.com/engine/install/ubuntu/ and https://docs.docker.com/engine/install/linux-postinstall/

for pkg in docker.io docker-doc docker-compose docker-compose-v2 podman-docker containerd runc; do sudo apt-get remove $pkg; done

# Add Docker's official GPG key:
sudo apt-get update
sudo apt-get install ca-certificates curl
sudo install -m 0755 -d /etc/apt/keyrings
sudo curl -fsSL https://download.docker.com/linux/ubuntu/gpg -o /etc/apt/keyrings/docker.asc
sudo chmod a+r /etc/apt/keyrings/docker.asc

# Add the repository to Apt sources:
echo \
  "deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/docker.asc] https://download.docker.com/linux/ubuntu \
  $(. /etc/os-release && echo "${UBUNTU_CODENAME:-$VERSION_CODENAME}") stable" | \
  sudo tee /etc/apt/sources.list.d/docker.list > /dev/null
sudo apt-get update

# Install Docker Engine
sudo apt-get install docker-ce docker-ce-cli containerd.io docker-buildx-plugin docker-compose-plugin

sudo docker run hello-world         # Test Docker is working
sudo docker version                 # (optional) Check version

# Remove the need to sudo the docker command
sudo groupadd docker
sudo usermod -aG docker $USER
newgrp docker                       # Reboot

docker run hello-world              # Test Docker is working without sudo
```

## Install NVIDIA Container Toolkit on Jetson Orin

```sh
# Based on https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html

sudo apt-get update && sudo apt-get install -y --no-install-recommends ca-certificates curl gnupg2
curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey | sudo gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg \
  && curl -s -L https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list | \
    sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' | \
    sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list

sudo apt-get update
export NVIDIA_CONTAINER_TOOLKIT_VERSION=1.20.1-1
sudo apt-get install -y \
      nvidia-container-toolkit=${NVIDIA_CONTAINER_TOOLKIT_VERSION} \
      nvidia-container-toolkit-base=${NVIDIA_CONTAINER_TOOLKIT_VERSION} \
      libnvidia-container-tools=${NVIDIA_CONTAINER_TOOLKIT_VERSION} \
      libnvidia-container1=${NVIDIA_CONTAINER_TOOLKIT_VERSION}

sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker

docker info | grep -i runtime       # Check the `nvidia` runtime is available

docker run --rm --runtime=nvidia -e NVIDIA_DISABLE_REQUIRE=true nvcr.io/nvidia/cuda:13.3.1-tensorrt-devel-ubuntu24.04 nvidia-smi # Test nvidia-smi works in a container with CUDA and TensorRT
```

## Setup `AIR_SUBNET` and `SIM_SUBNET`

Use USB2.0 ASIX AX88772A Ethernet adapters to add network interfaces (besides the one between Orin and 6X on the board); under "Identity", specify the MAC Address of each adapter

```sh
SIM_SUBNET                          # For hardware-in-the-loop simulation only
  address  [SIM_SUBNET].90.DRONE_ID # E.g. 172.30.90.DRONE_ID, using a GL.iNet Flint 2 router
  netmask  255.255.0.0
  gateway  [SIM_SUBNET].1.1         # E.g. 172.30.1.1, using a GL.iNet Flint 2 router
```

```sh
AIR_SUBNET                          # Deployment as well as (optionally) for hardware-in-the-loop simulation
  address  [AIR_SUBNET].90.DRONE_ID # E.g. 10.223.90.DRONE_ID, if using Doodle Labs Mesh Rider Nano radios
  netmask  255.255.0.0
```

## Build and Flash PX4, ArduPilot, or Betaflight Firmware

Build the PX4 firmware in `simulation-image` for Pixhawk 6X

```sh
# Check available PX4 targets
docker run -it --rm --entrypoint bash simulation-image -c "cd /aas/github_apps/PX4-Autopilot && make list_config_targets"
```

```sh
# Build PX4 for Pixhawk 6X (saved in the ~/Downloads folder) with Ubuntu's newer arm-none-eabi GCC 13 (in /usr/bin)
docker run -it --rm --entrypoint bash -v ~/Downloads:/temp simulation-image -c \
  "cd /aas/github_apps/PX4-Autopilot && export PATH=/usr/bin:\$PATH && \
  make px4_fmu-v6x_default && cp build/px4_fmu-v6x_default/*.px4 /temp/"
```

Build the ArduPilot firmware in `simulation-image` for Pixhawk 6X

```sh
# Check available ArduPilot targets
docker run -it --rm --entrypoint bash simulation-image -c "cd /aas/github_apps/ardupilot && ./waf list_boards"
```

```sh
# Build ArduCopter (quads) for Pixhawk 6X (saved in the ~/Downloads folder) with its own arm-none-eabi GCC 10 (in /opt)
docker run -it --rm --entrypoint bash -v ~/Downloads:/temp simulation-image -c \
  "cd /aas/github_apps/ardupilot && export PATH=/opt/gcc-arm-none-eabi-10-2020-q4-major/bin:\$PATH && \
  ./waf configure --board Pixhawk6X && ./waf copter && cp build/Pixhawk6X/bin/*.apj /temp/"
```

```sh
# Build ArduPlane (VTOLs) for Pixhawk 6X (saved in the ~/Downloads folder) with its own arm-none-eabi GCC 10 (in /opt)
docker run -it --rm --entrypoint bash -v ~/Downloads:/temp simulation-image -c \
  "cd /aas/github_apps/ardupilot && export PATH=/opt/gcc-arm-none-eabi-10-2020-q4-major/bin:\$PATH && \
  ./waf configure --board Pixhawk6X && ./waf plane && cp build/Pixhawk6X/bin/*.apj /temp/"
```

Build the Betaflight firmware in `simulation-image` for the FCU (with [`betaflight-2026.6.2.patch`](/simulation/simulation_resources/patches/betaflight-2026.6.2.patch), required by `betaflight_interface`)

```sh
# Check available Betaflight targets
docker run -it --rm --entrypoint bash simulation-image -c "cd /aas/github_apps/betaflight && make configs && ls src/config/configs/*"
```

```sh
# Build Betaflight for KAKUTEH7 with MAVLink Id set by DRONE_ID=1 (saved in the ~/Downloads folder)
DRONE_ID=1; docker run -it --rm --entrypoint bash -v ~/Downloads:/temp simulation-image -c \
  "cd /aas/github_apps/betaflight && sed -i 's/mavlinkSystemId = 1;/mavlinkSystemId = $DRONE_ID;/' src/main/telemetry/mavlink.c \
  && make arm_sdk_install && make configs && make CONFIG=KAKUTEH7 && cp obj/*.hex /temp/"
```

To flash the newly created `.px4` or `.apj` file to your autopilot board, follow [QGC's User Guide](https://docs.qgroundcontrol.com/Stable_V5.1/en/qgc-user-guide/setup_view/firmware.html); flash the `.hex` file with "Load Firmware [Local]" in the [Betaflight App](https://app.betaflight.com/)'s Firmware Flasher tab

## PX4: Configure 6X's Network and DDS Client

On the Jetson Baseboard's Orin NX, under "Settings" -> "Network", configure the "PCI Ethernet" connection to "Manual" with IPv4 with address 10.10.1.44 and netmask 255.255.255.0; under "Identity", specify the MAC Address

Connect the Pixhawk 6X to the ground station with the USB-C port next to the RJ-45 port

- Access QGroundControl -> "Analyze Tools" -> "MAVLink console"
- Copy-and-paste the following commands (these will assign an IP to the PX4 autopilot (e.g., 10.10.1.33) and let the `uxrce_dds_client` connect to the Orin NX (e.g., on IP 10.10.1.44) using namespace `Drone1`)
- Re-start the autopilot

```sh
# Configure DDS Client connection to the NX
mkdir /fs/microsd/etc
cd /fs/microsd/etc
echo "uxrce_dds_client stop" > extras.txt
echo "sleep 3" >> extras.txt
echo -n "uxrce_dds_client start -p 8888" >> extras.txt
echo " -h 10.10.1.44 -n Drone1" >> extras.txt

# Check the content of the file (remember to set the proper "DroneX" namespace)
cat /fs/microsd/etc/extras.txt

# Configure Autopilot network settings
echo DEVICE=eth0 > /fs/microsd/net.cfg
echo BOOTPROTO=static >> /fs/microsd/net.cfg
echo IPADDR=10.10.1.33 >> /fs/microsd/net.cfg
echo NETMASK=255.255.255.0 >> /fs/microsd/net.cfg
echo ROUTER=10.10.1.254 >> /fs/microsd/net.cfg
echo DNS=10.10.1.254 >> /fs/microsd/net.cfg

# Check the content of the file
cat /fs/microsd/net.cfg
# Check the current network configuration
ifconfig

# Apply the new configuration
netman update
# Reboot and check new network configuration
ifconfig

# Set vehicle/MAV_SYS_ID (for multiple QGC connections) and UXRCE_DDS_DOM_ID/ROS_DOMAIN_ID
param set MAV_SYS_ID 1
param set UXRCE_DDS_DOM_ID 1
param set UXRCE_DDS_PTCFG 2         # Use the custom "px4_participant" (set in the aircraft container's fastdds_no_air_radio.xml) to keep DDS off radios

# Optionally
param set MAV_2_CONFIG 0            # Disable MAVLINK on Ethernet (so Ethernet is used for XRCE-DDS only), if needed, also check params MAV_0_CONFIG, MAV_1_CONFIG
param set UXRCE_DDS_CFG 1000        # Use DDS over Ethernet
```

> [!CAUTION]
> Match `MAV_SYS_ID`, `UXRCE_DDS_DOM_ID`, and `uxrce_dds_client`'s namespace `-n Drone1`, with the `DRONE_ID` used to launch `./deploy_run.sh`: this is the `ROS_DOMAIN_ID` of the aircraft container

One should be able to `ping 10.10.1.44` (the Orin NX) from MAVLink Console on QGC; and `ping 10.10.1.33` (the autopilot) from a terminal on the Orin NX

<!--
- [PX4 documentation](https://github.com/PX4/PX4-Autopilot/blob/main/docs/en/companion_computer/holybro_pixhawk_jetson_baseboard.md#ethernet-setup-using-netplan)
-->

## ArduPilot: Configure 6X's Serial for MAVROS

MAVROS can be connected to MAVLink using the Pixhawk 6X's `TELEM2` serial port (this is ArduPilot's `SERIAL2` and Orin's `/dev/ttyTHS1`)

In QGroundControl -> "Vehicle Configuration" -> "Parameters" set:

```sh
SERIAL2_BAUD 921600
SERIAL2_OPTIONS 0
SERIAL2_PROTOCOL MAVLink2

# Stream rates for MAVROS
SR2_ADSB         5
SR2_EXTRA1       50
SR2_EXTRA2       10
SR2_EXTRA3       2
SR2_EXT_STAT     1
SR2_PARAMS       10
SR2_POSITION     10
SR2_RAW_CTRL     1
SR2_RAW_SENS     50
SR2_RC_CHAN      1
```

Topic `/mavros/imu/data_raw` is filled from `HIGHRES_IMU` (float) when ArduPilot streams it, and from `RAW_IMU` (part of `SR2_RAW_SENS`) otherwise (integer mG and mrad/s)

`HIGHRES_IMU` is in no `SR2_*` group: to let ArduPilot stream it on `TELEM2`, add file `message-intervals-chan2.txt` on the microSD card's root folder

Upload it with MAVProxy (in `simulation-image`) connecting the autopilot over USB (e.g. `/dev/ttyACM0`):

```sh
docker run -it --rm --device=/dev/ttyACM0 --entrypoint bash simulation-image

# In the container
echo "105 5" > message-intervals-chan2.txt # "<MAVLink message id> <interval in ms>" per line, no comments
mavproxy.py --master=/dev/ttyACM0

# In MAVProxy
ftp put message-intervals-chan2.txt
reboot
```

> [!CAUTION]
> Match ArduPilot parameter `SYSID_THISMAV` with the `DRONE_ID` used to launch `./deploy_run.sh`: this is the `ROS_DOMAIN_ID` of the aircraft container

<!--
- [ArduPilot serial configuration](https://ardupilot.org/copter/docs/common-serial-options.html)
- [Jetson baseboard serial configuration](https://github.com/PX4/PX4-Autopilot/blob/main/docs/en/companion_computer/holybro_pixhawk_jetson_baseboard.md#serial-connection)
- [MAVROS connection](https://github.com/mavlink/mavros/blob/ros2/mavros/README.md)
- [Requesting MAVLink data from ArduPilot](https://ardupilot.org/dev/docs/mavlink-requesting-data.html)
-->

## Betaflight: Configure the FCU for `betaflight_interface`

Connect the FCU's USB port to a computer with the [Betaflight App](https://app.betaflight.com/)

In the App's CLI paste the `aux`, `msp_override_*`, `*_rc_rate`, `alt_hold_deadband`, `min_check`, and `serial_update_rate_hz` lines of [`betaflight-2026.6.cli`](/simulation/simulation_resources/aircraft_models/iris_with_betaflight/betaflight-2026.6.cli), then:

```sh
# Hover throttle of the airframe (measured in ANGLE mode), also the center of ALTHOLD's throttle
set ap_hover_throttle = <measured>
# POS HOLD needs a valid heading, Betaflight only trusts the compass with trust_mag ON, mag_declination (in tenths of a degree, east positive) corrects it to true north
# Calibrate the compass with "Calibrate Magnetometer" in the App's Setup tab
set trust_mag = ON
set mag_declination = <local>
save
```

Finally, connect the FCU's USB port to the Orin: `./deploy_run.sh` starts `betaflight_interface` on `/dev/ttyACM0`

Before each flight, set the RC as [`betaflight_simulated_rc.py`](/simulation/simulation_resources/scripts/betaflight_simulated_rc.py) does: ARM (CH5) on, flight mode (CH6) high, throttle at hover, MSP OVERRIDE (CH7) on; set the receiver's failsafe to "No pulses" (see [RC Input](#rc-input))

> [!CAUTION]
> While MSP OVERRIDE is on, `betaflight_interface` drives CH1-6, including ARM for the `takeoff_action` ([Betaflight recommends keeping ARM on the RC](https://betaflight.com/docs/wiki/guides/current/MSP-Companion-Computer-Control))
> - Turning MSP OVERRIDE off hands CH1-6 back to the RC: if the ARM switch is off, Betaflight disarms in flight
> - Turning MSP OVERRIDE on in flight, after arming from the RC, disarms the drone (as an idle `betaflight_interface` holds ARM low)
> - Losing the RC link does not failsafe while MSP OVERRIDE is on (`msp_override_failsafe = ON`, Betaflight holds the switch's last value)
> - If `betaflight_interface` stops, CH1-6 return to the RC
> - `betaflight_interface` rejects takeoffs without a valid heading

## Setup TELEM1 for the Radio Telemetry Link with the Ground Station

TELEM1 is the [bottom-right 6-pin port on the Jetson Baseboard](https://docs.holybro.com/autopilot/pixhawk-baseboards/pixhawk-jetson-baseboard/ports-pinout#tel1-tel3-ports)

To use it to connect a ground station (e.g. QGC) with a telemetry radio (e.g., [Holybro 1W SiK telemetry](https://holybro.com/collections/telemetry-radios/products/sik-telemetry-radio-1w) for point-to-point or [Holybro Microhard telemetry](https://holybro.com/collections/telemetry-radios/products/microhard-telemetry-radio-v2) for point-to-multipoint), use the following parameters

### PX4 Configuration

- Access QGroundControl -> "Analyze Tools" -> "MAVLink console"
- Copy-and-paste the following commands to set the GLOBAL_POSITION_INT stream rate to 10Hz on TELEM1
- Re-start the autopilot

```sh
mkdir /fs/microsd/etc
cd /fs/microsd/etc
echo "mavlink stream -r 10 -s GLOBAL_POSITION_INT -d /dev/ttyS6" >> extras.txt
# Verify serial port name: https://docs.px4.io/main/en/flight_controller/pixhawk6x#serial-port-mapping

# Check the content of the file
cat /fs/microsd/etc/extras.txt
```

```sh
MAV_0_CONFIG        TELEM 1
MAV_0_FLOW_CTRL     Auto-detected
MAV_0_FORWARD       Enabled
MAV_0_MODE          Normal
MAV_0_RATE          2400B/s

SER_TEL1_BAUD       57600 8N1
# All these are default values and tested with "Holybro SiK Telemetry Radio - Long Range; SKU: 17031"
# Note: on a point-to-multipoint configuration with multiple drones the serial baud rate between the ground radio and GCS computer should be greater than SER_TEL1_BAUD, scaling with the number of drones yet capped by the air link (e.g., GND_TELEM_BAUD=230400 in ./deploy_run.sh)
```

### ArduPilot Configuration

```sh
BRD_SER1_RTSCTS     Auto

SERIAL1_BAUD        57600
SERIAL1_OPTIONS     0
SERIAL1_PROTOCOL    MAVLink2

# Stream rates for the telemetry radio
# Note: for the values below to be authoritative, one MUST change QGroundControl default settings
# In QGroundControl -> Application Settings -> Telemetry
# Make sure the "ArduPilot Only Stream Rates" are "set by the vehicle", NOT "requested"
# This is enforced by "apmStartMavlinkStreams=false" in QGroundControl.ini
SR1_ADSB         0
SR1_EXTRA1       4
SR1_EXTRA2       4
SR1_EXTRA3       2
SR1_EXT_STAT     2
SR1_PARAMS       10
SR1_POSITION     10
SR1_RAW_CTRL     0
SR1_RAW_SENS     0
SR1_RC_CHAN      1
# Tested with "Holybro SiK Telemetry Radio - Long Range; SKU: 17031"
# Note: on a point-to-multipoint configuration with multiple drones the serial baud rate between the ground radio and GCS computer should be greater than SERIAL1_BAUD, scaling with the number of drones yet capped by the air link (e.g., GND_TELEM_BAUD=230400 in ./deploy_run.sh)
```

### Betaflight Configuration

```sh
# MAVLink telemetry (function 512, 57600 baud) on the radio's UART: serial 0 = UART1, 1 = UART2, ...
serial <UART number - 1> 512 115200 57600 0 115200
# GLOBAL_POSITION_INT at 10Hz (default 2Hz)
set mavlink_pos_rate = 10
save
# Betaflight's MAVLink system ID is set when building the firmware: match it with the DRONE_ID used to launch ./deploy_run.sh
```

### SiK (point-to-point) and Microhard (point-to-multipoint) Radio Configuration

```sh
groups                              # Check 'dialout' is in the list otherwise run 'sudo usermod -aG dialout $USER' and reboot
sudo apt install -y picocom         # Install picocom
```

For the [Holybro 1W SiK telemetry](https://holybro.com/collections/telemetry-radios/products/sik-telemetry-radio-1w), set `NETID` to use multiple pairs in **point-to-point configuration** simultaneously

```sh
ls /dev/ttyUSB*                     # List devices
# If necessary, close QGroundControl or anything else using the serial ports on which the radios are connected

# To review the configuration of a connected point-to-point pair of Sik radios
picocom -b 57600 /dev/ttyUSB0       # Connect to one of the devices listed above (in this case, ttyUSB0)
# If the '+++' command below never returns "OK", the radio's SERIAL_SPEED may differ, retry, e.g., with '-b 115200'
# If the radio is paired and connected to an autopilot, it will print gibberish, just ignore it
+++                                 # Do NOT press Enter, wait for OK, it will enter Command Mode
ATI5                                # Press Enter, to list the local radio parameters
RTI5                                # Press Enter, to list the paired drone radio parameters, over the air, retry if necessary
ATI7                                # Press Enter, shows link info, RSSI, etc
ATI                                 # Press Enter, shows firmware info
ATO                                 # Press Enter, exits Command Mode/returns to Data Mode ('O' not zero)
# Ctrl+a, Ctrl+x to finally exit picocom

# Similarly, to edit the NETID of a Sik radio (do this on each of the two radios in a pair, do not update NETID over the air)
picocom -b 57600 /dev/ttyUSB0
+++                                 # Do NOT press Enter, wait for OK, it will enter Command Mode
ATS3=31                             # Press Enter, set the NETID of the radio connected via USB-C to, e.g., 31 (radios in the same pair must use the same NETID, choose a different value for each pair)
AT&W                                # Press Enter, write the change
ATZ                                 # Press Enter, reboot and apply (also exits Command Mode)
# Wait a few seconds for the reboot
+++                                 # Do NOT press Enter, wait for OK, it will enter Command Mode
ATI5                                # Press Enter, to list the local radio parameters, verify the change
ATO                                 # Press Enter, exits Command Mode/returns to Data Mode ('O' not zero)
# Ctrl+a, Ctrl+x to finally exit picocom

# Note, the following parameters MUST match on the two ends of each pair (factory defaults are ok):
# - S2:AIR_SPEED - over-the-air data rate in kbps
# - S3:NETID - network ID, isolates a pair from other SiK radios nearby
# - S8:MIN_FREQ/S9:MAX_FREQ - frequency band edges in kHz
# - S10:NUM_CHANNELS - channels in the frequency band
# - S13:MANCHESTER - encoding (off by default)
# Optional:
# - S4:TXPOWER - set to 30 for 1W if supported/allowed
```

For the [Holybro Microhard V2 P900 telemetry](https://holybro.com/collections/telemetry-radios/products/microhard-telemetry-radio-v2), use the **point-to-multipoint** configuration

```sh
ls /dev/ttyUSB*                     # List devices
# If necessary, close QGroundControl or anything else using the serial ports on which the radios are connected

# To review the configuration of a Microhard V2 P900 radio
picocom -b 9600 /dev/ttyUSB0        # Connect to one of the devices listed above (in this case, ttyUSB0), Command Mode on Microhard runs at 9600
# With picocom open, enter Command Mode:
#   1. Remove power from the XT30 port
#   2. Press and HOLD the CONFIG button
#   3. Re-apply power to the XT30 port, wait for boot and release the CONFIG button
# Session prints "NO CARRIER / OK" to confirm entering Command Mode
AT&V                                # Press Enter, to list the local radio parameters
ATA                                 # Press Enter, exits Command Mode/returns to Data Mode
# Ctrl+a, Ctrl+x to exit picocom

# Holybro Microhard V2 telemetries factory settings are point-to-point configurations
# The following instructions apply the point-to-multipoint configuration

# Master radio (GCS)
# Connect picocom and restart the radio holding the CONFIG button as above
AT&F7                               # Press Enter, set PMP Master profile: S133=0 (PMP), S101=0 (Master), S140=65535 (broadcast to all remotes), S105=1 (master unit address, do not change)
ATS102=0                            # Press Enter, increase the serial baud to 230400 to receive multiple drone telemetries (this is the data baud rate, not the 9600 Command Mode nor the air link baud rate)
ATS103=2                            # Press Enter, increase the air link rate to 276480bps
ATS104=1337                         # Press Enter, set Network ID, e.g., 1337 (radios in the point-to-multipoint network must use the same Network ID)
ATS108=27                           # Press Enter, optional: 20dBm=100mW, 27dBm=500mW, 30dBm=1W
AT&V                                # Press Enter, verify: S133=0, S101=0, S140=65535, S102=0, S103=2, S104=1337, S105=1
AT&W                                # Press Enter, write the changes
ATA                                 # Press Enter, return to data mode

# Remote radio #1 (Drone 1)
# Connect picocom and restart the radio holding the CONFIG button as above
AT&F8                               # Press Enter, set PMP Slave profile: S133=0 (PMP), S101=2 (Remote), S140=1 (send data to master, do not change)
ATS102=2                            # Press Enter, set a 57600 serial baud for each drone radio (this is the data baud rate, not the 9600 Command Mode nor the air link baud rate)
ATS103=2                            # Press Enter, increase the air link rate to 276480bps
ATS104=1337                         # Press Enter, set Network ID, e.g., 1337 (radios in the point-to-multipoint network must use the same Network ID)
ATS108=27                           # Press Enter, optional: 20dBm=100mW, 27dBm=500mW, 30dBm=1W
ATS105=2                            # Press Enter, set the unit address, MUST be unique per remote
AT&K3                               # Press Enter, enable RTS/CTS handshaking towards the FCU
AT&V                                # Press Enter, verify: S133=0, S101=2, S140=1, S102=2, S103=2, S104=1337, S105=2, and "Handshaking &K3" in the header line
AT&W                                # Press Enter, write the changes
ATA                                 # Press Enter, return to data mode

# Remote radio #2 (Drone 2)
# Connect picocom and restart the radio holding the CONFIG button as above
# Follow the same steps as for Remote 1, except ATS105
...
ATS105=3                            # Press Enter, set the unit address, MUST be unique per remote
...

# Verify the PMP network formed:
#   1. Power on the master and all remotes
#   2. On each remote: the orange RX LED lights tells the radio is synchronized and receiving valid packets from the master
#   3. The 3 blue RSSI LEDs show link strength
```

<!--
- [Sik NET ID configuration](https://docs.px4.io/main/en/data_links/sik_radio#configuration-instructions)
- [Microhard Point-to-Multipoint](https://docs.holybro.com/radio/microhard-radio/point-to-multipoint-setup-with-microhard-radio)
-->

## Doodle Labs Configuration

For models `DoodleLabs SmartRadio MB-1700v4-1L-X` / `DoodleLabs SmartRadio MB-0004v4-1L-X` on firmware `Mesh Rider firmware-2026-03.1`

### First-time Setup with UI

- Connect to the radio's address https://10.223.xx.xx, on the "Setup Wizard" page:
````sh
Profile                                General
Active Frequency Band                  2455v4 MHz
Select Scenario                        Mesh
Mesh ID                                [same as MESH_ID below]
Wireless Password                      [same as MESH_KEY below]
Channel                                78 (2477 MHz)
Bandwidth                              10 MHz
Operating Distance (m)                 [same as DISTANCE below]
Number of Devices                      3 to 5           # Only set here
Additional Static IPv4 on BR-WAN       [none]
Additional Static IPv4 netmask         [none]
DHCP on BR-WAN                         Client enabled
Enable Automatic C&C Queue Detection   [uncheck]
````
- Afterwards, do not save the Setup Wizard again: it restores its stored Aggressive TPC, mesh key and traffic rules, overwriting the SSH configuration below

### SSH Network-wide Wireless Configuration

````sh
RADIO_IPS="10.223.xx.air1 10.223.xx.air2 10.223.xx.gnd" # Air-side IPs first, ground-side IP last (i.e. change air-side first, not to lose connection)
MESH_ID="PICK_A_NAME"
MESH_KEY="not123456"                                    # 8+ letters and digits, the default is DoodleSmartRadio
CHANNEL=78                                              # Between 1 (2400MHz) and 106 (2505MHz)
CHANBW=10                                               # MHz
DISTANCE=999                                            # m, at least the maximum flight range
TXPOWER=29                                              # dBm, 13 to 29 (29dBm = 794mW, full power)

for ip in $RADIO_IPS; do
  echo "===== $ip"
  ssh root@$ip "MESH_ID='$MESH_ID' MESH_KEY='$MESH_KEY' CHANNEL='$CHANNEL' CHANBW='$CHANBW' DISTANCE='$DISTANCE' TXPOWER='$TXPOWER' sh -s" <<'EOF'
uci set wireless.radio0.channel="$CHANNEL"
uci set wireless.radio0.chanbw="$CHANBW"
uci set wireless.radio0.distance="$DISTANCE"
uci set wireless.radio0.txpower="$TXPOWER"              # Transmit power, in dBm
uci set wireless.radio0.dynamic_txpower='1'             # TPC: ON
uci set wireless.radio0.dynamic_txpower_aggr='1'        # Aggressive TPC: ON
uci set wireless.radio0.rts='500'                       # RTS/CTS before frames over 500 bytes (e.g. video), skipping small ones (e.g. SSH)
uci set wireless.wifi0.mesh_id="$MESH_ID"
uci set wireless.wifi0.key="$MESH_KEY"
uci commit wireless
uci set acs_multiband.settings.enable='0'               # Automatic channel switching: OFF, stay on CHANNEL
uci commit acs_multiband
uci set diffserv.@general[0].enabled='1'                # Differentiated services: ON
uci set diffserv.@general[0].optimized_cc='1'           # C&C and voice optimization (URLLC): ON
uci set diffserv.@general[0].optimized_vi='1'           # Video optimization: ON
uci set diffserv.@general[0].low_latency='0'            # Optimize for latency over throughput: OFF
uci set diffserv.@general[0].diversity_rates='0'        # Optimize for robustness: OFF
uci set diffserv.@qdetection[0].qdetection_enabled='0'  # Automatic C&C queue detection: OFF
while uci -q delete diffserv.@mark[0]; do :; done       # Remove all traffic rules, defaults included
m() { uci add diffserv mark >/dev/null; uci set diffserv.@mark[-1].proto="$1"; uci set diffserv.@mark[-1].ports="$2"; uci set diffserv.@mark[-1].dscp="$3"; uci set diffserv.@mark[-1].comment="$4"; }
m tcp 7447 CS6 "Zenoh"
m udp 7446 CS6 "Zenoh scouting"
m tcp 22 CS6 "SSH"
uci commit diffserv
EOF
done
for ip in $RADIO_IPS; do ssh root@$ip reboot; done # Reboot all radios to apply (drones first, ground last, as in RADIO_IPS)

# Check that configuration was applied
for ip in $RADIO_IPS; do
  echo "===== $ip"
  ssh root@$ip 'uci show wireless | grep -E "mesh_id|chanbw|distance|txpower|rts"; echo "dscp_rules=$(iptables -t mangle -S | grep -c DSCP)"; echo "peers=$(iwinfo wlan0 assoclist | grep -c dBm)"'
done

# Link status
for ip in $RADIO_IPS; do
  echo "===== $ip"
  ssh root@$ip 'iw dev wlan0 station dump | grep -E "Station|signal:|tx packets|tx retries|tx failed|tx bitrate|rx bitrate" | grep -v "ack signal"'
done

# Adjust power setting (e.g., 23dBm = 199mW)
TXPOWER=23; for ip in $RADIO_IPS; do ssh root@$ip "uci set wireless.radio0.txpower='$TXPOWER'; uci commit wireless; reboot"; done
for ip in $RADIO_IPS; do echo -n "$ip "; ssh root@$ip 'iw dev wlan0 info | grep txpower'; done # Check
````

<!--
- [Doodle Labs Knowledge Base](https://kb.doodlelabs.com/product-index)
-->

## RC Input

TELEM3 (ArduPilot's `SERIAL5`) is the [rightmost 6-pin port on the second row from the bottom on the Jetson Baseboard](https://docs.holybro.com/autopilot/pixhawk-baseboards/pixhawk-jetson-baseboard/ports-pinout#tel1-tel3-ports)

Use it to connect an ExpressLRS (ELRS) receiver (e.g., [Radiomaster XR3 Nano](https://radiomasterrc.com/products/xr3-nano-multi-frequency-antenna-diversity-expresslrs-receiver?variant=46486320971968), [[user manual](https://cdn.shopify.com/s/files/1/0609/8324/7079/files/XR3.pdf?v=1739432399)]) and bind it to an RC (e.g., [Radiomaster Boxer ELRS](https://radiomasterrc.com/products/boxer-radio-controller-m2?variant=46486352167104), [[user manual](https://cdn.shopify.com/s/files/1/0701/8066/7584/files/BOXER_A1.9.pdf)])

```sh
# XR3       TELEM3
5V          pin 1 (+5V)
TX          pin 3 (RX in)
RX          pin 2 (TX out)
GND         pin 6 (GND)
```

To check the receiver's settings, power it with the Boxer RC off: after 60s, the XR3's LED goes from blinking orange to green and it opens WiFi network `ExpressLRS RX` (password `expresslrs`); connect, browse to `http://10.0.0.1`, and check:

```sh
Firmware Rev.       3.x.x (abc123) ISM2G4   # The Boxer RC must run the same ELRS major version (3.x) and regulatory domain (ISM2G4)
Serial Protocol     CRSF                    # (default)
```

With the Boxer RC off, put the XR3 in bind mode by powering it on and off 3 times, each for <2s: the LED will start double-blinking orange

On the Radiomaster Boxer, press `SYS`, on the `TOOLS` page select `ExpressLRS` (at the bottom, check the version, e.g. `3.x.x ISM2G4`), and set:

```sh
Packet Rate         50Hz(-115dBm)           # Longest range (default 250Hz)
TX Power
  Max Power         250mW                   # (default 100mW)
  Dynamic           Off                     # Transmit at Max Power (default Off)
```

Select `[Bind]`: once bound and connected, the XR3's LED is solid (blue at 50Hz)

When the link drops, the XR3 stops sending channels and the autopilot's RC failsafe engages

<!--
- ELRS sends CH5 (AUX1) with 2 positions only and uses it as its own arm flag
- ArduPilot ignores CH5 (`RC5_OPTION 0`) and arms/disarms with the sticks (`ARMING_RUDDER 2`)
- The Boxer uses the flag for Dynamic Power: with `Dynamic On` and CH5 low, the Boxer starts at minimum power
-->

### ArduPilot/CRSF Configuration

```sh
SERIAL5_PROTOCOL    23                      # RCIN on port TELEM3
RC_OPTIONS          8736                    # Bit 5 (Arming check throttle for 0 input), Bit 9 (Suppress CRSF mode/rate message for ELRS systems), and Bit 13 (Use 420kbaud for ELRS protocol)
RSSI_TYPE           3                       # Sets the Received Signal Strength Indicator (RSSI) source to ReceiverProtocol
```

### PX4/SBUS Configuration

Connect the XR3 to RC IN, the [bottom-left 5-pin port on the Jetson Baseboard](https://docs.holybro.com/autopilot/pixhawk-baseboards/pixhawk-jetson-baseboard/ports-pinout#rc-in-port)

```sh
# XR3       RC IN
5V          pin 1 (+5V)
TX          pin 2 (SBUS in)
GND         pin 5 (GND)
RX          Not connected
```

On `http://10.0.0.1`, set `Serial Protocol` to `SBUS` and `SBUS Failsafe` to `No Pulses`: PX4 (and ArduPilot) read SBUS on RC IN without further configuration, but SBUS carries no link RSSI for QGC
