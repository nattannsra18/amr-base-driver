# Physical AMR Base Driver

[![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros)](https://docs.ros.org/en/jazzy/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-24.04-E95420?logo=ubuntu&logoColor=white)](https://releases.ubuntu.com/24.04/)
[![Platform](https://img.shields.io/badge/SBC-ODROID--C4-4C566A)](https://www.hardkernel.com/shop/odroid-c4/)
[![License](https://img.shields.io/badge/license-Apache--2.0-blue.svg)](LICENSE)

This ROS 2 Jazzy package runs on a physical indoor delivery robot. It connects
an ODROID-C4, ESP32 motor controller, YDLidar X3, wheel encoders, and MPU6050
to support driving, map creation with `slam_toolbox`, and AMCL localization.

<p align="center">
  <a href="docs/images/physical-robot-prototype.jpeg">
    <img src="docs/images/physical-robot-prototype.jpeg" alt="Physical AMR prototype with an aluminum chassis, front caster, exposed electronics, and a mast-mounted LiDAR and camera" width="480">
  </a>
  <br>
  <em>The physical prototype used for development and supervised navigation tests.</em>
</p>

### Demo — Creating a map through the web interface

A physical-robot SLAM mapping test using the web interface.
Click the thumbnail to watch the video on YouTube.

<p align="center">
  <a href="https://www.youtube.com/watch?v=5Lu37r9D3EI">
    <img src="https://img.youtube.com/vi/5Lu37r9D3EI/hqdefault.jpg" alt="Watch the physical robot SLAM mapping demo through the web interface on YouTube" width="640">
  </a>
  <br>
  <a href="https://www.youtube.com/watch?v=5Lu37r9D3EI">Watch the web-based SLAM mapping demo →</a>
</p>

This repository contains the robot-side hardware code, physical Nav2 profile,
and Robot Agent used to connect the robot to the web control platform.
The related projects are
[Indoor Delivery Robot Platform](https://github.com/nattannsra18/indoor-delivery-robot)
and
[AMR Navigation, Vision & Diagnostics](https://github.com/nattannsra18/amr-navigation-vision-diagnostics).

> [!CAUTION]
> A fresh base launch starts with motor output disabled. After telemetry and
> the physical area are verified, the base is armed once for the attended
> session. Normal AMCL, Nav2, and web-service restarts do not lock the motors.
> The physical motor cutoff stays within reach at all times.

## Source status

Documentation reviewed on 2026-12-29 against source revision `ed226b2`.
This repository maintains the physical runtime independently of the web
platform's `v0.6.0` release. Deployment on the ODROID must be checked separately.
Historical measurements and outstanding acceptance work are recorded in
[docs/VALIDATION.md](docs/VALIDATION.md); this is not a payload-validated delivery robot.

Recent source capabilities include authenticated manual driving from the web,
per-delivery Nav2 speed settings, host CPU/memory/temperature reporting, and
an outbound camera relay. The provisional post-initial-pose verification gate
was reverted; do not assume that additional gate is active.

## Hardware and software

| Part | Role |
|---|---|
| ODROID-C4 | Ubuntu 24.04 and ROS 2 Jazzy |
| ESP32-WROOM DevKit, 38-pin | Wheel PI, encoders, MPU6050, and UART telemetry |
| TB6612FNG | Left and right TT motor driver |
| TT motors, encoders, and passive caster | Differential-drive base |
| YDLidar X3 | Scan for SLAM and localization |
| `robot_localization` | Fuses wheel odometry with IMU data |
| `slam_toolbox` | Builds a 2D map |
| AMCL + map server | Localizes the robot on a saved map |

Physical-test notes are in [docs/VALIDATION.md](docs/VALIDATION.md). Room maps
and rosbags stay out of Git because they contain private layout and test data.

## System overview

```mermaid
flowchart LR
  user["Operator<br/>RViz / keyboard"] --> command["Teleop or Nav2 command"]

  subgraph odroid["ODROID-C4 · ROS 2 Jazzy"]
    relay["cmd_vel_passthrough"]
    bridge["serial_bridge"]
    resampler["scan_resampler"]
    ekf["robot_localization EKF"]
    slam["SLAM Toolbox"]
    amcl["Map server + AMCL"]
  end

  subgraph sensors["Sensors"]
    lidar["YDLidar X3"]
    encoder["Wheel encoders"]
    imu["MPU6050"]
  end

  subgraph drive["Drive hardware"]
    esp32["ESP32<br/>wheel PI + watchdog"]
    driver["TB6612FNG"]
    motors["Left + right motors"]
  end

  command -->|"/cmd_vel"| relay
  relay -->|"/cmd_vel_safe"| bridge
  bridge <-->|"115200 baud<br/>binary + CRC-16"| esp32
  esp32 --> driver --> motors
  encoder --> esp32
  imu --> esp32
  esp32 -->|"/wheel/odometry<br/>/imu/data_raw<br/>/diagnostics"| bridge
  bridge --> ekf
  lidar -->|"/scan_raw"| resampler
  resampler -->|"/scan"| slam
  resampler -->|"/scan"| amcl
  ekf -->|"/odometry/filtered"| slam
  ekf -->|"/odometry/filtered"| amcl
```

The ODROID runs ROS, state estimation, and diagnostics. The ESP32 handles the
wheel loop and turns PWM off when commands stop arriving. SLAM and AMCL share
the same scan and EKF output, but operate as separate modes.

## Web Robot Agent

The source for the Robot Agent is included at
[`robot_agent/amr_web_bridge`](robot_agent/amr_web_bridge). It is the ROS 2
package that authenticates this ODROID with the FastAPI control plane, reports
telemetry, diagnostics, maps and Nav2 paths, and accepts only authenticated
navigation, manual-driving, mapping, localization, or emergency commands. The physical ODROID profile and hardened
systemd unit are included with the package.

The base driver and Agent are built together from the same workspace:

```bash
cd ~/amr_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select amr_base_driver amr_web_bridge
source install/setup.bash
```

The profile in
`robot_agent/amr_web_bridge/config/profiles/odroid_c4_tt_prototype.yaml` is
the starting point for this chassis. Connection URL, enrollment token, and
credential file are deployment secrets and stay outside Git. The Agent can be
started with the profile after those values are configured:

```bash
ros2 run amr_web_bridge web_bridge_node --ros-args \
  --params-file ~/amr_ws/src/amr_base_driver/robot_agent/amr_web_bridge/config/profiles/odroid_c4_tt_prototype.yaml \
  -p server_url:=wss://control.example.com
```

The systemd Agent and navigation stack use the same Fast DDS implementation
with UDP-only subnet discovery. Runtime control stays on the ODROID while the
Agent's WebSocket remains the authenticated control-plane boundary. Subnet
discovery is retained because late-joining diagnostics were unreliable with
Fast DDS localhost-only discovery on the physical Jazzy image. The installer
grants the Agent a narrow ACL for the configured map
directory so map catalogs and map-management operations remain available.

For ODROID service installation, use the included installer. It builds a
relocatable Agent workspace, installs the profile and credentials with limited
permissions, then enables `indoor-delivery-robot-agent.service`. Verify the
commands first with `--dry-run`; the enrollment token is read from a protected
file or environment variable, never from the command line.

```bash
sudo ./scripts/install_robot_agent.sh \
  --profile robot_agent/amr_web_bridge/config/profiles/odroid_c4_tt_prototype.yaml \
  --control-url wss://control.example.com \
  --enrollment-token-file /path/to/protected-token
```

## Start after ODROID power-on

Install the navigation boot service once to start the physical base driver,
LiDAR, and scan resampler whenever the ODROID starts. The service owns the
LiDAR, so it disables the older standalone `ydlidar-x3.service` to avoid two
drivers opening the same serial device. AMCL and Nav2 start only after Map
Management selects a valid active map. The selected map is persisted through a
stable active-map link, so service startup never depends on a timestamped map
filename. It sends no navigation goal at startup; the ESP32 watchdog also
requires a fresh command before PWM can be applied.

```bash
sudo ./scripts/install_navigation_service.sh
```

The installer defaults to motors disabled. Its explicit `--enable-motors`
option persists a different startup policy; a service installed with that option
must not be described as motor-disabled on boot. Inspect the effective
`/etc/indoor-delivery-robot/navigation.env` before relying on startup behavior.

### Outbound live camera stream

The dashboard camera uses the webcam's hardware MJPEG output directly, without
publishing video frames over ROS 2 or DDS. Install the lightweight boot service
on the ODROID after connecting the USB camera:

```bash
sudo apt-get install ustreamer
sudo ./scripts/install_camera_stream.sh
```

The capture installer defaults to 352x288 hardware MJPEG with a requested
30 fps, bound to `127.0.0.1:8081`. `--resolution` overrides the capture size.
The Robot Agent installer enables a separate outbound WSS camera relay with
`CAMERA_RELAY_FPS=30`; actual frame rate depends on capture, viewers, and network
backpressure. The web Gazebo launcher separately uses a 15 fps relay limit.
The relay and server retain only the newest frame, preventing stale frames
from accumulating on weak Wi-Fi. The robot needs only outbound HTTPS/WSS access;
Tailscale and inbound camera ports are not required for normal operation.

Optionally include `--map-yaml` during navigation-service installation to set the first active
map. Otherwise select a map in Map Management; the Agent saves it and starts
the localization stack. Nav2 deliberately waits for an operator-confirmed
Initial Pose before activating. A saved map cannot establish the physical
robot's current position after it has been moved while powered off. Set the
Initial Pose in the web control center after placing the robot; this only
establishes localization and does not issue a motion command.

## Power and pinout

The wiring image is intentionally omitted until the published diagram matches
the assembled robot exactly. The following table is the pinout used by the
firmware. The controller is a 38-pin ESP32-WROOM DevKit in a 38-pin I/O
expansion board.

| Used for | ESP32 pin | Connected to |
|---|---:|---|
| UART receive from ODROID | GPIO34 (`RX2`) | ODROID-C4 pin 32, `UART_EE_C` TX |
| UART transmit to ODROID | GPIO23 (`TX2`) | ODROID-C4 pin 26, `UART_EE_C` RX |
| UART ground | GND | ODROID-C4 pin 6 GND |
| Left encoder A / B | GPIO25 / GPIO26 | Left motor encoder A / B |
| Right encoder A / B | GPIO35 / GPIO33 | Right motor encoder A / B; GPIO35 needs an external pull-up |
| MPU6050 SDA / SCL | GPIO21 / GPIO22 | MPU6050 SDA / SCL |
| Left motor PWM / direction | GPIO14 / GPIO18 / GPIO19 | TB6612FNG `PWMA` / `AIN1` / `AIN2` |
| Right motor PWM / direction | GPIO27 / GPIO16 / GPIO17 | TB6612FNG `PWMB` / `BIN1` / `BIN2` |
| Motor standby | GPIO32 | TB6612FNG `STBY`; LOW stops motor output |

GPIO1 and GPIO3 stay free for USB flashing and the Arduino serial monitor.

| Power path | What it powers |
|---|---|
| 2S 18650, 5000 mAh pack | TB6612FNG motor supply and ESP32 expansion-board DC input |
| 5 V, 5000 mAh power bank | ODROID-C4 |
| ODROID-C4 USB host | YDLidar X3 power and data |
| Shared GND | ODROID, ESP32, motor driver, and sensors use the same signal reference |

The 2S positive rail and 5 V power-bank rail are separate. Never apply the 2S
positive rail to the ODROID, GPIO pins, or a logic rail. Before powering the
robot, verify battery polarity, the fuse/cutoff, carrier input range,
logic-voltage jumper, and ground continuity.

## Command path and safety

Direct passthrough is the normal command path. The previous Drive Supervisor
remains in the repository for experiments but is disabled in the physical
configuration because it degraded SLAM behavior.

```mermaid
flowchart LR
  command["/cmd_vel"] --> fresh{"Command is fresh?"}
  fresh -- No --> stop["STOP"]
  fresh -- Yes --> relay["cmd_vel_passthrough"]
  relay --> safe["/cmd_vel_safe"]
  safe --> host{"Host checks"}
  host -- "motors disabled / stale telemetry" --> stop
  host -- Pass --> serial["UART wheel targets"]
  serial --> mcu{"ESP32 checks"}
  mcu -- "watchdog / IMU fault" --> pwm0["PWM = 0<br/>IMU faults latch"]
  mcu -- Pass --> pi["Wheel PI"]
  pi --> motors["TB6612FNG + motors"]
  stop --> serialstop["UART STOP"]
  serialstop --> pwm0
```

The base uses several layers of protection:

1. A cold base launch defaults to `enable_motors:=false`; arm only after the
   physical area and telemetry are ready.
2. Teleop has a dead-man timeout.
3. The serial bridge refuses to arm with stale telemetry or an active MCU fault.
4. The ESP32 checks packets and stops after a 300 ms command timeout.
5. The physical motor cutoff stays within reach during every attended test.

Wheel speed and encoder data remain visible in diagnostics and odometry.
The serial bridge implements a configurable wheel-stall guard, but the checked-in
`config/base_driver.yaml` sets `stall_guard_enabled: false` for an attended test
configuration. The current firmware does not latch encoder-stall faults; IMU
faults and the command watchdog still stop output. This configuration must not
be presented as validated unattended operation. Verify effective parameters
and physical acceptance before deployment; this documentation does not change
any guard or runtime setting.

A software stop is useful, but it is not a replacement for a certified
emergency stop.

## Frames, odometry, and geometry

```mermaid
flowchart TB
  map["map"] -->|"SLAM Toolbox or AMCL<br/>one authority at a time"| odom["odom"]
  odom -->|"robot_localization EKF"| footprint["base_footprint"]
  footprint -->|"static z = 0.0325 m"| base["base_link"]
  base -->|static| laser["laser_frame"]
  base -->|static| imu["imu_link"]
  wheel["Wheel velocity + yaw rate"] --> ekf["EKF"] --> odom
  gyro["MPU6050 angular velocity"] --> ekf
  scan["YDLidar /scan"] --> matching["LiDAR map matching"] --> map
```

The MPU6050 has no magnetometer. Wheel data and gyro yaw rate provide local
motion, while LiDAR mapping or localization corrects long-term heading.
Only one node should publish each TF edge.

| Item | Measurement | Transform from `base_link` |
|---|---:|---:|
| Wheel radius | 0.0325 m | n/a |
| Wheel separation | 0.355 m centre-to-centre | n/a |
| LiDAR | x=0.345 m from front, z=0.395 m from floor | x=-0.042, y=-0.005, z=0.3625, yaw=0 |
| MPU6050 | x=0.030 m from front, z=0.075 m from floor | x=0.273, y=0, z=0.0425, yaw=0 |

The following conservative footprint is used for physical navigation:

```text
[[ 0.303,  0.190],
 [ 0.303, -0.190],
 [-0.087, -0.190],
 [-0.087,  0.190]]
```

These are nominal physical dimensions. The checked-in calibrated odometry
parameters in `config/base_driver.yaml` use wheel radius `0.032085 m`, wheel
separation `0.36094 m`, and left/right encoder CPR `2362.4` / `2367.0`. Inspect
the effective ROS parameters to establish what a deployed robot uses.
Remeasure and recalibrate after changing wheels, hubs, sensor mounts, or the caster.

## ROS interfaces

| Topic | Purpose |
|---|---|
| `/scan_raw` | Original YDLidar samples |
| `/scan` | Angle-aware, fixed 360-beam scan |
| `/wheel/odometry` | Encoder-derived base motion |
| `/odometry/filtered` | EKF output for SLAM and localization |
| `/imu/data_raw` | Calibrated MPU6050 measurement |
| `/joint_states` | Wheel state |
| `/diagnostics` | Serial, MCU, drive telemetry, and sensor health |

| Interface | Purpose |
|---|---|
| `/cmd_vel` | Input velocity command |
| `/cmd_vel_safe` | The only command topic sent to the base bridge |
| `/set_motors_enabled` | Arm or lock the motors without restarting ROS |
| `/clear_motor_fault` | Clear a latched fault after its physical cause is fixed |
| `/reset_wheel_odometry` | Reset integrated wheel pose while stopped |

## Build and first checks

The system requires Ubuntu 24.04 with ROS 2 Jazzy, `robot_localization`,
`slam_toolbox`, Nav2 map server, AMCL, and `ydlidar_ros2_driver` in the same
colcon workspace. USB rules map `/dev/robot-esp32` to port 1.4 and
`/dev/robot-lidar` to port 1.1. The production UART link uses `/dev/ttyAML6`
at 115200 baud.

```bash
cd ~/amr_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select amr_base_driver
source install/setup.bash
colcon test --packages-select amr_base_driver
colcon test-result --verbose
```

Start a new base session with motor output disabled, verify the system, then
arm once for the attended run:

```bash
source /opt/ros/jazzy/setup.bash
source ~/amr_ws/install/setup.bash
ros2 launch amr_base_driver base_hardware.launch.py enable_motors:=false
```

Before a floor test, check `/diagnostics`, `/wheel/odometry`, `/imu/data_raw`,
`/scan`, and the TF chain. In a clear area with the cutoff ready, arm without
restarting ROS:

```bash
ros2 service call /set_motors_enabled std_srvs/srv/SetBool "{data: true}"
```

Use the physical cutoff or a deliberate software stop when motion must stop;
normal localization, Nav2, and web-service restarts do not lock the motors.

### Black-box recording modes and latency semantics

Recording is on demand in the installed physical service configuration:

| Entry point | Checked-in behavior |
| --- | --- |
| Direct `base_hardware.launch.py` | `enable_black_box` defaults to `true` |
| Installed base service / localization launch | Disables the launch recorder |
| Installed Agent service | Sets `AMR_BLACK_BOX_ENABLED=false` |
| Direct Agent process | Embedded recorder enabled unless the environment disables it |
| Navigation installer | Installs the standalone recorder service, then disables and stops it |

The standalone recorder uses the path below; the Agent's embedded recorder
instead writes `/var/lib/indoor-delivery-robot/black-box` and incidents under
`/var/lib/indoor-delivery-robot/incidents`. Select the path matching the actual
recorder. No recording should be assumed to exist just because a service is installed.

`black_box_recorder` retains rolling JSONL segments under
`~/.local/state/indoor-delivery-robot/black-box`.  The `age_ms` field is the
ROS message-header timestamp to recorder-callback age measured on the same
ODROID clock.  It is an operational end-to-end proxy that includes publisher,
executor, DDS transport, and scheduling delay; sensor topics may also include
driver timestamping delay.  It is deliberately **not** labelled wire-only DDS
latency.  This proxy is sufficient for diagnosing control-impacting stale data
on the single-computer robot.  Use a sequence-matched ping/pong publisher only
when validating DDS transport independently or moving publishers off-board.

Audit a rolling window or an incident snapshot without sending any motion
command. The report checks ESP32 faults, telemetry-inconsistent stall reports,
expired commands that remain non-zero, and wheel-odometry/IMU direction signs:

```bash
ros2 run amr_base_driver motion_audit \
  ~/.local/state/indoor-delivery-robot/black-box
```

`odometry_imu_sign: NO_DATA` is expected while stationary; it becomes PASS or
FAIL only after the window contains commanded motion above the noise threshold.

Run the attended encoder/odometry direction check only with a clear floor and
the physical cutoff in reach.  Its safe defaults are 0.12 m for straight and
reverse motion, 0.20 rad for each rolling pivot, and an 8 s hard deadline:

```bash
source /opt/ros/jazzy/setup.bash
source ~/amr_ws/install/setup.bash
./scripts/run_controlled_motion_hil.sh --execute
```

## Mapping and localization

The X3 publishes original points on `/scan_raw`. `scan_resampler` maps them by
angle into a fixed 360-beam `/scan`. The YDLidar SDK `fixed_resolution` option
stays disabled because it can truncate points while the LiDAR motor settles.

To map, start the nodes first, then arm after checking telemetry and the clear
travel area:

```bash
ros2 launch amr_base_driver mapping.launch.py enable_motors:=false
```

For attended mapping, first check the fuse, cutoff, diagnostics, and clear
floor. Smooth forward segments and rolling arcs make better maps than fast
pivots or obstacle contact. Save the map from another terminal when complete:

```bash
mkdir -p ~/maps
ros2 run nav2_map_server map_saver_cli -f ~/maps/indoor_map
```

To localize on a saved map:

```bash
ros2 launch amr_base_driver localization.launch.py \
  map_yaml:=/absolute/path/to/indoor_map.yaml \
  enable_motors:=false
```

In RViz, set the initial pose in the `map` frame and verify that `/scan`
overlaps the map. If another launch already publishes `base_link -> laser_frame`,
use `publish_sensor_tf:=false` until the duplicate TF publisher is removed.

## Web operations

The physical Agent accepts bounded manual commands up to `0.30 m/s` and
`1.0 rad/s`, refreshes a dead-man deadline, and rejects commands for another
robot, during mapping, or while a motion stop is latched. Navigation commands
carry separate linear/angular limits selected in the web UI and applied to
Nav2. These software bounds are not measured safe speeds for every load or floor.

Host telemetry reports CPU usage, memory usage, and temperature when available.
The camera uses its own authenticated outbound socket so video does not share
the operational telemetry connection.

## Nav2 status

The physical Nav2 profile is included in this repository. It uses AMCL, Navfn,
Regulated Pure Pursuit, velocity smoothing, and a laser collision monitor with
conservative limits for the passive caster. See
[`docs/VALIDATION.md`](docs/VALIDATION.md) for the repeatable floor-test
procedure and current validation evidence.

## Keyboard station and fault recovery

`robot_station.sh station` opens the mapping stack, a WASD controller, and a
live sensor dashboard. It publishes at 20 Hz while a movement key is held and
sends zero after 0.35 seconds without input. Space or X stops, Q exits, and R
resets wheel odometry while stopped.

```bash
./robot_station.sh station
./robot_station.sh stop
```

After physically clearing the robot and confirming that it has stopped, clear
a latched fault:

```bash
ros2 service call /clear_motor_fault std_srvs/srv/Trigger '{}'
```

Do not resume motion until `/diagnostics` reports `mcu_fault=0`, fresh serial
telemetry, and zero wheel motion.

## Firmware and UART

The ESP32 source and flashing guide are in
[`firmware/esp32`](firmware/esp32/README.md). It uses a fixed 44-byte binary
telemetry frame with CRC-16. A 40 MHz flash clock is used because the physical
controller produced repeatable bootloader checksum failures at 80 MHz.

| ODROID-C4 | ESP32 |
|---|---|
| Pin 32 TX | GPIO34 RX2 |
| Pin 26 RX | GPIO23 TX2 |
| Ground | Ground |

The ESP32 has its own power source. Connect its USB cable only while flashing.

## Current limitations

- Drive Supervisor remains disabled for normal use because it previously
  distorted SLAM on this robot.
- The MPU6050 cannot provide an absolute heading by itself.
- Encoders cannot identify wheel-hub slip on the motor shaft.
- Floor friction and caster orientation still affect low-speed movement.
- Repeat geometry, stopping, and localization tests after physical changes.
- Software safeguards do not replace a physical emergency-stop circuit.

## Repository layout

```text
amr-base-driver/
├── amr_base_driver/       # ROS nodes, protocol, safety, and conditioning
├── config/                # Base, EKF, LiDAR, SLAM, and AMCL parameters
├── launch/                # Hardware, mapping, and localization bringup
├── firmware/esp32/        # ESP32 source and flashing guide
├── robot_agent/           # Web Robot Agent, profiles, service, and tests
├── scripts/               # Agent installation and hardware-contract checks
├── test/                  # Protocol, safety, estimation, and scan tests
├── docs/VALIDATION.md     # Physical-test notes
├── 99-amr-serial.rules    # Stable USB device naming
└── robot_station.sh       # Mapping/calibration workstation
```

## License

This project is licensed under the [Apache License 2.0](LICENSE).

## Author

Built by [nattannsra18](https://github.com/nattannsra18).
