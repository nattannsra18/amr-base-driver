# Diagnostics and recovery

[Back to the project overview](../README.md)

Operational reference for the physical ODROID robot. These procedures do not
replace hardware commissioning or an operator within reach of the motor cutoff.
Run shell commands from the repository root unless otherwise noted.

## Black-box recording modes and latency semantics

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
