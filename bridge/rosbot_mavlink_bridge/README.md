# rosbot_mavlink_bridge

ROS 2 bridge that talks MAVLink to the ROSbot firmware and exposes the MCU's
topics and services ([ROS_API.md](../../ROS_API.md)) under the `rosbot_mcu`
node, which the `rosbot_ros` driver inside
[rosbot-snap](https://github.com/husarion/rosbot-snap) consumes.

## Build

The bridge is a regular `ament_cmake` package and is **self-contained** —
the MAVLink dialect headers it needs are the canonical
[`mavlink_dialect/`](./mavlink_dialect/) tree shipped inside the package.
`just mavgen` (from the repo root) regenerates them in place; the
firmware build (CMake) reads from the same directory via its
include path. Single source of truth, no duplication.

```bash
# from the repo root
colcon build --packages-select rosbot_mavlink_bridge
. install/setup.bash
```

The CI matrix builds the same source tree against both `jazzy` and
`humble` containers (see `.github/workflows/ci.yaml`).

### Apt install (rosdistro)

Once released through bloom, the bridge is available as
`ros-<distro>-rosbot-mavlink-bridge` and is pulled in automatically as an
`exec_depend` of `rosbot_bringup`. Users on apt do not need this repo —
the bridge ships alongside `rosbot_ros`.

## Run

ROSbot XL (UDP transport):

```bash
ros2 launch rosbot_mavlink_bridge rosbot_xl.launch.py namespace:=rosbot
```

ROSbot (serial transport — pick the SBC's SBC<->MCU UART):

```bash
ros2 launch rosbot_mavlink_bridge rosbot.launch.py namespace:=rosbot \
  --ros-args -p serial_port:=/dev/ttyS4
```

The firmware sends its boot banner (`rosbot[_xl] <version> mavlink`) as a
STATUSTEXT on every new connection, and the bridge logs it when it matches.
It is informational only: the firmware variant is already checked by the
`pre_communication` handshake, so a missing banner never blocks telemetry.

## Topics / services

| Path (relative to namespace) | Type | QoS |
|---|---|---|
| `battery` | `sensor_msgs/BatteryState` | best_effort, depth 1 |
| `_imu/data` | `sensor_msgs/Imu` | best_effort, depth 1 |
| `_motors/feedback` | `sensor_msgs/JointState` | best_effort, depth 1 |
| `buttons` | `std_msgs/UInt8` | best_effort, depth 1 |
| `ranges` (rosbot only) | `sensor_msgs/Range` | best_effort, depth 1 |
| `_motors/cmd` | `std_msgs/Float32MultiArray` | best_effort, depth 1 |
| `leds` | `std_msgs/UInt8` | best_effort, depth 1 |
| `led_strip` (rosbot_xl only) | `sensor_msgs/Image` | best_effort, depth 1 |
| `_mcu_id` (service) | `std_srvs/Trigger` | — |
| `_power_board_info` (service, rosbot_xl only) | `std_srvs/Trigger` | — |
| `_imu/calibration` | `std_msgs/UInt8MultiArray` | best_effort, depth 1 |
| `_imu/start_calibration`, `_imu/stop_calibration`, `_imu/save_calibration` (services) | `std_srvs/Trigger` | — |


## Parameters

See `config/rosbot.yaml` and `config/rosbot_xl.yaml` for variants. Key
parameters:

- `transport`: `udp` | `serial`
- `peer_ip` / `peer_port` / `local_port` — UDP only (mavros default ports);
  datagrams from other addresses are ignored
- `serial_port` / `serial_baudrate` — serial only
- `ros_namespace` — prefixed onto every advertised topic/service/node name
- `enable_ranges`, `enable_led_strip` — variant gates
- `emc.*` (rosbot_xl only) — EMC test settings, see "EMC test settings" in the firmware ROS_API.md
- `publish_link_state` — if true, advertise an extra `mcu_link_state`
  `std_msgs/UInt8` topic for diagnostics (off by default for API parity)
- `timesync_alpha` — EWMA factor for the MCU-boot → wall-clock offset (see "Time synchronization" in the firmware ARCHITECTURE.md)
- `expected_banner_regex` — regex the boot banner is matched against (logged, not a gate)
