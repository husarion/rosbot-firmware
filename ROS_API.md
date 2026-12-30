# ROS API

The MCU's ROS 2 interface, advertised on the SBC by
[rosbot_mavlink_bridge], which translates the firmware's MAVLink link.
Downstream nodes (e.g. `rosbot_ros`) consume this node name, topic list,
types, namespacing and QoS; see [ARCHITECTURE.md](ARCHITECTURE.md) for the
wire side.

## Nodes

[rosbot_mavlink_bridge]: ./bridge/rosbot_mavlink_bridge

| NODE             | DESCRIPTION                                                                                                                                                                                       |
| ---------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| **`rosbot_mcu`** | Node exposing the ROSbot MCU's topics and services. Advertised by [rosbot_mavlink_bridge]. |

## Topics

[diagnostic_msgs/DiagnosticArray]: https://docs.ros.org/en/jazzy/p/diagnostic_msgs/msg/DiagnosticArray.html
[sensor_msgs/BatteryState]: https://docs.ros.org/en/jazzy/p/sensor_msgs/msg/BatteryState.html
[sensor_msgs/Image]: https://docs.ros.org/en/jazzy/p/sensor_msgs/msg/Image.html
[sensor_msgs/Imu]: https://docs.ros.org/en/jazzy/p/sensor_msgs/msg/Imu.html
[sensor_msgs/JointState]: https://docs.ros.org/en/jazzy/p/sensor_msgs/msg/JointState.html
[sensor_msgs/Range]: https://docs.ros.org/en/jazzy/p/sensor_msgs/msg/Range.html
[std_msgs/Float32MultiArray]: https://docs.ros.org/en/jazzy/p/std_msgs/msg/Float32MultiArray.html
[std_msgs/UInt8]: https://docs.ros.org/en/jazzy/p/std_msgs/msg/UInt8.html
[std_msgs/UInt8MultiArray]: https://docs.ros.org/en/jazzy/p/std_msgs/msg/UInt8MultiArray.html

| Rb  | Rb XL | TOPIC                  | DESCRIPTION                                                 |
| --- | ----- | ---------------------- | ----------------------------------------------------------- |
| ✅  | ✅    | **`battery`**          | Battery status. <br /> _[sensor_msgs/BatteryState]_         |
| ❌  | ✅    | **`battery/charger_type`** | Charger in use: 0 none, 1 USB-C, 2 inductive. <br /> _[std_msgs/UInt8]_ |
| ✅  | ✅    | **`buttons`**          | Pressed buttons, bit 0 = button 1, bit 1 = button 2 (ROSbot; XL has only button 1). <br /> _[std_msgs/UInt8]_ |
| ✅  | ✅    | **`diagnostics`**      | MCU and hardware health, 1 Hz — see below. <br /> _[diagnostic_msgs/DiagnosticArray]_ |
| ❌  | ✅    | **`led_strip`**        | LED strip command. Without a frame for 1 s the firmware takes over: dim white front / red rear with orange breathing centres while the robot moves, idle animation otherwise. <br /> _[sensor_msgs/Image]_ |
| ✅  | ✅    | **`leds`**             | Rear panel LEDs command. <br /> _[std_msgs/UInt8]_          |
| ✅  | ❌    | **`ranges`**           | Range sensor data, one message per sensor (`frame_id`). NaN = no reading (sensor lost or timed out), −inf / +inf = below / above the measurable range (REP-117). <br /> _[sensor_msgs/Range]_ |
| ✅  | ✅    | **`_imu/data`**        | Raw IMU data. <br /> _[sensor_msgs/Imu]_                    |
| ✅  | ✅    | **`_imu/calibration`** | BNO055 calibration status, 5 Hz — see below. <br /> _[std_msgs/UInt8MultiArray]_ |
| ✅  | ✅    | **`_motors/cmd`**      | Wheel speed commands. After an MCU start or 300 ms without a command the wheels stay braked until a command with all speeds 0. ROSbot XL scales the four speeds down together so that the robot stays within 0.8 m/s in every direction and turns at no more than 4 rad/s (about 5.3 rad/s with fixed wheels). <br /> _[std_msgs/Float32MultiArray]_ |
| ✅  | ✅    | **`_motors/feedback`** | Wheel feedback. <br /> _[sensor_msgs/JointState]_           |

## Services

[std_srvs/Trigger]: https://docs.ros.org/en/jazzy/p/std_srvs/srv/Trigger.html

| SERVICE                       | DESCRIPTION                                                                  |
| ----------------------------- | ---------------------------------------------------------------------------- |
| **`_mcu_id`**                 | Get MCU ID. <br /> _[std_srvs/Trigger]_                                      |
| **`_power_board_info`**       | ROSbot XL only. Power board firmware and hardware version as JSON in `message`: `{"firmware_version": "v1.0.1", "board_version": "v1.4"}`. `success` is false (empty strings) when the power board has not reported yet or the robot has no power board, so a caller should retry for a few seconds after boot. <br /> _[std_srvs/Trigger]_ |
| **`_imu/start_calibration`**  | Start a calibration session (red LED fast blink, 180 s). <br /> _[std_srvs/Trigger]_ |
| **`_imu/stop_calibration`**   | End the session early. <br /> _[std_srvs/Trigger]_             |
| **`_imu/save_calibration`**   | Persist the chip's current offsets to flash. <br /> _[std_srvs/Trigger]_ |

## Diagnostics

The MCU sends its health once a second and the bridge publishes it on
`diagnostics` (in the robot namespace, like the other rosbot_ros
diagnostics), readable with `rqt_robot_monitor` or a
`diagnostic_aggregator`. Every status is named `<hardware_id>: <part>`, where
`hardware_id` is `rosbot_mcu` (or `rosbot_mcu <namespace>`, so statuses of
several robots stay apart once merged). Counters
are since the MCU booted; "recent" means the counter grew within the last
10 s (an MCU reboot starts the history over).

| Status | ERROR | WARN | Values |
| --- | --- | --- | --- |
| `MCU` | smallest stack headroom < 64 B | headroom < 128 B, heap never used < 4 KB, CPU idle < 20 %, last reset was a firmware fault, running on the internal oscillator because the crystal did not start | clock source, uptime, last reset cause, CPU idle %, heap, stack headroom and its task |
| `IMU` | IMU not initialised or last read failed | recent read errors or bus resets | read errors, bus resets |
| `Range sensors` (ROSbot) | a sensor did not initialise, or stopped answering (the firmware re-initialises the sensors, 1 s to 16 s apart) | a sensor recently timing out, recent bus resets | timeouts per sensor, bus resets |
| `Motors` | motor fault active: driver fault, or the wheel monitor stopped the wheels (stall or lost encoder, reversed encoder, impossible speed, overcurrent on ROSbot XL rev 1.2) until a zero-velocity command | recent motor faults | fault events |
| `Link` | — | MCU recently dropped telemetry (TX queue full) or got corrupted frames | dropped frames both ways, connections |
| `Power` | battery critical, power board not answering (XL) | battery low | power board answering, Ethernet link (XL) |
| `EMC` (ROSbot XL) | — | an [EMC test setting](#emc-test-settings) is active; absent otherwise | value set and value in use |
| `Firmware` | the MCU image is not the release the driver ships, or the power board image is not a listed release | — | MCU and power board image SHA-256 |

The `Firmware` status appears once the MCU reported its image (firmware
v2.6.0+). The bridge takes the expected MCU hash from its
`expected_firmware_sha256` parameter (set by `rosbot_bringup`) and the power
board releases from `official_power_board_sha256`; an empty value skips that
check. The same hashes are logged when the link comes up.

## EMC test settings

ROSbot XL only. Parameters of `rosbot_mcu` that change what may cause an
emission peak, without a new firmware, to find its source in an EMC chamber.
They are for tests: the results in [docs/safety.md](docs/safety.md) hold for
the defaults only. Other values were tried on a robot without load, wheels in
the air. The motor current reading, and with it `effort` in `_motors/feedback`,
depends on the PWM frequency: at the same speed about 0.04 A less at 10 kHz and
0.08 A more at 40 kHz than at 20 kHz.

| Parameter (int) | Values, 0 = default | Default | While driving |
| --- | --- | --- | --- |
| `emc.led_spi_hz` | 328125 to 5250000, rounded down to 42 MHz / 2^n; -1 = strip black, clock stopped | 2625000 | allowed |
| `emc.motor_pwm_hz` | 10000 to 40000 | 20000 | refused |
| `emc.fan_pwm_hz` | 20000 to 40000; -1 = full speed without PWM | 25000 | allowed |
| `emc.edge_speed` | edges of the LED and motor PWM pins of the MCU: 1 medium, 2 high, 3 very high | 3 | refused |

```bash
ros2 param set /rosbot_mcu emc.motor_pwm_hz 30000
```

The call succeeds only once the MCU runs the value. Otherwise the reason is
`wheels are moving`, `out of range`, `not supported by this board` (the fan of
board rev 1.1 has no PWM) or `no answer from the MCU (firmware too old?)`. One
`emc.*` parameter can change per call. The bridge logs the value in use, and
while a setting differs from the default, `diagnostics` has a WARN status
`EMC` that lists it.

Nothing is stored on the robot. An MCU reboot keeps the settings, because the
bridge sends them again (once the wheels rest); a bridge restart returns to the
defaults.

| Step | If the peak changes, the source is |
| --- | --- |
| 1. Stop the robot (a braked motor does not switch) | motor drive |
| 2. `emc.led_spi_hz -1` | LED strip: data line or the LEDs' own PWM |
| 3. `emc.led_spi_hz 0`, black frames on `led_strip` | tells the two cases of step 2 apart |
| 4. `emc.fan_pwm_hz -1` | fan |
| 5. Lower frequency or slower edges of the source found | shows whether software is enough |

LED clocks differ by factors of 2 and share harmonics, so a peak shrinks
rather than moves. Above 30 MHz the motor PWM harmonics lie closer together
than the receiver bandwidth (120 kHz), so the frequency changes the level at
best.

## Battery

`battery` fields that need a note (ROSbot XL; ROSbot 2/3 keep NaN / UNKNOWN):

- `current` — signed, negative while discharging. The power board measures
  discharge current in 256 mA steps and charge current in 64 mA steps.
- `power_supply_status` — from the power board: `CHARGING`, `DISCHARGING`,
  `NOT_CHARGING` (adapter present but charging inhibited or no current
  flowing), `FULL`. Power board firmware before v1.0.4 reports `CHARGING`
  whenever an adapter is attached and never `FULL`.
- `present` — false when the power board sees no battery; `voltage`,
  `current`, `percentage` and `temperature` are NaN then.
- `percentage` — estimated (no fuel gauge). With power board firmware
  >= v1.0.5 the power board counts it: coulomb counting anchored at full
  charge, at the cut-off voltage and on a rested pack, kept across power
  cycles. With older power board firmware the MCU estimates it from voltage
  and current and starts over at every MCU boot. NaN until the first
  estimate.
- `capacity` — full capacity learnt by the power board (v1.0.5+, starts at
  the measured 9.0 Ah); NaN otherwise.
- `charge` — `percentage × capacity`, or `× design_capacity` when `capacity`
  is NaN.
- `design_capacity` — 7.8 Ah on ROSbot XL (3S3P × 2.6 Ah), 3.5 Ah on ROSbot 3
  (3S1P × 3.5 Ah). Bridges paired with older firmware always report 7.8.
- `cell_voltage` — one NaN per series cell: the pack has no per-cell
  measurement.

- `temperature` — pack temperature in Celsius from the power board NTC; NaN
  when the power board reports nothing usable.
- `power_supply_health` — `GOOD` with power board firmware >= v1.0.3 and no
  fault; `COLD` when charging is inhibited below 0 C; `UNSPEC_FAILURE` after
  charger I2C errors; `OVERHEAT`, `DEAD`; `UNKNOWN` with older power board
  firmware, an older bridge, or an unrecognised value.

On the wire this rides in `BATTERY_STATUS` `temperature` (cdegC) and
`charge_state` / `fault_bitmask`, plus `ROSBOT_POWER_SUPPLY` (11005) for
status, presence, design capacity, learnt capacity and charger type. `battery/charger_type`
needs firmware and bridge from the same release; with an older firmware it is
never published and `battery` keeps `UNKNOWN` status and `present = true`.

## IMU calibration

The BNO055 calibrates itself continuously; these entry points only show its
progress and persist the result, so the robot keeps driving throughout and
no MCU reset is needed.

`_imu/calibration` data layout:
`[sys, gyro, accel, mag, save_state, save_seq, has_saved, session]`.

- `sys`/`gyro`/`accel`/`mag` — the chip's CALIB_STAT, 0..3 each.
- `save_state` — result of the last save: 0 none, 1 saving, 2 saved,
  3 rejected (not calibrated), 4 failed (flash).
- `save_seq` — increments on every completed save attempt.
- `has_saved` — 1 when flash holds a calibration record.
- `session` — 1 while a session started by `_imu/start_calibration` is on.

Saving requires `gyro == accel == mag == 3`. `sys` is ignored: it is the
fusion's confidence, not an offset status, and it does not reliably reach 3
on an assembled robot. The session only drives the LED; a save is accepted
with or without one.

`_imu/save_calibration` replies `success` plus a JSON `message`:
`{"result": R, "sys": .., "gyro": .., "accel": .., "mag": ..}` with `R` one
of `saved`, `not_calibrated`, `failed`, `timeout`, `no_ack`, `no_status`.
Start/stop reply `{"result": "ok" | "rejected" | "no_ack"}`.
