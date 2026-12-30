# Changelog

All notable changes to this project are documented here.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/)
and this project follows [Semantic Versioning](https://semver.org/spec/v2.0.0.html)
for the `X.Y.Z` portion of each tag.

Release tags are plain `vX.Y.Z` from 2.5.0 on: the firmware does not
depend on the ROS distro and one binary serves Jazzy and Lyrical. Up to
2.4.0 tags carried a track suffix (`-jazzy` for the main track — micro-ROS
until 2.2.0, MAVLink-only since — and `-jazzy-mavlink` for the former
MAVLink preview track); `v0.1.0-jazzy-mavlink` and `v1.1.0-jazzy` were
parallel lineages until MAVLink merged into `jazzy` in 2.0.0.

## [2.9.0] - 2026-12-30

The ROSbot XL firmware limits how fast the robot turns. The bridge has new parameters for EMC tests.

### Added

- ROSbot XL: parameters `emc.led_spi_hz`, `emc.motor_pwm_hz`, `emc.fan_pwm_hz` and `emc.edge_speed` on `rosbot_mcu` change the LED clock, motor and fan PWM and pin edges at runtime, for finding the source of a peak in an EMC chamber. Defaults are unchanged. Needs the bridge and the firmware of this release.

### Changed

- ROSbot XL turns at no more than 4 rad/s, also for raw `_motors/cmd` commands (about 5.3 rad/s with fixed wheels). Before, only the wheels were limited, which allowed about 5 rad/s on mecanum wheels. The `rosbot_ros` default of 3.14 rad/s is not affected.

### Fixed

- ROSbot XL: the fan starts as soon as the board is above 30 °C. Its lowest duty was 20 %, too little to start it from standstill, so it stood still until about 33 °C. It now starts with 1 s at full speed, and the lowest duty is 40 %.
- ROSbot XL: a running fan stops at 27 °C instead of 30 °C, so it does not switch on and off around 30 °C.

## [2.8.0] - 2026-12-29

The ROSbot XL wheels lock when the Power Board stops answering. The bridge did not change since 2.6.0.

### Changed

- ROSbot XL: when the Power Board (firmware v1.0.3 or newer) does not answer for 1 s, the wheels stay locked until it answers again and a zero-velocity command arrives. Before, the robot kept driving without battery data and with a dead power button.
- ROSbot XL: works with Power Board firmware v1.2.0, which turns the motor supply on only after this firmware has started. A missing supply is reported 2 s after boot instead of at once.

## [2.7.0] - 2026-12-29

More cases that brake or lock the ROSbot XL wheels. The bridge did not change since 2.6.0.

### Changed

- ROSbot XL: the power button brakes the wheels at once and keeps them braked until power-off. Before, the robot could keep driving until the SBC had shut down.
- ROSbot XL: a battery below 5 % for 5 s brakes the wheels until it is charged above 7 % and a zero-velocity command arrives. Before, it was only reported.
- ROSbot XL: when the wheel drivers lose their supply while the MCU keeps running, the wheels stay locked until it returns and a zero-velocity command arrives. Before, a command still being sent could restart them.

## [2.6.0] - 2026-12-29

New firmware safety functions; reaction times and test evidence are in [docs/safety.md](docs/safety.md). Use it with the bridge from the same release.

### Added

- Task watchdog: a stuck `MotorControl` or `Link` task stops the PWM and resets the MCU (fault code 11). The hardware watchdog (IWDG) covers the case where the supervisor itself cannot run.
- Wheel monitor: a stall, a lost or reversed encoder, or an impossible encoder speed brakes every wheel until a zero-velocity command. The log names the wheel.
- ROSbot XL rev 1.2: 2.0 A or more on a motor for 3 s brakes every wheel the same way.
- Start-up checks: RAM test after power-on, image CRC (motors stay off on a mismatch) and brown-out reset level 3.
- The MCU reports the SHA-256 of its image in the boot banner and in the new `ROSBOT_FIRMWARE_ID` message, and keeps a history of the images it ran. The bridge compares it with `expected_firmware_sha256` and reports a mismatch in `diagnostics`. The image is now limited to 768 KB.
- ROSbot XL LED strip: when no frame arrives for 1 s while the robot moves, the firmware shows an orange moving animation instead of the idle one.
- `SECURITY.md`: how to report a security problem.

### Changed

- After a command timeout or an MCU restart the wheels stay braked until a zero-velocity command arrives. Before, a command still being sent when the link came back started the robot by itself. A tool that publishes straight to `_motors/cmd` must send zeros first.
- ROSbot XL is limited to 0.8 m/s in every direction by the firmware, also for raw `_motors/cmd` commands. Before, only the wheels were limited (23 rad/s, ~1.1 m/s forward).
- The motor command watchdog brakes after 300 ms without a command instead of 500 ms.
- ROSbot 3: a fully charged battery reads ~100 % instead of ~79 %. The low-battery thresholds stay where they were.

### Fixed

- Bridge: UDP datagrams from any host other than `peer_ip` are ignored, and so are MAVLink messages from another system ID (before, only `HEARTBEAT` and `TIMESYNC` checked it).

### Removed

- Bridge container image (`ghcr.io/husarion/rosbot-mavlink-bridge`), its Dockerfile/compose files and the `just bridge-*` recipes. Nothing consumed the image; the bridge ships with rosbot_ros (vcs pin) and through bloom.

## [2.5.0] - 2026-11-24

Also covers 2.3.0 (2026-10-26) and 2.4.0 (2026-11-09), which had no sections of their own.

Fixes from the 2026-10 static firmware audit. HW-tested 2026-10-26 on ROSbot 3 and ROSbot XL rev 1.2 (driving A/B vs 2.2.1, fault paths via test builds, UDP filter, shutdown).

### Added

- `diagnostics` (diagnostic_msgs, 1 Hz, in the robot namespace): MCU health from release firmware (CPU idle, stack and heap headroom, reset and fault cause, clock source, IMU/range/I2C/motor/link counters, power state). Status names carry the robot namespace. New `ROSBOT_DIAGNOSTICS` message; needs the matching bridge.
- ROSbot range sensors that stop answering are re-initialised (1 s to 16 s backoff) instead of staying dead until reboot.
- Faster power board polling (ROSbot XL): with PB firmware >= v1.0.3 the battery state is requested at the HwMonitor rate (10 Hz) instead of 1 Hz, and the battery publisher no longer gates at 1 s (it publishes whatever the HwMonitor queue delivers, so a slower PB still gives 1 Hz). Older PB firmware is polled as before.
- ROSbot XL `battery` carries the power board's charging status, battery presence and design capacity, and a new `battery/charger_type` topic tells USB-C from inductive charging (read from the power board flags, cmd 20, which every PB firmware answers). New `ROSBOT_POWER_SUPPLY` (11005) message; needs the matching bridge.
- ROSbot XL `battery.percentage` comes from the power board when its firmware is >= v1.0.5 (coulomb counter with full, empty and rest anchors, kept across power cycles), with the learnt full capacity in `battery.capacity`. Older PB firmware keeps the MCU estimate. `ROSBOT_POWER_SUPPLY` gains the `capacity_mah` extension field; older bridges ignore it.
- `_power_board_info` service (ROSbot XL): power board firmware and hardware version, new `ROSBOT_POWER_BOARD` (11021) message and `MAV_CMD_USER_3`. Needs the matching bridge; an older bridge simply does not expose the service.

### Changed

- Release tags and the firmware version drop the `-jazzy` suffix (`v2.5.0`, not `v2.5.0-jazzy`): the binary does not depend on the ROS distro. The bridge is built and released for Jazzy and Lyrical. Needs a `rosbot_utils` whose firmware-version test accepts a plain `vX.Y.Z`.
- Firmware is built with CMake on STM32Cube HAL, FreeRTOS and ETL instead of PlatformIO and the Arduino core. Release builds use `-O2`. Same MAVLink API; CPU idle went up (ROSbot 3 92.5 → 94.5 %, XL 91.8 → 95.0 %, checked over SWD).
- One firmware build: the `debug` preset and the `rosbot_release` / `rosbot_xl_release` target names are gone (`just build rosbot`, `just build rosbot_xl`). The image keeps gdb symbols.
- The MCU runs from the board crystal (8 MHz ROSbot, 24 MHz XL) instead of the internal RC oscillator, with fallback to the RC and Clock Security System. Removes the clock drift that made the bridge re-seed TIMESYNC.
- ROSbot 2/3 `/buttons`: bit 0 is now button 1 and bit 1 button 2, as labelled on the robot (they were swapped).
- ROSbot XL battery percentage comes from a load-compensated estimator (coulomb counting corrected by open-circuit voltage) instead of a linear voltage map, so it no longer jumps with load. ROSbot 3 has no current measurement, so it uses the same rest-voltage curve through a low-pass filter; load sag still biases it low while driving. ROSbot XL uses an OCV curve measured on its pack (HCP18650ZC-3S3P, 2026-11-19); the generic Li-ion curve read ~10 % at a real 50 %. ROSbot 3 uses an OCV curve measured on its own pack (3S1P 18650, 2026-11-23, `docs/rosbot3-battery-ocv.md`); at 10.9 V it reads ~37 % instead of 6 %. The low-battery indicator now trips at a true 20 %.

### Fixed

- ROSbot `ranges`: a sensor with no reading (lost or timed out) is published as NaN instead of −inf, which REP-117 reserves for an object closer than the minimum range. Needs the matching bridge; firmware and bridge each stay compatible with the older other half.
- ROSbot range sensors whose re-initialisation fails are retried with backoff instead of staying dead until reboot.
- I2C faults (bus lock, NACK storm, stale DMA callback) are recovered without resetting the MCU; IMU reads wait up to 25 ms for BNO055 clock stretching.
- Boot IMU calibration starts from scratch instead of loading the saved offsets first.
- ROSbot 3 `battery.design_capacity` is 3.5 Ah (3S1P, 3500 mAh cells) instead of the ROSbot XL value 7.8 Ah.
- `battery.current` was NaN whenever the battery discharged: negative values were sent as "not measured". It is now signed (negative while discharging).
- ROSbot XL: a frame from a power board with no battery is no longer dropped as a bad voltage reading, so `battery.present` goes false instead of the topic going stale.
- `battery.cell_voltage` reports NaN per cell instead of an even split of the pack voltage presented as measured.
- NaN/Inf wheel setpoints are rejected (watchdog not fed); PID and PWM guard against non-finite values.
- ROSbot XL fan runs at 100 % when the NTC reads open or shorted, instead of switching off.
- One race-free monotonic clock (`lib/time_base/`) behind all MAVLink timestamps and TIMESYNC; the old per-file accumulators could double-count under preemption.
- PowerBoard's occasional ~3.39 V frame is dropped before it reaches the battery data (status LED, critical-battery check, back-EMF model).
- ROSbot XL shutdown request to the SBC goes through lwIP's own task, as valid HTTP; `EthernetClient` called lwIP unprotected.
- Boot banner is sent on every new MAVLink connection, so a restarted bridge sees it.
- PID `dt` from `micros()` (was quantised to 1 ms at a 5 ms period).
- Wheel position is rebuilt from an int64 tick count; float accumulation lost ticks once the position grew.
- Fatal errors (assert, stack overflow, malloc failure, HardFault/BusFault/UsageFault) reset the MCU instead of spinning with the motor PWM still running; the next connection reports "MCU reset after a firmware fault".
- Encoder init enables GPIO clocks for every port and asserts on bad timers in release too; LED strip validates its size before storing it; a serial TX frame that does not fit is dropped whole, never split.
- Release builds compiled parts of the tree as C++14 (`build_unflags` override dropped the base `-std=gnu++14` unflag).
- Debug-serial output from several tasks no longer interleaves (shared mutex; the link task never waits on it).
- Bridge: after an MCU reboot the time offset is re-seeded instead of taking ~5 min to converge.
- Status LED SOS is real Morse (three short, three long, three short) and shows at least two full cycles per fault; the old toggle list lost its phase and did not read as SOS.

### Added
- Motor driver nFAULT latch (ROSbot 3): brake and reset the controllers while asserted, SOS on the status LED.
- `MAV_STATE_CRITICAL` in HEARTBEAT and a STATUSTEXT per transition for a driver fault or critical battery (signal only).
- Bridge: two-way TIMESYNC with an RTT outlier filter; MCU-initiated TIMESYNC remains as a fallback.
- Host unit tests (`pio test -e native`, `just test`) for PID, `time_base`, encoder counter delta and NTC conversion, run in CI.

### Changed
- ROSbot XL accepts MAVLink over UDP only from `SBC_IP`.
- ROSbot XL has no motor driver groups: PE1 is the hub reset, PC13 the rev 1.1 fan, PC14/PE0 unconnected.
- ROSbot XL `MotorControl` stack 576 B → 1 KB; `LedStrip` task priority 4 → 2.
- The Arduino core fork is pinned to a commit and its 512 B serial RX ring is asserted at build time.
- Removed the no-op `AWAIT_TIMESYNC` link state and `TODO.md`.
- MAVLink RX is drained in 64-byte blocks; the XL UDP write suspends the scheduler instead of masking IRQs.
- Builds use `-Wdouble-promotion -Wshadow`; shared STM32 settings moved from `[env]` to `[stm32]` in `platformio.ini`.
- Documented that release builds are effectively `-Os` (the platform appends it after `-O2`).

## [2.2.1-jazzy] - 2026-09-25

### Fixed
- IMU calibration status is kept once the chip is fully calibrated.

## [2.2.0-jazzy] - 2026-09-23

### Removed
- micro-ROS support; MAVLink + `rosbot_mavlink_bridge` is the only upstream link.

### Fixed
- Dropped IMU samples on ROSbot 3 (publisher gate moved only on a real publish), I2C at a true 400 kHz, non-blocking PowerBoard reads.

## [2.1.0-jazzy] - 2026-09-23

### Added
- Runtime IMU calibration over MAVLink (`ROSBOT_IMU_CALIBRATION`, `MAV_CMD_USER_2` start/stop/save), offsets persisted in flash.
- ROSbot 3 boot-time IMU calibration log relayed over the SBC link.

## [2.0.4-jazzy] - 2026-09-01

### Changed
- Flash size capped at sector 10 so a reflash cannot corrupt the persistent config in sector 11.
- `SHUTDOWN_WAIT_MS` 5 s → 10 s.
- Bridge lint/CI fixes; LAN9303 register access and VLAN trade-off documented.

## [2.0.3-jazzy] - 2026-08-26

### Added
- Boot-time BNO055 calibration (button hold), with the I2C DMA/IRQ conflict fixed.

## [2.0.2-jazzy] - 2026-06-19

### Fixed
- ROSbot 3 drives PC8 to select BNO055 address 0x29.
- Bridge launch forwards `serial_port` / `serial_baudrate`.

## [2.0.1-jazzy] - 2026-06-01

### Changed
- Bridge promotes the link on the first HEARTBEAT instead of the boot banner.
- Board definition renamed to the repo-local `rosbot_stm32f407`; bridge prepared for a bloom release.

## [2.0.0-jazzy] - 2026-05-25

### Added
- **Runtime micro-ROS / MAVLink switch** — single `rosbot_release` / `rosbot_xl_release` binary now contains both stacks. Host driver picks the upstream-link backend at boot via a new `BACKEND:microros|mavlink` line in the pre-comm handshake; no firmware reflash needed when switching transports. Legacy hosts that only emit `NS:` still work, paying a one-time ~2.5 s timeout.
- **Persistent backend + namespace** in STM32 flash (sector 11, emulated EEPROM). On boot the values seed the handshake fallbacks; after the handshake the manager writes them back only when they actually changed. An MCU reset without a host present therefore reuses the last-known-good config instead of compile-time defaults. Fresh flash reads as `MAVLINK` + empty namespace.
- Release pipeline opens an auto-PR against `husarion/rosbot_ros` (`jazzy-mavlink-v2`) after every dispatched release — bumps the firmware pin in `rosbot_hardware.repos`, swaps bundled `.bin` artefacts, updates `flash_firmware` bundled paths, and bumps the expected-firmware tag in mavlink launch files. Labelled `auto-firmware-bump` for the companion auto-merge workflow.

### Changed (breaking)
- **One binary per platform** — `rosbot[_xl]_mavlink*` PlatformIO envs are gone. Operators flashing this release no longer cycle the firmware when switching transports.
- **Release artefacts drop from four files to two**: `rosbot-${TAG}.bin` and `rosbot_xl-${TAG}.bin`. The `rosbot_mavlink-${VERSION}.bin` / `rosbot_xl_mavlink-${VERSION}.bin` artefacts are no longer produced. External consumers pinning those names must switch to the unified names; the `-${distro}` suffix on `TAG_NAME` stays because micro-ROS arduino is still jazzy-pinned.
- **`lib/mavlink/publishers/*` classes gained a `Mavlink` prefix** (`BatteryPublisher` → `MavlinkBatteryPublisher`, etc.) to clear an ODR collision with same-named classes in `lib/ros/ros/publishers/*` once both libs link into one image.

### Changed
- Release flow rewritten around `workflow_dispatch` (Actions UI) with a `bump_type` choice input (major/minor/patch) — no more local `just release` + tag push. New `bump-tag` job finds the latest `v*-jazzy` tag, computes the next version, rewrites `FW_VERSION` in `platformio.ini`, commits, pushes, tags, then hands off to the existing build/release steps. GitHub Release notes switch to `generate_release_notes: true` (auto-built from PR history) with the SHA-256 block appended. CHANGELOG.md stays a manually-maintained historical record.

### Removed
- `just release` recipe + `.release/apply-release.py` helper — the same job (version bump + commit + tag + push) now runs in CI on dispatch; no Claude/jq/pio dependency on the host.

### Flash budget

STM32F407ZGT6 (1024 KB Flash, 128 KB SRAM):

| variant | Flash | RAM | head |
|---|---:|---:|---:|
| `rosbot_release` | 200 568 B (19.1 %) | 54 164 B (41.3 %) | ~80 % |
| `rosbot_xl_release` | 237 696 B (22.7 %) | 96 376 B (73.5 %) | ~77 % |

Merge cost vs. the previous micro-ROS-only baseline: ~12 KB Flash, ~2 KB RAM per variant.

### Internal
- `src/<variant>/main_mavlink.cpp` deleted; `src/<variant>/ros_mavlink.cpp` renamed to `mavlink_entities.cpp`.
- `src/<variant>/rtos.cpp` uses `RoboticsLink* g_link = nullptr` assigned in `main.cpp::setup()` after the handshake, replacing the `#ifdef USE_MAVLINK` dispatch.
- `lib/ros/ros/transport/serial_transport.cpp` defines weak `mavlink_serial_dma{2_stream7,1_stream4}_isr` hooks; `lib/mavlink/transport/mavlink_serial_transport.cpp` provides the strong overrides. The canonical `DMA{2_Stream7,1_Stream4}_IRQHandler` symbols live in lib/ros now and dispatch to both branches.
- `include/<variant>/config.hpp` no longer pulls `lib/ros/ros/publishers/*` (its `BatteryStamped` et al. would clash with `lib/mavlink/mavlink_types.hpp`'s identically-named structs). Publisher configs moved alongside the publishers in `ros.cpp`.

### Migration / setup notes
- Required repo secrets in `rosbot-firmware`: `HUSARION_BOT_APP_ID`, `HUSARION_BOT_PRIVATE_KEY` (PEM private key). GitHub App must be installed on `husarion/rosbot_ros` with `contents:write` + `pull-requests:write`. App tokens are short-lived (1 h), owner-controlled, no annual rotation.
- `rosbot_ros` needs *Allow auto-merge* ON + branch protection on `jazzy-mavlink-v2` with at least one required status check for the auto-merge path to engage.

## [0.1.1-jazzy-mavlink] - 2026-05-18

### Added
- Release pipeline now publishes `rosbot_mavlink_bridge` container images to GHCR alongside the firmware artifacts.

### Fixed
- Release workflow no longer aborts under `set -u` while assembling the `rosbot_mavlink_bridge` tarball, so the bridge artifact is produced reliably.

## [0.1.0-jazzy-mavlink] - 2026-05-18

### Added
- MAVLink firmware as a second transport alongside the micro-ROS firmware; both rosbot and rosbot_xl can be flashed with either flavour. Pairs with the new `rosbot_mavlink_bridge` on the SBC side.
- `just` recipes plus `scripts/flash.sh` wrapper for the SBC-side build + flash workflow; flash picks the right model and port based on the PlatformIO env and points at the freshly-built `firmware.bin`.
- `just release` recipe with tag-driven release workflow — bumps the version, updates the changelog, commits, tags and pushes; auto-bootstraps the dev venv (PlatformIO included) on a clean host.

### Changed
- `ROS_API.md` rewritten to be transport-neutral, so the same topic/service contract covers both the micro-ROS firmware and the MAVLink firmware + `rosbot_mavlink_bridge` pair.
