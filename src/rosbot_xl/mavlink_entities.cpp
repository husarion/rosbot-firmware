// Copyright 2026 Husarion S.A.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <cmath>
#include <cstring>

#include "commands/firmware_check_command.hpp"
#include "commands/imu_calibration_command.hpp"
#include "commands/mcu_id_command.hpp"
#include "commands/power_board_info_command.hpp"
#include "ethernet.hpp"
#include "firmware_id.hpp"
#include "mavlink_node.hpp"
#include "publishers/battery_publisher.hpp"
#include "publishers/buttons_publisher.hpp"
#include "publishers/diagnostics_publisher.hpp"
#include "publishers/firmware_id_publisher.hpp"
#include "publishers/imu_calibration_publisher.hpp"
#include "publishers/imu_publisher.hpp"
#include "publishers/joint_state_publisher.hpp"
#include "rosbot_xl/config.hpp"
#include "subscribers/led_strip_subscriber.hpp"
#include "subscribers/led_subscriber.hpp"
#include "subscribers/wheel_cmd_subscriber.hpp"
#include "transport/mavlink_udp_transport.hpp"

// MAVROS-default UDP port layout: MCU bound on 14555, peer on 14550.
static MavlinkUdpConfig udp_cfg = {
    .peer_ip = SBC_IP,
    .peer_port = 14550,
    .local_port = 14555,
};
static MavlinkUdpTransport udp_transport(udp_cfg);

// Publishers (telemetry: MCU → bridge)
static MavlinkBatteryPublisher battery_pub(
    {.queue = battery_queue,
     .num_cells = BATTERY_SERIES_CELLS,
     .period_ms = 0,
     .power_supply_design_capacity_mah =
         static_cast<uint16_t>(lroundf(BATTERY_DESIGN_CAPACITY * 1000.0f))});
// IMU and joint state: period_ms = 0, the producing task sets the
// rate. A gate equal to the task period dropped samples: with a 5 ms link
// loop, ~18% of IMU samples were overwritten in their depth-1 queue before
// the gate reopened (HW-measured 82 Hz on ROSbot 3).
static MavlinkImuPublisher imu_pub({.queue = imu_queue, .period_ms = 0});
// 5 Hz: enough for a progress bar, cheap on the link.
static MavlinkImuCalibrationPublisher imu_calibration_pub({.period_ms = 200});
static MavlinkJointStatePublisher joint_state_pub({.queue = joint_state_queue,
                                                   .period_ms = 0});
static MavlinkButtonsPublisher buttons_pub({.pins = buttons_pins,
                                            .period_ms = 50});

extern PowerBoard power_board;

static uint16_t sat16(uint32_t v) {
  return v > UINT16_MAX ? UINT16_MAX : static_cast<uint16_t>(v);
}

// IMU and EEPROM share I2C2, reported as the IMU bus.
static void fillDiagnostics(mavlink_rosbot_diagnostics_t& d) {
  d.imu_errors = g_imu->readErrors();
  d.imu_ok = g_imu->healthy() ? 1 : 0;
  d.i2c_recoveries[0] = sat16(i2c.recoveries());
  d.motor_faults = sat16(g_motors.faultEvents());
  d.flags = ROSBOT_DIAG_HAS_POWER_BOARD | ROSBOT_DIAG_HAS_ETHERNET;
  if (g_battery->lowLatched()) d.flags |= ROSBOT_DIAG_BATTERY_LOW;
  if (g_battery->criticalLatched()) d.flags |= ROSBOT_DIAG_BATTERY_CRITICAL;
  if (g_motors.hasFault()) d.flags |= ROSBOT_DIAG_MOTOR_FAULT;
  if (power_board.answering(time_boot_ms())) {
    d.flags |= ROSBOT_DIAG_POWER_BOARD_OK;
  }
  if (ethernet::linkUp()) d.flags |= ROSBOT_DIAG_ETHERNET_UP;
}

static MavlinkDiagnosticsPublisher diagnostics_pub({.fill = fillDiagnostics,
                                                    .period_ms = 1000});

// Runs in the link task, the only one that writes the identity history.
static void fillFirmwareId(mavlink_rosbot_firmware_id_t& out) {
  if (power_board.hasFirmwareSha256()) {
    firmware_id::setPowerBoardSha256(power_board.firmwareSha256());
    std::memcpy(out.power_board_sha256, power_board.firmwareSha256(),
                sizeof(out.power_board_sha256));
  }
  firmware_id::update();
  std::memcpy(out.sha256, firmware_id::imageSha256(), sizeof(out.sha256));
  firmware_id::session(out.session);
}

static MavlinkFirmwareIdPublisher firmware_id_pub(fillFirmwareId, 5000);

static MavlinkPublisherInterface* s_publishers[] = {
    &battery_pub, &imu_pub,         &imu_calibration_pub, &joint_state_pub,
    &buttons_pub, &diagnostics_pub, &firmware_id_pub};

// Subscribers (commands: bridge → MCU)
static const PanelLedConfig s_panel_leds[] = {
    {.pin = GRN_LED, .bit_mask = 0x01},
};
static WheelCmdSubscriber wheel_cmd_sub(g_motors);
static PanelLedSubscriber leds_sub(s_panel_leds);
static LedStripSubscriber led_strip_sub(led_strip_queue);
static McuIdCommand mcu_id_cmd;

static PowerBoardVersions readPowerBoardVersions() {
  PowerBoardVersions v;
  const PowerBoard::BoardInfo& info = power_board.boardInfo();
  v.valid = info.isValid();
  if (!v.valid) return v;
  sanitizeVersionText(info.firmware_version, sizeof(info.firmware_version),
                      v.firmware_version, sizeof(v.firmware_version));
  sanitizeVersionText(info.board_version, sizeof(info.board_version),
                      v.board_version, sizeof(v.board_version));
  return v;
}
static PowerBoardInfoCommand power_board_info_cmd(readPowerBoardVersions);
static ImuCalibrationCommand imu_calibration_cmd;
static FirmwareCheckCommand firmware_check_cmd([] {
  firmware_id::flagPowerBoard();
  firmware_id::update();
});

static MavlinkSubscriberInterface* s_subscribers[] = {
    &wheel_cmd_sub,       &leds_sub,
    &led_strip_sub,       &mcu_id_cmd,
    &imu_calibration_cmd, &power_board_info_cmd,
    &firmware_check_cmd};

static MavlinkNodeConfig mavlink_cfg = {
    .sysid = 1,
    .compid = MAV_COMP_ID_AUTOPILOT1,
    .mav_type = MAV_TYPE_GROUND_ROVER,
    .autopilot = MAV_AUTOPILOT_GENERIC,
    .boot_banner = "rosbot_xl " FW_VERSION " mavlink",
    .heartbeat_period_ms = 1000,
    .timesync_period_ms = 2000,
    .peer_timeout_ms = 3000,
    .publishers = s_publishers,
    .pub_count = sizeof(s_publishers) / sizeof(s_publishers[0]),
    .subscribers = s_subscribers,
    .sub_count = sizeof(s_subscribers) / sizeof(s_subscribers[0]),
};

MavlinkNode g_mavlink_node(udp_transport, mavlink_cfg);
