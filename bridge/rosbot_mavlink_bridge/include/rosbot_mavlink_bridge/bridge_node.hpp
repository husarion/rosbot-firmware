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

#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <regex>
#include <string>
#include <thread>
#include <vector>

#include "mavlink.h"  // NOLINT(build/include_subdir) -- mavgen's flat vendored layout
#include "rclcpp/rclcpp.hpp"
#include "rosbot_mavlink_bridge/boot_text.hpp"
#include "rosbot_mavlink_bridge/diagnostics_mapper.hpp"
#include "rosbot_mavlink_bridge/emc_settings.hpp"
#include "rosbot_mavlink_bridge/firmware_id_check.hpp"
#include "rosbot_mavlink_bridge/timesync_estimator.hpp"
#include "rosbot_mavlink_bridge/transport/transport_interface.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sensor_msgs/msg/range.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "std_msgs/msg/u_int8_multi_array.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace rosbot_mavlink_bridge
{

class BridgeNode : public rclcpp::Node {
public:
  BridgeNode(
    const rclcpp::NodeOptions & node_options,
    std::unique_ptr<Transport> transport);
  ~BridgeNode() override;

private:
  void rxLoop();
  void onBootText(std::uint8_t byte);
  void heartbeatTimer();
  void timesyncTimer();
  void onMavlinkMessage(const mavlink_message_t & msg);

  void sendMavlink(mavlink_message_t & msg);
  rclcpp::Time mcuTimeToRos(std::uint64_t time_boot_us) const;
  std::int64_t nowUnixNs() const;

  // MAVLink → ROS handlers
  void onHeartbeat(const mavlink_message_t & msg);
  void onTimesync(const mavlink_message_t & msg);
  void onStatustext(const mavlink_message_t & msg);
  void onBatteryStatus(const mavlink_message_t & msg);
  void onRosbotPowerSupply(const mavlink_message_t & msg);
  void onRosbotImu(const mavlink_message_t & msg);
  void onRosbotJointState(const mavlink_message_t & msg);
  void onRosbotButtons(const mavlink_message_t & msg);
  void onDistanceSensor(const mavlink_message_t & msg);
  void onRosbotMcuId(const mavlink_message_t & msg);
  void onRosbotPowerBoard(const mavlink_message_t & msg);
  void onRosbotDiagnostics(const mavlink_message_t & msg);
  void onFirmwareId(const mavlink_message_t & msg);
  void onRosbotImuCalibration(const mavlink_message_t & msg);
  void onCommandAck(const mavlink_message_t & msg);

  // ROS → MAVLink callbacks
  void wheelCmdCb(const std_msgs::msg::Float32MultiArray::SharedPtr msg);
  void ledsCb(const std_msgs::msg::UInt8::SharedPtr msg);
  void ledStripCb(const sensor_msgs::msg::Image::SharedPtr msg);
  void mcuIdServiceCb(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res);
  void powerBoardServiceCb(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res);
  void saveImuCalibrationCb(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res);
  void declareEmcSettings();
  rcl_interfaces::msg::SetParametersResult onSetParameters(
    const std::vector<rclcpp::Parameter> & parameters);
  void calibrationSessionCb(
    std::uint8_t action,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res);
  // Sends MAV_CMD_USER_2(action), retrying until ACKed; returns the
  // MAV_RESULT, or -1 with no ACK. Call with calib_mutex_ held via `lk`.
  int sendCalibrationCommand(
    std::uint8_t action, std::unique_lock<std::mutex> & lk);

  std::unique_ptr<Transport> transport_;
  std::thread rx_thread_;
  std::atomic<bool> rx_running_{false};
  std::mutex tx_mutex_;

  // Bridge identifies as 255/USER1 — outside the autopilot range so it
  // never impersonates the MCU peer (1/AUTOPILOT1).
  std::uint8_t bridge_sysid_ = 255;
  std::uint8_t bridge_compid_ = MAV_COMP_ID_USER1;
  std::uint8_t mcu_sysid_ = 1;
  std::uint8_t mcu_compid_ = MAV_COMP_ID_AUTOPILOT1;

  // offset = bridge_unix_ns - mcu_boot_ns; applied to telemetry stamps.
  // The estimator is rxLoop-only; the atomics publish its result.
  std::atomic<std::int64_t> time_offset_ns_{0};
  std::atomic<bool> time_synced_{false};
  TimesyncEstimator timesync_{0.05};
  // ts1 of the last bridge-initiated TIMESYNC; a reply must echo it.
  std::atomic<std::int64_t> timesync_request_ns_{0};
  std::atomic<std::size_t> timesync_two_way_samples_{0};
  std::atomic<std::size_t> timesync_requests_{0};

  // A recent HEARTBEAT is the sole gate for publishing telemetry. The boot
  // banner is informational — banner_seen_ only latches the one-shot
  // "banner matched" log; the firmware variant is already verified by
  // pre_communication before this node starts.
  std::atomic<bool> peer_alive_{false};
  std::atomic<bool> banner_seen_{false};
  BootTextCollector boot_text_;  // rxLoop thread only
  std::atomic<std::int64_t> last_peer_heartbeat_ns_{0};
  std::chrono::milliseconds peer_timeout_{3000};
  std::regex banner_regex_;
  std::string banner_regex_str_;

  // Only one in-flight COMMAND_LONG/ROSBOT_MCU_ID exchange is supported;
  // concurrent service calls queue on the rclcpp executor.
  std::mutex mcu_id_mutex_;
  std::condition_variable mcu_id_cv_;
  std::string mcu_id_value_;
  bool mcu_id_pending_ = false;
  bool mcu_id_received_ = false;

  // Same single-exchange scheme for COMMAND_LONG(MAV_CMD_USER_3) /
  // ROSBOT_POWER_BOARD.
  std::mutex power_board_mutex_;
  std::condition_variable power_board_cv_;
  mavlink_rosbot_power_board_t power_board_last_{};
  bool power_board_received_ = false;

  // Save-calibration exchange: the ACK says whether the MCU took the
  // request, the next ROSBOT_IMU_CALIBRATION with a new save_seq carries the
  // outcome. -1 = no ACK yet.
  std::mutex calib_mutex_;
  std::condition_variable calib_cv_;
  bool calib_seen_ = false;
  mavlink_rosbot_imu_calibration_t calib_last_{};
  int calib_ack_result_ = -1;

  std::unique_ptr<EmcSettings> emc_;  // ROSbot XL only
  std::uint32_t last_uptime_ms_ = 0;  // RX thread only
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr emc_param_cb_;
  rclcpp::TimerBase::SharedPtr emc_timer_;

  rclcpp::TimerBase::SharedPtr heartbeat_timer_;
  rclcpp::TimerBase::SharedPtr timesync_timer_;
  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_;
  std::unique_ptr<DiagnosticsMapper> diagnostics_mapper_;
  std::string diagnostics_hardware_id_;
  // Touched by the RX thread only.
  std::unique_ptr<FirmwareIdCheck> firmware_id_;
  bool firmware_id_seen_ = false;
  rclcpp::Clock steady_clock_{RCL_STEADY_TIME};
  rclcpp::Time firmware_id_last_{0, 0, RCL_STEADY_TIME};
  bool power_board_flag_sent_ = false;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr charger_type_pub_;
  // Both handlers run on the RX thread. The MCU sends ROSBOT_POWER_SUPPLY
  // right after BATTERY_STATUS, so /battery carries the previous one.
  mavlink_rosbot_power_supply_t power_supply_last_{};
  bool power_supply_received_ = false;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr buttons_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr range_pub_;
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr
    wheel_cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr leds_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr led_strip_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr mcu_id_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr power_board_service_;
  rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr calib_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_calib_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_calib_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_calib_service_;

  // rosbot vs rosbot_xl deltas — keeps one executable for both variants.
  bool enable_ranges_ = false;
  bool enable_led_strip_ = false;

  bool publish_link_state_ = false;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr link_state_pub_;

  // Wheel order FL/FR/RL/RR matches the dialect; range id → frame_id map.
  std::array<std::string, 4> joint_names_{"fl_wheel_joint", "fr_wheel_joint",
    "rl_wheel_joint", "rr_wheel_joint"};
  std::array<std::string, 4> range_frames_{"fl_range", "fr_range", "rl_range",
    "rr_range"};
};

}  // namespace rosbot_mavlink_bridge
