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

#include "rosbot_mavlink_bridge/bridge_node.hpp"

#include <chrono>
#include <cmath>
#include <cstring>

#include "rclcpp/qos.hpp"
#include "rosbot_mavlink_bridge/range_value.hpp"

namespace rosbot_mavlink_bridge
{

namespace
{
constexpr std::uint8_t kChannel = MAVLINK_COMM_0;
constexpr std::size_t kMaxFrame = MAVLINK_MAX_PACKET_LEN;
// Fast requests until the offset has a few two-way samples (or a firmware
// that never answers has had a fair chance), then 1 Hz.
constexpr std::chrono::milliseconds kTimesyncFastPeriod{200};
constexpr std::chrono::seconds kTimesyncPeriod{1};
constexpr std::chrono::milliseconds kEmcPollPeriod{100};
constexpr std::size_t kTimesyncFastSamples = 5;
constexpr std::size_t kTimesyncFastRequests = 25;

rclcpp::QoS bestEffortDepth1()
{
  return rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
}
}  // namespace

BridgeNode::BridgeNode(
  const rclcpp::NodeOptions & node_options,
  std::unique_ptr<Transport> transport)
: rclcpp::Node("rosbot_mcu", node_options),
  transport_(std::move(transport))
{
  // ── Parameters ─────────────────────────────────────────
  enable_ranges_ = this->declare_parameter<bool>("enable_ranges", false);
  enable_led_strip_ = this->declare_parameter<bool>("enable_led_strip", false);
  publish_link_state_ =
    this->declare_parameter<bool>("publish_link_state", false);
  double timesync_alpha =
    this->declare_parameter<double>("timesync_alpha", 0.05);
  if (!(timesync_alpha > 0.0 && timesync_alpha <= 1.0)) {
    RCLCPP_WARN(this->get_logger(),
                "timesync_alpha=%f outside (0, 1], using 0.05.", timesync_alpha);
    timesync_alpha = 0.05;
  }
  timesync_ = TimesyncEstimator(timesync_alpha);
  // Informational only: the firmware variant is already verified by
  // pre_communication (FW: + BACKEND: handshake) on the same link before
  // this node starts. A matching banner is logged once if it arrives, but
  // its absence never blocks telemetry — see onHeartbeat/onStatustext.
  banner_regex_str_ = this->declare_parameter<std::string>(
      "expected_banner_regex", "rosbot(?:_xl)? .* mavlink");
  banner_regex_ = std::regex(banner_regex_str_);
  // Official image hashes, from the driver (rosbot_utils); empty skips the check.
  firmware_id_ = std::make_unique<FirmwareIdCheck>(
    this->declare_parameter<std::string>("expected_firmware_sha256", ""),
    this->declare_parameter<std::vector<std::string>>(
      "official_power_board_sha256", std::vector<std::string>{}));

  // The strip is what tells the ROSbot XL configuration from ROSbot 3.
  if (enable_led_strip_) {declareEmcSettings();}

  if (!transport_->open()) {
    RCLCPP_FATAL(this->get_logger(),
                 "Failed to open MAVLink transport — aborting bridge node.");
    throw std::runtime_error("transport open failed");
  }
  RCLCPP_INFO(this->get_logger(),
              "MAVLink transport open. Waiting for MCU HEARTBEAT.");

  // Topics + QoS: see ROS_API.md.
  battery_pub_ = this->create_publisher<sensor_msgs::msg::BatteryState>(
      "battery", bestEffortDepth1());
  // Relative, like rosbot_ros, which remaps /diagnostics to diagnostics.
  diagnostics_pub_ = this->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "diagnostics", 10);
  const std::string ns = this->get_namespace();
  diagnostics_hardware_id_ = ns == "/" ? std::string("rosbot_mcu") : "rosbot_mcu " + ns;
  diagnostics_mapper_ = std::make_unique<DiagnosticsMapper>(diagnostics_hardware_id_);
  charger_type_pub_ = this->create_publisher<std_msgs::msg::UInt8>(
      "battery/charger_type", bestEffortDepth1());
  imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("_imu/data",
                                                           bestEffortDepth1());
  joint_state_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
      "_motors/feedback", bestEffortDepth1());
  buttons_pub_ = this->create_publisher<std_msgs::msg::UInt8>(
      "buttons", bestEffortDepth1());
  if (enable_ranges_) {
    range_pub_ = this->create_publisher<sensor_msgs::msg::Range>(
        "ranges", bestEffortDepth1());
  }
  if (publish_link_state_) {
    link_state_pub_ = this->create_publisher<std_msgs::msg::UInt8>(
        "mcu_link_state", bestEffortDepth1());
  }

  wheel_cmd_sub_ = this->create_subscription<std_msgs::msg::Float32MultiArray>(
      "_motors/cmd", bestEffortDepth1(),
    [this](std_msgs::msg::Float32MultiArray::SharedPtr m) {wheelCmdCb(m);});
  leds_sub_ = this->create_subscription<std_msgs::msg::UInt8>(
      "leds", bestEffortDepth1(),
    [this](std_msgs::msg::UInt8::SharedPtr m) {ledsCb(m);});
  if (enable_led_strip_) {
    led_strip_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
        "led_strip", bestEffortDepth1(),
      [this](sensor_msgs::msg::Image::SharedPtr m) {ledStripCb(m);});
  }
  mcu_id_service_ = this->create_service<std_srvs::srv::Trigger>(
      "_mcu_id",
    [this](const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
      mcuIdServiceCb(req, res);
      });
  power_board_service_ = this->create_service<std_srvs::srv::Trigger>(
      "_power_board_info",
    [this](const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
      powerBoardServiceCb(req, res);
      });
  calib_pub_ = this->create_publisher<std_msgs::msg::UInt8MultiArray>(
      "_imu/calibration", bestEffortDepth1());
  save_calib_service_ = this->create_service<std_srvs::srv::Trigger>(
      "_imu/save_calibration",
    [this](const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
      saveImuCalibrationCb(req, res);
      });
  // Action codes mirror imu_calibration::Action in the firmware.
  start_calib_service_ = this->create_service<std_srvs::srv::Trigger>(
      "_imu/start_calibration",
    [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
      calibrationSessionCb(1, res);
      });
  stop_calib_service_ = this->create_service<std_srvs::srv::Trigger>(
      "_imu/stop_calibration",
    [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
      calibrationSessionCb(0, res);
      });

  heartbeat_timer_ = this->create_wall_timer(std::chrono::seconds(1),
      [this]() {heartbeatTimer();});
  timesync_timer_ = this->create_wall_timer(kTimesyncFastPeriod,
      [this]() {timesyncTimer();});

  if (emc_) {
    emc_timer_ = this->create_wall_timer(kEmcPollPeriod,
        [this]() {if (peer_alive_.load()) {emc_->poll();}});
  }

  rx_running_.store(true);
  rx_thread_ = std::thread(&BridgeNode::rxLoop, this);
}

BridgeNode::~BridgeNode()
{
  rx_running_.store(false);
  if (rx_thread_.joinable()) {rx_thread_.join();}
  if (transport_) {transport_->close();}
}

std::int64_t BridgeNode::nowUnixNs() const {return this->now().nanoseconds();}

rclcpp::Time BridgeNode::mcuTimeToRos(std::uint64_t time_boot_us) const
{
  if (!time_synced_.load()) {
    // Stamps fall back to bridge wall clock until TIMESYNC converges (~1 s).
    return this->now();
  }
  std::int64_t mcu_boot_ns = static_cast<std::int64_t>(time_boot_us) * 1000LL;
  std::int64_t unix_ns = mcu_boot_ns + time_offset_ns_.load();
  return rclcpp::Time(unix_ns);
}

void BridgeNode::sendMavlink(mavlink_message_t & msg)
{
  std::uint8_t buf[kMaxFrame];
  std::uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
  std::lock_guard<std::mutex> lk(tx_mutex_);
  transport_->write(buf, len);
}

void BridgeNode::heartbeatTimer()
{
  mavlink_message_t m;
  mavlink_msg_heartbeat_pack(bridge_sysid_, bridge_compid_, &m,
                             MAV_TYPE_ONBOARD_CONTROLLER, MAV_AUTOPILOT_INVALID,
                             0, 0, MAV_STATE_ACTIVE);
  sendMavlink(m);

  if (publish_link_state_ && link_state_pub_) {
    std_msgs::msg::UInt8 msg;
    // bit0: peer alive, bit1: banner seen, bit2: time synced.
    msg.data = (peer_alive_.load() ? 0x1 : 0x0) |
      (banner_seen_.load() ? 0x2 : 0x0) |
      (time_synced_.load() ? 0x4 : 0x0);
    link_state_pub_->publish(msg);
  }

  const auto now_ns = nowUnixNs();
  const auto last = last_peer_heartbeat_ns_.load();
  if (peer_alive_.load() && last != 0 &&
    (now_ns - last) > std::chrono::nanoseconds(peer_timeout_).count())
  {
    peer_alive_.store(false);
    RCLCPP_WARN(this->get_logger(),
                "MCU HEARTBEAT timeout (%ld ms) — declaring DISCONNECTED.",
                peer_timeout_.count());
  }
}

void BridgeNode::timesyncTimer()
{
  if (!peer_alive_.load()) {return;}
  const std::int64_t now_ns = nowUnixNs();
  const bool fast = timesync_two_way_samples_.load() < kTimesyncFastSamples &&
    timesync_requests_.load() < kTimesyncFastRequests;
  if (!fast &&
    now_ns - timesync_request_ns_.load() <
    std::chrono::nanoseconds(kTimesyncPeriod).count())
  {
    return;
  }
  timesync_request_ns_.store(now_ns);
  timesync_requests_.fetch_add(1);
  mavlink_message_t m;
  mavlink_msg_timesync_pack(bridge_sysid_, bridge_compid_, &m, /*tc1=*/0,
                            /*ts1=*/now_ns);
  sendMavlink(m);
}

void BridgeNode::rxLoop()
{
  // Reads a full datagram (or whatever serial has) so UDP doesn't drop the
  // tail of a frame between read() calls; the parser is byte-by-byte.
  std::uint8_t buf[kMaxFrame];
  mavlink_message_t msg;
  mavlink_status_t status;
  std::memset(&status, 0, sizeof(status));

  while (rx_running_.load()) {
    // 50 ms timeout keeps the thread responsive to shutdown while idle.
    const std::size_t n = transport_->read(buf, sizeof(buf), 50);
    for (std::size_t i = 0; i < n; ++i) {
      // A byte that arrives while the parser is between frames and does not
      // open one is not MAVLink. On ROSbot 3 that is the firmware's boot-time
      // calibration log, and this node is the link's only reader — a second
      // one would get a random share of the bytes — so it relays the text.
      const bool is_text =
        mavlink_get_channel_status(kChannel)->parse_state <= MAVLINK_PARSE_STATE_IDLE &&
        buf[i] != MAVLINK_STX && buf[i] != MAVLINK_STX_MAVLINK1;
      if (mavlink_parse_char(kChannel, buf[i], &msg, &status)) {
        onMavlinkMessage(msg);
      } else if (is_text) {
        onBootText(buf[i]);
      }
    }
  }
}

void BridgeNode::onBootText(std::uint8_t byte)
{
  const auto line = boot_text_.feed(byte);
  if (line && isRelayedBootLine(*line)) {
    RCLCPP_INFO(this->get_logger(), "[MCU boot] %s", line->c_str());
  }
}

void BridgeNode::onMavlinkMessage(const mavlink_message_t & msg)
{
  if (msg.sysid != mcu_sysid_) {return;}
  switch (msg.msgid) {
    case MAVLINK_MSG_ID_HEARTBEAT:
      onHeartbeat(msg);
      break;
    case MAVLINK_MSG_ID_TIMESYNC:
      onTimesync(msg);
      break;
    case MAVLINK_MSG_ID_STATUSTEXT:
      onStatustext(msg);
      break;
    case MAVLINK_MSG_ID_BATTERY_STATUS:
      onBatteryStatus(msg);
      break;
    case MAVLINK_MSG_ID_ROSBOT_IMU:
      onRosbotImu(msg);
      break;
    case MAVLINK_MSG_ID_ROSBOT_JOINT_STATE:
      onRosbotJointState(msg);
      break;
    case MAVLINK_MSG_ID_ROSBOT_BUTTONS:
      onRosbotButtons(msg);
      break;
    case MAVLINK_MSG_ID_DISTANCE_SENSOR:
      onDistanceSensor(msg);
      break;
    case MAVLINK_MSG_ID_ROSBOT_MCU_ID:
      onRosbotMcuId(msg);
      break;
    case MAVLINK_MSG_ID_ROSBOT_POWER_BOARD:
      onRosbotPowerBoard(msg);
      break;
    case MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID:
      onFirmwareId(msg);
      break;
    case MAVLINK_MSG_ID_ROSBOT_DIAGNOSTICS:
      onRosbotDiagnostics(msg);
      break;
    case MAVLINK_MSG_ID_ROSBOT_POWER_SUPPLY:
      onRosbotPowerSupply(msg);
      break;
    case MAVLINK_MSG_ID_ROSBOT_IMU_CALIBRATION:
      onRosbotImuCalibration(msg);
      break;
    case MAVLINK_MSG_ID_COMMAND_ACK:
      onCommandAck(msg);
      break;
    default:
      break;
  }
}

void BridgeNode::onHeartbeat(const mavlink_message_t & msg)
{
  last_peer_heartbeat_ns_.store(nowUnixNs());
  if (!peer_alive_.exchange(true)) {
    RCLCPP_INFO(this->get_logger(),
                "MCU HEARTBEAT (sysid=%u compid=%u) — bridge CONNECTED.",
                msg.sysid, msg.compid);
    // A reconnect usually means the MCU rebooted and its clock restarted
    // near zero: start the offset over instead of averaging into it.
    timesync_.reset();
    time_synced_.store(false);
    timesync_two_way_samples_.store(0);
    timesync_requests_.store(0);
    if (emc_) {emc_->onConnected();}
  }
}

void BridgeNode::onTimesync(const mavlink_message_t & msg)
{
  mavlink_timesync_t ts;
  mavlink_msg_timesync_decode(&msg, &ts);
  const std::int64_t bridge_unix_ns = nowUnixNs();
  const bool was_synced = timesync_.synced();
  const std::int64_t old_offset = timesync_.offset();

  if (ts.tc1 == 0) {
    // MCU-initiated: echo it, and use it as a one-way sample until the
    // two-way exchange below takes over.
    mavlink_message_t reply;
    mavlink_msg_timesync_pack(bridge_sysid_, bridge_compid_, &reply,
                              bridge_unix_ns, ts.ts1);
    sendMavlink(reply);
    timesync_.addOneWay(bridge_unix_ns, ts.ts1);
    if (!was_synced && timesync_.synced()) {
      RCLCPP_INFO(this->get_logger(),
                  "TIMESYNC: one-way MCU-boot → wall offset = %ld ns.",
                  timesync_.offset());
    }
  } else {
    // Reply to our request: tc1 is the MCU stamp, ts1 echoes our send time.
    if (ts.ts1 != timesync_request_ns_.load()) {return;}
    const bool was_two_way = timesync_.twoWay();
    if (!timesync_.addTwoWay(ts.ts1, ts.tc1, bridge_unix_ns)) {return;}
    timesync_two_way_samples_.fetch_add(1);
    if (!was_two_way) {
      RCLCPP_INFO(this->get_logger(),
                  "TIMESYNC: two-way, offset = %ld ns, RTT = %ld us.",
                  timesync_.offset(), timesync_.lastRtt() / 1000);
    }
  }

  const std::int64_t jump = timesync_.offset() - old_offset;
  if (was_synced && (jump > TimesyncEstimator::kStepNs ||
    jump < -TimesyncEstimator::kStepNs))
  {
    RCLCPP_WARN(this->get_logger(),
                "TIMESYNC: offset stepped by %ld ms, re-seeded.",
                jump / 1000000);
  }
  time_offset_ns_.store(timesync_.offset());
  time_synced_.store(timesync_.synced());
}

void BridgeNode::onStatustext(const mavlink_message_t & msg)
{
  mavlink_statustext_t st;
  mavlink_msg_statustext_decode(&msg, &st);
  // STATUSTEXT.text may not be NUL-terminated; trailing byte forces one.
  char text[51];
  std::memcpy(text, st.text, 50);
  text[50] = '\0';

  if (st.severity <= MAV_SEVERITY_ERROR) {
    RCLCPP_ERROR(this->get_logger(), "[MCU] %s", text);
  } else if (st.severity <= MAV_SEVERITY_WARNING) {
    RCLCPP_WARN(this->get_logger(), "[MCU] %s", text);
  } else if (st.severity <= MAV_SEVERITY_INFO) {
    RCLCPP_INFO(this->get_logger(), "[MCU] %s", text);
  } else {
    RCLCPP_DEBUG(this->get_logger(), "[MCU] %s", text);
  }

  if (!banner_seen_.load() &&
    std::regex_search(text, text + std::strlen(text), banner_regex_))
  {
    banner_seen_.store(true);
    RCLCPP_INFO(this->get_logger(), "Firmware boot banner matched ('%s').",
                text);
  }
}

// Inverse of battery_wire::healthToWire() in the firmware.
static uint8_t healthFromMavlink(uint8_t charge_state, uint32_t faults)
{
  using BatteryState = sensor_msgs::msg::BatteryState;
  if (faults & MAV_BATTERY_FAULT_UNDER_TEMPERATURE) {
    return BatteryState::POWER_SUPPLY_HEALTH_COLD;
  }
  if (faults & MAV_BATTERY_FAULT_OVER_TEMPERATURE) {
    return BatteryState::POWER_SUPPLY_HEALTH_OVERHEAT;
  }
  if (faults & MAV_BATTERY_FAULT_CELL_FAIL) {
    return BatteryState::POWER_SUPPLY_HEALTH_DEAD;
  }
  if (faults != 0 || charge_state == MAV_BATTERY_CHARGE_STATE_FAILED ||
    charge_state == MAV_BATTERY_CHARGE_STATE_UNHEALTHY)
  {
    return BatteryState::POWER_SUPPLY_HEALTH_UNSPEC_FAILURE;
  }
  if (charge_state == MAV_BATTERY_CHARGE_STATE_OK) {
    return BatteryState::POWER_SUPPLY_HEALTH_GOOD;
  }
  return BatteryState::POWER_SUPPLY_HEALTH_UNKNOWN;
}

void BridgeNode::onRosbotPowerSupply(const mavlink_message_t & msg)
{
  if (!peer_alive_.load()) {return;}

  mavlink_msg_rosbot_power_supply_decode(&msg, &power_supply_last_);
  power_supply_received_ = true;

  if (power_supply_last_.charger_type <= 2) {
    std_msgs::msg::UInt8 out;
    out.data = power_supply_last_.charger_type;
    charger_type_pub_->publish(out);
  }
}

void BridgeNode::onBatteryStatus(const mavlink_message_t & msg)
{
  if (!peer_alive_.load()) {return;}

  mavlink_battery_status_t bs;
  mavlink_msg_battery_status_decode(&msg, &bs);

  sensor_msgs::msg::BatteryState out;
  out.header.stamp = this->now();
  out.header.frame_id = "base_link";
  // The MCU splits the pack voltage evenly over the cells: it has no per-cell
  // measurement, so the cells are NaN (BatteryState: count known, values not).
  float total_v = 0.0f;
  out.cell_voltage.clear();
  for (int i = 0; i < 10; ++i) {
    if (bs.voltages[i] == UINT16_MAX) {break;}
    out.cell_voltage.push_back(std::numeric_limits<float>::quiet_NaN());
    total_v += static_cast<float>(bs.voltages[i]) * 1e-3f;
  }
  out.voltage = total_v;
  out.current = (bs.current_battery == -1) ?
    std::numeric_limits<float>::quiet_NaN() :
    static_cast<float>(bs.current_battery) * 1e-2f;
  out.percentage = (bs.battery_remaining < 0) ?
    std::numeric_limits<float>::quiet_NaN() :
    static_cast<float>(bs.battery_remaining) * 1e-2f;
  out.temperature = (bs.temperature == INT16_MAX) ?
    std::numeric_limits<float>::quiet_NaN() :
    static_cast<float>(bs.temperature) * 1e-2f;
  out.capacity = std::numeric_limits<float>::quiet_NaN();
  // Firmware without ROSBOT_POWER_SUPPLY: the ROSbot XL pack (3S3P x 2.6 Ah).
  out.design_capacity = 7.8f;
  out.power_supply_status =
    sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_UNKNOWN;
  out.power_supply_health =
    healthFromMavlink(bs.charge_state, bs.fault_bitmask);
  out.power_supply_technology =
    sensor_msgs::msg::BatteryState::POWER_SUPPLY_TECHNOLOGY_LION;
  out.present = true;
  if (power_supply_received_) {
    const auto & ps = power_supply_last_;
    if (ps.status <= sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_FULL) {
      out.power_supply_status = ps.status;
    }
    if (ps.design_capacity_mah != 0) {
      out.design_capacity = static_cast<float>(ps.design_capacity_mah) * 1e-3f;
    }
    if (ps.capacity_mah != 0) {
      out.capacity = static_cast<float>(ps.capacity_mah) * 1e-3f;
    }
    out.present = ps.present != 0;
  }
  if (!out.present) {
    const float nan = std::numeric_limits<float>::quiet_NaN();
    out.voltage = nan;
    out.current = nan;
    out.percentage = nan;
    out.temperature = nan;
  }
  // Estimated, like percentage: the pack has no fuel gauge.
  out.charge = out.percentage *
    (std::isnan(out.capacity) ? out.design_capacity : out.capacity);
  out.location = "internal";
  out.serial_number = "";
  battery_pub_->publish(out);
}

void BridgeNode::onRosbotImu(const mavlink_message_t & msg)
{
  if (!peer_alive_.load()) {return;}

  mavlink_rosbot_imu_t i;
  mavlink_msg_rosbot_imu_decode(&msg, &i);

  sensor_msgs::msg::Imu out;
  out.header.stamp = mcuTimeToRos(i.time_boot_us);
  out.header.frame_id = "imu_link";
  out.orientation.x = i.quaternion[0];
  out.orientation.y = i.quaternion[1];
  out.orientation.z = i.quaternion[2];
  out.orientation.w = i.quaternion[3];
  out.angular_velocity.x = i.angular_velocity[0];
  out.angular_velocity.y = i.angular_velocity[1];
  out.angular_velocity.z = i.angular_velocity[2];
  out.linear_acceleration.x = i.linear_acceleration[0];
  out.linear_acceleration.y = i.linear_acceleration[1];
  out.linear_acceleration.z = i.linear_acceleration[2];
  // ROS convention: covariance[0] = -1 marks the whole 3x3 as unknown.
  for (auto * arr :
    {&out.orientation_covariance, &out.angular_velocity_covariance,
      &out.linear_acceleration_covariance})
  {
    arr->fill(0.0);
    (*arr)[0] = -1.0;
  }
  imu_pub_->publish(out);
}

void BridgeNode::onRosbotJointState(const mavlink_message_t & msg)
{
  if (!peer_alive_.load()) {return;}

  mavlink_rosbot_joint_state_t js;
  mavlink_msg_rosbot_joint_state_decode(&msg, &js);

  sensor_msgs::msg::JointState out;
  out.header.stamp = mcuTimeToRos(js.time_boot_us);
  out.header.frame_id = "base_link";
  out.name.assign(joint_names_.begin(), joint_names_.end());
  out.position.assign(js.position, js.position + 4);
  out.velocity.assign(js.velocity, js.velocity + 4);
  out.effort.assign(js.effort, js.effort + 4);
  joint_state_pub_->publish(out);
}

void BridgeNode::onRosbotButtons(const mavlink_message_t & msg)
{
  if (!peer_alive_.load()) {return;}

  mavlink_rosbot_buttons_t b;
  mavlink_msg_rosbot_buttons_decode(&msg, &b);
  std_msgs::msg::UInt8 out;
  out.data = b.mask;
  buttons_pub_->publish(out);
}

void BridgeNode::onDistanceSensor(const mavlink_message_t & msg)
{
  if (!enable_ranges_ || !range_pub_) {return;}
  if (!peer_alive_.load()) {return;}

  mavlink_distance_sensor_t d;
  mavlink_msg_distance_sensor_decode(&msg, &d);

  sensor_msgs::msg::Range out;
  out.header.stamp =
    mcuTimeToRos(static_cast<std::uint64_t>(d.time_boot_ms) * 1000ULL);
  if (d.id < range_frames_.size()) {
    out.header.frame_id = range_frames_[d.id];
  }
  out.radiation_type = sensor_msgs::msg::Range::INFRARED;
  out.field_of_view = 0.26f;
  out.min_range = static_cast<float>(d.min_distance) * 1e-2f;
  out.max_range = static_cast<float>(d.max_distance) * 1e-2f;
  out.range = rangeFromDistanceSensor(
    d.current_distance, d.min_distance, d.max_distance, d.signal_quality);
  range_pub_->publish(out);
}

void BridgeNode::onRosbotMcuId(const mavlink_message_t & msg)
{
  mavlink_rosbot_mcu_id_t m;
  mavlink_msg_rosbot_mcu_id_decode(&msg, &m);
  char buf[25];
  std::memcpy(buf, m.uid, 24);
  buf[24] = '\0';

  {
    std::lock_guard<std::mutex> lk(mcu_id_mutex_);
    mcu_id_value_ = buf;
    mcu_id_received_ = true;
  }
  mcu_id_cv_.notify_all();
}

void BridgeNode::onRosbotPowerBoard(const mavlink_message_t & msg)
{
  {
    std::lock_guard<std::mutex> lk(power_board_mutex_);
    mavlink_msg_rosbot_power_board_decode(&msg, &power_board_last_);
    power_board_received_ = true;
  }
  power_board_cv_.notify_all();
}

void BridgeNode::onRosbotDiagnostics(const mavlink_message_t & msg)
{
  mavlink_rosbot_diagnostics_t d;
  mavlink_msg_rosbot_diagnostics_decode(&msg, &d);
  const rclcpp::Time now = this->now();
  auto out = diagnostics_mapper_->map(d, now.nanoseconds());
  if (emc_) {
    // A reboot shorter than the heartbeat timeout shows only here.
    if (d.uptime_ms < last_uptime_ms_) {emc_->onConnected();}
    last_uptime_ms_ = d.uptime_ms;
    if (const auto emc = emc_->status(diagnostics_hardware_id_)) {out.status.push_back(*emc);}
  }
  if (firmware_id_seen_) {
    out.status.push_back(firmware_id_->status(diagnostics_hardware_id_));
  }
  out.header.stamp = now;
  diagnostics_pub_->publish(out);
}

void BridgeNode::onFirmwareId(const mavlink_message_t & msg)
{
  mavlink_rosbot_firmware_id_t id;
  mavlink_msg_rosbot_firmware_id_decode(&msg, &id);
  // The MCU sends one on every connection, then every 5 s: a longer gap
  // means a new connection, which gets its log lines again.
  const rclcpp::Time now = steady_clock_.now();
  const bool reconnected = firmware_id_seen_ && (now - firmware_id_last_).seconds() > 12.0;
  firmware_id_last_ = now;
  const bool changed = firmware_id_->update(id.sha256, id.power_board_sha256);
  if (firmware_id_seen_ && !changed && !reconnected) {return;}
  firmware_id_seen_ = true;

  RCLCPP_INFO(this->get_logger(), "MCU link session %s",
              FirmwareIdCheck::uuid(id.session).c_str());
  RCLCPP_INFO(this->get_logger(), "MCU firmware sha256 %s", firmware_id_->mcuSha256().c_str());
  if (firmware_id_->mcu() == FirmwareIdCheck::Verdict::kModified) {
    RCLCPP_ERROR(this->get_logger(),
                 "MCU firmware MODIFIED: it is not the release this driver ships. "
                 "Run 'sudo rosbot.flash' to restore it.");
  }
  if (!firmware_id_->powerBoardSha256().empty()) {
    RCLCPP_INFO(this->get_logger(), "Power board firmware sha256 %s",
                firmware_id_->powerBoardSha256().c_str());
  }
  if (firmware_id_->powerBoard() == FirmwareIdCheck::Verdict::kModified) {
    RCLCPP_ERROR(this->get_logger(),
                 "Power board firmware MODIFIED: it is not a Husarion release.");
    if (!power_board_flag_sent_) {
      power_board_flag_sent_ = true;
      mavlink_message_t cmd;
      mavlink_msg_command_long_pack(bridge_sysid_, bridge_compid_, &cmd,
                                    mcu_sysid_, mcu_compid_, MAV_CMD_USER_4, 0,
                                    1.0f, 0, 0, 0, 0, 0, 0);
      sendMavlink(cmd);
    }
  }
}

void BridgeNode::onCommandAck(const mavlink_message_t & msg)
{
  // MCU_ID retries on timeout rather than tracking ACKs.
  mavlink_command_ack_t ack;
  mavlink_msg_command_ack_decode(&msg, &ack);
  if (ack.command == MAV_CMD_USER_5 && emc_) {
    emc_->onAck(ack.progress, ack.result, ack.result_param2);
    return;
  }
  if (ack.command != MAV_CMD_USER_2) {return;}
  {
    std::lock_guard<std::mutex> lk(calib_mutex_);
    calib_ack_result_ = ack.result;
  }
  calib_cv_.notify_all();
}

void BridgeNode::onRosbotImuCalibration(const mavlink_message_t & msg)
{
  mavlink_rosbot_imu_calibration_t m;
  mavlink_msg_rosbot_imu_calibration_decode(&msg, &m);

  std_msgs::msg::UInt8MultiArray out;
  out.data = {m.sys, m.gyro, m.accel, m.mag, m.state, m.save_seq, m.has_saved,
    m.session};
  calib_pub_->publish(out);

  {
    std::lock_guard<std::mutex> lk(calib_mutex_);
    calib_last_ = m;
    calib_seen_ = true;
  }
  calib_cv_.notify_all();
}

void BridgeNode::wheelCmdCb(
  const std_msgs::msg::Float32MultiArray::SharedPtr msg)
{
  if (msg->data.size() < 4) {return;}
  mavlink_message_t m;
  mavlink_msg_rosbot_wheel_setpoints_pack(
      bridge_sysid_, bridge_compid_, &m,
      static_cast<std::uint64_t>(nowUnixNs() / 1000), msg->data.data());
  sendMavlink(m);
}

void BridgeNode::ledsCb(const std_msgs::msg::UInt8::SharedPtr msg)
{
  mavlink_message_t m;
  mavlink_msg_rosbot_panel_leds_pack(bridge_sysid_, bridge_compid_, &m,
                                     msg->data);
  sendMavlink(m);
}

void BridgeNode::ledStripCb(const sensor_msgs::msg::Image::SharedPtr msg)
{
  if (msg->height != 1) {return;}
  if (msg->encoding != "rgb8") {return;}
  if (msg->width == 0 || msg->width > 18) {return;}

  std::uint8_t rgb[54] = {0};
  const std::size_t valid_bytes = std::min<std::size_t>(msg->data.size(), 54);
  std::memcpy(rgb, msg->data.data(), valid_bytes);

  mavlink_message_t m;
  mavlink_msg_rosbot_led_strip_pack(bridge_sysid_, bridge_compid_, &m,
                                    static_cast<std::uint8_t>(msg->width), rgb);
  sendMavlink(m);
}

void BridgeNode::mcuIdServiceCb(
  const std::shared_ptr<std_srvs::srv::Trigger::Request>/*req*/,
  std::shared_ptr<std_srvs::srv::Trigger::Response> res)
{
  // COMMAND_LONG(MAV_CMD_USER_1) → ROSBOT_MCU_ID; retry on no reply.
  {
    std::lock_guard<std::mutex> lk(mcu_id_mutex_);
    mcu_id_received_ = false;
    mcu_id_pending_ = true;
  }

  for (int attempt = 0; attempt < 3; ++attempt) {
    mavlink_message_t cmd;
    mavlink_msg_command_long_pack(bridge_sysid_, bridge_compid_, &cmd,
                                  mcu_sysid_, mcu_compid_, MAV_CMD_USER_1,
                                  /*confirmation=*/attempt, 0, 0, 0, 0, 0, 0,
                                  0);
    sendMavlink(cmd);

    std::unique_lock<std::mutex> lk(mcu_id_mutex_);
    if (mcu_id_cv_.wait_for(lk, std::chrono::milliseconds(500),
      [this] {return mcu_id_received_;}))
    {
      res->success = true;
      res->message = std::string("{\"mcu_id\": \"") + mcu_id_value_ + "\"}";
      mcu_id_pending_ = false;
      return;
    }
  }

  res->success = false;
  res->message = "{\"mcu_id\": \"\"}";
  std::lock_guard<std::mutex> lk(mcu_id_mutex_);
  mcu_id_pending_ = false;
}

void BridgeNode::powerBoardServiceCb(
  const std::shared_ptr<std_srvs::srv::Trigger::Request>/*req*/,
  std::shared_ptr<std_srvs::srv::Trigger::Response> res)
{
  // success only when the MCU answered AND the power board has reported its
  // versions; an old power board or a rosbot (no power board) yields false.
  {
    std::lock_guard<std::mutex> lk(power_board_mutex_);
    power_board_received_ = false;
  }

  for (int attempt = 0; attempt < 3; ++attempt) {
    mavlink_message_t cmd;
    mavlink_msg_command_long_pack(bridge_sysid_, bridge_compid_, &cmd,
                                  mcu_sysid_, mcu_compid_, MAV_CMD_USER_3,
                                  /*confirmation=*/attempt, 0, 0, 0, 0, 0, 0,
                                  0);
    sendMavlink(cmd);

    std::unique_lock<std::mutex> lk(power_board_mutex_);
    if (power_board_cv_.wait_for(lk, std::chrono::milliseconds(500),
      [this] {return power_board_received_;}))
    {
      char fw[13];
      char board[13];
      std::memcpy(fw, power_board_last_.firmware_version, 12);
      std::memcpy(board, power_board_last_.board_version, 12);
      fw[12] = '\0';
      board[12] = '\0';
      res->success = power_board_last_.valid != 0;
      res->message = std::string("{\"firmware_version\": \"") + fw +
        "\", \"board_version\": \"" + board + "\"}";
      return;
    }
  }

  res->success = false;
  res->message = "{\"firmware_version\": \"\", \"board_version\": \"\"}";
}

void BridgeNode::saveImuCalibrationCb(
  const std::shared_ptr<std_srvs::srv::Trigger::Request>/*req*/,
  std::shared_ptr<std_srvs::srv::Trigger::Response> res)
{
  auto reply = [&res](bool ok, const std::string & result,
    const mavlink_rosbot_imu_calibration_t & c) {
      res->success = ok;
      res->message = "{\"result\": \"" + result + "\", \"sys\": " +
        std::to_string(c.sys) + ", \"gyro\": " + std::to_string(c.gyro) +
        ", \"accel\": " + std::to_string(c.accel) + ", \"mag\": " +
        std::to_string(c.mag) + "}";
    };

  std::unique_lock<std::mutex> lk(calib_mutex_);
  if (!calib_seen_) {
    reply(false, "no_status", calib_last_);
    return;
  }
  const std::uint8_t seq_before = calib_last_.save_seq;

  const int ack = sendCalibrationCommand(2, lk);
  if (ack < 0) {
    reply(false, "no_ack", calib_last_);
    return;
  }
  if (ack != MAV_RESULT_ACCEPTED) {
    // The MCU refuses up front when the chip isn't fully calibrated — the
    // common case: the robot hasn't been moved enough yet.
    reply(false, "not_calibrated", calib_last_);
    return;
  }

  // Offsets read (~60 ms) + flash append; 3 s is generous.
  const bool finished = calib_cv_.wait_for(lk, std::chrono::seconds(3),
      [this, seq_before] {return calib_last_.save_seq != seq_before;});
  if (!finished) {
    reply(false, "timeout", calib_last_);
    return;
  }
  switch (calib_last_.state) {
    case 2:
      reply(true, "saved", calib_last_);
      break;
    case 3:
      reply(false, "not_calibrated", calib_last_);
      break;
    default:
      reply(false, "failed", calib_last_);
      break;
  }
}

int BridgeNode::sendCalibrationCommand(
  std::uint8_t action, std::unique_lock<std::mutex> & lk)
{
  calib_ack_result_ = -1;
  for (int attempt = 0; attempt < 3 && calib_ack_result_ < 0; ++attempt) {
    lk.unlock();
    mavlink_message_t cmd;
    mavlink_msg_command_long_pack(bridge_sysid_, bridge_compid_, &cmd,
                                  mcu_sysid_, mcu_compid_, MAV_CMD_USER_2,
                                  /*confirmation=*/attempt,
                                  static_cast<float>(action), 0, 0, 0, 0, 0,
                                  0);
    sendMavlink(cmd);
    lk.lock();
    calib_cv_.wait_for(lk, std::chrono::milliseconds(500),
      [this] {return calib_ack_result_ >= 0;});
  }
  const int ack = calib_ack_result_;
  calib_ack_result_ = -1;
  return ack;
}

void BridgeNode::calibrationSessionCb(
  std::uint8_t action,
  std::shared_ptr<std_srvs::srv::Trigger::Response> res)
{
  std::unique_lock<std::mutex> lk(calib_mutex_);
  const int ack = sendCalibrationCommand(action, lk);
  res->success = ack == MAV_RESULT_ACCEPTED;
  res->message = ack < 0 ? "{\"result\": \"no_ack\"}" :
    (res->success ? "{\"result\": \"ok\"}" : "{\"result\": \"rejected\"}");
}

void BridgeNode::declareEmcSettings()
{
  emc_ = std::make_unique<EmcSettings>(
    [this](std::uint8_t id, std::int64_t value, std::uint8_t request) {
      mavlink_message_t cmd;
      mavlink_msg_command_long_pack(bridge_sysid_, bridge_compid_, &cmd,
                                    mcu_sysid_, mcu_compid_, MAV_CMD_USER_5,
                                    /*confirmation=*/0, id, static_cast<float>(value),
                                    request, 0, 0, 0, 0);
      sendMavlink(cmd);
    },
    [this](EmcSettings::Level level, const std::string & text) {
      switch (level) {
        case EmcSettings::Level::kDebug:
          RCLCPP_DEBUG(this->get_logger(), "%s", text.c_str());
          break;
        case EmcSettings::Level::kInfo:
          RCLCPP_INFO(this->get_logger(), "%s", text.c_str());
          break;
        case EmcSettings::Level::kWarn:
          RCLCPP_WARN(this->get_logger(), "%s", text.c_str());
          break;
      }
    });

  static constexpr std::array<const char *, EmcSettings::kCount> kDescriptions{
    "EMC test: LED strip clock [Hz], 328125..5250000; -1 = strip off; 0 = default",
    "EMC test: motor PWM [Hz], 10000..40000, only at standstill; 0 = default",
    "EMC test: fan PWM [Hz], 20000..40000; -1 = full speed without PWM; 0 = default",
    "EMC test: MCU pin edges, 1 medium, 2 high, 3 very high, only at standstill; 0 = default"};
  for (std::size_t i = 0; i < EmcSettings::kCount; ++i) {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = kDescriptions[i];
    emc_->setInitial(
      i, this->declare_parameter<std::int64_t>(EmcSettings::kNames[i], 0, descriptor));
  }
  // After the declarations, which would run it too.
  emc_param_cb_ = this->add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & p) {return onSetParameters(p);});
}

rcl_interfaces::msg::SetParametersResult BridgeNode::onSetParameters(
  const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  const rclcpp::Parameter * change = nullptr;
  for (const auto & p : parameters) {
    if (!EmcSettings::indexOf(p.get_name())) {continue;}
    if (change != nullptr) {
      result.successful = false;
      result.reason = "change one emc.* parameter per call";
      return result;
    }
    change = &p;
  }
  if (change != nullptr) {
    result.reason = emc_->set(*EmcSettings::indexOf(change->get_name()), change->as_int());
    result.successful = result.reason.empty();
  }
  return result;
}

}  // namespace rosbot_mavlink_bridge
