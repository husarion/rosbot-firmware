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

#ifndef ROSBOT_MAVLINK_BRIDGE__EMC_SETTINGS_HPP_
#define ROSBOT_MAVLINK_BRIDGE__EMC_SETTINGS_HPP_

#include <array>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <string>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"

namespace rosbot_mavlink_bridge
{

// Sends the emc.* settings to the MCU (MAV_CMD_USER_5) and keeps them there:
// after every (re)connection poll() repeats all of them, defaults included.
// set() and poll() belong to the executor thread, onAck() and onConnected()
// to the RX thread.
class EmcSettings
{
public:
  static constexpr std::size_t kCount = 4;
  // Index + 1 is the setting id on the wire, see lib/emc/emc_settings.hpp.
  static constexpr std::array<const char *, kCount> kNames{
    "emc.led_spi_hz", "emc.motor_pwm_hz", "emc.fan_pwm_hz", "emc.edge_speed"};

  // set() holds back _motors/cmd, so all tries together have to stay well
  // below the MCU's 300 ms wheel command timeout.
  static constexpr int kTries = 3;
  static constexpr std::chrono::milliseconds kAckTimeout{50};

  using Send = std::function<void (std::uint8_t id, std::int64_t value, std::uint8_t request)>;
  enum class Level { kDebug, kInfo, kWarn };
  using Log = std::function<void (Level level, const std::string & text)>;

  EmcSettings(Send send, Log log);

  static std::optional<std::size_t> indexOf(const std::string & name);

  // Value from the launch configuration; sent on connection.
  void setInitial(std::size_t index, std::int64_t value);
  // Blocks until the MCU answers. Returns "" or the reason for a refusal.
  std::string set(std::size_t index, std::int64_t value);

  void onConnected();
  void onAck(std::uint8_t request, std::uint8_t result, std::int32_t in_use);
  // Never blocks; call every kAckTimeout or slower.
  void poll();

  // WARN while a setting differs from the default.
  std::optional<diagnostic_msgs::msg::DiagnosticStatus> status(
    const std::string & hardware_id) const;

private:
  struct Setting
  {
    std::int64_t value = 0;
    bool resend = false;
    int unanswered = 0;
    bool busy_logged = false;
    std::string problem;  // why the MCU does not run `value`, "" if it does
    std::int32_t in_use = 0;
  };
  struct Ack
  {
    std::uint8_t result;
    std::int32_t in_use;
  };

  // With mutex_ held.
  std::uint8_t newRequest();
  void finishResend(Setting & setting, std::size_t index);
  static std::string refusal(std::uint8_t result);

  Send send_;
  Log log_;
  mutable std::mutex mutex_;
  std::condition_variable cv_;
  std::array<Setting, kCount> settings_;
  std::uint8_t request_ = 0;
  std::optional<Ack> ack_;  // answer to request_
  std::optional<std::size_t> resending_;
};

}  // namespace rosbot_mavlink_bridge

#endif  // ROSBOT_MAVLINK_BRIDGE__EMC_SETTINGS_HPP_
