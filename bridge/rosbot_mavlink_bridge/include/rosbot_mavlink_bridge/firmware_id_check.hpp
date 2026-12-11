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


#ifndef ROSBOT_MAVLINK_BRIDGE__FIRMWARE_ID_CHECK_HPP_
#define ROSBOT_MAVLINK_BRIDGE__FIRMWARE_ID_CHECK_HPP_

#include <cstdint>
#include <string>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"

namespace rosbot_mavlink_bridge
{

// Compares the image hashes in ROSBOT_FIRMWARE_ID with the official ones the
// driver passes in (an empty expectation skips that check).
class FirmwareIdCheck
{
public:
  enum class Verdict { kNotChecked, kOfficial, kModified };

  FirmwareIdCheck(std::string expected_mcu_sha256, std::vector<std::string> official_power_board);

  // True when the reported hashes differ from the previous call's.
  bool update(const uint8_t mcu_sha256[32], const uint8_t power_board_sha256[32]);

  const std::string & mcuSha256() const {return mcu_;}
  const std::string & powerBoardSha256() const {return power_board_;}  // "" until reported
  Verdict mcu() const;
  Verdict powerBoard() const;

  diagnostic_msgs::msg::DiagnosticStatus status(const std::string & hardware_id) const;

  static std::string hex(const uint8_t * data, size_t len);
  // 16 bytes as 8-4-4-4-12 hex.
  static std::string uuid(const uint8_t data[16]);

private:
  std::string expected_mcu_;
  std::vector<std::string> official_power_board_;
  std::string mcu_;
  std::string power_board_;
};

}  // namespace rosbot_mavlink_bridge

#endif  // ROSBOT_MAVLINK_BRIDGE__FIRMWARE_ID_CHECK_HPP_
