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


#include "rosbot_mavlink_bridge/firmware_id_check.hpp"

#include <algorithm>
#include <cctype>
#include <utility>

namespace rosbot_mavlink_bridge
{

using diagnostic_msgs::msg::DiagnosticStatus;

namespace
{

std::string lower(std::string s)
{
  std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {return std::tolower(c);});
  return s;
}

}  // namespace

FirmwareIdCheck::FirmwareIdCheck(
  std::string expected_mcu_sha256, std::vector<std::string> official_power_board)
: expected_mcu_(lower(std::move(expected_mcu_sha256)))
{
  for (auto & h : official_power_board) {
    official_power_board_.push_back(lower(std::move(h)));
  }
}

std::string FirmwareIdCheck::hex(const uint8_t * data, size_t len)
{
  static const char * digits = "0123456789abcdef";
  std::string out;
  out.reserve(len * 2);
  for (size_t i = 0; i < len; ++i) {
    out += digits[data[i] >> 4];
    out += digits[data[i] & 0x0f];
  }
  return out;
}

std::string FirmwareIdCheck::uuid(const uint8_t data[16])
{
  const std::string h = hex(data, 16);
  return h.substr(0, 8) + "-" + h.substr(8, 4) + "-" + h.substr(12, 4) + "-" + h.substr(16, 4) +
         "-" + h.substr(20);
}

bool FirmwareIdCheck::update(const uint8_t mcu_sha256[32], const uint8_t power_board_sha256[32])
{
  const std::string mcu = hex(mcu_sha256, 32);
  const bool pb_reported = std::any_of(
    power_board_sha256, power_board_sha256 + 32, [](uint8_t b) {return b != 0;});
  const std::string pb = pb_reported ? hex(power_board_sha256, 32) : "";
  const bool changed = mcu != mcu_ || pb != power_board_;
  mcu_ = mcu;
  power_board_ = pb;
  return changed;
}

FirmwareIdCheck::Verdict FirmwareIdCheck::mcu() const
{
  if (expected_mcu_.empty() || mcu_.empty()) {return Verdict::kNotChecked;}
  return mcu_ == expected_mcu_ ? Verdict::kOfficial : Verdict::kModified;
}

FirmwareIdCheck::Verdict FirmwareIdCheck::powerBoard() const
{
  if (official_power_board_.empty() || power_board_.empty()) {return Verdict::kNotChecked;}
  const bool official = std::find(
    official_power_board_.begin(), official_power_board_.end(), power_board_) !=
    official_power_board_.end();
  return official ? Verdict::kOfficial : Verdict::kModified;
}

DiagnosticStatus FirmwareIdCheck::status(const std::string & hardware_id) const
{
  DiagnosticStatus s;
  s.name = hardware_id + ": Firmware";
  s.hardware_id = hardware_id;
  s.level = DiagnosticStatus::OK;
  s.message = "OK";
  auto add = [&s](const std::string & key, const std::string & value) {
      diagnostic_msgs::msg::KeyValue kv;
      kv.key = key;
      kv.value = value;
      s.values.push_back(kv);
    };
  add("MCU image SHA-256", mcu_);
  add("Power board image SHA-256", power_board_.empty() ? "not reported" : power_board_);
  if (powerBoard() == Verdict::kModified) {
    s.level = DiagnosticStatus::ERROR;
    s.message = "Power board firmware modified";
  }
  if (mcu() == Verdict::kModified) {
    s.level = DiagnosticStatus::ERROR;
    s.message = "MCU firmware modified";
  }
  return s;
}

}  // namespace rosbot_mavlink_bridge
