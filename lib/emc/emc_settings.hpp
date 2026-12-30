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

#include <cmath>
#include <cstdint>

// Settings a host may change at runtime to find or move an EMC emission
// peak. Nothing is stored: an MCU reset restores the defaults.
namespace emc {

// Wire values: param1 of MAV_CMD_USER_5.
enum class Id : uint8_t {
  kLedSpiHz = 1,
  kMotorPwmHz = 2,
  kFanPwmHz = 3,
  kEdgeSpeed = 4,
};

inline constexpr int32_t kDefault = 0;
// LED strip: black, clock stopped. Fan: constant 100 % without PWM.
inline constexpr int32_t kOff = -1;

enum class Result : uint8_t {
  kAccepted,
  kBusy,         // only while the wheels rest
  kDenied,       // value out of range
  kUnsupported,  // unknown setting, or the board lacks the hardware
};

struct Reply {
  Result result;
  int32_t in_use = 0;  // the value the hardware runs now
};

// COMMAND_LONG carries floats, exact for integers up to 2^24.
inline bool toInteger(float value, int32_t& out) {
  if (!std::isfinite(value) || std::fabs(value) > 16777216.0f) return false;
  out = static_cast<int32_t>(value);
  return static_cast<float>(out) == value;
}

constexpr Result check(Id id, int32_t value) {
  const auto in = [value](int32_t low, int32_t high) {
    return value == kDefault || (value >= low && value <= high)
               ? Result::kAccepted
               : Result::kDenied;
  };
  switch (id) {
    case Id::kLedSpiHz:
      // 42 MHz / 128 .. 42 MHz / 8.
      return value == kOff ? Result::kAccepted : in(328125, 5250000);
    case Id::kMotorPwmHz:
      return in(10000, 40000);
    case Id::kFanPwmHz:
      return value == kOff ? Result::kAccepted : in(20000, 40000);
    case Id::kEdgeSpeed:
      // platform::Speed. kLow (up to 100 ns) is too slow for the input of
      // the LED strip's 74LVC2T45 buffer.
      return in(1, 3);
  }
  return Result::kUnsupported;
}

}  // namespace emc
