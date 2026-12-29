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

#include <cstdint>

// The wheels stop once the battery has been critical for kTripMs without a
// break: voltage sag while accelerating must not stop the robot.
class BatteryStop {
 public:
  static constexpr uint32_t kTripMs = 5000;

  bool update(bool critical, uint32_t now_ms) {
    if (!critical) {
      timing_ = false;
      stopped_ = false;
      return false;
    }
    if (!timing_) {
      timing_ = true;
      since_ms_ = now_ms;
    }
    // Latched: now_ms wraps after 49.7 days.
    if (now_ms - since_ms_ >= kTripMs) stopped_ = true;
    return stopped_;
  }

 private:
  bool timing_ = false;
  bool stopped_ = false;
  uint32_t since_ms_ = 0;
};
