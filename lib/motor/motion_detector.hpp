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

// The robot counts as moving while any wheel has a non-zero setpoint it may
// drive or turns, and for kHoldMs after the last such sample.
class MotionDetector {
 public:
  // [rad/s] Above one encoder tick per 5 ms control cycle after the low-pass
  // filter on both boards (XL ~0.1, ROSbot ~0.15 rad/s), so a wheel resting
  // on an encoder edge never reads as turning. ~2.5 cm/s at the wheel.
  static constexpr float kSpeedThreshold = 0.5f;
  static constexpr uint32_t kHoldMs = 1000;

  // While braking (!may_drive), target_velocity is only a stale request:
  // MotorArray::update drops it on the next cycle.
  static bool wheelActive(float setpoint, float speed, bool may_drive) {
    return (may_drive && setpoint != 0.0f) ||
           std::fabs(speed) > kSpeedThreshold;
  }

  bool update(bool any_wheel_active, uint32_t now_ms) {
    if (any_wheel_active) {
      seen_ = true;
      last_active_ms_ = now_ms;
    }
    // Cleared once expired, or a >49.7-day pause would wrap into the hold.
    if (seen_ && now_ms - last_active_ms_ >= kHoldMs) seen_ = false;
    return seen_;
  }

 private:
  bool seen_ = false;
  uint32_t last_active_ms_ = 0;
};
