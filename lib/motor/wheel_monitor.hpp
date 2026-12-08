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

struct WheelMonitorConfig {
  float stall_duty;          // |duty| at which a still wheel is a stall
  float stall_velocity;      // [rad/s] below this the wheel counts as still
  float reverse_duty;        // |duty| at which motion against it is a fault
  float reverse_velocity;    // [rad/s] motion against the duty that counts
  float overspeed_velocity;  // [rad/s] no wheel can turn this fast
  uint32_t stall_trip_ms;    // how long a stall must hold
  // How long reverse or overspeed must hold. Short: a wheel with a swapped
  // encoder reaches full speed within ~0.5 s.
  uint32_t encoder_trip_ms;
  // [A] measured current that counts as an overload, 0 disables. The
  // driver's own regulation caps the current a little above it.
  float overcurrent = 0.0f;
  uint32_t overcurrent_trip_ms = 0;
};

enum class WheelFault : uint8_t {
  kNone,
  kStall,
  kReverse,
  kOverspeed,
  kOvercurrent,
};

// Cross-checks the PWM duty the PID applies against what the encoder
// measures. Stall: duty high, wheel still (blocked wheel or dead encoder,
// where the PID winds up to full power). Reverse: duty high, wheel turning
// the other way (encoder polarity swapped, positive feedback). Overspeed:
// the encoder reports a speed the motor cannot reach. Overcurrent: the
// motor works at the current limit for long (jammed gear, overload), which
// heats it even while the wheel turns. NaN current (no sensor) never trips.
class WheelMonitor {
 public:
  explicit WheelMonitor(const WheelMonitorConfig& cfg) : cfg_(cfg) {}

  // Returns the fault once its condition has held for its trip time without
  // a break.
  WheelFault update(float duty, float velocity, float current,
                    uint32_t now_ms) {
    const WheelFault condition = classify(duty, velocity, current);
    if (condition != pending_) {
      pending_ = condition;
      since_ms_ = now_ms;
    }
    if (condition == WheelFault::kNone) return WheelFault::kNone;
    return now_ms - since_ms_ >= tripMs(condition) ? condition
                                                   : WheelFault::kNone;
  }

  void reset() { pending_ = WheelFault::kNone; }

 private:
  uint32_t tripMs(WheelFault condition) const {
    switch (condition) {
      case WheelFault::kStall:
        return cfg_.stall_trip_ms;
      case WheelFault::kOvercurrent:
        return cfg_.overcurrent_trip_ms;
      default:
        return cfg_.encoder_trip_ms;
    }
  }

  WheelFault classify(float duty, float velocity, float current) const {
    const float speed = std::fabs(velocity);
    const float power = std::fabs(duty);
    if (speed > cfg_.overspeed_velocity) return WheelFault::kOverspeed;
    if (power >= cfg_.reverse_duty && duty * velocity < 0.0f &&
        speed > cfg_.reverse_velocity) {
      return WheelFault::kReverse;
    }
    if (power >= cfg_.stall_duty && speed < cfg_.stall_velocity) {
      return WheelFault::kStall;
    }
    if (cfg_.overcurrent > 0.0f && std::fabs(current) >= cfg_.overcurrent) {
      return WheelFault::kOvercurrent;
    }
    return WheelFault::kNone;
  }

  WheelMonitorConfig cfg_;
  WheelFault pending_ = WheelFault::kNone;
  uint32_t since_ms_ = 0;
};
