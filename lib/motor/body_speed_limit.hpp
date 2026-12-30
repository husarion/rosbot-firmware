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

#include <algorithm>
#include <cmath>

struct BodySpeedLimitConfig {
  float wheel_radius = 0.0f;        // [m]
  float max_speed = 0.0f;           // [m/s] resultant of x and y, 0 = off
  float max_wheel_velocity = 0.0f;  // [rad/s]
  float half_base = 0.0f;           // [m] (wheelbase + track) / 2
  float max_yaw_rate = 0.0f;        // [rad/s], 0 = off
};

/// Scales the wheel targets (fl, fr, rl, rr) down together until the robot
/// stays within max_speed in every direction and max_yaw_rate. One factor for
/// all wheels keeps the path; limiting each wheel would bend it, and would cut
/// mecanum diagonals to 1/sqrt(2) of the forward limit. Fixed wheels are the
/// case fl == rl and fr == rr.
inline void limitBodySpeed(float (&w)[4], const BodySpeedLimitConfig& cfg) {
  if (cfg.max_speed <= 0.0f) return;

  // First, so that huge commands cannot overflow the sums below.
  float peak = 0.0f;
  for (const float v : w) peak = std::max(peak, std::fabs(v));
  if (peak > cfg.max_wheel_velocity) {
    for (float& v : w) v = v / peak * cfg.max_wheel_velocity;
  }

  const float x = (w[0] + w[1] + w[2] + w[3]) * cfg.wheel_radius / 4.0f;
  const float y = (-w[0] + w[1] + w[2] - w[3]) * cfg.wheel_radius / 4.0f;
  const float speed = std::hypot(x, y);
  if (speed > cfg.max_speed) {
    for (float& v : w) v *= cfg.max_speed / speed;
  }

  if (cfg.max_yaw_rate <= 0.0f || cfg.half_base <= 0.0f) return;
  const float yaw_rate = std::fabs(-w[0] + w[1] - w[2] + w[3]) *
                         cfg.wheel_radius / (4.0f * cfg.half_base);
  if (yaw_rate > cfg.max_yaw_rate) {
    for (float& v : w) v *= cfg.max_yaw_rate / yaw_rate;
  }
}
