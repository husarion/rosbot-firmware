// Copyright 2022 Husarion S.A.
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

#include "led_strip.hpp"

/// Idle animation: expand from center outward, fading from the colour of
/// the previous run. Returns early once `abort` returns true.
class IdleAnimation {
 public:
  explicit IdleAnimation(bool (*abort)() = nullptr) : abort_(abort) {}

  void run(LedStrip& strip, uint8_t r, uint8_t g, uint8_t b,
           TickType_t interval_ms, bool reset = false, uint8_t fade_steps = 3) {
    TickType_t wake_time = xTaskGetTickCount();
    const uint16_t half = strip.size() / 2;

    if (reset) {
      prev_r_ = prev_g_ = prev_b_ = 0;
      strip.clear();
      strip.show();
      vTaskDelayUntil(&wake_time, interval_ms);
    }

    for (uint8_t i = 0; i < half; ++i) {
      for (uint8_t step = 1; step <= fade_steps; ++step) {
        uint8_t rf =
            prev_r_ + (static_cast<int16_t>(r) - prev_r_) * step / fade_steps;
        uint8_t gf =
            prev_g_ + (static_cast<int16_t>(g) - prev_g_) * step / fade_steps;
        uint8_t bf =
            prev_b_ + (static_cast<int16_t>(b) - prev_b_) * step / fade_steps;

        strip.setBuffer(half - 1 - i, rf, gf, bf);
        strip.setBuffer(half + i, rf, gf, bf);
        strip.show();
        if (aborted()) return;
        vTaskDelayUntil(&wake_time, interval_ms);
      }
      if (aborted()) return;
      if (i == 3) vTaskDelayUntil(&wake_time, pdMS_TO_TICKS(500));
    }

    prev_r_ = r;
    prev_g_ = g;
    prev_b_ = b;
  }

 private:
  bool aborted() const { return abort_ != nullptr && abort_(); }

  bool (*abort_)();
  uint16_t prev_r_ = 0;
  uint16_t prev_g_ = 0;
  uint16_t prev_b_ = 0;
};

/// Moving warning, same look as the driver's AUTONOMOUS_ACTION animation in
/// orange: dim white front (LEDs 5..12) and dim red rear (13..17, 0..4); the
/// two centre LEDs of each segment breathe to orange every 760 ms, with a
/// glow that drifts outward as it fades. Indices are logical, as in a ROS
/// frame.
inline void showMovingFrame(LedStrip& strip, uint32_t elapsed_ms) {
  constexpr uint32_t kPeriodMs = 760;
  constexpr float kPi = 3.14159265f;
  constexpr uint8_t kWhite[3] = {255, 255, 255};
  constexpr uint8_t kRed[3] = {255, 0, 0};
  constexpr uint8_t kOrange[3] = {255, 80, 0};
  constexpr float kBaseLevel = 0.3f;

  const float t = static_cast<float>(elapsed_ms % kPeriodMs) / kPeriodMs;
  const float s = std::sin(kPi * t);
  const float amp = s * s;
  const float sigma = 0.5f + t;

  uint8_t rgb[MAX_NUM_LEDS * 3];
  for (uint8_t i = 0; i < MAX_NUM_LEDS; ++i) {
    const bool front = i >= 5 && i <= 12;
    const float d = front
                        ? std::fabs(i - 8.5f)
                        : std::fmin(std::fabs(i - 17.5f), std::fabs(i + 0.5f));
    const float x = std::fmax(0.0f, d - 0.5f);
    const float k = amp * std::exp(-x * x / (2.0f * sigma * sigma));
    const uint8_t* base = front ? kWhite : kRed;
    for (uint8_t c = 0; c < 3; ++c) {
      rgb[i * 3 + c] = static_cast<uint8_t>(
          std::lround(base[c] * kBaseLevel * (1.0f - k) + kOrange[c] * k));
    }
  }
  strip.setFromRGB8(rgb, MAX_NUM_LEDS);
  strip.show();
}
