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

#include <atomic>

#include "pin.hpp"
#include "stm32f4xx_hal.h"

// ─── Types ───────────────────────────────────────────────────────────

enum class FanMode : uint8_t {
  AlwaysOn,     // GPIO HIGH — constant speed (no timer needed)
  Threshold,    // on/off with hysteresis
  Proportional  // linear PWM between temp_low..temp_high
};

struct FanConfig {
  platform::Pin pin;
  TIM_TypeDef* timer_instance = nullptr;  // e.g. TIM8
  uint32_t timer_channel = 0;             // logical 1-4
  uint8_t gpio_af = 0;                    // e.g. GPIO_AF3_TIM8
  bool complementary = false;             // true for CHxN
  FanMode mode = FanMode::AlwaysOn;
  uint32_t pwm_frequency = 25000;  // Hz
  int8_t temp_low = 35;            // °C — fan off at or below
  int8_t temp_high = 50;           // °C — fan 100% at or above
  uint8_t duty_min = 0;            // % — Proportional duty just above temp_low
  uint8_t hysteresis = 0;  // °C — Proportional: a running fan stops this far
                           // below temp_low
};

// ─── Class ───────────────────────────────────────────────────────────

class FanController {
 public:
  FanController() = default;
  ~FanController();

  FanController(const FanController&) = delete;
  FanController& operator=(const FanController&) = delete;

  // Keeps a pointer to config, so it must outlive the controller.
  void init(const FanConfig& config);
  // Call once per second: a Proportional fan starts with one period at 100 %,
  // because the lowest duty may not overcome the friction at standstill.
  void update(float temp);
  void setDuty(uint8_t duty);
  void stop();

  // EMC test setting, from any task, applied by the next update():
  // 0 = configured frequency, kConstantOn = 100 % without PWM. The
  // temperature curve keeps the duty otherwise.
  static constexpr int32_t kConstantOn = -1;
  void requestPwm(int32_t hz) {
    pwm_request_.store(hz, std::memory_order_relaxed);
  }
  bool hasPwm() const {
    return initialized_ && config_->mode != FanMode::AlwaysOn;
  }

  uint8_t currentDuty() const { return current_duty_; }
  bool isRunning() const { return running_; }

 private:
  struct TimeBase {
    uint32_t psc;
    uint32_t arr;
  };
  TimeBase timeBaseFor(uint32_t frequency_hz) const;
  void applyPwmRequest();
  void configureTimeBase();
  void configureGpio();
  void configureChannel();
  void startPwm();
  void stopPwm();
  void applyDuty(uint8_t duty);

  /// Maps logical channel number (1-4) to HAL constant.
  static constexpr uint32_t toHalChannel(uint32_t ch) {
    // TIM_CHANNEL_1 = 0x00, _2 = 0x04, _3 = 0x08, _4 = 0x0C
    return (ch >= 1 && ch <= 4) ? (ch - 1) * 4u : 0u;
  }

  const FanConfig* config_ = nullptr;
  TIM_HandleTypeDef htim_{};
  std::atomic<int32_t> pwm_request_{0};
  int32_t pwm_ = 0;
  uint8_t current_duty_ = 0;
  bool running_ = false;
  bool initialized_ = false;
};
