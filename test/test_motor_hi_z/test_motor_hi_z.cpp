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

#include <unity.h>

#include <cstring>
#include <initializer_list>

#include "analog_in.cpp"
#include "motor_hi_z.cpp"
#include "timer.cpp"

namespace {

using platform::Pin;
using platform::Port;

// The ROSbot XL front left motor, without encoder and current sensor.
const MotorHiZConfig kConfig = {
    .pwm = {.pin = Pin{Port::F, 9}, .timer = TIM14, .channel = 1, .af = 9},
    .in_a_pin = Pin{Port::D, 10},
    .in_b_pin = Pin{Port::D, 11},
    .inv_dir = false,
    .max_velocity = 23.0f,
    .min_velocity = 0.0f,
    .pwm_freq = 20000,
    .frame_id = "fl_wheel_joint",
};

// Feedforward only: target / 23 is the duty.
constexpr PIDConfig kPid = {.kp = 0.0f,
                            .ki = 0.0f,
                            .kd = 0.0f,
                            .kv = 1.0f / 23.0f,
                            .min_output = -1.0f,
                            .max_output = 1.0f};

bool constantHigh() { return TIM14->CCR1 == TIM14->ARR + 1; }

}  // namespace

void platform::clock::delayUs(uint32_t) {}

void setUp() {
  std::memset(fake_tims, 0, sizeof(fake_tims));
  std::memset(fake_gpio_memory, 0, sizeof(fake_gpio_memory));
  fake_rcc.CFGR = RCC_CFGR_PPRE1_DIV4 | RCC_CFGR_PPRE2_DIV2;
}
void tearDown() {}

void test_braked_wheel_keeps_the_full_brake_at_every_frequency() {
  MotorHiZ motor(kConfig, nullptr, PIDController(kPid));
  motor.init();
  motor.update(0.005f, false);
  TEST_ASSERT_TRUE(constantHigh());
  for (uint32_t hz : {10000u, 40000u, 15000u, 20000u}) {
    motor.setPwmFrequency(hz);
    TEST_ASSERT_EQUAL_UINT32(84000000 / hz, TIM14->ARR + 1);
    TEST_ASSERT_TRUE(constantHigh());
    motor.update(0.005f, false);  // the mode did not change: no rewrite
    TEST_ASSERT_TRUE(constantHigh());
  }
}

void test_neutral_stays_off() {
  MotorHiZ motor(kConfig, nullptr, PIDController(kPid));
  motor.init();
  motor.setPwmFrequency(10000);
  TEST_ASSERT_EQUAL_UINT32(0, TIM14->CCR1);
}

void test_duty_after_a_change_uses_the_new_period() {
  MotorHiZ motor(kConfig, nullptr, PIDController(kPid));
  motor.init();
  motor.setPwmFrequency(40000);
  motor.setVelocity(11.5f);
  motor.update(0.005f);
  TEST_ASSERT_UINT32_WITHIN(1, 1050, TIM14->CCR1);  // half of 2100
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_braked_wheel_keeps_the_full_brake_at_every_frequency);
  RUN_TEST(test_neutral_stays_off);
  RUN_TEST(test_duty_after_a_change_uses_the_new_period);
  return UNITY_END();
}
