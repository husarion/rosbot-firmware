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

// Hardware-free apart from the driver pins, which these tests leave out.
#include "motor_array.cpp"
#include "motor_supply_monitor.hpp"

namespace {

uint32_t s_micros = 0;

struct FakeMotor : MotorInterface {
  float target = 0.0f;
  bool moving = false;
  float speed = 0.0f;
  uint32_t pwm_hz = 0;

  void init() override {}
  void update(float, bool move) override {
    if (!move) brake();
    moving = move && target != 0.0f;
  }
  void reset() override { brake(); }
  void setVelocity(float vel) override { target = vel; }
  void brake() override { target = 0.0f; }
  void setNeutral() override { brake(); }
  void setPwmFrequency(uint32_t hz) override { pwm_hz = hz; }
  MotorData getData() const override {
    MotorData d;
    d.velocity = speed;
    d.target_velocity = target;
    return d;
  }
  const char* name() const override { return "fake"; }
};

constexpr WheelMonitorConfig kMonitor = {.stall_duty = 0.6f,
                                         .stall_velocity = 1.0f,
                                         .reverse_duty = 0.5f,
                                         .reverse_velocity = 2.0f,
                                         .overspeed_velocity = 30.0f,
                                         .stall_trip_ms = 500,
                                         .encoder_trip_ms = 100};
constexpr float kZero[4] = {};
constexpr float kDrive[4] = {5.0f, 5.0f, 5.0f, 5.0f};
constexpr BodySpeedLimitConfig kLimit = {
    .wheel_radius = 0.049f, .max_speed = 0.8f, .max_wheel_velocity = 23.0f};
constexpr float kOneWheel[4] = {0.0f, 0.0f, 0.0f, 0.1f};

struct Rig {
  FakeMotor m[4];
  MotorInterface* ptrs[4] = {&m[0], &m[1], &m[2], &m[3]};
  MotorArray array;

  explicit Rig(const BodySpeedLimitConfig& limit = {})
      : array(ptrs, kMonitor, {}, limit) {
    array.init();
  }

  // 200 Hz control task, with a 100 Hz command stream unless cmd is null.
  void run(uint32_t ms, const float* cmd) {
    for (uint32_t t = 0; t < ms; t += 5) {
      if (cmd != nullptr && t % 10 == 0) array.setVelocities(cmd);
      s_micros += 5000;
      array.update();
    }
  }
  bool moving() const {
    return m[0].moving || m[1].moving || m[2].moving || m[3].moving;
  }
};

}  // namespace

uint32_t platform::clock::counterUs() { return s_micros; }
void platform::clock::delayUs(uint32_t) {}
UBaseType_t testEnterCritical() { return 0; }
void testExitCritical(UBaseType_t) {}

void setUp() {}
void tearDown() {}

void test_boot_needs_a_zero_command_first() {
  Rig r;
  r.run(1000, kDrive);
  TEST_ASSERT_FALSE(r.moving());
  TEST_ASSERT_TRUE(r.array.isCommandRefused());
  r.run(10, kZero);
  TEST_ASSERT_FALSE(r.array.isCommandRefused());
  r.run(50, kDrive);
  TEST_ASSERT_TRUE(r.moving());
}

void test_idle_boot_reports_nothing() {
  Rig r;
  r.run(1000, nullptr);
  TEST_ASSERT_FALSE(r.array.isCommandRefused());
  TEST_ASSERT_FALSE(r.array.hasFault());
}

void test_link_return_does_not_restart_the_wheels() {
  Rig r;
  r.run(20, kZero);
  r.run(500, kDrive);
  TEST_ASSERT_TRUE(r.moving());
  r.run(MotorArray::WATCHDOG_TIMEOUT_MS + 10, nullptr);
  TEST_ASSERT_FALSE(r.moving());
  r.run(2000, kDrive);
  TEST_ASSERT_FALSE(r.moving());
  TEST_ASSERT_TRUE(r.array.isCommandRefused());
  r.run(10, kZero);
  r.run(50, kDrive);
  TEST_ASSERT_TRUE(r.moving());
}

void test_a_gap_below_the_timeout_keeps_driving() {
  Rig r;
  r.run(20, kZero);
  r.run(100, kDrive);
  r.run(MotorArray::WATCHDOG_TIMEOUT_MS - 10, nullptr);
  TEST_ASSERT_TRUE(r.moving());
  r.run(50, kDrive);
  TEST_ASSERT_TRUE(r.moving());
}

void test_a_late_command_that_beats_the_control_task_is_refused() {
  Rig r;
  r.run(20, kZero);
  r.run(100, kDrive);
  s_micros += (MotorArray::WATCHDOG_TIMEOUT_MS + 5) * 1000;
  r.array.setVelocities(kDrive);
  r.array.update();
  TEST_ASSERT_FALSE(r.moving());
}

void test_one_turning_wheel_is_not_a_zero_command() {
  Rig r;
  r.run(100, kOneWheel);
  r.run(100, kDrive);
  TEST_ASSERT_FALSE(r.moving());
}

void test_a_raw_wheel_command_is_limited() {
  constexpr float kFast[4] = {23.0f, 23.0f, 23.0f, 23.0f};
  Rig r(kLimit);
  r.run(20, kZero);
  r.array.setVelocities(kFast);
  for (const auto& m : r.m) TEST_ASSERT_FLOAT_WITHIN(0.01f, 16.33f, m.target);
}

void test_no_limit_by_default() {
  constexpr float kFast[4] = {30.0f, 29.0f, 28.0f, 27.0f};
  Rig r;
  r.array.setVelocities(kFast);
  for (int i = 0; i < 4; ++i) TEST_ASSERT_EQUAL_FLOAT(kFast[i], r.m[i].target);
}

void test_power_off_lock_holds_until_reset() {
  Rig r;
  r.run(20, kZero);
  r.run(100, kDrive);
  TEST_ASSERT_TRUE(r.moving());
  r.array.lockForPowerOff();
  r.run(5, nullptr);
  TEST_ASSERT_FALSE(r.moving());
  r.run(1000, kDrive);
  TEST_ASSERT_FALSE(r.moving());
  r.run(20, kZero);
  r.run(100, kDrive);
  TEST_ASSERT_FALSE(r.moving());
  TEST_ASSERT_FALSE(r.array.hasFault());
}

void test_battery_lock_needs_a_zero_command_after_release() {
  Rig r;
  r.run(20, kZero);
  r.run(100, kDrive);
  r.array.setBatteryLock(true);
  r.run(5, nullptr);
  TEST_ASSERT_FALSE(r.moving());
  r.run(20, kZero);
  r.run(1000, kDrive);
  TEST_ASSERT_FALSE(r.moving());
  TEST_ASSERT_FALSE(r.array.hasFault());
  r.array.setBatteryLock(false);
  r.run(1000, kDrive);
  TEST_ASSERT_FALSE(r.moving());
  r.run(20, kZero);
  r.run(100, kDrive);
  TEST_ASSERT_TRUE(r.moving());
}

// The rail drops for `ms` with the drive command still coming, then returns.
void supplyDip(Rig& r, MotorSupplyMonitor& supply, float volts, uint32_t ms) {
  for (uint32_t t = 0; t < ms; t += 5) {
    r.array.setSupplyLock(supply.update(volts));
    r.run(5, kDrive);
  }
}

void test_a_short_supply_loss_needs_a_zero_command() {
  Rig r;
  MotorSupplyMonitor supply;
  r.run(20, kZero);
  supplyDip(r, supply, 12.0f, 100);
  TEST_ASSERT_TRUE(r.moving());
  supplyDip(r, supply, 0.0f, 10);
  TEST_ASSERT_FALSE(r.moving());
  TEST_ASSERT_TRUE(r.array.isLockedForSupply());
  supplyDip(r, supply, 12.0f, 1000);
  TEST_ASSERT_FALSE(r.array.isLockedForSupply());
  TEST_ASSERT_FALSE(r.moving());
  TEST_ASSERT_TRUE(r.array.isCommandRefused());
  TEST_ASSERT_FALSE(r.array.hasFault());
  r.run(20, kZero);
  supplyDip(r, supply, 12.0f, 100);
  TEST_ASSERT_TRUE(r.moving());
}

void test_a_zero_command_during_the_supply_loss_does_not_unlock() {
  Rig r;
  MotorSupplyMonitor supply;
  r.run(20, kZero);
  supplyDip(r, supply, 12.0f, 100);
  supplyDip(r, supply, 0.0f, 100);
  r.run(20, kZero);
  supplyDip(r, supply, 12.0f, 1000);
  TEST_ASSERT_FALSE(r.moving());
}

void test_battery_sag_and_one_bad_sample_keep_driving() {
  Rig r;
  MotorSupplyMonitor supply;
  r.run(20, kZero);
  supplyDip(r, supply, 12.0f, 100);
  supplyDip(r, supply, 6.5f, 1000);
  supplyDip(r, supply, 0.0f, 5);
  supplyDip(r, supply, 12.0f, 100);
  TEST_ASSERT_TRUE(r.moving());
}

void test_supply_hysteresis() {
  MotorSupplyMonitor supply;
  TEST_ASSERT_FALSE(supply.update(12.0f));
  TEST_ASSERT_FALSE(supply.update(5.9f));
  TEST_ASSERT_TRUE(supply.update(5.9f));
  TEST_ASSERT_TRUE(supply.update(6.9f));
  TEST_ASSERT_FALSE(supply.update(7.1f));
  TEST_ASSERT_FALSE(supply.update(6.1f));
}

void test_supply_may_come_up_within_2_s_of_boot() {
  MotorSupplyMonitor late;
  for (int i = 0; i < 399; ++i) TEST_ASSERT_FALSE(late.update(0.0f));
  TEST_ASSERT_FALSE(late.update(12.0f));
  MotorSupplyMonitor never;
  for (int i = 0; i < 399; ++i) TEST_ASSERT_FALSE(never.update(0.0f));
  TEST_ASSERT_TRUE(never.update(0.0f));
}

void test_power_board_lock_needs_a_zero_command_after_release() {
  Rig r;
  r.run(20, kZero);
  r.run(100, kDrive);
  r.array.setPowerBoardLock(true);
  r.run(5, nullptr);
  TEST_ASSERT_FALSE(r.moving());
  r.run(20, kZero);
  r.run(100, kDrive);
  TEST_ASSERT_FALSE(r.moving());
  r.array.setPowerBoardLock(false);
  r.run(1000, kDrive);
  TEST_ASSERT_FALSE(r.moving());
  r.run(20, kZero);
  r.run(100, kDrive);
  TEST_ASSERT_TRUE(r.moving());
}

void test_pwm_frequency_changes_only_at_rest() {
  Rig r;
  r.run(20, kZero);
  TEST_ASSERT_TRUE(r.array.setPwmFrequency(30000));
  for (const auto& m : r.m) TEST_ASSERT_EQUAL_UINT32(30000, m.pwm_hz);

  r.run(20, kOneWheel);
  TEST_ASSERT_FALSE(r.array.setPwmFrequency(40000));
  r.run(20, kZero);
  r.m[2].speed = -1.0f;  // still coasting
  TEST_ASSERT_FALSE(r.array.setPwmFrequency(40000));
  for (const auto& m : r.m) TEST_ASSERT_EQUAL_UINT32(30000, m.pwm_hz);

  r.m[2].speed = 0.1f;  // resting on an encoder edge
  TEST_ASSERT_TRUE(r.array.setPwmFrequency(40000));
  for (const auto& m : r.m) TEST_ASSERT_EQUAL_UINT32(40000, m.pwm_hz);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_boot_needs_a_zero_command_first);
  RUN_TEST(test_idle_boot_reports_nothing);
  RUN_TEST(test_link_return_does_not_restart_the_wheels);
  RUN_TEST(test_a_gap_below_the_timeout_keeps_driving);
  RUN_TEST(test_a_late_command_that_beats_the_control_task_is_refused);
  RUN_TEST(test_one_turning_wheel_is_not_a_zero_command);
  RUN_TEST(test_a_raw_wheel_command_is_limited);
  RUN_TEST(test_no_limit_by_default);
  RUN_TEST(test_power_off_lock_holds_until_reset);
  RUN_TEST(test_battery_lock_needs_a_zero_command_after_release);
  RUN_TEST(test_a_short_supply_loss_needs_a_zero_command);
  RUN_TEST(test_a_zero_command_during_the_supply_loss_does_not_unlock);
  RUN_TEST(test_battery_sag_and_one_bad_sample_keep_driving);
  RUN_TEST(test_supply_hysteresis);
  RUN_TEST(test_supply_may_come_up_within_2_s_of_boot);
  RUN_TEST(test_power_board_lock_needs_a_zero_command_after_release);
  RUN_TEST(test_pwm_frequency_changes_only_at_rest);
  return UNITY_END();
}
