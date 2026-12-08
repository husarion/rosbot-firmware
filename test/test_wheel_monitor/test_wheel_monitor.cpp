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

#include <cmath>

#include "wheel_monitor.hpp"

namespace {
constexpr WheelMonitorConfig kCfg = {
    .stall_duty = 0.6f,
    .stall_velocity = 1.0f,
    .reverse_duty = 0.5f,
    .reverse_velocity = 2.0f,
    .overspeed_velocity = 45.0f,
    .stall_trip_ms = 500,
    .encoder_trip_ms = 100,
    .overcurrent = 2.0f,
    .overcurrent_trip_ms = 3000,
};

// Feeds the same sample every 5 ms (the control period) from t=0 to end_ms
// and returns the first fault reported.
WheelFault run(WheelMonitor& m, float duty, float velocity, uint32_t end_ms,
               uint32_t start_ms = 0, float current = NAN) {
  for (uint32_t t = start_ms; t <= end_ms; t += 5) {
    const WheelFault f = m.update(duty, velocity, current, t);
    if (f != WheelFault::kNone) return f;
  }
  return WheelFault::kNone;
}
}  // namespace

void setUp() {}
void tearDown() {}

void test_normal_driving_never_trips() {
  WheelMonitor m(kCfg);
  TEST_ASSERT_EQUAL(WheelFault::kNone, run(m, 0.8f, 20.0f, 5000));
  TEST_ASSERT_EQUAL(WheelFault::kNone, run(m, -0.8f, -20.0f, 10000, 5005));
}

void test_stall_trips_after_trip_time() {
  WheelMonitor m(kCfg);
  TEST_ASSERT_EQUAL(WheelFault::kNone, run(m, 1.0f, 0.0f, 495));
  TEST_ASSERT_EQUAL(WheelFault::kStall, m.update(1.0f, 0.0f, NAN, 500));
}

void test_short_stall_is_forgiven() {
  WheelMonitor m(kCfg);
  run(m, 1.0f, 0.0f, 400);
  m.update(0.7f, 5.0f, NAN, 405);  // wheel got going
  TEST_ASSERT_EQUAL(WheelFault::kNone, run(m, 1.0f, 0.0f, 900, 410));
}

void test_dead_zone_boost_is_not_a_stall() {
  WheelMonitor m(kCfg);
  TEST_ASSERT_EQUAL(WheelFault::kNone, run(m, 0.35f, 0.0f, 5000));
}

void test_reverse_trips_after_encoder_trip_time() {
  WheelMonitor m(kCfg);
  TEST_ASSERT_EQUAL(WheelFault::kNone, run(m, 1.0f, -20.0f, 95));
  TEST_ASSERT_EQUAL(WheelFault::kReverse, m.update(1.0f, -20.0f, NAN, 100));
}

void test_braking_against_motion_is_not_reverse() {
  WheelMonitor m(kCfg);
  // max_brake_output (0.3) caps same-direction braking below reverse_duty.
  TEST_ASSERT_EQUAL(WheelFault::kNone, run(m, -0.3f, 20.0f, 5000));
}

void test_overspeed_trips_even_without_power() {
  WheelMonitor m(kCfg);
  TEST_ASSERT_EQUAL(WheelFault::kOverspeed, run(m, 0.0f, 60.0f, 1000));
}

void test_nan_velocity_does_not_trip() {
  WheelMonitor m(kCfg);
  TEST_ASSERT_EQUAL(WheelFault::kNone, run(m, 0.0f, NAN, 5000));
}

void test_reset_restarts_the_timer() {
  WheelMonitor m(kCfg);
  run(m, 1.0f, 0.0f, 400);
  m.reset();
  TEST_ASSERT_EQUAL(WheelFault::kNone, run(m, 1.0f, 0.0f, 900, 405));
}

void test_clock_wrap() {
  WheelMonitor m(kCfg);
  TEST_ASSERT_EQUAL(WheelFault::kNone, m.update(1.0f, 0.0f, NAN, 0xFFFFFF00u));
  TEST_ASSERT_EQUAL(WheelFault::kNone, m.update(1.0f, 0.0f, NAN, 0x00000010u));
  TEST_ASSERT_EQUAL(WheelFault::kStall, m.update(1.0f, 0.0f, NAN, 0x00000200u));
}

void test_overcurrent_trips_after_trip_time() {
  WheelMonitor m(kCfg);
  TEST_ASSERT_EQUAL(WheelFault::kNone, run(m, 1.0f, 5.0f, 2995, 0, 2.3f));
  TEST_ASSERT_EQUAL(WheelFault::kOvercurrent, m.update(1.0f, 5.0f, 2.3f, 3000));
}

void test_overcurrent_counts_either_direction() {
  WheelMonitor m(kCfg);
  TEST_ASSERT_EQUAL(WheelFault::kOvercurrent,
                    run(m, -1.0f, -5.0f, 3000, 0, -2.3f));
}

void test_current_below_limit_never_trips() {
  WheelMonitor m(kCfg);
  TEST_ASSERT_EQUAL(WheelFault::kNone, run(m, 0.9f, 10.0f, 10000, 0, 1.9f));
}

void test_short_overcurrent_is_forgiven() {
  WheelMonitor m(kCfg);
  run(m, 1.0f, 5.0f, 2500, 0, 2.3f);
  m.update(1.0f, 5.0f, 1.5f, 2505);
  TEST_ASSERT_EQUAL(WheelFault::kNone, run(m, 1.0f, 5.0f, 5000, 2510, 2.3f));
}

void test_blocked_wheel_reports_stall_first() {
  WheelMonitor m(kCfg);
  TEST_ASSERT_EQUAL(WheelFault::kStall, run(m, 1.0f, 0.0f, 5000, 0, 2.3f));
}

void test_overcurrent_disabled_when_zero() {
  WheelMonitorConfig cfg = kCfg;
  cfg.overcurrent = 0.0f;
  WheelMonitor m(cfg);
  TEST_ASSERT_EQUAL(WheelFault::kNone, run(m, 1.0f, 5.0f, 10000, 0, 5.0f));
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_normal_driving_never_trips);
  RUN_TEST(test_stall_trips_after_trip_time);
  RUN_TEST(test_short_stall_is_forgiven);
  RUN_TEST(test_dead_zone_boost_is_not_a_stall);
  RUN_TEST(test_reverse_trips_after_encoder_trip_time);
  RUN_TEST(test_braking_against_motion_is_not_reverse);
  RUN_TEST(test_overspeed_trips_even_without_power);
  RUN_TEST(test_nan_velocity_does_not_trip);
  RUN_TEST(test_reset_restarts_the_timer);
  RUN_TEST(test_clock_wrap);
  RUN_TEST(test_overcurrent_trips_after_trip_time);
  RUN_TEST(test_overcurrent_counts_either_direction);
  RUN_TEST(test_current_below_limit_never_trips);
  RUN_TEST(test_short_overcurrent_is_forgiven);
  RUN_TEST(test_blocked_wheel_reports_stall_first);
  RUN_TEST(test_overcurrent_disabled_when_zero);
  return UNITY_END();
}
