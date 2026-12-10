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

#include "motion_detector.hpp"

void setUp() {}
void tearDown() {}

void test_setpoint_alone_is_active() {
  TEST_ASSERT_TRUE(MotionDetector::wheelActive(0.1f, 0.0f));
  TEST_ASSERT_TRUE(MotionDetector::wheelActive(-0.1f, 0.0f));
}

void test_speed_above_threshold_is_active() {
  TEST_ASSERT_TRUE(MotionDetector::wheelActive(0.0f, 0.6f));
  TEST_ASSERT_TRUE(MotionDetector::wheelActive(0.0f, -0.6f));
}

void test_still_wheel_is_not_active() {
  TEST_ASSERT_FALSE(MotionDetector::wheelActive(0.0f, 0.0f));
  TEST_ASSERT_FALSE(MotionDetector::wheelActive(0.0f, 0.4f));
  TEST_ASSERT_FALSE(MotionDetector::wheelActive(0.0f, -0.4f));
  TEST_ASSERT_FALSE(MotionDetector::wheelActive(0.0f, NAN));
}

void test_not_moving_at_boot() {
  MotionDetector m;
  TEST_ASSERT_FALSE(m.update(false, 0));
  TEST_ASSERT_FALSE(m.update(false, 500));
}

void test_moving_at_once() {
  MotionDetector m;
  TEST_ASSERT_FALSE(m.update(false, 10000));
  TEST_ASSERT_TRUE(m.update(true, 10005));
}

void test_hold_after_stop() {
  MotionDetector m;
  for (uint32_t t = 1000; t <= 2000; t += 5)
    TEST_ASSERT_TRUE(m.update(true, t));
  TEST_ASSERT_TRUE(m.update(false, 2005));
  TEST_ASSERT_TRUE(m.update(false, 2999));
  TEST_ASSERT_FALSE(m.update(false, 3000));
  TEST_ASSERT_FALSE(m.update(false, 10000));
}

void test_short_gap_does_not_flicker() {
  MotionDetector m;
  TEST_ASSERT_TRUE(m.update(true, 1000));
  for (uint32_t t = 1005; t < 1800; t += 5)
    TEST_ASSERT_TRUE(m.update(false, t));
  TEST_ASSERT_TRUE(m.update(true, 1800));
  TEST_ASSERT_TRUE(m.update(false, 2700));
}

void test_clock_wrap() {
  MotionDetector m;
  TEST_ASSERT_TRUE(m.update(true, UINT32_MAX - 100));
  TEST_ASSERT_TRUE(m.update(false, 500));
  TEST_ASSERT_FALSE(m.update(false, 1000));
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_setpoint_alone_is_active);
  RUN_TEST(test_speed_above_threshold_is_active);
  RUN_TEST(test_still_wheel_is_not_active);
  RUN_TEST(test_not_moving_at_boot);
  RUN_TEST(test_moving_at_once);
  RUN_TEST(test_hold_after_stop);
  RUN_TEST(test_short_gap_does_not_flicker);
  RUN_TEST(test_clock_wrap);
  return UNITY_END();
}
