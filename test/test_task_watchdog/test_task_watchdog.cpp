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

#include "task_watchdog_math.hpp"

using task_watchdog::findStalled;
using task_watchdog::Slot;

namespace {
Slot slots[2];

void reset(uint32_t last_ms) {
  slots[0].name = "MotorControl";
  slots[0].max_gap_ms = 100;
  slots[0].last_ms = last_ms;
  slots[1].name = "Link";
  slots[1].max_gap_ms = 500;
  slots[1].last_ms = last_ms;
}
}  // namespace

void setUp() { reset(1000); }
void tearDown() {}

void test_no_stall_within_deadline() {
  TEST_ASSERT_NULL(findStalled(slots, 2, 1100));
}

void test_gap_over_deadline_is_a_stall() {
  TEST_ASSERT_EQUAL_PTR(&slots[0], findStalled(slots, 2, 1101));
}

void test_each_task_has_its_own_deadline() {
  slots[0].last_ms = 1450;
  TEST_ASSERT_NULL(findStalled(slots, 2, 1500));
  TEST_ASSERT_EQUAL_PTR(&slots[1], findStalled(slots, 2, 1501));
}

void test_clock_wrap_is_not_a_stall() {
  reset(0xFFFFFFF0u);
  TEST_ASSERT_NULL(findStalled(slots, 2, 0x00000050u));
}

void test_no_tasks_never_stalls() {
  TEST_ASSERT_NULL(findStalled(slots, 0, 0xFFFFFFFFu));
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_no_stall_within_deadline);
  RUN_TEST(test_gap_over_deadline_is_a_stall);
  RUN_TEST(test_each_task_has_its_own_deadline);
  RUN_TEST(test_clock_wrap_is_not_a_stall);
  RUN_TEST(test_no_tasks_never_stalls);
  return UNITY_END();
}
