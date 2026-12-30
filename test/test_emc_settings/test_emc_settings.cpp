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
#include <initializer_list>

#include "emc_settings.hpp"

using emc::Id;
using emc::Result;

void setUp() {}
void tearDown() {}

namespace {
void expect(Result result, Id id, int32_t value) {
  TEST_ASSERT_EQUAL_INT(static_cast<int>(result),
                        static_cast<int>(emc::check(id, value)));
}
}  // namespace

void test_default_is_always_allowed() {
  for (Id id :
       {Id::kLedSpiHz, Id::kMotorPwmHz, Id::kFanPwmHz, Id::kEdgeSpeed}) {
    expect(Result::kAccepted, id, emc::kDefault);
  }
}

void test_range_limits() {
  const struct {
    Id id;
    int32_t low;
    int32_t high;
  } ranges[] = {{Id::kLedSpiHz, 328125, 5250000},
                {Id::kMotorPwmHz, 10000, 40000},
                {Id::kFanPwmHz, 20000, 40000},
                {Id::kEdgeSpeed, 1, 3}};
  for (const auto& r : ranges) {
    expect(Result::kAccepted, r.id, r.low);
    expect(Result::kAccepted, r.id, r.high);
    if (r.low > 1) expect(Result::kDenied, r.id, r.low - 1);
    expect(Result::kDenied, r.id, r.high + 1);
    expect(Result::kDenied, r.id, -2);
  }
}

void test_only_led_and_fan_have_an_off_value() {
  expect(Result::kAccepted, Id::kLedSpiHz, emc::kOff);
  expect(Result::kAccepted, Id::kFanPwmHz, emc::kOff);
  expect(Result::kDenied, Id::kMotorPwmHz, emc::kOff);
  expect(Result::kDenied, Id::kEdgeSpeed, emc::kOff);
}

void test_unknown_setting() {
  expect(Result::kUnsupported, static_cast<Id>(0), 0);
  expect(Result::kUnsupported, static_cast<Id>(5), 1);
}

void test_wire_floats() {
  int32_t out = 7;
  TEST_ASSERT_TRUE(emc::toInteger(5250000.0f, out));
  TEST_ASSERT_EQUAL_INT32(5250000, out);
  TEST_ASSERT_TRUE(emc::toInteger(-1.0f, out));
  TEST_ASSERT_EQUAL_INT32(-1, out);
  TEST_ASSERT_FALSE(emc::toInteger(20000.5f, out));
  TEST_ASSERT_FALSE(emc::toInteger(NAN, out));
  TEST_ASSERT_FALSE(emc::toInteger(INFINITY, out));
  TEST_ASSERT_FALSE(emc::toInteger(1e12f, out));
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_default_is_always_allowed);
  RUN_TEST(test_range_limits);
  RUN_TEST(test_only_led_and_fan_have_an_off_value);
  RUN_TEST(test_unknown_setting);
  RUN_TEST(test_wire_floats);
  return UNITY_END();
}
