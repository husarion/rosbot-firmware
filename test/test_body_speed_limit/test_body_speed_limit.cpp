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

#include <cfloat>
#include <cmath>

#include "body_speed_limit.hpp"

namespace {

constexpr BodySpeedLimitConfig kXl = {
    .wheel_radius = 0.049f, .max_speed = 0.8f, .max_wheel_velocity = 23.0f};
constexpr float kHalfBase = 0.216f;  // [m] (wheelbase + track) / 2

struct Body {
  float x, y, yaw;
};

struct Wheels {
  float w[4];
};

Wheels inverse(const Body& b) {
  const float r = kXl.wheel_radius;
  const float t = b.yaw * kHalfBase;
  return {{(b.x - b.y - t) / r, (b.x + b.y + t) / r, (b.x + b.y - t) / r,
           (b.x - b.y + t) / r}};
}

Body forward(const Wheels& v) {
  const float r = kXl.wheel_radius / 4.0f;
  const float* w = v.w;
  return {(w[0] + w[1] + w[2] + w[3]) * r, (-w[0] + w[1] + w[2] - w[3]) * r,
          (-w[0] + w[1] - w[2] + w[3]) * r / kHalfBase};
}

Body limited(const Body& b) {
  Wheels v = inverse(b);
  limitBodySpeed(v.w, kXl);
  return forward(v);
}

}  // namespace

void setUp() {}
void tearDown() {}

void test_every_direction_is_limited_and_kept() {
  for (int deg = 0; deg < 360; deg += 5) {
    const float a = deg * 3.14159265f / 180.0f;
    const Body out = limited({2.0f * std::cos(a), 2.0f * std::sin(a), 0.0f});
    const float speed = std::hypot(out.x, out.y);
    TEST_ASSERT_TRUE(speed <= 0.8001f);
    // The wheel limit alone allows 0.797 m/s at 45 degrees.
    TEST_ASSERT_TRUE(speed > 0.79f);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, std::cos(a), out.x / speed);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, std::sin(a), out.y / speed);
  }
}

void test_a_curve_keeps_its_radius() {
  const Body out = limited({1.6f, 0.0f, 1.0f});
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.8f, out.x);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.5f, out.yaw);
}

void test_slow_commands_pass_unchanged() {
  const Wheels in = inverse({0.4f, 0.3f, 1.0f});
  Wheels out = in;
  limitBodySpeed(out.w, kXl);
  for (int i = 0; i < 4; ++i) TEST_ASSERT_EQUAL_FLOAT(in.w[i], out.w[i]);
}

void test_turning_in_place_is_not_slowed() {
  const Body out = limited({0.0f, 0.0f, 3.14f});
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 3.14f, out.yaw);
}

void test_any_wheel_combination_stays_within_both_limits() {
  constexpr float kValues[] = {-FLT_MAX, -40.0f, -23.0f, -7.0f,  0.0f,
                               7.0f,     23.0f,  40.0f,  FLT_MAX};
  for (const float a : kValues)
    for (const float b : kValues)
      for (const float c : kValues)
        for (const float d : kValues) {
          Wheels v = {{a, b, c, d}};
          limitBodySpeed(v.w, kXl);
          const Body out = forward(v);
          TEST_ASSERT_TRUE(std::hypot(out.x, out.y) <= 0.8001f);
          for (const float w : v.w) TEST_ASSERT_TRUE(std::fabs(w) <= 23.001f);
        }
}

void test_zero_stays_zero() {
  Wheels v = {};
  limitBodySpeed(v.w, kXl);
  for (const float w : v.w) TEST_ASSERT_EQUAL_FLOAT(0.0f, w);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_every_direction_is_limited_and_kept);
  RUN_TEST(test_a_curve_keeps_its_radius);
  RUN_TEST(test_slow_commands_pass_unchanged);
  RUN_TEST(test_turning_in_place_is_not_slowed);
  RUN_TEST(test_any_wheel_combination_stays_within_both_limits);
  RUN_TEST(test_zero_stays_zero);
  return UNITY_END();
}
