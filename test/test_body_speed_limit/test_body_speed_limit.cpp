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

constexpr float kHalfBase = 0.216f;
constexpr BodySpeedLimitConfig kXl = {.wheel_radius = 0.049f,
                                      .max_speed = 0.8f,
                                      .max_wheel_velocity = 23.0f,
                                      .half_base = kHalfBase,
                                      .max_yaw_rate = 4.0f};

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
  for (const float yaw : {3.14f, -3.14f, 3.99f, -3.99f}) {
    const Body out = limited({0.0f, 0.0f, yaw});
    TEST_ASSERT_FLOAT_WITHIN(0.001f, yaw, out.yaw);
  }
}

void test_turning_in_place_is_limited_both_ways() {
  // 5.2 rad/s is the most the wheel limit alone allows.
  for (const float yaw : {4.5f, 5.2f, 50.0f}) {
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 4.0f, limited({0.0f, 0.0f, yaw}).yaw);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, -4.0f, limited({0.0f, 0.0f, -yaw}).yaw);
  }
}

void test_a_fast_turn_keeps_its_radius() {
  const Body out = limited({0.1f, 0.05f, 4.4f});
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 4.0f, out.yaw);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.1f * 4.0f / 4.4f, out.x);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.05f * 4.0f / 4.4f, out.y);
}

void test_fixed_wheels_turn_faster_than_the_limit() {
  // rosbot_ros: separation 0.248 m x 1.3, radius 0.048 m.
  constexpr float kFixedHalfBase = 0.248f * 1.3f / 2.0f;
  Wheels v = {{-23.0f, 23.0f, -23.0f, 23.0f}};
  limitBodySpeed(v.w, kXl);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 5.25f, v.w[1] * 0.048f / kFixedHalfBase);
}

void test_no_yaw_limit_when_off() {
  BodySpeedLimitConfig cfg = kXl;
  cfg.max_yaw_rate = 0.0f;
  Wheels v = inverse({0.0f, 0.0f, 5.0f});
  limitBodySpeed(v.w, cfg);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 5.0f, forward(v).yaw);
}

void test_any_wheel_combination_stays_within_every_limit() {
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
          TEST_ASSERT_TRUE(std::fabs(out.yaw) <= 4.0001f);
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
  RUN_TEST(test_turning_in_place_is_limited_both_ways);
  RUN_TEST(test_a_fast_turn_keeps_its_radius);
  RUN_TEST(test_fixed_wheels_turn_faster_than_the_limit);
  RUN_TEST(test_no_yaw_limit_when_off);
  RUN_TEST(test_any_wheel_combination_stays_within_every_limit);
  RUN_TEST(test_zero_stays_zero);
  return UNITY_END();
}
