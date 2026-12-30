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

#include "led_strip.cpp"

namespace {

struct FakeTransport : Transport {
  uint32_t max_hz = 0;
  int bytes = 0;
  int colour_bytes = 0;  // neither framing nor a zero colour

  bool init() override { return true; }
  void transfer(uint8_t value) override {
    ++bytes;
    if (value != 0x00 && value != 0xFF && value < 0xE0) ++colour_bytes;
  }
  void setMaxHz(uint32_t hz) override { max_hz = hz; }
};

constexpr LedStripConfig kConfig = {
    .num_leds = 18, .swaps = nullptr, .swap_count = 0};
constexpr int kFrameBytes = 4 + 18 * 4 + 4;

}  // namespace

void setUp() {}
void tearDown() {}

void test_clock_changes_before_the_next_frame() {
  FakeTransport t;
  LedStrip strip;
  strip.init(kConfig, &t);
  strip.requestClock(656250);
  TEST_ASSERT_EQUAL_UINT32(0, t.max_hz);
  strip.show();
  TEST_ASSERT_EQUAL_UINT32(656250, t.max_hz);
  TEST_ASSERT_EQUAL_INT(kFrameBytes, t.bytes);
}

void test_off_sends_one_black_frame_and_then_nothing() {
  FakeTransport t;
  LedStrip strip;
  strip.init(kConfig, &t);
  strip.setColor(100, 100, 100);
  strip.requestClock(LedStrip::kClockOff);
  strip.applyClockRequest();
  TEST_ASSERT_EQUAL_INT(kFrameBytes, t.bytes);
  TEST_ASSERT_EQUAL_INT(0, t.colour_bytes);
  for (int i = 0; i < 10; ++i) {
    strip.setColor(100, 100, 100);
    strip.show();
  }
  TEST_ASSERT_EQUAL_INT(kFrameBytes, t.bytes);
}

void test_default_after_off_restores_clock_and_frames() {
  FakeTransport t;
  LedStrip strip;
  strip.init(kConfig, &t);
  strip.requestClock(LedStrip::kClockOff);
  strip.show();
  t = FakeTransport{};
  t.max_hz = 1;
  strip.requestClock(0);
  strip.setColor(100, 100, 100);
  strip.show();
  TEST_ASSERT_EQUAL_UINT32(0, t.max_hz);
  TEST_ASSERT_EQUAL_INT(kFrameBytes, t.bytes);
  TEST_ASSERT_EQUAL_INT(18 * 3, t.colour_bytes);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_clock_changes_before_the_next_frame);
  RUN_TEST(test_off_sends_one_black_frame_and_then_nothing);
  RUN_TEST(test_default_after_off_restores_clock_and_frames);
  return UNITY_END();
}
