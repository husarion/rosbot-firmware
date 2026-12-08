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

#include "self_test_math.hpp"

void setUp() {}
void tearDown() {}

// The STM32 CRC unit's reference value for one word.
void test_crc_of_one_word() {
  const uint32_t word = 0x12345678u;
  TEST_ASSERT_EQUAL_HEX32(0xDF8A8A2Bu, self_test::stm32Crc32(&word, 1));
}

// Same words as cmake/image_crc.py gives 0x6ca51590 for.
void test_crc_matches_post_build_script() {
  const uint32_t words[] = {0u, 0xFFFFFFFFu, 0xDEADBEEFu, 0x08000000u};
  TEST_ASSERT_EQUAL_HEX32(0x6CA51590u, self_test::stm32Crc32(words, 4));
}

void test_crc_of_nothing_is_the_initial_value() {
  TEST_ASSERT_EQUAL_HEX32(0xFFFFFFFFu, self_test::stm32Crc32(nullptr, 0));
}

void test_one_flipped_bit_changes_the_crc() {
  uint32_t words[] = {0x11111111u, 0x22222222u, 0x33333333u};
  const uint32_t good = self_test::stm32Crc32(words, 3);
  words[1] ^= 0x00010000u;
  TEST_ASSERT_NOT_EQUAL(good, self_test::stm32Crc32(words, 3));
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_crc_of_one_word);
  RUN_TEST(test_crc_matches_post_build_script);
  RUN_TEST(test_crc_of_nothing_is_the_initial_value);
  RUN_TEST(test_one_flipped_bit_changes_the_crc);
  return UNITY_END();
}
