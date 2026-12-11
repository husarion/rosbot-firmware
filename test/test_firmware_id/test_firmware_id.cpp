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
#include <string>

#include "../../lib/firmware_id/id_log.cpp"
#include "../../lib/firmware_id/sha256.cpp"
#include "../../lib/firmware_id/support_token.cpp"

using namespace firmware_id;

void setUp() {}
void tearDown() {}

namespace {

std::string hex(const uint8_t* p, size_t n) {
  static const char* d = "0123456789abcdef";
  std::string s;
  for (size_t i = 0; i < n; ++i) {
    s += d[p[i] >> 4];
    s += d[p[i] & 15];
  }
  return s;
}

std::string sha(const void* data, size_t len) {
  Sha256 h;
  h.update(data, len);
  uint8_t out[kDigestSize];
  h.finish(out);
  return hex(out, sizeof(out));
}

Observed observed(uint8_t image, bool verified, uint8_t pb = 0,
                  bool pb_flagged = false) {
  Observed o{};
  std::memset(o.image, image, kPrefixSize);
  o.verified = verified;
  std::memset(o.power_board, pb, kPrefixSize);
  o.power_board_flagged = pb_flagged;
  return o;
}

struct Sector {
  uint8_t bytes[4 * sizeof(Entry)];
  Sector() { std::memset(bytes, 0xFF, sizeof(bytes)); }
  // Appends what next() asks for; false when it asked for nothing.
  bool boot(const Observed& o) {
    Log log(bytes, sizeof(bytes));
    log.scan();
    Entry e;
    if (!log.next(o, e)) return false;
    std::memcpy(bytes + log.freeOffset(), &e, sizeof(e));
    return true;
  }
  Log scanned() {
    Log log(bytes, sizeof(bytes));
    log.scan();
    return log;
  }
};

}  // namespace

void test_sha256_known_answers() {
  TEST_ASSERT_EQUAL_STRING(
      "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855",
      sha("", 0).c_str());
  TEST_ASSERT_EQUAL_STRING(
      "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad",
      sha("abc", 3).c_str());
}

// Python: hashlib.sha256(bytes(i & 0xff for i in range(1000))), fed here in
// uneven pieces to cross the 64-byte block boundaries.
void test_sha256_streaming_matches_one_shot() {
  uint8_t data[1000];
  for (size_t i = 0; i < sizeof(data); ++i) data[i] = static_cast<uint8_t>(i);
  Sha256 h;
  for (size_t off = 0, step = 1; off < sizeof(data); off += step, step += 7) {
    h.update(data + off, std::min(step, sizeof(data) - off));
  }
  uint8_t out[kDigestSize];
  h.finish(out);
  TEST_ASSERT_EQUAL_STRING(
      "a8af099bf2e878609558dbf69d8f88f4a31040a8cf84b549a0cfa912f12ffc3f",
      hex(out, sizeof(out)).c_str());
}

// RFC 4231 test case 2.
void test_hmac_sha256_rfc4231() {
  const char* key = "Jefe";
  const char* msg = "what do ya want for nothing?";
  uint8_t out[kDigestSize];
  hmacSha256(reinterpret_cast<const uint8_t*>(key), 4, msg, std::strlen(msg),
             out);
  TEST_ASSERT_EQUAL_STRING(
      "5bdcc146bf60754e6a042426089575c75a003f089d2739839dec58b964ec3843",
      hex(out, sizeof(out)).c_str());
}

// Reference from Python hmac; support/tools/decode_session.py decodes it.
void test_token_matches_reference() {
  uint8_t key[kKeySize];
  for (size_t i = 0; i < kKeySize; ++i) key[i] = static_cast<uint8_t>(i);
  const uint8_t nonce[4] = {1, 2, 3, 4};
  const TokenFields f = {
      3, 7, {0xaa, 0xbb, 0xcc, 0xdd}, {0x11, 0x22, 0x33, 0x44}};
  uint8_t out[kTokenSize];
  makeToken(key, nonce, f, out);
  TEST_ASSERT_EQUAL_STRING("0102030445029d7f36883342c746b832",
                           hex(out, sizeof(out)).c_str());
}

void test_first_boot_writes_one_entry() {
  Sector s;
  TEST_ASSERT_TRUE(s.boot(observed(1, true)));
  Log log = s.scanned();
  TEST_ASSERT_NOT_NULL(log.last());
  TEST_ASSERT_EQUAL_UINT8(kVerified, log.last()->flags);
  TEST_ASSERT_NULL(log.lastUnverified());
  TEST_ASSERT_EQUAL(sizeof(Entry), log.freeOffset());
}

void test_same_image_writes_nothing() {
  Sector s;
  s.boot(observed(1, true));
  TEST_ASSERT_FALSE(s.boot(observed(1, true)));
}

void test_unverified_image_sticks_after_reflashing_a_release() {
  Sector s;
  s.boot(observed(1, true));
  s.boot(observed(2, false));
  s.boot(observed(1, true));
  Log log = s.scanned();
  TEST_ASSERT_EQUAL_UINT8(kVerified | kSeenUnverified, log.last()->flags);
  TEST_ASSERT_EQUAL_UINT16(2, log.last()->seq);
  TEST_ASSERT_EQUAL_UINT8(2, log.lastUnverified()->image[0]);
}

void test_power_board_hash_is_kept_when_not_reported() {
  Sector s;
  s.boot(observed(1, true, 9));
  TEST_ASSERT_FALSE(s.boot(observed(1, true, 0)));
  TEST_ASSERT_EQUAL_UINT8(9, s.scanned().last()->power_board[0]);
  TEST_ASSERT_TRUE(s.boot(observed(1, true, 8)));
}

void test_power_board_flag_sticks() {
  Sector s;
  s.boot(observed(1, true, 9));
  s.boot(observed(1, true, 9, true));
  s.boot(observed(1, true, 7));
  TEST_ASSERT_TRUE(s.scanned().last()->flags & kPowerBoardFlagged);
}

void test_torn_slot_is_skipped() {
  Sector s;
  s.boot(observed(1, true));
  s.boot(observed(2, false));
  s.bytes[sizeof(Entry) + 9] ^= 0x01;  // corrupt the second entry
  Log log = s.scanned();
  TEST_ASSERT_EQUAL_UINT8(1, log.last()->image[0]);
  TEST_ASSERT_NULL(log.lastUnverified());
  TEST_ASSERT_EQUAL(2 * sizeof(Entry), log.freeOffset());
}

void test_full_sector_reports_no_free_slot() {
  Sector s;
  for (uint8_t i = 1; i <= 4; ++i) s.boot(observed(i, true));
  TEST_ASSERT_EQUAL(sizeof(s.bytes), s.scanned().freeOffset());
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_sha256_known_answers);
  RUN_TEST(test_sha256_streaming_matches_one_shot);
  RUN_TEST(test_hmac_sha256_rfc4231);
  RUN_TEST(test_token_matches_reference);
  RUN_TEST(test_first_boot_writes_one_entry);
  RUN_TEST(test_same_image_writes_nothing);
  RUN_TEST(test_unverified_image_sticks_after_reflashing_a_release);
  RUN_TEST(test_power_board_hash_is_kept_when_not_reported);
  RUN_TEST(test_power_board_flag_sticks);
  RUN_TEST(test_torn_slot_is_skipped);
  RUN_TEST(test_full_sector_reports_no_free_slot);
  return UNITY_END();
}
