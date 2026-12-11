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

#include "firmware_id.hpp"

#include <stm32f4xx_hal.h>

#include <cstring>

#include "id_log.hpp"

// Filled by cmake/image_crc.py after the link: release key, then the tag.
// volatile, or the compiler would read the zeros it was initialised with.
extern "C" {
__attribute__((section(".image_id"), used))
const volatile uint8_t g_image_id[16 + 32] = {};
extern const uint32_t _image_crc;
}

namespace firmware_id {
namespace {

constexpr uint32_t kLogAddr = 0x080C0000;  // sector 10
constexpr uint32_t kLogSector = FLASH_SECTOR_10;
constexpr size_t kLogSize = 128 * 1024;

uint8_t s_sha[kDigestSize];
uint8_t s_key[kKeySize];
bool s_verified = false;
uint8_t s_power_board[kPrefixSize] = {};
bool s_power_board_flagged = false;
Log s_log(reinterpret_cast<const uint8_t*>(kLogAddr), kLogSize);

void hashImage() {
  for (size_t i = 0; i < kKeySize; ++i) s_key[i] = g_image_id[i];
  const auto* base = reinterpret_cast<const uint8_t*>(FLASH_BASE);
  const auto* tag = const_cast<const uint8_t*>(&g_image_id[kKeySize]);
  const auto* end = reinterpret_cast<const uint8_t*>(&_image_crc + 1);

  Sha256 h;
  h.update(base, static_cast<size_t>(tag - base));
  Sha256 before_tag = h;
  uint8_t digest[kDigestSize];
  before_tag.finish(digest);
  h.update(tag, static_cast<size_t>(end - tag));
  h.finish(s_sha);

  bool key_set = false;
  for (uint8_t b : s_key) key_set |= b != 0;
  if (!key_set) return;
  uint8_t expected[kDigestSize];
  hmacSha256(s_key, kKeySize, digest, sizeof(digest), expected);
  s_verified = std::memcmp(expected, tag, kDigestSize) == 0;
}

void flashBegin() {
  HAL_FLASH_Unlock();
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
                         FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR |
                         FLASH_FLAG_PGSERR);
}

// Programming 8 words stalls instruction fetch for ~0.1 ms, which is fine
// with the scheduler running; the sector erase (1-3 s) is not.
bool append(const Entry& e) {
  if (s_log.freeOffset() + sizeof(Entry) > kLogSize) return false;
  const auto* words = reinterpret_cast<const uint32_t*>(&e);
  const uint32_t addr = kLogAddr + s_log.freeOffset();
  flashBegin();
  bool ok = true;
  for (size_t w = 0; ok && w < sizeof(Entry) / 4; ++w) {
    ok = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr + 4 * w, words[w]) ==
         HAL_OK;
  }
  HAL_FLASH_Lock();
  s_log.scan();
  return ok;
}

void eraseKeepingLast() {
  Entry keep{};
  const bool had_last = s_log.last() != nullptr;
  if (had_last) keep = *s_log.last();
  flashBegin();
  FLASH_EraseInitTypeDef erase{};
  erase.TypeErase = FLASH_TYPEERASE_SECTORS;
  erase.Sector = kLogSector;
  erase.NbSectors = 1;
  erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;
  uint32_t sector_error = 0;
  HAL_FLASHEx_Erase(&erase, &sector_error);
  HAL_FLASH_Lock();
  s_log.scan();
  if (had_last) append(keep);
}

Observed observed() {
  Observed o{};
  std::memcpy(o.image, s_sha, kPrefixSize);
  o.verified = s_verified;
  std::memcpy(o.power_board, s_power_board, kPrefixSize);
  o.power_board_flagged = s_power_board_flagged;
  return o;
}

uint32_t randomWord() {
  RCC->AHB2ENR |= RCC_AHB2ENR_RNGEN;
  (void)RCC->AHB2ENR;
  RNG->CR |= RNG_CR_RNGEN;
  for (int i = 0; i < 1000; ++i) {
    if (RNG->SR & (RNG_SR_SECS | RNG_SR_CECS)) break;
    if (RNG->SR & RNG_SR_DRDY) return RNG->DR;
  }
  return SysTick->VAL ^ (HAL_GetTick() << 8);
}

}  // namespace

void init() {
  hashImage();
  s_log.scan();
  // Room for the entries a boot can add (image, PB hash, PB flag).
  if (s_log.freeOffset() + 3 * sizeof(Entry) > kLogSize) eraseKeepingLast();
  update();
}

const uint8_t* imageSha256() { return s_sha; }

void setPowerBoardSha256(const uint8_t sha[kDigestSize]) {
  std::memcpy(s_power_board, sha, kPrefixSize);
}

void flagPowerBoard() { s_power_board_flagged = true; }

void update() {
  Entry e;
  if (s_log.next(observed(), e)) append(e);
}

void session(uint8_t out[kTokenSize]) {
  const uint32_t r = randomWord();
  const uint8_t nonce[4] = {
      static_cast<uint8_t>(r), static_cast<uint8_t>(r >> 8),
      static_cast<uint8_t>(r >> 16), static_cast<uint8_t>(r >> 24)};
  TokenFields f{};
  if (const Entry* last = s_log.last()) {
    f.flags = last->flags;
    f.seq = static_cast<uint8_t>(last->seq);
  }
  std::memcpy(f.image, s_sha, sizeof(f.image));
  if (const Entry* u = s_log.lastUnverified()) {
    std::memcpy(f.last_unverified, u->image, sizeof(f.last_unverified));
  }
  makeToken(s_key, nonce, f, out);
}

}  // namespace firmware_id
