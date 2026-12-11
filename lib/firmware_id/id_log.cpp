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

#include "id_log.hpp"

#include <cstring>

namespace firmware_id {
namespace {

constexpr uint32_t kMagic = 0x44494252;  // "RBID" little-endian

bool allZero(const uint8_t* p, size_t n) {
  for (size_t i = 0; i < n; ++i) {
    if (p[i] != 0) return false;
  }
  return true;
}

bool erased(const uint8_t* p) {
  for (size_t i = 0; i < sizeof(Entry); ++i) {
    if (p[i] != 0xFF) return false;
  }
  return true;
}

}  // namespace

uint32_t entryCrc(const Entry& e) {
  const auto* p = reinterpret_cast<const uint8_t*>(&e);
  uint32_t crc = 0xFFFFFFFFu;
  for (size_t i = 0; i < offsetof(Entry, crc); ++i) {
    crc ^= p[i];
    for (int j = 0; j < 8; ++j) crc = (crc >> 1) ^ (0xEDB88320u & -(crc & 1u));
  }
  return ~crc;
}

void Log::scan() {
  last_ = nullptr;
  last_unverified_ = nullptr;
  free_ = size_;
  for (size_t off = 0; off + sizeof(Entry) <= size_; off += sizeof(Entry)) {
    const uint8_t* p = base_ + off;
    if (erased(p)) {
      free_ = off;
      return;
    }
    // A slot torn by a power loss fails its CRC and is skipped.
    const auto* e = reinterpret_cast<const Entry*>(p);
    if (e->magic != kMagic || entryCrc(*e) != e->crc) continue;
    last_ = e;
    if (!(e->flags & kVerified)) last_unverified_ = e;
  }
}

bool Log::next(const Observed& now, Entry& out) const {
  out = {};
  out.magic = kMagic;
  std::memcpy(out.image, now.image, kPrefixSize);
  out.flags = now.verified ? kVerified : kSeenUnverified;
  if (now.power_board_flagged) out.flags |= kPowerBoardFlagged;
  if (!allZero(now.power_board, kPrefixSize)) {
    std::memcpy(out.power_board, now.power_board, kPrefixSize);
  }
  if (last_ != nullptr) {
    out.seq = static_cast<uint16_t>(last_->seq + 1);
    out.flags |= last_->flags & (kSeenUnverified | kPowerBoardFlagged);
    if (allZero(out.power_board, kPrefixSize)) {
      std::memcpy(out.power_board, last_->power_board, kPrefixSize);
    }
    if (std::memcmp(out.image, last_->image, kPrefixSize) == 0 &&
        std::memcmp(out.power_board, last_->power_board, kPrefixSize) == 0 &&
        out.flags == last_->flags) {
      return false;
    }
  }
  out.crc = entryCrc(out);
  return true;
}

}  // namespace firmware_id
