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

#pragma once

#include <cstddef>
#include <cstdint>

// Append-only history of the images (and power board images) this MCU has
// run, in its own flash sector. Normal flashing never erases that sector,
// only a mass erase does. Entries are written only when something changed,
// so the sector lasts thousands of reflashes.
namespace firmware_id {

inline constexpr size_t kPrefixSize = 8;

enum Flag : uint8_t {
  kVerified = 1,           // this image carried a valid release tag
  kSeenUnverified = 2,     // sticky: this or an earlier image had none
  kPowerBoardFlagged = 4,  // sticky: the host saw a power board image
                           // that is not a release
};

struct Entry {
  uint32_t magic;
  uint16_t seq;
  uint8_t flags;
  uint8_t reserved;
  uint8_t image[kPrefixSize];
  uint8_t power_board[kPrefixSize];  // all zero until the PB reported one
  uint32_t reserved2;
  uint32_t crc;
};
static_assert(sizeof(Entry) == 32, "one flash slot");

struct Observed {
  uint8_t image[kPrefixSize];
  bool verified;
  uint8_t power_board[kPrefixSize];  // all zero: not reported (yet)
  bool power_board_flagged;
};

class Log {
 public:
  Log(const uint8_t* base, size_t size) : base_(base), size_(size) {}

  void scan();
  const Entry* last() const { return last_; }
  const Entry* lastUnverified() const { return last_unverified_; }
  // Offset of the next free slot, or size() when the sector is full.
  size_t freeOffset() const { return free_; }
  size_t size() const { return size_; }

  // The entry to append for what this boot observed; false when the newest
  // entry already says the same. A power board hash of all zeros keeps the
  // previous one.
  bool next(const Observed& now, Entry& out) const;

 private:
  const uint8_t* base_;
  size_t size_;
  const Entry* last_ = nullptr;
  const Entry* last_unverified_ = nullptr;
  size_t free_ = 0;
};

uint32_t entryCrc(const Entry& e);

}  // namespace firmware_id
