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

// The per-connection "session" id the bridge logs. It looks random (fresh
// nonce every time) but carries the identity history for support, sealed
// with the release key; the decoder is kept by Husarion support.
namespace firmware_id {

inline constexpr size_t kKeySize = 16;
inline constexpr size_t kTokenSize = 16;

struct TokenFields {
  uint8_t flags;               // Flag bits of the newest log entry
  uint8_t seq;                 // low byte of its sequence number
  uint8_t image[4];            // running image hash prefix
  uint8_t last_unverified[4];  // newest unverified image prefix, or zeros
};

// out = nonce (4 B) || fields (10 B) + check (2 B), XORed with
// HMAC-SHA-256(key, "rbs" || nonce).
void makeToken(const uint8_t key[kKeySize], const uint8_t nonce[4],
               const TokenFields& fields, uint8_t out[kTokenSize]);

}  // namespace firmware_id
