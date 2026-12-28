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

namespace firmware_id {

inline constexpr size_t kDigestSize = 32;

// FIPS 180-4 SHA-256.
class Sha256 {
 public:
  Sha256() { reset(); }
  void reset();
  void update(const void* data, size_t len);
  // Leaves the object unusable until reset(); copy it first to keep going.
  void finish(uint8_t out[kDigestSize]);

 private:
  void block(const uint8_t* p);

  uint32_t h_[8];
  uint8_t buf_[64];
  uint64_t total_ = 0;
  size_t used_ = 0;
};

// RFC 2104 HMAC-SHA-256, key up to 64 bytes.
void hmacSha256(const uint8_t* key, size_t key_len, const void* msg,
                size_t msg_len, uint8_t out[kDigestSize]);

}  // namespace firmware_id
