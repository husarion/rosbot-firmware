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

#include "support_token.hpp"

#include <cstring>

#include "sha256.hpp"

namespace firmware_id {

void makeToken(const uint8_t key[kKeySize], const uint8_t nonce[4],
               const TokenFields& fields, uint8_t out[kTokenSize]) {
  uint8_t plain[12];
  plain[0] = fields.flags;
  plain[1] = fields.seq;
  std::memcpy(plain + 2, fields.image, 4);
  std::memcpy(plain + 6, fields.last_unverified, 4);
  plain[10] = 0x5A;
  plain[11] = 0xC3;

  uint8_t label[7] = {'r', 'b', 's', nonce[0], nonce[1], nonce[2], nonce[3]};
  uint8_t stream[kDigestSize];
  hmacSha256(key, kKeySize, label, sizeof(label), stream);

  std::memcpy(out, nonce, 4);
  for (size_t i = 0; i < sizeof(plain); ++i) out[4 + i] = plain[i] ^ stream[i];
}

}  // namespace firmware_id
