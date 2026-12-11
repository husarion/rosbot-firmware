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

#include <cstdint>

#include "sha256.hpp"
#include "support_token.hpp"

// Which image runs on this MCU (SHA-256 of the whole .bin) and the history
// in flash sector 10 that support reads through the session token. See
// ARCHITECTURE.md "Firmware identity".
namespace firmware_id {

// Before the scheduler: hashes the image, checks its release tag and
// appends to the history (erasing a full sector first). ~0.1 s.
void init();

const uint8_t* imageSha256();

// From the link task only. Recorded in the history at the next update().
void setPowerBoardSha256(const uint8_t sha[kDigestSize]);
void flagPowerBoard();
void update();

// A fresh token each call (new nonce).
void session(uint8_t out[kTokenSize]);

}  // namespace firmware_id
