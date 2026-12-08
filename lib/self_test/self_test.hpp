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

namespace self_test {

enum class Bor : uint8_t { kSet, kFailed };

struct Result {
  bool image_ok;  // CRC of the flash image matches the one stored in it
  Bor bor;
};

// Start-up checks, called first thing in setup(). The RAM test itself runs
// earlier, in Reset_Handler; a failing RAM never gets here. Sets the BOR
// level to 3 (2.7 V) if it is not, and resets the MCU to apply it, unless
// the last reset was a software one (so a write that does not stick cannot
// loop).
Result run(bool last_reset_software);

}  // namespace self_test
