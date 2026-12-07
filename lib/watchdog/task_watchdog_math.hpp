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

#include <atomic>
#include <cstddef>
#include <cstdint>

namespace task_watchdog {

struct Slot {
  const char* name = nullptr;
  uint32_t max_gap_ms = 0;
  std::atomic<uint32_t> last_ms{0};
};

// The supervisor runs at the highest priority, so no monitored task can
// feed between its clock read and this scan: last_ms <= now_ms holds.
inline const Slot* findStalled(const Slot* slots, size_t count,
                               uint32_t now_ms) {
  for (size_t i = 0; i < count; ++i) {
    const uint32_t gap =
        now_ms - slots[i].last_ms.load(std::memory_order_relaxed);
    if (gap > slots[i].max_gap_ms) return &slots[i];
  }
  return nullptr;
}

}  // namespace task_watchdog
