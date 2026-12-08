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

#include "task_watchdog.hpp"

#include "device.hpp"
#include "fault.hpp"
#include "task_watchdog_math.hpp"
#include "time_base.hpp"

namespace task_watchdog {

namespace {

// LSI / 32 gives ~1 ms per count. LSI is 17-47 kHz (DS8626, LSI oscillator
// characteristics), so 250 counts fire after 170-470 ms.
constexpr uint32_t kIwdgReload = 250;

Slot s_slots[kMaxTasks];
size_t s_count = 0;
IWDG_HandleTypeDef s_iwdg = {};

void startIwdg() {
  __HAL_DBGMCU_FREEZE_IWDG();
  s_iwdg.Instance = IWDG;
  s_iwdg.Init.Prescaler = IWDG_PRESCALER_32;
  s_iwdg.Init.Reload = kIwdgReload;
  if (HAL_IWDG_Init(&s_iwdg) != HAL_OK) {
    fatalErrorWithCode(kFaultClock, 0, "IWDG");
  }
}

}  // namespace

Id add(const char* name, uint32_t max_gap_ms) {
  configASSERT(s_count < kMaxTasks);
  s_slots[s_count].name = name;
  s_slots[s_count].max_gap_ms = max_gap_ms;
  return static_cast<Id>(s_count++);
}

void feed(Id id) {
  s_slots[id].last_ms.store(time_boot_ms(), std::memory_order_relaxed);
}

void run(TickType_t period) {
  const uint32_t start_ms = time_boot_ms();
  for (size_t i = 0; i < s_count; ++i) {
    s_slots[i].last_ms.store(start_ms, std::memory_order_relaxed);
  }
  startIwdg();

  TickType_t wake_time = xTaskGetTickCount();
  while (true) {
    vTaskDelayUntil(&wake_time, period);
    const Slot* stalled = findStalled(s_slots, s_count, time_boot_ms());
    if (stalled != nullptr) {
      fatalErrorWithCode(kFaultTaskStall, 0, stalled->name);
    }
    HAL_IWDG_Refresh(&s_iwdg);
  }
}

}  // namespace task_watchdog
