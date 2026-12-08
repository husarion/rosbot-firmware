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

#include "freertos.hpp"

// Hardware watchdog (IWDG) fed by a supervisor task only while every
// registered task keeps feeding it. A task that misses its deadline gets a
// fatalError (PWM stopped at once, task name kept for diagnostics); a
// supervisor that cannot run at all lets the IWDG reset the MCU.
namespace task_watchdog {

using Id = uint8_t;

inline constexpr size_t kMaxTasks = 4;

// Call before the scheduler starts.
Id add(const char* name, uint32_t max_gap_ms);

void feed(Id id);

// Body of the supervisor task, which must have the highest priority. Starts
// the IWDG, so call it only after every long blocking boot step (IMU
// calibration window, flash sector erase) is done.
[[noreturn]] void run(TickType_t period);

}  // namespace task_watchdog
