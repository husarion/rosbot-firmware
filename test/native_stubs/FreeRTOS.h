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

// Host-test stand-in for the FreeRTOS kernel headers: the critical-section
// hooks call into the test, which can simulate preemption there.

#pragma once

#include <cassert>
#include <cstdint>

#define configASSERT(x) assert(x)

typedef uint32_t UBaseType_t;
typedef struct StreamBufferDef_t* StreamBufferHandle_t;
typedef int32_t BaseType_t;
typedef uint32_t TickType_t;
typedef struct SemaphoreDef_t* SemaphoreHandle_t;

#define pdTRUE ((BaseType_t)1)
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))

// Host tests are single-threaded: every take succeeds.
inline SemaphoreHandle_t xSemaphoreCreateMutex() {
  static uint32_t dummy;
  return reinterpret_cast<SemaphoreHandle_t>(&dummy);
}
inline BaseType_t xSemaphoreTake(SemaphoreHandle_t, TickType_t) {
  return pdTRUE;
}
inline BaseType_t xSemaphoreGive(SemaphoreHandle_t) { return pdTRUE; }

// Defined by the test that needs them.
UBaseType_t testEnterCritical();
void testExitCritical(UBaseType_t mask);

#define taskENTER_CRITICAL_FROM_ISR() testEnterCritical()
#define taskEXIT_CRITICAL_FROM_ISR(mask) testExitCritical(mask)
