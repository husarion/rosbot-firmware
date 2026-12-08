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

#include "self_test.hpp"

#include "device.hpp"
#include "self_test_math.hpp"

extern "C" {
// Placeholder the post-build step (cmake/image_crc.py) overwrites. volatile:
// the compiler must not fold the placeholder into the comparison.
__attribute__((section(".image_crc"), used))
const volatile uint32_t g_image_crc = 0xFFFFFFFFu;
// Linker symbol: the CRC word, which ends the image.
extern const uint32_t _image_crc;
}

namespace self_test {
namespace {

bool imageOk() {
  RCC->AHB1ENR |= RCC_AHB1ENR_CRCEN;
  (void)RCC->AHB1ENR;
  CRC->CR = CRC_CR_RESET;
  const auto* word = reinterpret_cast<const uint32_t*>(FLASH_BASE);
  const auto* end = &_image_crc;
  while (word < end) CRC->DR = *word++;
  const uint32_t crc = CRC->DR;
  RCC->AHB1ENR &= ~RCC_AHB1ENR_CRCEN;
  return crc == g_image_crc;
}

Bor ensureBorLevel3(bool last_reset_software) {
  if ((FLASH->OPTCR & FLASH_OPTCR_BOR_LEV) == OB_BOR_LEVEL3) {
    return Bor::kSet;
  }
  if (last_reset_software) return Bor::kFailed;

  FLASH_OBProgramInitTypeDef ob = {};
  ob.OptionType = OPTIONBYTE_BOR;
  ob.BORLevel = OB_BOR_LEVEL3;
  HAL_FLASH_OB_Unlock();
  const bool ok =
      HAL_FLASHEx_OBProgram(&ob) == HAL_OK && HAL_FLASH_OB_Launch() == HAL_OK;
  HAL_FLASH_OB_Lock();
  if (!ok) return Bor::kFailed;
  // The new level is loaded at the next reset.
  NVIC_SystemReset();
}

}  // namespace

Result run(bool last_reset_software) {
  Result r = {};
  r.image_ok = imageOk();
  r.bor = ensureBorLevel3(last_reset_software);
  return r;
}

}  // namespace self_test
