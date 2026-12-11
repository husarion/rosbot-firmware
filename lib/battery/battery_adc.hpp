// Copyright 2022 Husarion S.A.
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

#include "analog_in.hpp"
#include "battery_interface.hpp"
#include "soc_estimator.hpp"

struct BatteryAdcConfig {
  platform::AnalogIn adc;
  float v_ref;
  uint8_t num_cells;
  float divider;
  float correction = 1.0f;
  float adc_resolution_scale;  // 1/ADC resolution (e.g. 1023 for 10-bit)
  // [V] added to the reading before the SoC lookup only: the MCU reads the
  // pack lower than its terminals.
  float soc_offset_v = 0.0f;
};

class BatteryAdc : public BatteryInterface {
 public:
  explicit BatteryAdc(const BatteryAdcConfig config);

  void init() override;
  void update() override;
  const char* name() const override { return "ADC"; }

 private:
  const BatteryAdcConfig cfg_;
  float voltage_factor_ = 1.0f;
  SocEstimator soc_;
  uint32_t last_update_ms_ = 0;
};
