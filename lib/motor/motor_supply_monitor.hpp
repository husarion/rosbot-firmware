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

// Watches the voltage that feeds the wheel drivers. Below ~4 V they switch
// off and come back on their own, so a command still being sent would restart
// the wheels when the supply returns.
class MotorSupplyMonitor {
 public:
  // A 3S pack counts as discharged at 9.8 V (Power Board): sag while driving
  // stays far above this.
  static constexpr float kLostVolts = 6.0f;
  static constexpr float kBackVolts = 7.0f;
  // AnalogIn returns 0 for a conversion that did not finish.
  static constexpr uint8_t kLostSamples = 2;

  // Call once per control cycle. Returns true while the supply is lost.
  bool update(float volts) {
    if (volts >= (lost_ ? kBackVolts : kLostVolts)) {
      low_samples_ = 0;
      lost_ = false;
    } else if (!lost_ && ++low_samples_ >= kLostSamples) {
      lost_ = true;
    }
    return lost_;
  }

 private:
  uint8_t low_samples_ = 0;
  bool lost_ = false;
};
