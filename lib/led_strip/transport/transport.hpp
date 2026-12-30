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

#include <cstdint>

class Transport {
 public:
  virtual ~Transport() = default;

  /// Initialize the transport (SPI peripheral, GPIO, etc.)
  /// @return true on success
  virtual bool init() = 0;

  /// Send a single byte over the transport.
  virtual void transfer(uint8_t value) = 0;

  /// Highest clock to use from the next byte on, 0 = the configured one.
  virtual void setMaxHz(uint32_t max_hz) = 0;
};
