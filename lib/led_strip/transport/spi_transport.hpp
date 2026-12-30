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

#include "spi.hpp"
#include "transport.hpp"

/// LED strip over a hardware SPI master.
class SpiTransport : public Transport {
 public:
  explicit SpiTransport(const platform::SpiConfig& cfg)
      : spi_(cfg), default_hz_(cfg.max_hz) {}

  bool init() override { return spi_.init(); }
  void transfer(uint8_t value) override { spi_.transfer(value); }
  void setMaxHz(uint32_t max_hz) override {
    spi_.setMaxHz(max_hz == 0 ? default_hz_ : max_hz);
  }

 private:
  platform::Spi spi_;
  uint32_t default_hz_;
};
