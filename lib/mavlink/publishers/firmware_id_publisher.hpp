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

#include "mavlink.h"
#include "mavlink_node.hpp"
#include "publisher_interface.hpp"
#include "time_base.hpp"

// lib/mavlink must not depend on lib/firmware_id; the board fills the
// message.
using FirmwareIdFill = void (*)(mavlink_rosbot_firmware_id_t& out);

// ROSBOT_FIRMWARE_ID once per connection, then every period_ms.
class MavlinkFirmwareIdPublisher : public MavlinkPublisherInterface {
 public:
  MavlinkFirmwareIdPublisher(FirmwareIdFill fill, uint32_t period_ms)
      : fill_(fill), period_ms_(period_ms) {}

  void publish(MavlinkNode& node) override {
    const uint32_t now = time_boot_ms();
    if (node.reconnects() == sent_on_connection_ &&
        now - last_pub_ms_ < period_ms_) {
      return;
    }
    sent_on_connection_ = node.reconnects();
    last_pub_ms_ = now;

    mavlink_rosbot_firmware_id_t id{};
    fill_(id);
    mavlink_message_t m;
    mavlink_msg_rosbot_firmware_id_encode(node.sysid(), node.compid(), &m, &id);
    node.sendMessage(m);
  }

 private:
  FirmwareIdFill fill_;
  uint32_t period_ms_;
  uint32_t sent_on_connection_ = 0;
  uint32_t last_pub_ms_ = 0;
};
