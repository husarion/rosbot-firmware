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
#include "subscribers/subscriber_interface.hpp"

// MAV_CMD_USER_4, param1 = 1: the host found that the power board image is
// not a release. Recorded in the firmware identity history.
class FirmwareCheckCommand : public MavlinkSubscriberInterface {
 public:
  using Handler = void (*)();
  explicit FirmwareCheckCommand(Handler power_board_flagged)
      : power_board_flagged_(power_board_flagged) {}

  uint32_t msgId() const override { return MAVLINK_MSG_ID_COMMAND_LONG; }

  void onMessage(const mavlink_message_t& msg, MavlinkNode& node) override {
    mavlink_command_long_t cmd;
    mavlink_msg_command_long_decode(&msg, &cmd);
    if (cmd.command != MAV_CMD_USER_4) return;

    const bool known = cmd.param1 == 1.0f;
    if (known) power_board_flagged_();
    mavlink_message_t ack;
    mavlink_msg_command_ack_pack(
        node.sysid(), node.compid(), &ack, MAV_CMD_USER_4,
        known ? MAV_RESULT_ACCEPTED : MAV_RESULT_UNSUPPORTED,
        /*progress=*/255, /*result_param2=*/0, msg.sysid, msg.compid);
    node.sendMessage(ack);
  }

 private:
  Handler power_board_flagged_;
};
