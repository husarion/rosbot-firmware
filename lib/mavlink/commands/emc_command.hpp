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

#include "emc_settings.hpp"
#include "mavlink.h"
#include "mavlink_node.hpp"
#include "subscribers/subscriber_interface.hpp"

// MAV_CMD_USER_5, param1 = emc::Id, param2 = value, param3 = request number.
// The ACK carries the value in use in result_param2 and the request number in
// `progress`, so the sender can tell a late ACK from the one it waits for.
class EmcCommand : public MavlinkSubscriberInterface {
 public:
  // Runs in the link task, only with values emc::check() accepts.
  using Handler = emc::Reply (*)(emc::Id id, int32_t value);
  explicit EmcCommand(Handler apply) : apply_(apply) {}

  uint32_t msgId() const override { return MAVLINK_MSG_ID_COMMAND_LONG; }

  void onMessage(const mavlink_message_t& msg, MavlinkNode& node) override {
    mavlink_command_long_t cmd;
    mavlink_msg_command_long_decode(&msg, &cmd);
    if (cmd.command != MAV_CMD_USER_5) return;

    int32_t raw_id = 0;
    int32_t request = 0;
    int32_t value = 0;
    emc::Reply reply{emc::Result::kUnsupported};
    if (!emc::toInteger(cmd.param1, raw_id) || raw_id < 0 || raw_id > 255) {
      // stays unsupported
    } else if (!emc::toInteger(cmd.param2, value)) {
      reply.result = emc::Result::kDenied;
    } else {
      const auto id = static_cast<emc::Id>(raw_id);
      reply.result = emc::check(id, value);
      if (reply.result == emc::Result::kAccepted) reply = apply_(id, value);
    }

    if (!emc::toInteger(cmd.param3, request)) request = 0;
    mavlink_message_t ack;
    mavlink_msg_command_ack_pack(node.sysid(), node.compid(), &ack,
                                 MAV_CMD_USER_5, toMavResult(reply.result),
                                 static_cast<uint8_t>(request), reply.in_use,
                                 msg.sysid, msg.compid);
    node.sendMessage(ack);
  }

 private:
  static uint8_t toMavResult(emc::Result result) {
    switch (result) {
      case emc::Result::kAccepted:
        return MAV_RESULT_ACCEPTED;
      case emc::Result::kBusy:
        return MAV_RESULT_TEMPORARILY_REJECTED;
      case emc::Result::kDenied:
        return MAV_RESULT_DENIED;
      default:
        return MAV_RESULT_UNSUPPORTED;
    }
  }

  Handler apply_;
};
