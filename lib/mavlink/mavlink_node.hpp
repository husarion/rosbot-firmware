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

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "freertos.hpp"
#include "mavlink.h"
#include "transport/mavlink_transport_interface.hpp"
#include "uart.hpp"

class MavlinkPublisherInterface;
class MavlinkSubscriberInterface;

struct MavlinkNodeConfig {
  uint8_t sysid = 1;
  uint8_t compid = MAV_COMP_ID_AUTOPILOT1;
  uint8_t mav_type = MAV_TYPE_GROUND_ROVER;
  uint8_t autopilot = MAV_AUTOPILOT_GENERIC;
  // STATUSTEXT sent on every new connection; the bridge only logs it.
  const char* boot_banner = "rosbot mavlink";
  uint32_t heartbeat_period_ms = 1000;
  uint32_t timesync_period_ms = 2000;
  uint32_t peer_timeout_ms = 3000;
  MavlinkPublisherInterface** publishers = nullptr;
  size_t pub_count = 0;
  MavlinkSubscriberInterface** subscribers = nullptr;
  size_t sub_count = 0;
};

class MavlinkNode {
 public:
  enum State : uint8_t { WAITING, CONNECTED, DISCONNECTED };

  MavlinkNode(MavlinkTransport& transport, const MavlinkNodeConfig& cfg)
      : transport_(transport), cfg_(cfg) {}

  bool begin();

  void loop();
  bool isConnected() const { return state_ == CONNECTED; }
  void setNamespace(const char* ns) { ns_ = ns; }
  // `mutex` is shared with every other writer of `serial` (may be null).
  void setDiagnosticSerial(platform::Uart* serial, SemaphoreHandle_t mutex) {
    diag_serial_ = serial;
    diag_mutex_ = mutex;
  }
  /// Replaces MavlinkNodeConfig::boot_banner; `text` must outlive the node.
  void setBootBanner(const char* text) { cfg_.boot_banner = text; }
  /// Logged as an error STATUSTEXT after the boot banner on every connection.
  void setBootNotice(const char* text) { boot_notice_ = text; }
  /// Reported as MAV_STATE_CRITICAL in HEARTBEAT. Call from the link task.
  void setCritical(bool critical) { critical_ = critical; }

  bool sendMessage(mavlink_message_t& msg);
  static uint64_t timeBootUs();
  void log(uint8_t severity, const char* fmt, ...);

  uint8_t sysid() const { return cfg_.sysid; }
  uint8_t compid() const { return cfg_.compid; }
  State state() const { return state_; }
  const char* nsName() const { return ns_; }

  // Since boot: frames the transport did not take (TX queue full), frames
  // the parser dropped (CRC/framing), connections established.
  uint32_t txDropped() const {
    return tx_dropped_.load(std::memory_order_relaxed);
  }
  uint32_t rxErrors() const { return rx_errors_; }
  uint32_t reconnects() const { return reconnects_; }

 private:
  void emitHeartbeatIfDue(uint32_t now_ms);
  void emitTimesyncIfDue(uint32_t now_ms);
  void drainRx();
  void dispatchMessage(const mavlink_message_t& msg);

  MavlinkTransport& transport_;
  MavlinkNodeConfig cfg_;
  platform::Uart* diag_serial_ = nullptr;
  SemaphoreHandle_t diag_mutex_ = nullptr;
  const char* ns_ = "";
  const char* boot_notice_ = nullptr;
  mavlink_status_t rx_status_ = {};
  mavlink_message_t rx_msg_ = {};
  bool transport_open_ = false;
  uint32_t last_heartbeat_ms_ = 0;
  uint32_t last_timesync_ms_ = 0;
  uint32_t last_peer_heartbeat_ms_ = 0;
  bool peer_seen_ = false;
  bool critical_ = false;
  State state_ = WAITING;
  SemaphoreHandle_t tx_mutex_ = nullptr;
  std::atomic<uint32_t> tx_dropped_{0};
  uint32_t reconnects_ = 0;
  uint32_t rx_errors_ = 0;  // link task only
};

extern MavlinkNode g_mavlink_node;
