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

#include <atomic>
#include <cmath>
#include <cstring>

#include "battery_interface.hpp"
#include "pb_polling.hpp"
#include "soc_estimator.hpp"
#include "uart.hpp"
#include "version_text.hpp"

// ── Configuration ───────────────────────────────────────────────────

struct PowerBoardConfig {
  platform::Uart& uart;
  uint32_t baudrate = 115200;
  uint8_t num_cells = 3;
  float capacity_ah = 7.8f;
};

// ── Class ───────────────────────────────────────────────────────────

class PowerBoard : public BatteryInterface {
 public:
  // ── Additional power board data ─────────────────────────────────

  struct BoardInfo {
    char firmware_version[16] = {};
    char board_version[16] = {};

    bool isValid() const { return firmware_version[0] != '\0'; }
  };

  // ── Constructor ─────────────────────────────────────────────────

  explicit PowerBoard(const PowerBoardConfig& config);

  // ── BatteryInterface ────────────────────────────────────────────

  void init() override;
  void update() override;
  const char* name() const override { return "PowerBoard"; }

  // ── PowerBoard-specific API ─────────────────────────────────────

  void requestBoardInfo();
  // Board info first, then the firmware hash from a PB that has one.
  bool needsInfo() const;
  void requestInfo();
  void requestBatteryState();
  void requestParamFlags();

  const BoardInfo& boardInfo() const { return board_info_; }

  bool supportsFastPolling() const {
    return pbSupportsFastPolling(board_info_.firmware_version);
  }

  uint32_t batteryPollPeriodMs() const {
    return pbBatteryPollPeriodMs(board_info_.firmware_version);
  }

  bool hasBoardInfoUpdate();

  // SHA-256 of the PB image (PB firmware v1.2.0+). Readable from any task
  // once true.
  bool hasFirmwareSha256() const {
    return firmware_sha256_valid_.load(std::memory_order_acquire);
  }
  const uint8_t* firmwareSha256() const { return firmware_sha256_; }
  bool hasBatteryUpdate();

  // A valid frame arrived within the last `window_ms`.
  bool answering(uint32_t now_ms, uint32_t window_ms = 3000) const {
    return last_frame_ms_ != 0 && now_ms - last_frame_ms_ < window_ms;
  }

  // A PB that is polled every tick went silent: hung, or the cable is out.
  // Older PBs are slow and lose replies, so silence tells nothing there.
  static constexpr uint32_t kSilentMs = 1000;
  bool silent(uint32_t now_ms) const {
    return supportsFastPolling() && !answering(now_ms, kSilentMs);
  }

 private:
  // ── Protocol constants ──────────────────────────────────────────

  static constexpr char FRAME_START = '<';
  static constexpr char FRAME_END = '>';
  static constexpr uint8_t MAX_ARGS = 33;
  static constexpr size_t RX_BUF_SIZE = 128;
  static constexpr size_t MIN_FRAME = 8;  // < CC SS CC >

  enum Cmd : uint8_t {
    CMD_BOARD_INFO = 1,
    CMD_BATTERY_STATE = 2,
    CMD_FIRMWARE_HASH = 3,
    CMD_PARAM_FLAGS = 20,
  };

  static constexpr uint8_t BOARD_INFO_ARG_LEN = 25;
  static constexpr uint8_t BATTERY_STATE_ARG_LEN = 18;
  static constexpr uint8_t PARAM_FLAGS_ARG_LEN = 32;
  static constexpr uint8_t FIRMWARE_HASH_ARG_LEN = 33;
  static constexpr uint8_t FIRMWARE_VERSION_LEN = 11;
  static constexpr uint8_t BOARD_VERSION_LEN = 12;
  static constexpr uint8_t FIRMWARE_VERSION_OFFSET = 1;
  static constexpr uint8_t BOARD_VERSION_OFFSET = 13;

  struct Frame {
    uint8_t cmd = 0;
    uint8_t arg_size = 0;
    uint8_t args[MAX_ARGS] = {};
    uint8_t checksum = 0;
  };

  // ── Hex encoding/decoding ───────────────────────────────────────

  static uint8_t hexToNibble(uint8_t c);
  static bool hexToByte(const uint8_t* src, uint8_t& out);
  static void byteToHex(uint8_t val, uint8_t* dst);

  // ── Frame operations ────────────────────────────────────────────

  void sendFrame(uint8_t cmd, const uint8_t* args, uint8_t arg_count);
  bool parseNextFrame(const uint8_t* data, size_t len, size_t& pos,
                      Frame& frame);
  void dispatch(const Frame& frame);

  void handleBoardInfo(const Frame& frame);
  void handleFirmwareHash(const Frame& frame);
  void handleBatteryState(const Frame& frame);
  void handleParamFlags(const Frame& frame);
  uint8_t healthFromReply(uint8_t raw) const;

  // ── Byte-order helpers ──────────────────────────────────────────

  static uint16_t readU16(const uint8_t* p) {
    return (static_cast<uint16_t>(p[0]) << 8) | p[1];
  }
  static int16_t readS16(const uint8_t* p) {
    return static_cast<int16_t>(readU16(p));
  }

  // ── Members ─────────────────────────────────────────────────────

  PowerBoardConfig cfg_;
  uint8_t rx_buf_[RX_BUF_SIZE] = {};
  size_t rx_len_ = 0;

  BoardInfo board_info_;

  SocEstimator soc_;
  uint32_t last_battery_ms_ = 0;

  bool battery_updated_ = false;
  uint32_t last_frame_ms_ = 0;
  bool board_info_updated_ = false;
  uint8_t firmware_sha256_[32] = {};
  std::atomic<bool> firmware_sha256_valid_{false};
};
