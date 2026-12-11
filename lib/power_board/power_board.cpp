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

#include "power_board.hpp"

#include <cstring>

#include "time_base.hpp"

// ═══════════════════════════════════════════════════════════════════
//  Constructor — stores config, does NOT touch hardware
// ═══════════════════════════════════════════════════════════════════

PowerBoard::PowerBoard(const PowerBoardConfig& config)
    : cfg_(config),
      soc_(SocEstimatorConfig{.num_cells = config.num_cells,
                              .capacity_ah = config.capacity_ah,
                              .ocv = &ocv_curves::kRosbotXl}) {}

// ═══════════════════════════════════════════════════════════════════
//  init() — configures UART, call after HAL/clock init
// ═══════════════════════════════════════════════════════════════════

void PowerBoard::init() { cfg_.uart.open(cfg_.baudrate); }

// ═══════════════════════════════════════════════════════════════════
//  update() — read incoming data and parse frames
// ═══════════════════════════════════════════════════════════════════

// Non-blocking: takes whatever the UART already holds and keeps a partial
// frame for the next call. readBytes() used to spin here for the whole 100 ms
// stream timeout after every reply (HW-measured: hwMonitorTask ran 119 ms
// once a second on ROSbot XL).
void PowerBoard::update() {
  while (rx_len_ < RX_BUF_SIZE && cfg_.uart.available() > 0) {
    rx_buf_[rx_len_++] = static_cast<uint8_t>(cfg_.uart.read());
  }
  if (rx_len_ == 0) return;

  Frame frame;
  size_t pos = 0;
  while (parseNextFrame(rx_buf_, rx_len_, pos, frame)) {
    dispatch(frame);
  }

  // parseNextFrame() stops at the start of an incomplete frame or at the end.
  if (pos >= rx_len_ || (pos == 0 && rx_len_ == RX_BUF_SIZE)) {
    rx_len_ = 0;
  } else if (pos > 0) {
    memmove(rx_buf_, rx_buf_ + pos, rx_len_ - pos);
    rx_len_ -= pos;
  }
}

// ═══════════════════════════════════════════════════════════════════
//  Requests
// ═══════════════════════════════════════════════════════════════════

void PowerBoard::requestBoardInfo() {
  const uint8_t args[1] = {0};
  sendFrame(CMD_BOARD_INFO, args, sizeof(args));
}

bool PowerBoard::needsInfo() const {
  return !board_info_.isValid() ||
         (pbReportsFirmwareHash(board_info_.firmware_version) &&
          !hasFirmwareSha256());
}

void PowerBoard::requestInfo() {
  if (!board_info_.isValid()) {
    requestBoardInfo();
    return;
  }
  const uint8_t args[1] = {0};
  sendFrame(CMD_FIRMWARE_HASH, args, sizeof(args));
}

void PowerBoard::requestBatteryState() {
  uint8_t args[BATTERY_STATE_ARG_LEN] = {};
  sendFrame(CMD_BATTERY_STATE, args, sizeof(args));
}

void PowerBoard::requestParamFlags() {
  const uint8_t args[1] = {0};  // 0 = read
  sendFrame(CMD_PARAM_FLAGS, args, sizeof(args));
}

// ═══════════════════════════════════════════════════════════════════
//  One-shot update flags
// ═══════════════════════════════════════════════════════════════════

bool PowerBoard::hasBatteryUpdate() {
  if (!battery_updated_) return false;
  battery_updated_ = false;
  return true;
}

bool PowerBoard::hasBoardInfoUpdate() {
  if (!board_info_updated_) return false;
  board_info_updated_ = false;
  return true;
}

// ═══════════════════════════════════════════════════════════════════
//  Hex conversion
// ═══════════════════════════════════════════════════════════════════

uint8_t PowerBoard::hexToNibble(uint8_t c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return 0xFF;
}

bool PowerBoard::hexToByte(const uint8_t* src, uint8_t& out) {
  const uint8_t hi = hexToNibble(src[0]);
  const uint8_t lo = hexToNibble(src[1]);
  if ((hi | lo) > 0x0F) return false;
  out = (hi << 4) | lo;
  return true;
}

void PowerBoard::byteToHex(uint8_t val, uint8_t* dst) {
  static constexpr char lut[] = "0123456789abcdef";
  dst[0] = lut[val >> 4];
  dst[1] = lut[val & 0x0F];
}

// ═══════════════════════════════════════════════════════════════════
//  Send frame
// ═══════════════════════════════════════════════════════════════════

void PowerBoard::sendFrame(uint8_t cmd, const uint8_t* args,
                           uint8_t arg_count) {
  uint8_t tx[MIN_FRAME + MAX_ARGS * 2];
  uint8_t* p = tx;

  uint8_t checksum = cmd ^ arg_count;

  *p++ = FRAME_START;
  byteToHex(cmd, p);
  p += 2;
  byteToHex(arg_count, p);
  p += 2;

  for (uint8_t i = 0; i < arg_count; ++i) {
    byteToHex(args[i], p);
    p += 2;
    checksum ^= args[i];
  }

  byteToHex(checksum, p);
  p += 2;
  *p++ = FRAME_END;

  cfg_.uart.write(tx, static_cast<size_t>(p - tx));
}

// ═══════════════════════════════════════════════════════════════════
//  Parse next frame from buffer
// ═══════════════════════════════════════════════════════════════════

bool PowerBoard::parseNextFrame(const uint8_t* data, size_t len, size_t& pos,
                                Frame& frame) {
  while (pos < len) {
    // Look for frame start marker
    if (data[pos] != FRAME_START) {
      ++pos;
      continue;
    }

    const size_t remaining = len - pos;
    if (remaining < MIN_FRAME) return false;

    const uint8_t* p = &data[pos + 1];

    if (!hexToByte(p, frame.cmd)) {
      ++pos;
      continue;
    }
    p += 2;

    if (!hexToByte(p, frame.arg_size)) {
      ++pos;
      continue;
    }
    p += 2;

    if (frame.arg_size > MAX_ARGS) {
      ++pos;
      continue;
    }

    // Check if buffer contains the full frame
    const size_t needed = MIN_FRAME + frame.arg_size * 2;
    if (remaining < needed) return false;

    // Decode args and accumulate checksum
    uint8_t xor_acc = frame.cmd ^ frame.arg_size;
    bool ok = true;

    for (uint8_t i = 0; i < frame.arg_size; ++i) {
      if (!hexToByte(p, frame.args[i])) {
        ok = false;
        break;
      }
      xor_acc ^= frame.args[i];
      p += 2;
    }
    if (!ok) {
      ++pos;
      continue;
    }

    if (!hexToByte(p, frame.checksum)) {
      ++pos;
      continue;
    }

    // Verify checksum
    if (xor_acc != frame.checksum) {
      ++pos;
      continue;
    }

    pos += needed;
    return true;
  }
  return false;
}

// ═══════════════════════════════════════════════════════════════════
//  Dispatch parsed frame to handler
// ═══════════════════════════════════════════════════════════════════

void PowerBoard::dispatch(const Frame& frame) {
  last_frame_ms_ = time_boot_ms();
  switch (frame.cmd) {
    case CMD_BOARD_INFO:
      handleBoardInfo(frame);
      break;
    case CMD_FIRMWARE_HASH:
      handleFirmwareHash(frame);
      break;
    case CMD_BATTERY_STATE:
      handleBatteryState(frame);
      break;
    case CMD_PARAM_FLAGS:
      handleParamFlags(frame);
      break;
    default:
      break;
  }
}

// ═══════════════════════════════════════════════════════════════════
//  CMD 1 — Board info
//
//  args[ 1..11] -> firmware version (11 chars)
//  args[13..24] -> board version    (12 chars)
// ═══════════════════════════════════════════════════════════════════

void PowerBoard::handleBoardInfo(const Frame& frame) {
  if (frame.arg_size != BOARD_INFO_ARG_LEN) return;

  board_info_ = {};
  sanitizeVersionText(
      reinterpret_cast<const char*>(&frame.args[FIRMWARE_VERSION_OFFSET]),
      FIRMWARE_VERSION_LEN, board_info_.firmware_version,
      sizeof(board_info_.firmware_version));
  sanitizeVersionText(
      reinterpret_cast<const char*>(&frame.args[BOARD_VERSION_OFFSET]),
      BOARD_VERSION_LEN, board_info_.board_version,
      sizeof(board_info_.board_version));

  board_info_updated_ = true;
}

// ═══════════════════════════════════════════════════════════════════
//  CMD 3 — Firmware hash (PB v1.2.0+)
//
//  args[1..32] -> SHA-256 of the PB image
// ═══════════════════════════════════════════════════════════════════

void PowerBoard::handleFirmwareHash(const Frame& frame) {
  if (frame.arg_size != FIRMWARE_HASH_ARG_LEN || hasFirmwareSha256()) return;
  std::memcpy(firmware_sha256_, &frame.args[1], sizeof(firmware_sha256_));
  firmware_sha256_valid_.store(true, std::memory_order_release);
}

// ═══════════════════════════════════════════════════════════════════
//  CMD 2 — Battery state
//
//  args[ 1.. 2] -> voltage          (uint16, x0.001 V)
//  args[ 3.. 4] -> temperature      (int16,  deg C)
//  args[ 5.. 6] -> discharge current(uint16, x0.001 A)
//  args[ 7.. 8] -> charge current   (uint16, x0.001 A)
//  args[ 9..10] -> learnt capacity  (uint16, mAh; PB >= v1.0.5, else 0)
//  args[11..12] -> design capacity  (uint16, x0.001 Ah)
//  args[13]     -> SoC %            (PB >= v1.0.5: 0-100, 255 unknown; else 0)
//  args[14]     -> status
//  args[15]     -> health (v1.0.3+: 0 ok, 1..8 = BATTERY_HEALTH_*)
//  args[16]     -> technology
//  args[17]     -> present
// ═══════════════════════════════════════════════════════════════════

uint8_t PowerBoard::healthFromReply(uint8_t raw) const {
  // Older PBs always send 0 here, which cannot be told from "ok".
  if (!supportsFastPolling()) return POWER_SUPPLY_HEALTH_UNKNOWN;
  if (raw == 0) return POWER_SUPPLY_HEALTH_GOOD;
  return raw <= POWER_SUPPLY_HEALTH_SAFETY_TIMER_EXPIRE
             ? raw
             : POWER_SUPPLY_HEALTH_UNKNOWN;
}

void PowerBoard::handleBatteryState(const Frame& frame) {
  if (frame.arg_size != BATTERY_STATE_ARG_LEN) return;

  const uint8_t* a = frame.args;

  if (!a[17]) {
    // Running from the adapter alone. Keep the last voltage: the motor model
    // reads it as supply voltage and the PB VBAT reading is meaningless now.
    data_.present = false;
    data_.current = NAN;
    data_.percentage = NAN;
    data_.capacity_ah = NAN;
    data_.temperature = NAN;
    data_.status = a[14];
    data_.health = healthFromReply(a[15]);
    soc_.reset();
    last_battery_ms_ = 0;
    battery_updated_ = true;
    return;
  }

  // The power board sometimes reports ~3.39 V. Drop the whole frame before it
  // reaches data_, which the LED, critical-battery check and motor model read.
  const float voltage = readU16(&a[1]) * 0.001f;
  if (voltage <= 4.0f) return;
  data_.voltage = voltage;

  const int16_t temp_raw = readS16(&a[3]);
  data_.temperature =
      (temp_raw > 200 || temp_raw < -100) ? NAN : static_cast<float>(temp_raw);

  const float discharge = readU16(&a[5]) * 0.001f;
  const float charge = readU16(&a[7]) * 0.001f;
  data_.current = charge - discharge;

  // The local estimate keeps running so a fallback is warm if the PB value
  // turns out unusable.
  const uint32_t now_ms = time_boot_ms();
  const float dt_s =
      (last_battery_ms_ == 0)
          ? 0.0f
          : static_cast<float>(now_ms - last_battery_ms_) * 0.001f;
  last_battery_ms_ = now_ms;
  data_.percentage = soc_.update(data_.voltage, data_.current, dt_s);
  data_.capacity_ah = NAN;
  if (pbReportsSoc(board_info_.firmware_version)) {
    data_.percentage = pbSocFraction(a[13]);
    data_.capacity_ah = pbCapacityAh(readU16(&a[9]));
  }

  data_.status = a[14];
  data_.health = healthFromReply(a[15]);
  data_.present = true;

  battery_updated_ = true;
}

void PowerBoard::handleParamFlags(const Frame& frame) {
  if (frame.arg_size != PARAM_FLAGS_ARG_LEN) return;
  data_.charger_type =
      pbChargerTypeFromFlags(frame.args[PB_FLAGS_ADAPTER_BYTE]);
}
