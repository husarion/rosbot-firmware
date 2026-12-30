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

#include <etl/span.h>

#include <atomic>

#include "body_speed_limit.hpp"
#include "freertos.hpp"
#include "motor_interface.hpp"
#include "pin.hpp"
#include "wheel_monitor.hpp"

#define MAX_NUM_MOTORS 4

/// H-bridge driver group (e.g. one DRV8848 chip → 2 channels).
struct DriverGroupConfig {
  platform::Pin sleep_pin;  // nSLEEP output
  platform::Pin fault_pin;  // nFAULT input (active-LOW)
};

/// Aggregate data snapshot for all motors.
struct MotorsData {
  float position[MAX_NUM_MOTORS] = {};
  float velocity[MAX_NUM_MOTORS] = {};
  float effort[MAX_NUM_MOTORS] = {};
  uint8_t count = 0;
};

/// Container for N motor interfaces with driver management,
/// watchdog, and FreeRTOS thread safety.
/// Pattern identical to RangeArray.
class MotorArray {
 public:
  // Worst gap between wheel commands measured on ROSbot XL under full CPU
  // load was 78 ms (docs/safety.md, 2026-12-11).
  static constexpr uint32_t WATCHDOG_TIMEOUT_MS = 300;

  /// Motors beyond MAX_NUM_MOTORS are ignored.
  MotorArray(etl::span<MotorInterface* const> motors,
             const WheelMonitorConfig& wheel_monitor,
             etl::span<const DriverGroupConfig> drivers = {},
             const BodySpeedLimitConfig& speed_limit = {});

  /// Init driver pins + all motors.
  void init();

  /// PID update loop for all motors (call from control task).
  void update();

  // ── driver control ────────────────────────────────────────
  void enableDrivers();
  void disableDrivers();
  bool checkFaults() const;
  // Times either fault latch was set since boot.
  uint32_t faultEvents() const {
    return fault_events_.load(std::memory_order_relaxed);
  }

  /// Latched nFAULT: set after kFaultAssertCycles consecutive control cycles,
  /// cleared kFaultClearMs after the pin releases.
  bool hasDriverFault() const {
    return fault_latched_.load(std::memory_order_relaxed);
  }

  struct WheelFaultInfo {
    WheelFault fault;
    uint8_t motor;  // index into the motor span
  };
  /// Latched wheel monitor fault (stall, reverse, overspeed): brakes every
  /// wheel until a command with all velocities zero arrives, so the robot
  /// never drives off again on its own.
  WheelFaultInfo wheelFault() const {
    return {wheel_fault_.load(std::memory_order_relaxed),
            wheel_fault_motor_.load(std::memory_order_relaxed)};
  }

  bool hasFault() const {
    return hasDriverFault() || wheelFault().fault != WheelFault::kNone ||
           isInhibited();
  }
  /// Brakes every motor until reset: a start-up self-test failed.
  void inhibit() { inhibited_.store(true, std::memory_order_relaxed); }
  bool isInhibited() const {
    return inhibited_.load(std::memory_order_relaxed);
  }
  /// Brakes every motor until reset: the robot is being switched off. Not a
  /// fault, so hasFault() leaves it out.
  void lockForPowerOff() {
    power_off_locked_.store(true, std::memory_order_relaxed);
  }
  bool isLockedForPowerOff() const {
    return power_off_locked_.load(std::memory_order_relaxed);
  }
  /// Brakes every motor while the battery is critical. After the release the
  /// wheels still need a zero-velocity command. Not a fault either.
  void setBatteryLock(bool locked);
  bool isLockedForBattery() const {
    return battery_locked_.load(std::memory_order_relaxed);
  }
  /// Brakes every motor while the motor supply is lost; same release rule as
  /// the battery lock.
  void setSupplyLock(bool locked);
  bool isLockedForSupply() const {
    return supply_locked_.load(std::memory_order_relaxed);
  }
  /// Brakes every motor while the Power Board does not answer; same release
  /// rule as the battery lock.
  void setPowerBoardLock(bool locked);
  bool isLockedForPowerBoard() const {
    return power_board_locked_.load(std::memory_order_relaxed);
  }
  bool isDriversEnabled() const {
    return drivers_enabled_.load(std::memory_order_relaxed);
  }

  // ── bulk operations (mutex-protected) ─────────────────────
  void setVelocities(const float* velocities);

  /// EMC test setting. Refused (false) unless every wheel rests: no target
  /// and no measured motion.
  bool setPwmFrequency(uint32_t hz);
  bool isAtRest() const;

  // ── data access ──────────────────────────────────────────
  MotorsData getData() const { return data_; }
  uint8_t count() const { return static_cast<uint8_t>(motors_.size()); }
  bool isAvailable() const { return !motors_.empty(); }

  // ── watchdog ─────────────────────────────────────────────
  void feedWatchdog();
  bool isWatchdogExpired() const;
  /// Latched at boot and on every watchdog expiry: the wheels brake until a
  /// command with all velocities zero arrives, so a command still being sent
  /// when the link returns or the MCU restarts cannot start the robot.
  bool awaitingZeroCommand() const {
    return awaiting_zero_.load(std::memory_order_relaxed);
  }
  /// True while that latch is holding back a non-zero command.
  bool isCommandRefused() const {
    return command_refused_.load(std::memory_order_relaxed);
  }
  void enableWatchdog() {
    watchdog_enabled_.store(true, std::memory_order_relaxed);
  }
  void disableWatchdog() {
    watchdog_enabled_.store(false, std::memory_order_relaxed);
  }

  // ── element access ───────────────────────────────────────
  MotorInterface* operator[](uint8_t idx) {
    return (idx < motors_.size()) ? motors_[idx] : nullptr;
  }
  const MotorInterface* operator[](uint8_t idx) const {
    return (idx < motors_.size()) ? motors_[idx] : nullptr;
  }

 private:
  etl::span<MotorInterface* const> motors_;
  etl::span<const DriverGroupConfig> drivers_;
  BodySpeedLimitConfig speed_limit_;
  MotorsData data_ = {};

  // watchdog
  std::atomic<uint32_t> last_cmd_time_{0};
  std::atomic<bool> watchdog_enabled_{false};
  std::atomic<bool> awaiting_zero_{true};
  std::atomic<bool> command_refused_{false};
  std::atomic<bool> drivers_enabled_{false};
  std::atomic<bool> inhibited_{false};
  std::atomic<bool> power_off_locked_{false};
  std::atomic<bool> battery_locked_{false};
  std::atomic<bool> supply_locked_{false};
  std::atomic<bool> power_board_locked_{false};
  uint32_t last_update_us_ = 0;

  void setLock(std::atomic<bool>& lock, bool locked);

  // driver fault latch
  static constexpr uint8_t kFaultAssertCycles = 2;
  static constexpr uint32_t kFaultClearMs = 500;
  bool updateFaultLatch(uint32_t now_ms);
  uint8_t fault_cycles_ = 0;
  uint32_t last_fault_ms_ = 0;
  std::atomic<bool> fault_latched_{false};
  std::atomic<uint32_t> fault_events_{0};

  // wheel monitor latch
  bool updateWheelLatch(size_t i, const MotorData& d, uint32_t now_ms);
  WheelMonitor monitors_[MAX_NUM_MOTORS];
  std::atomic<WheelFault> wheel_fault_{WheelFault::kNone};
  std::atomic<uint8_t> wheel_fault_motor_{0};
  std::atomic<bool> zero_command_seen_{false};

  // FreeRTOS
  SemaphoreHandle_t mutex_ = nullptr;
};

/// Global motor array — defined in board-specific .cpp
extern MotorArray g_motors;
