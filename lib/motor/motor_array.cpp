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

#include "motor_array.hpp"

#include <etl/algorithm.h>

#include "clock.hpp"
#include "freertos.hpp"
#include "motion_detector.hpp"
#include "time_base.hpp"

MotorArray::MotorArray(etl::span<MotorInterface* const> motors,
                       const WheelMonitorConfig& wheel_monitor,
                       etl::span<const DriverGroupConfig> drivers,
                       const BodySpeedLimitConfig& speed_limit)
    : motors_(motors.first(etl::min(motors.size(), size_t{MAX_NUM_MOTORS}))),
      drivers_(drivers),
      speed_limit_(speed_limit),
      monitors_{WheelMonitor(wheel_monitor), WheelMonitor(wheel_monitor),
                WheelMonitor(wheel_monitor), WheelMonitor(wheel_monitor)} {}

// ─── init ─────────────────────────────────────────────────────────

void MotorArray::init() {
  mutex_ = xSemaphoreCreateMutex();
  configASSERT(mutex_ != nullptr);

  // Setup driver control pins
  for (const auto& driver : drivers_) {
    driver.sleep_pin.setAsOutput(false);
    driver.fault_pin.setAsInput(platform::Pull::kUp);
  }
  disableDrivers();

  // Init all motors
  data_.count = count();
  for (auto* motor : motors_) motor->init();

  last_update_us_ = platform::clock::counterUs();
  enableDrivers();
}

// ─── driver control ───────────────────────────────────────────────

void MotorArray::enableDrivers() {
  for (const auto& driver : drivers_) driver.sleep_pin.set();
  drivers_enabled_.store(true, std::memory_order_relaxed);
  platform::clock::delayUs(100);  // DRV8848 wake-up
}

void MotorArray::disableDrivers() {
  for (const auto& driver : drivers_) driver.sleep_pin.reset();
  drivers_enabled_.store(false, std::memory_order_relaxed);
}

void MotorArray::setBatteryLock(bool locked) {
  setLock(battery_locked_, locked);
}

void MotorArray::setSupplyLock(bool locked) { setLock(supply_locked_, locked); }

void MotorArray::setPowerBoardLock(bool locked) {
  setLock(power_board_locked_, locked);
}

void MotorArray::setLock(std::atomic<bool>& lock, bool locked) {
  if (locked == lock.load(std::memory_order_relaxed)) return;
  // Before the release, so a command still being sent cannot start the wheels.
  if (!locked) awaiting_zero_.store(true, std::memory_order_seq_cst);
  lock.store(locked, std::memory_order_seq_cst);
}

bool MotorArray::checkFaults() const {
  for (const auto& driver : drivers_)
    if (!driver.fault_pin.read()) return true;
  return false;
}

// ─── bulk operations (mutex-protected) ────────────────────────────

void MotorArray::setVelocities(const float* velocities) {
  if (xSemaphoreTake(mutex_, pdMS_TO_TICKS(10)) == pdTRUE) {
    float limited[MAX_NUM_MOTORS] = {};
    for (size_t i = 0; i < motors_.size(); ++i) limited[i] = velocities[i];
    limitBodySpeed(limited, speed_limit_);
    bool all_zero = true;
    for (size_t i = 0; i < motors_.size(); ++i) {
      motors_[i]->setVelocity(limited[i]);
      if (velocities[i] != 0.0f) all_zero = false;
    }
    // Checked here too: a late command can beat the control task to it.
    if (isWatchdogExpired()) {
      awaiting_zero_.store(true, std::memory_order_relaxed);
    }
    if (all_zero) {
      zero_command_seen_.store(true, std::memory_order_relaxed);
      awaiting_zero_.store(false, std::memory_order_relaxed);
    }
    command_refused_.store(awaitingZeroCommand(), std::memory_order_relaxed);
    feedWatchdog();
    xSemaphoreGive(mutex_);
  }
}

bool MotorArray::setPwmFrequency(uint32_t hz) {
  // The mutex keeps update() from computing a duty with half-changed timers.
  if (xSemaphoreTake(mutex_, pdMS_TO_TICKS(10)) != pdTRUE) return false;
  const bool at_rest = isAtRest();
  if (at_rest) {
    for (auto* motor : motors_) motor->setPwmFrequency(hz);
  }
  xSemaphoreGive(mutex_);
  return at_rest;
}

bool MotorArray::isAtRest() const {
  for (const auto* motor : motors_) {
    const auto d = motor->getData();
    if (MotionDetector::wheelActive(d.target_velocity, d.velocity,
                                    /*may_drive=*/true)) {
      return false;
    }
  }
  return true;
}

// ─── update (PID loop — called from control task) ────────────────

void MotorArray::update() {
  if (!isDriversEnabled()) return;

  const uint32_t now_us = platform::clock::counterUs();
  const float dt = (now_us - last_update_us_) * 1e-6f;
  last_update_us_ = now_us;

  const uint32_t now_ms = time_boot_ms();
  const bool driver_fault = updateFaultLatch(now_ms);
  if (zero_command_seen_.exchange(false, std::memory_order_relaxed) &&
      wheel_fault_.load(std::memory_order_relaxed) != WheelFault::kNone) {
    for (auto& monitor : monitors_) monitor.reset();
    wheel_fault_.store(WheelFault::kNone, std::memory_order_relaxed);
  }

  if (xSemaphoreTake(mutex_, pdMS_TO_TICKS(5)) == pdTRUE) {
    if (isWatchdogExpired()) {
      awaiting_zero_.store(true, std::memory_order_relaxed);
    }
    bool wheel_fault =
        wheel_fault_.load(std::memory_order_relaxed) != WheelFault::kNone;
    for (size_t i = 0; i < motors_.size(); ++i) {
      // update(dt, false) brakes, which zeroes the target and the PID every
      // cycle: setpoints that arrive during a fault are dropped, and the
      // wheels move again only on a fresh one, without a stale integral.
      motors_[i]->update(dt,
                         !driver_fault && !wheel_fault && !isInhibited() &&
                             !isLockedForPowerOff() && !isLockedForBattery() &&
                             !isLockedForSupply() && !isLockedForPowerBoard() &&
                             !awaitingZeroCommand());
      const auto d = motors_[i]->getData();
      if (!wheel_fault) wheel_fault = updateWheelLatch(i, d, now_ms);
      data_.position[i] = d.position;
      data_.velocity[i] = d.velocity;
      data_.effort[i] = d.effort;
    }
    xSemaphoreGive(mutex_);
  }
}

bool MotorArray::updateFaultLatch(uint32_t now_ms) {
  bool latched = fault_latched_.load(std::memory_order_relaxed);
  if (checkFaults()) {
    last_fault_ms_ = now_ms;
    if (fault_cycles_ < kFaultAssertCycles) ++fault_cycles_;
    if (fault_cycles_ >= kFaultAssertCycles) {
      if (!latched) fault_events_.fetch_add(1, std::memory_order_relaxed);
      latched = true;
    }
  } else {
    fault_cycles_ = 0;
    if (latched && now_ms - last_fault_ms_ >= kFaultClearMs) latched = false;
  }
  fault_latched_.store(latched, std::memory_order_relaxed);
  return latched;
}

bool MotorArray::updateWheelLatch(size_t i, const MotorData& d,
                                  uint32_t now_ms) {
  const WheelFault fault =
      monitors_[i].update(d.duty, d.velocity, d.current, now_ms);
  if (fault == WheelFault::kNone) return false;
  wheel_fault_motor_.store(static_cast<uint8_t>(i), std::memory_order_relaxed);
  wheel_fault_.store(fault, std::memory_order_relaxed);
  fault_events_.fetch_add(1, std::memory_order_relaxed);
  return true;
}

// ─── watchdog ────────────────────────────────────────────────────

void MotorArray::feedWatchdog() {
  last_cmd_time_.store(time_boot_ms(), std::memory_order_relaxed);
  watchdog_enabled_.store(true, std::memory_order_relaxed);
}

bool MotorArray::isWatchdogExpired() const {
  if (!watchdog_enabled_.load(std::memory_order_relaxed)) return false;
  return (time_boot_ms() - last_cmd_time_.load(std::memory_order_relaxed)) >
         WATCHDOG_TIMEOUT_MS;
}
