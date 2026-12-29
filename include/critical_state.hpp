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

#include "battery_interface.hpp"
#include "battery_stop.hpp"
#include "mavlink_node.hpp"
#include "motor_array.hpp"
#include "time_base.hpp"

// Run from the link task only: isCritical() keeps hysteresis state, and
// STATUSTEXT formatting needs that task's stack.
class CriticalStateReporter {
 public:
  explicit CriticalStateReporter(bool stop_on_critical_battery)
      : stop_on_critical_battery_(stop_on_critical_battery) {}

  void update() {
    const bool driver_fault = g_motors.hasDriverFault();
    const MotorArray::WheelFaultInfo wheel = g_motors.wheelFault();
    const bool battery_critical = g_battery->isCritical();
    g_mavlink_node.setCritical(driver_fault ||
                               wheel.fault != WheelFault::kNone ||
                               battery_critical || g_motors.isInhibited());
    report(motor_fault_, driver_fault, "Motor driver fault");
    reportWheel(wheel);
    report(battery_critical_, battery_critical, "Battery critical");
    g_motors.setBatteryLock(
        stop_on_critical_battery_ &&
        battery_stop_.update(battery_critical, time_boot_ms()));
    reportBatteryLock(g_motors.isLockedForBattery());
    reportSupplyLock(g_motors.isLockedForSupply());
    reportPowerBoardLock(g_motors.isLockedForPowerBoard());
    reportRefusedCommand(g_motors.isCommandRefused());
    reportPowerOff(g_motors.isLockedForPowerOff());
  }

 private:
  static void report(bool& reported, bool active, const char* what) {
    if (active == reported) return;
    reported = active;
    g_mavlink_node.log(active ? MAV_SEVERITY_CRITICAL : MAV_SEVERITY_NOTICE,
                       active ? "%s" : "%s cleared", what);
  }

  void reportWheel(const MotorArray::WheelFaultInfo& wheel) {
    if (wheel.fault == wheel_fault_) return;
    wheel_fault_ = wheel.fault;
    if (wheel.fault == WheelFault::kNone) {
      g_mavlink_node.log(MAV_SEVERITY_NOTICE,
                         "Wheel fault cleared by a zero command");
      return;
    }
    const MotorInterface* motor = g_motors[wheel.motor];
    g_mavlink_node.log(MAV_SEVERITY_CRITICAL, "Wheel fault %s: %s",
                       motor != nullptr ? motor->name() : "?",
                       describe(wheel.fault));
  }

  // Not a fault: the link dropped or the MCU restarted during a drive.
  void reportRefusedCommand(bool refused) {
    if (refused == command_refused_) return;
    command_refused_ = refused;
    g_mavlink_node.log(refused ? MAV_SEVERITY_WARNING : MAV_SEVERITY_NOTICE,
                       "%s",
                       refused ? "Wheels locked until a zero velocity command"
                               : "Wheels unlocked by a zero velocity command");
  }

  void reportBatteryLock(bool locked) {
    if (locked == battery_locked_) return;
    battery_locked_ = locked;
    g_mavlink_node.log(locked ? MAV_SEVERITY_CRITICAL : MAV_SEVERITY_NOTICE,
                       locked
                           ? "Battery critical: wheels locked, charge it"
                           : "Battery recovered: wheels need a zero command");
  }

  void reportSupplyLock(bool locked) {
    if (locked == supply_locked_) return;
    supply_locked_ = locked;
    g_mavlink_node.log(
        locked ? MAV_SEVERITY_CRITICAL : MAV_SEVERITY_NOTICE, "%s",
        locked ? "Motor supply lost: wheels locked"
               : "Motor supply back: wheels need a zero command");
  }

  void reportPowerBoardLock(bool locked) {
    if (locked == power_board_locked_) return;
    power_board_locked_ = locked;
    g_mavlink_node.log(locked ? MAV_SEVERITY_CRITICAL : MAV_SEVERITY_NOTICE,
                       "%s",
                       locked ? "Power board silent: wheels locked"
                              : "Power board back: wheels need a zero command");
  }

  void reportPowerOff(bool locked) {
    if (locked == power_off_locked_) return;
    power_off_locked_ = locked;
    g_mavlink_node.log(MAV_SEVERITY_NOTICE,
                       "Power button: wheels locked until power-off");
  }

  // STATUSTEXT carries 50 chars; "Wheel fault fl_wheel_joint: " takes 28.
  static const char* describe(WheelFault fault) {
    switch (fault) {
      case WheelFault::kStall:
        return "stall/encoder lost";
      case WheelFault::kReverse:
        return "reversed (encoder)";
      case WheelFault::kOverspeed:
        return "overspeed (encoder)";
      case WheelFault::kOvercurrent:
        return "overcurrent";
      default:
        return "";
    }
  }

  bool motor_fault_ = false;
  WheelFault wheel_fault_ = WheelFault::kNone;
  bool battery_critical_ = false;
  bool command_refused_ = false;
  bool power_off_locked_ = false;
  bool battery_locked_ = false;
  bool supply_locked_ = false;
  bool power_board_locked_ = false;
  const bool stop_on_critical_battery_;
  BatteryStop battery_stop_;
};
