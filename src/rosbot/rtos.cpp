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

#include "rtos.hpp"

#include "battery_interface.hpp"
#include "communication_manager.hpp"
#include "critical_state.hpp"
#include "freertos.hpp"
#include "imu_calibration_runtime.hpp"
#include "imu_interface.hpp"
#include "led_indicator.hpp"
#include "mavlink_node.hpp"
#include "mavlink_types.hpp"
#include "motor_array.hpp"
#include "publishers/range_publisher.hpp"
#include "rosbot/config.hpp"
#include "task_watchdog.hpp"
#include "time_base.hpp"

void createQueues() {
  battery_queue = xQueueCreate(1, sizeof(BatteryStamped));
  imu_queue = xQueueCreate(1, sizeof(ImuStamped));
  joint_state_queue = xQueueCreate(1, sizeof(JointStateStamped));
  ranges_queue = xQueueCreate(1, sizeof(RangesStamped));
}

void batteryTask(void* p);
void imuTask(void* p);
void ledIndicatorTask(void* p);
void motorControlTask(void* p);
void rangeTask(void* p);
void linkTask(void* p);
void watchdogTask(void* p);

inline TaskConfig tasks[] = {
    {"Battery", Priority::SENSORS, Stack::XS, 10, batteryTask},
    {"Imu", Priority::SENSORS, Stack::M, 100, imuTask},
    {"LedIndicator", Priority::OBSERVING, Stack::XS, 20, ledIndicatorTask},
    {"MotorControl", Priority::CONTROL, Stack::M, 200, motorControlTask},
    {"Range", Priority::SENSORS, Stack::L, 10, rangeTask},
    {"Link", Priority::COMMUNICATION, Stack::XXL, 1000, linkTask},
    {"Watchdog", Priority::SAFETY, Stack::S, 50, watchdogTask},
};

inline TaskHandleWrapper taskHandles[sizeof(tasks) / sizeof(tasks[0])];

namespace {
// Measured worst-case gaps: see ARCHITECTURE.md "Task watchdog".
constexpr uint32_t kMotorControlMaxGapMs = 100;
constexpr uint32_t kLinkMaxGapMs = 500;
task_watchdog::Id s_wd_motor_control;
task_watchdog::Id s_wd_link;
}  // namespace

void createTasks() {
  s_wd_motor_control =
      task_watchdog::add("MotorControl", kMotorControlMaxGapMs);
  s_wd_link = task_watchdog::add("Link", kLinkMaxGapMs);
  for (size_t i = 0; i < sizeof(tasks) / sizeof(tasks[0]); i++) {
    taskHandles[i].create(tasks[i]);
  }
}

void batteryTask(void* p) {
  TickType_t period = taskGetPeriod(p);
  TickType_t wake_time = xTaskGetTickCount();
  BatteryStamped data = {};

  while (true) {
    data.timestamp_ns = rtos_timestamp_ns();
    g_battery->update();
    data.data = g_battery->getData();

    xQueueOverwrite(battery_queue, &data);
    vTaskDelayUntil(&wake_time, period);
  }
}

void imuTask(void* p) {
  TickType_t period = taskGetPeriod(p);
  TickType_t wake_time = xTaskGetTickCount();
  ImuStamped data = {};

  while (true) {
    // Before update(): the save borrows the bus for ~60 ms, and running it
    // here keeps it from ever overlapping a DMA read.
    if (imu_calibration::g_control.save_requested.exchange(false)) {
      imu_calibration::serviceSave(*g_imu);
    }
    data.timestamp_ns = rtos_timestamp_ns();
    const bool fresh = g_imu->update();
    data.data = g_imu->getData();

    if (fresh) {
      xQueueOverwrite(imu_queue, &data);
    }
    vTaskDelayUntil(&wake_time, period);
  }
}

void ledIndicatorTask(void* p) {
  TickType_t period = taskGetPeriod(p);
  TickType_t wake_time = xTaskGetTickCount();

  while (true) {
    bool battery_low = g_battery->isLow();
    const bool error_state = g_motors.hasFault();

    if (imu_calibration::sessionActive(time_boot_ms())) {
      ImuCalibrationStatus calib{};
      g_indicator.calibrating(g_imu->calibrationStatus(calib) &&
                              calib.fullyCalibrated());
    } else {
      g_indicator.update(battery_low, !g_mavlink_node.isConnected(),
                         error_state);
    }
    vTaskDelayUntil(&wake_time, period);
  }
}

void motorControlTask(void* p) {
  TickType_t period = taskGetPeriod(p);
  TickType_t wake_time = xTaskGetTickCount();
  JointStateStamped data = {};

  while (true) {
    task_watchdog::feed(s_wd_motor_control);
    data.timestamp_ns = rtos_timestamp_ns();

    g_motors.update();  // updates all motors, including encoders
    data.data = g_motors.getData();
    xQueueOverwrite(joint_state_queue, &data);

    vTaskDelayUntil(&wake_time, period);
  }
}

void rangeTask(void* p) {
  TickType_t period = taskGetPeriod(p);
  TickType_t wake_time = xTaskGetTickCount();
  RangesStamped data = {};

  while (true) {
    data.timestamp_ns = rtos_timestamp_ns();
    g_ranges.update(time_boot_ms());
    data.data = g_ranges.getData();

    xQueueOverwrite(ranges_queue, &data);
    vTaskDelayUntil(&wake_time, period);
  }
}

void linkTask(void* p) {
  TickType_t period = taskGetPeriod(p);
  TickType_t wake_time = xTaskGetTickCount();
  // Its charge level is a linear map of one voltage sample, too coarse to stop
  // the robot on.
  CriticalStateReporter critical_state(/*stop_on_critical_battery=*/false);
  while (true) {
    task_watchdog::feed(s_wd_link);
    critical_state.update();
    g_mavlink_node.loop();
    vTaskDelayUntil(&wake_time, period);
  }
}

void watchdogTask(void* p) { task_watchdog::run(taskGetPeriod(p)); }
