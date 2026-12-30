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

#include <lwip/tcp.h>

#include <atomic>
#include <cstring>

#include "animations/led_animations.hpp"
#include "battery_interface.hpp"
#include "communication_manager.hpp"
#include "critical_state.hpp"
#include "fan.hpp"
#include "freertos.hpp"
#include "imu_calibration_runtime.hpp"
#include "imu_interface.hpp"
#include "led_indicator.hpp"
#include "led_strip.hpp"
#include "mavlink_node.hpp"
#include "mavlink_types.hpp"
#include "motion_detector.hpp"
#include "motor_array.hpp"
#include "motor_supply_monitor.hpp"
#include "ntc.hpp"
#include "power_board.hpp"
#include "rosbot_xl/config.hpp"
#include "task_watchdog.hpp"
#include "time_base.hpp"

extern FanController g_fan;
extern PowerBoard power_board;

void createQueues() {
  battery_queue = xQueueCreate(1, sizeof(BatteryStamped));
  imu_queue = xQueueCreate(1, sizeof(ImuStamped));
  joint_state_queue = xQueueCreate(1, sizeof(JointStateStamped));
  led_strip_queue = xQueueCreate(1, sizeof(LedFrameMsg));
}

void hwMonitorTask(
    void* p);  // Bat + Fan + Indicator: Merged due limited stack size
void imuTask(void* p);
void ledStripTask(void* p);
void motorControlTask(void* p);
void shutdownTask(void* p);
void linkTask(void* p);
void watchdogTask(void* p);

TaskConfig tasks[] = {
    {"HwMonitor", Priority::OBSERVING, Stack::M, 10, hwMonitorTask},
    {"Imu", Priority::SENSORS, Stack::M, 100, imuTask},
    {"LedStrip", Priority::OBSERVING, Stack::M, 30, ledStripTask},
    {"MotorControl", Priority::CONTROL, Stack::M, 200, motorControlTask},
    {"Shutdown", Priority::OBSERVING, Stack::M, 50, shutdownTask},
    {"Link", Priority::COMMUNICATION, Stack::XXL, 1000, linkTask},
    {"Watchdog", Priority::SAFETY, Stack::S, 50, watchdogTask},
};

TaskHandleWrapper taskHandles[sizeof(tasks) / sizeof(tasks[0])];

namespace {
// Measured worst-case gaps: see ARCHITECTURE.md "Task watchdog".
constexpr uint32_t kMotorControlMaxGapMs = 100;
constexpr uint32_t kLinkMaxGapMs = 500;
task_watchdog::Id s_wd_motor_control;
task_watchdog::Id s_wd_link;
// Written by MotorControl, read by LedStrip.
std::atomic<bool> s_moving{false};
}  // namespace

void createTasks() {
  s_wd_motor_control =
      task_watchdog::add("MotorControl", kMotorControlMaxGapMs);
  s_wd_link = task_watchdog::add("Link", kLinkMaxGapMs);
  for (size_t i = 0; i < sizeof(tasks) / sizeof(tasks[0]); i++) {
    taskHandles[i].create(tasks[i]);
  }
}

void hwMonitorTask(void* p) {
  TickType_t period = taskGetPeriod(p);
  TickType_t wake_time = xTaskGetTickCount();
  BatteryStamped data = {};
  uint32_t last_battery_ms = 0;
  uint32_t last_request_ms = 0;
  uint32_t last_flags_ms = 0;
  TickType_t last_fan_update = 0;
  bool board_info_pending = false;

  while (true) {
    // LED Indicator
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

    // Replies are picked up on later ticks; update() no longer waits for them.
    power_board.update();
    g_motors.setPowerBoardLock(power_board.silent(time_boot_ms()));
    if (power_board.hasBatteryUpdate()) {
      data.timestamp_ns = rtos_timestamp_ns();
      data.data = power_board.getData();
      xQueueOverwrite(battery_queue, &data);
    }

    const TickType_t now = xTaskGetTickCount();
    if (now - last_fan_update > pdMS_TO_TICKS(1000)) {
      float temp = ntc.readCelsius();
      g_fan.update(temp);
      last_fan_update = now;
    }

    const uint32_t now_ms = time_boot_ms();
    switch (pbNextRequest(power_board.batteryPollPeriodMs(),
                          now_ms - last_battery_ms, now_ms - last_request_ms,
                          now_ms - last_flags_ms, board_info_pending)) {
      case PbRequest::BatteryState:
        power_board.requestBatteryState();
        last_battery_ms = now_ms;
        last_request_ms = now_ms;
        board_info_pending = power_board.needsInfo();
        break;
      case PbRequest::BoardInfo:
        power_board.requestInfo();
        last_request_ms = now_ms;
        board_info_pending = false;
        break;
      case PbRequest::ParamFlags:
        power_board.requestParamFlags();
        last_request_ms = now_ms;
        last_flags_ms = now_ms;
        break;
      case PbRequest::None:
        break;
    }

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
    if (g_imu->update()) {
      data.data = g_imu->getData();
      xQueueOverwrite(imu_queue, &data);
    }
    vTaskDelayUntil(&wake_time, period);
  }
}

void ledStripTask(void* p) {
  TickType_t period = taskGetPeriod(p);
  TickType_t wake_time = xTaskGetTickCount();

  LedFrameMsg frame;
  const TickType_t timeout = pdMS_TO_TICKS(LED_STRIP_TIMEOUT_MS);
  const TickType_t idle_period = pdMS_TO_TICKS(IDLE_ANIMATION_CHANGE_MS);
  const TickType_t interval = pdMS_TO_TICKS(IDLE_ANIMATION_INTERVAL_MS);

  TickType_t last_msg_time = 0;
  TickType_t last_idle_change = 0;
  int idle_state = 0;
  bool reset = true;
  bool moving_shown = false;
  uint32_t moving_start_ms = 0;
  IdleAnimation idle_animation(
      [] { return s_moving.load(std::memory_order_relaxed); });

  while (true) {
    TickType_t now = xTaskGetTickCount();

    g_led_strip.applyClockRequest();
    if (xQueueReceive(led_strip_queue, &frame, 0) == pdTRUE) {
      g_led_strip.setFromRGB8(frame.rgb_data, frame.pixel_count);
      g_led_strip.show();
      last_msg_time = now;
      idle_state = 0;
      reset = true;
      moving_shown = false;
    } else if ((now - last_msg_time) > timeout &&
               s_moving.load(std::memory_order_relaxed)) {
      if (!moving_shown) {
        moving_start_ms = time_boot_ms();
        moving_shown = true;
      }
      showMovingFrame(g_led_strip, time_boot_ms() - moving_start_ms);
      idle_state = 0;
      reset = true;
    } else if ((now - last_msg_time) > timeout &&
               ((now - last_idle_change) > idle_period || moving_shown)) {
      moving_shown = false;
      if (idle_state == 0) {
        idle_animation.run(g_led_strip, 0xA0, 0xA0, 0xA0, interval, reset);
        idle_state = 1;
        reset = false;
      } else {
        idle_animation.run(g_led_strip, 0xA0, 0x00, 0x00, interval);
        idle_state = 0;
      }

      last_idle_change = now;
      // The animation blocks for seconds; without this, vTaskDelayUntil would
      // return at once until the missed periods are caught up.
      wake_time = xTaskGetTickCount();
    }
    vTaskDelayUntil(&wake_time, period);
  }
}

void motorControlTask(void* p) {
  TickType_t period = taskGetPeriod(p);
  TickType_t wake_time = xTaskGetTickCount();
  JointStateStamped data = {};
  MotionDetector motion;
  MotorSupplyMonitor supply;

  while (true) {
    task_watchdog::feed(s_wd_motor_control);
    data.timestamp_ns = rtos_timestamp_ns();

    g_motors.setSupplyLock(
        supply.update(MOTOR_SUPPLY_SENSE.read() * MOTOR_SUPPLY_ADC_TO_VOLT));
    g_motors.update();  // updates all motors, including encoders
    data.data = g_motors.getData();
    xQueueOverwrite(joint_state_queue, &data);

    const bool may_drive =
        g_motors.isDriversEnabled() && !g_motors.hasFault() &&
        !g_motors.isWatchdogExpired() && !g_motors.awaitingZeroCommand() &&
        !g_motors.isLockedForPowerOff() && !g_motors.isLockedForBattery() &&
        !g_motors.isLockedForSupply() && !g_motors.isLockedForPowerBoard();
    bool wheel_active = false;
    for (uint8_t i = 0; i < data.data.count; ++i) {
      wheel_active |=
          MotionDetector::wheelActive(g_motors[i]->getData().target_velocity,
                                      data.data.velocity[i], may_drive);
    }
    s_moving.store(motion.update(wheel_active, time_boot_ms()),
                   std::memory_order_relaxed);

    vTaskDelayUntil(&wake_time, period);
  }
}

namespace {

// Served by rosbot-snap's db-server on the SBC.
constexpr uint16_t kShutdownPort = 3000;

// Runs in the ethernet_scheduler task (lib/ethernet), which owns lwIP.
err_t onShutdownConnected(void* /*arg*/, tcp_pcb* pcb, err_t /*err*/) {
  constexpr char kHead[] = "GET /shutdown HTTP/1.1\r\nHost: ";
  constexpr char kTail[] = "\r\nConnection: close\r\n\r\n";
  constexpr uint8_t kMore = TCP_WRITE_FLAG_COPY | TCP_WRITE_FLAG_MORE;
  const char* host = ipaddr_ntoa(&pcb->remote_ip);
  if (tcp_write(pcb, kHead, sizeof(kHead) - 1, kMore) != ERR_OK ||
      tcp_write(pcb, host, std::strlen(host), kMore) != ERR_OK ||
      tcp_write(pcb, kTail, sizeof(kTail) - 1, TCP_WRITE_FLAG_COPY) != ERR_OK ||
      tcp_close(pcb) != ERR_OK) {
    tcp_abort(pcb);
    return ERR_ABRT;
  }
  return ERR_OK;
}

// lwIP (NO_SYS) is not thread-safe: start the connection under a critical
// section (tcp_connect() does not wait, so masking the tick is fine) and let
// the callback send the request from the ethernet_scheduler task.
void sendShutdownRequest() {
  ip_addr_t addr = SBC_IP;
  taskENTER_CRITICAL();
  tcp_pcb* pcb = tcp_new();
  if (pcb != nullptr &&
      tcp_connect(pcb, &addr, kShutdownPort, onShutdownConnected) != ERR_OK) {
    tcp_abort(pcb);
  }
  taskEXIT_CRITICAL();
}

}  // namespace

void shutdownTask(void* p) {
  // 100 ms at 50 Hz: a glitch on the line must not stop the robot for good.
  constexpr uint8_t kConfirmSamples = 5;
  TickType_t period = taskGetPeriod(p);
  TickType_t wake_time = xTaskGetTickCount();
  uint8_t samples = 0;

  while (true) {
    samples = PB_SHD_DETECT.read() ? samples + 1 : 0;
    if (samples >= kConfirmSamples) {
      g_motors.lockForPowerOff();
      sendShutdownRequest();

      vTaskDelay(pdMS_TO_TICKS(SHUTDOWN_WAIT_MS));
      PB_SHD_CONFIRM.set();
      vTaskSuspend(nullptr);
    }
    vTaskDelayUntil(&wake_time, period);
  }
}

void linkTask(void* p) {
  TickType_t period = taskGetPeriod(p);
  TickType_t wake_time = xTaskGetTickCount();
  CriticalStateReporter critical_state(/*stop_on_critical_battery=*/true);

  while (true) {
    task_watchdog::feed(s_wd_link);
    critical_state.update();
    g_mavlink_node.loop();
    vTaskDelayUntil(&wake_time, period);
  }
}

void watchdogTask(void* p) { task_watchdog::run(taskGetPeriod(p)); }
