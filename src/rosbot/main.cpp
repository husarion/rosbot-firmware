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

#include <cstdio>
#include <cstring>

#include "battery_adc.hpp"
#include "battery_interface.hpp"
#include "boot_option.hpp"
#include "clock.hpp"
#include "communication_manager.hpp"
#include "fault.hpp"
#include "firmware_id.hpp"
#include "hardware_encoder.hpp"
#include "imu_bno055.hpp"
#include "imu_calibration_boot.hpp"
#include "led_indicator.hpp"
#include "mavlink_node.hpp"
#include "mcu_health.hpp"
#include "motor_array.hpp"
#include "motor_hi_z.hpp"
#include "persistent_config.hpp"
#include "range_array.hpp"
#include "range_vl53l0.hpp"
#include "rosbot/config.hpp"
#include "rtos.hpp"
#include "self_test.hpp"

// ───────── Battery ─────────
BatteryAdc battery_adc(battery_adc_config);

// ───────── Encoders ─────────
static HardwareEncoder enc_fl(enc_fl_config);
static HardwareEncoder enc_fr(enc_fr_config);
static HardwareEncoder enc_rl(enc_rl_config);
static HardwareEncoder enc_rr(enc_rr_config);

// ───────── IMU ─────────
ImuBno055 imu_bno055(imu_bno055_config);

// ───────── Motors ─────────
static MotorHiZ motor_fl(motor_fl_config, &enc_fl, PIDController(pid_config));
static MotorHiZ motor_fr(motor_fr_config, &enc_fr, PIDController(pid_config));
static MotorHiZ motor_rl(motor_rl_config, &enc_rl, PIDController(pid_config));
static MotorHiZ motor_rr(motor_rr_config, &enc_rr, PIDController(pid_config));
static MotorInterface* motors[] = {&motor_fl, &motor_fr, &motor_rl, &motor_rr};

// ───────── Ranges ─────────
RangeVl53l0x range_fl(range_fl_config);
RangeVl53l0x range_fr(range_fr_config);
RangeVl53l0x range_rl(range_rl_config);
RangeVl53l0x range_rr(range_rr_config);
static RangeInterface* range_sensors[] = {&range_fl, &range_fr, &range_rl,
                                          &range_rr};

// ───────── Extern variables ─────────
BatteryInterface* g_battery = &battery_adc;
ImuInterface* g_imu = &imu_bno055;
LedIndicator g_indicator(led_status_config);
MotorArray g_motors(motors, wheel_monitor_config, driver_groups);
RangeArray g_ranges(range_sensors);

// Resolved once by resolveBootAction() at the very start of setup(),
// before anything else reads PUSH_BUTTON1/2 — see boot_option.hpp.
// kChangeTransport and kCalibrateImu are mutually exclusive by
// construction (one gesture, classified by hold duration), so no extra
// coordination is needed here.
static bool s_transport_diagnostic_requested = false;

bool useAlt() { return s_transport_diagnostic_requested; }

CommunicationManagerConfig communication_config = {
    .primary_type = TransportType::kSerial,
    .primary_serial = SBC_SERIAL_CONFIG,
    .diagnostic_serial = DIAGNOSTIC_SERIAL_CONFIG,
    .useDiagnosticCondition = useAlt,
    // BootOption already confirmed the choice on the green LED(s) before
    // selectTransport() runs — no separate signal needed here.
    .onDiagnosticSelected = nullptr};
CommunicationManager g_comm_mgr(communication_config);

static float supplyVoltage() { return g_battery->getData().voltage; }

void boardPeripheralsInit() {
  // Initialize Buttons
  PUSH_BUTTON1.setAsInput(platform::Pull::kUp);
  PUSH_BUTTON2.setAsInput(platform::Pull::kUp);

  // Initialize LEDs
  RED_LED.setAsOutput(true);
  GRN_LED.setAsOutput(false);
  GRN_LED2.setAsOutput(false);

  // Select BNO055 I2C address 0x29 before powering the sensor: COM3 must
  // have a defined level at boot and the line has no pull resistor.
  IMU_ADDR_SEL.setAsOutput(true);

  // Enable power for IMU sensor
  IMU_POWER_ON.setAsOutput(true);

  // Initialize I2C
  imu_i2c.init();
  range_i2c.init();

  platform::clock::delayMs(20);
}

// Lives in .data so g_comm_mgr's ns_default pointer stays valid.
static persistent_config::Config s_persistent;

// "rosbot v2.6.0 mavlink sha256:1a2b3c4d5e6f": the image hash prefix lets
// a log tell builds of the same version apart.
static const char* bootBanner() {
  static char banner[64];
  const uint8_t* sha = firmware_id::imageSha256();
  int n = std::snprintf(banner, sizeof(banner),
                        "rosbot " FW_VERSION " mavlink sha256:");
  for (int i = 0; i < 6 && n > 0 && n + 2 < static_cast<int>(sizeof(banner));
       ++i) {
    n += std::snprintf(banner + n, sizeof(banner) - n, "%02x", sha[i]);
  }
  return banner;
}

/*───────── Setup ─────────*/
// Called from main() (boards/stm32f407/system.cpp).
extern "C" void setup() {
  platform::clock::init();
  const FaultInfo fault = consumeFaultInfo();
  const bool fault_reset = fault.fault_reset;
  const uint16_t reset_cause = diagnostics::captureResetCause(
      fault.fault_reset, fault.code, fault.pc, fault.task);
  const self_test::Result self_test =
      self_test::run(reset_cause & diagnostics::kResetSoftware);
  firmware_id::init();
  boardPeripheralsInit();

  // Resolve the boot gesture before anything else touches the buttons —
  // see boot_option.hpp. rosbot has two interchangeable buttons; either
  // one qualifies.
  static constexpr Pin boot_buttons[] = {PUSH_BUTTON1, PUSH_BUTTON2};
  const BootOptionConfig boot_option_config = {
      .buttons = boot_buttons,
      .green_leds = green_leds,
  };
  const BootAction boot_action = resolveBootAction(boot_option_config);
  s_transport_diagnostic_requested =
      boot_action == BootAction::kChangeTransport;
  const bool imu_calibration_requested =
      boot_action == BootAction::kCalibrateImu;

  s_persistent = persistent_config::load();
  g_comm_mgr.setNamespaceDefault(s_persistent.ns);

  g_comm_mgr.init();
  // useAlt() already returns a fixed value decided by resolveBootAction()
  // above — no need for selectTransport()'s own ~1.5 s polling window on
  // top of it. timeout_ms=1 still lets its single check fire.
  const SerialConfig* transport = g_comm_mgr.selectTransport(1);
  g_comm_mgr.configureNamespace();

  persistent_config::Config now{};
  std::strncpy(now.ns, g_comm_mgr.getNamespace(),
               persistent_config::kNamespaceMaxLen);
  now.ns[persistent_config::kNamespaceMaxLen - 1] = '\0';
  now.has_imu_calibration = s_persistent.has_imu_calibration;
  now.imu_calibration = s_persistent.imu_calibration;

  // The debug UART is a rear-panel header with no SBC wiring, so calibration
  // progress is mirrored onto the SBC link as well — see
  // imu_calibration_boot.hpp. Skipped when the FTDI itself is the link.
  platform::Uart* link_serial =
      (transport != nullptr && g_comm_mgr.hasDebugSerial()) ? transport->uart
                                                            : nullptr;

  battery_adc.init();
  const bool imu_ready = imu_bno055.init();
  if (imu_ready) {
    // The saved offsets go in after the window, and only if it failed:
    // loaded before it, they made the chip report gyro/accel/mag 3 at once,
    // so the window "succeeded" instantly and saved them again (HW, ROSbot
    // XL, 2026-11-20).
    bool calibrated_now = false;
    if (imu_calibration_requested) {
      ImuCalibrationOffsets captured{};
      if (imu_calibration_boot::run(imu_bno055, RED_LED, green_leds, captured,
                                    g_comm_mgr.debugSerial(), link_serial)) {
        now.has_imu_calibration = true;
        now.imu_calibration = captured;
        calibrated_now = true;
      }
    }
    if (now.has_imu_calibration && !calibrated_now) {
      imu_bno055.applyCalibrationOffsets(now.imu_calibration);
    }
  } else {
    if (g_comm_mgr.hasDebugSerial()) {
      g_comm_mgr.debugSerial()->printf("IMU init failed: BNO055 not found\r\n");
    }
    // Only on a calibration boot: that is when someone on the SBC is reading
    // the link for text. On a normal boot the host expects MAVLink here.
    if (imu_calibration_requested && link_serial != nullptr) {
      link_serial->printf("IMU init failed: BNO055 not found\r\n");
    }
  }
  persistent_config::save(now);

  g_indicator.init();
  for (auto* m : {&motor_fl, &motor_fr, &motor_rl, &motor_rr}) {
    m->setSupplyVoltageProvider(supplyVoltage);
  }
  g_motors.init();  // motors own encoders → enc init happens here
  g_ranges.init();

  g_mavlink_node.setNamespace(g_comm_mgr.getNamespace());
  g_mavlink_node.setDiagnosticSerial(g_comm_mgr.debugSerial(),
                                     g_comm_mgr.debugMutex());
  if (!self_test.image_ok) {
    g_motors.inhibit();
    g_mavlink_node.setBootNotice("Firmware CRC mismatch: motors off, reflash");
  } else if (fault_reset) {
    g_mavlink_node.setBootNotice("MCU reset after a firmware fault");
  } else if (reset_cause & diagnostics::kResetIwdg) {
    g_mavlink_node.setBootNotice("MCU reset by the hardware watchdog");
  } else if (self_test.bor == self_test::Bor::kFailed) {
    g_mavlink_node.setBootNotice("Brown-out reset level could not be set");
  }
  g_mavlink_node.setBootBanner(bootBanner());
  g_mavlink_node.begin();

  // RTOS
  createQueues();
  createTasks();
  vTaskStartScheduler();
}
