# Firmware safety functions

What the MCU firmware does on its own to stop the wheels when something goes
wrong, how fast, and how each function was tested. This is input for the
ROSbot / ROSbot XL technical file under the Machinery Regulation
(EU) 2023/1230, not a risk assessment. Design details live in
[ARCHITECTURE.md](../ARCHITECTURE.md).

All functions below run on the single STM32F407. None is a safety-rated
stop in the sense of ISO 13849: there is no second channel and no
hardware power cut-off of the motors.

## Functions

| Function | Detects | Reaction | Reaction time | Robots | Test |
|---|---|---|---|---|---|
| Command timeout | No wheel command for 300 ms (bridge, SBC or link down) | Motors brake, PID reset | 300 ms + one 5 ms control cycle | both | HW, ROSbot XL 2026-12-11, wheels in the air at 5 rad/s, 5 runs: commands stopped → speed below 90% after 319-325 ms (500 ms build: 519-522 ms), below 0.5 rad/s after 399-406 ms; 20 s of 100 Hz commands never tripped it. Margin, 100 Hz commands, 300 s per run: worst gap between `_motors/cmd` messages on ROSbot XL (snap `rosbot` 1.3.1, Jetson) 45 ms idle, 78 ms with all 6 cores at 100%; on ROSbot 3 (snap 1.3.0, RPi) 13 ms idle, 23 ms with all 4 cores at 100% |
| Restart lock | Non-zero wheel command after a command timeout or an MCU start | Motors stay braked until a zero-velocity command; STATUSTEXT "Wheels locked until a zero velocity command" | none, already braked | both | Host test `test_motor_array`. 2026-12-23, `MotorArray` on a PC behind the real bridge and rosbot_ros XL controllers: link drop, MCU restart and bridge restart under a constant 0.5 m/s command left the wheels stopped (the previous version drove off in all three); releasing the command unlocked them. HW, ROSbot XL 2026-12-23, wheels in the air, constant 0.3 m/s command through rosbot_ros: commands dropped → wheels stopped after 0.45 s and stayed at 0 when they returned; same after a full link loss, an MCU reset (telemetry back after 12.7 s, wheels still 0 for the next 11 s of commands) and a bridge restart; wheels drove again after the command was released; reversals did not lock them |
| Speed limit | Wheel command above 0.8 m/s for the whole robot (resultant of x and y), above 4 rad/s of rotation (about 5.3 rad/s with fixed wheels, the firmware cannot tell them apart), or above 23 rad/s for a wheel | All four wheel targets scaled down by one factor, so the path is kept. No message or parameter changes the limit; ROS can only set a lower one | with the command | ROSbot XL | Host tests `test_body_speed_limit`, `test_motor_array`. HW, ROSbot XL 2026-12-28, wheels in the air, speed from the wheel encoders: 2 m/s sent straight to `_motors/cmd` forward, back, sideways, diagonally and in a curve gave 0.79-0.80 m/s (peak 0.83 on a 0.5 s ramp), direction and curve radius kept; the previous version reached 1.12 m/s. Same result through rosbot_ros with its limits raised to 2 m/s. Rotation, 2026-12-30, mecanum geometry, wheels in the air, sent straight to `_motors/cmd`: 5.2 and 50 rad/s in place, and 4.7 rad/s with 0.1 m/s forward or sideways, gave 3.99-4.00 rad/s (peak 4.01) with the path kept; the previous version reached 4.5-5.0 rad/s. 3.14 rad/s in place, 0.8 m/s with 1.4 rad/s and 2 m/s forward gave the same result on both |
| Fatal error | Assert, stack overflow, heap exhausted, HardFault / MemManage / BusFault / UsageFault, NMI, clock failure | Every timer stopped (PWM off), MCU reset, cause kept for `/diagnostics` | immediate | both | existing, `lib/fault` |
| Task stall | `MotorControl` silent > 100 ms or `Link` silent > 500 ms | Same as fatal error, code 11 with the task name | limit + up to 20 ms | both | HW, ROSbot XL 2026-12-07: injected busy loop in `MotorControl` while driving, MCU reset with "MCU reset after a firmware fault"; ROSbot 2026-12-07 over SWD: PWM timers held in reset, fault code 11 for `MotorControl` after reboot |
| Hardware watchdog (IWDG) | Supervisor task cannot run (interrupts masked, ISR stuck, scheduler dead) | MCU reset by the IWDG, all pins Hi-Z | 170-470 ms (LSI 17-47 kHz) | both | HW, ROSbot XL 2026-12-07: interrupts masked in `MotorControl` while driving, MCU reset with "MCU reset by the hardware watchdog"; a 3 s debugger halt over SWD caused no reset; ROSbot 2026-12-07: `reset_cause` 8 after masking interrupts |
| Power button | Shutdown signal from the Power Board (button held for 0.5 s) for 100 ms | Motors brake at once and stay braked until power-off, also after a zero-velocity command; STATUSTEXT "Power button: wheels locked until power-off". Not an emergency stop: the motor supply is cut only when the SBC has shut down, about 10 s later | up to 120 ms after the signal + one 5 ms cycle | ROSbot XL | Host test `test_motor_array`. HW, ROSbot XL 2026-12-29, wheels in the air at 0.2 m/s with the command still being sent: button held, STATUSTEXT received, wheels seen to stop at once, robot switched off. Stopping time not recorded: the SBC closed the connection within 0.5 s |
| Critical battery | Charge below 5 % for 5 s without a break | Motors brake and stay braked until the charge is above 7 % and a zero-velocity command arrives; STATUSTEXT "Battery critical: wheels locked, charge it". No stop when the charge is unknown | 5 s + one 5 ms cycle | ROSbot XL | Host tests `test_battery_thresholds`, `test_motor_array`. HW, ROSbot XL 2026-12-29, wheels in the air at 0.2 m/s, critical charge simulated in a test build: lock 5.0 s after "Battery critical", wheels below 90 % speed 0.03 s and below 0.5 rad/s 0.11 s after the STATUSTEXT; drive commands had no effect while locked, nor after the release until a zero-velocity command |
| Motor supply loss | Wheel driver supply (`VMOT_MEAS`) below 6 V for 2 control cycles, for example the Power Board switch tripping while the MCU keeps running | Wheels locked until the supply is above 7 V and a zero-velocity command arrives; STATUSTEXT "Motor supply lost: wheels locked". The drivers brake only while they have power, so the wheels may roll during the loss | 2 control cycles (10 ms) once the voltage is below 6 V | ROSbot XL | Host test `test_motor_array`. HW, ROSbot XL rev 1.2 2026-12-29, wheels in the air, a test build had the Power Board switch the supply off for about 0.75 s under a constant command. Without the lock at 0.05 m/s: wheels started again by themselves after 0.67 s and peaked at 2.5 times the commanded speed. With it at 0.05 and 0.8 m/s: wheels stayed still until the command was released and sent again (at 0.8 m/s released for longer than the 0.8 s controller ramp). No false lock while driving, lowest supply 11.35 V |
| Power Board silent | No valid answer from the Power Board for 1 s (firmware v1.0.3 or newer, asked every 100 ms), for example a hung board or a loose cable | Motors brake and stay braked until it answers and a zero-velocity command arrives; STATUSTEXT "Power board silent: wheels locked" | 1 s + up to 100 ms + one 5 ms cycle | ROSbot XL | Host tests `test_power_board`, `test_motor_array`. HW, ROSbot XL rev 1.2 2026-12-29, wheels in the air at 0.2 and 0.8 m/s under a constant command, Power Board MCU halted over SWD for 3 s (firmware v1.1.0 and v1.2.0): wheels stopped within about 0.25 s of the STATUSTEXT, stayed still after the board came back and turned again only after a zero-velocity command. No false lock in normal driving |
| Motor driver fault | nFAULT from the DRV8848 | Motors brake while latched | 2 control cycles | ROSbot only (XL has no nFAULT wired) | existing |
| Wheel monitor | Stall or lost encoder (high PWM, no motion), reversed encoder (motion against the PWM), impossible encoder speed | Every wheel brakes until a zero-velocity command; `motor_faults` + flag + STATUSTEXT with the wheel | 500 ms stall, 100 ms encoder faults, + one 5 ms cycle | both | HW, both robots 2026-12-07, wheels in the air: normal driving never tripped (worst 15 ms stall-like, 5 ms reverse-like); injected lost and negated `fl` encoder tripped, all wheels stayed braked until the zero command. On the floor 2026-12-08, both robots: same sequence, a 2-3 cm step at 0.2 and 0.05 m/s and pushing a wall never tripped; smallest margin 165 ms stall-like (ROSbot crawling onto the step) |
| RAM test | Stuck or coupled SRAM cells, address decoder faults (March C-, 128 KB) | MCU halts before any motor pin is set, red LED blinks ~5 Hz; every later reset tests again, so the SBC's pin reset cannot start the firmware on bad RAM | 95.5 ms at power-on | both | HW, ROSbot 3 and XL 2026-12-08: pass; injected fault halted, blinked, and the SBC's pin reset did not restart the firmware |
| Image CRC | Corrupted flash image (CRC-32 over the whole image) | Motors braked for good, motor fault + critical HEARTBEAT, notice "Firmware CRC mismatch: motors off, reflash"; link stays up for reflashing | at boot | both | HW, ROSbot 3 2026-12-08: one flipped byte, notice shown, wheels did not move; both robots accept a correct image |
| Brown-out reset | Supply below 2.7 V (flash writes need it) | MCU held in reset | hardware | both | HW, ROSbot 3 2026-12-08: firmware set BOR level 3 itself after a power cycle; XL already had it |
| Overcurrent | Motor current (MAX22205 CSO) at the driver's limit for long: jammed gear, overload | Same as the wheel monitor, STATUSTEXT "overcurrent" | 3 s at >= 2.0 A filtered | ROSbot XL rev 1.2 only (no current sense on rev 1.1 or ROSbot) | HW, ROSbot XL rev 1.2 2026-12-08: blocked motor held at 2.26 A by the driver; floor driving, step and wall peaked at 1.86 A; with the limit lowered to 0.1 A the trip braked all wheels until the zero command |

## Why the timeouts differ

They detect different failures and react differently, so they are not meant
to share one value:

| Timeout | Where | Detects | Reaction |
|---|---|---|---|
| 200 ms | `twist_mux_controller` (rosbot_ros) | One command source stopped publishing (the pad node sends at 20 Hz) | Next source takes over, or a controlled ramp to 0; resumes by itself |
| 300 ms | `MotorArray` (this firmware) | No `_motors/cmd` at all (100 Hz): bridge, SBC or link down | Brake and restart lock |
| 3 s | `MavlinkNode` and bridge | No HEARTBEAT (1 Hz) | Link state only: LEDs, telemetry, log. Never moves or stops the wheels |

A stale source does not stop `_motors/cmd` (the controllers keep sending
zeros), so the first two never race. 200 ms in the firmware would leave
2.6x margin over the worst measured gap (78 ms) instead of 3.8x, and a false
trip needs the command released. 300 ms in the mux would add 8 cm of travel
at 0.8 m/s after every lost source.

## EMC test settings

The `emc.*` parameters of ROSbot XL (see [ROS_API.md](../ROS_API.md)) can
change the motor PWM frequency and pin edges at standstill. Every test result
above was measured with the defaults (20 kHz) and does not cover other values;
the overcurrent stop in particular was measured at 20 kHz only. Without load the
motor current reads about 0.04 A lower at 10 kHz and 0.08 A higher at 40 kHz
(ROSbot XL 2026-12-30, limit 2.0 A); under load it is not known. The bridge restores the
defaults when it restarts and reports active settings as a warning.

## Known gaps

Planned as separate changes:

- Emergency stop: no hardware input; needs a hardware decision first.
- Overcurrent on ROSbot and XL rev 1.1: no current sensor.

The task watchdog limits were measured on both robots (worst gaps 5 ms and
1 ms). On ROSbot that was without the ROS bridge, so the serial link was
loaded with random data rather than real MAVLink traffic.
