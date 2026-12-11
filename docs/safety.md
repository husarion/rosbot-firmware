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
| Fatal error | Assert, stack overflow, heap exhausted, HardFault / MemManage / BusFault / UsageFault, NMI, clock failure | Every timer stopped (PWM off), MCU reset, cause kept for `/diagnostics` | immediate | both | existing, `lib/fault` |
| Task stall | `MotorControl` silent > 100 ms or `Link` silent > 500 ms | Same as fatal error, code 11 with the task name | limit + up to 20 ms | both | HW, ROSbot XL 2026-12-07: injected busy loop in `MotorControl` while driving, MCU reset with "MCU reset after a firmware fault"; ROSbot 2026-12-07 over SWD: PWM timers held in reset, fault code 11 for `MotorControl` after reboot |
| Hardware watchdog (IWDG) | Supervisor task cannot run (interrupts masked, ISR stuck, scheduler dead) | MCU reset by the IWDG, all pins Hi-Z | 170-470 ms (LSI 17-47 kHz) | both | HW, ROSbot XL 2026-12-07: interrupts masked in `MotorControl` while driving, MCU reset with "MCU reset by the hardware watchdog"; a 3 s debugger halt over SWD caused no reset; ROSbot 2026-12-07: `reset_cause` 8 after masking interrupts |
| Motor driver fault | nFAULT from the DRV8848 | Motors brake while latched | 2 control cycles | ROSbot only (XL has no nFAULT wired) | existing |
| Wheel monitor | Stall or lost encoder (high PWM, no motion), reversed encoder (motion against the PWM), impossible encoder speed | Every wheel brakes until a zero-velocity command; `motor_faults` + flag + STATUSTEXT with the wheel | 500 ms stall, 100 ms encoder faults, + one 5 ms cycle | both | HW, both robots 2026-12-07, wheels in the air: normal driving never tripped (worst 15 ms stall-like, 5 ms reverse-like); injected lost and negated `fl` encoder tripped, all wheels stayed braked until the zero command. On the floor 2026-12-08, both robots: same sequence, a 2-3 cm step at 0.2 and 0.05 m/s and pushing a wall never tripped; smallest margin 165 ms stall-like (ROSbot crawling onto the step) |
| RAM test | Stuck or coupled SRAM cells, address decoder faults (March C-, 128 KB) | MCU halts before any motor pin is set, red LED blinks ~5 Hz; every later reset tests again, so the SBC's pin reset cannot start the firmware on bad RAM | 95.5 ms at power-on | both | HW, ROSbot 3 and XL 2026-12-08: pass; injected fault halted, blinked, and the SBC's pin reset did not restart the firmware |
| Image CRC | Corrupted flash image (CRC-32 over the whole image) | Motors braked for good, motor fault + critical HEARTBEAT, notice "Firmware CRC mismatch: motors off, reflash"; link stays up for reflashing | at boot | both | HW, ROSbot 3 2026-12-08: one flipped byte, notice shown, wheels did not move; both robots accept a correct image |
| Brown-out reset | Supply below 2.7 V (flash writes need it) | MCU held in reset | hardware | both | HW, ROSbot 3 2026-12-08: firmware set BOR level 3 itself after a power cycle; XL already had it |
| Overcurrent | Motor current (MAX22205 CSO) at the driver's limit for long: jammed gear, overload | Same as the wheel monitor, STATUSTEXT "overcurrent" | 3 s at >= 2.0 A filtered | ROSbot XL rev 1.2 only (no current sense on rev 1.1 or ROSbot) | HW, ROSbot XL rev 1.2 2026-12-08: blocked motor held at 2.26 A by the driver; floor driving, step and wall peaked at 1.86 A; with the limit lowered to 0.1 A the trip braked all wheels until the zero command |

## Known gaps

Planned as separate changes:

- Emergency stop: no hardware input; needs a hardware decision first.
- Overcurrent on ROSbot and XL rev 1.1: no current sensor.

The task watchdog limits were measured on both robots (worst gaps 5 ms and
1 ms). On ROSbot that was without the ROS bridge, so the serial link was
loaded with random data rather than real MAVLink traffic.
