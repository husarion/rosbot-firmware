/* Copyright 2026 Husarion S.A.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/* Overrides the weak Reset_Handler of the CMSIS startup file. After a
 * power-on or brown-out reset it runs a March C- test over the whole SRAM
 * before anything lives there, then does what the CMSIS one does. The test
 * uses registers only. Its result goes to ram_test_status in CCM, which
 * startup never clears, so it survives the other resets: the SBC resets the
 * MCU by its pin, and that must not skip a RAM that already failed. A failed
 * RAM stops the MCU here until power is cut, before any motor pin is
 * configured, with the red status LED (FAULT_LED_PIN on port E, set per
 * board in cmake/CMakeLists.txt) blinking at ~5 Hz. */

  .syntax unified
  .cpu cortex-m4
  .thumb

  .equ RCC_AHB1ENR, 0x40023830
  .equ RCC_CSR, 0x40023874
  .equ RCC_CSR_POWER_ON, 0x0A000000 /* PORRSTF | BORRSTF */
  .equ GPIOE_MODER, 0x40021000
  .equ GPIOE_ODR, 0x40021014
  .equ DEMCR, 0xE000EDFC
  .equ DWT_CTRL, 0xE0001000
  .equ DWT_CYCCNT, 0xE0001004
  .equ RAM_START, 0x20000000
  .equ RAM_END, 0x20020000
  .equ RAM_TEST_PASSED, 0x52414D50 /* "RAMP" */
  .equ RAM_TEST_FAILED, 0x52414D46 /* "RAMF" */
  .equ BLINK_LOOPS, 400000 /* ~100 ms on the 16 MHz RC */

  .section .text.Reset_Handler
  .global Reset_Handler
  .type Reset_Handler, %function
Reset_Handler:
  ldr sp, =_estack
  ldr r7, =ram_test_status

  ldr r0, =RCC_CSR
  ldr r0, [r0]
  tst r0, #RCC_CSR_POWER_ON
  bne ram_test
  ldr r0, [r7]
  ldr r1, =RAM_TEST_FAILED
  cmp r0, r1
  beq fault_blink
  b data_init

ram_test:
  ldr r0, =DEMCR
  ldr r1, [r0]
  orr r1, r1, #0x01000000 /* TRCENA */
  str r1, [r0]
  ldr r0, =DWT_CYCCNT
  movs r1, #0
  str r1, [r0]
  ldr r0, =DWT_CTRL
  ldr r1, [r0]
  orr r1, r1, #1 /* CYCCNTENA */
  str r1, [r0]

  ldr r0, =RAM_START
  ldr r1, =RAM_END
  bl march_c_minus

  ldr r1, =DWT_CYCCNT
  ldr r1, [r1]
  str r1, [r7, #4]
  str r0, [r7, #8]
  cbnz r0, ram_failed
  ldr r0, =RAM_TEST_PASSED
  str r0, [r7]
  b data_init

ram_failed:
  ldr r0, =RAM_TEST_FAILED
  str r0, [r7]
fault_blink:
  ldr r0, =RCC_AHB1ENR
  ldr r1, [r0]
  orr r1, r1, #0x10 /* GPIOEEN */
  str r1, [r0]
  ldr r0, =GPIOE_MODER
  ldr r1, [r0]
  bic r1, r1, #(3 << (2 * FAULT_LED_PIN))
  orr r1, r1, #(1 << (2 * FAULT_LED_PIN))
  str r1, [r0]
  ldr r0, =GPIOE_ODR
  movs r2, #(1 << FAULT_LED_PIN)
blink:
  ldr r1, [r0]
  eors r1, r1, r2
  str r1, [r0]
  ldr r3, =BLINK_LOOPS
delay:
  subs r3, r3, #1
  bne delay
  b blink

data_init:
  ldr r0, =_sdata
  ldr r1, =_edata
  ldr r2, =_sidata
copy_data:
  cmp r0, r1
  bhs zero_bss
  ldr r3, [r2], #4
  str r3, [r0], #4
  b copy_data

zero_bss:
  ldr r0, =_sbss
  ldr r1, =_ebss
  movs r2, #0
zero_loop:
  cmp r0, r1
  bhs start
  str r2, [r0], #4
  b zero_loop

start:
  bl SystemInit
  bl __libc_init_array
  bl main
1:
  b 1b
  .size Reset_Handler, .-Reset_Handler

/* March C- on 32-bit words, [r0, r1): {up w0} {up r0 w1} {up r1 w0}
 * {down r0 w1} {down r1 w0} {down r0}. Returns 0 in r0, or the address of
 * the first word that read back wrong. Uses r2-r5, no stack. */
  .section .text.march_c_minus
  .type march_c_minus, %function
march_c_minus:
  movs r2, #0
  mvn r3, #0

  mov r4, r0
m0:
  str r2, [r4], #4
  cmp r4, r1
  blo m0
#ifdef SELF_TEST_INJECT_RAM_FAULT
  str r3, [r0, #0x100]
#endif

  mov r4, r0
m1:
  ldr r5, [r4]
  cmp r5, r2
  bne march_fail
  str r3, [r4], #4
  cmp r4, r1
  blo m1

  mov r4, r0
m2:
  ldr r5, [r4]
  cmp r5, r3
  bne march_fail
  str r2, [r4], #4
  cmp r4, r1
  blo m2

  mov r4, r1
m3:
  ldr r5, [r4, #-4]!
  cmp r5, r2
  bne march_fail
  str r3, [r4]
  cmp r4, r0
  bhi m3

  mov r4, r1
m4:
  ldr r5, [r4, #-4]!
  cmp r5, r3
  bne march_fail
  str r2, [r4]
  cmp r4, r0
  bhi m4

  mov r4, r1
m5:
  ldr r5, [r4, #-4]!
  cmp r5, r2
  bne march_fail
  cmp r4, r0
  bhi m5

  movs r0, #0
  bx lr

march_fail:
  mov r0, r4
  bx lr
  .size march_c_minus, .-march_c_minus
