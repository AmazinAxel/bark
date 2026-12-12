#pragma once

#include <Arduino.h>

// Code reached from the stepper ISR must live in RAM — a flash cache miss
// (triggered by WiFi or LittleFS activity on the other core) would otherwise
// stall step generation and show up as a stutter in the plot.
#include "esp_attr.h"
#include "soc/gpio_struct.h"
#include "xtensa/core-macros.h"

// Arduino's digitalWrite() and delayMicroseconds() live in FLASH on this core
// (verified: 0x420116e8 and 0x42011768, outside the IRAM window). Calling
// them from an ESP_INTR_FLAG_IRAM handler panics with "Cache disabled but
// cached memory region accessed" as soon as anything writes to flash — which
// LittleFS and the WiFi stack both do. The ISR must use these instead.

// Write-1-to-set / write-1-to-clear: no read-modify-write, no races.
static inline void IRAM_ATTR isr_pin_write(uint8_t pin, bool level) {
    if (pin < 32) {
        if (level) GPIO.out_w1ts = (1u << pin);
        else       GPIO.out_w1tc = (1u << pin);
    } else {
        if (level) GPIO.out1_w1ts.val = (1u << (pin - 32));
        else       GPIO.out1_w1tc.val = (1u << (pin - 32));
    }
}

// Spin until `us` have passed since cycle count `start` (XTHAL_GET_CCOUNT()).
// The firmware's one deliberate wait: the remainder of the A4988's minimum
// STEP high time, after the ISR has done its math during the pulse. F_CPU is
// 240MHz whenever steps run; the count wraps but unsigned subtraction
// handles it.
static inline void IRAM_ATTR isr_delay_us_since(uint32_t start, uint32_t us) {
    uint32_t cycles = us * (F_CPU / 1000000);
    while ((XTHAL_GET_CCOUNT() - start) < cycles) { }
}

// ───── Hardware pins (XIAO ESP32-S3 + A4988 + servo) ─────
// The D0-D10 aliases map to the same physical pads as the RP2040 XIAO this
// replaced, so the Blot carrier board works unchanged.
#define PIN_MOTOR1_STEP  D10
#define PIN_MOTOR1_DIR   D9
#define PIN_MOTOR2_STEP  D8
#define PIN_MOTOR2_DIR   D7
#define PIN_DRIVER_EN    D1
#define PIN_SERVO        D6

// ───── Mechanical constants ─────
// 200 full steps/rev * 16 microsteps / (20 teeth * 2mm pitch) = 80 steps/mm
// This is motor-space steps-per-mm (not Cartesian). Both motors use the
// same value because they're identical.
#define STEPS_PER_MM     80.0f

// Feedrate a job's G1 moves use until its first F word.
#define DEFAULT_FEEDRATE_MM_MIN  8000.0f

// ───── Motor limits ─────
// Motor-space caps measured by the calibrator (docs/CALIBRATION.md): real
// hardware limits, exceeding them skips steps. They bind on every move;
// the quality presets (settings.cpp) only set the Cartesian caps below them.
#define MOTOR_MAX_RATE_MM_MIN  13121.0f   // mm/min, one motor
#define MOTOR_MAX_ACCEL_MM_S2  19927.0f   // mm/s², one motor

// ───── Work envelope ─────
// Physical Blot work area: 125 × 125 mm, measured from wherever the pen sat
// at power-on (machine 0,0). Jobs set their own origin with `G92 X0 Y0`.
#define MAX_X_MM   125.0f
#define MAX_Y_MM   125.0f

// ───── Servo / pen ─────
// Standard position servo: 1000 = one end, 1500 = center, 2000 = other end.
#define PEN_UP_US        1000
#define PEN_DOWN_US      1350
#define PEN_MOVE_MS        60   // time for servo to reach target position

// ───── Planner ─────
#define PLANNER_BUFFER_SIZE   16        // number of blocks — must be power of 2
// Most planner blocks one G-code line can queue: two pen commands (the
// tokenizer allows at most two M-codes) plus one move. job_service() only
// feeds a line when this many slots are free, so queueing never fails for
// lack of room and nothing ever has to wait for a slot.
#define MAX_BLOCKS_PER_LINE    3

// ───── Stepper ISR ─────
// Minimum step pulse HIGH time for A4988 (datasheet: 1 µs). We hold 2 µs.
#define STEP_PULSE_US         2
// Minimum interval between scheduled step events. A step ISR that runs late
// catches up (stepper.cpp arm_next()), so two events can then be closer.
#define MIN_STEP_INTERVAL_US  25        // → max ~40 kHz step events / 500 mm/s

// ───── G-code ─────
#define LINE_BUFFER_SIZE     96
