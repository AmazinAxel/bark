// Host stand-in for the Arduino/ESP-IDF surface the firmware uses. Hardware
// effects (pins, timers, flash, CPU clock) are routed into sim.cpp, which
// models time and checks every edge.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <math.h>

#define IRAM_ATTR
#define F_CPU 240000000L
#define OUTPUT 1
#define HIGH 1
#define LOW 0

static const uint8_t LED_BUILTIN = 21;
static const uint8_t D1 = 2;
static const uint8_t D6 = 43;
static const uint8_t D7 = 44;
static const uint8_t D8 = 7;
static const uint8_t D9 = 8;
static const uint8_t D10 = 9;

// sim.cpp
void sim_pin_write(uint8_t pin, bool level);
void sim_set_cpu_mhz(uint32_t mhz);

// Core 3 ignores digitalWrite() on a pin pinMode() hasn't set up, so the
// stub does too: a level that matters before then needs gpio_set_level(),
// which writes the register whatever the mode.
inline bool sim_pin_configured[64];
inline void pinMode(uint8_t pin, uint8_t) { sim_pin_configured[pin] = true; }
inline void digitalWrite(uint8_t pin, uint8_t v) { if (sim_pin_configured[pin]) sim_pin_write(pin, v); }
typedef int gpio_num_t;
inline int gpio_set_level(gpio_num_t pin, uint32_t v) { sim_pin_write(pin, v); return 0; }
inline bool setCpuFrequencyMhz(uint32_t mhz) { sim_set_cpu_mhz(mhz); return true; }
// Masked sections are atomic in the sim (ISRs only fire at sim-chosen
// points), and the end of each is one of those points: interrupts() lets
// any ISR that came due meanwhile run, as the hardware would, and under
// chaos advances time a little first, so ISRs land right after them.
void sim_preempt();
inline void noInterrupts() {}
inline void interrupts() { sim_preempt(); }
