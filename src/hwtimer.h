#pragma once

#include <stdint.h>

#include "driver/timer.h"
#include "esp_attr.h"

// The two hardware timers, one per group: the stepper owns group 0, the pen
// servo group 1, so they share no registers and the servo can never disturb
// step timing. Each free-runs at 1MHz (1 tick = 1µs) and fires its handler
// at an absolute alarm time, one-shot: the handler re-arms it, or doesn't.
//
// The alarm helpers are the IRAM-safe *_in_isr register writes (the plain
// timer_set_alarm_value() takes a lock and lives in flash). Called from a
// task they must be masked against that timer's own ISR (which runs on the
// same core), or called only while that timer is known idle.

// Set up the timer and install `handler` (IRAM, ESP_INTR_FLAG_IRAM). It runs
// in interrupt context and returns true if it woke a task (see wake.h).
void hwtimer_init(timer_group_t group, timer_isr_t handler);

static inline uint64_t IRAM_ATTR hwtimer_now(timer_group_t group) {
    return timer_group_get_counter_value_in_isr(group, TIMER_0);
}

static inline void IRAM_ATTR hwtimer_alarm_at(timer_group_t group, uint64_t at_us) {
    timer_group_set_alarm_value_in_isr(group, TIMER_0, at_us);
    timer_group_enable_alarm_in_isr(group, TIMER_0);
}

// Disable the alarm. An interrupt that already latched still runs its handler
// once, so the handler must cope with being called with nothing to do.
void hwtimer_cancel(timer_group_t group);
