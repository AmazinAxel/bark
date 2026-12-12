#include "hwtimer.h"

void hwtimer_init(timer_group_t group, timer_isr_t handler) {
    timer_config_t cfg = {};
    cfg.alarm_en    = TIMER_ALARM_DIS;   // armed by the owner
    cfg.counter_en  = TIMER_PAUSE;
    cfg.intr_type   = TIMER_INTR_LEVEL;
    cfg.counter_dir = TIMER_COUNT_UP;
    cfg.auto_reload = TIMER_AUTORELOAD_DIS;
    cfg.divider     = 80;  // 80MHz APB (fixed on the S3, whatever the CPU clock) / 80 = 1MHz

    timer_init(group, TIMER_0, &cfg);
    timer_set_counter_value(group, TIMER_0, 0);
    // ESP_INTR_FLAG_IRAM: the handler keeps running while flash is busy
    // (WiFi, LittleFS); without it a cache miss would stall a step.
    timer_isr_callback_add(group, TIMER_0, handler, nullptr, ESP_INTR_FLAG_IRAM);
    timer_start(group, TIMER_0);
}

void hwtimer_cancel(timer_group_t group) {
    timer_set_alarm(group, TIMER_0, TIMER_ALARM_DIS);
}
