#include "penservo.h"

#include <Arduino.h>

#include "config.h"
#include "wake.h"

#include "hwtimer.h"

// Timer group 1 (hwtimer.h); the stepper owns group 0.
#define SERVO_TG   TIMER_GROUP_1

#define SERVO_FRAME_US 20000  // 50Hz refresh, standard for hobby servos

// How long to keep pulsing after a command before going quiet. Must
// comfortably exceed the travel time, so allow a healthy margin over it.
#define SERVO_HOLD_MS  400

// Counted on falling edges: the travel time is over once this many pulses
// of the new width have gone out (their first rising edge + 60ms, rounded up
// to whole frames). A pulse already in flight when the target changes still
// has the old width and is counted on top.
#define SETTLE_FRAMES (PEN_MOVE_MS * 1000 / SERVO_FRAME_US + 1)
#define HOLD_FRAMES   (SERVO_HOLD_MS * 1000 / SERVO_FRAME_US)

static uint8_t  s_pin = 0;
static volatile uint16_t s_pulse_us = 1000;
static volatile bool     s_high = false;
static volatile bool     s_active = false;  // pulse train running
static volatile uint8_t  s_settle_frames = 0;  // until arrival; 0 = arrived
static volatile uint8_t  s_hold_frames = 0;    // until the train goes quiet

static inline void IRAM_ATTR arm_in_isr(uint32_t delay_us) {
    hwtimer_alarm_at(SERVO_TG, hwtimer_now(SERVO_TG) + delay_us);
}

// Pin writes go through isr_pin_write() from config.h. gpio_set_level() lives
// in flash, so calling it from an ESP_INTR_FLAG_IRAM handler panics with
// "Cache disabled but cached memory region accessed" the moment anything
// writes to flash.
//
// Emits the pulse: go high, schedule the fall; go low, count the frame and
// schedule the next one — or, once the hold is over, schedule nothing and
// leave the line low. The alarm doesn't re-enable itself, so not re-arming
// is all it takes to go quiet.
static bool IRAM_ATTR servo_isr(void *) {
    if (!s_high) {
        isr_pin_write(s_pin, true);
        s_high = true;
        arm_in_isr(s_pulse_us);
        return false;
    }

    isr_pin_write(s_pin, false);
    s_high = false;

    bool woke = false;
    // Plain assignments: ++/-- on a volatile is deprecated in C++20.
    if (s_settle_frames) {
        s_settle_frames = s_settle_frames - 1;
        if (s_settle_frames == 0) woke = wake_loop_from_isr();
    }
    s_hold_frames = s_hold_frames - 1;
    if (s_hold_frames == 0) {
        s_active = false;
        return woke;
    }
    arm_in_isr(SERVO_FRAME_US - s_pulse_us);
    return woke;
}

// Start the pulse train from rest: first rising edge almost immediately.
static void start_train() {
    s_high = false;
    arm_in_isr(100);
}

void penservo_init(uint8_t pin, uint16_t initial_us) {
    s_pin = pin;
    // Set the target BEFORE the first frame goes out, so the servo's very
    // first pulse already commands the resting (pen-up) position. Otherwise
    // it would see the default and snap there, then move again — a visible
    // double twitch at power-up.
    s_pulse_us = initial_us;
    s_hold_frames = HOLD_FRAMES;
    s_active = true;

    // Plain GPIO output. GPIO43/44 are valid outputs (only 22-25 are not on
    // the S3); it's specifically the LEDC PWM matrix that can't reach them.
    // Level first, then output, as for the stepper pins: no glitch high.
    gpio_set_level((gpio_num_t)pin, 0);  // see stepper_init()
    pinMode(pin, OUTPUT);

    hwtimer_init(SERVO_TG, servo_isr);
    start_train();
}

bool penservo_move(uint16_t us) {
    if (us < 500)  us = 500;
    if (us > 2500) us = 2500;
    // The servo ISR runs on this core, so masking interrupts makes the
    // counter update atomic with respect to it.
    noInterrupts();
    bool travel = us != s_pulse_us;
    s_pulse_us = us;  // picked up by the next frame
    // Same width while still travelling: keep the countdown, or a pen block
    // queued mid-travel (Stop during a lift) would start moving early.
    if (travel) s_settle_frames = SETTLE_FRAMES + s_high;
    bool settling = s_settle_frames != 0;
    s_hold_frames = HOLD_FRAMES;
    bool restart = !s_active;
    s_active = true;
    interrupts();
    if (restart) start_train();
    return settling;
}
