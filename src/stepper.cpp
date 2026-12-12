#include "stepper.h"
#include "planner.h"
#include "kinematics.h"
#include "hwtimer.h"
#include "wake.h"

// IRAM_ATTR comes from config.h (via stepper.h).
// The pen servo is behind penservo.h because on ESP32-S3 it can't use PWM at
// all — see the explanation there.
#include "penservo.h"

enum StepperState : uint8_t {
    ST_IDLE,
    ST_RUNNING,
    ST_WAIT_SYNC,     // parked on a pen block; the loop services it
    ST_FEED_HOLD,     // decelerating to zero (job stop)
    ST_HELD,          // stopped by the hold, buffer retained
};

static volatile StepperState state = ST_IDLE;

// Current block state
static plan_block_t *cur = nullptr;
static int32_t  counter_m1;       // Bresenham accumulator, motor 1
static int32_t  counter_m2;       // Bresenham accumulator, motor 2
static uint32_t events_done;      // step events completed in current block

// Accumulated motor position (in steps, signed), converted to Cartesian in
// stepper_get_machine_position_mm.
static volatile int32_t motor_pos_steps[2] = {0, 0};

// Current step-event rate (events/s), in the current block's scale.
static uint32_t current_rate = 0;

// The rate the current block actually began at, in its own scale: the
// previous block's last rate converted at the same tip speed, or 0 from
// rest. Its acceleration ramp starts from this, never from the planned
// initial rate, so a plan that changed (or wasn't final) when the block
// was loaded can't make the speed jump at the junction.
static uint32_t block_start_rate = 0;

// The step timer: group 0 (hwtimer.h). `alarm_us` is when the current ISR
// was due. The next step is scheduled from that, not from whenever the ISR
// got round to re-arming: counting from "now" would add the ISR's latency,
// math and 2µs pulse to every period, running several percent slow at speed
// and stretching every ramp.
#define STEP_TG TIMER_GROUP_0
static uint64_t alarm_us = 0;

// Start from rest: first ISR `delay_us` from now. At least the minimum
// interval, since the last step may have been moments ago.
static inline void IRAM_ATTR arm_from_now(uint32_t delay_us) {
    alarm_us = hwtimer_now(STEP_TG) + delay_us;
    hwtimer_alarm_at(STEP_TG, alarm_us);
}

// Next step event, `interval_us` after the last one was due. If the ISR ran
// so late that this is already past, the next step still keeps the minimum
// spacing from now rather than catching up with one right behind it.
static inline void IRAM_ATTR arm_next(uint32_t interval_us) {
    if (interval_us < MIN_STEP_INTERVAL_US) interval_us = MIN_STEP_INTERVAL_US;
    alarm_us += interval_us;
    uint64_t soonest = hwtimer_now(STEP_TG) + MIN_STEP_INTERVAL_US;
    if (alarm_us < soonest) alarm_us = soonest;
    hwtimer_alarm_at(STEP_TG, alarm_us);
}

static bool stepper_isr(void *);  // IRAM_ATTR on the definition

void stepper_init() {
    // Disable the drivers BEFORE making the pin an output. pinMode(OUTPUT)
    // immediately drives whatever is in the output register, which after reset
    // is 0 — and 0 is A4988 "enabled". Setting the level first means the pin
    // goes straight from floating to disabled, with no enabled window. The
    // level is set with gpio_set_level(), which writes the register whatever
    // the pin's mode: core 3's digitalWrite() ignores a pin until pinMode().
    gpio_set_level((gpio_num_t)PIN_DRIVER_EN, 1);  // A4988: HIGH = disabled
    pinMode(PIN_DRIVER_EN,   OUTPUT);

    // Park STEP/DIR low before driving them, for the same reason. PIN_MOTOR2_DIR
    // is GPIO44 (U0RXD) and PIN_SERVO is GPIO43 (U0TXD): the ROM bootloader owns
    // both until these lines run, so they arrive here in an unknown state. With
    // the drivers already disabled above, any glitch on them is harmless.
    gpio_set_level((gpio_num_t)PIN_MOTOR1_STEP, 0);
    gpio_set_level((gpio_num_t)PIN_MOTOR1_DIR, 0);
    gpio_set_level((gpio_num_t)PIN_MOTOR2_STEP, 0);
    gpio_set_level((gpio_num_t)PIN_MOTOR2_DIR, 0);
    pinMode(PIN_MOTOR1_STEP, OUTPUT);
    pinMode(PIN_MOTOR1_DIR,  OUTPUT);
    pinMode(PIN_MOTOR2_STEP, OUTPUT);
    pinMode(PIN_MOTOR2_DIR,  OUTPUT);

    // Standard position servo: command pen-up position and hold. The target is
    // passed into init so the very first pulse is already the right one.
    penservo_init(PIN_SERVO, PEN_UP_US);

    hwtimer_init(STEP_TG, stepper_isr);

    state = ST_IDLE;
}

void stepper_reset() {
    // Clear execution state but DO NOT zero motor_pos_steps: the motors are
    // physically wherever they are, and the next plan starts from there.
    // Disarm first so the ISR can't fire midway through clearing state (it
    // may be armed for a start that never ran). Every ISR exit has already
    // lowered STEP, and load_next_block() re-initialises the rest.
    hwtimer_cancel(STEP_TG);
    state = ST_IDLE;
    cur = nullptr;
}

bool stepper_is_idle()    { return state == ST_IDLE; }
// A parked sync block counts: the motors are at rest while the pen moves.
bool stepper_is_stopped() {
    return state == ST_IDLE || state == ST_HELD || state == ST_WAIT_SYNC;
}

void stepper_set_drivers(bool on) {
    digitalWrite(PIN_DRIVER_EN, on ? LOW : HIGH);  // A4988: LOW = enabled
}

// CPU clock: 80MHz (the floor WiFi allows) while idle, 240MHz for motion.
// The step ISR's pulse timing and cycle budget assume F_CPU, so the only
// path that starts the step timer from rest, stepper_wake(), goes through
// cpu_full_speed() first. APB stays 80MHz either way, so the step/servo
// timers are unaffected by the switch.
static bool cpu_slow = false;

static void cpu_full_speed() {
    if (!cpu_slow) return;
    setCpuFrequencyMhz(F_CPU / 1000000);
    cpu_slow = false;
}

void stepper_power_save() {
    if (cpu_slow || state != ST_IDLE || !plan_is_empty()) return;
    setCpuFrequencyMhz(80);
    cpu_slow = true;
}

void stepper_wake() {
    if (state != ST_IDLE || plan_is_empty()) return;
    cpu_full_speed();
    // Masked: the ISR, already armed by an earlier wake, could fire between
    // the check and the arm and schedule its own next step, which this would
    // then overwrite with "10µs from now".
    noInterrupts();
    if (state == ST_IDLE) arm_from_now(MIN_STEP_INTERVAL_US);
    interrupts();
}

void stepper_feed_hold() {
    // Masked: the step ISR runs on this core and could finish or switch the
    // block between the check and the writes, leaving a hold with no timer.
    noInterrupts();
    if (state == ST_RUNNING) state = ST_FEED_HOLD;
    interrupts();
}

// In ST_WAIT_SYNC the block is a zero-length sync marker the main loop owns,
// and in ST_IDLE `cur` is already nullptr — neither needs protecting. ST_HELD
// does: a hold that ran out mid-block parks with `cur` partly executed.
bool stepper_is_executing(const plan_block_t *b, uint32_t *events) {
    if (b == nullptr || cur != b || state == ST_IDLE || state == ST_WAIT_SYNC)
        return false;
    if (events) *events = events_done;
    return true;
}

void stepper_get_machine_position_mm(float *x, float *y) {
    // Convert motor steps back to Cartesian. Snapshot volatile reads.
    int32_t m1 = motor_pos_steps[0];
    int32_t m2 = motor_pos_steps[1];
    float a = (float)m1 / STEPS_PER_MM;
    float b = (float)m2 / STEPS_PER_MM;
    motor_to_cartesian(a, b, x, y);
}

// ─────── Sync blocks (main loop side) ───────
//
// The ISR wakes the loop when it parks on a pen block. Each pass asks the
// servo for the block's width: the first sends the pen on its way, and if
// it has to travel the servo ISR wakes the loop again once it has arrived,
// when the same request reports it settled and the block is released. No
// step ISR is armed while parked, so nothing races with this.
void stepper_service() {
    if (state != ST_WAIT_SYNC || cur == nullptr) return;

    if (penservo_move(cur->pen_us)) return;  // still travelling
    cur = nullptr;
    plan_discard_current_block();
    state = ST_IDLE;
    stepper_wake();
}

// ─────── ISR ───────

static void IRAM_ATTR load_next_block() {
    cur = plan_get_current_block();
    if (cur == nullptr) {
        state = ST_IDLE;
        current_rate = 0;
        return;
    }
    if (cur->pen_us) {
        // Sync block; hand off to main loop.
        state = ST_WAIT_SYNC;
        current_rate = 0;
        return;
    }
    // Regular motion block.
    events_done = 0;
    uint32_t N = cur->step_event_count;
    counter_m1 = -(int32_t)(N >> 1);
    counter_m2 = -(int32_t)(N >> 1);
    isr_pin_write(PIN_MOTOR1_DIR, !(cur->direction_bits & 0x01));
    isr_pin_write(PIN_MOTOR2_DIR, !(cur->direction_bits & 0x02));
    state = ST_RUNNING;
}

// The stepper ISR is registered with ESP_INTR_FLAG_IRAM, which requires
// everything it calls to be resident in IRAM. newlib's sqrtf lives in flash
// (verified: it links at 0x42081d18, outside the 0x40370000-0x403E0000 IRAM
// window), so calling it from the ISR is illegal.
//
// Every caller here immediately truncates to an integer step rate, so an
// integer sqrt is exact for our purposes and pulls in no libm at all. Binary
// digit-by-digit method: fully branch-predictable, no FPU, no flash access.
//
// compute_rate() only asks for roots below nominal² (≤ ~1.6e9; rates ≤ ~40k
// events/s), so the 32-bit path (half the iterations, native-width ops on
// this 32-bit core) is the one that runs; it matches the 64-bit one exactly.
static inline uint32_t IRAM_ATTR isqrt(uint64_t n) {
    if (n <= 0xFFFFFFFFu) {
        uint32_t m = (uint32_t)n, rem = 0, root = 0;
        for (int i = 0; i < 16; i++) {
            root <<= 1;
            rem = (rem << 2) | (m >> 30);
            m <<= 2;
            if (root < rem) {
                rem -= root | 1;
                root += 2;
            }
        }
        return root >> 1;
    }
    uint64_t rem = 0, root = 0;
    for (int i = 0; i < 32; i++) {
        root <<= 1;
        rem = (rem << 2) | (n >> 62);
        n <<= 2;
        if (root < rem) {
            rem -= root | 1;
            root += 2;
        }
    }
    return (uint32_t)(root >> 1);
}

// NOTE: strictly integer math. Xtensa FreeRTOS allocates the FPU lazily per
// task and does NOT save coprocessor state across interrupts, so *any* float
// operation in this ISR raises EXCCAUSE 4 (Coprocessor exception) as soon as
// another task owns the FPU — which showed up as a crash mid-print whenever
// the network stack was busy. All the inputs here are integer step rates
// anyway, so 64-bit ints cover the range with room to spare
// (max rate 40000 => v² = 1.6e9, fits in uint64 easily).
//
// The rate after k of the block's events: the lowest of three curves — the
// acceleration ramp from the rate the block actually began at, the cruise,
// and the deceleration ramp down to the planned exit. Taking the minimum
// rather than switching phases at planned breakpoints keeps the speed
// continuous even if the plan changed while the block was running.
static inline uint32_t IRAM_ATTR compute_rate(uint32_t k) {
    // A ramp only binds where it is below the cruise, so its root is taken
    // only then: the argument is then under nominal² (< 2³², rates ≤ ~40k)
    // and isqrt stays on its 32-bit path. A long block's ramp-down term alone
    // can reach ~1e11, which would otherwise mean a 64-bit root every step.
    uint32_t r = cur->nominal_rate;
    uint64_t r_sq = (uint64_t)r * r;
    uint64_t up_sq = (uint64_t)block_start_rate * block_start_rate
                   + 2ULL * cur->accel_st * k;
    if (up_sq < r_sq) { r = isqrt(up_sq); r_sq = up_sq; }
    uint64_t down_sq = (uint64_t)cur->final_rate * cur->final_rate
                     + 2ULL * cur->accel_st * (cur->step_event_count - k);
    if (down_sq < r_sq) r = isqrt(down_sq);
    return r;
}

// The step rate starting from rest: sqrt(a/2), the speed reached after one
// step at constant acceleration. Never 0: it's a divisor.
static inline uint32_t IRAM_ATTR rest_rate() {
    uint32_t r = isqrt((uint64_t)cur->accel_st / 2);
    return r ? r : 1;
}

// Finish a step pulse started at cycle count `start`: wait out whatever is
// left of the A4988's minimum high time (1µs; we hold 2µs for margin), then
// drop both STEP lines. Idempotent, so every exit path can call it.
static inline void IRAM_ATTR end_step_pulse(uint32_t start) {
    isr_delay_us_since(start, STEP_PULSE_US);
    isr_pin_write(PIN_MOTOR1_STEP, false);
    isr_pin_write(PIN_MOTOR2_STEP, false);
}

// Called from the timer alarm IRQ. Returns true if it woke the loop task
// (a planner slot freed, a pen block reached, or motion stopped).
static bool IRAM_ATTR stepper_isr(void *) {
    // Parked states are only left by the loop, which re-arms the timer.
    if (state == ST_HELD || state == ST_WAIT_SYNC) return false;

    if (cur == nullptr) {
        load_next_block();
        if (state == ST_WAIT_SYNC) return wake_loop_from_isr();
        if (state == ST_IDLE) return false;
        // A fresh block from rest (after a pen block, or with the planner
        // drained). Its first step waits one from-rest interval rather than
        // going out now: after a pen block that needed no travel, "now" is
        // a few µs after the last step of the move before, which would be a
        // speed jump at the very point that move decelerated to a stop.
        current_rate = block_start_rate = 0;
        arm_next(1000000UL / rest_rate());
        return false;
    }

    // Emit one step event (Bresenham).
    int32_t N = (int32_t)cur->step_event_count;
    bool pulse_m1 = false, pulse_m2 = false;

    counter_m1 += cur->steps[0];
    if (counter_m1 > 0) {
        pulse_m1 = true;
        counter_m1 -= N;
    }
    counter_m2 += cur->steps[1];
    if (counter_m2 > 0) {
        pulse_m2 = true;
        counter_m2 -= N;
    }

    if (pulse_m1) isr_pin_write(PIN_MOTOR1_STEP, true);
    if (pulse_m2) isr_pin_write(PIN_MOTOR2_STEP, true);
    // The pins come down in end_step_pulse(): the bookkeeping and rate math
    // below run during the pulse instead of a dead busy-wait.
    uint32_t pulse_start = XTHAL_GET_CCOUNT();

    if (pulse_m1) motor_pos_steps[0] += (cur->direction_bits & 0x01) ? -1 : 1;
    if (pulse_m2) motor_pos_steps[1] += (cur->direction_bits & 0x02) ? -1 : 1;

    events_done++;
    bool woke = false;

    // Block done?
    if (events_done >= cur->step_event_count) {
        // Before the next block can change DIR under a still-high STEP.
        end_step_pulse(pulse_start);
        // A planner slot is free: the job feeder can queue another line.
        woke = wake_loop_from_isr();
        uint32_t prev_epm = cur->events_per_mm_q8;
        uint32_t prev_final = cur->final_rate;
        bool holding = state == ST_FEED_HOLD;
        cur = nullptr;
        plan_discard_current_block();
        plan_block_t *next = plan_get_current_block();
        // A feed hold ends at a pen block or an empty planner: the planner
        // already brought the speed to zero for those.
        if (holding && (next == nullptr || next->pen_us)) {
            state = ST_HELD;
            current_rate = 0;
            return woke;
        }
        load_next_block();
        if (state == ST_IDLE || state == ST_WAIT_SYNC) return woke;
        // Carry the speed into the new block: the rate is in step events/s,
        // whose scale differs per block, so convert it at the same tip speed,
        // and never above the new block's cruise. Outside a hold, never above
        // the exit the last block was planned for either: a planned stop
        // (exit 0) starts the next block from rest. A hold carries on
        // decelerating from there, so a stop is one continuous ramp.
        uint32_t from = (holding || current_rate < prev_final) ? current_rate : prev_final;
        uint64_t r = (uint64_t)from * cur->events_per_mm_q8 / prev_epm;
        current_rate = block_start_rate =
            r < cur->nominal_rate ? (uint32_t)r : cur->nominal_rate;
        if (holding) state = ST_FEED_HOLD;
    }

    // Compute next step-event rate.
    uint32_t rate;
    if (state == ST_FEED_HOLD) {
        // Decelerate at the block's rate, one step at a time: v² drops by
        // 2·a per step. Stop once down to the speed a start from rest begins
        // at (sqrt(a/2)): ramping on toward zero only adds a crawl, a last
        // step or two tens of ms apart. Compare before subtracting.
        uint64_t vsq = (uint64_t)current_rate * current_rate;
        uint64_t drop = 2ULL * cur->accel_st;
        if (vsq <= drop + cur->accel_st / 2) {
            end_step_pulse(pulse_start);
            state = ST_HELD;
            current_rate = 0;
            return wake_loop_from_isr() || woke;
        }
        rate = isqrt(vsq - drop);
    } else {
        rate = compute_rate(events_done);
    }

    // Only a block entered from rest at its first event, where the ramp is
    // still at zero: use the from-rest rate.
    if (rate == 0) rate = rest_rate();
    current_rate = rate;

    uint32_t interval_us = 1000000UL / rate;
    end_step_pulse(pulse_start);
    arm_next(interval_us);
    return woke;
}
