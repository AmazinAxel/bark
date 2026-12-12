#include "planner.h"
#include "kinematics.h"
#include "stepper.h"

// Ring buffer of planned blocks. head = next slot to write. tail = block
// the stepper is currently executing (or about to). planned = newest block
// whose entry_speed is final; lookahead only re-plans from there (≥ tail).
static plan_block_t block_buffer[PLANNER_BUFFER_SIZE];
static volatile uint8_t buffer_head;
static volatile uint8_t buffer_tail;
static volatile uint8_t buffer_planned;

// Last queued Cartesian position (the planner's virtual tool position).
static float last_pos[2] = {0.0f, 0.0f};
// Commanded motor-step position corresponding to last_pos. This lets us
// round every new block's motor deltas RELATIVE TO AN ABSOLUTE TARGET
// instead of per-segment, which keeps rounding error bounded at ±0.5 step
// everywhere on the path — no cumulative drift across many arc segments.
static int32_t last_machine_steps[2] = {0, 0};
// Unit vector of the previous non-zero block (for junction deviation with
// the next one). Zeroed when there's no previous block.
static float prev_unit_vec[2] = {0.0f, 0.0f};
static bool  prev_unit_valid  = false;
// Cruise speed of that block: a junction is never entered faster than the
// block before it runs, or a slow move followed by a fast one would leave
// it at its cruise and start the next far above it, a step-rate jump.
static float prev_nominal_speed = 0.0f;

// Limits, set from the quality preset by settings.cpp. The motor caps are
// constants (config.h).
float planner_max_feedrate_mm_min;
float planner_max_rapid_mm_min;
float planner_max_accel_mm_s2;
float planner_junction_deviation_mm;

static inline uint8_t IRAM_ATTR next_index(uint8_t i) {
    return (i + 1) & (PLANNER_BUFFER_SIZE - 1);
}
static inline uint8_t prev_index(uint8_t i) {
    return (i + PLANNER_BUFFER_SIZE - 1) & (PLANNER_BUFFER_SIZE - 1);
}

void plan_reset() {
    noInterrupts();
    buffer_head = 0;
    buffer_tail = 0;
    buffer_planned = 0;
    prev_unit_valid = false;
    prev_unit_vec[0] = prev_unit_vec[1] = 0.0f;
    last_machine_steps[0] = 0;
    last_machine_steps[1] = 0;
    interrupts();
}

bool plan_is_empty() {
    return buffer_head == buffer_tail;
}

uint8_t plan_buffer_available() {
    int8_t free = buffer_tail - buffer_head - 1;
    if (free < 0) free += PLANNER_BUFFER_SIZE;
    return (uint8_t)free;
}

// Called from the stepper ISR, so both of these must live in IRAM on ESP32:
// a flash cache miss here would stall step generation.
plan_block_t *IRAM_ATTR plan_get_current_block() {
    if (buffer_head == buffer_tail) return nullptr;
    return &block_buffer[buffer_tail];
}

void IRAM_ATTR plan_discard_current_block() {
    if (buffer_head == buffer_tail) return;
    uint8_t old_tail = buffer_tail;
    buffer_tail = next_index(buffer_tail);
    // buffer_planned is the cursor the forward pass starts from. If it was
    // pointing at the block we just consumed, it's now BEHIND tail — the
    // slot is stale data (may contain leftover fields from a sync block,
    // or overwritten garbage). The next planner_recalculate would iterate
    // through that stale slot and corrupt the real new block's entry_speed
    // via the v_max calculation, producing rate=1 stepper crawl. Advance
    // planned so it always points to a valid, non-consumed block.
    if (buffer_planned == old_tail) {
        buffer_planned = buffer_tail;
    }
}

void plan_get_position(float *x, float *y) {
    *x = last_pos[0];
    *y = last_pos[1];
}

void plan_set_position(float x, float y) {
    // Can't change position mid-motion. Caller should flush first.
    last_pos[0] = x;
    last_pos[1] = y;
    // Re-anchor the absolute step counter so the next block's rounding is
    // exact relative to this new position.
    float a, b;
    cartesian_to_motor(x, y, &a, &b);
    last_machine_steps[0] = (int32_t)lroundf(a * STEPS_PER_MM);
    last_machine_steps[1] = (int32_t)lroundf(b * STEPS_PER_MM);
    prev_unit_valid = false;
}

// ───────── helpers ─────────

// Fill in step counts, direction bits, step_event_count and length, and
// return the unit vector in `u`. Step deltas are computed by the caller from
// the absolute target (see plan_buffer_line) to avoid per-segment rounding
// drift, and are never both zero.
static void populate_geometry(plan_block_t *b,
                              int32_t na, int32_t nb,
                              float dx, float dy, float length_mm, float u[2]) {
    b->steps[0] = na;
    b->steps[1] = nb;
    b->direction_bits = 0;
    if (na < 0) { b->direction_bits |= 0x01; b->steps[0] = -na; }
    if (nb < 0) { b->direction_bits |= 0x02; b->steps[1] = -nb; }

    uint32_t ena = (uint32_t)b->steps[0];
    uint32_t enb = (uint32_t)b->steps[1];
    b->step_event_count = (ena > enb) ? ena : enb;

    u[0] = dx / length_mm;
    u[1] = dy / length_mm;

    // The length the rates are scaled by: the commanded one, but never less
    // than the distance the rounded steps actually travel. A move that
    // crosses a step boundary by a hair otherwise has events/mm in the
    // millions, and every rate derived from it overflows. With this floor
    // events/mm stays ≤ 80·√2 (|steps| ≤ N, so L_steps ≥ N/(80·√2)).
    float L_steps = sqrtf(0.5f * ((float)na * na + (float)nb * nb)) / STEPS_PER_MM;
    b->millimeters = fmaxf(length_mm, L_steps);
    b->events_per_mm_q8 =
        (uint32_t)((float)b->step_event_count * 256.0f / b->millimeters);
}

// The fastest a block can leave at, entered at v with acceleration a over L.
// Read the other way, the fastest it can be entered and still slow to v.
static inline float reachable(float v, float a, float L) {
    return sqrtf(v * v + 2.0f * a * L);
}

// GRBL-style junction deviation. Returns max tip speed (mm/s) that can
// transition from prev_unit_vec → this_unit_vec without exceeding
// acceleration limits at the corner.
static float junction_speed(const float v_in[2], const float v_out[2],
                            float accel_mm_s2) {
    // Cosine of the angle between incoming motion and outgoing motion.
    // Dot product of v_in with v_out; we want the "bend" angle, so:
    // cos_theta_junction = -(v_in · v_out)
    float cos_t = -(v_in[0] * v_out[0] + v_in[1] * v_out[1]);
    if (cos_t <= -0.999999f) {
        // Near-straight continuation; no junction limit.
        return 1.0e9f;
    }
    if (cos_t >= 0.999999f) {
        // Full reversal — must stop at corner.
        return 0.0f;
    }
    // sin(θ/2) via half-angle identity
    float sin_half = sqrtf(0.5f * (1.0f - cos_t));
    // GRBL formula: v² = a * δ * sin(θ/2) / (1 - sin(θ/2))
    float v_sq = accel_mm_s2 * planner_junction_deviation_mm
                 * sin_half / (1.0f - sin_half);
    return sqrtf(v_sq);
}

// Compute the step-event rate fields (nominal and final rate, accel_st,
// decelerate_after) for a block. The ISR takes its starting rate from the
// block before (stepper.cpp), so the planned entry only shapes where the
// cruise and deceleration fall. The in-flight block can be recomputed too
// (e.g. to extend cruise when a new block arrives), so the write burst is
// masked to keep the stepper from catching a half-updated state.
//
// Returns false, leaving the block untouched, if the stepper is already in
// this block's deceleration: moving the decel point later from there would
// jump the rate back up. Its exit speed is then fixed and the caller must not
// plan the next block faster than it.
static bool compute_trapezoid(plan_block_t *b) {
    if (b->step_event_count == 0) return true;  // pen block: no motion

    float L = b->millimeters;
    float events_per_mm = (float)b->step_event_count / L;

    float v_entry = b->entry_speed;
    float v_nom   = b->nominal_speed;
    // v_exit = next block's entry speed (velocity is continuous across
    // block boundaries). 0 if this is the newest block — no next yet — or
    // one not yet published (at buffer_head).
    float v_exit  = 0.0f;
    uint8_t idx = (uint8_t)(b - block_buffer);
    uint8_t next_idx = next_index(idx);
    if (idx != buffer_head && next_idx != buffer_head) {
        v_exit = block_buffer[next_idx].entry_speed;
    }

    float a = b->acceleration;
    float inv_2a = 0.5f / a;
    float d_accel = (v_nom * v_nom - v_entry * v_entry) * inv_2a;
    float d_decel = (v_nom * v_nom - v_exit  * v_exit ) * inv_2a;
    if (d_accel < 0.0f) d_accel = 0.0f;
    if (d_decel < 0.0f) d_decel = 0.0f;

    if (L - d_accel - d_decel < 0.0f) {
        // No room to cruise: a triangle peaking where the two ramps meet.
        float v_peak_sq =
            (2.0f * a * L + v_entry * v_entry + v_exit * v_exit) * 0.5f;
        if (v_peak_sq < v_entry * v_entry) v_peak_sq = v_entry * v_entry;
        if (v_peak_sq < v_exit  * v_exit ) v_peak_sq = v_exit  * v_exit;
        d_accel = (v_peak_sq - v_entry * v_entry) * inv_2a;
        if (d_accel < 0.0f) d_accel = 0.0f;
        if (d_accel > L)    d_accel = L;
        v_nom = sqrtf(v_peak_sq);
        d_decel = (v_peak_sq - v_exit * v_exit) * inv_2a;
    }

    // At least 1: a feed under one event/s (F0.5) would truncate to 0, and
    // the ISR treats 0 as "starting from rest", which runs far faster.
    uint32_t new_nominal_rate = (uint32_t)(v_nom   * events_per_mm);
    if (new_nominal_rate == 0) new_nominal_rate = 1;
    uint32_t new_final_rate   = (uint32_t)(v_exit  * events_per_mm);
    uint32_t new_accel_st     = (uint32_t)(a * events_per_mm);

    uint32_t accel_events = (uint32_t)(d_accel * events_per_mm);
    uint32_t decel_events = (uint32_t)(d_decel * events_per_mm);
    if (accel_events > b->step_event_count) accel_events = b->step_event_count;
    if (accel_events + decel_events > b->step_event_count) {
        decel_events = b->step_event_count - accel_events;
    }
    uint32_t new_decelerate_after = b->step_event_count - decel_events;

    // Atomic swap — a running stepper ISR must never see a half-updated
    // mix of old and new fields.
    noInterrupts();
    uint32_t done;
    if (stepper_is_executing(b, &done) && done >= b->decelerate_after) {
        interrupts();
        return false;
    }
    b->nominal_rate       = new_nominal_rate;
    b->final_rate         = new_final_rate;
    b->accel_st           = new_accel_st;
    b->decelerate_after   = new_decelerate_after;
    interrupts();
    return true;
}

// The newest block has nothing after it, so it must be able to stop within
// its own length: v_entry² <= 2·a·L. Without this cap a short final segment
// planned at full junction speed starts its decel ramp below the speed it is
// entered at, and the stepper drops that difference in a single step.
static float newest_entry_speed(const plan_block_t *b) {
    float v = fminf(b->max_entry_speed, b->nominal_speed);
    return fminf(v, reachable(0.0f, b->acceleration, b->millimeters));
}

// Backward pass: from newest block toward planned pointer, clamp each
// block's entry_speed so that we can still decelerate to the next block's
// entry speed within this block's length.
static void planner_recalculate() {
    if (buffer_head == buffer_tail) return;

    // The block the stepper is mid-way through must not have its entry
    // re-planned: its ramp is already partly executed. GRBL has the same
    // rule. Its exit can still change until it starts decelerating
    // (compute_trapezoid).
    uint8_t last = prev_index(buffer_head);   // newest block
    if (last == buffer_tail) {
        plan_block_t *b = &block_buffer[last];
        noInterrupts();
        bool executing = stepper_is_executing(b, nullptr);
        interrupts();
        if (executing) return;
        // The only block queued and not running: the stepper is idle, so
        // the machine is at rest whatever junction speed was planned when it
        // was queued behind a block that has finished since.
        b->entry_speed = 0.0f;
        compute_trapezoid(b);
        buffer_planned = last;
        return;
    }

    // Reverse pass. The newest block always plans to decelerate to zero.
    uint8_t idx = last;
    block_buffer[last].entry_speed = newest_entry_speed(&block_buffer[last]);

    // One read: the ISR can advance buffer_planned (plan_discard_current_
    // block) mid-loop, and checking two different values could walk past
    // the tail into consumed slots.
    const uint8_t planned = buffer_planned;
    while (idx != planned) {
        uint8_t pidx = prev_index(idx);
        // The plan pointer's own entry is final (see the forward pass).
        if (pidx == planned) break;
        plan_block_t *cur  = &block_buffer[idx];
        plan_block_t *prev = &block_buffer[pidx];

        // Reached the in-flight block: its entry speed is history now.
        noInterrupts();
        bool executing = stepper_is_executing(prev, nullptr);
        interrupts();
        if (executing) break;

        // Max entry into prev such that it can decelerate to cur's entry
        // over its length.
        float new_entry = fminf(prev->max_entry_speed,
                                reachable(cur->entry_speed, prev->acceleration,
                                          prev->millimeters));
        new_entry = fminf(new_entry, prev->nominal_speed);

        if (fabsf(new_entry - prev->entry_speed) > 1e-4f) {
            prev->entry_speed = new_entry;
        } else {
            // Entry didn't change; deeper blocks won't change either.
            break;
        }

        idx = pidx;
        if (idx == buffer_tail) break;
    }

    // Forward pass: clamp next-block entry to what cur can accel up to,
    // and ALWAYS recompute cur's trapezoid. The trapezoid's exit speed
    // depends on the next block's entry; if we only re-run when cur's
    // entry changed, we miss the common case "block 2 arrived, so block 1
    // can now cruise through instead of decelerating to zero."
    //
    // It also advances the optimal-plan pointer (GRBL's rule): a block whose
    // entry is accel-limited from its predecessor, or already at its
    // junction/nominal cap, can never be planned faster by later blocks. Its
    // entry is final, so the next call's passes start there instead of
    // re-planning the whole buffer for every queued line.
    uint8_t new_planned = buffer_planned;
    idx = buffer_planned;
    while (idx != buffer_head) {
        uint8_t nidx = next_index(idx);
        plan_block_t *cur = &block_buffer[idx];
        plan_block_t *nxt = (nidx != buffer_head) ? &block_buffer[nidx] : nullptr;

        if (nxt) {
            float v_max = reachable(cur->entry_speed, cur->acceleration,
                                    cur->millimeters);
            if (nxt->entry_speed > v_max) {
                nxt->entry_speed = v_max;
                new_planned = nidx;
            }
        }

        if (!compute_trapezoid(cur) && nxt) {
            // cur is already decelerating to its old exit speed, which the
            // next block has to accept as its entry.
            float v_exit = (float)cur->final_rate * cur->millimeters
                           / (float)cur->step_event_count;
            if (nxt->entry_speed > v_exit) nxt->entry_speed = v_exit;
        }
        if (nxt && nxt->entry_speed >= fminf(nxt->max_entry_speed, nxt->nominal_speed))
            new_planned = nidx;
        idx = nidx;
    }

    // The stepper may have consumed blocks meanwhile; plan_discard_current_
    // block() already moved the pointer off them, so never move it back.
    noInterrupts();
    uint8_t queued = (buffer_head - buffer_tail) & (PLANNER_BUFFER_SIZE - 1);
    if (((new_planned - buffer_tail) & (PLANNER_BUFFER_SIZE - 1)) < queued)
        buffer_planned = new_planned;
    interrupts();
}

// ───────── soft limits ─────────

// Always on: there are no limit switches, so an out-of-range move is a
// mechanical crash with nothing to stop it.
//
// Targets are machine coordinates (G92 offsets are already applied by the
// caller), which is the frame the envelope is measured in.
//
// The tolerance absorbs float round-trips through the CoreXY transform and
// the ±0.5-step rounding below: a job legitimately drawn to exactly X=125.0
// must not be rejected because the arithmetic landed on 125.0000076. One
// microstep is 1/80 mm, so half a microstep is comfortably below anything
// mechanically meaningful while still catching real overruns.
static bool target_in_bounds(float x, float y) {
    const float tol = 0.5f / STEPS_PER_MM;
    // NaN fails every comparison, so it is out of bounds too.
    return x >= -tol && y >= -tol &&
           x <= MAX_X_MM + tol &&
           y <= MAX_Y_MM + tol;
}

// ───────── public queueing ─────────

// Make the block at buffer_head visible to the step ISR, then re-plan. The
// block must be complete first: the barrier keeps the compiler from sinking
// its (non-volatile) field stores past the volatile head store. The ISR runs
// on this core, so that is all the ordering needed.
static void publish() {
    __asm__ __volatile__("" ::: "memory");
    buffer_head = next_index(buffer_head);
    planner_recalculate();
}

bool plan_buffer_line(float x_target, float y_target,
                      float feedrate_mm_min, bool rapid) {
    // Never full in practice: the job feeder checks plan_buffer_available().
    if (next_index(buffer_head) == buffer_tail) return false;

    // Soft limits. Every motion path (G0/G1 from jobs, the return to origin)
    // funnels through here, so this one check covers them all —
    // guarding the individual callers would be both longer and easy to miss
    // a path with.
    //
    // Rejecting rather than clamping is deliberate: clamping would silently
    // deform the drawing and keep going, while a refusal stops at the first
    // bad move with an error the caller reports. There are no limit switches,
    // so driving into the frame is a mechanical crash at full speed —
    // the machine cannot detect or recover from it on its own.
    if (!target_in_bounds(x_target, y_target)) return false;

    // Motor step targets are rounded from the absolute commanded position,
    // not the per-segment delta. Over a long arc chain this bounds cumulative
    // drift at ±0.5 step rather than letting it random-walk with √N.
    float a_mm, b_mm;
    cartesian_to_motor(x_target, y_target, &a_mm, &b_mm);
    int32_t tgt_a = (int32_t)lroundf(a_mm * STEPS_PER_MM);
    int32_t tgt_b = (int32_t)lroundf(b_mm * STEPS_PER_MM);
    int32_t na = tgt_a - last_machine_steps[0];
    int32_t nb = tgt_b - last_machine_steps[1];
    // Shorter than half a step on both motors (a zero-length move included):
    // nothing to step, and a block with zero events would stall the ISR.
    // last_machine_steps stays put, so the next block still rounds relative
    // to the absolute target.
    if (na == 0 && nb == 0) {
        last_pos[0] = x_target;
        last_pos[1] = y_target;
        return true;
    }

    // Some step moves, so the target differs from last_pos and L > 0.
    float dx = x_target - last_pos[0];
    float dy = y_target - last_pos[1];
    float L = sqrtf(dx * dx + dy * dy);

    plan_block_t *b = &block_buffer[buffer_head];
    float u[2];
    populate_geometry(b, na, nb, dx, dy, L, u);

    // Speed and acceleration, clamped so neither motor exceeds its own
    // limit in this direction: the faster motor turns `load` times the tip
    // speed (≥ 1, √2 on the diagonals). Feedrates are > 0: the parser
    // rejects F0 and the job's own are constants.
    float load = motor_load_for_unit_dir(u[0], u[1]);
    float desired_mm_min = rapid ? planner_max_rapid_mm_min : feedrate_mm_min;
    float cap_mm_min = fminf(planner_max_feedrate_mm_min, MOTOR_MAX_RATE_MM_MIN / load);
    b->nominal_speed = fminf(desired_mm_min, cap_mm_min) / 60.0f;
    b->acceleration  = fminf(planner_max_accel_mm_s2, MOTOR_MAX_ACCEL_MM_S2 / load);

    // Junction deviation with previous block. An empty buffer means the
    // stepper has run dry and the machine is at rest, so start from zero.
    if (prev_unit_valid && buffer_head != buffer_tail) {
        b->max_entry_speed = junction_speed(prev_unit_vec, u, b->acceleration);
    } else {
        b->max_entry_speed = 0.0f;
    }
    b->max_entry_speed = fminf(b->max_entry_speed,
                               fminf(b->nominal_speed, prev_nominal_speed));

    b->pen_us = 0;
    // The step ISR may load the block the moment it's published, before
    // recalculate() has run, so it goes out with a valid plan of its own:
    // rest to rest. recalculate() then raises its speeds if it can.
    b->entry_speed = 0.0f;
    compute_trapezoid(b);

    // Commit
    prev_unit_vec[0] = u[0];
    prev_unit_vec[1] = u[1];
    prev_unit_valid  = true;
    prev_nominal_speed = b->nominal_speed;
    last_pos[0] = x_target;
    last_pos[1] = y_target;
    last_machine_steps[0] = tgt_a;
    last_machine_steps[1] = tgt_b;

    publish();
    return true;
}

bool plan_pen(uint16_t pulse_us) {
    if (next_index(buffer_head) == buffer_tail) return false;

    // Zero-distance block: no steps, no speeds. The stepper parks on it and
    // the loop moves the pen, then advances.
    plan_block_t *b = &block_buffer[buffer_head];
    *b = plan_block_t{};
    b->pen_us = pulse_us;

    // Pen blocks break the junction chain — there's no continuous motion
    // across them, so the next move starts from zero.
    prev_unit_valid = false;

    publish();
    return true;
}
