#pragma once

#include <Arduino.h>
#include "config.h"

// A block is a move, or (pen_us != 0) a pen command: a zero-distance entry
// that moves the pen when the stepper reaches it, so pen up/down happens at
// the right point in the motion stream, not when the line is parsed.

typedef struct {
    // Motor-space step counts (absolute). direction_bits holds the signs:
    // bit 0 = motor1 negative, bit 1 = motor2 negative.
    int32_t  steps[2];
    uint8_t  direction_bits;
    uint32_t step_event_count;      // = max(|steps[0]|, |steps[1]|)

    // Cartesian geometry of the move
    float millimeters;              // length (mm): commanded, floored at what the steps travel

    // Cartesian velocity profile (mm/s). This is the authoritative profile.
    // Motor rates are derived from here by the stepper ISR via Bresenham.
    float nominal_speed;            // the block's commanded tip speed
    float entry_speed;              // tip speed at block start (set by lookahead)
    float max_entry_speed;          // cap from junction deviation
    float acceleration;             // mm/s², Cartesian, already clamped by motor constraint

    // Step-event-space profile (what the stepper ISR consumes).
    // Derived from the Cartesian profile via: rate_events = v_tip * step_event_count / L.
    // The ISR takes a block's starting rate from the block before, and
    // runs the lowest of: the ramp up from it, nominal_rate, and the ramp
    // down to final_rate. decelerate_after is where the planner expects the
    // ramp down to begin; once past it the block's plan is frozen.
    uint32_t nominal_rate;          // step events / s at nominal speed
    uint32_t final_rate;            // step events / s at block exit
    uint32_t accel_st;              // step events / s² in step-event space
    uint32_t decelerate_after;      // step-event index where decel begins
    // step_event_count / millimeters in 1/256 units (≤ ~29000), 0 for pen blocks.
    // Lets the ISR carry a speed into the next block with integer math.
    uint32_t events_per_mm_q8;

    uint16_t pen_us;                // pen block: servo pulse width (µs); 0 = move
} plan_block_t;


void plan_reset();                          // flush buffer; init and soft reset
bool plan_is_empty();
uint8_t plan_buffer_available();            // free slots, for the job feeder

// Linear Cartesian move to machine coordinates. Returns true if queued; false
// if the buffer is full OR the target is outside the soft-limit envelope
// (MAX_X_MM/MAX_Y_MM, always on). feedrate is in mm/min, > 0; 'rapid' uses the G0 cap.
bool plan_buffer_line(float x_target_mm, float y_target_mm,
                      float feedrate_mm_min, bool rapid);

// Queue a pen command (servo pulse width, µs) behind the motion before it.
bool plan_pen(uint16_t pulse_us);

// Return the block currently being executed by the stepper (at the tail of
// the ring buffer), or nullptr if empty.
plan_block_t *plan_get_current_block();

// Stepper calls this when it finishes a block.
void plan_discard_current_block();

// Planner's idea of where the tool is (mm, Cartesian). Updated on every queued
// line so successive moves compute correct deltas.
void plan_get_position(float *x, float *y);
void plan_set_position(float x, float y);   // re-anchor to the real position

// Limits, set from the quality preset by settings.cpp
extern float planner_max_feedrate_mm_min;
extern float planner_max_rapid_mm_min;
extern float planner_max_accel_mm_s2;       // Cartesian cap (user)
extern float planner_junction_deviation_mm;
