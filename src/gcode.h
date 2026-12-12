#pragma once

#include "config.h"

// Parse and execute one G-code line as the job reader leaves it: comments
// and whitespace already stripped, letters upper case. Moves and pen commands
// are queued into the planner. False if the line is malformed, out of
// bounds or would draw in the wrong place: the job stops. The caller must
// have MAX_BLOCKS_PER_LINE free planner slots.
bool gcode_execute_line(const char *line);

// Reset modal state (G0/G1, feedrate, G92 origin, pen) for a new job.
void gcode_reset();

// Whether the job's last pen command was M3, i.e. it wants the pen down.
bool gcode_pen_down();
