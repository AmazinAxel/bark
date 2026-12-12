#include "gcode.h"
#include "planner.h"
#include "stepper.h"
#include <math.h>

// Supported: exactly what the web UI's generators emit (convert.js and the
// sticker tool) — G0/G1, G21, G90, G92, M3, M5 with X, Y, F. See
// docs/SUPPORTED_COMMANDS.md.
//
// Anything else is either harmless and skipped (G17, G64, M18, M30, N/P/S
// words, M0...) or would put geometry in the wrong place if ignored (arcs,
// inches, relative mode, a Z axis, X/Y words on a code we don't run...) and
// is an error, which aborts the print rather than drawing it wrong.

// Modal state, persisting between lines of one job.
static bool  rapid;       // G0 (true) or G1
static float feedrate;    // mm/min
static float offset[2];   // G92: machine = work + offset
static bool  pen_down;    // last pen command queued was M3

void gcode_reset() {
    rapid = false;
    feedrate = DEFAULT_FEEDRATE_MM_MIN;
    offset[0] = offset[1] = 0.0f;
    pen_down = false;
}

bool gcode_pen_down() { return pen_down; }

// ───────── tokenizer ─────────

enum : uint8_t { HAS_X = 1, HAS_Y = 2, HAS_F = 4 };

struct Line {
    uint8_t  present;     // HAS_* bits
    float    x, y, f;
    int      g_codes[4];
    uint8_t  g_count;
    int      m_codes[2];  // see MAX_BLOCKS_PER_LINE
    uint8_t  m_count;
};

// Decimal only: no exponent (`1E2` leaves an E word, which is an error).
static bool parse_number(const char *p, const char **endp, float *out) {
    const char *start = p;
    bool neg = false;
    if (*p == '-') { neg = true; p++; }
    else if (*p == '+') p++;
    float val = 0.0f;
    bool has_digits = false;
    while (*p >= '0' && *p <= '9') {
        val = val * 10.0f + (float)(*p - '0');
        p++; has_digits = true;
    }
    if (*p == '.') {
        p++;
        float frac = 0.1f;
        while (*p >= '0' && *p <= '9') {
            val += (float)(*p - '0') * frac;
            frac *= 0.1f; p++; has_digits = true;
        }
    }
    *endp = has_digits ? p : start;
    if (has_digits) *out = neg ? -val : val;
    return has_digits;
}

static bool tokenize(const char *p, Line *ln) {
    ln->present = 0;
    ln->x = ln->y = ln->f = 0.0f;  // read only when present; keeps -Wmaybe-uninitialized quiet
    ln->g_count = ln->m_count = 0;
    while (*p) {
        char letter = *p++;
        float v;
        if (!parse_number(p, &p, &v)) return false;
        switch (letter) {
            case 'G': case 'M': {
                // Decimal codes (G92.1, G61.1, ...) are never ours. Rounding one
                // would silently run a different command, so they're -1: unknown.
                int code = fabsf(v - roundf(v)) < 1e-3f ? (int)lroundf(v) : -1;
                if (letter == 'G') {
                    if (ln->g_count == 4) return false;
                    ln->g_codes[ln->g_count++] = code;
                } else {
                    if (ln->m_count == 2) return false;
                    ln->m_codes[ln->m_count++] = code;
                }
                break;
            }
            case 'X': case 'Y': case 'F': {
                uint8_t bit = letter == 'X' ? HAS_X : letter == 'Y' ? HAS_Y : HAS_F;
                // A repeat is ambiguous (and is how `X0x10` would read).
                if (ln->present & bit) return false;
                ln->present |= bit;
                (letter == 'X' ? ln->x : letter == 'Y' ? ln->y : ln->f) = v;
                break;
            }
            case 'N': case 'P': case 'S':  // line number, dwell, spindle: no geometry
                break;
            default:                      // Z, E, I/J/K, R...: would be drawn wrong
                return false;
        }
    }
    return true;
}

// ───────── execution ─────────

static bool execute(const Line *ln) {
    bool motion_set = false, set_origin = false, foreign = false;

    for (uint8_t i = 0; i < ln->g_count; i++) {
        switch (ln->g_codes[i]) {
            case 0: case 1:
                if (motion_set) return false;
                rapid = ln->g_codes[i] == 0;
                motion_set = true;
                break;
            case 21: case 90:  // mm, absolute: the only modes there are
                break;
            case 92:
                set_origin = true;
                break;
            // Ignoring these would draw in the wrong place or scale.
            case -1:                 // decimal codes, e.g. G92.1
            case 2: case 3:          // arcs
            case 20:                 // inches
            case 28: case 30:        // go home / predefined position
            case 53:                 // machine-coordinate move
            case 91:                 // relative distances
                return false;
            // Modes with nothing to do: plane, cutter/length compensation off,
            // path blending, feed per minute.
            case 17: case 40: case 49: case 61: case 64: case 94:
                break;
            default:                 // G4, G54, ...: no geometry of ours, but
                foreign = true;      // any X/Y on the line means something else
                break;
        }
    }

    // G4 X1.5 is a dwell, G52 X10 an offset: running its X/Y as a move
    // would draw in the wrong place.
    if (foreign && (ln->present & (HAS_X | HAS_Y))) return false;

    if (ln->present & HAS_F) {
        // Also rejects NaN. F0 would otherwise mean "as fast as allowed".
        if (!(ln->f > 0.0f)) return false;
        feedrate = ln->f;
    }

    // Pen. Queued as pen blocks so it changes at the right point in the
    // motion stream, not when this line is parsed (parsing runs ahead).
    // Never full (MAX_BLOCKS_PER_LINE), but a dropped pen command would draw
    // the rest of the job wrong, so it's an error rather than ignored.
    for (uint8_t i = 0; i < ln->m_count; i++) {
        bool down;
        switch (ln->m_codes[i]) {
            case 3: down = true;  break;
            case 5: down = false; break;
            default: continue;  // M0, M18, M30, ...: nothing of ours to do
        }
        if (!plan_pen(down ? PEN_DOWN_US : PEN_UP_US))
            return false;
        pen_down = down;
    }

    float cur_x, cur_y;
    plan_get_position(&cur_x, &cur_y);

    if (set_origin) {
        // The current position becomes the given work coordinates.
        if (ln->present & HAS_X) offset[0] = cur_x - ln->x;
        if (ln->present & HAS_Y) offset[1] = cur_y - ln->y;
    } else if (ln->present & (HAS_X | HAS_Y)) {
        float tx = (ln->present & HAS_X) ? ln->x + offset[0] : cur_x;
        float ty = (ln->present & HAS_Y) ? ln->y + offset[1] : cur_y;
        // False only for a target outside the envelope: the job feeder
        // guarantees the room (MAX_BLOCKS_PER_LINE).
        if (!plan_buffer_line(tx, ty, feedrate, rapid))  // rapid uses its own cap
            return false;
    }

    stepper_wake();
    return true;
}

bool gcode_execute_line(const char *line) {
    if (line[0] == '\0') return true;
    Line ln;
    return tokenize(line, &ln) && execute(&ln);
}
