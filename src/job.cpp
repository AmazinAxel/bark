#include "job.h"

#include <Arduino.h>
#include <LittleFS.h>

#include "config.h"
#include "gcode.h"
#include "planner.h"
#include "settings.h"
#include "stepper.h"
#include "wake.h"

// Path the upload handler writes to. One job at a time.
const char *JOB_PATH = "/job.gcode";

// Feedrate for the return-to-origin move after a stop. Deliberately well
// under the machine's cap: this runs pen-up on an aborted job, and a gentle
// return is less likely to skip than a full-speed rapid.
static const float RETURN_RATE_MM_MIN = 3000.0f;

static File     job_file;
static size_t   job_size = 0;
static JobState state = JOB_IDLE;
// Percent of the file fed to the parser: byte position / size, so it costs
// nothing to know — no pre-pass to count lines. Runs a planner's depth ahead
// of the pen, which is invisible on a bar. Written only on loop()'s core, so
// the HTTP task never touches the File.
static volatile uint8_t progress_pct = 0;
// Set when a pause has actually lifted the pen (which happens once the
// planner drains, not when the button is pressed). Keeps resume from issuing
// an M3 that was never matched by an M5.
static bool     pen_lifted_for_pause = false;
// Set when a job stops because of an error rather than reaching the end, so
// the UI can say so instead of reporting a normal finish.
static bool     job_error = false;

// Where the job started, so a stop can drive back.
static float origin_x = 0.0f, origin_y = 0.0f;

// Requests from the HTTP task. Each sets its flag and wakes the loop, which
// applies it in job_service() on the task that owns the parser.
static volatile bool req_stop = false;
static volatile bool req_pause = false;
static volatile bool req_resume = false;
static volatile bool req_start = false;
// Quality preset to apply: -1 none, 0 draft, 1 poster. Taken with an atomic
// exchange so a second request landing mid-read isn't lost.
static int8_t req_quality = -1;

// Set while a stop is decelerating the machine. The planner is only flushed
// once the motors are at rest: stepper_reset() at speed is an instant stop,
// which skips steps and sends the return-to-origin move somewhere else.
static bool stopping = false;

static void (*on_change)() = nullptr;

void job_set_on_change(void (*cb)()) { on_change = cb; }

// Change state and tell the UI. Every assignment to `state` goes through
// here so a browser is never left showing a stale value.
static void set_state(JobState s) {
    if (state == s) return;
    state = s;
    if (on_change) on_change();
}

// Pen commands of the job runner's own (pause, resume, end), queued behind
// whatever motion is already planned.
static void queue_pen(bool down) {
    plan_pen(down ? PEN_DOWN_US : PEN_UP_US);
    stepper_wake();
}

// Read-ahead over job_file. Stream::readBytesUntil() goes byte by byte, and
// each byte is a File::read() → locked fread() plus a millis() timeout check;
// one block read per 512 bytes is a fraction of that on the parser's core.
static uint8_t  rd_buf[512];
static uint16_t rd_pos = 0, rd_len = 0;
static bool     rd_eof = false;  // a read returned nothing

static int job_getc() {
    if (rd_pos == rd_len) {
        rd_len = (uint16_t)job_file.read(rd_buf, sizeof(rd_buf));
        rd_pos = 0;
        if (rd_len == 0) { rd_eof = true; return -1; }
    }
    return rd_buf[rd_pos++];
}

// Bytes handed to the parser so far (the file position less what's still
// buffered), for the progress bar and to tell a read error from the end.
static size_t job_consumed() { return job_file.position() - (rd_len - rd_pos); }

// Read one line into `buf`, keeping only what the parser reads: whitespace
// and comments (`;` to the end, `( )`) are dropped and letters folded to
// upper case as it goes. Returns false at end of file. A line ends at LF or
// CR, so CRLF, LF and CR-only files all read the same (CRLF just adds an
// empty line).
//
// Deliberately not String/readStringUntil: that heap-allocates twice per
// line, and a job is tens of thousands of lines. Churning the heap that hard
// while WiFi and the async web server are allocating from it is how you get
// fragmentation failures partway through a long print.
//
// `*bad` is set if the line can't be run as read: it holds a NUL byte, or
// more significant characters than fit in `buf` (comments and whitespace
// don't count, so converters' long comments are fine). Read as a line of
// its own, the cut-off tail could be a bare "X10 Y20", a move.
static bool read_line(char *buf, size_t cap, bool *bad) {
    int c = job_getc();
    if (c < 0) return false;
    size_t n = 0;
    bool paren = false, comment = false;
    *bad = false;
    for (; c >= 0 && c != '\n' && c != '\r'; c = job_getc()) {
        if (c == 0) { *bad = true; continue; }
        if (comment) continue;
        if (paren) { if (c == ')') paren = false; continue; }
        if (c == ';') { comment = true; continue; }
        if (c == '(') { paren = true; continue; }
        if (c == ' ' || c == '\t') continue;
        if (n < cap - 1) buf[n++] = (char)toupper(c);
        else *bad = true;
    }
    buf[n] = '\0';
    return true;
}

void job_init() {
    // Do NOT pass formatOnFail=true: formatting the ~6.7MB partition takes
    // tens of seconds, which is indistinguishable from a hung board. A failed
    // mount just means `pio run -t uploadfs` wasn't run yet (the web UI then
    // 404s).
    LittleFS.begin(false);
}

bool job_start() {
    if (state != JOB_IDLE || req_start) return false;
    // A failed upload leaves no file, so absent or empty means nothing to
    // draw. begin_job() re-checks on loop()'s core.
    File f = LittleFS.open(JOB_PATH, "r");
    if (!f) return false;
    bool empty = f.size() == 0;
    f.close();
    if (empty) return false;
    req_start = true;
    wake_loop();
    return true;
}

void job_pause()  { if (state == JOB_RUNNING) { req_pause = true;  wake_loop(); } }
void job_resume() { if (state == JOB_PAUSED)  { req_resume = true; wake_loop(); } }
void job_stop()   { if (state != JOB_IDLE)    { req_stop = true;   wake_loop(); } }

JobState job_state()       { return state; }
bool     job_idle()        { return state == JOB_IDLE && !req_start; }
uint8_t  job_progress()    { return progress_pct; }
bool     job_had_error()   { return job_error; }
const char *job_quality()  { return quality_poster ? "poster" : "draft"; }

// Called from the HTTP task, so it only queues the preset; job_service()
// applies it on loop()'s core. Refused mid-job: changing the accel limits
// under a running plan would reshape motion already queued.
bool job_set_quality(const char *q) {
    if (state != JOB_IDLE) return false;
    int8_t v;
    if (strcmp(q, "poster") == 0)     v = 1;
    else if (strcmp(q, "draft") == 0) v = 0;
    else return false;
    __atomic_store_n(&req_quality, v, __ATOMIC_RELEASE);
    wake_loop();
    return true;
}

static void begin_job() {
    job_file = LittleFS.open(JOB_PATH, "r");
    if (!job_file) return;
    rd_pos = rd_len = 0;
    rd_eof = false;
    job_size = job_file.size();
    progress_pct = 0;

    // Each job starts from power-on modal state: a G92 origin, feedrate or
    // G0 left by the last job must not move this one.
    gcode_reset();
    // Where the planner will be once anything still queued (a previous
    // stop's return move) has run: that is where this job starts.
    plan_get_position(&origin_x, &origin_y);
    pen_lifted_for_pause = false;
    job_error = false;
    // The quality choice is saved here, once per job, not on every toggle.
    settings_save();
    // Energise before the first move so the carriage is held from the start;
    // the idle release may well have dropped it since the last print.
    stepper_set_drivers(true);
    set_state(JOB_RUNNING);
}

// Abort: stop feeding and decelerate. job_service() finishes the stop with
// end_job(true) once the motors are at rest, which the step ISR wakes it for.
static void begin_stop() {
    if (job_file) job_file.close();
    stopping = true;
    stepper_feed_hold();
}

// Lift the pen — every job ends pen-up, whatever its file did — and after a
// stop drive back to where the job started. The motors are released once
// that has drained (see job_service()).
// Returning to origin flushes the planner, so the machine must be at rest.
static void end_job(bool return_to_origin) {
    if (job_file) job_file.close();

    if (return_to_origin) {
        stepper_reset();
        plan_reset();
        // Re-anchor the planner to the machine's true position: the motors
        // are physically where they stopped, not at a phantom 0,0.
        float sx, sy;
        stepper_get_machine_position_mm(&sx, &sy);
        plan_set_position(sx, sy);
    }
    queue_pen(false);
    if (return_to_origin) {
        plan_buffer_line(origin_x, origin_y, RETURN_RATE_MM_MIN, false);
        stepper_wake();
    }

    pen_lifted_for_pause = false;
    set_state(JOB_IDLE);
}

// Keep the planner topped up. Refilling until it's nearly full (rather than
// one line per wake) is what lets lookahead see a corner coming and carry
// speed through it; a shallow buffer makes the planner decelerate to a
// near-stop at the newest block every time, which on dense stipple work is
// the difference between a smooth plot and a visible stutter. Blank and
// comment lines queue nothing, so a heavily-commented file doesn't drain the
// buffer either.
static void feed() {
    char buf[LINE_BUFFER_SIZE];
    bool bad = false;
    while (plan_buffer_available() >= MAX_BLOCKS_PER_LINE &&
           read_line(buf, sizeof(buf), &bad)) {
        // A failed line aborts the job rather than being skipped. Carrying on
        // would silently drop geometry and draw a mangled partial image with
        // no indication why — and the usual cause (a G92 origin set too far
        // across the bed) affects the whole remainder of the file, not one
        // line.
        if (bad || !gcode_execute_line(buf)) {
            job_error = true;
            begin_stop();
            return;
        }
    }

    // A read that came back empty before the end of the file is an I/O
    // error, not the end of the job.
    if (rd_eof && job_consumed() < job_size) {
        job_error = true;
        begin_stop();
        return;
    }

    // Progress, once per refill rather than per line, and pushed only when
    // the whole percent changes: a job sends at most ~100 updates in total.
    uint8_t pct = job_size ? (uint8_t)((uint64_t)job_consumed() * 100 / job_size) : 100;
    if (pct != progress_pct) {
        progress_pct = pct;
        if (on_change) on_change();
    }
}

void job_service() {
    // Apply cross-task requests on the parser's own task.
    int8_t q = __atomic_exchange_n(&req_quality, (int8_t)-1, __ATOMIC_ACQ_REL);
    if (q >= 0 && state == JOB_IDLE) {
        settings_set_quality(q == 1);
        if (on_change) on_change();
    }
    // Cleared only after begin_job(): until then job_idle() must stay false,
    // or an upload could start replacing the file the job is opening.
    if (req_start) { if (state == JOB_IDLE) begin_job(); req_start = false; }
    if (req_stop) {
        req_stop = false;
        if (state != JOB_IDLE && !stopping) begin_stop();
    }
    // Pause stops feeding new lines, but the planner still holds up to a full
    // buffer of queued motion. Lifting the pen the instant the button is
    // pressed would let that motion run pen-up and silently drop the geometry
    // it was supposed to draw. So: stop feeding now, and only lift once the
    // machine has actually come to rest. Resume puts the pen back down at
    // that same point, which is where the next line continues from.
    if (req_pause) {
        req_pause = false;
        if (state == JOB_RUNNING && !stopping) set_state(JOB_PAUSED);
    }
    if (req_resume) {
        req_resume = false;
        if (state == JOB_PAUSED && !stopping) {
            if (pen_lifted_for_pause) {
                queue_pen(true);
                pen_lifted_for_pause = false;
            }
            set_state(JOB_RUNNING);
        }
    }

    if (state == JOB_RUNNING && job_file) feed();  // may begin a stop itself

    // After feed(), so a stop it began on an error completes in this same
    // pass when the machine is already at rest — nothing else would wake us.
    if (stopping) {
        if (!stepper_is_stopped()) return;  // the ISR wakes us when it is
        stopping = false;
        end_job(true);
    }

    // Everything below needs the machine at rest with nothing queued.
    if (!stepper_is_idle() || !plan_is_empty()) return;

    if (state == JOB_RUNNING && job_file && rd_eof) {
        end_job(false);
        return;  // the pen block wakes us again when it's done
    }

    if (state == JOB_PAUSED && gcode_pen_down() && !pen_lifted_for_pause) {
        queue_pen(false);
        pen_lifted_for_pause = true;
        return;  // the pen block wakes us again when it's done
    }

    if (state == JOB_RUNNING) return;
    // Drop the steppers to zero current as soon as the machine is standing
    // still with no job. Holding a stationary stepper is its worst thermal
    // case (rated current, no back-EMF, no airflow) and a plotter has no
    // gravity load to hold. A paused job keeps holding: releasing mid-job
    // would lose registration and the resumed print would be offset.
    if (state == JOB_IDLE) stepper_set_drivers(false);  // a pin write; repeats are harmless
    stepper_power_save();
}
