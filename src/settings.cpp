#include "settings.h"
#include "planner.h"
#include <EEPROM.h>
#include <Arduino.h>

bool quality_poster;

// Quality presets, from calibrating this machine (docs/CALIBRATION.md). The
// only definition of the planner's Cartesian limits: boot, a fresh board and
// the web UI's toggle all go through apply_preset(). The motor caps
// (config.h) bind on top: the faster motor turns `load` times the tip speed
// (≥ 1, √2 on the diagonals), so no tip cap above them can ever apply.
//
// What buys quality is acceleration and corner tolerance, not top speed:
// lower acceleration means less ringing when the carriage reverses, and a
// smaller junction deviation slows harder at corners instead of rounding
// them off.
struct Preset {
    float feed_mm_min, rapid_mm_min, accel_mm_s2, junction_deviation_mm;
};
// Everything the motors allow; the looser corners are what make it quick on
// dense stipple work.
static const Preset DRAFT  = { MOTOR_MAX_RATE_MM_MIN, MOTOR_MAX_RATE_MM_MIN,
                               MOTOR_MAX_ACCEL_MM_S2, 0.05f };
// ~60% speed, ~30% acceleration, tight corners.
static const Preset POSTER = { 8000.0f, 8000.0f, 6000.0f, 0.01f };

static void apply_preset(bool poster) {
    const Preset &p = poster ? POSTER : DRAFT;
    planner_max_feedrate_mm_min   = p.feed_mm_min;
    planner_max_rapid_mm_min      = p.rapid_mm_min;
    planner_max_accel_mm_s2       = p.accel_mm_s2;
    planner_junction_deviation_mm = p.junction_deviation_mm;
    quality_poster = poster;
}

// On-flash layout. The EEPROM library keeps this in NVS, which wear-levels
// across its pages, but every commit is still a flash write.
//
// v3 holds only the preset. Older blobs (v2: a table of $ settings, which
// nothing could change any more) don't match and boot as draft.
static const uint32_t SETTINGS_MAGIC   = 0xB107B107u;
static const uint32_t SETTINGS_VERSION = 3u;

struct SavedSettings {
    uint32_t magic;
    uint32_t version;
    uint8_t  poster;
};

void settings_load() {
    EEPROM.begin(sizeof(SavedSettings));
    SavedSettings s;
    EEPROM.get(0, s);
    bool valid = s.magic == SETTINGS_MAGIC && s.version == SETTINGS_VERSION;
    apply_preset(valid && s.poster);
}

void settings_set_quality(bool poster) { apply_preset(poster); }

void settings_save() {
    // Zero-init so the struct's padding is deterministic for the comparison.
    SavedSettings s = {};
    s.magic   = SETTINGS_MAGIC;
    s.version = SETTINGS_VERSION;
    s.poster  = quality_poster;
    // Unchanged data is never re-written.
    SavedSettings cur;
    EEPROM.get(0, cur);
    if (memcmp(&cur, &s, sizeof(s)) == 0) return;
    EEPROM.put(0, s);
    EEPROM.commit();
}
