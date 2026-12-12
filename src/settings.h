#pragma once

// The one persisted setting: which quality preset the planner runs. Every
// Cartesian speed and acceleration limit comes from the preset
// (settings.cpp); the motor caps, envelope and pen widths are compile-time
// constants in config.h.
extern bool quality_poster;

// Apply the saved preset (draft if none). Call once on boot, before
// anything reads a planner limit.
void settings_load();

// Apply a preset to the planner. RAM only: settings_save() persists it.
void settings_set_quality(bool poster);

// Persist the current preset, skipped when unchanged. Called when a job
// starts, not on every toggle, so clicking back and forth costs no flash
// writes; a reboot before the next print keeps the last printed choice.
void settings_save();
