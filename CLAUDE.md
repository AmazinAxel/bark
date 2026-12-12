# Printerblot — working notes

Blot pen plotter firmware on a **Seeed XIAO ESP32-S3** (migrated from an
RP2040 XIAO; the D0-D10 aliases hit the same pads, so the carrier board is
unchanged). Hosts its own web UI — the **only** interface: no USB/serial
input, no daemon, no connected computer.

Full architecture is in [docs/FIRMWARE.md](docs/FIRMWARE.md). This file is the
short version plus the things that bite.

## Module map

| File | Role |
|------|------|
| `main.cpp` | `setup()`; `loop()` = sleep until woken, then service |
| `wake.cpp` | loop wake-ups (FreeRTOS task notification), ISR-safe |
| `gcode.cpp` | tokenizer + the supported subset (G0/G1/G21/G90/G92/M3/M5) |
| `planner.cpp` | 16-block ring, junction deviation, trapezoids |
| `stepper.cpp` | step ISR: Bresenham + velocity, **integer only**; pen blocks; drivers; CPU clock |
| `hwtimer.cpp` | the two hardware timers (group 0 step, group 1 servo), IRAM alarm helpers |
| `penservo.cpp` | manual 50Hz pulse on timer group 1; travel/hold counted in frames |
| `job.cpp` | streams `/job.gcode` into the parser, web requests, idle release |
| `webui.cpp` | WiFi, mDNS `permablot` (A record only), async HTTP, SSE, upload (temp file + rename); Host/`X-Permablot` checks |
| `settings.cpp` | the quality presets (the Cartesian caps); persists only which one |
| `access.h` | Host / path checks for the web server (pure, tested in the sim) |
| `kinematics.h` | CoreXY forward/inverse + `motor_load_for_unit_dir` |

PDF→gcode happens in the browser via `convert.js` served from
amazinaxel.com, **not** vendored here. Speed/accel calibration is to become
a web tool, specced in [docs/CALIBRATION.md](docs/CALIBRATION.md) (it
replaced USB `tune.py`).

## Hard constraints — violating these crashes or stutters the plot

1. **No floating point in the step ISR.** Xtensa FreeRTOS allocates the FPU
   lazily and doesn't save coprocessor state across interrupts → EXCCAUSE 4
   the moment another task owns the FPU. Hence the hand-rolled `isqrt()`.
   This crashed mid-print when the network stack was busy.
2. **No `digitalWrite` / `delayMicroseconds` / `gpio_set_level` in the ISR.**
   All live in flash; an `ESP_INTR_FLAG_IRAM` handler panics with "Cache
   disabled but cached memory region accessed" as soon as anything writes to
   flash. Use `isr_pin_write()` / `isr_delay_us_since()` from `config.h`.
3. **Everything the ISRs reach must be `IRAM_ATTR`** — including
   `plan_get_current_block()`, `plan_discard_current_block()` and
   `wake_loop_from_isr()`.
4. **The pen servo can't use PWM.** It's on D6 = GPIO43 (UART0); the LEDC
   matrix can't route there, so `Servo`/ESP32Servo hangs in `attach()`.
   `penservo.cpp` bit-bangs 50Hz from a hardware timer instead. There is
   deliberately **no servo library dependency**.
5. **CoreXY: pure X/Y are the *fastest* directions, ±45° the slowest** —
   inverse of a Cartesian machine. `$112`/`$122` are motor-space caps and
   bind first on diagonals (`$112`/√2).
6. **Event-driven: no polling, no delays, no software timers.** `loop()`
   sleeps in `wake_wait()`; anything that changes state the loop must act on
   wakes it (step ISR: slot freed / pen block / stopped; servo ISR: pen
   arrived; HTTP: requests). A new state change without a wake is a hang —
   the host sim's tests catch these. The one wait is the sub-2µs remainder
   of the STEP pulse inside the ISR.

## Design decisions worth not re-litigating

- **USB is gone** (Oct 2026): no serial protocol, no `$` commands, no
  realtime bytes, `ARDUINO_USB_CDC_ON_BOOT=0`. Printing is web upload only.
- **G-code is the generators' subset.** Unknown-but-harmless codes are
  skipped; anything that would misplace geometry (arcs, G20, G91, G28...) or
  an out-of-bounds move stops the print. Don't add codes without a consumer.
- **A line queues ≤ `MAX_BLOCKS_PER_LINE`** (2 pen + 1 move), and the feeder
  only parses with that many slots free, so nothing waits for a slot.
- **One persisted setting: the quality preset.** Each preset sets the
  Cartesian caps (`settings.cpp`, also the boot default); motor caps,
  envelope and pen widths are `config.h` constants. Saved when the next job
  starts, and only if it changed — toggling writes nothing.
- **Motors**: enabled directly when a job starts, released directly once
  there's no job and nothing queued; a paused job keeps holding.
- **A stop preserves motor position** (the motors are physically wherever
  they are); the planner is re-anchored to it, not to a phantom 0,0.
- **`job_service()` fills the planner** rather than one line per wake —
  lookahead needs depth to carry speed through a corner.
- **No loop watchdog**: the loop sleeps indefinitely by design.
- **Reached via the homelab, not directly.** Clients don't resolve `.local`;
  `alechomelab:8000` (flake `hosts/alechomelab/services.nix`) is a
  socket-activated `systemd-socket-proxyd` to `permablot.local:80`, tailnet
  only. So the firmware publishes an IPv4 mDNS A record and nothing else —
  no IPv6, no DNS-SD. The hostname is hardcoded on both sides.
- **CPU runs 80MHz when fully idle**, 240MHz before any motion
  (`stepper_wake()`): the step ISR's timing assumes `F_CPU`. WiFi is in
  modem-sleep except while a page holds /events open (event-driven).
- **The web UI's look is cabin.css, which is Flurry's styling.** `data/www/index.html`
  only does layout; colors, borders, control heights, the pressed button, the
  `<progress>` levelbar, button rows (`.buttons`) and the focused card (`.card.focused`,
  only the status card while a job is live) all come from `amazinaxel.com/css/cabin.css` (source:
  `~/Projects/site/static/css/cabin.css`, each rule documented against the Flurry
  file it mirrors). To change the look, change cabin (and Flurry), never override it
  here. Deploy cabin before `uploadfs` when the UI starts relying on a new rule.
- **No `String` in the job feed path.** Tens of thousands of lines × 2 heap
  allocs, competing with WiFi for a ~320KB heap.

## Toolchain: Arduino core 3.3 / IDF 5.5, legacy timer driver kept

`platform = espressif32@8.0.0` (Arduino core 3.3.12 / IDF 5.5; migrated
Dec 2026 from 7.1.3 on core 2.0.17 — **not yet bench-tested**). 9.x drops
`driver/timer.h`.

- `hwtimer.cpp` (both timers) still uses the legacy `driver/timer.h`. Its
  `timer_group_*_in_isr` calls are IRAM register writes (verified in the
  map), while this build's `gptimer_set_alarm_action()` isn't in IRAM
  (`CONFIG_GPTIMER_CTRL_FUNC_IN_IRAM` isn't set in the precompiled libs). The driver's deprecation
  `#warning` is switched off with its own Kconfig symbol
  (`CONFIG_GPTIMER_SUPPRESS_DEPRECATE_WARN`, platformio.ini), so the build
  stays warning-free. Moving to gptimer means its ISR-safe calls or the timer
  LL directly; it's all inside `hwtimer.cpp`.
- After any platform change, check with `nm` that everything the ISRs reach
  (`stepper_isr`, `servo_isr`, `timer_group_*_in_isr`, `timer_isr_default`,
  `wake_loop_from_isr`, the planner's current/discard) links at 0x403xxxxx.
- `patch_libs.py` patches two ESPAsyncWebServer 3.12.1 bugs at build time
  and fails the build if the library text changes; pins are exact.

## Known-unfixed

- **Feed hold decelerates across blocks but parks at pen blocks.** Job Stop
  uses it, so it decelerates before flushing the planner.
- **Soft limits are always enforced** in `plan_buffer_line()` —
  the single choke point all motion routes through. An out-of-range move
  stops the print rather than being skipped. Limits are on **machine**
  coordinates (0,0 = pen position at power-on), so a `G92` origin set far
  across the bed legitimately shrinks the drawable area.

## Build / verify

```sh
pio run              # compile (must be warning-free; -Wall on src/ only)
pio run -t upload    # firmware
pio run -t uploadfs  # web UI from data/ → LittleFS
nsp gcc -c test/host/run.sh   # host simulation, all tests
```

`src/wifi_config.h` is required and gitignored (hard `#error` if missing) —
the real one holds credentials, never overwrite it. `pio`: `nsp
platformio -c pio run`. An empty `WIFI_SSID` is a compile error.

`test/host/` is the test suite: it compiles the real firmware modules against
stubs (`test/host/stub/`) and simulates time, both timers, pins, flash and
the loop's wake-ups, checking every pin edge and each job end to end. It
can't model real cycle timing inside an ISR, so bench-testing on hardware is
still the last word.
