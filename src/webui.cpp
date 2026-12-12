#include "webui.h"

#include <Arduino.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <LittleFS.h>
#include <ESPAsyncWebServer.h>

#include "job.h"
#include "access.h"

// Hard error rather than a warning: without credentials the board has no
// network at all, which looks like a WiFi bug later.
#if !__has_include("wifi_config.h")
  #error "src/wifi_config.h missing. Run: cp src/wifi_config.h.example src/wifi_config.h"
#endif
#include "wifi_config.h"
static_assert(sizeof(WIFI_SSID) > 1, "src/wifi_config.h: WIFI_SSID is empty");

// Radio transmit power. The default is the 19.5dBm maximum, but a plotter
// sits near its router and the PA is the biggest heat source on the board
// while transmitting. Override in wifi_config.h if the link is marginal.
#ifndef WIFI_TX_POWER
#define WIFI_TX_POWER WIFI_POWER_11dBm
#endif

static AsyncWebServer server(80);
static AsyncEventSource events("/events");

static const char *state_name() {
    switch (job_state()) {
        case JOB_RUNNING: return "running";
        case JOB_PAUSED:  return "paused";
        default:          return "idle";
    }
}

// The state blob the UI renders from. Also the SSE payload; see below.
//
// snprintf into a caller-supplied buffer rather than building a String: this
// runs on every progress tick and every SSE connect, and the String version did
// ten reallocating appends plus two temporary Strings for the floats. The
// output is bounded and small, so a stack buffer is both faster and takes no
// heap — which matters because the parser is allocating on the same core.
// Only what the page renders: no position or float formatting.
static void state_json(char *out, size_t cap) {
    snprintf(out, cap,
             "{\"state\":\"%s\",\"quality\":\"%s\",\"error\":%s,\"progress\":%u}",
             state_name(),
             job_quality(),
             job_had_error() ? "true" : "false",
             (unsigned)job_progress());
}

// Longest payload is ~66 bytes.
#define STATE_JSON_CAP 96

// Pushed to every connected browser on each state change, so a UI that
// didn't cause the change still sees it.
static void broadcast_state() {
    // Skip the work entirely when nobody's watching. events.send() with zero
    // clients still formats the payload and walks the client list, and this
    // is called on the parser's core several times a second during a print —
    // the common case for this machine is running unattended with no browser
    // open at all.
    if (events.count() == 0) return;
    char buf[STATE_JSON_CAP];
    state_json(buf, sizeof(buf));
    events.send(buf);  // unnamed: the page's onmessage; no id, nothing reads it
}

static void send_ok(AsyncWebServerRequest *req, bool ok) {
    req->send(ok ? 200 : 400, "application/json",
              ok ? "{\"ok\":true}" : "{\"ok\":false}");
}

// The request filters (access.h). Checked as soon as the headers are in and
// before any upload body is written; anything refused falls through to a
// 404.
static bool trusted(AsyncWebServerRequest *r) {
    return host_ok(r->host().c_str()) &&
           (r->method() != HTTP_POST || r->hasHeader("X-Permablot"));
}

static bool static_ok(AsyncWebServerRequest *r) {
    return trusted(r) && path_ok(r->url().c_str());
}

// ───── Upload ─────
// One upload at a time, streamed in chunks so a large gcode file never has to
// fit in RAM (the S3 has 8MB of flash but only ~320KB of heap). It's written
// to UPLOAD_PATH and only renamed to JOB_PATH once complete and verified, so
// the job file is always either whole or absent: never a truncated drawing
// from an aborted, interleaved or failed upload, or a power cut mid-write.
// The old job is deleted first, freeing its space: LittleFS keeps a file's
// blocks until it is closed, so replacing a large job in place could
// otherwise run out of room.
//
// All of this runs on the one async-TCP task, so these need no lock.
static const char *UPLOAD_PATH = "/job.tmp";
static AsyncWebServerRequest *uploader = nullptr;  // owner of the upload
static File   upload_file;
static size_t upload_bytes = 0;
static bool   upload_complete = false;

static void discard_upload() {
    if (upload_file) upload_file.close();
    LittleFS.remove(UPLOAD_PATH);
    uploader = nullptr;
}

static void upload_chunk(AsyncWebServerRequest *req, size_t index,
                         uint8_t *data, size_t len, bool final) {
    if (index == 0) {
        // Never while another upload is open, or while a job is running or
        // about to read JOB_PATH: this request simply doesn't become the
        // uploader, and its completion reports the failure.
        if (uploader || !job_idle()) return;
        uploader = req;
        upload_bytes = 0;
        upload_complete = false;
        // A client that goes away mid-upload never reaches the completion
        // handler; without this the half-written file would stay open.
        req->onDisconnect([req] { if (uploader == req) discard_upload(); });
        LittleFS.remove(JOB_PATH);
        LittleFS.remove(UPLOAD_PATH);
        upload_file = LittleFS.open(UPLOAD_PATH, "w");
    }
    // Not ours, or already failed: an open failure or short write leaves
    // the file closed and the upload incomplete.
    if (uploader != req || !upload_file) return;
    // A short write means the filesystem is full.
    if (upload_file.write(data, len) != len) {
        upload_file.close();
        return;
    }
    upload_bytes += len;
    if (final) {
        upload_file.close();
        upload_complete = true;
    }
}

static void upload_done(AsyncWebServerRequest *req) {
    // A request that never became the uploader (no file part, refused, or
    // a second upload at once) changes nothing on flash.
    if (uploader != req) { send_ok(req, false); return; }
    bool ok = upload_complete;
    // close() returns nothing, so a failure there (the final flush) only
    // shows as a short file.
    if (ok) {
        File f = LittleFS.open(UPLOAD_PATH, "r");
        ok = f && f.size() == upload_bytes;
        if (f) f.close();
    }
    if (ok) ok = LittleFS.rename(UPLOAD_PATH, JOB_PATH);
    if (ok) uploader = nullptr;
    else discard_upload();
    send_ok(req, ok);
}

// Never blocks setup(): the HTTP server comes up regardless and
// auto-reconnect (on by default) joins whenever the router appears (after a
// power cut it often boots slower
// than the board), and ESP-IDF's mDNS responder follows the STA interface's
// IP events itself, so it is started once here and announces on every
// (re)connect with nothing to poll.
static void start_wifi() {
    WiFi.mode(WIFI_STA);
    // Modem-sleep (the default) unless a page is open (see the /events
    // handlers): the radio parks its receiver between beacons, saving
    // ~60-80mA and a matching amount of self-heating. Printing doesn't need
    // it awake — the job streams from flash on the other core.

    // Transmit power only takes once the station has started, which happens
    // asynchronously, and association can reset it to the AP's country
    // limit: so it's set on every connect.
    WiFi.onEvent([](arduino_event_id_t) { WiFi.setTxPower(WIFI_TX_POWER); },
                 ARDUINO_EVENT_WIFI_STA_CONNECTED);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    // The only client is the homelab's proxy (flake: hosts/alechomelab/
    // services.nix), which looks this name up over IPv4 mDNS for every
    // connection. So: an A record and nothing else — no IPv6, no DNS-SD
    // service advertisement, nothing extra on the air.
    MDNS.begin(HOSTNAME);
}

void webui_init() {
    // An upload cut off by a reset or power loss.
    LittleFS.remove(UPLOAD_PATH);

    start_wifi();

    // Push state to browsers whenever the job changes it on its own — a job
    // starting, pausing, finishing or progressing isn't tied to any request,
    // so without this the UI shows whatever it saw last.
    job_set_on_change(broadcast_state);

    // A dozing radio answers each request only at its next wake-up (100-300ms
    // depending on the router), and a page makes several in a row. So the
    // radio stays fully awake while any page is open — each holds this
    // stream — and dozes again when the last one closes. Both callbacks run
    // on the one async-TCP task, so the count needs no lock.
    static int pages_open = 0;
    events.onConnect([](AsyncEventSourceClient *c) {
        if (pages_open++ == 0) WiFi.setSleep(false);
        // A client that vanishes without closing (a phone going to sleep)
        // is otherwise only noticed on the next send, and an idle board sends
        // nothing, so the radio would stay awake. TCP keepalive lets the
        // stack find it: three unanswered probes 30s apart close it. (Through
        // the homelab proxy this sees the proxy's connection, which stays up
        // as long as the proxy's own side does.)
        c->client()->setKeepAlive(30000, 3);
        char buf[STATE_JSON_CAP];
        state_json(buf, sizeof(buf));
        c->send(buf);
    });
    events.onDisconnect([](AsyncEventSourceClient *) {
        if (--pages_open == 0) WiFi.setSleep(true);
    });
    events.setFilter(trusted);
    server.addHandler(&events);

    // Requests are applied on loop()'s core, which pushes the resulting state
    // to every browser itself — pushing here would only resend the old one.
    // Refused while an upload is writing the job file.
    server.on("/print", HTTP_POST, [](AsyncWebServerRequest *req) {
        send_ok(req, !uploader && job_start());
    }).setFilter(trusted);

    // Separate pause and resume, not a toggle: a double click, a second
    // browser or a stale page must not undo what the user asked for.
    server.on("/pause", HTTP_POST, [](AsyncWebServerRequest *req) {
        job_pause();
        send_ok(req, true);
    }).setFilter(trusted);

    server.on("/resume", HTTP_POST, [](AsyncWebServerRequest *req) {
        job_resume();
        send_ok(req, true);
    }).setFilter(trusted);

    server.on("/stop", HTTP_POST, [](AsyncWebServerRequest *req) {
        job_stop();
        send_ok(req, true);
    }).setFilter(trusted);

    server.on("/quality", HTTP_POST, [](AsyncWebServerRequest *req) {
        if (!req->hasParam("q", true)) { send_ok(req, false); return; }
        send_ok(req, job_set_quality(req->getParam("q", true)->value().c_str()));
    }).setFilter(trusted);

    // Gcode upload. The browser has already done the PDF conversion, so this
    // is a plain text body streamed straight to flash.
    server.on("/upload", HTTP_POST, upload_done,
        [](AsyncWebServerRequest *req, const String &, size_t index, uint8_t *data,
           size_t len, bool final) { upload_chunk(req, index, data, len, final); }
    ).setFilter(trusted);

    // Static assets LAST: serveStatic("/") matches every path, so registering
    // it before the API routes makes it swallow /print and friends.
    //
    // no-cache, not max-age: the browser revalidates every load, so a fresh
    // `uploadfs` (UI or stickers.json edits) shows up immediately instead of
    // a day later. The image holds only .gz files (gzip_www.py), whose ETag
    // is the gzip CRC, so an unchanged file costs a 304 and no body.
    server.serveStatic("/", LittleFS, "/www/")
          .setDefaultFile("index.html")
          .setCacheControl("no-cache")
          .setFilter(static_ok);

    // No framing by other sites: a framed page is same-origin with the board,
    // so its clicks would pass both checks above (clickjacking). A <meta> CSP
    // can't say frame-ancestors, so it's a header.
    DefaultHeaders::Instance().addHeader("X-Frame-Options", "DENY");

    server.begin();
}
