#pragma once

// Who may talk to the board, as pure functions so the host sim can test them
// (webui.cpp applies them as request filters).
//
// There's no login, so two checks keep other web pages out:
// - Host must be a name the board is really reached by — its mDNS name, the
//   homelab proxy (bare or as its tailnet FQDN) — or a dotted-quad IPv4. A
//   DNS-rebinding page arrives under its own name and is refused.
// - Every POST must carry X-Permablot, which a cross-site page can't add
//   without a CORS preflight this server never answers. Plain form posts
//   and no-cors fetches from other sites are refused.

#include <ctype.h>
#include <string.h>
#include <strings.h>

#define HOSTNAME "permablot"

// Whole names only (port aside): a check on the first label alone would let
// in permablot.attacker.example. The tailnet FQDN is matched by its suffix,
// since ts.net names are Tailscale's to hand out, not an attacker's.
inline bool host_ok(const char *h) {
    size_t n = strcspn(h, ":");  // the name, without any :port
    auto is = [&](const char *name) {
        return strlen(name) == n && strncasecmp(h, name, n) == 0;
    };
    auto ends = [&](const char *suffix) {
        size_t s = strlen(suffix);
        return n > s && strncasecmp(h + n - s, suffix, s) == 0;
    };
    // Dotted-quad IPv4: digits and exactly three dots.
    int dots = 0;
    bool ipv4 = n > 0;
    for (size_t i = 0; i < n; i++) {
        if (h[i] == '.') dots++;
        else if (!isdigit((unsigned char)h[i])) ipv4 = false;
    }
    if (ipv4 && dots == 3) return true;
    return is(HOSTNAME ".local") || is("alechomelab") ||
           (strncasecmp(h, "alechomelab.", 12) == 0 && ends(".ts.net"));
}

// Static files refuse "..": the handler joins the URL onto /www/ unfiltered,
// which could otherwise reach /job.gcode.
inline bool path_ok(const char *url) { return strstr(url, "..") == nullptr; }
