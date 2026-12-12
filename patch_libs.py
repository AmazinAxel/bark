# PlatformIO pre-script: fixes in installed libraries that upstream doesn't
# have yet. Runs every build; each fix is an exact text replacement, applied
# once (the patched text is recognised) and loud if the library changed
# under it, so a version bump can't silently drop a fix.
#
# ESPAsyncWebServer 3.12.1, AsyncEventSource.cpp: _onDisconnect() (async_tcp
# task) nulls _client without the queue lock that send() (here: the loop task,
# broadcasting progress) holds while it uses _client. A page closing during a
# broadcast could then dereference null and reboot the board mid-print.
#
# Same library, WebRequest.cpp: a header line with no newline grows a String
# without bound until an allocation fails, which can starve WiFi of heap
# first. Capped at 4KB per line, far over anything a browser sends.
import os

Import("env")

PATCHES = [
    (
        os.path.join("ESPAsyncWebServer", "src", "AsyncEventSource.cpp"),
        "  _client = nullptr;\n  _server->_handleDisconnect(this);",
        "  {\n"
        "    asyncsrv::lock_guard_type lock(_lockmq);  // patched: see patch_libs.py\n"
        "    _client = nullptr;\n"
        "  }\n"
        "  _server->_handleDisconnect(this);",
    ),
    (
        os.path.join("ESPAsyncWebServer", "src", "WebRequest.cpp"),
        "        if (!_temp.reserve(_temp.length() + len)) {",
        "        if (_temp.length() + len > 4096 || !_temp.reserve(_temp.length() + len)) {"
        "  // patched: see patch_libs.py",
    ),
]

libdeps = os.path.join(env.subst("$PROJECT_LIBDEPS_DIR"), env.subst("$PIOENV"))

for rel, old, new in PATCHES:
    path = os.path.join(libdeps, rel)
    with open(path, encoding="utf-8") as f:
        text = f.read()
    if new in text:
        continue
    if text.count(old) != 1:
        raise SystemExit("patch_libs.py: %s changed upstream; re-check the patch" % path)
    with open(path, "w", encoding="utf-8") as f:
        f.write(text.replace(old, new))
