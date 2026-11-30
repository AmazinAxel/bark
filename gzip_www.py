# PlatformIO pre-script: builds the LittleFS data dir from data/ with every
# web asset gzipped, so `pio run -t uploadfs` ships only .gz files.
#
# Why gzip only: serveStatic tries "<file>.gz" first and serves it with
# Content-Encoding: gzip (the board's uplink carries ~5x less), and its ETag
# for a .gz is the CRC32 from the gzip trailer, i.e. the content itself. A
# plain file's ETag falls back to its size (LittleFS images carry no mtime),
# so an edit that kept the length would be answered 304 with the stale copy.
#
# data/ stays the source; the output (.pio/data, data_dir in platformio.ini)
# is regenerated on every run and only rewritten when its bytes change, so an
# unchanged UI doesn't force a new filesystem image.
import gzip
import os

Import("env")

src = os.path.join(env.subst("$PROJECT_DIR"), "data")
out = env.subst("$PROJECT_DATA_DIR")

wanted = set()

for root, _, files in os.walk(src):
    for name in files:
        rel = os.path.relpath(os.path.join(root, name), src)
        with open(os.path.join(src, rel), "rb") as f:
            data = gzip.compress(f.read(), compresslevel=9, mtime=0)
        dst = os.path.join(out, rel + ".gz")
        wanted.add(dst)
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        if os.path.exists(dst):
            with open(dst, "rb") as f:
                if f.read() == data:
                    continue
        with open(dst, "wb") as f:
            f.write(data)

# Anything left over from a renamed or deleted asset must not reach the board.
for root, _, files in os.walk(out):
    for name in files:
        path = os.path.join(root, name)
        if path not in wanted:
            os.remove(path)
