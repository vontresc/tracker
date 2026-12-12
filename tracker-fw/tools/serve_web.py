#!/usr/bin/env python3
"""Serve the Web Bluetooth console pages (tracker-fw/web) on localhost.

Web Bluetooth only works on a secure origin, and http://localhost counts as one,
so the pages must be served locally rather than opened as file:// URLs.
Every response carries Cache-Control: no-store, so the browser never shows a
stale page after you edit the web files or reflash.

    python3 tools/serve_web.py [--port 8765] [--root web]
"""
import argparse
import functools
import http.server
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_ROOT = os.path.normpath(os.path.join(HERE, "..", "web"))

PAGES = [
    ("Base (T-Echo Plus) console", "base_ble/index.html"),
    ("Base raw command console", "base_ble/console.html"),
    ("Tracker (WisBlock) console", "tracker_ble/index.html"),
]


class NoCacheHandler(http.server.SimpleHTTPRequestHandler):
    def end_headers(self):
        self.send_header("Cache-Control", "no-store")
        super().end_headers()

    def log_message(self, fmt, *args):  # quieter than the default per-request log
        if not self.path.endswith((".png", ".ico")):
            sys.stderr.write("%s %s\n" % (self.log_date_time_string(), fmt % args))


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--root", default=DEFAULT_ROOT)
    a = ap.parse_args()

    handler = functools.partial(NoCacheHandler, directory=a.root)
    try:
        srv = http.server.ThreadingHTTPServer(("127.0.0.1", a.port), handler)
    except OSError as e:
        sys.exit("port %d is busy (%s) - is the console already running? try 'make serve-stop'" % (a.port, e))

    print("Serving %s (Chrome or Edge; Safari has no Web Bluetooth)" % a.root)
    for name, path in PAGES:
        print("  %-28s http://localhost:%d/%s" % (name, a.port, path))
    print("Ctrl-C to stop.", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
