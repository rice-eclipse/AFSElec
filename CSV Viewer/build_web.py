"""
Build the web viewer into web/dist: the page (web/), the shared Python core (afs_core/) and the
firmware column layouts (firmware_headers.json, read from ../Code/MainSoftware/Main/src).

    py build_web.py            build web/dist
    py build_web.py --serve    build, then serve it on http://localhost:8000

GitHub Actions runs the same script on every push to master and publishes web/dist to GitHub Pages,
so the website always runs the Python you last committed.
"""
from __future__ import annotations

import argparse
import functools
import http.server
import json
import os
import shutil
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
WEB = os.path.join(HERE, "web")
DIST = os.path.join(WEB, "dist")
sys.path.insert(0, HERE)


def version():
    try:
        sha = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=HERE, capture_output=True, text=True,
                             timeout=10).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        sha = ""
    return (sha or "local") + time.strftime(" · built %Y-%m-%d %H:%M")


def build():
    from afs_core import tables

    if os.path.isdir(DIST):
        shutil.rmtree(DIST)
    os.makedirs(DIST)
    for name in os.listdir(WEB):
        src = os.path.join(WEB, name)
        if name in ("dist", "__pycache__"):
            continue
        dst = os.path.join(DIST, name)
        (shutil.copytree if os.path.isdir(src) else shutil.copy2)(src, dst)

    py = os.path.join(DIST, "py")
    os.makedirs(os.path.join(py, "afs_core"))
    files = []
    for name in sorted(os.listdir(os.path.join(HERE, "afs_core"))):
        if name.endswith(".py"):
            shutil.copy2(os.path.join(HERE, "afs_core", name), os.path.join(py, "afs_core", name))
            files.append(f"afs_core/{name}")
    shutil.move(os.path.join(DIST, "webapi.py"), os.path.join(py, "webapi.py"))
    files.append("webapi.py")

    fw = tables.firmware_headers()
    if fw["nav"] or fw["sensor"]:
        with open(os.path.join(py, "afs_core", "firmware_headers.json"), "w", encoding="utf-8") as fh:
            json.dump({"nav": fw["nav"], "sensor": fw["sensor"], "source": "firmware source"}, fh, indent=1)
        files.append("afs_core/firmware_headers.json")
    with open(os.path.join(py, "manifest.json"), "w", encoding="utf-8") as fh:
        json.dump({"files": files, "version": version()}, fh, indent=1)
    open(os.path.join(DIST, ".nojekyll"), "w").close()
    print(f"built {DIST} ({len(files)} python files; firmware columns: "
          f"{'yes' if fw['nav'] or fw['sensor'] else 'built-in copy'})")


class _Handler(http.server.SimpleHTTPRequestHandler):
    def end_headers(self):
        self.send_header("Cache-Control", "no-store")
        super().end_headers()

    def log_message(self, *args):
        pass


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--serve", action="store_true", help="serve web/dist after building")
    ap.add_argument("--port", type=int, default=8000)
    args = ap.parse_args()
    build()
    if args.serve:
        handler = functools.partial(_Handler, directory=DIST)
        with http.server.ThreadingHTTPServer(("127.0.0.1", args.port), handler) as srv:
            print(f"serving http://localhost:{args.port}  (Ctrl+C to stop)")
            try:
                srv.serve_forever()
            except KeyboardInterrupt:
                pass


if __name__ == "__main__":
    main()
