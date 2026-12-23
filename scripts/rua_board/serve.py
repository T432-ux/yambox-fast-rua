"""Serve only the YAM Box observation page. Saved packets are the default."""

from __future__ import annotations

import argparse
import json
import webbrowser
from contextlib import suppress
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit

from yambox02.bridge import LIMIT, TYPE, Feed, unpack

WEB = Path(__file__).with_name("web")
EXAMPLES = WEB.parents[2] / "examples"
FRAME = "/work/yambox02/frame"
FILES = {
    "index.html": "text/html; charset=utf-8",
    "main.js": "text/javascript; charset=utf-8",
    "real.js": "text/javascript; charset=utf-8",
    "shared.js": "text/javascript; charset=utf-8",
    "base.css": "text/css; charset=utf-8",
    "real.css": "text/css; charset=utf-8",
    "mark.svg": "image/svg+xml",
}


class Saved:
    def __init__(self, path):
        with path.open("rb") as stream:
            self.packet = stream.read(LIMIT + 1)
        meta, _ = unpack(self.packet)
        self.ident = meta["calibration"]

    def frame(self):
        return self.packet

    def close(self):
        pass


class Board:
    def __init__(self, feed=None):
        self.feed = feed

    def close(self):
        if self.feed is not None:
            self.feed.close()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def reply(self, code, data, mime="application/json; charset=utf-8"):
        if not isinstance(data, bytes):
            data = json.dumps(data).encode()
        self.send_response(code)
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Cross-Origin-Resource-Policy", "same-origin")
        self.send_header("Referrer-Policy", "no-referrer")
        self.send_header(
            "Content-Security-Policy",
            "default-src 'self'; object-src 'none'; base-uri 'none'; frame-ancestors 'none'; "
            "img-src 'self' blob: data:; style-src 'self' 'unsafe-inline'; connect-src 'self'",
        )
        self.end_headers()
        if self.command != "HEAD":
            self.wfile.write(data)

    def route(self):
        host = f"127.0.0.1:{self.server.server_port}"
        if self.headers.get_all("Host") != [host]:
            return self.reply(403, {"error": "Invalid host"})
        url = urlsplit(self.path)
        feed = self.server.board.feed
        if self.command in ("GET", "HEAD"):
            if self.path == "/work/init":
                return self.reply(
                    200,
                    {
                        "yambox02": feed.ident if feed else None,
                        "offline": isinstance(feed, Saved),
                    },
                )
            name = "index.html" if self.path == "/" else self.path.removeprefix("/ui/")
            if (self.path == "/" or self.path.startswith("/ui/")) and name in FILES:
                return self.reply(200, (WEB / name).read_bytes(), FILES[name])
        elif url.path == FRAME and feed is not None:
            if self.headers.get_all("Origin") != ["http://" + host]:
                return self.reply(403, {"error": "Local requests only"})
            if (
                self.path != FRAME
                or self.headers.get_content_type() != "application/json"
                or self.headers.get_all("Content-Length") != ["2"]
                or "Transfer-Encoding" in self.headers
                or self.rfile.read(2) != b"{}"
            ):
                return self.reply(400, {"error": "Expected an empty JSON object"})
            try:
                packet = feed.frame()
            except (OSError, ValueError, RuntimeError):
                return self.reply(503, {"error": "Camera feed unavailable"})
            return self.reply(200, packet, TYPE)
        self.reply(404, {"error": "Unknown endpoint"})

    def handle_request(self):
        with suppress(ConnectionError, TimeoutError):
            self.route()

    do_HEAD = do_GET = do_POST = handle_request


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument(
        "--yambox02", action="store_true", help="Read cameras via the configured SSH alias"
    )
    mode.add_argument("--packet", type=Path, help="View a saved RGB-D packet")
    parser.add_argument("--port", type=int, default=18749)
    parser.add_argument("--open", action="store_true")
    args = parser.parse_args()
    if not 0 <= args.port <= 65535:
        parser.error("Invalid port")
    try:
        if args.yambox02:
            feed = Feed()
        else:
            path = args.packet
            if path is None:
                inputs = json.loads((EXAMPLES / "inputs.json").read_bytes())
                path = EXAMPLES / inputs["right-live-04"]
            feed = Saved(path)
    except (OSError, ValueError, KeyError, RuntimeError) as exc:
        parser.error(str(exc))
    board = Board(feed)
    try:
        with ThreadingHTTPServer(("127.0.0.1", args.port), Handler) as server:
            server.board = board
            url = f"http://127.0.0.1:{server.server_port}/#real"
            print("Camera access" if args.yambox02 else "Offline packet", url, flush=True)
            if args.open:
                webbrowser.open(url)
            with suppress(KeyboardInterrupt):
                server.serve_forever(poll_interval=0.25)
    finally:
        board.close()


if __name__ == "__main__":
    main()
