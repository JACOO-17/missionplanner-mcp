"""Loopback-only live view. Writes use the MCP tools; the page only reads.

The map draws from local data. Online base-map tiles (OpenStreetMap) are off until the user ticks the box on the page."""
import json
import secrets
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit


class Viewer:
    def __init__(self, session):
        token = "/" + secrets.token_urlsafe(24)
        html = Path(__file__).with_name("live.html").read_bytes()

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                url = urlsplit(self.path)
                if url.path == token + "/":
                    data, mime = html, "text/html; charset=utf-8"
                elif url.path == token + "/state":
                    query = parse_qs(url.query)
                    try:
                        offset = max(0, int(query.get("offset", ["0"])[0]))
                        after = max(0, int(query.get("after", ["0"])[0]))
                        track = max(0, int(query.get("track", ["0"])[0]))
                    except ValueError:
                        self.send_error(400)
                        return
                    result = {"state": session.state(), "events": session.messages(after, 7, 150),
                              "table": session.table(query.get("search", [""])[0], offset, 60),
                              "map": session.map_state(track)}
                    data, mime = json.dumps(result, allow_nan=False).encode(), "application/json"
                else:
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header("Content-Type", mime)
                self.send_header("Cache-Control", "no-store")
                self.send_header("Referrer-Policy", "no-referrer")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                try:
                    self.wfile.write(data)
                except (BrokenPipeError, ConnectionResetError):
                    pass

            def log_message(self, *args):
                pass

        self.http = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.url = f"http://127.0.0.1:{self.http.server_port}{token}/"
        self.thread = threading.Thread(target=self.http.serve_forever, daemon=True)
        self.thread.start()

    def close(self):
        self.http.shutdown()
        self.http.server_close()
        self.thread.join()

