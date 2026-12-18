"""Local MJPEG view and optional acknowledged driving result."""

import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Condition


class LatestFrame:
    def __init__(self):
        self.changed = Condition()
        self.version = 0
        self.image = None

    def publish(self, image):
        with self.changed:
            self.version += 1
            self.image = image
            self.changed.notify_all()

    def snapshot(self) -> bytes | None:
        with self.changed:
            return self.image

    def current_version(self):
        with self.changed:
            return self.version

    def wait_for_frame(self, version):
        with self.changed:
            if self.changed.wait_for(lambda: self.version != version, timeout=90):
                return self.version, self.image
        return version, None


class PreviewHandler(BaseHTTPRequestHandler):
    def write_payload(
        self, payload: bytes, content_type: str, status: int = 200
    ) -> None:
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(payload)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        try:
            self.wfile.write(payload)
        except OSError:
            pass

    def do_GET(self):
        if self.path == "/health":
            self.send_response(200)
            self.end_headers()
            return
        if self.path == "/preview/signs.json" and self.server.sign_preview is not None:
            payload = self.server.sign_preview.snapshot()
            if payload is None:
                self.send_error(404)
            else:
                self.write_payload(payload, "application/json; charset=utf-8")
            return
        if self.server.latest_result is not None:
            if self.path == "/":
                self.write_payload(
                    Path(__file__).with_name("preview.html").read_bytes(),
                    "text/html; charset=utf-8",
                )
                return
            if self.path in ("/results/latest.json", "/results/latest.json?pretty=1"):
                payload = self.server.latest_result.snapshot()
                if payload is None:
                    self.write_payload(
                        b'{"error":"no_acknowledged_result"}',
                        "application/json; charset=utf-8",
                        status=404,
                    )
                    return
                if self.path.endswith("?pretty=1"):
                    payload = json.dumps(
                        json.loads(payload), indent=2, ensure_ascii=False
                    ).encode()
                self.write_payload(payload, "application/json; charset=utf-8")
                return
        if self.path != "/preview.mjpg":
            self.send_error(404)
            return

        version = self.server.latest.current_version()
        self.connection.settimeout(5)
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()

        try:
            while True:
                version, image = self.server.latest.wait_for_frame(version)
                if image is None:
                    return
                headers = f"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: {len(image)}\r\n\r\n"
                self.wfile.write(headers.encode("ascii") + image + b"\r\n")
        except OSError:
            # The player closed the connection or stopped reading.
            return

    def log_request(self, code="-", size="-"):
        if self.path not in ("/health", "/preview/signs.json", "/results/latest.json?pretty=1"):
            super().log_request(code, size)


class PreviewServer(ThreadingHTTPServer):
    def __init__(
        self, address, latest, *, latest_result: LatestFrame | None = None,
        sign_preview: LatestFrame | None = None,
    ):
        self.latest = latest
        self.latest_result = latest_result
        self.sign_preview = sign_preview
        super().__init__(address, PreviewHandler)
