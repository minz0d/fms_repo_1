"""Local MJPEG view of the latest complete camera JPEG."""

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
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

    def current_version(self):
        with self.changed:
            return self.version

    def wait_for_frame(self, version):
        with self.changed:
            if self.changed.wait_for(lambda: self.version != version, timeout=90):
                return self.version, self.image
        return version, None


class PreviewHandler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path == "/health":
            self.send_response(200)
            self.end_headers()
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
        if self.path != "/health":
            super().log_request(code, size)


class PreviewServer(ThreadingHTTPServer):
    def __init__(self, address, latest):
        self.latest = latest
        super().__init__(address, PreviewHandler)
