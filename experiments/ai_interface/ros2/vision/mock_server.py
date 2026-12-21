"""Mock Vision HTTP service. It reports which image bytes it received."""

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import logging
import os
from uuid import UUID

from common.protocol import MAX_IMAGE_BYTES, SERVICES, digest, image_type


VISION_ID = int(os.environ["VISION_ID"])
SERVICE = SERVICES[VISION_ID]


class VisionHandler(BaseHTTPRequestHandler):
    def reply(self, status, data):
        encoded = json.dumps(data).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(encoded)))
        self.end_headers()
        self.wfile.write(encoded)

    def do_GET(self):
        if self.path == "/health":
            self.reply(200, {"ok": True, "service": SERVICE})
        else:
            self.reply(404, {"error": "not_found"})

    def do_POST(self):
        if self.path != "/infer":
            self.reply(404, {"error": "not_found"})
            return
        try:
            frame_id = UUID(hex=self.headers.get("X-Frame-Id", "")).hex
            vision_id = int(self.headers.get("X-Vision-Id", ""))
            size = int(self.headers.get("Content-Length", ""))
            if vision_id != VISION_ID or not 0 < size <= MAX_IMAGE_BYTES:
                raise ValueError("incorrect Vision ID or image size")
            self.connection.settimeout(4)
            image = self.rfile.read(size)
            if len(image) != size:
                raise ValueError("incomplete HTTP body")
            media_type = image_type(image)
            if self.headers.get("Content-Type") != media_type:
                raise ValueError("incorrect image content type")
        except (ValueError, TimeoutError) as error:
            self.reply(400, {"error": str(error)})
            return

        result = {"frame_id": frame_id, "vision_id": VISION_ID, "service": SERVICE,
                  "bytes_received": len(image), "sha256": digest(image), "mock": True}
        logging.info("POST /infer frame=%s vision_id=%s bytes=%s robot=%s",
                     frame_id, VISION_ID, size, self.headers.get("X-Robot-Id", "-"))
        self.reply(200, result)

    def log_message(self, format, *args):
        # Log the explicit inference event and HTTP errors, without health probes.
        if self.path != "/health" and len(args) >= 2 and not str(args[1]).startswith("2"):
            logging.warning(format, *args)


if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    logging.info("%s awaiting HTTP POST /infer on port 8000", SERVICE)
    ThreadingHTTPServer(("0.0.0.0", 8000), VisionHandler).serve_forever()
