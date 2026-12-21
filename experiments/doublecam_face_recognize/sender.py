"""sender adapter for the local stereo experiment."""

import json
import secrets
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any

import cv2

from camera import Camera


def sender(args: Any) -> None:
    token = args.token
    if not token or len(token) < 16:
        raise ValueError('Set a shared STEREO_LAB_TOKEN of at least 16 characters')
    camera = Camera(args.camera)

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self) -> Any:
            if not secrets.compare_digest(self.headers.get('X-Lab-Token', ''), token):
                self.send_error(403)
                return
            if self.path == '/clock':
                payload = json.dumps({'remote_ns': time.monotonic_ns()}).encode()
                self.send_response(200)
                self.send_header('Content-Type', 'application/json')
            elif self.path == '/frame.jpg':
                item = camera.latest()
                if item is None:
                    self.send_error(503, 'Waiting for camera')
                    return
                stamp, seq, frame = item
                ok, encoded = cv2.imencode(
                    '.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 92]
                )
                if not ok:
                    self.send_error(500)
                    return
                payload = encoded.tobytes()
                self.send_response(200)
                self.send_header('Content-Type', 'image/jpeg')
                self.send_header('X-Capture-Ns', str(stamp))
                self.send_header('X-Sequence', str(seq))
            else:
                self.send_error(404)
                return
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(payload)))
            self.end_headers()
            try:
                self.wfile.write(payload)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def log_message(self, *unused) -> Any:
            pass

    server = ThreadingHTTPServer((args.bind, args.port), Handler)
    print(f'Sender ready on port {args.port}. Shared token is configured.', flush=True)
    print(
        'Keep the camera fixed. Ctrl+C stops transmission. No images saved here.',
        flush=True,
    )
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        camera.close()
