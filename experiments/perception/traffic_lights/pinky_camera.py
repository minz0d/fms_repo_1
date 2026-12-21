"""Read and decode the latest JPEG from Pinky’s SSH camera stream."""

from contextlib import contextmanager
import subprocess
from threading import Condition


CAMERA_FPS = 5
MAX_IMAGE_BYTES = 2 * 1024 * 1024


def jpeg_frames(stream):
    start_marker = b"\xff\xd8\xff"
    end_marker = b"\xff\xd9"
    buffer = bytearray()
    while chunk := stream.read1(65536):
        buffer.extend(chunk)
        while buffer:
            start = buffer.find(start_marker)
            if start < 0:
                del buffer[:-2]
                break
            del buffer[:start]
            end = buffer.find(end_marker, len(start_marker))
            if end < 0:
                if len(buffer) > MAX_IMAGE_BYTES:
                    raise ValueError("Camera JPEG exceeds the supported frame size")
                break
            end += len(end_marker)
            yield bytes(buffer[:end])
            del buffer[:end]


@contextmanager
def open_camera(host, width, height, *, fps=None):
    remote = (
        "exec rpicam-vid --nopreview --timeout 0 "
        f"--width {width} --height {height} --rotation 180 "
        f"--framerate {CAMERA_FPS if fps is None else fps} --codec mjpeg --flush --output -"
    )
    command = ["ssh", "-T", "-o", "ConnectTimeout=5", "-o", "ServerAliveInterval=5",
               "-o", "ServerAliveCountMax=2", "--", host, remote]
    with subprocess.Popen(command, stdout=subprocess.PIPE) as camera:
        try:
            yield camera, jpeg_frames(camera.stdout)
        finally:
            stop_process(camera)

def stop_process(process):
    if process.poll() is None:
        process.terminate()
        try:
            process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


def decode(jpeg):
    import cv2
    import numpy as np

    return cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)

class LiveFrames:
    """Keep just the newest camera frame, even when CPU inference falls behind."""

    def __init__(self):
        self.changed = Condition()
        self.latest = None
        self.error = None
        self.closed = False

    def fail(self, message):
        with self.changed:
            if self.error is None and not self.closed:
                self.error = message
            self.changed.notify_all()

    def read_camera(self, camera, frames):
        try:
            for jpeg in frames:
                with self.changed:
                    if self.closed:
                        return
                    self.latest = jpeg
                    self.changed.notify_all()
            self.fail(f"Pinky camera stream ended (SSH exit {camera.wait()}).")
        except (OSError, ValueError) as error:
            self.fail(str(error))

    def close(self):
        with self.changed:
            self.closed = True
            self.changed.notify_all()
