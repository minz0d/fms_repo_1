"""Capture MJPEG frames and identify the Pinky camera."""

import subprocess
from contextlib import contextmanager
from pathlib import Path

from common.protocol import MAX_IMAGE_BYTES, validate_robot_id

CAMERA_FPS = 5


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
                    raise ValueError("Camera JPEG exceeds the UDP image size limit")
                break
            end += len(end_marker)
            yield bytes(buffer[:end])
            del buffer[:end]


@contextmanager
def open_camera(fps: int = CAMERA_FPS):
    camera = subprocess.Popen(
        [
            "rpicam-vid",
            "--nopreview",
            "--timeout",
            "0",
            "--width",
            "640",
            "--height",
            "480",
            "--rotation",
            "180",
            "--framerate",
            str(fps),
            "--codec",
            "mjpeg",
            "--flush",
            "--output",
            "-",
        ],
        stdout=subprocess.PIPE,
    )
    try:
        yield camera
    finally:
        camera.stdout.close()
        if camera.poll() is None:
            camera.terminate()
            try:
                camera.wait(timeout=3)
            except subprocess.TimeoutExpired:
                camera.kill()
                camera.wait()


def camera_id(explicit_id):
    if explicit_id is not None:
        return validate_robot_id(explicit_id)
    try:
        for line in Path("/etc/hostapd/hostapd.conf").read_text().splitlines():
            if line.startswith("ssid=pinky_"):
                return validate_robot_id(line.removeprefix("ssid="))
    except OSError:
        pass
    raise ValueError("Set --robot-id to this Pinky's unique ID")
