"""Camera topic names, image metadata, and Vision service IDs."""

from hashlib import sha256
import re


SERVICES = {1: "driving-perception", 2: "traffic-rules", 3: "direction-recognition"}
ALL_VISIONS = 0
MAX_IMAGE_BYTES = 2 * 1024 * 1024


def image_type(image):
    if image.startswith(b"\xff\xd8\xff"):
        return "image/jpeg"
    if image.startswith(b"\x89PNG\r\n\x1a\n"):
        return "image/png"
    raise ValueError("expected a JPEG or PNG image")


def digest(image):
    return sha256(image).hexdigest()


def validate_robot_id(robot_id):
    if not re.fullmatch(r"[A-Za-z0-9_-]{1,32}", robot_id):
        raise ValueError("robot ID must contain 1–32 letters, digits, hyphens or underscores")
    return robot_id


def ros_vehicle_namespace(robot_id):
    validate_robot_id(robot_id)
    if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", robot_id):
        raise ValueError("ROS camera robot ID must start with a letter or underscore and contain only letters, digits, and underscores")
    return f"/amo/{robot_id}"


def ros_camera_topic(robot_id):
    return f"{ros_vehicle_namespace(robot_id)}/camera/compressed"


def ros_lane_topic(robot_id):
    return f"{ros_vehicle_namespace(robot_id)}/perception/lane"
