"""Encode and validate the Vision result JSON shared with the driving notebook."""

import json
from time import time_ns

from common.protocol import validate_robot_id

SCHEMA = "amo.vision-results.v1"
RESULT_PATH = "/vision/results"
SPEED_SIGN_PATH = "/vision/speed-signs"
DRIVE_STATE_PATH = "/vision/drive-state"
SIGN_HEIGHT_HEADER = "X-Sign-Height-Px"
RESULT_FIELDS = {1: "lane", 2: "traffic_lights", 3: "speed_signs"}
TRAFFIC_SERVICES = {2: "traffic-rules", 3: "vehicle-perception"}
MAX_RESULT_BYTES = 72 * 1024


def validate_sign_fields(result: dict) -> None:
    if (
        type(result.get("detected")) is not bool
        or (
            result["detected"]
            and (type(result["limit_kmh"]) is not int or result["limit_kmh"] not in (30, 50))
        )
        or (not result["detected"] and result["limit_kmh"] is not None)
    ):
        raise ValueError("Invalid speed sign result")


def decode_speed_sign_result(payload: bytes) -> dict:
    result = json.loads(payload)
    if not isinstance(result, dict) or result.keys() != {"detected", "limit_kmh"}:
        raise ValueError("Invalid speed sign result fields")
    validate_sign_fields(result)
    return result


def validate_floor(floor) -> None:
    if (
        not isinstance(floor, dict)
        or floor.keys() != {"entry", "exit"}
        or any(state not in ("red", "clear", "uncertain") for state in floor.values())
    ):
        raise ValueError("Invalid floor state")


def decode_drive_state(payload: bytes) -> dict:
    result = json.loads(payload)
    if not isinstance(result, dict) or result.keys() != {"detected", "limit_kmh", "floor"}:
        raise ValueError("Invalid drive state fields")
    validate_sign_fields(result)
    validate_floor(result["floor"])
    return result


def encode_result(
    frame_id: bytes,
    robot_id: str,
    sequence: int,
    report: dict,
    *,
    sent_at_ns: int | None = None,
) -> bytes:
    received = report["results"]
    results = {}
    errors = {}
    for vision_id, key in RESULT_FIELDS.items():
        source = 2 if report.get("grouped_vision") and key == "speed_signs" else vision_id
        item = received.get(str(source), {})
        if item.get("ok"):
            results[key] = item[key]
        else:
            errors[key] = item.get("error", "missing_vision_result")
    body = {
        "schema": SCHEMA,
        "frame_id": frame_id.hex(),
        "robot_id": validate_robot_id(robot_id),
        "captured_at_ns": sequence,
        "sent_at_ns": time_ns() if sent_at_ns is None else sent_at_ns,
        "ok": not errors,
        "results": results,
        "errors": errors,
    }
    if report.get("grouped_vision"):
        third = received.get("3", {})
        body["vehicle"] = third["vehicle"] if third.get("ok") else {
            "status": third.get("error", "missing_vision_result"),
            "detections": None, "distance_m": None,
        }
    payload = json.dumps(body, separators=(",", ":"), allow_nan=False).encode()
    if len(payload) > MAX_RESULT_BYTES:
        raise ValueError("Driving Vision result exceeds the HTTP body limit")
    return payload


def decode_result(payload: bytes) -> dict:
    if not 0 < len(payload) <= MAX_RESULT_BYTES:
        raise ValueError("Invalid driving Vision body length")
    result = json.loads(payload)
    if (
        not isinstance(result, dict)
        or result.get("schema") != SCHEMA
        or not isinstance(result.get("frame_id"), str)
        or not isinstance(result.get("robot_id"), str)
        or type(result.get("captured_at_ns")) is not int
        or type(result.get("sent_at_ns")) is not int
        or not isinstance(result.get("ok"), bool)
        or not isinstance(result.get("results"), dict)
        or not isinstance(result.get("errors"), dict)
    ):
        raise ValueError("Invalid driving Vision result")
    validate_robot_id(result["robot_id"])
    frame_id = bytes.fromhex(result["frame_id"])
    if (
        len(frame_id) != 16
        or frame_id.hex() != result["frame_id"]
        or not 0 < result["captured_at_ns"] == int.from_bytes(frame_id[8:], "big")
        or result["sent_at_ns"] <= 0
    ):
        raise ValueError("Invalid driving Vision frame ID or time")
    results = result["results"]
    errors = result["errors"]
    if (
        set(results) & set(errors)
        or set(results) | set(errors) != set(RESULT_FIELDS.values())
        or result["ok"] != (not errors)
        or any(not isinstance(reason, str) for reason in errors.values())
        or any(
            not isinstance(value, dict if key == "lane" else list)
            for key, value in results.items()
        )
    ):
        raise ValueError("Invalid driving Vision result fields")
    return result
