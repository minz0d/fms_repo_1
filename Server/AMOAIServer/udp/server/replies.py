"""UDP replies to the camera sender."""

import json
import logging

from common.protocol import (
    MAX_DATAGRAM_BYTES,
    MAX_VISION_REPLY_BYTES,
    split_image,
)


def send_reply(sock, address, packet):
    try:
        sock.sendto(packet, address)
    except OSError:
        logging.warning("Could not send a UDP test reply")


def vision_receipt(result):
    return {key: value for key, value in result.items() if key not in ("lane", "robot_id")}


def reply(sock, address, response, *, lane_results=False):
    if lane_results:
        packet = json.dumps(response, separators=(",", ":")).encode()
        if len(packet) <= MAX_DATAGRAM_BYTES:
            send_reply(sock, address, packet)
            return
        if len(packet) <= MAX_VISION_REPLY_BYTES:
            frame_id = bytes.fromhex(response["frame_id"])
            for datagram in split_image(frame_id, 1, packet):
                send_reply(sock, address, datagram)
            return
        logging.warning("Vision reply too large for Pinky frame=%s", response["frame_id"])

    if "results" in response:
        response = {**response, "results": {key: vision_receipt(value)
                                            for key, value in response["results"].items()}}
    else:
        response = vision_receipt(response)
    send_reply(sock, address, json.dumps(response).encode())
