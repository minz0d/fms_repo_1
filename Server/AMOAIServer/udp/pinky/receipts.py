"""Pinky-side Vision receipts."""

import json
from select import select

from common.protocol import MAGIC, MAX_VISION_REPLY_BYTES, SERVICES, parse_datagram


def assemble_reply(packet, pending):
    if not packet.startswith(MAGIC):
        return packet
    chunk = parse_datagram(packet)
    frame = pending.get(chunk.frame_id.hex())
    if (
        frame is None
        or chunk.vision_id != 1
        or chunk.total_bytes > MAX_VISION_REPLY_BYTES
    ):
        return None
    if frame.reply_bytes not in (0, chunk.total_bytes):
        return None
    frame.reply_bytes = chunk.total_bytes
    if frame.reply_parts.setdefault(chunk.index, chunk.payload) != chunk.payload:
        return None
    if len(frame.reply_parts) == chunk.count:
        return b"".join(frame.reply_parts[index] for index in range(chunk.count))
    return None


def report_replies(sock, pending, measurement, lane_robot=None):
    while select([sock], [], [], 0)[0]:
        packet = sock.recv(4096)
        if measurement is not None and measurement.handle_reply(packet):
            continue
        try:
            packet = assemble_reply(packet, pending)
            if packet is None:
                continue
            reply = json.loads(packet)
            frame_id = reply["frame_id"]
        except (KeyError, TypeError, ValueError):
            continue
        expected = pending.pop(frame_id, None)
        if expected is None:
            continue
        if error := reply.get("error"):
            label = (
                "UDP 재조립 실패" if error == "incomplete_image" else "Vision 응답 실패"
            )
            print(f"{label} frame={frame_id} {error}", flush=True)
            continue
        results = reply.get("results", {})
        statuses = []
        for vision_id, service in SERVICES.items():
            result = results.get(str(vision_id), {})
            verified = (
                result.get("ok") is True
                and result.get("frame_id") == frame_id
                and result.get("bytes_received") == len(expected.image)
                and result.get("sha256") == expected.checksum
            )
            if (
                vision_id == 1
                and verified
                and lane_robot is not None
                and result.get("robot_id") == lane_robot
            ):
                lane = result.get("lane")
                if isinstance(lane, dict):
                    output = {
                        "robot_id": lane_robot,
                        "frame_id": frame_id,
                        "lane": lane,
                    }
                    print(
                        f"Pinky 차선 결과 {json.dumps(output, ensure_ascii=False)}",
                        flush=True,
                    )
            statuses.append(f"{vision_id}({service})={'OK' if verified else 'FAIL'}")
        print(f"HTTP 수신 확인 frame={frame_id} {' '.join(statuses)}", flush=True)
