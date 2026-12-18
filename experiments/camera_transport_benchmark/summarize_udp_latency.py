"""Report estimated one-way UDP JPEG delivery latency from a camera test log."""

import argparse
from pathlib import Path
import re

from udp_latency import format_latency


SENT = re.compile(r"UDP 측정 송신 frame=([0-9a-f]{32}) bytes=(\d+)")
TIMING = re.compile(
    r"UDP 지연 frame=([0-9a-f]{32}) ms=(-?\d+(?:\.\d+)?) "
    r"clock_error_ms=(\d+(?:\.\d+)?) phase=(first|after_retry)"
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    args = parser.parse_args()
    sent = set()
    samples = {}
    try:
        with args.log.open(encoding="utf-8", errors="replace") as lines:
            for line in lines:
                if match := SENT.search(line):
                    sent.add(match.group(1))
                if match := TIMING.search(line):
                    frame_id, elapsed, uncertainty, phase = match.groups()
                    samples.setdefault(frame_id, (float(elapsed), float(uncertainty), phase))
    except OSError as error:
        parser.error(str(error))

    if not sent:
        parser.exit(1, "측정 로그가 없습니다. --measure-udp 옵션으로 실행하세요.\n")
    measured = {frame_id: value for frame_id, value in samples.items() if frame_id in sent}
    print(f"UDP 전송 {len(sent)}장 / 지연 측정 {len(measured)}장 / 측정 응답 미확인 {len(sent - measured.keys())}장")
    if not measured:
        return 1
    print("전체 " + format_latency([elapsed for elapsed, _, _ in measured.values()]))
    for phase, label in (("first", "재전송 시작 전 조립"), ("after_retry", "재전송 시작 후 조립")):
        values = [elapsed for elapsed, _, result in measured.values() if result == phase]
        if values:
            print(f"{label} {len(values)}장 · {format_latency(values)}")
    print(f"시계 보정 기준 오차 추정 최대 ±{max(sample[1] for sample in measured.values()):.3f} ms")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
