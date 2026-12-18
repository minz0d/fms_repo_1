"""Count live Vision delivery results by frame ID in a terminal log."""

import argparse
from collections import Counter
from pathlib import Path
import re


EVENT = re.compile(
    r"(UDP Vision 전송|Vision 전송|UDP 재전송|HTTP 수신 확인|UDP 재조립 실패|Vision 응답 실패|Vision 응답 시간 초과)"
    r"\s+frame=([0-9a-f]{32})(?:\s+([^\r\n]*))?"
)
VISION_STATUS = re.compile(r"([123])\([^)]+\)=(OK|FAIL)\b")
ERROR_LABELS = {
    "incomplete_image": "UDP 조각 누락",
    "interface_busy": "AI Interface 처리 한도 초과",
    "vision_request_failed": "Vision HTTP 요청 실패",
    "reply_timeout": "응답 시간 초과",
    "vision_checks_failed": "Vision 수신 확인 실패",
}


def read_results(lines):
    sent = set()
    retried = set()
    outcomes = {}
    for line in lines:
        match = EVENT.search(line)
        if match is None:
            continue
        event, frame_id, detail = match.groups()
        detail = detail or ""
        if event in ("UDP Vision 전송", "Vision 전송"):
            sent.add(frame_id)
        elif event == "UDP 재전송":
            retried.add(frame_id)
        elif event == "HTTP 수신 확인":
            statuses = dict(VISION_STATUS.findall(detail))
            if statuses.keys() == {"1", "2", "3"}:
                outcomes[frame_id] = "ok" if set(statuses.values()) == {"OK"} else "vision_checks_failed"
        elif event == "Vision 응답 시간 초과":
            outcomes[frame_id] = "reply_timeout"
        else:
            outcomes[frame_id] = detail.strip() or "unknown_error"
    return sent, outcomes, retried


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    args = parser.parse_args()
    try:
        with args.log.open(encoding="utf-8", errors="replace") as lines:
            sent, outcomes, retried = read_results(lines)
    except OSError as error:
        parser.error(str(error))

    observed = sent | outcomes.keys()
    if not observed:
        parser.exit(1, "Vision 프레임 로그를 찾지 못했습니다.\n")

    successes = sum(outcome == "ok" for outcome in outcomes.values())
    failures = {frame_id: outcome for frame_id, outcome in outcomes.items() if outcome != "ok"}
    missing_start = outcomes.keys() - sent
    print(f"로그에서 확인된 Vision 대상 프레임: {len(observed)}장")
    print(f"세 Vision 모두 성공: {successes}장")
    print(f"실패: {len(failures)}장")
    print(f"응답 미확인: {len(observed) - len(outcomes)}장")
    if missing_start:
        print(f"전송 줄 없이 결과만 있는 프레임: {len(missing_start)}장")
    if outcomes:
        print(f"결과가 확인된 프레임의 성공률: {successes / len(outcomes):.1%}")
    if retried:
        recovered = sum(outcomes.get(frame_id) == "ok" for frame_id in retried)
        print(f"재전송한 사진: {len(retried)}장, 재전송 후 세 Vision 모두 성공: {recovered}장")
    if failures:
        for outcome, count in Counter(failures.values()).most_common():
            print(f"  {ERROR_LABELS.get(outcome, outcome)}: {count}장")
        for frame_id, outcome in failures.items():
            print(f"  frame={frame_id} {outcome}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
