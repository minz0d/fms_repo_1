"""Korean screen text for the codes the server sends.

Unknown codes are shown as they are, so a new server value is never hidden.
"""

from __future__ import annotations

STATES = {
    'CHARGING': '충전',
    'IDLE': '대기',
    'TO_PICKUP': '승차지 이동',
    'WAIT_BOARDING': '탑승 대기',
    'TO_DEST': '목적지 이동',
    'STOPPED_WAIT': '하차 대기',
    'TO_DEPOT': '차고 복귀',
    'OFF_DUTY': '운행 종료',
    'RETURN_WAIT': '반납 대기',
    'PARKING': '주차 중',
    'PARK_WAIT': '주차 대기',
    'TO_CARGO_DEPOT': '화물차고 이동',
    'COUPLE_WAIT': '체결 대기',
    'DECOUPLE_WAIT': '해지 대기',
    'UNKNOWN': '미확인',
}
CONNECTIONS = {'CONNECTED': '연결', 'DISCONNECTED': '끊김', 'UNKNOWN': '미등록'}
STOP_REASONS = {
    'NONE': '이유 없음',
    'OBSTACLE': '장애물',
    'COMM_LOSS': '통신 끊김',
    'OPERATOR': '운영자 정지',
    'INTERSECTION_WAIT': '교차로 대기',
    'ROUTE_BLOCKED': '경로 막힘',
}
UNAVAILABLE = {
    'DISPATCH_DISABLED': '배차 꺼짐',
    'NOT_CONNECTED': '연결 끊김',
    'PAUSED': '정지·승인 대기',
    'BATTERY_UNKNOWN': '배터리 미확인',
    'BATTERY_LOW': '배터리 부족',
    'NOT_REGISTERED': '미등록',
}
REQUESTS = {
    'RECEIVED': '접수',
    'ON_HOLD': '보류',
    'WAITING_DISPATCH': '배차 대기',
    'ASSIGNED': '배차됨',
    'IN_PROGRESS': '운행 중',
    'COMPLETED': '완료',
    'CANCELLED': '취소',
}
COMMAND_STATUS = {
    'ISSUED': '보냄 · 응답 대기',
    'ACCEPTED': '수락',
    'COMPLETED': '완료',
    'REJECTED': '거절',
    'FAILED': '실패',
    'EXPIRED': '만료',
}
COMMANDS = {
    'MOVE_TO': '이동',
    'APPLY_ROUTE': '경로 변경',
    'STOP': '정지',
    'RESUME': '재개',
    'ENTER_WAIT': '대기 전환',
    'CANCEL': '취소',
}
EVENTS = {
    'CONNECTED': '연결',
    'LINK_LOST': '연결 끊김',
    'NEEDS_OPERATOR': '승인 필요',
    'RESTART_APPROVED': '재출발 승인',
    'OPERATOR_COMMAND': '운영자 명령',
    'REQUEST_RECEIVED': '호출 접수',
    'REQUEST_CANCELLED': '호출 취소',
    'DISPATCH_ASSIGNED': '배차',
    'DISPATCH_RESERVED': '곧 비는 차 대기',
    'DISPATCH_ENDED': '배차 종료',
    'ROUTE_PLANNED': '경로 계획',
    'ROUTE_CHANGED': '경로 변경',
    'INTERSECTION_HOLD': '교차로·합류 대기',
    'INTERSECTION_GRANT': '교차로·합류 진입',
    'PASSENGER_BOARDING': '탑승 확인',
    'PASSENGER_ALIGHTING': '하차 확인',
    'STATE_CHANGED': '상태 변경',
    'STATE_MISMATCH': '상태 불일치',
    'STATE_ADOPTED': '상태 맞춤',
    'COMMAND_RESULT': '명령 응답',
    'DEPARTED': '출발',
    'ARRIVED': '도착',
    'STOPPED': '정지',
    'RESUMED': '재개',
    'ROUTE_APPLIED': '경로 적용',
    'EMERGENCY_STOP': '비상 정지',
    'VEHICLE_STUCK': '움직이지 않음',
    'VEHICLE_UNSTUCK': '다시 움직임',
}
# Words in an event's detail (`key=value`, see Main Control snapshot.event_detail).
# Why a vehicle waits at a junction or merge (reservation rule).
HOLD_REASONS = {
    'BUSY': '구역 사용 중',
    'EXIT': '나갈 자리 없음',
    'YIELD': '승객 탑승 차 먼저',
}
DETAIL_WORDS = {
    'to': '목적지',
    'lanes': '차로',
    'eta': '예상(초)',
    'avoid': '회피',
    'blocked': '막힘',
    'rev': '경로 판',
    'zone': '구역',
    'after': '먼저 지나는 차',
    'why': '대기 이유',
    'for': '경과(초)',
    'lane': '차로',
    'near': '가까운 차',
    'gap': '거리(m)',
    'request': '호출',
    'command': '명령',
    'result': '응답',
    'from': '이전',
    'state': '상태',
    'place': '장소',
    'stop': '이유',
    'refused': '반영 안 함',
}
ZONES = {
    'junction': 'T자 교차로',
    'merge-YL-W': '서쪽 합류',
    'merge-YL-N': '북쪽 합류',
    'merge-YL-E': '동쪽 합류',
}
ACTIONS = {
    'stop': '정지',
    'resume': '재개',
    'restart-approval': '재출발 승인',
    'recall': '회수',
    'dispatch-enabled': '배차 설정',
}
# Refusals (409) and other answers to a command or sign-in.
DETAILS = {
    'VEHICLE_NOT_CONNECTED': '차량 연결이 끊겨 있습니다. 다시 연결된 뒤에 하세요.',
    'NOTHING_TO_APPROVE': '승인을 기다리는 차량이 아닙니다.',
    'RESTART_APPROVAL_REQUIRED': '정지가 아니라 승인 대기입니다. 재출발 승인을 하세요.',
    'NOT_STOPPED': '멈춰 있는 차량이 아닙니다.',
    'PASSENGER_ON_BOARD': '승객이 타고 있어 회수할 수 없습니다.',
    'VEHICLE_LINK_NOT_READY': '서버에 차량 연결이 없습니다(시뮬레이션 또는 ROS 2 필요).',
    'NOT_FOUND': '없는 차량입니다.',
    'UNAUTHORIZED': '이메일 또는 비밀번호가 맞지 않습니다.',
    'DATABASE_UNAVAILABLE': '서버가 DB에 연결하지 못했습니다.',
    'NO_ANSWER': '서버가 응답하지 않습니다. 주소와 서버 실행을 확인하세요.',
}


# Place key -> name on the map (S8 -> 학교), set from the map when the window opens.
PLACES: dict[str, str] = {}


def set_places(names: dict[str, str]) -> None:
    PLACES.clear()
    PLACES.update(names)


def place(key: str) -> str:
    """`S8` -> `학교(S8)`: the name people know, the key the map shows."""
    name = PLACES.get(key)
    return f'{name}({key})' if name else key


def state(code: str) -> str:
    return STATES.get(code, code)


def unavailable(code: str | None) -> str:
    if code is None:
        return ''
    if code.startswith('STATE_'):
        return state(code.removeprefix('STATE_'))
    return UNAVAILABLE.get(code, code)


def detail(code: str) -> str:
    return DETAILS.get(code, code)


def command_status(status: str, outcome: str | None) -> str:
    text = COMMAND_STATUS.get(status, status)
    return f'{text} ({outcome})' if outcome else text


def age(seconds: float | None) -> str:
    if seconds is None:
        return '보고 없음'
    if seconds < 120:
        return f'{seconds:.0f}초 전'
    if seconds < 7200:
        return f'{seconds / 60:.0f}분 전'
    return '오래전'


def command(code: str) -> str:
    return COMMANDS.get(code, code)


def event(code: str) -> str:
    return EVENTS.get(code, code)


def _word_value(key: str, value: str) -> str:
    if key in ('state', 'from'):
        return state(value)
    if key == 'command':
        return command(value)
    if key == 'result':
        return COMMAND_STATUS.get(value, value)
    if key == 'stop':
        return STOP_REASONS.get(value, value)
    if key == 'zone':
        return ZONES.get(value, value)
    if key == 'why':
        return HOLD_REASONS.get(value, value)
    if key in ('to', 'place'):
        return place(value)
    return value


def event_detail(text: str) -> str:
    """`to=S2 lanes=9` -> `목적지 S2 · 차로 9`; other text is shown as it is."""
    words = [w.split('=', 1) for w in text.split()]
    if not words or any(len(w) != 2 for w in words):
        return text
    if 'from' in dict(words) and 'state' in dict(words):
        d = dict(words)
        rest = [(k, v) for k, v in words if k not in ('from', 'state')]
        head = f'{state(d["from"])} → {state(d["state"])}'
        tail = [f'{DETAIL_WORDS.get(k, k)} {_word_value(k, v)}' for k, v in rest]
        return ' · '.join([head, *tail])
    return ' · '.join(f'{DETAIL_WORDS.get(k, k)} {_word_value(k, v)}' for k, v in words)


TARGET_WORDS = {
    'PICKUP': '승차',
    'DEST': '목적지',
    'DEPOT': '차고',
    'WAIT_BOARDING': '탑승 대기',
    'STOPPED_WAIT': '하차 대기',
}


def command_target(text: str) -> str:
    """`PICKUP S7` -> `승차 S7`; a stop reason is named the way the map names it."""
    words = [
        place(w) if w in PLACES else STOP_REASONS.get(w, TARGET_WORDS.get(w, w))
        for w in text.split()
    ]
    return ' '.join(dict.fromkeys(words))  # `DEPOT DEPOT` -> `차고`
