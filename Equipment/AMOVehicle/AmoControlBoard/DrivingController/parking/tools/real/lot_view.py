"""tools/real/lot_view.py - 주차장 주행 영상 (lot_video.py) 의 그림·글자 조각

역할: 가로로 누운 주차장 보기 (LotView: 지도 x = 화면 오른쪽, y = 위), 지도의 흰 선 (lot_lines: 장면 파일의
      lines), 오른쪽 아래 글자 (state_lines: 시각, 차량 상태, 최근 기록, 속도 명령, 범례).
      (lot_video.py 에서 나눔, 파일 200 줄 규칙)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도
import os  # 경로

# --- 외부 라이브러리 ---------------------------------------------------------------
import yaml  # 장면 파일
from bag_draw import MAP, View  # 왼쪽 판 크기, 보기

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SCENE = os.path.join(REPO, 'src/pinky_wall_parking_sim/config/scene_lot_v28.yaml')
# lot_drive 상태 -> (한글 이름, 지금 하는 일)
STATE_KO = {
    'IDLE': ('대기', '출발 신호를 기다림'),
    'ENTER': ('위 차로 주행', '입구 화살표를 따라가며 양옆 줄을 엿봄'),
    'UTURN': ('U 턴', '바닥 화살표를 보고 아래 차로로 돎'),
    'TO_EXIT': ('아래 차로 주행', '출구 쪽으로 가며 양옆 줄을 엿봄'),
    'PERP_SEARCH': ('직각 칸 탐색', '줄을 따라가며 카메라·라이다로 빈 칸을 찾음'),
    'PAR_SEARCH': ('평행 칸 탐색', '줄을 따라가며 카메라·라이다로 빈 칸을 찾음'),
    'PERP_PARK': ('직각 주차', '찾은 칸으로 전면 주차'),
    'PAR_PARK': ('평행 주차', '찾은 칸으로 평행 주차'),
    'PARKED': ('주차 완료', '칸 안에 멈춤'),
    'EXITED': ('출구 도착', '빈 칸이 없어 출구 화살표에서 멈춤'),
    'FAIL': ('실패 정지', '더 갈 수 없어 멈춤'),
}
# 기록 이름 -> 한글 (없는 이름은 그대로 보임)
EVENT_KO = {
    'free_start': '출발',
    'free_arrow': '화살표 확정',
    'free_map': '지도 길로 바꿈',
    'free_leg': '화살표 선 따라감',
    'peek_start': '엿보기 시작',
    'peek': '옆으로 옮겨 엿봄',
    'peek_dwell': '붙은 채 더 봄',
    'peek_back': '차로 가운데로 복귀',
    'peek_skip': '엿볼 길이 없음',
    'free_row': '줄 확정',
    'park_row': '줄 탐색 결정',
    'park_skip': '다 찬 줄 건너뜀',
    'look_skip': '다 찬 줄 다시 안 봄',
    'park_back': '후진',
    'park_join': '탐색 선으로 옮김',
    'park_row_end': '줄 끝 (빈 칸 없음)',
    'search_start': '탐색 시작',
    'slot_found': '빈 칸 찾음',
    'parked': '주차 끝',
    'exited': '출구 도착',
    'fail': '실패',
}
NAMES = {'left': '왼쪽', 'right': '오른쪽', 'perp': '직각 줄', 'par': '평행 줄'}
X, Y = (
    (-0.1, 2.3),
    (-0.05, 1.55),
)  # 보이는 지도 범위 (m): 판 1.8 x 1.5 + 입구 밖 출발 자리


class LotView(View):
    """Map (m) -> pixel in the left square, lying flat: +x right, +y up."""

    def __init__(self):
        super().__init__(X, Y, margin=0.0)

    def px(self, x, y):
        return int(round(MAP / 2 + (x - self.cx) * self.k)), int(
            round(MAP / 2 - (y - self.cy) * self.k)
        )


def lot_lines():
    """Return the white floor lines of the lot [((x0, y0), (x1, y1))] in map m."""
    with open(SCENE, encoding='utf-8') as f:
        scene = yaml.safe_load(f)
    return [(tuple(ln['p0']), tuple(ln['p1'])) for ln in scene['lines']]


def state_lines(tx, dt, speed, rec, age, cmd):
    """Add the right-side lines: time, car state, latest record, command, legend."""
    x0, y0, dim = MAP + 15, 448, (170, 170, 170)
    name, what = STATE_KO.get(rec['state'], (rec['state'], ''))
    tx.add(f'시각 {dt:6.1f} s   (x{speed:g})', (x0, y0))
    tx.add(f'차량 상태: {name}', (x0, y0 + 46), 26)
    tx.add(what, (x0 + 20, y0 + 76), 18, dim)
    ev = EVENT_KO.get(rec['event'], rec['event'])
    more = ' '.join(NAMES[rec[k]] for k in ('side', 'kind') if rec.get(k) in NAMES)
    tx.add(f'최근 기록: {ev}  {more}   {age:.1f} s 전', (x0, y0 + 122), 22)
    reason = str(rec.get('reason') or rec.get('rule') or '')
    tx.add(reason[:60], (x0 + 20, y0 + 150), 16, dim)
    if cmd is not None:
        tx.add(
            f'속도 명령  앞뒤 {cmd[0] * 1000:+4.0f} mm/s   회전 '
            f'{math.degrees(cmd[1]):+5.1f} deg/s',
            (x0, y0 + 200),
            20,
        )
    tx.add(
        '흰 선 주차선·화살표 (지도)   빨강 라이다   파랑 지나온 자취   흰 사각형 차량   노랑 찾은 빈 칸',
        (10, 708),
        16,
        dim,
    )
