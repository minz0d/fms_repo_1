"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lot_rows.py

주차장 줄 선택 룰 (어느 줄을 볼지) 계산

역할: 실행 인자 rows (예 N,PAR,P = 볼 줄과 순서) 를 주행 길 순서의 차로 묶음으로 나누고 (plan_rows),
      출발 자리에서 라이다로 직각 칸이 비었는지 미리 본 결과 (lot_look.RowLook) 로 LotDrive 가 차로마다
      줄을 고름:
      그 차로의 줄을 적힌 순서로 보되, 마지막 줄이 아니면 출발 때 라이다가 빈 칸을 본 줄만 고르고
      (가까운 줄 먼저), 마지막 줄은 그대로 고름 (그 줄 탐색이 판단). ROS 미사용.
- 차로: 0 = 입구 차로 (평행 줄, 탐색 길이 지도 출발에서 시작하는 직각 줄), 1 = U 턴 뒤 차로
- 한 방향 길이라 되돌아가지 못함 -> 순서가 길과 안 맞으면 시작 때 오류 (조용히 건너뛰지 않음)
- 빈 칸 판정 (RowLook) = lot_look
실행: 라이브러리 (lot_base, lot_guard, test_lot_rows)
"""

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lot_perp import search_line  # 직각 탐색 길


def lane_of(lot, name):
    """Return the lane index of row name: 0 = entry lane, 1 = after the U-turn."""
    if name in lot.rows:  # 평행 줄 = 입구에서 차선 바꿈으로 감
        return 0
    if name not in lot.perp:
        known = sorted(lot.rows) + sorted(lot.perp)
        raise ValueError(f'rows: unknown row {name!r} (map rows: {known})')
    start = search_line(lot, lot.perp[name], 0.0)[0]
    return 0 if np.allclose(start[:2], lot.start[:2]) else 1


def plan_rows(lot, names, moving=True):
    """Return [entry lane rows, U-turn lane rows] of names in the given order, or raise
    ValueError when the order cannot be driven (one-way route, no going back).
    moving: the lane look while driving (lot_center) also picks U-turn lane rows.
    """
    names = [n for n in names if n]
    if len(set(names)) != len(names):
        raise ValueError(f'rows: a row is listed twice: {names}')
    lanes = [lane_of(lot, n) for n in names]
    if lanes != sorted(lanes):
        raise ValueError(f'rows: entry lane rows must come first: {names}')
    plan = [[n for n, k in zip(names, lanes, strict=True) if k == i] for i in (0, 1)]
    for i, group in enumerate(plan):
        for n in group[:-1]:  # 마지막이 아닌 줄 = 출발 때 라이다로 미리 봐야 함
            if (i and not moving) or n not in lot.perp:
                raise ValueError(
                    f'rows: {n} before {group[-1]} on one lane needs the start look '
                    '(only perpendicular rows on the entry lane)'
                )
    return plan


def pick_row(names, look):
    """Return the decision record of one lane (names in the listed order): choice =
    the first row whose slots the start look saw free (look: row name -> free slot
    names, None = no look), else the last row (its own search decides).
    """
    seen = {n: list(look(n)) if look else [] for n in names[:-1]}
    return {
        'name': 'row',
        'options': list(names),
        'choice': next((n for n in names[:-1] if seen[n]), names[-1]),
        'rule': 'first listed row with a free slot in the start look, else last',
        'look': seen,
    }


def onto_search(lot, name, offset, line):
    """Return the U-turn arrow line (2, 2) moved sideways onto the 3b search line of
    perpendicular row name: the last U-turn leg then ends on the search line, as far
    before the first slot as a start on that lane (a later side step would pass it).
    """
    end = search_line(lot, lot.perp[name], offset)[1]
    n = np.array([-np.sin(end[2]), np.cos(end[2])])  # 탐색 선 법선
    return line + n * float(n @ (np.array(end[:2]) - line[0]))
