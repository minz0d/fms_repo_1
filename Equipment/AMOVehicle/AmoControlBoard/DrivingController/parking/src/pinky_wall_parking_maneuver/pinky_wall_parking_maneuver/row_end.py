"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/row_end.py

칸 탐색의 줄 끝 판정 (빈 칸 없이 줄이 끝남)

역할: 탐색 중 차선 쪽 선이 끝났고 줄의 마지막 칸까지 확정용 지도에 다 들어온 뒤 더 가도 빈 칸이 없으면, 탐색을
      멈출 때라고 알려 준다 (그 전에는 max_dist 까지 감. 판 크기는 쓰지 않음). ROS 미사용.
방법: 1. 차선 쪽 선 = slot_fusion.frame (칸을 찾을 때와 같은 선, 같은 방향), 그 선의 진행 방향 끝 s1
      2. 선 끝: 끝 너머 tol_l (칸 길이 허용) 만큼 바닥을 지도가 봤고 (min_seen 이상) 선이 없음
         (LineMap.clear_ahead). 안 본 바닥 (카메라가 아직 못 봄, 지도 밖) 은 끝이 아님
      3. 마지막 칸 (s1 - 칸 길이 ~ s1) 이 지도에 넣는 바닥 (로봇 앞 far 까지) 안에 다 들어온 뒤 칸 반 길이를 더 감:
         로봇 위치 >= s1 - far + length / 2. 확정에 영상 confirm_k 장 (30 mm/s 에서 약 36 mm) 이 필요하므로
         그만큼 기다림
      far = 지도의 lp.far (카메라 모델로 줄인 값, 실물 camera_pinky1 0.456 m), length = 표준 칸 길이
      (FusionParams). size_free (표준 크기 없음) 면 length 대신 칸 길이 상한 len_max (가장 긴 칸도 다 보고 멈춤)
      Streak: 줄 끝이 영상 n 장 연속일 때만 넘김 (한 장만 선이 짧게 잡혀 멈추던 문제, 12-07 실물 AB_C_f_1)
      open_ends: 확정한 칸의 앞뒤 끝 중 이웃 칸이 없는 쪽 (줄의 첫·마지막 칸). 같은 차선 쪽 선이 그 끝 나눔 선에서
      (tol_l 안) 끝나고 그 너머 tol_l 을 지도가 봤고 선이 없으면 이웃 칸 없음 (줄 끝과 같은 판정). 못 봤으면 있다고 봄.
      end_states: 같은 판정의 세 상태 (open / near / unseen = 끝 너머를 덜 봄). 주차 계획은 unseen 끝 상자
      때문에 실패하면 그 끝 상자 없이 한 번 더 계획 (실제 이웃 물체는 라이다 격자가 막음, 12-10 none_A_r_2)
      주차 계획은 없는 쪽에 이웃 칸 상자 (keep_lines) 를 두지 않음 (빈 바닥을 막아 칸 A 경로 계산이 실패하던 문제,
      12-09 시뮬 lot_par 칸 A 와 실물 none_f_A_lp_1)
실행: 라이브러리 (slot_search_node 에서 호출, test_row_end)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 칸 방향

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lane_frame import frame  # 차선 쪽 선


def row_end(lines, robot, fp, lmap):
    """Return a log text if the lane-side line ended and the last slot was fully mapped
    and passed, else None.
    """
    fr = frame(lines, robot, fp)
    if fr is None:
        return None
    e, n, t0, (_, s1) = fr
    end = e * s1 + n * t0  # 선 끝 (지도)
    if not lmap.clear_ahead(end, e, fp.tol_l):  # 끝 너머를 아직 못 봄 / 선이 이어짐
        return None
    half = (
        fp.len_max if fp.size_free else fp.length
    ) / 2  # size_free = 가장 긴 칸 기준
    s_robot, reach = float(e @ np.asarray(robot[:2])), s1 - lmap.lp.far + half
    if s_robot < reach:
        return None
    return (
        f'row end: lane line ends at ({end[0]:.3f}, {end[1]:.3f}), no free slot '
        f'(robot {s_robot:.3f} >= {reach:.3f} m along the line)'
    )


class Streak:
    """Pass a value on only after it was given (not None) in n updates in a row."""

    def __init__(self, n):
        self.n, self.count = max(1, int(n)), 0  # 필요 장 수, 연속 수

    def update(self, value):
        """Return value if it is the n-th non-None value in a row, else None."""
        self.count = self.count + 1 if value else 0
        return value if self.count >= self.n else None


def end_states(lines, robot, fp, lmap, slot, length):
    """Return {end: state} for the slot ends (-1 rear, +1 front along the slot yaw):
    'open' (the lane-side line ends at that divider and the floor past it is clear =
    no neighbor slot), 'near' (neighbor slot: the line goes on or a line is seen past
    it) or 'unseen' (the floor past the line end was not seen enough).

    slot: (cx, cy, yaw) in the frame of lines, length: slot length (m).
    """
    fr = frame(lines, robot, fp)
    if fr is None:
        return {-1: 'unseen', 1: 'unseen'}
    e, n, t0, (s0, s1) = fr
    u = np.array([math.cos(slot[2]), math.sin(slot[2])])  # 칸 길이 방향
    sc = float(e @ np.asarray(slot[:2]))  # 칸 중심 (선 방향 위치)
    out = {}
    for k in (-1, 1):
        g = math.copysign(1.0, k * float(u @ e))  # 이 끝이 선 방향 앞 (+1) / 뒤 (-1)
        s_end = s1 if g > 0 else s0  # 그쪽 선 끝
        past = g * (s_end - (sc + g * length / 2))  # 선 끝이 나눔 선을 넘은 길이
        look = lmap.look_ahead(e * s_end + n * t0, g * e, fp.tol_l)
        near = past >= fp.tol_l or look == 'line'  # 선이 이어짐 / 너머에 선
        out[k] = 'near' if near else ('open' if look == 'clear' else 'unseen')
    return out


def open_ends(lines, robot, fp, lmap, slot, length):
    """Return the slot ends (-1 / +1) with no neighbor slot (end_states 'open')."""
    states = end_states(lines, robot, fp, lmap, slot, length)
    return tuple(k for k, s in states.items() if s == 'open')
