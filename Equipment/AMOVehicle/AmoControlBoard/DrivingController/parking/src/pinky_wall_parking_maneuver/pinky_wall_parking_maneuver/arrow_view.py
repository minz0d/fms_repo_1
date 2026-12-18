"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/arrow_view.py

본 바닥 화살표가 앞으로 얼마나 더 보이는지 (화살표 노드 쪽, 카메라 파일로 계산)

역할: 화살표 확정은 k 장이 필요한데, 2 배 속도에서는 보이는 거리가 짧아 장 수가 모자람 (12-16
      arrowchk_free_x2_1: 둘째 꺾음 화살표 3.2 cm 창에 2 장, 출구 8.8 cm 창에 5 장). 그래서 화살표를 볼 때마다
      "로봇이 지금 방향으로 몇 m 더 가도 화살표 전체 (꼬리·머리) 가 보이는지" 를 함께 알림 -> lot_drive 가
      그 안에 k 장이 나오도록 속도를 줄임 (lot_free_slow).
방법: 보임 = 두 끝이 카메라 화면 + 위에서 본 격자 안 (perp_near.in_view, 탐색 노드와 같은 판단) 이고, 지금
      자리에서는 믿을 거리 (ArrowEye.far) 안. 앞으로 가면 두 끝이 가까워지기만 하므로 보이는 구간은 0 에서
      시작하는 한 토막 -> 반 나누기로 끝을 찾음 (허용 = 확정 허용 오차, 새 숫자 없음).
      side_reach: 믿을 거리 앞에서 화면 옆 끝 (엿보기 옆 폭, lot_free_peek)
실행: 라이브러리 (lot_arrow_node, lot_real_args, test_lot_free_slow)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.perp_near import in_view  # 화면·격자 안


def view_left(cam, lp, far, robot, points, tol):
    """Return how far (m) robot (x, y, yaw) can go straight ahead while all ground
    points (x, y, same frame) stay in view (0 = not in view now), to within tol.
    """
    c, s = math.cos(robot[2]), math.sin(robot[2])

    def seen(d):
        pose = (robot[0] + c * d, robot[1] + s * d, robot[2])
        return all(in_view(cam, lp, pose, p) for p in points)

    ahead = max((p[0] - robot[0]) * c + (p[1] - robot[1]) * s for p in points)
    if ahead > far or not seen(0.0):
        return 0.0
    lo, hi = 0.0, max(far, lp.far)  # hi 앞이면 두 끝 모두 로봇 뒤
    while hi - lo > tol:
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if seen(mid) else (lo, mid)
    return lo


def side_reach(cam, lp, far, tol):
    """Return how far (m) to the side a ground point far ahead is still in view (the
    peek moves the body edge up to it, lot_free_peek), to within tol.
    """
    lo, hi = 0.0, lp.side
    while hi - lo > tol:
        mid = (lo + hi) / 2
        lo, hi = (
            (mid, hi) if in_view(cam, lp, (0.0, 0.0, 0.0), (far, mid)) else (lo, mid)
        )
    return lo
