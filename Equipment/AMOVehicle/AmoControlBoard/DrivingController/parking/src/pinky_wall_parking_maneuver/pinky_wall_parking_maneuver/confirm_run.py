"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/confirm_run.py

칸 확정 계산과 줄 끝 미루기 (평행·직각 탐색 공용)

역할: 탐색 종류와 관계없이 같은 두 규칙을 한 곳에 둔다. ROS 미사용.
      1. confirm: 영상마다 고른 칸 후보를 최근 k 개 모아, 모두 평균에서 tol 안이면 확정 (밀려가는 창. 장마다
         흔들림을 평균으로 줄임)
      2. Hold: 줄 끝 신호 (평행 = 카메라가 본 차선 끝 row_end, 직각 = 주차장 주행이 알린 지도 길 끝) 가 와도
         그 영상에 확정용 후보가 쌓이는 중이면 최대 k 장 미룬다. 줄의 마지막 칸은 가장 늦게 보여, 확정 장 수를
         채우기 전에 줄 끝이 먼저 나던 문제 (12-13 실물 서브 공간 sub_pass_emptyC_1: 칸 C 가 한 장 모자람)
         - 후보가 없는 영상 (빈 칸 없는 줄, 후보가 끊김) = 미루지 않음: 줄 끝을 그대로 넘김
         - 확정 안 되는 후보가 계속 나와도 k 장까지만 (k = 확정 한 번에 드는 장 수, 새 숫자 아님)
      줄 끝 뒤 흐름 (U 턴 / 출구) 은 주차장 주행 lot_drive.after_row 한 곳 (여기서 다루지 않음)
실행: 라이브러리 (search_confirm, search_core, perp_search_core, test_confirm_run)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 거리


def confirm(hits, best, k, tol):
    """Return (hits, spread, done): hits with the candidate best added (the last k,
    objects with cx, cy), spread = the largest distance from their mean (m), done =
    k candidates all within tol of the mean.
    """
    hits = (hits + [best])[-k:]
    mx = sum(h.cx for h in hits) / len(hits)
    my = sum(h.cy for h in hits) / len(hits)
    spread = max(math.hypot(h.cx - mx, h.cy - my) for h in hits)
    return hits, spread, len(hits) >= k and spread <= tol


class Hold:
    """Hold a row end back while a slot is being confirmed, at most k images."""

    def __init__(self, k):
        self.k, self.held = max(0, int(k)), 0  # 미룰 수 있는 장 수, 미룬 장 수

    def update(self, end, pending):
        """Return end (row end text or None), or None while pending (this image added
        a candidate to an unfinished confirmation) and fewer than k images were held.
        """
        if not end or not pending:
            return end
        self.held += 1
        return end if self.held > self.k else None
