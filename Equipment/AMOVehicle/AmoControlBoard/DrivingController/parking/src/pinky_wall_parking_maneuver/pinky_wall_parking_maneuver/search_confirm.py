"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/search_confirm.py

칸 확정과 goal

역할: slot_side 쪽 후보로 최근 confirm_k 개가 confirm_tol 안이면 확정 (check), 확정 칸 평균과 이웃 차·물체 격자
      (goal), 이웃 칸이 없는 칸 끝 (ends). (search_core.py 의 SearchCore 가 상속, 파일 200 줄 규칙)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 거리, 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 평균

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.fusion_params import pick_along  # n 번째 빈 칸
from pinky_wall_parking_maneuver.row_end import end_states  # 칸 끝 이웃 상태
from pinky_wall_parking_maneuver.search_params import skip_text


class SearchConfirm:
    """Slot confirmation and the goal (mixin for SearchCore, uses its attributes)."""

    def check(self, cands, n_lines, cars, diag, now):
        """Update the confirmation run with this image's candidates; return True when
        confirmed.
        """
        diag['wrong_side'] = sum(
            c.side != self.p['slot_side'] for c in cands
        )  # 반대편 (차로 쪽) 후보 수
        self.cands = cands = [
            c for c in cands if c.side == self.p['slot_side']
        ]  # 반대편 칸은 확정에 안 씀
        best = cands[0] if cands else None
        if self.p['pick'] > 0:  # 진행 방향으로 n 번째 빈 칸
            best = pick_along(cands, self.p['pick'], self.p['need'])
        self.last = {
            'cands': cands,
            'wrong_side': diag['wrong_side'],
            'best': best,
            'diag': dict(diag),
            'hits': len(self.hits),
            'spread': None,
        }  # 기록용 (확정에 못 쓰는 경우)
        if best is None or best.src['check'] != self.p['need']:
            if now - self.dbg_t >= 1.0:  # 진단: 확정에 못 쓰는 경우 (1 초 1 번)
                self.dbg_t = now
                self.log.append(skip_text(best, len(cands), diag, n_lines, cars))
            return False
        self.hits = (self.hits + [best])[-self.p['confirm_k'] :]  # 최근 confirm_k 개
        mx, my = np.mean([h.cx for h in self.hits]), np.mean([h.cy for h in self.hits])
        spread = max(
            math.hypot(h.cx - mx, h.cy - my) for h in self.hits
        )  # 평균에서 가장 먼 후보
        self.last.update(hits=len(self.hits), spread=spread)
        self.log.append(
            f'candidate ({best.cx:.3f}, {best.cy:.3f}) {best.src} '
            f'[{len(self.hits)}, spread {spread * 1000:.1f} mm]'
        )
        return len(self.hits) >= self.p['confirm_k'] and spread <= self.p['confirm_tol']

    def goal(self):
        """Return the confirmed slot: pose (cx, cy, yaw), size (length, width), neighbor
        cars, object cells near it.
        """
        h = self.hits
        cx, cy = float(np.mean([s.cx for s in h])), float(np.mean([s.cy for s in h]))
        yaw = math.atan2(
            np.mean([math.sin(s.yaw) for s in h]), np.mean([math.cos(s.yaw) for s in h])
        )
        size = (
            float(np.mean([s.length for s in h])),
            float(np.mean([s.width for s in h])),
        )
        near = 2.0 * size[0] + 0.05  # 칸 둘레 (앞뒤 이웃 칸 + 여유)
        occ = [
            (float(x), float(y))
            for x, y in self.track.occupied()
            if math.hypot(x - cx, y - cy) <= near
        ]
        return (cx, cy, yaw), size, self.track.pucks(), occ  # 모양 무관 물체 격자

    def ends(self, pose, length):
        """Return (open, unseen): the ends of the slot (pose, length) with no neighbor
        slot and those not seen enough, judged on the last image's lines (end_states).
        """
        if self.robot is None:
            return (), (-1, 1)
        st = end_states(self.lines, self.robot, self.fp, self.map, pose, length)
        return tuple(
            tuple(k for k, s in st.items() if s == want) for want in ('open', 'unseen')
        )
