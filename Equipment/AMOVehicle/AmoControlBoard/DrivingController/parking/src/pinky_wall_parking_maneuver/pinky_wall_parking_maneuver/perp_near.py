"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/perp_near.py

후면 직각 주차: 칸을 넘기기 전에 가까이서 다시 재기 (탐색 노드 쪽)

역할: 확정은 앞 0.3 m 넘게 떨어진 나눔 선으로 하는데, 먼 선은 진행 방향으로 7~20 mm 멀게 잡힌다 (12-15 젯슨·메인
      녹화 8 개, 앞 0.15~0.25 m 에서 본 값은 0~4 mm). 전면은 주차 중 칸을 보며 다시 재어 고치지만
      (perp_track + perp_steps.refit), 후면은 뒤로 들어가 카메라가 칸 반대쪽을 봐서 못 고친다
      (12-15 rear_2: 로봇 왼쪽 선을 반 넘게 밟음). 그래서 후면 (entry_gear < 0) 은 확정 (STOP) 뒤 바로 넘기지 않고
      NEAR 단계로 둔다. lot_drive 는 DONE 전까지 탐색 선을 계속 달리므로 로봇은 그대로 나아가고, 영상마다
      PerpSearchCore.refine (선마다 가장 가까이서 본 값) 으로 다시 잰다.
      넘기는 때 = 진행 방향 쪽 나눔 선의 입구 끝 (확정 칸 기준) 이 카메라 화면·위에서 본 격자 밖으로 나감
      (그 선을 더 가까이 볼 수 없음, 새 숫자 없음). 넘기는 칸 = 다시 잰 칸 (못 봤으면 확정 칸).
      지도 길 끝 (perp_search/stop -> near_stop) 이면 그 자리에서 넘김.
      전면 (entry_gear > 0) 은 예전처럼 바로 넘김.
      (PerpSearchNode 가 PerpTrack 앞에 상속, 파일 200 줄 규칙)
실행: 라이브러리 (perp_search_node, test_perp_near)
"""

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 점

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.pose_math import relative, stamp  # 자세, 시각


def in_view(cam, lp, robot, point):
    """Return True if ground point (x, y, search frame) is in the image and on the
    top-view grid of the camera at robot pose (x, y, yaw).
    """
    x, y, _ = relative(robot, (point[0], point[1], 0.0))  # 로봇 기준
    if not (lp.near <= x <= lp.far and abs(y) <= lp.side):
        return False
    (u, v), ok = (q[0] for q in cam.pixel(np.array([[x, y]])))
    return bool(ok and 0.0 <= u <= cam.size[0] - 1 and 0.0 <= v <= cam.size[1] - 1)


def ahead_end(core, side):
    """Return the entrance end (x, y, search frame) of the confirmed slot's divider
    ahead in the travel (+x) direction.
    """
    x1 = float(np.mean([h.x1 for h in core.hits]))
    q0 = float(np.mean([h.q0 for h in core.hits]))
    return x1, -side * q0


class PerpNear:
    """Rear entry: measure the confirmed slot again from close by before handing it
    over (mixin for PerpSearchNode, before PerpTrack in the bases).
    """

    def confirmed(self):
        """Hand over the slot the search settled on (phase STOP), or for the rear
        entry measure it again first (NEAR).
        """
        if self.p['entry_gear'] > 0:
            return self.handoff()
        self.near_fix = None  # 다시 잰 칸 (탐색 기준), 아직 없음
        return self.set_phase('NEAR')

    def on_image(self, msg):
        if self.phase != 'NEAR':
            return super().on_image(msg)
        with self.lock:  # 넘기기 (on_stop) 와 겹치지 않게
            if self.phase != 'NEAR' or (got := self.shot(msg)) is None:
                return None
            core, robot = self.core, got[1]
            self.near_fix = core.refine(*got) or self.near_fix
            seen = in_view(
                core.map.cam, core.map.lp, robot, ahead_end(core, self.p['slot_side'])
            )
            fix = self.near_fix and [round(v, 4) for v in self.near_fix]
            self.publish_record('near', img=stamp(msg), fix=fix, seen=seen)
            if not seen:  # 앞 나눔 선을 더 가까이 볼 수 없음
                self.handoff(self.near_fix)
        return None

    def near_stop(self):
        """Map road end (perp_search/stop, lock held): while NEAR, hand over the slot
        measured again so far.
        """
        if self.phase == 'NEAR':
            self.handoff(self.near_fix)
