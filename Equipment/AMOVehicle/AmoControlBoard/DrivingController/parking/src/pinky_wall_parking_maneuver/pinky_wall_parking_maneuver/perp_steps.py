"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/perp_steps.py

직각 주차 계획과 주행 끝 정렬

역할: 관측한 물체 격자 (모양 무관) 와 칸 선으로 직각 칸 경로를 계획 (plan, 계획 스레드) 하고, 주행이 끝나면 끝 자세를
      알리고 칸 안이면 끝, 아니면 지금 자세에서 다시 계획해 빼었다 다시 넣음 (finish_drive, 최대 max_align 번).
      칸 선 침범 = perp_park.intrusion (양옆 이웃 칸). (perp_park_node.py 의 PerpParkNode 가 상속, 파일
      200 줄 규칙)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도
import time  # 멈춤 대기

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.car_path import PathFollower  # 경로 추종
from pinky_wall_parking_maneuver.perp_park import (
    inside,  # 칸 안 판정
    intrusion,  # 양옆 칸 침범
    perp_goal,  # 목표 자세
    plan_perp,  # 직각 칸 경로
)


class PerpSteps:
    """Perpendicular parking plan and the re-entry after driving (mixin for
    PerpParkNode, uses the SlotParallelNode attributes).
    """

    def plan(self, occ):
        self.cells, job = occ, self.t0  # 정렬 계획도 같은 격자, 이 계획이 속한 주차
        time.sleep(max(0.0, self.p['settle'] - (self.now() - self.t0)))  # 다 멈춘 뒤
        t, why = self.now(), {}
        self.gears = plan_perp(
            self.odom, self.slot, occ, self.cp, self.op, self.sp, why=why
        )
        ok = 'ok' if self.gears else f'failed ({why["reason"]})'
        self.get_logger().info(
            f'plan {ok} in {self.now() - t:.1f} s, gears {len(self.gears or [])}, '
            f'slot {self.sp.length:.3f} x {self.sp.width:.3f} m, entry '
            f'{self.sp.entry_gear:+d}, cells {len(occ)}'
        )
        self.plan_done(job)  # 그 사이 멈췄으면 버림

    def intrusion(self):
        """Return how far (m) the body is in the side neighbor slots now."""
        return intrusion(self.odom, self.slot, self.sp, self.op)

    def finish_drive(self):
        gx, gy, gyaw = self.slot.to_slot(
            perp_goal(self.slot, self.op, self.sp.entry_gear)
        )
        x, y, a = self.slot.to_slot(self.odom)  # 칸 좌표 base 자세 (목표와 비교)
        da = math.remainder(a - gyaw, 2 * math.pi)
        self.get_logger().info(
            f'{self.phase} end (odom): x {(x - gx) * 1000:+.1f} y '
            f'{(y - gy) * 1000:+.1f} mm, yaw {math.degrees(da):+.2f} deg, '
            f'line intrusion {self.intr * 1000:.1f} mm'
        )
        if inside(self.odom, self.slot, self.sp, self.op):
            return self.stop('DONE')
        if self.aligns >= self.p['max_align']:
            return self.stop('FAIL align limit')
        fix = plan_perp(self.odom, self.slot, self.cells, self.cp, self.op, self.sp)
        if not fix:
            return self.stop('FAIL align not found')
        self.aligns, self.gears = self.aligns + 1, fix
        self.follow = PathFollower(fix, self.cp, self.fine)  # 빼었다 다시 넣기
        self.set_phase('ALIGN')
