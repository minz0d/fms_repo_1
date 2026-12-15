"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/perp_steps.py

직각 주차 계획, 다시 잰 칸으로 남은 경로 고치기, 주행 끝 정렬

역할: 관측한 물체 격자 (모양 무관) 와 칸 선으로 직각 칸 경로를 계획 (plan, 계획 스레드) 하고, 주행이 끝나면 끝 자세를
      알리고 칸 안이면 끝, 아니면 지금 자세에서 다시 계획해 빼었다 다시 넣음 (finish_drive, 최대 max_align 번).
      칸 선 침범 = perp_park.intrusion (양옆 이웃 칸). (perp_park_node.py 의 PerpParkNode 가 상속, 파일
      200 줄 규칙)
다시 잰 칸 (refit): 탐색은 칸을 먼 선으로 확정함 (12-14 실물: 9 ~ 14 mm 멀게 재져 옆 선을 밟음). 주행 중 탐색
      노드가 가까이서 다시 잰 칸 (perp_park/goal_fix -> self.fix, perp_track) 이 지금 칸과 기어 끝 판정 값
      (CarParams.goal_tol) 넘게 다르면, 기어가 바뀌어 멈춘 자리에서 settle 뒤 그 칸으로 남은 경로를 다시 계획
      (replan, 계획 스레드: PLAN -> READY -> DRIVE). 계획이 안 되면 칸과 남은 옛 경로 그대로. 기어가 바뀔 때마다,
      주차 한 번에 첫 경로의 기어 바뀜 수 (refit_max) 까지. 기어가 바뀔 때만 = 달리는 중에 경로를 바꾸지 않음
      (전면: 칸 앞에서 후진으로, 칸 입구에서 전진으로 바꿀 때, 후면: 칸을 지나 후진을 시작할 때)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도
import threading  # 계획 스레드
import time  # 멈춤 대기

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.car_path import PathFollower  # 경로 추종
from pinky_wall_parking_maneuver.perp_park import (
    inside,  # 칸 안 판정
    intrusion,  # 양옆 칸 침범
    perp_goal,  # 목표 자세
    plan_perp,  # 직각 칸 경로
)
from pinky_wall_parking_maneuver.slot_parallel import Slot  # 칸


class PerpSteps:
    """Perpendicular parking plan and the re-entry after driving (mixin for
    PerpParkNode, uses the SlotParallelNode attributes).
    """

    def plan(self, occ):
        self.cells, job = occ, self.t0  # 정렬 계획도 같은 격자, 이 계획이 속한 주차
        time.sleep(max(0.0, self.p['settle'] - (self.now() - self.t0)))  # 다 멈춘 뒤
        t, why = self.now(), {}
        self.gears = self.test_drop(
            plan_perp(self.odom, self.slot, occ, self.cp, self.op, self.sp, why=why),
            why,
        )
        ok = 'ok' if self.gears else f'failed ({why["reason"]})'
        self.refit_max = max(0, len(self.gears or []) - 1)  # 첫 경로의 기어 바뀜 수
        self.get_logger().info(
            f'plan {ok} in {self.now() - t:.1f} s, gears {len(self.gears or [])}, '
            f'slot {self.sp.length:.3f} x {self.sp.width:.3f} m, entry '
            f'{self.sp.entry_gear:+d}, cells {len(occ)}'
        )
        self.plan_done(job, why.get('reason'))  # 그 사이 멈췄으면 버림

    def gear(self):
        """Return the number of the gear being driven (None when not in DRIVE)."""
        return self.follow.k if self.phase == 'DRIVE' else None

    def take_fix(self, pose, t):
        """Keep the slot pose measured again by the search (goal time t) while
        driving to that goal; any other is dropped.
        """
        if self.phase == 'DRIVE' and t == self.goal_t:
            self.fix = Slot(*pose, self.slot.side)

    def refit(self):
        """At a gear change of the drive: start planning the rest of the way to the
        slot measured again from close by (self.fix) if it is over goal_tol away.
        """
        fix, self.fix = self.fix, None
        if fix is None or self.refits >= self.refit_max:
            return
        move = math.hypot(fix.cx - self.slot.cx, fix.cy - self.slot.cy)
        if move <= self.cp.goal_tol:
            return
        self.refits += 1
        rest = self.gears[self.follow.k :]  # 남은 옛 경로 (계획이 안 되면 그대로)
        self.set_phase('PLAN')  # 서서 기다림 (on_timer)
        threading.Thread(
            target=self.replan, args=(fix, rest, move), daemon=True
        ).start()

    def replan(self, slot, rest, move):
        job = self.t0
        time.sleep(self.p['settle'])  # 다 멈춘 뒤 (첫 계획과 같은 값)
        t = self.now()
        gears = plan_perp(self.odom, slot, self.cells, self.cp, self.op, self.sp)
        if gears:
            self.slot = slot
        self.gears = gears or rest
        self.get_logger().info(
            f'slot measured again {move * 1000:.1f} mm away: '
            f'{"new path" if gears else "no path, kept the first one"} in '
            f'{self.now() - t:.1f} s, gears {len(self.gears)}'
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
