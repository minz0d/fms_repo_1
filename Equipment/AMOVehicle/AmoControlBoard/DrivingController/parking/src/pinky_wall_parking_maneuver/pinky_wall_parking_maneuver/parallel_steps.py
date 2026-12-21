"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/parallel_steps.py

주차 계획과 주행 끝 정렬

역할: 물체 격자로 이웃 상자를 정하고 칸 안 -> 칸 밖 순서로 경로를 계획 (plan, 계획 스레드), 주행이 끝나면 자세를 알리고 정렬 경로를 정하거나
      끝냄 (finish_drive). (slot_parallel_node.py 의 SlotParallelNode 가 상속, 파일 200 줄 규칙)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 삼각 함수
import time  # 멈춤 대기
from dataclasses import replace  # 칸 파라미터 바꾸기

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.car_path import PathFollower  # 경로 추종
from pinky_wall_parking_maneuver.slot_lines import line_intrusion  # 칸 선 침범 깊이
from pinky_wall_parking_maneuver.slot_neighbors import (
    neighbor_boxes,  # 찬 칸·물체 상자 (모양 무관)
)
from pinky_wall_parking_maneuver.slot_parallel import (
    plan_align,  # 마무리 정렬
    plan_area,  # 칸 밖 계획 범위
    plan_inside,  # 칸 안 경로 (먼저 계산)
    plan_slot_parallel,  # 칸 경로
)


class ParallelSteps:
    """Parking plan and the alignment after driving (mixin for SlotParallelNode, uses
    its attributes).
    """

    def plan(self, occ):
        job = self.t0  # 이 계획이 속한 주차 (시작 시각)
        nbs, notes = neighbor_boxes(
            occ, self.slot, self.sp
        )  # 찬 칸 사각형 + 그 밖의 잰 격자
        t, why = self.now(), {}  # 계획 시작, 실패 이유
        self.nbs, inside = (
            nbs,
            plan_inside(self.slot, nbs, self.op, self.sp),
        )  # 칸 안: 출발 자세와 무관 (멈추는 동안)
        time.sleep(
            max(0.0, self.p['settle'] - (self.now() - self.t0))
        )  # 다 멈춘 자세에서 칸 밖 계획
        start, t_in = self.odom, self.now() - t  # 출발 자세, 칸 안 + 멈춤 대기 시간
        self.gears = self.plan_from(start, nbs, inside, why)
        if not self.gears and self.sp.unseen_ends:  # 덜 본 끝 상자 탓일 수 있음
            self.get_logger().info(
                f'plan failed ({why["reason"]}), again without the boxes at the '
                f'unseen ends {list(self.sp.unseen_ends)} (lidar cells stay)'
            )
            self.sp = replace(
                self.sp,
                open_ends=self.sp.open_ends + self.sp.unseen_ends,
                unseen_ends=(),
            )
            self.gears = self.plan_from(start, nbs, inside, why)
        self.gears = self.test_drop(self.gears, why)  # 시험용 스위치 (parallel_state)
        ok = 'ok' if self.gears else f'failed ({why["reason"]})'
        n = len(self.gears or [])
        self.get_logger().info(
            f'plan {ok} in {self.now() - t:.1f} s (in-slot + settle {t_in:.1f} '
            f's), gears {n}, '
            f'slot {self.sp.length:.3f} x {self.sp.width:.3f} m, '
            f'open ends {list(self.sp.open_ends)} | ' + '; '.join(notes)
        )
        self.plan_done(job, why.get('reason'))  # 그 사이 멈췄으면 버림

    def plan_from(self, start, nbs, inside, why):
        """Return the gears from start into the slot with self.sp, or None."""
        return plan_slot_parallel(
            start,
            self.slot,
            nbs,
            plan_area(start, self.slot, self.sp),
            self.cp,
            self.op,
            self.sp,
            why=why,
            inside=inside,
        )

    def intrusion(self):
        """Return how far (m) the body is in the neighbor slots now."""
        return line_intrusion(self.odom, self.slot, self.sp, self.op)

    def finish_drive(self):
        x, y, a = self.slot.to_slot(self.odom)  # 칸 좌표 base 자세
        x += (self.op.body_x[0] + self.op.body_x[1]) / 2  # 차체 중심 (근사)
        self.get_logger().info(
            f'{self.phase} end (odom): x {x * 1000:+.1f} y {y * 1000:+.1f} mm, '
            f'yaw {math.degrees(a):+.2f} deg, line intrusion {self.intr * 1000:.1f} mm'
        )
        fix = plan_align(self.odom, self.slot, self.nbs, self.cp, self.op, self.sp)
        if not fix or self.aligns >= self.p['max_align']:
            return self.stop(
                'DONE'
                if fix == []
                else f'FAIL {"align limit" if fix else "align not found"}'
            )
        self.aligns, self.gears = self.aligns + 1, fix
        self.follow = PathFollower(fix, self.fine)  # 방향 추종 (짧은 경로)
        self.set_phase('ALIGN')
