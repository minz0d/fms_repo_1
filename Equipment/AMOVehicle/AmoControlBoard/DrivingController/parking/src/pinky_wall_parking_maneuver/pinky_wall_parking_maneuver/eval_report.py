"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/eval_report.py

주차 평가 계산과 요약

역할: 칸 좌표 끝 자세 오차 (slot_error), 이웃 핑키까지 거리 (neighbors), 칸 안 판정 (in_slot), 결과 요약 문장
      (summary), 칸 종류 (slot_kind: parallel / perp) 별 침범·넘침 (intr_at, over_at).
      (slot_parallel_eval.py 의 SlotParallelEval 가 상속, 파일 200 줄 규칙)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import itertools  # 번호 세기
import math  # 각도

# --- ROS 2, 외부 라이브러리 -------------------------------------------------------
from rclpy.time import Time  # tf 최신

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.obstacles import robot_obb  # 차체 상자
from pinky_wall_parking_maneuver.perp_park import (
    intrusion,  # 직각: 양옆 칸 침범
    overshoot,  # 직각: 뒤 선 넘침
    perp_goal,  # 직각 목표 자세
)
from pinky_wall_parking_maneuver.pose_math import yaw_of  # 쿼터니언 -> yaw
from pinky_wall_parking_maneuver.slot_lines import (
    line_intrusion,  # 평행: 앞뒤 칸 침범
    side_overshoot,  # 평행: 폭 방향 선 넘침
)

KINDS = {
    'parallel': (line_intrusion, side_overshoot),
    'perp': (intrusion, overshoot),
}  # 칸 종류 -> (침범, 넘침) 계산


class EvalReport:
    """Error, distance and summary of the parking evaluation (mixin for
    SlotParallelEval, uses its attributes).
    """

    def slot_error(self):
        """Found slot minus the true slot, in the true slot frame."""
        x, y, a = self.slot.to_slot(self.found)
        return (
            f'along {x * 1000:+.1f} mm, across {y * 1000:+.1f} mm, yaw '
            f'{math.degrees(a):+.2f} deg'
        )

    def neighbors(self):
        """Parked Pinky boxes from tf world -> parked_<i> (looked up once)."""
        if self.parked is None:
            found, at = [], []
            for i in itertools.count():  # parked_0, 1, ... 없는 번호에서 멈춤
                if not self.buf.can_transform('world', f'parked_{i}', Time()):
                    break
                t = self.buf.lookup_transform('world', f'parked_{i}', Time()).transform
                at.append(
                    f'({t.translation.x * 1000:+.0f}, {t.translation.y * 1000:+.0f}) mm'
                )
                found.append(
                    robot_obb(
                        (t.translation.x, t.translation.y, yaw_of(t.rotation)), self.op
                    )
                )
            if found:
                self.parked = found
                gt = (
                    f'({self.gt[0] * 1000:+.0f}, {self.gt[1] * 1000:+.0f}) mm'
                    if self.gt
                    else 'none'
                )
                self.get_logger().info(
                    f'parked pinky: {len(found)} at {", ".join(at)} | truth now {gt}'
                )
        return self.parked or []

    def intr_at(self, pose):
        """Return the neighbor slot intrusion (m) of pose for this slot kind."""
        return KINDS[self.kind][0](pose, self.slot, self.sp, self.op)

    def over_at(self, pose):
        """Return the line overshoot (m): parallel = lane / curb side, perp = back."""
        return KINDS[self.kind][1](pose, self.slot, self.sp, self.op)

    def in_slot(self, pose):
        x, y, a = self.slot.to_slot(pose)
        if self.kind == 'perp':  # 목표 자세 (전방 / 후방) 와의 차이
            g = self.slot.to_slot(perp_goal(self.slot, self.op, self.sp.entry_gear))
            return x - g[0], y - g[1], math.remainder(a - g[2], 2 * math.pi)
        return x + (self.op.body_x[0] + self.op.body_x[1]) / 2, y, a  # 차체 중심 (근사)

    def summary(self):
        if self.gt is None or self.odom is None:
            return self.get_logger().warn('eval: no ground truth / odom')
        g, o = self.in_slot(self.gt), self.in_slot(self.odom)
        clear = 'n/a' if math.isinf(self.clear) else f'{self.clear * 1000:.1f} mm'
        self.get_logger().info(
            f'EVAL {self.phase}: end truth x {g[0] * 1000:+.1f} y '
            f'{g[1] * 1000:+.1f} mm '
            f'yaw {math.degrees(g[2]):+.2f} deg'
            f' | odom x {o[0] * 1000:+.1f} y {o[1] * 1000:+.1f} mm yaw '
            f'{math.degrees(o[2]):+.2f} deg'
            f' | intrusion truth {self.intr_gt * 1000:.1f} / odom '
            f'{self.intr_odom * 1000:.1f} mm'
            f' | side over max {self.over * 1000:.1f} / end '
            f'{self.over_at(self.gt) * 1000:.1f} mm'
            f' | neighbor min gap {clear} | odom err max {self.err_xy * 1000:.1f} mm '
            f'{math.degrees(self.err_yaw):.2f} deg ({self.samples} samples)'
            + (f' | found slot {self.slot_error()}' if self.found else '')
        )
        if self.near:
            t, ph, g, i = self.near
            self.get_logger().info(
                f'EVAL gap at {t:.1f} s {ph}: truth ({g[0] * 1000:+.1f}, '
                f'{g[1] * 1000:+.1f}) mm '
                f'{math.degrees(g[2]):+.1f} deg, parked_{i} | overlap samples '
                f'{self.hits} '
                f'| max step {self.jump * 1000:.1f} mm'
            )
