"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/search_report.py

탐색 상태 알리기와 칸 넘기기

역할: 상태 바꾸기 (set_phase), 판단 근거 기록 발행 (publish_record), 확정 칸을 odom 좌표로 바꿔 주차 노드에 넘기기
      (handoff). (slot_search_node.py 의 SlotSearchNode 가 상속, 파일 200 줄 규칙)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- ROS 2, 외부 라이브러리 -------------------------------------------------------
from std_msgs.msg import String  # 상태

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.pose_math import (
    compose,  # 자세 곱
    relative,  # 출발 기준 자세
)
from pinky_wall_parking_maneuver.search_record import (
    record,  # 판단 근거 기록
    to_json,  # 기록 -> JSON
)


class SearchReport:
    """Search state reports and the slot handoff (mixin for SlotSearchNode, uses its
    attributes).
    """

    def set_phase(self, phase, **extra):
        self.phase = phase
        self.state_pub.publish(String(data=phase))
        self.get_logger().info(f'slot search {phase}')
        self.publish_record(phase, **extra)

    def publish_record(self, event, img=None, lines=(), **extra):
        """Publish the current search record (search_record.record) on
        slot_search/debug.
        """
        c = self.core
        if self.odom is None or self.start is None or c is None:
            return
        rec = record(
            self.now(),
            event,
            self.phase,
            relative(self.start, self.odom),
            self.cmd,
            img=img,
            lines=lines,
            cars=c.track.pucks(),
            occ=len(c.track.occupied()),
            fp=self.fp,
            end=c.end,
            **{**c.last, **extra},
        )
        self.dbg_pub.publish(String(data=to_json(rec)))

    def handoff(self):
        (rx, ry, ryaw), size, cars, occ = (
            self.core.goal()
        )  # 출발 기준: 칸, 잰 크기, 이웃 차, 물체 격자
        cx, cy, yaw = compose(self.start, (rx, ry, ryaw))  # 출발 기준 -> odom
        cars = [compose(self.start, (*c, 0.0))[:2] for c in cars]
        occ = [compose(self.start, (*q, 0.0))[:2] for q in occ]
        # 이웃 칸 없는 끝, 덜 본 끝 (칸 좌표)
        ends, unseen = self.core.ends((rx, ry, ryaw), size[0])
        now = self.get_clock().now().to_msg()
        self.sender.send((cx, cy, yaw), size, cars, now, occ, ends, unseen)
        h = self.core.hits
        self.get_logger().info(
            f'goal slot ({cx:.3f}, {cy:.3f}, {math.degrees(yaw):.1f} deg, side '
            f'{h[-1].side}), '
            f'from start ({rx:.3f}, {ry:.3f}), length {size[0]:.3f}, '
            f'width {size[1]:.3f}, cars {len(cars)}, occ {len(occ)}, '
            f'open ends {list(ends)}, unseen ends {list(unseen)}, {h[-1].src}'
        )
        self.set_phase(
            'DONE',
            goal={
                'start': [round(rx, 4), round(ry, 4)],
                'odom': [round(cx, 4), round(cy, 4), round(yaw, 4)],
                'length': round(size[0], 4),
                'width': round(size[1], 4),
                'open_ends': list(ends),
                'unseen_ends': list(unseen),
            },
        )
