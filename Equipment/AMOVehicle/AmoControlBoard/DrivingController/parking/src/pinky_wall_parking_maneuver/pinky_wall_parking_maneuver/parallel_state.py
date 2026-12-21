"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/parallel_state.py

주차 단계 알리기와 정지

역할: 단계 바꾸기 (set_phase, 주행 단계면 경로 표시), 멈추고 이유 알리기 (stop), 정지 명령 여러 번 (halt),
      계획 스레드의 결과 반영 (plan_done: 그 사이 멈췄으면 버림, 실패 = 'FAIL no path (이유)' -> lot_drive 가
      다른 칸을 찾음, slot_skip), 시험용 첫 계획 실패 (test_drop), odom 끊김 판정 (odom_lost).
      (slot_parallel_node.py 의 SlotParallelNode 가 상속, 파일 200 줄 규칙)
"""

# --- ROS 2, 외부 라이브러리 -------------------------------------------------------
from geometry_msgs.msg import Twist  # 속도 명령
from std_msgs.msg import String  # 상태

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.ros_helpers import path_msg  # 경로 메시지
from pinky_wall_parking_maneuver.slot_skip import NO_PATH  # 계획 실패 상태 글


class ParallelState:
    """Phase reports and stopping of the parking node (mixin for SlotParallelNode, uses
    its attributes).
    """

    def set_phase(self, phase):
        if phase in ('DRIVE', 'ALIGN'):  # 따라갈 경로 표시
            self.path_pub.publish(
                path_msg(self.gears, 'odom', self.get_clock().now().to_msg())
            )
        self.phase = phase
        self.state_pub.publish(String(data=phase))
        name = self.get_name().replace('_', ' ')  # slot parallel / perp park
        self.get_logger().info(f'{name} {phase}')

    def stop(self, reason):
        self.halt(), self.set_phase(reason)

    def plan_done(self, job, reason=None):
        """Take the plan result (self.gears) of the run started at time job, unless the
        node stopped or started another run while the plan thread was working.
        """
        if self.phase != 'PLAN' or job != self.t0:
            name = self.get_name().replace('_', ' ')
            return self.get_logger().warn(f'{name}: plan result dropped ({self.phase})')
        self.plan_t = self.now()  # 이 뒤에 받은 odom 이 있어야 출발
        why = f'{NO_PATH} ({reason})' if reason else NO_PATH  # lot_drive: 다른 칸
        self.set_phase('READY' if self.gears else why)

    def test_drop(self, gears, why):
        """Test switch fail_first_plan (default off): report the first plan of this node
        as failed (reason 'test switch'); what follows is the same as a real failure.
        """
        if gears and self.get_parameter('fail_first_plan').value:
            if not getattr(self, 'dropped', False):
                self.dropped, why['reason'] = True, 'test switch'
                return None
        return gears

    def odom_lost(self):
        """Return True when no odom came for odom_timeout. Not judged while planning
        (robot stands, the plan thread can hold the callbacks back); after a plan
        the time counts from the plan end, so only odom received after it is fresh.
        """
        if self.phase not in ('OBSERVE', 'READY', 'DRIVE', 'ALIGN'):
            return False
        return self.now() - max(self.odom_t, self.plan_t) > self.p['odom_timeout']

    def odom_fresh(self):
        """Return True if an odom came after the plan end (needed to start driving)."""
        return self.odom_t > self.plan_t

    def halt(self):
        for _ in range(10):
            self.cmd_pub.publish(Twist())
