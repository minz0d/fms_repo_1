"""src/pinky_wall_parking_sim/pinky_wall_parking_sim/drive_model.py

실물 핑키의 속도 명령 반응 (지연) 모델

역할: 속도 명령 (v, w) 이 실제 속도로 나타나기까지의 늦음을 흉내 낸다 (ROS 미사용, drive_lag_node 가 씀).
방법: 1) 고정 지연 delay: 명령이 delay 초 뒤에야 반영되기 시작 (무선 전송, 핑키 안 처리)
      2) 1 차 지연 tau: 그 뒤 실제 속도가 목표로 서서히 따라붙음 (처음 빠르게, 가까워질수록 천천히)
      3) timeout: 명령이 이 시간 넘게 끊기면 목표 0 (실물 cmd_vel_watchdog 과 같음)
      v, w 에 같은 값을 씀. 값은 config/drive_real_pinky1.yaml (실물 녹화의 명령 대 odom 속도에 맞춤)
실행: 라이브러리 (시험: test/test_drive_model.py)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 지수
from collections import deque  # 명령 기록
from dataclasses import dataclass  # 값 묶음


@dataclass
class DriveLag:
    delay: float = 0.05  # 고정 지연 (s)
    tau: float = 0.09  # 1 차 지연 시간 상수 (s)
    timeout: float = 0.3  # 명령 끊김 정지 (s)

    def __post_init__(self):
        # 대기 명령, 반영 중인 목표 (v, w, 시각)
        self.cmds = deque()
        self.goal = (0.0, 0.0, -math.inf)
        self.v, self.w, self.t = 0.0, 0.0, None  # 지금 속도, 지난 계산 시각

    def push(self, t, v, w):
        """Record a command (v, w) received at time t."""
        self.cmds.append((t, float(v), float(w)))

    def step(self, t):
        """Return the speed (v, w) the robot shows at time t."""
        while self.cmds and self.cmds[0][0] <= t - self.delay:  # delay 지난 명령만 반영
            t0, v, w = self.cmds.popleft()
            self.goal = (v, w, t0)
        gv, gw, t0 = self.goal
        if t - self.delay - t0 > self.timeout:  # 명령 끊김 -> 정지
            gv, gw = 0.0, 0.0
        dt = 0.0 if self.t is None else max(t - self.t, 0.0)
        a = (
            1.0 - math.exp(-dt / self.tau) if self.tau > 0.0 else 1.0
        )  # dt 동안 따라붙는 비율
        self.v, self.w, self.t = (
            self.v + a * (gv - self.v),
            self.w + a * (gw - self.w),
            t,
        )
        return self.v, self.w
