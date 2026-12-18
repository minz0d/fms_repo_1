"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lot_predict.py

늦게 들어온 odom 을 보낸 명령으로 지금 자리까지 앞당기기 (지도 길 따라가기)

역할: lot_drive_node 가 지도 길 (ENTER, UTURN, TO_EXIT) 을 따라갈 때 부름. ROS 미사용.
배경: 12-15 실물 arrowchk_uturn_x2_1 (2 배, 0.08 m/s) 에서 줄 옮김 S 자 끝이 19 deg 넘침. odom 으로는
      방향이 0 을 지났는데 노드가 약 0.3 s 더 왼쪽 최대 회전을 보냄 = 조금 전 자리를 보고 명령. 오늘 정상
      회차 입력 나이 0.22~0.36 s, 추종기 앞보기 0.03 m = 2 배면 그 사이 가는 거리와 맞먹음. 지연 모의
      (단륜차, 0.37 m 앞 0.11 m 옆, test_lot_predict): 늦음 0.25~0.5 s 에서 끝 방향 -15~+20 deg,
      완만한 길 (lot_gentle) 에 앞당기기를 더하면 0.7 s 까지 0.6 deg 안.
방법: odom 에 찍힌 시각부터 지금까지 이 노드가 보낸 명령 (보낸 시각, v, w; 다음 명령까지 그대로) 으로
      단륜차를 적분 = 지금 있을 자리. 늦은 정도는 찍힌 시각 (lot_stale 과 같은 기준) 이라 새 숫자 없음.
      명령 기록은 받은 odom 시각 전에 끝난 것을 버림.
한계: 모터가 명령을 받아 따르기까지의 늦음은 찍힌 시각에 안 보임 (그만큼은 남음). 미끄러짐 등으로 명령대로
      안 움직이면 그만큼 틀림 (다음 odom 이 바로잡음). 핑키·PC 시계가 맞아야 함 (12-05 젯슨 약 1 ms).
실행: 라이브러리 (lot_drive_node, test_lot_predict)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 단륜차


class CmdLog:
    """Commands this node sent: (time s, v, w), each held until the next one."""

    def __init__(self):
        self.log = []

    def sent(self, t, v, w):
        """Record the command (v, w) sent at time t."""
        self.log.append((float(t), float(v), float(w)))

    def now_pose(self, odom, odom_t, now):
        """Return odom (x, y, yaw stamped odom_t) moved by the commands sent between
        odom_t and now (odom unchanged when its time is unknown).
        """
        if odom_t is None or now <= odom_t:
            return odom
        while len(self.log) > 1 and self.log[1][0] <= odom_t:
            self.log.pop(0)  # odom 전에 끝난 명령
        x, y, a = odom
        for i, (t, v, w) in enumerate(self.log):
            t1 = self.log[i + 1][0] if i + 1 < len(self.log) else now
            dt = min(t1, now) - max(t, odom_t)
            if dt <= 0.0:
                continue
            if not w:  # 곧게
                x, y = x + v * dt * math.cos(a), y + v * dt * math.sin(a)
            else:  # 호: 반지름 v / w
                b = a + w * dt
                x += v / w * (math.sin(b) - math.sin(a))
                y -= v / w * (math.cos(b) - math.cos(a))
                a = b
        return x, y, a
