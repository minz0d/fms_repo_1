"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lot_stale.py

오래된 odom·스캔으로 달리지 않기 (지도 길)

역할: lot_drive_node 가 명령을 내기 전에 부름. ROS 미사용.
배경: 12-15 실물 arrowchk_fix_center_x2_1 에서 입력이 약 11 s 늦게 들어오는 동안 lot_drive 가 멈춘 odom
      으로 같은 명령 (0.06, -0.08) 을 36 s 냄 -> 실제 로봇은 반지름 0.75 m 로 돌아 물체와 부딪힘. 앞 감시
      (lot_guard) 도 같은 오래된 자세·스캔으로 판단.
방법: 판단에 쓰는 odom 과 스캔의 나이 (지금 - 메시지에 찍힌 시각) 동안 로봇은 안 보고 달린 셈. 그 거리
      (나이 x 지금 속도) 가 앞 감시 거리 guard_gap 보다 길면 앞 감시가 막을 수 없으므로 멈춤 (새 숫자 없음).
      받은 시각이 아니라 찍힌 시각: 늦게라도 계속 들어오면 받은 간격은 짧음. 아직 안 받은 입력 = 나이 무한.
      guard_gap 0 (앞 감시 끔) 이면 보지 않음.
한계: 이 노드 자체가 멈추면 정지 명령도 못 냄 -> 핑키 쪽 명령 시간 초과 (tools/real/cmd_vel_watchdog.py).
실행: 라이브러리 (lot_drive_node, test_lot_stale)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 무한


def blind_stop(v, now, stamps, gap):
    """Return a log text when driving at v (m/s) on the inputs stamped stamps ({name:
    time s or None}) would go farther blind than gap (m); None = go on.
    """
    if not v or not gap > 0:
        return None
    age = {n: math.inf if t is None else now - t for n, t in stamps.items()}
    name = max(age, key=age.get)  # 가장 오래된 입력
    if age[name] * abs(v) <= gap:
        return None
    return (
        f'stale {name}: {age[name]:.2f} s old at {abs(v):.3f} m/s = blind '
        f'{min(age[name] * abs(v), 9.99) * 1000:.0f} mm > guard {gap * 1000:.0f} mm, '
        'stop'
    )
