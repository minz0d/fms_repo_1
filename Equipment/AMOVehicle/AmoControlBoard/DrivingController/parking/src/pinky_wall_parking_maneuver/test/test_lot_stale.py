"""src/pinky_wall_parking_maneuver/test/test_lot_stale.py - lot_stale 단위 시험 (오래된 입력)

역할: 안 보고 달린 거리 (가장 오래된 입력 나이 x 속도) 가 앞 감시 거리 guard_gap 을 넘을 때만 멈추는지 본다.
      - 새 입력 (나이 0.03 s, 0.06 m/s = 1.8 mm) = 감
      - 12-15 실물처럼 11 s 늦은 odom = 멈춤, 글에 odom 이름
      - 경계: 정확히 guard_gap = 감, 넘으면 멈춤 (뒤로 가는 속도도 같음)
      - 아직 안 받은 스캔 (None) = 멈춤, 서 있음 (v 0) 과 앞 감시 끔 (gap 0) = 안 봄
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_lot_stale.py
"""

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lot_stale import blind_stop  # 시험 대상

GAP = 0.03  # 앞 감시 거리 (search_params guard_gap 기본)


def test_fresh_inputs_go():
    assert blind_stop(0.06, 10.0, {'odom': 9.97, 'scan': 9.95}, GAP) is None


def test_late_odom_stops():
    why = blind_stop(0.06, 30.0, {'odom': 19.0, 'scan': 29.95}, GAP)
    assert why and why.startswith('stale odom') and why.endswith('stop')


def test_boundary_is_the_guard_gap_both_ways():
    assert blind_stop(0.06, 10.5, {'odom': 10.0}, GAP) is None  # 30 mm = 감시 거리
    assert blind_stop(0.06, 10.51, {'odom': 10.0}, GAP)
    assert blind_stop(-0.06, 10.51, {'odom': 10.0}, GAP)  # 뒤로


def test_missing_scan_stops_standing_or_guard_off_does_not():
    assert blind_stop(0.06, 10.0, {'odom': 10.0, 'scan': None}, GAP).startswith(
        'stale scan'
    )
    assert blind_stop(0.0, 10.0, {'odom': 0.0}, GAP) is None
    assert blind_stop(0.06, 10.0, {'odom': 0.0}, 0.0) is None
