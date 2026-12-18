"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/speed_scale.py

속도 배율 (launch 인자 speed, park_speed) -> 노드별 속도 파라미터

역할: 주행 속도 전체를 한 배율로 바꿔 시험할 때, 노드마다 속도를 정하는 파라미터 (탐색 속도 cruise_v, 경로 주행 속도
      v_max / v_slow) 에 기본값 x 배율을 넣어 준다. 배율 1 이면 아무것도 넣지 않아 노드 기본값 그대로 (동작 같음).
      칸에 넣는 주차 주행 (PARK 노드) 은 따로 준 배율 park 를 쓰고, 안 주면 전체 배율과 같다.
      거리·시간 값 (영상 간격, 감속 거리, 끝 판정 등) 은 바꾸지 않는다. ROS 미사용.
실행: 라이브러리 (lot_real_args, test_speed_scale)
"""

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.car_path import CarParams  # 경로 주행 속도 기본값
from pinky_wall_parking_maneuver.search_params import DEFAULTS  # 탐색 속도 기본값

SEARCH = ('cruise_v',)  # 탐색 주행 속도 (m/s)
PATH = ('v_max', 'v_slow')  # 경로 주행 속도, 기어 끝 근처 속도 (m/s)
KEYS = {
    'slot_search_node': SEARCH,  # 평행 탐색 (스스로 주행)
    'slot_parallel_node': PATH,  # 평행 주차
    'perp_park_node': PATH,  # 직각 주차
    'lot_drive_node': SEARCH + PATH,  # 진입·U 턴·출구 + 직각 탐색 구간
}  # 실행 파일 -> 속도 파라미터 (perp_search_node 는 주행하지 않음)
PARK = ('slot_parallel_node', 'perp_park_node')  # 칸에 넣는 주차 주행 (park 배율)


def scales(arg):
    """Return (scale, park scale) of the launch arguments speed and park_speed (empty
    speed = 1, empty park_speed = speed).
    """
    scale = float(arg.get('speed') or 1.0)
    return scale, float(arg.get('park_speed') or scale)


def speed_params(exe, scale, park=None):
    """Return the speed parameters of node executable exe at scale times the
    defaults ({} at scale 1 or for a node that does not drive); the parking nodes
    (PARK) take park instead of scale when given.
    """
    scale = park if park is not None and exe in PARK else scale
    if scale <= 0.0:
        raise ValueError(f'speed must be above 0: {scale}')
    if scale == 1.0:
        return {}
    base = {**DEFAULTS, **vars(CarParams())}
    return {k: base[k] * scale for k in KEYS.get(exe, ())}
