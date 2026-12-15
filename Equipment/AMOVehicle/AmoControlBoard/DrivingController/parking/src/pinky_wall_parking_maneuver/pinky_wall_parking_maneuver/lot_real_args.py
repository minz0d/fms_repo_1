"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lot_real_args.py

실물 주차장 주행 launch (lot_real) 의 노드 목록 계산

역할: lot_real.launch.py 가 띄울 노드 (실행 파일, 이름, 파라미터) 를 지도와 인자로 만든다. ROS 미사용.
- 노드와 값은 시뮬 (lot_sim_rows 의 par_nodes, search_node, perp_park) 과 같은 함수로 만들고, 실물에서
  달라지는 것만 덮어씀: 실제 시계 (use_sim_time false), 카메라 = 핑키 압축 영상 + 로봇별 카메라 파일
- rows 를 비우면 평행 줄 하나 (lot_drive_node 가 보는 줄 = ONE_ROW): 평행 탐색 + 평행 주차
- rows (예 N,PAR,P = 줄 선택 룰): 직각 줄마다 perp_search_<줄>, 직각 주차 perp_park, 평행 줄이 있으면
  평행 탐색 + 평행 주차. 순서가 주차장 길과 안 맞으면 launch 시작 때 오류 (lot_rows.plan_rows)
- speed (속도 배율, 기본 1 = 그대로): 주행하는 노드의 속도 파라미터에 기본값 x 배율 (speed_scale),
  park_speed (칸에 넣는 주차 주행만의 배율, 비우면 speed 와 같음)
- 시뮬과 달리 평가 (정답 칸) 와 출발 흔들기가 없음. 출발 = 지도 start 에 손으로 놓은 자리
실행: 라이브러리 (lot_real.launch.py, test_lot_real_args)
"""

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lot_rows import plan_rows  # 줄 순서 검사
from pinky_wall_parking_maneuver.lot_sim_args import GEARS  # 직각 진입 기어
from pinky_wall_parking_maneuver.lot_sim_rows import (
    par_nodes,  # 평행 탐색 + 평행 주차
    perp_park,  # 직각 주차
    search_node,  # 직각 탐색
    split,  # rows 인자 -> 줄 이름들
)
from pinky_wall_parking_maneuver.speed_scale import (
    scales,  # 인자 -> 배율
    speed_params,  # 속도 파라미터
)

ONE_ROW = 'PAR'  # rows 를 비웠을 때 lot_drive_node 가 보는 평행 줄
IMAGE_TOPIC = 'camera/image_raw/compressed'  # 핑키 카메라 (camera_ros, 압축)
SEARCH = ('slot_search_node', 'perp_search_node')  # 카메라를 쓰는 노드


def real_nodes(lot, arg, cam_file, yaw_off):
    """Return ([(executable, node name, parameters), ...], lot_drive parameters
    without rows) for the real lot: arg = launch arguments, cam_file = camera YAML path,
    yaw_off = lidar yaw offset (deg).
    """
    rows = split(arg['rows'])
    perp = [n for n in rows if n in lot.perp]
    par = [n for n in rows if n in lot.rows] if rows else [ONE_ROW]
    if rows:
        plan_rows(lot, rows)  # 순서가 길과 안 맞으면 여기서 오류
    if perp and arg['park_type'] not in GEARS:
        raise ValueError(f'rows {rows}: park_type must be one of {sorted(GEARS)}')
    gear = GEARS.get(arg['park_type'], 1)  # 직각 진입 기어 (후면 = 넘기기 전 다시 재기)
    specs = [
        search_node(lot.perp[n], f'perp_search_{n}', yaw_off, True, gear) for n in perp
    ]
    if perp:
        specs.append(perp_park(lot, arg, perp[0], yaw_off, True))
    if par:
        specs += par_nodes(lot, arg, par[0], yaw_off, True)
    scale, park = scales(arg)  # 전체 배율, 주차 주행 배율 (1 = 노드 기본값)
    image = {'compressed': True, 'image_topic': IMAGE_TOPIC, 'camera_file': cam_file}
    nodes = [
        (
            exe,
            name,
            {
                **p,
                'use_sim_time': False,
                **(image if exe in SEARCH else {}),
                **speed_params(exe, scale, park),
            },
        )
        for exe, name, _, p in specs
    ]
    drive = {
        'use_sim_time': False,
        'park_type': arg['park_type'] if rows else 'parallel',
        'lead_max': float(arg['lead_max']),
        'laser_yaw_offset_deg': yaw_off,
        'near_correction': True,
        **speed_params('lot_drive_node', scale),
    }
    return nodes, drive
