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
- 화살표 주행 (시뮬 lot_sim 과 같은 스위치): entry_back (출발 = 입구 화살표 꼬리 뒤 m, 지도도 이 값으로
  읽음), arrows (true = 바닥 화살표 보기 노드, fix = 입구 화살표로 지도 자세도 고침, free = 지도 없이
  화살표만 보고 한 바퀴 lot_free), peek (true = arrows:=free 에서 차로마다 좌우 엿보기로 칸 줄 기록,
  lot_free_peek, 화살표 노드는 흰 선만 봄 line_polarity bright), park (true = 엿보기로 찾은 줄을 탐색해
  주차, lot_free_park: 쪽마다 직각 탐색 perp_search_left / _right + 직각 주차 + 평행 탐색·주차, 칸 크기 =
  지도 표준 칸 = 지도 모드 노드와 같은 값, 직각 진입 = park_type), center (차로 가운데를
  달리며 라이다로 줄 고르기, 줄 순서 검사도 이 값). 화살표 노드는 탐색 노드와 같은 핑키 압축 영상·카메라 파일
- lot_drive 의 lead_min (평행 칸 앞 탐색 시작 최소 앞 거리) = 이 카메라 파일로 화살표·나눔 선을 믿는 거리
  (ArrowEye.far, 탐색 노드의 나눔 선 거리와 같은 계산, 실물 약 0.355 m)
- 시뮬과 달리 평가 (정답 칸) 와 출발 흔들기가 없음. 출발 = 지도 start 에 손으로 놓은 자리
실행: 라이브러리 (lot_real.launch.py, test_lot_real_args)
"""

# --- 외부 라이브러리 ---------------------------------------------------------------
from pinky_wall_parking_vision.arrow_find import ArrowEye  # 카메라 믿을 거리

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.arrow_view import side_reach  # 엿보기 옆 폭
from pinky_wall_parking_maneuver.lot_rows import plan_rows  # 줄 순서 검사
from pinky_wall_parking_maneuver.lot_sim_args import GEARS  # 직각 진입 기어
from pinky_wall_parking_maneuver.lot_sim_rows import (
    arrow_nodes,  # 바닥 화살표 보기
    par_nodes,  # 평행 탐색 + 평행 주차
    perp_park,  # 직각 주차
    search_node,  # 직각 탐색
    split,  # rows 인자 -> 줄 이름들
)
from pinky_wall_parking_maneuver.search_params import DEFAULTS  # 확정 허용 오차
from pinky_wall_parking_maneuver.speed_scale import (
    scales,  # 인자 -> 배율
    speed_params,  # 속도 파라미터
)

ONE_ROW = 'PAR'  # rows 를 비웠을 때 lot_drive_node 가 보는 평행 줄
IMAGE_TOPIC = 'camera/image_raw/compressed'  # 핑키 카메라 (camera_ros, 압축)
SEARCH = ('slot_search_node', 'perp_search_node', 'lot_arrow_node')  # 카메라 노드
ARROW = 'lot_arrow_node'  # 바닥 화살표 보기 노드 (엿보기 때 흰 선만)
SWITCH = {
    'entry_back': '0.0',
    'arrows': 'false',
    'center': 'false',
    'peek': 'false',
    'park': 'false',
}
SIDES = {'left': -1, 'right': 1}  # 엿보기 쪽 -> 탐색 노드 slot_side (+1 = 진행 오른쪽)


def switches(arg):
    """Return the arrow drive switches of the launch args (missing = off)."""
    return {n: arg.get(n) or v for n, v in SWITCH.items()}


def real_nodes(lot, arg, cam_file, yaw_off):
    """Return ([(executable, node name, parameters), ...], lot_drive parameters
    without rows) for the real lot: arg = launch arguments, cam_file = camera YAML path,
    yaw_off = lidar yaw offset (deg).
    """
    sw = switches(arg)
    center = sw['center'].lower() == 'true'
    peek = sw['peek'].lower() == 'true' and sw['arrows'].lower() == 'free'  # 엿보기
    seek = peek and sw['park'].lower() == 'true'  # 엿보기로 찾은 줄에 주차
    rows = split(arg['rows'])
    perp = [n for n in rows if n in lot.perp]
    par = [n for n in rows if n in lot.rows] if rows else [ONE_ROW]
    if rows:
        plan_rows(lot, rows, center)  # 순서가 길과 안 맞으면 여기서 오류 (시뮬과 같음)
    if (perp or seek) and arg['park_type'] not in GEARS:
        raise ValueError(f'rows {rows}: park_type must be one of {sorted(GEARS)}')
    gear = GEARS.get(arg['park_type'], 1)  # 직각 진입 기어 (후면 = 넘기기 전 다시 재기)
    specs = [
        search_node(lot.perp[n], f'perp_search_{n}', yaw_off, True, gear) for n in perp
    ]
    if seek:  # 쪽마다 직각 탐색 (줄 이름 대신 쪽, 지도 표준 칸)
        perp, row = [min(lot.perp)], lot.perp[min(lot.perp)]
        for side, k in SIDES.items():
            exe, name, rm, p = search_node(
                row, f'perp_search_{side}', yaw_off, True, gear
            )
            specs.append((exe, name, rm, {**p, 'slot_side': k}))
    if perp:
        specs.append(perp_park(lot, arg, perp[0], yaw_off, True))
    if par:
        specs += par_nodes(lot, arg, par[0], yaw_off, True)
    specs += arrow_nodes(sw, yaw_off, True)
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
                **({'line_polarity': 'bright'} if peek and exe == ARROW else {}),
                **speed_params(exe, scale, park),
            },
        )
        for exe, name, _, p in specs
    ]
    eye, tol = ArrowEye(cam_file, DEFAULTS['confirm_tol']), DEFAULTS['confirm_tol']
    drive = {
        'use_sim_time': False,
        'park_type': arg['park_type'] if rows else 'parallel',
        'lead_max': float(arg['lead_max']),
        'entry_back': float(sw['entry_back']),
        'arrow_fix': sw['arrows'].lower() == 'fix',
        'arrow_free': sw['arrows'].lower() == 'free',
        'center': center,
        'lead_min': eye.far,
        'peek_reach': side_reach(eye.cam, eye.lp, eye.far, tol) if peek else 0.0,
        'free_park': arg['park_type'] if seek else '',
        'park_slots': park_slots(specs) if seek else [0.0],
        'laser_yaw_offset_deg': yaw_off,
        'near_correction': True,
        **speed_params('lot_drive_node', scale),
    }
    return nodes, drive


def park_slots(specs):
    """Return [perp width, perp depth, parallel length, parallel width] (m) of the
    standard slots the search nodes got (lot_free_park.use_park).
    """
    p = {exe: q for exe, _, _, q in specs}
    perp, par = p['perp_search_node'], p['slot_search_node']
    keys = (
        perp['slot_width'],
        perp['slot_depth'],
        par['slot_length'],
        par['slot_width'],
    )
    return [float(v) for v in keys]
