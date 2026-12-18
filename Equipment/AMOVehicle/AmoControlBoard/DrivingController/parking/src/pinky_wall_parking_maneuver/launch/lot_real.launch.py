"""src/pinky_wall_parking_maneuver/launch/lot_real.launch.py

실물 주차장 주행 (입구 -> 칸 탐색 -> 주차, 다 차면 U 턴 -> 출구) 실행 (PC)

실행 구성 (PC. 핑키 쪽 bringup_robot.launch.xml 과 camera_ros 카메라 노드는 따로 실행):
  1. lot_drive_node: 지도 길로 차선 바꿈 -> 탐색 시작 -> 주차 끝까지 상태 관리, 지도 길 앞 라이다 감시,
     판단 기록 (lot_drive/debug). 시작은 /lot_drive/start
  2. slot_search_node + slot_parallel_node: 평행 줄 칸 탐색과 평행 주차
  3. (rows 에 직각 줄이 있으면) 줄마다 perp_search_<줄> + perp_park: 직각 칸 탐색과 직각 주차
- 시뮬 launch (lot_sim) 와 같은 노드·같은 지도 값 (칸 크기, 탐색 거리 = 지도에서 계산, lot_real_args).
  차이: 시뮬·평가·출발 흔들기 없음, use_sim_time false, 영상 = 핑키 압축 영상, 로봇별 값 (라이다 장착 각도,
  카메라 파일) = slot_parallel_real.launch.py 의 ROBOTS 표 (한 곳)
- 출발: 핑키를 지도 start (입구 화살표 꼬리에서 entry_back 뒤, 화살표 방향) 에 손으로 놓음. 로봇은 그 자리에 있다고 보고
  odom 으로 감
인자: robot (ROBOTS 키), map (sim config 의 지도 파일 이름), rows (비우면 평행 줄만. 예 N,PAR,P =
      줄 선택 룰), park_type (직각 진입 front / rear, rows 에 직각 줄이 있을 때), entry_gear (평행
      진입), pick (1 = 진행 방향 첫 빈 칸, lot 시뮬 묶음과 같음), lead_max, style, keep_lines,
      tol_x, line_margin (평행 주차 값의 기본 = slot_parallel_real 과 같음)
      decider (rule / policy = 학습 정책이 평행 칸 확정·계속·줄 끝을 고름), policy_file (정책 npz),
      line_model (선 칸 고르기 모델 onnx, 비우면 룰),
      speed (속도 배율: 탐색·경로 주행 속도 기본값 x 이 값, 1.0 = 그대로),
      park_speed (칸에 넣는 주차 주행만의 배율, 비우면 speed 와 같음),
      entry_back (출발 = 입구 화살표 꼬리 뒤 m, 화살표 보고 주행 = 0.4), arrows (true = 바닥 화살표
      보기 기록, fix = 입구 화살표로 지도 자세도 고침), center (true = 차로 가운데 주행, rows 와 함께)
실행: ros2 launch pinky_wall_parking_maneuver lot_real.launch.py
      ros2 launch pinky_wall_parking_maneuver lot_real.launch.py rows:=N,PAR,P
      ros2 launch pinky_wall_parking_maneuver lot_real.launch.py rows:=N,PAR,P,M \
          entry_back:=0.4 arrows:=fix center:=true
      ros2 launch pinky_wall_parking_maneuver lot_real.launch.py decider:=policy \
          policy_file:=$HOME/pinky_wall_parking/runs/learn/<정책>.npz
      ros2 service call /lot_drive/start std_srvs/srv/Trigger
주의: 핑키에는 명령 끊김 정지가 없음 (무선이 끊기면 마지막 속도로 계속 감). 손으로 멈출 준비
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import importlib.util  # 실물 launch 의 로봇 표
import os  # 경로 결합

# --- ROS 2 launch ------------------------------------------------------------------
from ament_index_python.packages import get_package_share_directory  # 패키지 설치 경로
from launch import LaunchDescription  # 실행 구성
from launch.actions import (
    DeclareLaunchArgument,  # 인자
    OpaqueFunction,  # 인자 값으로 구성
)
from launch.substitutions import LaunchConfiguration  # 인자 값 읽기
from launch_ros.actions import Node  # 노드 실행
from launch_ros.parameter_descriptions import ParameterValue  # 글자 파라미터 고정

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lot_map import load_lot  # 지도
from pinky_wall_parking_maneuver.lot_real_args import (
    SWITCH,  # 화살표 주행 인자 기본
    real_nodes,  # 노드 목록
)

PKG = 'pinky_wall_parking_maneuver'
ARGS = [
    ('robot', 'pinky1'),
    ('map', 'lot_v28_map.yaml'),
    ('rows', ''),
    ('park_type', 'front'),
    ('entry_gear', '1'),
    ('pick', '1'),
    ('lead_max', '0.49'),
    ('style', 'multi'),
    ('keep_lines', 'true'),
    ('tol_x', ''),
    ('line_margin', '0.006'),
    ('decider', 'rule'),
    ('policy_file', ''),
    ('line_model', ''),
    ('speed', '1.0'),
    ('park_speed', ''),
    *SWITCH.items(),
]  # 인자 (평행 주차 값의 기본 = slot_parallel_real)


def robots():
    """Return the ROBOTS table of slot_parallel_real.launch.py (robot -> lidar yaw
    offset deg, camera file).
    """
    path = os.path.join(
        get_package_share_directory(PKG), 'launch', 'slot_parallel_real.launch.py'
    )
    spec = importlib.util.spec_from_file_location('slot_parallel_real', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.ROBOTS


def setup(context):
    arg = {n: LaunchConfiguration(n).perform(context) for n, _ in ARGS}
    table = robots()
    if arg['robot'] not in table:  # 오타를 launch 시작 때 알림
        raise ValueError(f'robot must be one of {sorted(table)}: {arg["robot"]}')
    yaw_off, cam = table[arg['robot']]
    cam_file = os.path.join(
        get_package_share_directory('pinky_wall_parking_vision'), 'config', cam
    )
    path = os.path.join(
        get_package_share_directory('pinky_wall_parking_sim'), 'config', arg['map']
    )
    lot = load_lot(path, float(arg['entry_back']))  # 출발 = lot_drive 와 같은 자리
    nodes, drive = real_nodes(lot, arg, cam_file, yaw_off)
    print(
        f'[lot_real] map {arg["map"]} rows {arg["rows"] or "-"} nodes '
        f'{[name for _, name, _ in nodes]}'
    )
    # 줄 선택 룰 (준 때만. 글자로 고정: N 한 글자는 ROS 파라미터 YAML 에서 bool)
    rows = {'rows': ParameterValue(arg['rows'], value_type=str)} if arg['rows'] else {}
    return [
        Node(
            package=PKG,
            executable='lot_drive_node',
            name='lot_drive',
            output='screen',
            parameters=[{**drive, 'map_file': path, **rows}],
        ),
        *[
            Node(
                package=PKG,
                executable=exe,
                name=name,
                output='screen',
                parameters=[params],
            )
            for exe, name, params in nodes
        ],
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            *[DeclareLaunchArgument(name, default_value=value) for name, value in ARGS],
            OpaqueFunction(function=setup),
        ]
    )
