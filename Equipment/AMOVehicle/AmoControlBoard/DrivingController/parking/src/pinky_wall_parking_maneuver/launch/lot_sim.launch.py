"""src/pinky_wall_parking_maneuver/launch/lot_sim.launch.py

시뮬 주차장 주행 (입구 -> 칸 탐색 -> 주차) 실행

실행 구성:
  1. slot_parallel_sim.launch.py (시뮬 + slot_search + slot_parallel + 평가) 를 지도에서 계산한 값으로
     포함:
     장면 = 지도 파일의 scene, 칸 길이·폭 = 지도 나눔 선 간격·차선~연석 거리, 탐색 거리 한도 (max_dist) = lead_max + 줄
     길이, 평가 정답 칸 = slot 인자 (지도 칸 이름) 의 중심, 칸 방향 = 진행 방향
  2. lot_drive_node: 지도 길로 차선 바꿈 -> /slot_search/start -> 주차 끝까지 (칸이 다 차면 U 턴 -> 출구)
     상태 관리, 판단 기록 (lot_drive/debug). 스캔·라이다 값은 탐색 노드와 같음 (lidar_model)
- 출발: 지도 start (장면 start). seed 가 있으면 출발을 x, y 각 ±jitter_xy m, 방향 ±jitter_deg deg 안에서
  고르게 흔듦 (같은 seed = 같은 출발). 로봇 (lot_drive) 은 흔든 값을 모르고 지도 start 에 있다고 봄 = 손으로 놓는 실물과 같음
인자: map (sim config 의 지도 파일 이름, 기본 lot_v28_map.yaml), park_type (parallel), row (PAR),
      slot (평가 정답 칸 이름, 비우면 줄의 첫 칸), lead_max, seed (비우면 흔들지 않음), jitter_xy, jitter_deg.
      PASS 인자 (parked, pick, entry_gear, rtf, viewer, lidar_model, drive_model,
      line_margin, ...) 는 준 것만 slot_parallel_sim 으로 넘김 (비우면 그 launch 기본값. 검증 조건 묶음 =
      tools/sim/cases/lot_par.sh)
실행: ros2 launch pinky_wall_parking_maneuver lot_sim.launch.py parked:=1,2 pick:=1 \
          slot:=A entry_gear:=1 \
          lidar_model:=real_c1 drive_model:=real_pinky1 keep_lines:=true \
          line_margin:=0.006 tol_x:=0.005 rtf:=2
      ros2 service call /lot_drive/start std_srvs/srv/Trigger
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import importlib.util  # 시뮬 launch 의 주행 모델 표
import os  # 경로 결합

# --- ROS 2 launch ------------------------------------------------------------------
from ament_index_python.packages import get_package_share_directory  # 패키지 설치 경로
from launch import LaunchDescription  # 실행 구성
from launch.actions import (
    DeclareLaunchArgument,  # 인자
    IncludeLaunchDescription,  # 다른 launch 포함
    OpaqueFunction,  # 인자 값으로 구성
)
from launch.launch_description_sources import (
    PythonLaunchDescriptionSource,  # .launch.py 읽기
)
from launch.substitutions import LaunchConfiguration  # 인자 값 읽기
from launch_ros.actions import Node  # 노드 실행

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lot_map import load_lot  # 지도
from pinky_wall_parking_maneuver.lot_sim_args import (
    jitter,  # 출발 흔들기
    par_case,  # 평행 줄 인자
    perp_case,  # 직각 줄 인자 (3a)
)

OWN = [
    ('map', 'lot_v28_map.yaml'),
    ('park_type', 'parallel'),
    ('row', 'PAR'),
    ('slot', ''),
    ('lead_max', '0.49'),
    ('seed', ''),
    ('jitter_xy', '0.0'),
    ('jitter_deg', '0.0'),
]  # 이 launch 인자
PASS = [
    'parked',
    'pick',
    'entry_gear',
    'rtf',
    'viewer',
    'use_gpu',
    'lidar_model',
    'drive_model',
    'line_margin',
    'tol_x',
    'keep_lines',
    'style',
    'compressed',
    'physics_config',
]  # 준 것만 시뮬 launch 로 (기본값은 거기)


def sim_launch():
    """Return the path and the module of slot_parallel_sim.launch.py (its DRIVES table =
    cmd_vel topic per model).
    """
    path = os.path.join(
        get_package_share_directory('pinky_wall_parking_maneuver'),
        'launch',
        'slot_parallel_sim.launch.py',
    )
    spec = importlib.util.spec_from_file_location('slot_parallel_sim', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return path, mod


def setup(context):
    arg = {
        n: LaunchConfiguration(n).perform(context) for n in [n for n, _ in OWN] + PASS
    }
    path = os.path.join(
        get_package_share_directory('pinky_wall_parking_sim'), 'config', arg['map']
    )
    lot = load_lot(path)
    jit = jitter(arg)  # 출발 흔들기 (seed)
    case = perp_case if arg['row'] in lot.perp else par_case  # 직각 (3a) / 평행
    extra, text = case(lot, arg, jit)
    print(
        f'[lot_sim] map {arg["map"]} {text}, seed {arg["seed"] or "-"} start offset '
        f'({jit[0] * 1000:+.1f}, {jit[1] * 1000:+.1f}) mm {jit[2]:+.2f} deg'
    )
    path_sim, mod = sim_launch()
    model = arg['drive_model'] or dict(mod.SIM_ARGS)['drive_model']  # 비우면 기본
    lidar = arg['lidar_model'] or dict(mod.SIM_ARGS)['lidar_model']
    scan, yaw_off, near = mod.LIDARS[lidar]  # 지도 길 앞 감시 (탐색 노드와 같은 스캔)
    sim = {
        **{n: arg[n] for n in PASS if arg[n]},
        'scene': lot.scene,
        'eval': 'true',
        **extra,
    }
    drive = Node(
        package='pinky_wall_parking_maneuver',
        executable='lot_drive_node',
        name='lot_drive',
        output='screen',
        remappings=[('cmd_vel', mod.DRIVES[model]), ('scan', scan)],
        parameters=[
            {
                'use_sim_time': True,
                'map_file': path,
                'park_type': arg['park_type'],
                'lead_max': float(arg['lead_max']),
                'slot': arg['slot'],  # 줄 이름 (N) 은 ROS 파라미터 YAML 에서 bool
                'laser_yaw_offset_deg': yaw_off,
                'near_correction': near,
            }
        ],
    )
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(path_sim), launch_arguments=sim.items()
        ),
        drive,
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            *[
                DeclareLaunchArgument(name, default_value=value)
                for name, value in OWN + [(n, '') for n in PASS]
            ],
            OpaqueFunction(function=setup),
        ]
    )
