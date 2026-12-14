"""src/pinky_wall_parking_maneuver/launch/lot_sim.launch.py

시뮬 주차장 주행 (입구 -> 칸 탐색 -> 주차) 실행

실행 구성:
  1. slot_parallel_sim.launch.py (시뮬 + 탐색 + 주차 + 평가) 를 지도 값 (장면, 칸 길이·폭,
     max_dist = lead_max + 줄 길이, 평가 정답 칸 = slot 인자의 중심, 칸 방향 = 진행 방향) 으로 포함
  2. lot_drive_node: 지도 길로 차선 바꿈 -> /slot_search/start -> 주차 끝까지 (칸이 다 차면
     U 턴 -> 출구), 판단 기록 (lot_drive/debug). 스캔·라이다 값은 탐색 노드와 같음 (lidar_model)
  3. (직각 줄, perp_search:=true = 3b) perp_search_node: 줄 앞 차로를 달리는 동안 칸 찾기
  4. (rows:=N,PAR,P = 줄 선택 룰, lot_rows) 평행·직각 탐색과 주차 노드를 모두 띄움 (lot_sim_rows):
     직각 줄에 빈 칸이 출발 때 라이다에 보이면 그 줄, 아니면 다음 줄, 다 차면 U 턴 뒤 줄 -> 출구.
     park_type = 직각 진입 (front / rear), entry_gear = 평행 진입, slot = 평가 정답 칸
- 출발: 지도 start. seed 가 있으면 x, y 각 ±jitter_xy m, 방향 ±jitter_deg deg 안에서 고르게 흔듦
  (같은 seed = 같은 출발). 로봇은 흔든 값을 모르고 지도 start 에 있다고 봄 = 손으로 놓는 실물
인자: map (기본 lot_v28_map.yaml), park_type, row (PAR), slot (평가 정답 칸, 비우면 줄의 첫 칸),
      lead_max, seed, jitter_xy, jitter_deg, perp_search (true = 직각 칸 카메라 탐색 3b),
      rows, cand_noise (true = 칸 후보 실물 잡음, 난수 = crc32(조건 + seed), lot_par_noisy.sh).
      PASS 인자 (decider, policy_file, line_model, parked, pick, entry_gear, ...) 는 준 것만
      slot_parallel_sim 으로 넘김 (비우면 그 launch 기본값. 조건 묶음 = tools/sim/cases/lot_par.sh)
실행: ros2 launch pinky_wall_parking_maneuver lot_sim.launch.py parked:=1,2 pick:=1 \
          slot:=A entry_gear:=1 lidar_model:=real_c1 drive_model:=real_pinky1 \
          keep_lines:=true line_margin:=0.006 tol_x:=0.005 rtf:=2
      ros2 service call /lot_drive/start std_srvs/srv/Trigger
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import importlib.util  # 시뮬 launch 의 주행 모델 표
import os  # 경로 결합
import zlib  # 잡음 seed (조건 + 회차)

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
from launch_ros.parameter_descriptions import ParameterValue  # 글자 파라미터 고정

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lot_map import load_lot  # 지도
from pinky_wall_parking_maneuver.lot_sim_args import (
    jitter,  # 출발 흔들기
    par_case,  # 평행 줄 인자
    perp_case,  # 직각 줄 인자 (3a)
)
from pinky_wall_parking_maneuver.lot_sim_rows import (
    more_nodes,  # 3b 탐색, 줄 선택 룰 추가 노드
    rows_case,  # 줄 선택 룰 인자
)

OWN = [
    ('map', 'lot_v28_map.yaml'),
    ('park_type', 'parallel'),
    ('row', 'PAR'),
    ('slot', ''),
    ('perp_search', 'false'),
    ('rows', ''),
    ('lead_max', '0.49'),
    ('seed', ''),
    ('jitter_xy', '0.0'),
    ('jitter_deg', '0.0'),
    ('cand_noise', 'false'),  # true = 칸 후보 실물 잡음 (조건 + seed 로 난수)
]  # 이 launch 인자
PASS = [
    'decider',
    'policy_file',
    'line_model',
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


def noise_seed(arg):
    """Return the candidate-noise seed (-1 = off): crc32 of the case and the run seed,
    so each case and run gets its own noise and a rerun gets the same.
    """
    if arg['cand_noise'].lower() != 'true':
        return -1
    key = f'{arg["parked"]}|{arg["slot"]}|{arg["entry_gear"]}|{arg["seed"]}'
    return zlib.crc32(key.encode())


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
    extra, text = (rows_case if arg['rows'].strip() else case)(lot, arg, jit)
    print(
        f'[lot_sim] map {arg["map"]} {text}, seed {arg["seed"] or "-"} start offset '
        f'({jit[0] * 1000:+.1f}, {jit[1] * 1000:+.1f}) mm {jit[2]:+.2f} deg, '
        f'cand noise {arg["cand_noise"]}'
        + (f' seed {noise_seed(arg)}' if noise_seed(arg) >= 0 else '')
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
    sim['cand_noise_seed'] = str(noise_seed(arg))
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
                'perp_search': extra.get('search') == 'perp',
                # 줄 선택 룰 (준 때만. 글자로 고정: N 한 글자는 YAML 에서 bool)
                **(
                    {'rows': ParameterValue(arg['rows'], value_type=str)}
                    if arg['rows']
                    else {}
                ),
                'laser_yaw_offset_deg': yaw_off,
                'near_correction': near,
            }
        ],
    )
    find = [  # 3b 탐색, 줄 선택 룰 (rows) 의 추가 탐색·주차 노드 (lot_sim_rows)
        Node(
            package='pinky_wall_parking_maneuver',
            executable=exe,
            name=name,
            output='screen',
            remappings=[('cmd_vel', mod.DRIVES[model]), ('scan', scan), *rename],
            parameters=[params],
        )
        for exe, name, rename, params in more_nodes(lot, arg, extra, yaw_off, near)
    ]
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(path_sim), launch_arguments=sim.items()
        ),
        drive,
        *find,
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
