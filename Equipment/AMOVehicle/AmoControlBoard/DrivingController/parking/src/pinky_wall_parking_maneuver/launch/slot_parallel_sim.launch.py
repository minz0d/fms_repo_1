"""src/pinky_wall_parking_maneuver/launch/slot_parallel_sim.launch.py - 시뮬 라인 평행 칸 주차 실행

실행 구성:
  1. 시뮬 (pinky_wall_parking_sim/scene_sim.launch.py): scene (기본 scene_line_parallel.yaml
     = 170 mm 칸, scene_line_parallel_230.yaml = 230 mm 칸. 칸 3 개, 앞뒤 칸에 핑키)
  2. slot_parallel_node: 정지 관측 (라이다 퍼크 -> 이웃 OBB) -> 칸 경로 계획 -> 차량식 추종 -> 마무리 정렬
  3. (search:=true) slot_search_node: 칸 위치 모름 -> 차선 따라 직진, 카메라 칸 선 + 라이다 앞뒤 차로 칸 확정
     -> slot_parallel/goal -> 2 가 바로 주차. 카메라 켬 (camera true, physics_config 비우면
     mujoco_real_camera.yaml). 2 의 slot_x / slot_y 는 이때 평가 (eval) 의 정답 칸으로만 쓰임
- 모두 use_sim_time (시뮬 /clock). 칸 위치 = 장면의 가운데 칸 (장면 좌표 (slot_x, slot_y), 0 deg, 차선 = 칸
  왼쪽)
- 칸 밖 계획 범위 = 주차 노드가 칸 기준으로 정함 (slot_parallel.plan_area, 판 크기 안 씀)
- start_y: 로봇 출발 y (장면 좌표, 비우면 0 = 장면 YAML 의 start). 노드에는 출발 (odom 원점) 기준으로 바꿔
  slot_y - start_y 를 넘김 (두 라인 장면 모두 YAML start = 원점)
- start_yaw: 로봇 출발 방향 (deg, 장면 좌표, + = 왼쪽, 비우면 0). 노드에는 출발 기준 칸 자세 (위치를 -start_yaw 회전,
  slot_yaw_deg = -start_yaw) 를 넘김
인자: docs/slot_parallel_sim.launch.md 참고.
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 출발 방향 회전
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
from pinky_wall_parking_maneuver.sim_launch_args import (
    DRIVES,
    LIDARS,
    NODE_ARGS,
    SIM_ARGS,
    node_params,  # 주차 노드 파라미터
)


def setup(context):
    arg = {n: LaunchConfiguration(n).perform(context) for n, _ in NODE_ARGS}  # 인자 값
    sim_share = get_package_share_directory('pinky_wall_parking_sim')
    lidar = LaunchConfiguration('lidar_model').perform(context)
    if lidar not in LIDARS:  # 오타를 launch 시작 때 알림
        raise ValueError(f'lidar_model must be one of {sorted(LIDARS)}: {lidar}')
    scan, yaw_off, near = LIDARS[lidar]
    drive = LaunchConfiguration('drive_model').perform(context)
    if drive not in DRIVES:
        raise ValueError(f'drive_model must be one of {sorted(DRIVES)}: {drive}')
    remaps = [('scan', scan), ('cmd_vel', DRIVES[drive])]  # 스캔, 속도 명령 토픽
    # 출발 위치 (장면 좌표)
    dx = float(arg['start_x'] or 0.0)
    dy = float(arg['start_y'] or 0.0)
    yaw = math.radians(float(arg['start_yaw'] or 0.0))  # 출발 방향 (장면 좌표)
    c, s = math.cos(yaw), math.sin(yaw)

    def to_start(x, y):  # 장면 좌표 -> 출발 (odom) 기준
        return c * (x - dx) + s * (y - dy), -s * (x - dx) + c * (y - dy)

    sx, sy = to_start(float(arg['slot_x']), float(arg['slot_y']))
    sim_args = {
        'scene': os.path.join(sim_share, 'config', arg['scene']),
        'start_x': arg['start_x'],
        'start_y': arg['start_y'],
        'start_yaw': arg['start_yaw'],
        **{n: LaunchConfiguration(n) for n, _ in SIM_ARGS},
    }
    search = (
        arg['search'].lower() == 'true'
    )  # perp = 3b (lot_sim 이 perp_search 를 띄움)
    if search or arg['search'].lower() == 'perp':  # 칸 찾기 = 카메라 필요
        cfg = LaunchConfiguration('physics_config').perform(context)
        sim_args.update(camera='true', physics_config=cfg or 'mujoco_real_camera.yaml')
    slot_yaw = float(arg['slot_yaw'] or 0.0)  # 칸 방향 (장면 좌표 deg)
    params = node_params(
        arg, sx, sy, slot_yaw - math.degrees(yaw), yaw_off, near
    )  # 주차 노드·평가기 (비운 값은 SlotParams 기본)
    ev = (
        [
            Node(
                package='pinky_wall_parking_maneuver',
                executable='slot_parallel_eval',
                name='slot_parallel_eval',
                output='screen',
                parameters=[params],
            )
        ]
        if arg['eval'].lower() == 'true'
        else []
    )
    jpeg = search and arg['compressed'].lower() == 'true'  # 압축 영상으로 탐색
    ev += (
        [
            Node(
                package='pinky_wall_parking_maneuver',
                executable='slot_search_node',
                name='slot_search',
                output='screen',
                remappings=remaps,
                parameters=[
                    {
                        'use_sim_time': True,
                        'slot_side': 1,
                        'laser_yaw_offset_deg': yaw_off,
                        'near_correction': near,
                        'compressed': jpeg,
                        'image_topic': 'camera/image_raw/compressed'
                        if jpeg
                        else 'camera/image_raw',
                        'slot_length': float(arg['slot_length']),
                        'slot_width': float(arg['slot_width']),
                        'pick': int(arg['pick']),
                        'size_free': arg['size_free'].lower() == 'true',
                        'cand_noise_seed': int(arg['cand_noise_seed']),
                        'decider': arg['decider'],
                        'policy_file': arg['policy_file'],
                        'line_model': arg['line_model'],
                        **(
                            {'max_dist': float(arg['max_dist'])}
                            if arg['max_dist']
                            else {}
                        ),
                        **(
                            {'approach_deg': float(arg['approach_deg'])}
                            if arg['approach_deg']
                            else {}
                        ),
                        **(
                            {'cruise_v': float(arg['cruise_v'])}
                            if arg['cruise_v']
                            else {}
                        ),
                    }
                ],
            )
        ]
        if search
        else []
    )
    ev += (
        [
            Node(
                package='image_transport',
                executable='republish',
                name='camera_compress',
                parameters=[
                    {
                        'in_transport': 'raw',
                        'out_transport': 'compressed',
                        'use_sim_time': True,
                    }
                ],
                remappings=[
                    ('in', 'camera/image_raw'),
                    ('out/compressed', 'camera/image_raw/compressed'),
                ],
            )
        ]
        if jpeg
        else []
    )
    return [
        *ev,
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(sim_share, 'launch', 'scene_sim.launch.py')
            ),
            launch_arguments=sim_args.items(),
        ),
        Node(
            package='pinky_wall_parking_maneuver',
            executable=f'{arg["park_node"]}_node',  # slot_parallel / perp_park
            name=arg['park_node'],
            output='screen',
            parameters=[params],
            remappings=remaps,
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            *[
                DeclareLaunchArgument(name, default_value=value)
                for name, value in SIM_ARGS + NODE_ARGS
            ],
            OpaqueFunction(function=setup),
        ]
    )
