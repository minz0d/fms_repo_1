"""src/pinky_wall_parking_sim/launch/scene_sim.launch.py - 장면 YAML 로 핑키 MuJoCo 시뮬 실행

실행 구성: docs/scene_sim.launch.md 참고.
실행: ros2 launch pinky_wall_parking_sim scene_sim.launch.py
      ros2 launch pinky_wall_parking_sim scene_sim.launch.py scene:=/path/to/scene.yaml
          camera:=false
      ros2 launch pinky_wall_parking_sim scene_sim.launch.py camera:=true
          physics_config:=mujoco_real_camera.yaml
      ros2 launch pinky_wall_parking_sim scene_sim.launch.py scene:=/path/to/scene.yaml
          start_y:=-0.040
      ros2 launch pinky_wall_parking_sim scene_sim.launch.py lidar_model:=real_c1
      ros2 launch pinky_wall_parking_sim scene_sim.launch.py drive_model:=real_pinky1
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도 변환
import os  # 경로 결합
from pathlib import Path  # 월드 저장 폴더

# --- ROS 2 launch ------------------------------------------------------------------
from ament_index_python.packages import get_package_share_directory  # 패키지 설치 경로
from launch import LaunchDescription  # 실행 구성
from launch.actions import (
    DeclareLaunchArgument,  # 인자
    IncludeLaunchDescription,  # 다른 launch 포함
    OpaqueFunction,  # 실행 시 계산
)
from launch.launch_description_sources import (
    PythonLaunchDescriptionSource,  # .launch.py 읽기
)
from launch.substitutions import LaunchConfiguration  # 인자 값 읽기
from launch_ros.actions import Node  # 노드 실행
from pinky_mujoco.description import expand_urdf  # 핑키 xacro 펼치기

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_sim.scene_world import (
    keep_parked,  # 세워 둘 핑키 고르기
    load_scene,  # 장면 YAML
    scene_poses,  # 세워 둔 핑키 월드 자세
    write_scene_world,  # SDF 저장
)

WORLD_DIR = Path.home() / '.cache' / 'pinky_wall_parking'  # 월드 저장 폴더
SCENE = os.path.join(
    get_package_share_directory('pinky_wall_parking_sim'),
    'config',
    'scene_parallel_two.yaml',
)
CONFIG = os.path.join(get_package_share_directory('pinky_wall_parking_sim'), 'config')
LIDARS = {'ideal': '', 'real_c1': 'lidar_real_c1.yaml'}  # 라이다 모델 -> 특성 파일
DRIVES = {
    'ideal': '',
    'real_pinky1': 'drive_real_pinky1.yaml',
}  # 주행 모델 -> 지연 파일
ARGS = [
    ('scene', SCENE),
    ('use_gpu', 'true'),
    ('viewer', 'true'),
    ('camera', 'false'),
    ('physics_config', ''),
    ('start_y', ''),
    ('start_yaw', ''),
    ('lidar_model', 'ideal'),
    ('drive_model', 'ideal'),
    ('parked', ''),
    ('start_x', ''),
    ('rtf', '1.0'),
]


def setup(context):
    scene = load_scene(LaunchConfiguration('scene').perform(context))
    scene = keep_parked(scene, LaunchConfiguration('parked').perform(context))
    start_x = LaunchConfiguration('start_x').perform(context)  # 비우면 YAML 그대로
    if start_x:
        scene.setdefault('start', {})['x'] = float(start_x)
    start_y = LaunchConfiguration('start_y').perform(context)  # 비우면 YAML 그대로
    if start_y:
        scene.setdefault('start', {})['y'] = float(start_y)
    start_yaw = LaunchConfiguration('start_yaw').perform(context)  # 비우면 YAML 그대로
    if start_yaw:
        scene.setdefault('start', {})['yaw_deg'] = float(start_yaw)
    name = scene.get('name', 'scene')
    world = write_scene_world(
        WORLD_DIR / f'scene_{name}.world',
        scene,
        expand_urdf() if scene.get('parked') else None,
    )
    _, parked = scene_poses(scene)
    print(
        f'[pinky_wall_parking_sim] scene {name}: boxes '
        f'{len(scene.get("boxes", []))}, parked '
        + ', '.join(
            f'({x:.3f}, {y:.3f}, {math.degrees(yaw):.1f} deg)' for x, y, yaw in parked
        )
        + f', start x {scene.get("start", {}).get("x", 0.0):.3f} y '
        f'{scene.get("start", {}).get("y", 0.0):.3f}'
        + f' yaw {scene.get("start", {}).get("yaw_deg", 0.0):.1f} deg, world={world}'
    )
    pinky = os.path.join(
        get_package_share_directory('pinky_mujoco'), 'launch', 'launch_sim.launch.py'
    )
    args = {
        'world': str(world),
        **{k: LaunchConfiguration(k) for k in ('use_gpu', 'viewer', 'camera', 'rtf')},
    }
    cfg = LaunchConfiguration('physics_config').perform(
        context
    )  # 비우면 포크 기본 설정
    if cfg and not os.path.isabs(cfg):  # 이름만 주면 이 패키지 config/
        cfg = os.path.join(CONFIG, cfg)
    if cfg and not os.path.isfile(cfg):  # 오타를 launch 시작 때 알림
        raise FileNotFoundError(f'physics_config not found: {cfg}')
    args['physics_config'] = cfg
    tfs = []
    if parked:  # 평가용 정답 위치: 핑키 수와 무관하게 노드 하나 (parked_tf_node 머리말)
        tfs.append(
            Node(
                package='pinky_wall_parking_sim',
                executable='parked_tf_node',
                name='parked_tf',
                parameters=[{'poses': [float(v) for pose in parked for v in pose]}],
            )
        )
    lidar = LaunchConfiguration('lidar_model').perform(context)
    if lidar not in LIDARS:  # 오타를 launch 시작 때 알림
        raise ValueError(f'lidar_model must be one of {sorted(LIDARS)}: {lidar}')
    if LIDARS[lidar]:
        tfs.append(
            Node(
                package='pinky_wall_parking_sim',
                executable='scan_realism_node',
                name='scan_realism',
                output='screen',
                parameters=[
                    os.path.join(CONFIG, LIDARS[lidar]),
                    {'use_sim_time': True},
                ],
                remappings=[('scan_in', '/scan'), ('scan_out', '/scan_real')],
            )
        )
    drive = LaunchConfiguration('drive_model').perform(context)
    if drive not in DRIVES:  # 오타를 launch 시작 때 알림
        raise ValueError(f'drive_model must be one of {sorted(DRIVES)}: {drive}')
    if DRIVES[drive]:
        tfs.append(
            Node(
                package='pinky_wall_parking_sim',
                executable='drive_lag_node',
                name='drive_lag',
                output='screen',
                parameters=[
                    os.path.join(CONFIG, DRIVES[drive]),
                    {'use_sim_time': True},
                ],
                remappings=[('cmd_in', '/cmd_vel_cmd'), ('cmd_out', '/cmd_vel')],
            )
        )
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(pinky), launch_arguments=args.items()
        ),
        *tfs,
    ]


# ==================================================================================
# launch 구성
# ==================================================================================
def generate_launch_description():
    return LaunchDescription(
        [
            *[DeclareLaunchArgument(name, default_value=value) for name, value in ARGS],
            OpaqueFunction(function=setup),
        ]
    )
