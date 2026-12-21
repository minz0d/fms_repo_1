"""Laptop side of basic driving: vision stack + camera receiver + driving brain.

Run inside the vision team's image (amode_vision_v6 installed) with this folder
and the shared map on PYTHONPATH; scripts/laptop.sh does that.

    ros2 launch /opt/amode_final/g3_vision.launch.py vehicle:=pinky_1 scenario:=none
"""

import os

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as Arg
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

ARGS = {
    'vehicle': ('pinky_1', 'Vehicle name; the vision stack runs in /<vehicle>/v6'),
    'scenario': ('none', 'Use none. A new RViz goal is required.'),
    'calibration': ('', 'Camera calibration YAML for this robot (640x480)'),
    'lane_backend': ('v4', 'Vision lane backend'),
    'signals': ('auto', 'auto, signal, stop_and_go or sim'),
    'udp_port': ('47000', 'UDP port of the camera stream'),
    'vision': ('true', 'Start the vision stack here'),
    'scan_yaw': ('0.0', 'LiDAR yaw on the robot (rad); pi if mounted backwards'),
}


# AMODE_FMS_EKF=1: the G3 processes read the fused odometry (odom_ekf.py) as /odom.
EKF = os.environ.get('AMODE_FMS_EKF') == '1'
ODOM = '/odom_ekf' if EKF else '/odom'


def node(module: str, params: dict) -> ExecuteProcess:
    cmd = ['python3', '-m', f'amode_drive.ros.{module}', '--ros-args']
    if EKF and module in ('brain_node', 'stopline_node'):
        cmd += ['-r', '/odom:=/odom_ekf']
    if module == 'brain_node':
        # Match the UDP-only AMCL/guard check. Raw camera images never enter
        # this process. The vision workers share the larger SHM profile.
        cmd = ['env', '-u', 'FASTDDS_DEFAULT_PROFILES_FILE',
               '-u', 'FASTRTPS_DEFAULT_PROFILES_FILE',
               'FASTDDS_BUILTIN_TRANSPORTS=UDPv4'] + cmd
    for key, value in params.items():
        cmd += ['-p', [f'{key}:=', value]]
    return ExecuteProcess(cmd=cmd, output='screen', name=module)


def generate_launch_description() -> LaunchDescription:
    v = Arg('vehicle')
    vision = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare('amode_vision_v6'), 'launch', 'vision_v6.launch.py']
            )
        ),
        launch_arguments={
            'vehicle': v,
            'calibration': Arg('calibration'),
            'lane_backend': Arg('lane_backend'),
            'odom_topic': ODOM,
            'scan_topic': '/scan',
            'base_frame': 'base_footprint',
            'odom_frame': 'odom',
            'accept_authorized_route': 'false',
            'start_path_controller': 'false',  # The brain drives.
            'start_motor_guard': 'false',
        }.items(),
        condition=IfCondition(Arg('vision')),
    )
    return LaunchDescription(
        [
            *(
                DeclareLaunchArgument(k, default_value=d, description=h)
                for k, (d, h) in ARGS.items()
            ),  # fmt: skip
            *(
                [
                    ExecuteProcess(
                        cmd=['env', '-u', 'FASTDDS_DEFAULT_PROFILES_FILE',
                             '-u', 'FASTRTPS_DEFAULT_PROFILES_FILE',
                             'FASTDDS_BUILTIN_TRANSPORTS=UDPv4', 'python3', '-BPu',
                             '/opt/amode_final/odom_ekf.py'],  # As the brain.
                        output='screen',
                        name='odom_ekf',
                    )
                ]
                if EKF
                else []
            ),
            vision,
            node('camera_receiver', {'vehicle': v, 'port': Arg('udp_port')}),
            node('stopline_node', {'vehicle': v, 'calibration': Arg('calibration')}),
            node(
                'brain_node',
                {
                    'vehicle': v,
                    'scenario': Arg('scenario'),
                    'signals': Arg('signals'),
                    'scan_yaw': Arg('scan_yaw'),
                },
            ),
        ]
    )
