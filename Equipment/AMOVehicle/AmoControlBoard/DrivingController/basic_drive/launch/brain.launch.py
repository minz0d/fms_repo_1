"""Laptop side of basic driving: vision stack + camera receiver + driving brain.

Run inside the vision team's image (amode_vision_v6 installed) with this folder
and the shared map on PYTHONPATH; scripts/laptop.sh does that.

    ros2 launch launch/brain.launch.py vehicle:=pinky_1 scenario:=F1
"""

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
    'scenario': ('none', 'F1..F5 to start at once, or none and send /amode/mission'),
    'calibration': ('', 'Camera calibration YAML for this robot (640x480)'),
    'lane_backend': ('v4', 'Vision lane backend'),
    'signals': ('auto', 'auto, signal, stop_and_go or sim'),
    'udp_port': ('47000', 'UDP port of the camera stream'),
    'vision': ('true', 'Start the vision stack here'),
    'scan_yaw': ('0.0', 'LiDAR yaw on the robot (rad); pi if mounted backwards'),
    'ai_results': ('true', 'Take traffic lights and speed signs from the AI PC'),
    'ai_port': ('8080', 'HTTP port the AI PC posts /vision/results to'),
    'signal_head': ('TL-W', 'Signal head the light seen by the AI PC stands for'),
}


def node(module: str, params: dict, condition=None) -> ExecuteProcess:
    cmd = ['python3', '-m', f'amode_drive.ros.{module}', '--ros-args']
    for key, value in params.items():
        cmd += ['-p', [f'{key}:=', value]]
    return ExecuteProcess(cmd=cmd, output='screen', name=module, condition=condition)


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
            'odom_topic': '/odom',
            'scan_topic': '/scan',
            'base_frame': 'base_footprint',
            'odom_frame': 'odom',
            'accept_authorized_route': 'true',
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
            vision,
            node('camera_receiver', {'vehicle': v, 'port': Arg('udp_port')}),
            node('stopline_node', {'vehicle': v, 'calibration': Arg('calibration')}),
            node(
                'vision_bridge',
                {'port': Arg('ai_port'), 'head': Arg('signal_head')},
                IfCondition(Arg('ai_results')),
            ),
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
