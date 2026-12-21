"""Show the final SLAM survey, registered road markings and RViz goal tools."""
from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def map_server(name, topic, yaml_file):
    return Node(
        package='nav2_map_server',
        executable='map_server',
        name=name,
        parameters=[{
            'yaml_filename': ParameterValue(str(yaml_file), value_type=str),
            'topic_name': topic,
            'frame_id': 'map',
            'use_sim_time': False,
        }],
        output='screen',
    )


def display(context):
    directory = Path(__file__).resolve().parent
    overlay = Path(LaunchConfiguration('lane_yaml').perform(context)).resolve(strict=True)
    print_view = overlay == directory / 'print_board.yaml'
    maps = [('final_lane_overlay_server', '/final_lane_overlay', overlay)]
    if print_view:
        maps.append(('final_slam_reference_server', '/final_slam_reference',
                     directory / 'slam_reference' / 'map_clean.yaml'))
    manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='final_lane_overlay_lifecycle',
        parameters=[{'autostart': True, 'node_names': [name for name, _, _ in maps]}],
        output='screen',
    )
    rviz = Node(
        package='rviz2', executable='rviz2', name='final_lane_view',
        arguments=['-d', str(directory / ('print_board.rviz' if print_view else 'final_lanes.rviz'))],
        output='screen',
    )
    processes = [
        RegisterEventHandler(OnProcessExit(
            target_action=rviz,
            on_exit=[EmitEvent(event=Shutdown(reason='Lane overlay window closed'))],
        )),
        *(map_server(*item) for item in maps), manager, rviz,
    ]
    if print_view:
        processes.append(ExecuteProcess(
            cmd=[sys.executable, '-B', str(directory / 'print_markings.py')], output='screen',
        ))
    return processes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('lane_yaml', default_value=str(Path(__file__).with_name('print_board.yaml'))),
        OpaqueFunction(function=display),
    ])
