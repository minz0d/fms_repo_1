"""Start only unowned sensors and release owned children on operator exit."""

import os
import signal
import subprocess
import sys
from pathlib import Path
from time import monotonic

from settings import CAMERA as CAMERA_TOPIC
from settings import NS, ROBOT
from settings import SCAN as SCAN_TOPIC

ROOT = Path(__file__).resolve().parent
SENSORS = {
    CAMERA_TOPIC: 'sensor_msgs/msg/CompressedImage',
    SCAN_TOPIC: 'sensor_msgs/msg/LaserScan',
}
VELOCITY_TOPICS = (
    '/amode_trial/continuous/cmd_vel',
    '/amode/cmd_vel',
    '/cmd_vel',
    '/pinky/cmd_vel',
    '/pinky/cmd_vel_unstamped',
    NS + '/cmd_vel',
)


def sensor_graph(timeout_s=2.5):
    import rclpy

    rclpy.init(args=[])
    node = rclpy.create_node('autodrive_preflight')
    try:
        end = monotonic() + timeout_s
        found = {}
        conflicts = []
        while monotonic() < end:
            found = {
                topic: sum(
                    item.topic_type == expected
                    for item in node.get_publishers_info_by_topic(topic)
                )
                for topic, expected in SENSORS.items()
            }
            conflicts = [
                topic for topic in VELOCITY_TOPICS if node.count_publishers(topic)
            ]
            if all(count == 1 for count in found.values()) and not conflicts:
                break
            rclpy.spin_once(node, timeout_sec=0.10)
        return {
            'ready': all(count == 1 for count in found.values()) and not conflicts,
            'sensor_publishers': found,
            'existing_velocity_publishers': conflicts,
        }
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def missing_accessories(graph):
    """Build local commands only for devices that have no existing owner."""
    publishers = graph['sensor_publishers']
    if graph['existing_velocity_publishers'] or any(
        count > 1 for count in publishers.values()
    ):
        raise RuntimeError('Conflicting ROS publishers')
    commands = []
    if publishers[CAMERA_TOPIC] == 0:
        for name in ('rpicam-vid', 'rpicam-still', 'libcamera-vid', 'libcamera-still'):
            proc = subprocess.run(
                ['pgrep', '-x', name], stdout=subprocess.DEVNULL, check=False
            )
            if proc.returncode != 1:
                raise RuntimeError(
                    f'Camera is already in use or could not be checked ({name})'
                )
        camera_home = Path.home() / 'amode_vision_preview_20261210'
        if not (camera_home / 'amo_camera_streamer/ros_publisher.py').is_file():
            raise RuntimeError('Existing camera streamer is missing on this robot')
        camera = [
            sys.executable,
            '-B',
            '-m',
            'amo_camera_streamer.ros_publisher',
            '--robot-id',
            ROBOT,
        ]
        commands.append((camera, camera_home))
    if publishers[SCAN_TOPIC] == 0:
        port = Path('/dev/ttyAMA0')
        lidar_setup = Path.home() / 'pinky_pro/install/setup.bash'
        if not port.exists() or not lidar_setup.is_file():
            raise RuntimeError('Existing Pinky C1 LiDAR device or driver is missing')
        owner = subprocess.run(['fuser', str(port)], capture_output=True, check=False)
        if owner.returncode != 1 or owner.stdout or owner.stderr:
            raise RuntimeError(
                'The native LiDAR port is in use or ownership could not be verified'
            )
        lidar = [
            'bash',
            '-c',
            'source "$1" && shift && exec "$@"',
            'autodrive-lidar',
            str(lidar_setup),
            'ros2',
            'launch',
            'sllidar_ros2',
            'sllidar_c1_launch.py',
            'serial_port:=/dev/ttyAMA0',
            'frame_id:=rplidar_link',
            'inverted:=false',
            'angle_compensate:=true',
            'scan_mode:=DenseBoost',
        ]
        commands.append((lidar, ROOT))
    return commands


def stop_accessory(process):
    if process.poll() is not None:
        return
    os.killpg(process.pid, signal.SIGINT)
    try:
        process.wait(timeout=4)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        process.wait(timeout=4)
