"""ROS parameters of the driving brain node, with their defaults."""

PARAMS = {
    'vehicle': 'pinky_1',
    'scenario': 'none',  # F1..F5 to start at once; none: wait for a command.
    'map_json': '',  # Empty: build the F-17 map from the amode_map package.
    'odom_topic': '/odom',
    'scan_topic': '/scan',
    'lane_topic': '',  # Default /<vehicle>/v6/planning/local_path
    'odom_frame': 'odom',
    'base_frame': 'base_footprint',
    'signals': 'auto',  # auto, signal, stop_and_go, sim
    'signals_topic': '/amode/signals',
    'cmd_topic': '/amode/cmd_vel',
    'scan_x': 0.0,
    'scan_y': 0.0,
    'scan_yaw': 0.0,
    'rate_hz': 20.0,
}
