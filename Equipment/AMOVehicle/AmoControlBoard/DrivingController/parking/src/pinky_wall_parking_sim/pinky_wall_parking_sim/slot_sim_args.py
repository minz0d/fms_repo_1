"""src/pinky_wall_parking_sim/pinky_wall_parking_sim/slot_sim_args.py

slot_sim.launch.py 인자 표

역할: slot_sim.launch.py 의 인자 (이름, 기본값, 설명). 기본값 None = launch 가 채움 (physics_config = 실물
      카메라 설정 파일). (slot_sim.launch.py 에서 나눔, 파일 200 줄 규칙)
"""

ARGS = (
    ('slot_width', '150', 'Slot inner width in mm (0 < w <= 190)'),
    ('side_gap', '50', 'Gap between slot left wall and side room wall in mm'),
    (
        'start_dist',
        '',
        'Robot base distance out of the slot entrance in mm (empty: original)',
    ),
    ('start_lat', '0', 'Robot lateral offset from slot axis in mm'),
    ('start_yaw', '0', 'Robot yaw in deg (0: rear faces the slot)'),
    ('use_gpu', 'true', 'true: hardware OpenGL. false: Mesa software rendering'),
    ('viewer', 'true', 'Open the MuJoCo viewer window'),
    ('camera', 'true', 'Publish /camera/image_raw'),
    ('physics_config', None, 'MuJoCo settings YAML (empty: pinky default mujoco.yaml)'),
    (
        'mouth_width',
        '',
        'Slot width at the entrance in mm (empty: slot_width, parallel walls)',
    ),
    (
        'side_end',
        '',
        'Room side wall end past the entrance line in mm (empty: board end)',
    ),
    (
        'cam_tilt_deg',
        '8',
        'Camera tilt down in deg (real Pinky estimate before calibration)',
    ),
    (
        'lidar_model',
        'ideal',
        'ideal: /scan as is. real_c1: also /scan_real with real RPLIDAR C1 traits',
    ),
)
