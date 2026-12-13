"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/sim_launch_args.py

시뮬 주차 launch 인자 표

역할: slot_parallel_sim.launch.py (lot_sim 도 포함) 의 인자 기본값 (SIM_ARGS, NODE_ARGS), 라이다·구동
      모델 짝 (LIDARS, DRIVES), 주차 노드·평가기 파라미터 (node_params). (slot_parallel_sim.launch.py
      에서 나눔, 파일 200 줄 규칙)
"""

SIM_ARGS = [
    ('use_gpu', 'true'),
    ('viewer', 'true'),
    ('camera', 'false'),
    ('physics_config', ''),
    ('lidar_model', 'ideal'),  # 시뮬로 넘기는 인자
    ('drive_model', 'ideal'),
    ('parked', ''),
    ('rtf', '1.0'),
]


LIDARS = {
    'ideal': ('/scan', 0.0, False),  # 시뮬 모델 -> (스캔, yaw, 근거리)
    'real_c1': ('/scan_real', -2.2, True),
}  # 짝을 launch 에서 고정


DRIVES = {
    'ideal': 'cmd_vel',
    'real_pinky1': '/cmd_vel_cmd',
}  # 시뮬 모델 -> 노드 명령 토픽


NODE_ARGS = [
    ('scene', 'scene_line_parallel.yaml'),
    ('slot_length', '0.170'),
    ('slot_width', '0.120'),
    ('style', 'multi'),
    ('entry_gear', '-1'),
    ('slot_x', '0.600'),
    ('slot_y', '-0.200'),
    ('start_y', ''),
    ('start_yaw', ''),
    ('keep_lines', 'false'),
    ('tol_x', ''),
    ('eval', 'false'),
    ('search', 'false'),
    ('line_margin', ''),
    ('compressed', 'false'),
    ('pick', '0'),
    ('max_dist', ''),
    ('cruise_v', ''),
    ('start_x', ''),
    ('size_free', 'false'),
    ('slot_yaw', ''),
    ('slot_open_ends', '0'),
    ('park_node', 'slot_parallel'),  # slot_parallel / perp_park (직각, 3 단계)
    ('slot_kind', 'parallel'),  # 평가기 칸 종류 (parallel / perp)
    ('max_align', ''),  # 정렬 횟수 한도 (비우면 노드 기본)
    ('cand_noise_seed', '-1'),  # >= 0 = 칸 후보 실물 잡음 (cand_noise, 학습 비교용)
    ('decider', 'rule'),  # 탐색 확정 판단: rule / policy (학습 정책, search_learn)
    ('policy_file', ''),  # decider policy 의 정책 npz
    ('line_model', ''),  # 선 칸 고르기 모델 onnx (비우면 룰, vision line_model)
    ('approach_deg', ''),  # 탐색: 선 전 칸 쪽 기울기 (비우면 노드 기본, lot = 0)
]  # 노드 / 장면 인자


def node_params(arg, sx, sy, yaw_deg, yaw_off, near):
    """Return the parking node / evaluator parameters: slot (sx, sy, yaw_deg in the
    start frame), launch arguments arg, lidar yaw offset and near correction.

    width goes to the node only for perp slots (parallel keeps the SlotParams default,
    the search sends the measured size).
    """
    perp = arg['slot_kind'] == 'perp'
    return {
        'use_sim_time': True,
        'slot_x': sx,
        'slot_y': sy,
        'slot_yaw_deg': yaw_deg,
        'slot_side': 1,
        'slot_open_ends': int(arg['slot_open_ends'] or 0),  # 평가 정답 (slot_goal 비트)
        'slot_kind': arg['slot_kind'],
        'park_node': arg['park_node'],
        'length': float(arg['slot_length']),
        'style': arg['style'],
        'entry_gear': int(arg['entry_gear']),
        'keep_lines': arg['keep_lines'].lower() == 'true',
        'laser_yaw_offset_deg': yaw_off,
        'near_correction': near,
        **({'width': float(arg['slot_width'])} if perp else {}),
        **({'max_align': int(arg['max_align'])} if arg['max_align'] else {}),
        **({'tol_x': float(arg['tol_x'])} if arg['tol_x'] else {}),
        **({'line_margin': float(arg['line_margin'])} if arg['line_margin'] else {}),
    }
