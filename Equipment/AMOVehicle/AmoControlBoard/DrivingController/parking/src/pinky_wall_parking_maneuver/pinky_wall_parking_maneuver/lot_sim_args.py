"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lot_sim_args.py

주차장 시뮬 launch (lot_sim) 의 줄별 인자 계산

역할: lot_sim.launch.py 가 지도와 인자로 slot_parallel_sim 에 넘길 값 (평가 정답 칸, 칸 크기, 출발 자세) 을 줄 종류별로
      만든다 (lot_sim.launch.py 에서 나눔, 파일 200 줄 규칙). ROS 미사용.
- 평행 줄 (par_case): 출발 = 지도 start (입구), 탐색 켬, 칸 크기 = 지도, max_dist = 탐색 거리, 정답 칸 open ends
- 직각 줄 (perp_case, 3a): 출발 = 그 줄 차로에서 정답 칸과 나란한 자리 (lot_perp.perp_start),
      perp_search true (3b) 면 출발 = 주차장 길이 그 차로에 들어오는 자리
      (lot_perp.search_line), 칸은 탐색이 찾음 (정답 칸은 평가만),
      탐색 끔 (주차 노드가 정답 칸을 파라미터로 받음 = 센서 오차 없는 칸, 3b 에서 탐색으로 바뀜),
      perp_park 노드, 전방 (front) +1 / 후방 (rear) -1, 정렬 (빼었다 다시 넣기) 최대 1 번
- 칸 후보 잡음 seed (noise_seed): cand_noise true 면 crc32(조건 + seed), 아니면 -1 (끔)
- lot_drive 노드 파라미터 (drive_params): 줄 이름 rows 는 launch 가 글자로 고정해 따로 넣음
- 출발 흔들기: seed 가 있으면 x, y 각 ±jitter_xy m, 방향 ±jitter_deg deg 안에서 고르게 (같은 seed = 같은 출발)
실행: 라이브러리 (lot_sim.launch.py)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도
import random  # 출발 흔들기
import zlib  # 잡음 seed (조건 + 회차)

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lot_map import (
    open_ends,  # 이웃 칸 없는 끝 (평가 정답)
    search_span,  # 탐색 거리 한도
    side,  # 칸 쪽
    slot_center,  # 평가 정답 칸
    slot_size,  # 칸 크기
    travel,  # 진행 방향
)
from pinky_wall_parking_maneuver.lot_perp import (
    perp_slot,  # 직각 칸 중심·크기
    perp_start,  # 직각 시험 출발 (3a)
    search_line,  # 직각 탐색 길 (3b)
)
from pinky_wall_parking_maneuver.slot_goal import bits_of  # 칸 끝 -> 비트

GEARS = {'front': 1, 'rear': -1}  # 직각 진입 기어


def jitter(arg):
    """Return the start offset (dx, dy m, dyaw deg) from seed, jitter_xy, jitter_deg."""
    if not arg['seed']:
        return 0.0, 0.0, 0.0
    rng = random.Random(int(arg['seed']))
    dxy, dyaw = float(arg['jitter_xy']), float(arg['jitter_deg'])
    return rng.uniform(-dxy, dxy), rng.uniform(-dxy, dxy), rng.uniform(-dyaw, dyaw)


def noise_seed(arg):
    """Return the candidate-noise seed (-1 = off): crc32 of the case and the run seed,
    so each case and run gets its own noise and a rerun gets the same.
    """
    if arg['cand_noise'].lower() != 'true':
        return -1
    key = f'{arg["parked"]}|{arg["slot"]}|{arg["entry_gear"]}|{arg["seed"]}'
    return zlib.crc32(key.encode())


def start_args(pose, jit):
    """Return start_x, start_y, start_yaw (deg) sim arguments of pose + jitter."""
    return {
        'start_x': f'{pose[0] + jit[0]:.4f}',
        'start_y': f'{pose[1] + jit[1]:.4f}',
        'start_yaw': f'{math.degrees(pose[2]) + jit[2]:.3f}',
    }


def slot_args(x, y, yaw, length, width):
    return {
        'slot_length': f'{length:.4f}',
        'slot_width': f'{width:.4f}',
        'slot_x': f'{x:.4f}',
        'slot_y': f'{y:.4f}',
        'slot_yaw': f'{math.degrees(yaw):.3f}',
    }


def par_case(lot, arg, jit):
    """Return (sim args, log text) for a parallel row (stage 1, 2)."""
    row = lot.rows[arg['row']]
    yaw = lot.start[2]
    if side(row, travel(row, yaw)) != 1:  # slot_parallel_sim 은 오른쪽 칸 고정
        raise ValueError(f'row {row.name}: parallel slots on the left not supported')
    length, width = slot_size(row, travel(row, yaw))
    name = arg['slot'] or row.slots[0]  # 평가 정답 칸
    sx, sy, syaw = slot_center(row, yaw, name)
    args = {
        **slot_args(sx, sy, syaw, length, width),
        'search': 'true',
        'slot_open_ends': str(bits_of(open_ends(row, name))),
        'max_dist': f'{search_span(row, yaw, float(arg["lead_max"])):.4f}',
        'approach_deg': '0.0',  # 지도 길 (ENTER) 이 이미 차선 옆에 세움 -> 탐색은 안 기움
        **start_args(lot.start, jit),
    }
    return args, (
        f'row {row.name} slots {row.slots} ({length:.3f} x {width:.3f}), truth '
        f'{name} ({sx:.3f}, {sy:.3f}) open ends {open_ends(row, name)}'
    )


def perp_case(lot, arg, jit):
    """Return (sim args, log text) for a perpendicular row (stage 3a, truth slot)."""
    row = lot.perp[arg['row']]
    if arg['park_type'] not in GEARS:
        raise ValueError(f'row {row.name}: park_type must be one of {sorted(GEARS)}')
    name = arg['slot'] or next(s for s in row.slots if s != '-')
    x, y, yaw, depth, width = perp_slot(row, name)
    find = (
        arg.get('perp_search', 'false').lower() == 'true'
    )  # 3b: 차로 들어오는 자리에서 출발, 칸 찾기
    start = search_line(lot, row, 0.0)[0] if find else perp_start(row, name)
    args = {
        **slot_args(x, y, yaw, depth, width),
        'search': 'perp' if find else 'false',
        'park_node': 'perp_park',
        'slot_kind': 'perp',
        'entry_gear': str(GEARS[arg['park_type']]),
        'max_align': '1',
        **start_args(start, jit),
    }
    return args, (
        f'row {row.name} (perp{", search" if find else ""}) truth {name} '
        f'({x:.3f}, {y:.3f}, '
        f'{math.degrees(yaw):.0f} deg) {depth:.3f} x {width:.3f}, {arg["park_type"]}'
    )


def drive_params(arg, path, extra, yaw_off, near):
    """Return the lot_drive node parameters (all but rows) from the launch args."""
    return {
        'use_sim_time': True,
        'map_file': path,
        'park_type': arg['park_type'],
        'lead_max': float(arg['lead_max']),
        'entry_back': float(arg['entry_back']),
        'arrow_fix': arg['arrows'].lower() == 'fix',
        'center': arg['center'].lower() == 'true',
        'slot': arg['slot'],  # 줄 이름 (N) 은 ROS 파라미터 YAML 에서 bool
        'perp_search': extra.get('search') == 'perp',
        'laser_yaw_offset_deg': yaw_off,
        'near_correction': near,
    }
