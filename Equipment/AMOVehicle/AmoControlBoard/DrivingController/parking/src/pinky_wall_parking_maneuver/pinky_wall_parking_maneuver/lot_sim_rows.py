"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lot_sim_rows.py

주차장 시뮬 launch (lot_sim) 의 줄 선택 룰 (rows) 인자와 추가 노드 계산

역할: rows (예 N,PAR,P) 를 주면 한 실행에서 평행·직각 줄을 모두 볼 수 있어야 하므로, lot_sim.launch.py 가
      띄울 노드 목록을 만든다 (lot_sim.launch.py 에서 나눔, 파일 200 줄 규칙). ROS 미사용.
- rows_case: 시뮬 인자. 평가 정답 칸 (slot) 이 직각 줄이면 직각 (perp_case), 아니면 평행 (par_case)
  으로 평가·주차 노드를 정하고, 출발은 늘 지도 start (입구)
- more_nodes: 추가 노드 (실행 파일, 이름, 이름 바꿈, 파라미터). 직각 줄마다 perp_search_<줄>
  (칸 쪽이 줄마다 달라 노드를 나눔, 토픽·서비스는 노드 이름으로 시작), 그리고 slot_parallel_sim 이
  띄우지 않는 쪽의 탐색·주차 노드 (정답이 직각이면 slot_search + slot_parallel, 평행이면 perp_park)
- rows 를 비우면 예전과 같음: 3b (search perp) 일 때 perp_search 하나
- arrow_nodes: arrows true / fix 면 바닥 화살표 보기 노드 (lot_arrow_node, 카메라가 켜진 조건에서만 뜻 있음)
실행: 라이브러리 (lot_sim.launch.py)
"""

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lot_perp import (
    perp_side,  # 칸 쪽 (+1 오른쪽)
    perp_slot,  # 직각 칸 중심·크기
    row_of,  # 칸 -> 직각 줄
)
from pinky_wall_parking_maneuver.lot_rows import plan_rows  # 줄 순서 검사
from pinky_wall_parking_maneuver.lot_sim_args import (
    GEARS,  # 직각 진입 기어
    par_case,  # 평행 줄 인자
    perp_case,  # 직각 줄 인자
    start_args,  # 출발 자세 인자
)
from pinky_wall_parking_maneuver.sim_launch_args import (
    NODE_ARGS,  # 주차 노드 인자 기본값
    node_params,  # 주차 노드 파라미터
)

LEARN = ('decider', 'policy_file', 'line_model')  # 평행 탐색 노드에만 가는 학습 인자


def split(text):
    """Return the row names of the rows argument (comma separated)."""
    return [n.strip() for n in text.split(',') if n.strip()]


def first_slot(row):
    return next(s for s in row.slots if s != '-')


def rows_case(lot, arg, jit):
    """Return (sim args, log text) with the row rule: the truth slot (arg slot) picks
    the evaluated kind, the start is the lot start.
    """
    rows = split(arg['rows'])
    plan_rows(lot, rows, arg.get('center', '').lower() == 'true')  # 길과 안 맞으면 오류
    perp = [n for n in rows if n in lot.perp]
    if perp and arg['park_type'] not in GEARS:
        raise ValueError(f'rows {rows}: park_type must be one of {sorted(GEARS)}')
    par = [n for n in rows if n in lot.rows]
    truth = arg['slot']
    if any(truth in lot.perp[n].slots for n in perp) or not par:
        row = row_of(lot.perp, truth) if truth else perp[0]
        extra, text = perp_case(lot, {**arg, 'row': row, 'perp_search': 'true'}, jit)
    else:
        extra, text = par_case(lot, {**arg, 'row': par[0]}, jit)
    extra.update(start_args(lot.start, jit))
    return extra, f'rows {rows}, {text}'


def search_node(row, name, yaw_off, near, gear=1):
    """Return the perp_search node spec of perpendicular row; name = node name, gear =
    the parking entry gear (rear -1: measure again from close by first, perp_near).
    """
    slot = first_slot(row)
    _, _, _, depth, width = perp_slot(row, slot)  # 표준 직각 칸 (그 줄 칸 크기)
    return (
        'perp_search_node',
        name,
        [],  # 토픽·서비스 이름은 노드가 제 이름으로 시작해 따로 바꾸지 않음
        {
            'use_sim_time': True,
            'slot_depth': depth,
            'slot_width': width,
            'slot_side': perp_side(row, slot),
            'laser_yaw_offset_deg': yaw_off,
            'near_correction': near,
            'entry_gear': gear,
        },
    )


def park_node(arg, kind, name, length, width, gear, yaw_off, near):
    """Return the spec of the parking node the sim launch does not start (its slot
    comes from the search, so the slot pose parameters stay 0).
    """
    a = {
        **dict(NODE_ARGS),
        **{n: v for n, v in arg.items() if v and n in dict(NODE_ARGS)},
        'slot_kind': kind,
        'park_node': name,
        'slot_length': f'{length:.4f}',
        'slot_width': f'{width:.4f}',
        'entry_gear': gear,
        'slot_open_ends': '0',
        'max_align': '1' if kind == 'perp' else '',
    }
    return f'{name}_node', name, [], node_params(a, 0.0, 0.0, 0.0, yaw_off, near)


def par_nodes(lot, arg, name, yaw_off, near):
    """Return the search and parking node specs of parallel row name (slot size and
    search distance from the map).
    """
    p, _ = par_case(lot, {**arg, 'row': name, 'slot': ''}, (0.0, 0.0, 0.0))
    size = (float(p['slot_length']), float(p['slot_width']))
    search = {
        'use_sim_time': True,
        'slot_side': 1,
        'laser_yaw_offset_deg': yaw_off,
        'near_correction': near,
        'slot_length': size[0],
        'slot_width': size[1],
        'pick': int(arg['pick'] or 0),
        'max_dist': float(p['max_dist']),
        'approach_deg': float(p['approach_deg']),  # 0 = 지도 길 뒤에는 안 기움
        # 탐색 확정 판단 (decider, policy_file), 선 칸 고르기 모델 (line_model): 준 것만
        **{k: arg[k] for k in LEARN if arg.get(k)},
    }
    gear = arg['entry_gear'] or dict(NODE_ARGS)['entry_gear']
    return [
        ('slot_search_node', 'slot_search', [], search),
        park_node(arg, 'parallel', 'slot_parallel', *size, gear, yaw_off, near),
    ]


def perp_park(lot, arg, name, yaw_off, near):
    """Return the perpendicular parking node spec (slot size of row name)."""
    _, _, _, depth, width = perp_slot(lot.perp[name], first_slot(lot.perp[name]))
    gear = str(GEARS[arg['park_type']])
    return park_node(arg, 'perp', 'perp_park', depth, width, gear, yaw_off, near)


def more_nodes(lot, arg, extra, yaw_off, near):
    """Return [(executable, node name, extra remappings, parameters), ...] to start
    besides slot_parallel_sim (see the file header).
    """
    rows = split(arg['rows'])
    if not rows:  # 예전: 3b 면 perp_search 하나
        row = lot.perp.get(arg['row'])
        find = extra.get('search') == 'perp'
        gear = GEARS.get(arg['park_type'], 1)
        return [search_node(row, 'perp_search', yaw_off, near, gear)] if find else []
    perp = [n for n in rows if n in lot.perp]
    par = [n for n in rows if n in lot.rows]
    gear = GEARS.get(arg['park_type'], 1)  # 직각 진입 기어 (평행 정답이면 전면 = 1)
    out = [
        search_node(lot.perp[n], f'perp_search_{n}', yaw_off, near, gear) for n in perp
    ]
    if extra.get('park_node') == 'perp_park' and par:  # 정답 직각 -> 평행 쪽 추가
        out += par_nodes(lot, arg, par[0], yaw_off, near)
    elif extra.get('park_node') != 'perp_park' and perp:  # 정답 평행 -> 직각 주차 추가
        out.append(perp_park(lot, arg, perp[0], yaw_off, near))
    return out


def arrow_nodes(arg, yaw_off, near):
    """Return the lot_arrow node spec (camera + lidar -> floor arrows seen) if arrows
    is true, fix or free; the case must have the camera on (a search case).
    """
    if arg['arrows'].lower() not in ('true', 'fix', 'free'):
        return []
    p = {'use_sim_time': True, 'laser_yaw_offset_deg': yaw_off, 'near_correction': near}
    return [('lot_arrow_node', 'lot_arrow', [], p)]
