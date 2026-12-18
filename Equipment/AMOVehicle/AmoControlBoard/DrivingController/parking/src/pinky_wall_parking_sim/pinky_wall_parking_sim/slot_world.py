"""
src/pinky_wall_parking_sim/pinky_wall_parking_sim/slot_world.py - 종이벽돌 벽 주차 칸 SDF 월드 생성

- 핑키 프로 월드 로더 (pinky_mujoco/world.py) 가 읽는 SDF 형식으로 상자를 만듦
- 실물 배치 (흰 판 1장 + 방 모서리) 를 그대로 재현
    흰 판      : 900 x 600 mm, visual 만 (바닥 색만 바꿈, 충돌·라이다 영향 없음)
    방 벽 2개  : 판 위쪽 끝 (뒤 벽), 판 왼쪽 끝 (옆 벽)
    칸 벽 3개  : 벽돌 (190 x 95 x 50 mm) 을 긴 옆면 (190 x 50) 이 바닥에 닿게 세워 2단
                 -> 벽 하나 190 x 50 x 190 mm (길이 x 두께 x 높이)
- 칸 뒤 벽은 방 뒤 벽에 붙임, 칸 왼쪽 벽은 방 옆 벽에서 side_gap 만큼 띄움
- 칸 깊이 190 mm, 칸 안쪽 폭은 인자 (최대 190 mm = 칸 뒤 벽 길이)
- 실물 칸 모양 (선택): mouth_width = 입구 쪽 폭 (옆 벽을 기울임, None = width 와 같음 = 나란함),
    side_end = 방 옆 벽 (흡음판) 이 칸 입구선 밖으로 나온 길이 (None = 판 끝까지)
    예: c1~c5 녹화 당시 = width 130, mouth_width 135 (라이다 높이 97 mm), side_gap 13, side_end 0
        (입구 근처에서 끝남, 추정)
- 벽돌·방 벽은 link 하나에 visual (색, 카메라에 보임) + collision (라이다·충돌, 화면에서는 숨김)
- 시작 위치: 로봇은 원점 고정 (핑키 설정), 월드 전체를 model pose 로 옮겨 칸 입구 기준 로봇 자세를 맞춤
    start = (dist, lat, yaw): 입구 중심 -> 바깥쪽 dist, 옆 lat, yaw 0 = 로봇 뒷면이 칸을 향함

좌표 (월드, m, 로봇 시작 = 원점 +x 방향, 사진 기준 왼쪽 = +x, 아래 = +y):
  흰 판 x -0.10 ~ +0.80, y -0.40 ~ +0.20
  방 뒤 벽 y = -0.40 (판 위쪽 끝), 방 옆 벽 x = +0.80 (판 왼쪽 끝)
  칸 입구 y = -0.16 (+y 쪽을 봄), 칸 안쪽 = x: slot_x +- width/2, y: -0.35 ~ -0.16

실행 (파일 확인용):
  python3 slot_world.py --width 130 --out /tmp/slot_130.world
  python3 slot_world.py --width 131 --start 0.25 0.0 0 --out /tmp/slot_start.world
  python3 slot_world.py --width 130 --mouth 135 --gap 13 --side-end 0 --out
      /tmp/slot_c.world
"""

# ==================== 표준 라이브러리 ======================
import argparse  # 명령줄 인자
import math  # 시작 위치 회전
import xml.etree.ElementTree as ET  # SDF (XML) 작성
from pathlib import Path  # 파일 경로

from pinky_wall_parking_sim.slot_room import (
    BOARD_Y,
    BRICK_HEIGHT,
    BRICK_LENGTH,
    BRICK_THICK,
    LAYERS,
    MAX_WIDTH,
    ROOM_BACK_Y,
    ROOM_SIDE_X,
    SIDE_GAP,
    SLOT_DEPTH,
    WALL_COLORS,
    add_box,
    add_room,
)


# --- 칸 입구 중심 계산 -------------------------------------------------------------
def slot_opening(width, side_gap=SIDE_GAP):
    """칸 폭 width -> 입구 중심 (x, y). 칸은 방 모서리에 붙여 놓음."""
    if not 0.0 < width <= MAX_WIDTH:
        raise ValueError(
            f'slot width must be in (0, {MAX_WIDTH * 1000:.0f}] mm: '
            f'{width * 1000:.1f} mm'
        )
    slot_x = (
        ROOM_SIDE_X - side_gap - BRICK_THICK - width / 2
    )  # 방 옆 벽 -> 틈 -> 왼쪽 벽 -> 칸
    slot_y = ROOM_BACK_Y + BRICK_THICK + SLOT_DEPTH  # 방 뒤 벽 -> 칸 뒤 벽 -> 깊이
    return slot_x, slot_y


# --- 칸 벽 3개의 중심·크기 계산 -------------------------------------------------------
def wall_layout(width, slot_x, slot_y, mouth_width=None):
    """벽 이름 -> (중심 x, 중심 y, 크기 x, 크기 y, yaw). 입구는 +y 쪽, 칸 안쪽은 -y 방향."""
    mouth = width if mouth_width is None else mouth_width  # 입구 쪽 폭
    tilt = math.atan2((mouth - width) / 2, SLOT_DEPTH)  # 옆 벽 기울기 (입구로 벌어짐 +)
    side_y = slot_y - SLOT_DEPTH / 2  # 옆 벽 중심 y
    back_y = slot_y - SLOT_DEPTH - BRICK_THICK / 2  # 뒤 벽 중심 y (옆 벽 뒤)
    offset = (width + mouth) / 4 + BRICK_THICK / 2  # 칸 중심 -> 옆 벽 중심 (가운데 폭)
    return {
        'left': (
            slot_x + offset,
            side_y,
            BRICK_THICK,
            BRICK_LENGTH,
            -tilt,
        ),  # 길이 방향 = y
        'right': (slot_x - offset, side_y, BRICK_THICK, BRICK_LENGTH, tilt),
        'back': (slot_x, back_y, BRICK_LENGTH, BRICK_THICK, 0.0),  # 길이 방향 = x
    }


# --- 시작 위치 -> 월드 model pose, 칸 입구 정답 자세 -------------------------------------
def compose(a, b):
    """2D 자세 a * b. 자세 = (x, y, yaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


def inverse(a):
    """2D 자세 a 의 역."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


def start_layout(width, side_gap=SIDE_GAP, start=None):
    """start (dist, lat, yaw) m, rad -> (model pose, 칸 입구 자세) 월드 기준. None 이면 원래 배치."""
    entrance = (*slot_opening(width, side_gap), math.pi / 2)  # 원래 배치: 바깥 = +y
    if start is None:
        return (0.0, 0.0, 0.0), entrance
    entrance_new = inverse(start)  # start = 칸 입구 기준 로봇, 로봇 = 원점
    return compose(entrance_new, inverse(entrance)), entrance_new


# --- SDF 문자열 만들기 ------------------------------------------------------------
def build_slot_sdf(
    width, side_gap=SIDE_GAP, start=None, mouth_width=None, side_end=None
):
    """칸 폭 width (m), 방 옆 벽과의 틈 side_gap (m), 시작 위치 start, 실물 칸 모양 (위 설명) -> SDF 문자열."""
    slot_x, slot_y = slot_opening(width, side_gap)
    pose, _ = start_layout(width, side_gap, start)
    sdf = ET.Element('sdf', version='1.6')
    world = ET.SubElement(sdf, 'world', name='wall_slot')
    model = ET.SubElement(world, 'model', name='slot')
    ET.SubElement(model, 'static').text = 'true'  # 움직이지 않는 벽
    ET.SubElement(
        model, 'pose'
    ).text = f'{pose[0]:.4f} {pose[1]:.4f} 0 0 0 {pose[2]:.6f}'
    add_room(model, BOARD_Y[1] if side_end is None else slot_y + side_end)
    for wall, (x, y, sx, sy, yaw) in wall_layout(
        width, slot_x, slot_y, mouth_width
    ).items():
        for layer in range(LAYERS):  # 아래 단부터
            z = BRICK_HEIGHT * (layer + 0.5)  # 벽돌 중심 높이
            add_box(
                model,
                f'{wall}_{layer}',
                (x, y, z),
                (sx, sy, BRICK_HEIGHT),
                WALL_COLORS[wall][layer],
                yaw=yaw,
            )
    ET.indent(sdf, space='  ')  # 사람이 읽기 쉽게
    return '<?xml version="1.0"?>\n' + ET.tostring(sdf, encoding='unicode') + '\n'


# --- SDF 파일로 저장 -------------------------------------------------------------
def write_slot_world(
    path, width, side_gap=SIDE_GAP, start=None, mouth_width=None, side_end=None
):
    """SDF 를 path 에 저장하고 Path 반환."""
    path = Path(path).expanduser()
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(build_slot_sdf(width, side_gap, start, mouth_width, side_end))
    return path


# --- 명령줄 실행 (파일 확인용) --------------------------------------------------------
def main():
    parser = argparse.ArgumentParser(description='Write a wall slot SDF world')
    parser.add_argument(
        '--width', type=float, default=150.0, help='slot inner width (mm)'
    )
    parser.add_argument(
        '--gap',
        type=float,
        default=SIDE_GAP * 1000,
        help='slot <-> side room wall (mm)',
    )
    parser.add_argument('--start', type=float, nargs=3, help='dist lat (m) yaw (deg)')
    parser.add_argument(
        '--mouth', type=float, help='slot width at the entrance (mm, default = --width)'
    )
    parser.add_argument(
        '--side-end', type=float, help='room side wall end past the entrance line (mm)'
    )
    parser.add_argument('--out', default='/tmp/slot.world', help='output SDF path')
    args = parser.parse_args()
    width, gap = args.width / 1000.0, args.gap / 1000.0
    start = (
        None
        if args.start is None
        else (args.start[0], args.start[1], math.radians(args.start[2]))
    )
    mouth = None if args.mouth is None else args.mouth / 1000.0
    end = None if args.side_end is None else args.side_end / 1000.0
    path = write_slot_world(args.out, width, gap, start, mouth, end)
    print(f'wrote {path}, entrance pose {start_layout(width, gap, start)[1]}')


if __name__ == '__main__':
    main()
