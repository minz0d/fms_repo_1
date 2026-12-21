"""src/pinky_wall_parking_sim/pinky_wall_parking_sim/slot_room.py - 벽돌 칸 월드 치수와 방·상자 만들기

역할: 벽돌·판·방 벽 치수와 색 (상수), SDF 상자 하나 (add_box), 판과 방 벽 (add_room). (slot_world.py 에서 나눔,
      파일 200 줄 규칙)
"""

# ==================== 표준 라이브러리 ======================
import xml.etree.ElementTree as ET  # SDF (XML) 작성

# ==================== 벽돌·칸 치수 (m) ======================
BRICK_LENGTH = 0.190  # 벽돌 가로 (벽 길이 방향)
BRICK_HEIGHT = 0.095  # 벽돌 세로 (세워서 높이)
BRICK_THICK = 0.050  # 벽돌 두께 (벽 두께)
LAYERS = 2  # 쌓은 단 수 -> 벽 높이 190 mm
SLOT_DEPTH = BRICK_LENGTH  # 칸 깊이 = 옆 벽 길이
MAX_WIDTH = BRICK_LENGTH  # 칸 폭 최대 = 뒤 벽 길이


# ==================== 흰 판·방 벽 배치 (m) ==================
BOARD_X = (-0.10, 0.80)  # 흰 판 x 범위 (900 mm)
BOARD_Y = (-0.40, 0.20)  # 흰 판 y 범위 (600 mm)
BOARD_THICK = 0.001  # 흰 판 두께 (visual, 바닥 위)
ROOM_BACK_Y = BOARD_Y[0]  # 방 뒤 벽 앞면 y
ROOM_SIDE_X = BOARD_X[1]  # 방 옆 벽 앞면 x
ROOM_THICK = 0.050  # 방 벽 두께
ROOM_HEIGHT = 0.500  # 방 벽 높이
SIDE_GAP = 0.050  # 칸 왼쪽 벽 <-> 방 옆 벽 기본 틈


# 색 (RGBA)
COLORS = {
    'red': '0.85 0.12 0.12 1',
    'yellow': '0.95 0.76 0.05 1',
    'green': '0.10 0.50 0.22 1',
    'blue': '0.10 0.30 0.80 1',
    'purple': '0.50 0.20 0.65 1',
    'white': '0.95 0.95 0.95 1',  # 흰 판
    'black': '0.08 0.08 0.08 1',  # 검은 판 / 선
    'gray': '0.45 0.45 0.45 1',  # 회색 판
    'room': '0.80 0.62 0.35 1',  # 방 벽 (갈색 흡음판)
}
WALL_COLORS = {  # 사진 기준 (아래 단, 위 단)
    'left': ['red', 'red'],  # 칸 왼쪽 벽 (+x 쪽)
    'right': ['yellow', 'green'],  # 칸 오른쪽 벽 (-x 쪽)
    'back': ['red', 'yellow'],  # 칸 뒤 벽
}


# --- 상자 하나 = SDF link (collision 은 선택) --------------------------------------
def add_box(model, name, center, size, color, collision=True, yaw=0.0):
    """model 아래에 상자 link 추가. center, size = (x, y, z) m, yaw = z 축 회전 (rad)."""
    link = ET.SubElement(model, 'link', name=name)
    ET.SubElement(link, 'pose').text = (
        ' '.join(f'{v:.4f}' for v in center) + f' 0 0 {yaw:.6f}'
    )
    size_text = ' '.join(f'{v:.4f}' for v in size)
    tags = (
        ('collision', 'visual') if collision else ('visual',)
    )  # 라이다·충돌 / 화면·카메라
    for tag in tags:
        element = ET.SubElement(link, tag, name=tag)
        box = ET.SubElement(ET.SubElement(element, 'geometry'), 'box')
        ET.SubElement(box, 'size').text = size_text  # 전체 크기 (x y z)
        if tag == 'visual':
            material = ET.SubElement(element, 'material')
            ET.SubElement(material, 'diffuse').text = COLORS[color]
            ET.SubElement(material, 'ambient').text = COLORS[color]


# --- 흰 판·방 벽 추가 -------------------------------------------------------------
def add_room(model, side_y1=BOARD_Y[1]):
    """흰 판 (visual 만) + 방 뒤 벽 + 방 옆 벽 (모서리부터 side_y1 까지)."""
    board_center = (
        (BOARD_X[0] + BOARD_X[1]) / 2,
        (BOARD_Y[0] + BOARD_Y[1]) / 2,
        BOARD_THICK / 2,
    )
    board_size = (BOARD_X[1] - BOARD_X[0], BOARD_Y[1] - BOARD_Y[0], BOARD_THICK)
    add_box(
        model, 'board', board_center, board_size, 'white', collision=False
    )  # 바닥 색만

    back_x0, back_x1 = BOARD_X[0], ROOM_SIDE_X + ROOM_THICK  # 모서리까지
    add_box(
        model,
        'room_back',
        ((back_x0 + back_x1) / 2, ROOM_BACK_Y - ROOM_THICK / 2, ROOM_HEIGHT / 2),
        (back_x1 - back_x0, ROOM_THICK, ROOM_HEIGHT),
        'room',
    )
    side_y0 = ROOM_BACK_Y - ROOM_THICK  # 모서리부터
    add_box(
        model,
        'room_side',
        (ROOM_SIDE_X + ROOM_THICK / 2, (side_y0 + side_y1) / 2, ROOM_HEIGHT / 2),
        (ROOM_THICK, side_y1 - side_y0, ROOM_HEIGHT),
        'room',
    )
