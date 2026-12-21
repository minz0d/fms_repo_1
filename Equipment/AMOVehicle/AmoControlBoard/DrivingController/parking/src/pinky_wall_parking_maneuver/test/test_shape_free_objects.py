"""src/pinky_wall_parking_maneuver/test/test_shape_free_objects.py

물체 모양과 관계없는 규칙 하나 (원통 = 핑키 모양 인식이 다시 들어오지 않게) 시험

역할: 12-13 서브 공간 녹화에서 큰 케이스 모서리를 핑키 원통으로 맞추고 그 둘레에 핑키 차체 상자를 둬서
      차선의 51 % 를 가린 문제가 다시 생기지 않게 막는다.
방법: 로봇 (원점, +x 진행, 칸 = 오른쪽) 옆에 물체 4 가지를 라이다 점으로 둔다: 작은 핑키 (라이다 원통 반지름
      25 mm 만 보임), 큰 상자 (면이 차선 바깥 가장자리 2 mm 옆), 종이 블록 (60 x 40 mm), 차선에 붙은 물체
      (면 = 차선 바깥 가장자리).
      - 탐색 계산 (SearchCore) 의 영상 가림 = 라이다가 본 물체 칸과 그 뒤뿐: 차선에서 12 mm 떨어진 물체 옆 차선은
        하나도 안 가리고, 차선에 붙은 물체도 면에서 라이다 칸 하나 (10 mm) 넘게 로봇 쪽으로 가리지 않음
      - 칸 합치기 (fuse): 앞뒤 칸에 어느 물체가 있어도 가운데 빈 칸을 cam+lidar 로 찾고, 가운데 칸에 있으면
        찬 칸 (occupied)
      - 저장소 규칙: 패키지·도구 코드에 원통 인식 이름이 다시 나오면 실패
실행: cd ~/pinky_wall_parking/src/pinky_wall_parking_maneuver && python3 -m pytest -q
        test/test_shape_free_objects.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import re  # 금지 이름 찾기
from pathlib import Path  # 파일 찾기

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 점 배열
import pytest  # 장면별 시험

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.fusion_params import (
    FusionParams,  # 칸 규격
    inside_slot,  # 칸 안 물체 점 규칙
)
from pinky_wall_parking_maneuver.obstacles import ObsParams  # 내 로봇 치수
from pinky_wall_parking_maneuver.search_core import SearchCore  # 탐색 계산
from pinky_wall_parking_maneuver.search_params import DEFAULTS  # 탐색 파라미터
from pinky_wall_parking_maneuver.slot_fusion import fuse  # 칸 합치기
from pinky_wall_parking_vision.line_slot import occluder_mask, top_view  # 영상 가림
from slot_fusion_helpers import CURB, EMPTY, FP, LANE, ROT, div, to_map

ROOT = Path(__file__).resolve().parents[3]  # 저장소 맨 위
LANE_Y, LANE_W = -0.08, 0.010  # 로봇 앞 차선 (가운데 y, 폭)
EDGE = LANE_Y - LANE_W / 2  # 차선의 칸 쪽 가장자리
SHAPES = ['pinky', 'big_box', 'paper_block', 'touching_lane']  # 물체 4 가지
BANNED = re.compile(r'\bpucks?\b|PuckTrack|fit_puck|goal_cars|pinky_obstacle|car_hl')


def arc(cx, cy, r, a0=0.0, a1=np.pi):
    """Return points on a circle (center cx, cy, radius r) from angle a0 to a1."""
    a = np.linspace(a0, a1, 13)
    return np.column_stack([cx + r * np.cos(a), cy + r * np.sin(a)])


def rect(x0, x1, y0, y1):
    """Return the outline points (5 mm apart) of an axis-aligned rectangle."""
    xs, ys = np.arange(x0, x1 + 1e-9, 0.005), np.arange(y0, y1 + 1e-9, 0.005)
    return np.vstack(
        [np.column_stack([xs, np.full(len(xs), y)]) for y in (y0, y1)]
        + [np.column_stack([np.full(len(ys), x), ys]) for x in (x0, x1)]
    )


def objects(face_y, x0, x1):
    """Return {name: lidar points} of the four objects whose robot-side face is at
    face_y (scene frame, slot side = -y), between x0 and x1 along the lane.
    """
    xm = (x0 + x1) / 2
    return {
        'pinky': arc(xm, face_y - 0.025 - 0.03, 0.025, 0.0, 2 * np.pi),
        'big_box': rect(x0, x1, face_y - 0.15, face_y - 0.002),
        'paper_block': rect(xm - 0.03, xm + 0.03, face_y - 0.05, face_y - 0.01),
        'touching_lane': rect(xm - 0.04, xm + 0.04, face_y - 0.08, face_y),
    }


def hidden_rows(name, face_y):
    """Return (side y of each grid row, rows hidden in front of the robot (x 0.15 ~
    0.40 m), cell size) when the object name stands with its face at face_y.
    """
    pts = objects(face_y, 0.15, 0.45)[name]
    core = SearchCore({**DEFAULTS, 'camera_file': ''}, FusionParams(), ObsParams())
    for _ in range(3):
        core.scan(pts, (0.0, 0.0, 0.0), (0.0, 0.0))
    cam, lp = core.map.cam, core.map.lp
    core.image(np.zeros((cam.size[1], cam.size[0], 3), np.uint8), (0.0, 0.0, 0.0), 0.0)
    hid = top_view(occluder_mask(core.boxes, cam, lp), cam, lp) > 0
    y = np.arange(hid.shape[0]) * lp.res - lp.side  # 격자 행 = 옆 (왼쪽 +)
    x = np.arange(hid.shape[1]) * lp.res  # 격자 열 = 앞
    return y, hid[:, (x > 0.15) & (x < 0.40)].any(axis=1), core.track.cell


@pytest.mark.parametrize('name', SHAPES)
def test_camera_mask_keeps_the_lane_line_next_to_any_object(name):
    y, hid, _ = hidden_rows(name, EDGE - 0.012)  # 차선에서 12 mm 떨어진 면
    assert not hid[np.abs(y - LANE_Y) < LANE_W / 2].any(), name  # 차선 칸은 안 가림
    assert hid.any(), name  # 물체 자리는 가림


@pytest.mark.parametrize('name', SHAPES)
def test_camera_mask_stops_at_the_object_face(name):
    y, hid, cell = hidden_rows(name, EDGE)  # 차선에 붙은 면
    assert not hid[y > EDGE + cell].any(), (
        name
    )  # 면에서 라이다 칸 하나 넘게 로봇 쪽은 안 가림


@pytest.mark.parametrize('name', SHAPES)
def test_free_slot_between_objects_of_any_shape(name):
    lane_y, robot = -0.14, to_map((0.3, 0.0)) + (ROT,)  # 장면의 차선, 로봇
    lines = [LANE, CURB, div(0.485), div(0.715)]
    near = [
        objects(lane_y - 0.003, a + 0.005, b - 0.005)[name]
        for a, b in ((0.255, 0.485), (0.715, 0.945))
    ]
    occ = [to_map(p) for p in np.vstack(near)]  # 앞뒤 칸에 물체 (나눔 선 5 mm 앞까지)
    f = fuse(lines, robot, FP, occ=occ)
    x, y = to_map(EMPTY)
    assert f and np.hypot(f[0].cx - x, f[0].cy - y) < 0.001, name
    assert f[0].src['check'] == 'cam+lidar', name
    inside = objects(lane_y - 0.003, 0.49, 0.71)[name]
    diag = {}
    got = fuse(lines, robot, FP, diag=diag, occ=occ + [to_map(p) for p in inside])
    assert all(np.hypot(g.cx - x, g.cy - y) > 0.1 for g in got), name  # 가운데 칸 찬 칸


def test_inside_slot_has_no_margin_only_on_the_entry_side():
    m, span, depth = 0.01, (0.0, 0.23), 0.12  # 여유, 나눔 선 둘, 깊이
    along = np.array([0.115, 0.115, 0.115, 0.115, 0.005, 0.225])
    across = np.array([0.0, -0.001, 0.115, 0.105, 0.06, 0.06])
    want = [
        True,
        False,
        False,
        True,
        False,
        False,
    ]  # 입구 선 위, 차로, 뒤 여유, 안, 옆 여유 둘
    assert inside_slot(along, across, span, depth, m).tolist() == want


def test_no_shape_specific_object_code_comes_back():
    dirs = sorted((ROOT / 'src').glob('pinky_wall_parking_*/pinky_wall_parking_*'))
    files = [f for d in dirs + [ROOT / 'tools'] for f in d.rglob('*.py')]
    if not files:
        pytest.skip('not in the repository')
    hits = [
        f'{f.relative_to(ROOT)}:{k}'
        for f in files
        for k, line in enumerate(f.read_text(encoding='utf-8').splitlines(), 1)
        if BANNED.search(line)
    ]
    assert not hits, '원통 (핑키 모양) 인식 코드: ' + ', '.join(hits)
