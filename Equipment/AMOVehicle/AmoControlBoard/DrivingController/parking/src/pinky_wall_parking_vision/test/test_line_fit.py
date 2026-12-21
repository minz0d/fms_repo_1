"""src/pinky_wall_parking_vision/test/test_line_fit.py - 선 맞춤 (선의 칸 전체로 방향·위치) 시험

역할: line_fit.fit_lines 가 선분 하나의 방향이 아니라 그 선의 칸 전체로 방향과 위치를 정하는지 확인한다.
방법: 위에서 본 격자 (2 mm/칸) 에 폭 10 mm 테이프를 직접 그림 (카메라 없이, 참값을 아는 그림)
      - 기운 차선 (0.6 m, 여러 각도): 방향 0.1 deg, 선 가운데 위치 0.5 mm 안. 테이프 두 가장자리를 선 2 개로 내지 않음
      - 차선에 한쪽에서만 붙은 나눔 선 4 개가 있어도 차선의 방향·위치가 같은 범위 안 (만나는 선의 뿌리에 끌리지 않음)
      - 나눔 선 (120 mm) 도 가운데 위치 1 mm, 방향 0.5 deg 안
      - 격자 원점에서 먼 선 (1.5 m 지도) 도 같은 정확도 (거리 기준이 원점에 묶이지 않음)
      - 테이프 폭이 달라도 (4 ~ 20 mm) 같은 정확도 (폭 10 mm 에 맞춘 처리가 아님. 폭은 잰 값)
      - 가운데가 가려져 두 토막으로 보이는 선 (가림 50 ~ 300 mm) = 선 하나, 구간은 양 끝까지
실행: cd ~/pinky_wall_parking/src/pinky_wall_parking_vision && python3 -m pytest -q
        test/test_line_fit.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도
from dataclasses import replace  # 파라미터 일부 바꾸기

# --- 외부 라이브러리 ---------------------------------------------------------------
import cv2  # 테이프 그리기
import numpy as np  # 배열
import pytest  # 여러 각도

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_vision.line_fit import fit_lines  # 시험 대상
from pinky_wall_parking_vision.line_slot import LineParams  # 격자 파라미터

LP = replace(LineParams(), far=1.6)  # 지도 크기 격자 (앞 1.6 m)
TAPE = 0.010  # 테이프 폭 (m)
SS = 8  # 그림 초표본 배수


def draw(tapes, width=TAPE):
    """Return the top-view mask with tapes [((x0, y0), (x1, y1)), ...] (base frame, m)
    drawn width wide.
    """
    nx, ny = int(LP.far / LP.res) + 1, int(2 * LP.side / LP.res) + 1
    big = np.zeros((ny * SS, nx * SS), np.uint8)
    for a, b in tapes:
        e = (np.array(b) - a) / np.linalg.norm(np.array(b) - a)
        n = np.array([-e[1], e[0]]) * width / 2
        quad = np.array([a + n, b + n, b - n, a - n]) + [
            0.0,
            LP.side,
        ]  # 네 모서리 (격자 원점 기준, m)
        cv2.fillConvexPoly(
            big, np.rint((quad / LP.res + 0.5) * SS - 0.5).astype(np.int32), 255
        )
    return (big.reshape(ny, SS, nx, SS).mean(axis=(1, 3)) >= 127.5).astype(
        np.uint8
    ) * 255  # 칸의 절반 넘게 덮이면 선


def lane(deg, x0=0.3, y0=-0.15, length=0.6):
    """Return the two end points of a lane tape starting at (x0, y0) with direction
    deg.
    """
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return (x0, y0), (x0 + length * c, y0 + length * s)


def dividers(deg, a, n=4, pitch=0.24, length=0.12):
    """Return n divider tapes joined to the lane tape from the slot side only (toward
    -y), pitch apart.
    """
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    out = []
    for i in range(n):
        p = np.array(a) + np.array([c, s]) * (0.02 + i * pitch)  # 차선 위 붙는 자리
        out.append((tuple(p), tuple(p + np.array([s, -c]) * length)))
    return out


def near(lines, deg, point):
    """Return (direction error deg, offset of point from the line mm) of the fitted
    lines within 3 deg of deg.
    """
    out = []
    for th, d, _, _ in lines:
        err = math.degrees(math.remainder(th - math.radians(deg), math.pi))
        if abs(err) < 3.0:
            out.append(
                (err, (-math.sin(th) * point[0] + math.cos(th) * point[1] - d) * 1000)
            )
    return out


@pytest.mark.parametrize('deg', [-3.0, -1.3, 0.0, 0.4, 1.7, 3.0])
@pytest.mark.parametrize('joined', [False, True], ids=['lane only', 'with dividers'])
def test_lane_tape_direction_and_center(deg, joined):
    a, b = lane(deg)
    mid = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)  # 테이프 가운데 점
    lines = fit_lines(draw([(a, b)] + (dividers(deg, a) if joined else [])), LP)
    found = near(lines, deg, mid)
    assert len(found) == 1, found  # 가장자리 2 개가 아니라 선 하나
    assert abs(found[0][0]) < 0.1 and abs(found[0][1]) < 0.5, (
        found
    )  # 방향 0.1 deg, 가운데 0.5 mm


def test_divider_tape_center():
    a, b = lane(1.0)
    divs = dividers(1.0, a)
    lines = fit_lines(draw([(a, b)] + divs), LP)
    for p, q in divs:
        mid = ((p[0] + q[0]) / 2, (p[1] + q[1]) / 2)
        found = [f for f in near(lines, 91.0, mid) if abs(f[1]) < 5.0]  # 이 나눔 선
        assert len(found) == 1 and abs(found[0][0]) < 0.5 and abs(found[0][1]) < 1.0, (
            p,
            found,
        )


def test_far_from_grid_origin_same_accuracy():
    a, b = lane(2.0, x0=0.9, y0=0.35, length=0.6)  # 원점에서 1 m 넘게 떨어진 선
    found = near(
        fit_lines(draw([(a, b)]), LP), 2.0, ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
    )
    assert len(found) == 1 and abs(found[0][0]) < 0.1 and abs(found[0][1]) < 0.5, found


@pytest.mark.parametrize('width', [0.004, 0.006, 0.014, 0.020])
def test_other_tape_widths(width):
    a, b = lane(1.7)
    found = near(
        fit_lines(draw([(a, b)] + dividers(1.7, a), width), LP),
        1.7,
        ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2),
    )
    assert len(found) == 1 and abs(found[0][0]) < 0.15 and abs(found[0][1]) < 0.5, (
        found
    )  # 선 하나, 가운데


@pytest.mark.parametrize('gap', [0.05, 0.15, 0.30])
def test_line_hidden_in_the_middle_is_one_line(gap):
    a, b = lane(1.7)
    e = (np.array(b) - a) / 0.6  # 선 방향 (길이 0.6 m)
    cut = [
        tuple(a + e * (0.3 - gap / 2)),
        tuple(a + e * (0.3 + gap / 2)),
    ]  # 가려진 구간의 두 끝
    lines = fit_lines(draw([(a, cut[0]), (cut[1], b)]), LP)
    assert len(lines) == 1 and lines[0][3] - lines[0][2] > 0.59, (
        lines
    )  # 선 하나, 양 끝까지
    assert abs(math.degrees(lines[0][0]) - 1.7) < 0.1, lines
