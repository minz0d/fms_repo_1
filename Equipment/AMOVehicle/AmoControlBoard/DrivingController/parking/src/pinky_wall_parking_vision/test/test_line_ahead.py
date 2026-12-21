"""src/pinky_wall_parking_vision/test/test_line_ahead.py - 한 장의 선 (lines_ahead) 시험

역할: 한 장의 선 칸 마스크에서 앞 far 까지만 선을 맞추고 지도 좌표로 옮기는지 확인한다 (직각 칸 다시 재기가
      쌓인 지도 대신 쓰는 값).
      - 로봇 앞을 가로지르는 나눔 선: 지도 자세 (돌림·옮김) 를 넣으면 지도의 선 위치·방향이 참값 1 mm, 0.5 deg 안,
        ahead = 선의 가까운 끝이 로봇 앞으로 얼마인지
      - far 보다 먼 선은 안 나옴, 선이 far 를 넘어가면 far 앞 부분만 (먼 부분의 오차가 안 섞임)
방법: test_line_fit 의 draw (카메라 없이 위에서 본 격자에 테이프를 그림)
실행: cd ~/pinky_wall_parking/src/pinky_wall_parking_vision && python3 -m pytest -q
        test/test_line_ahead.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import pytest  # 근사 비교

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_vision.line_fit import lines_ahead  # 시험 대상
from test_line_fit import LP, draw  # 같은 격자, 테이프 그림

POSE = (1.1, 1.04, -math.pi / 2)  # 직각 칸 앞에서 -y 를 보는 로봇 (지도)


def to_map(x, y, pose=POSE):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return pose[0] + c * x - s * y, pose[1] + s * x + c * y


@pytest.mark.parametrize('deg', [0.0, 3.0, -3.0])
def test_a_divider_ahead_comes_out_in_the_map_frame(deg):
    t = math.radians(deg)
    a, b = (0.18, 0.06), (0.18 + 0.12 * math.cos(t), 0.06 + 0.12 * math.sin(t))
    (((th, d, s0, s1), ahead),) = lines_ahead(POSE, draw([(a, b)]), 0.355, LP)
    want = math.remainder(t + POSE[2], math.pi) % math.pi  # 지도 방향 [0, pi)
    assert math.degrees(math.remainder(th - want, math.pi)) == pytest.approx(0, abs=0.5)
    n = (-math.sin(th), math.cos(th))
    for p in (to_map(*a), to_map(*b)):
        assert n[0] * p[0] + n[1] * p[1] == pytest.approx(d, abs=0.001)
    e = (math.cos(th), math.sin(th))
    ends = sorted(e[0] * x + e[1] * y for x, y in (to_map(*a), to_map(*b)))
    assert (s0, s1) == pytest.approx(ends, abs=0.006)  # 끝은 테이프 폭 반만큼
    assert ahead == pytest.approx(min(a[0], b[0]), abs=0.006)


def test_only_the_part_within_far_is_used():
    far_line = ((0.40, -0.06), (0.40, 0.06))  # 믿을 거리 밖의 가로선
    long_line = ((0.20, 0.02), (0.60, 0.02))  # 믿을 거리를 넘어가는 세로선
    out = lines_ahead(POSE, draw([far_line, long_line]), 0.355, LP)
    (((th, d, s0, s1), ahead),) = out
    assert s1 - s0 == pytest.approx(0.155, abs=0.008)  # 0.20 ~ 0.355 만
    assert ahead == pytest.approx(0.20, abs=0.006)
