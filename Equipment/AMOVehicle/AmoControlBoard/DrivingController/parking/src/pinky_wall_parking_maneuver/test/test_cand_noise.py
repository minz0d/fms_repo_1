"""src/pinky_wall_parking_maneuver/test/test_cand_noise.py

칸 후보 실물 잡음 (cand_noise) 시험

역할: 같은 seed = 같은 잡음, 먼 후보는 안 보임, 치우침은 처음 본 장부터, 처음 장이 가장 흩어짐, 가짜 줄 끝은 그 거리 뒤에만,
      잡음 0 이면 후보 그대로, 탐색 계산 (SearchCore) 은 기본값에서 잡음 꺼짐.
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_cand_noise.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
from dataclasses import replace  # 파라미터 바꾸기

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 흩어짐

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.cand_noise import CandNoise, NoiseParams
from pinky_wall_parking_maneuver.fusion_params import FusedSlot  # 후보
from pinky_wall_parking_maneuver.search_params import DEFAULTS  # 탐색 기본값

ROBOT = (0.0, 0.0, 0.0)  # 출발 기준 로봇 (진행 = +x)
QUIET = NoiseParams(
    first_shift=0.0,
    along_first=0.0,
    along_sd=0.0,
    across_first=0.0,
    across_sd=0.0,
    drop_p=0.0,
    false_end_p=0.0,
)  # 치우침만


def slot(x, y=-0.15):
    return FusedSlot(
        cx=x, cy=y, yaw=0.0, length=0.24, width=0.13, side=1, src={'check': 'cam+lidar'}
    )


def test_same_seed_same_noise():
    a, b = CandNoise(3), CandNoise(3)
    ca = [a.apply([slot(0.2)], ROBOT) for _ in range(20)]
    cb = [b.apply([slot(0.2)], ROBOT) for _ in range(20)]
    assert ca == cb


def test_far_candidate_not_seen():
    n = CandNoise(1, QUIET)
    assert n.apply([slot(QUIET.see_dist + 0.01)], ROBOT) == []
    assert len(n.apply([slot(QUIET.see_dist - 0.01)], ROBOT)) == 1
    assert n.apply([slot(QUIET.see_near - 0.01)], ROBOT) == []  # 지나가는 칸


def test_bias_from_first_sighting():
    n = CandNoise(5, QUIET)
    first = n.apply([slot(QUIET.see_dist)], ROBOT)[0]  # 처음 본 장부터 치우침
    assert abs(first.cx - QUIET.see_dist - n.bias) < 1e-9
    assert first.cy == -0.15 and first.length == 0.24  # 좌우 흔들림 0, 크기 그대로


def test_first_sighting_scatters_most():
    """처음 본 장이 가장 흩어지고 settle 장 뒤 줄어듦 (옛 모양은 반대: 1 장 확정을 배움)."""
    p = replace(NoiseParams(), bias_max=0.0, drop_p=0.0, false_end_p=0.0)
    first, late = [], []
    for seed in range(300):
        n = CandNoise(seed, p)
        xs = [n.apply([slot(0.2)], ROBOT)[0].cx - 0.2 for _ in range(p.settle + 1)]
        first.append(xs[0])
        late.append(xs[-1])
    assert np.std(first) > 1.4 * np.std(late)
    assert abs(np.mean(first) - p.first_shift) < 0.001 and abs(np.mean(late)) < 0.001


def test_slots_settle_separately():
    p = replace(QUIET, first_shift=0.01, bias_max=0.0, see_near=0.0)
    n, x0 = CandNoise(0, p), 0.05
    x1 = x0 + 2 * p.assoc  # 다음 칸 (보이는 거리 안)
    for _ in range(p.settle):
        n.apply([slot(x0)], ROBOT)
    a, b = n.apply([slot(x0), slot(x1)], ROBOT)
    assert abs(a.cx - x0) < 1e-9  # 여러 장 본 칸: 밀림 없음
    assert abs(b.cx - x1 - p.first_shift) < 1e-9  # 새 칸: 처음 장


def test_zero_noise_keeps_candidate():
    p = replace(QUIET, bias_max=0.0)
    c = slot(0.5 * (QUIET.see_near + QUIET.see_dist))
    assert CandNoise(0, p).apply([c], ROBOT) == [c]


def test_false_end_after_distance():
    p = replace(QUIET, false_end_p=1.0)
    n = CandNoise(2, p)
    assert p.false_end_min <= n.end_at <= p.false_end_max
    assert n.false_end((n.end_at - 0.01, 0.0, 0.0)) is None
    assert n.false_end((n.end_at + 0.01, 0.0, 0.0)).startswith('row end')
    assert (
        CandNoise(2, QUIET).false_end((5.0, 0.0, 0.0)) is None
    )  # 가짜 줄 끝 없는 회차


def test_noise_off_by_default():
    assert DEFAULTS['cand_noise_seed'] < 0


def test_wide_runs_scatter_more():
    """넓게 흩어지는 회차 (wide_p) 는 흔들림이 wide_mult 배, 나머지 회차는 그대로."""
    p = replace(NoiseParams(), bias_max=0.0, first_shift=0.0, drop_p=0.0, wide_p=0.5)
    mid, sd = 0.5 * (p.see_near + p.see_dist), {}
    for seed in range(8):
        n = CandNoise(seed, p)
        xs = [n.apply([slot(mid)], ROBOT)[0].cx for _ in range(400)]
        sd.setdefault(n.mult, []).append(float(np.std(xs[p.settle :])))
    assert set(sd) == {1.0, p.wide_mult}
    assert abs(np.mean(sd[1.0]) - p.along_sd) < 0.1 * p.along_sd
    assert abs(np.mean(sd[p.wide_mult]) - p.wide_mult * p.along_sd) < 0.1 * p.along_sd
