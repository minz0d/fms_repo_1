"""src/pinky_wall_parking_maneuver/test/test_search_learn.py

탐색 학습 판단 (search_learn, cand_tracks, policy_np) 시험

역할: 칸 기억·룰 판단 (확정 규칙과 같음), 관측 길이·순서, numpy 정책 = 손 계산, 기본값 = 룰 그대로,
      정책 행동 (확정 = 그 칸 기억이 hits, min_hits 장 전·안 보인 장엔 안 받음, 줄 끝 = end, 계속 = 룰 줄 끝 신호 지움),
      판단 기록 (search_record.record) 이 받지 않는 값을 last 에 넣지 않음 (12-10 노드 멈춤).
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_search_learn.py
"""

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 정책 파일

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.cand_tracks import (
    EXTRA,
    PER_CAND,
    Tracks,
    observe,
    rule_action,
)
from pinky_wall_parking_maneuver.fusion_params import FusedSlot  # 후보
from pinky_wall_parking_maneuver.policy_np import NpPolicy  # numpy 정책
from pinky_wall_parking_maneuver.search_learn import SearchLearn  # 학습 판단
from pinky_wall_parking_maneuver.search_params import DEFAULTS  # 탐색 기본값
from pinky_wall_parking_maneuver.search_record import record  # 판단 기록

K, TOL, ASSOC = DEFAULTS['confirm_k'], DEFAULTS['confirm_tol'], 0.12
N = 3  # 관측 후보 수


def slot(x, y=-0.15, side=1, check='cam+lidar'):
    return FusedSlot(
        cx=x, cy=y, yaw=0.0, length=0.24, width=0.13, side=side, src={'check': check}
    )


def policy_file(tmp_path, action, min_hits=1, n_in=N * PER_CAND + EXTRA, n_out=N + 2):
    """Write a 1-layer policy whose best action is always action."""
    b = np.zeros(n_out)
    b[action] = 1.0
    path = tmp_path / f'a{action}.npz'
    np.savez(
        path,
        act='tanh',
        w0=np.zeros((n_out, n_in)),
        b0=b,
        n_cands=N,
        assoc=ASSOC,
        max_missed=10,
        max_dist=0.95,
        min_hits=min_hits,
    )
    return str(path)


class Core(SearchLearn):
    """Minimal SearchCore stand-in (only what search_learn uses)."""

    def __init__(self, decider='rule', path=''):
        self.p = dict(DEFAULTS, decider=decider, policy_file=path)
        self.end, self.row_done, self.last, self.log, self.hits = (
            None,
            False,
            {},
            [],
            [],
        )
        self.learn_init(self.p)


def test_rule_confirms_after_k_close_hits():
    t = Tracks(K, ASSOC)
    for i in range(K):
        t.update([slot(0.4 + 0.001 * (i % 2))])
        a = rule_action(t, False, TOL, K)
        assert a == (1 if i == K - 1 else 0)


def test_observe_layout_nearest_first():
    t = Tracks(K, ASSOC)
    t.update([slot(0.65), slot(0.41)])
    v = observe(t, N, 0.1, 0.85, True, 0)
    assert v.shape == (N * PER_CAND + EXTRA,)
    assert abs(v[1] - 0.31) < 1e-6 and abs(v[PER_CAND + 1] - 0.55) < 1e-6
    assert v[2 * PER_CAND] == 0.0  # 없는 세 번째 후보
    assert list(v[-EXTRA:]) == [np.float32(0.1), np.float32(0.85), 1.0, 0.0]


def test_np_policy_matches_hand(tmp_path):
    w0, b0 = np.array([[1.0, -1.0], [0.5, 0.5]]), np.array([0.0, 0.1])
    w1, b1 = np.array([[1.0, 0.0], [0.0, 2.0]]), np.array([0.0, 0.0])
    path = tmp_path / 'p.npz'
    meta = {'n_cands': 1, 'assoc': 0.1, 'max_missed': 1, 'max_dist': 1.0, 'min_hits': 1}
    np.savez(path, act='relu', w0=w0, b0=b0, w1=w1, b1=b1, **meta)
    pol, obs = NpPolicy(str(path)), np.array([1.0, 0.2])
    z = w1 @ np.maximum(w0 @ obs + b0, 0.0) + b1
    assert np.allclose(pol.scores(obs), z) and pol(obs) == int(np.argmax(z))


def test_default_is_rule():
    c = Core()
    assert DEFAULTS['decider'] == 'rule' and c.policy is None
    assert c.decide(True, [slot(0.4)], (0.1, 0.0, 0.0)) is True


def test_policy_confirm_sets_hits(tmp_path):
    c = Core('policy', policy_file(tmp_path, 1))
    other = [slot(0.4, side=-1), slot(0.6, check='cam')]  # 반대편, 찬 칸: 안 씀
    assert c.decide(False, [slot(0.4)] + other, (0.1, 0.0, 0.0)) is True
    assert len(c.hits) == 1 and c.hits[0].cx == 0.4 and c.end is None
    record(0.0, 'image', 'CRUISE', (0.0, 0.0, 0.0), **c.last)  # 노드 기록이 받는 값만


def test_policy_confirm_waits_for_min_hits(tmp_path):
    """정책이 처음 본 장에 확정을 골라도 min_hits 장을 본 뒤에만 받는다 (12-10 1 장 확정)."""
    c = Core('policy', policy_file(tmp_path, 1, min_hits=3))
    seen = [c.decide(False, [slot(0.4)], (0.1, 0.0, 0.0)) for _ in range(2)]
    seen.append(c.decide(False, [], (0.1, 0.0, 0.0)))  # 안 보인 장: 안 받음
    seen.append(c.decide(False, [slot(0.4)], (0.1, 0.0, 0.0)))
    assert seen == [False, False, False, True] and len(c.hits) == 3


def test_policy_end_and_continue(tmp_path):
    c = Core('policy', policy_file(tmp_path, N + 1))
    assert c.decide(False, [], (0.5, 0.0, 0.0)) is False
    assert c.end and c.row_done
    c = Core('policy', policy_file(tmp_path, 0))
    c.end, c.row_done = 'row end: rule', True  # 룰 줄 끝 신호
    assert c.decide(True, [slot(0.4)], (0.5, 0.0, 0.0)) is False
    assert c.end is None and not c.row_done
