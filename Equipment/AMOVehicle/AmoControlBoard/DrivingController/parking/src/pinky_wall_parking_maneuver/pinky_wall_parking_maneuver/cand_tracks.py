"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/cand_tracks.py

칸 후보 기억 (칸마다 최근 후보) 과 학습 정책 입력 (관측), 룰 판단

역할: 탐색 노드의 확정 규칙 (search_confirm.check: 최근 confirm_k 개가 평균에서 confirm_tol 안) 을 칸 여러 개에
      대해 따로 기억한다. 학습 빠른 환경 (tools/learn/par_env) 과 탐색 노드의 학습 판단 (search_learn) 이 같은
      기억·관측 코드를 써서 두 곳의 입력이 같다.
관측 (모두 출발 기준 m): 후보 n 개마다 [있음, 앞 거리, 옆, 이번 장에 봄, 기억 수 / k, 퍼짐, 연속 장 / k]
      + [간 거리, 남은 거리, 줄 끝 신호, 계획 실패 수]. 순서 = 가까운 칸 먼저.
행동: 0 = 계속, 1..n = 그 후보 칸 확정, n + 1 = 줄 끝 선언. 확정은 그 칸을 min_hits 장 넘게 본
      뒤에만 받음 (chosen. 한 장만 보고 확정하지 못하게 하는 안전 한도, 학습 환경과 노드 같은 값).
실행: 라이브러리 (search_learn, tools/learn)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 거리

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 평균

CONTINUE, END = 0, -1  # 룰 판단: 탐색 계속, 줄 끝 (확정 = 1 + 후보 번호)
PER_CAND, EXTRA = 7, 4  # 관측 길이: 후보마다, 나머지


class Track:
    """Recent candidates of one slot (ahead order kept by Tracks)."""

    def __init__(self, c, k):
        self.hits, self.k, self.streak, self.missed = [c], k, 1, 0

    def mean(self):
        return float(np.mean([h.cx for h in self.hits])), float(
            np.mean([h.cy for h in self.hits])
        )

    def spread(self):
        mx, my = self.mean()
        return max(math.hypot(h.cx - mx, h.cy - my) for h in self.hits)

    def add(self, c):
        self.hits = (self.hits + [c])[-self.k :]
        self.streak += 1
        self.missed = 0


class Tracks:
    """Candidate tracks of one search run."""

    def __init__(self, k, assoc):
        self.k, self.assoc, self.list = k, assoc, []

    def update(self, cands):
        """Add this frame's candidates to the nearest track (new track if none near)."""
        seen = set()
        for c in cands:
            near = [
                t
                for t in self.list
                if math.hypot(t.mean()[0] - c.cx, t.mean()[1] - c.cy) < self.assoc
            ]
            if near:
                near[0].add(c)
                seen.add(id(near[0]))
            else:
                self.list.append(Track(c, self.k))
                seen.add(id(self.list[-1]))
        for t in self.list:
            if id(t) not in seen:
                t.missed += 1
                t.streak = 0
        self.list.sort(key=lambda t: t.mean()[0])  # 진행 방향 (가까운 칸 먼저)

    def prune(self, max_missed):
        """Forget tracks not seen for more than max_missed frames (passed slots)."""
        self.list = [t for t in self.list if t.missed <= max_missed]

    def visible(self):
        """Return the tracks seen in this frame (nearest first)."""
        return [t for t in self.list if t.missed == 0]


def rule_action(tracks, row_end, tol, k):
    """Return the rule decision.

    Confirm (1 + index in tracks.list) the nearest track seen in this frame once its
    last k hits are within tol (search_confirm.check, pick 1), END on the row-end
    signal, else CONTINUE. Like the node, frames without a candidate keep the hits.
    """
    vis = tracks.visible()
    if vis and len(vis[0].hits) >= k and vis[0].spread() <= tol:
        return 1 + tracks.list.index(vis[0])
    return END if row_end else CONTINUE


def chosen(tracks, a, min_hits):
    """Return the track that confirm action a (1 + index) picks, or None (keep
    searching) when there is no such track, it has fewer than min_hits hits (too
    early) or it is not seen in this frame (like the rule: no confirm from memory).
    """
    if not 1 <= a <= len(tracks.list):
        return None
    t = tracks.list[a - 1]
    return t if len(t.hits) >= min_hits and t.missed == 0 else None


def observe(tracks, n, x, left, row_end, fails):
    """Return the policy input: n candidate slots (nearest first) + [x, left distance,
    row-end signal, plan failures]; x and left in m along the row from the start.
    """
    v = []
    for t in tracks.list[:n]:
        mx, my = t.mean()
        v += [
            1.0,
            mx - x,
            my,
            float(t.missed == 0),
            len(t.hits) / t.k,
            t.spread(),
            min(t.streak, t.k) / t.k,
        ]
    v += [0.0] * (n * PER_CAND - len(v))
    v += [x, left, float(row_end), float(fails)]
    return np.asarray(v, np.float32)
