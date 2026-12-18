"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/inslot_bfs.py

칸 안 너비 우선 탐색

역할: InSlot 칸 안에서 움직임 조합을 너비 우선으로 찾는다 (bfs). 큐 앞쪽 BATCH 노드 몫의 움직임을 한 번에 만들고
      (stroke_batch), 찾은 노드에서 움직임 목록을 만든다 (chain). (slot_search.py 에서 나눔, 파일 200 줄 규칙)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import itertools  # 큐 앞쪽 몇 개
import math  # 삼각 함수
import time  # 시간 제한
from collections import deque  # 너비 우선 큐

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.stroke_batch import (
    Poses,  # 움직임 점 (필요할 때 변환)
    batch_strokes,  # 여러 노드 움직임 한 번에
)

BATCH = 64  # 한 번에 움직임을 만드는 노드 수 (결과와 무관)


def bfs(ins, start, done, timeout, max_nodes, extra=None, min_n=1, first=None):
    """Breadth-first search in InSlot ins from start until done(pts, fo, d, k, node)
    gives an end index; moves or None.

    Stops after max_nodes expanded nodes (same result on any PC) or the safety timeout
    (s).
    first: curvatures allowed for the first move only (None = all).
    """
    k = 1.0 / ins.sp.radius
    sp = ins.sp
    seen = set()
    video = ins.sp.style == 'video'
    # (자세, 기어, 부모, 전환, 구간 시작 깊음)
    q = deque([(start, 0, None, 0, ins.deep(start))])
    t0 = time.monotonic()
    ins.nodes, ks = 0, (k, -k, 0.0)  # 펼친 노드 수 (진단, PC 와 무관), 조향

    def moves(node):  # 펼칠 (기어, 전환 수, 조향)
        for d in (1, -1):
            ch = node[3] + (node[1] != 0 and d != node[1])  # 기어 전환 수
            if not ((not video and d == node[1]) or (video and ch > sp.max_changes)):
                yield (
                    d,
                    ch,
                    tuple(first if first and node[2] is None else ks),
                )  # 첫 움직임만 조향 제한

    made = {}  # 미리 만든 움직임 (큐 안 노드)
    while q and ins.nodes < max_nodes and time.monotonic() - t0 < timeout:
        node = q.popleft()
        ins.nodes += 1
        if id(node) not in made:  # 큐 앞쪽 BATCH 개 몫을 한 번에
            todo = [
                (z, m)
                for z in [node, *itertools.islice(q, BATCH - 1)]
                for m in moves(z)
            ]
            for kn in {m[2] for _, m in todo}:  # 조향 수가 같은 것끼리
                part = [(z, m) for z, m in todo if m[2] == kn]
                for (z, m), st in zip(
                    part,
                    batch_strokes(ins, [(z[0], m[0], kn) for z, m in part]),
                    strict=False,
                ):
                    made.setdefault(id(z), {})[m[0]] = st
        got = made.pop(id(node), {})
        for d, ch, kn in moves(node):
            deep0 = (
                node[4] if d == node[1] else ins.deep(node[0])
            )  # 이 기어 구간 시작이 칸 안
            for kk, (pts, fo) in zip(kn, got[d], strict=False):  # 한 번 움직임 (조향별)
                i = done(pts, fo, d, kk, (node[0], d, node[2], ch, deep0))
                if i is not None:
                    return chain((pts[: i + 1], d, node))
                pts = pts[:fo]  # 칸 밖으로 나간 점부터는 탐색하지 않음
                more = (len(pts) // 4,) if video else ()  # video: 짧은 움직임도
                more += (
                    tuple(extra(pts, d, kk, node[0])) if extra else ()
                )  # 정렬: 방향 0 길이
                for n in sorted(
                    n for n in {len(pts), len(pts) // 2, *more} if n >= min_n
                ):
                    z = pts[n - 1]
                    key = (
                        round(z[0] / sp.key_xy),
                        round(z[1] / sp.key_xy),
                        round(math.degrees(z[2]) / sp.key_deg),
                        *((d, ch) if video else ()),
                    )
                    if key not in seen:
                        seen.add(key)
                        q.append((z, d, (pts[:n], d, node), ch, deep0))
    return None


def chain(last):
    """Return moves from the root to last (each node = (poses, gear, parent node,
    ...)).
    """
    moves = []  # 결과 (거꾸로)
    while last is not None:
        pts, d, node = last
        moves.append((pts.tolist() if isinstance(pts, Poses) else pts, d))
        last = node[2]
    return moves[::-1]
