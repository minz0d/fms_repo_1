"""src/pinky_wall_parking_maneuver/test/test_stroke_batch.py

칸 안 움직임 묶음 계산이 기존 경로를 그대로 내는지 시험

역할: InSlot 의 묶음 계산 (stroke_batch: 여러 노드를 한 번에, 처음 닿는 점까지만 검사) 이 기존 방식 (아래 Ref:
      노드마다 움직임 전부를 계산·검사, 12-04 main 617e331 의 strokes / search) 과 주차·정렬 경로를 점 하나까지 같게
      내는지, 펼친 노드 수가 같은지 확인한다.
      조건: 칸 크기 (230 x 120, 221 x 119, 229 x 121 mm, 칸 0.7 deg 기울임) x 이웃 핑키 (가운데 / 선에서
            1.3-2 mm /
      3 deg 기울어짐) x 진입 (전진 / 후진) 중 시간이 짧은 조합 + 조합마다 정렬 3 자세, style video 전진 / 후진.
      전체 비교 (주차 20 + 정렬 60, 모두 같음) 는 12-04 클라우드 시제품에서 함.
실행: cd ~/pinky_wall_parking/src/pinky_wall_parking_maneuver && python3 -m pytest -q
        test/test_stroke_batch.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도
import time  # 시간 제한
from collections import deque  # 너비 우선 큐

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 자세 배열
import pytest  # 조건별 시험

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.obstacles import (
    Obb,  # 이웃 차 상자
    ObsParams,  # 차체 치수
)
from pinky_wall_parking_maneuver.slot_parallel import (
    Slot,  # 칸
    SlotParams,  # 칸 파라미터
)
from pinky_wall_parking_maneuver.slot_search import InSlot  # 칸 안 탐색
from pinky_wall_parking_maneuver.stroke_batch import Poses  # 묶음 움직임 점

OP = ObsParams()
HL = (OP.body_x[1] - OP.body_x[0]) / 2  # 차체 반길이
SLOT = Slot(0.5, -0.2, math.radians(0.7))


class Ref(InSlot):
    """The per-node way (before stroke_batch): every move computed and checked to its
    full length.
    """

    def strokes(self, p, d, ks):
        ds, kv, one = self.sp.ds, np.array(ks)[:, None], np.ones((len(ks), 1))
        dth = np.repeat(d * kv * ds, self.n, axis=1)
        th = np.cumsum(np.hstack((p[2] * one, dth)), axis=1)
        sn, cs, kz = np.sin(th), np.cos(th), np.where(kv == 0, 1.0, kv)
        ix = np.where(kv == 0, d * ds * cs[:, :-1], (sn[:, 1:] - sn[:, :-1]) / kz)
        iy = np.where(kv == 0, d * ds * sn[:, :-1], (cs[:, :-1] - cs[:, 1:]) / kz)
        x = np.cumsum(np.hstack((p[0] * one, ix)), axis=1)[:, 1:]
        y = np.cumsum(np.hstack((p[1] * one, iy)), axis=1)[:, 1:]
        th, c, s = th[:, 1:], cs[:, 1:], sn[:, 1:]
        cx, cy = x + self.off * c, y + self.off * s
        h = self.hits(*(v.ravel() for v in (cx, cy, c, s, th))).reshape(th.shape)
        o = cy - self.hl * np.abs(s) - self.op.body_w * np.abs(c) > self.top
        out = []
        for i in range(len(ks)):
            m = int(h[i].argmax()) if h[i].any() else self.n
            fo = int(o[i, :m].argmax()) if o[i, :m].any() else None
            out.append(
                (
                    list(
                        zip(
                            x[i, :m].tolist(),
                            y[i, :m].tolist(),
                            th[i, :m].tolist(),
                            strict=False,
                        )
                    ),
                    fo,
                )
            )
        return out

    def search(self, start, done, timeout, max_nodes, extra=None, min_n=1, first=None):
        k = 1.0 / self.sp.radius
        sp = self.sp
        seen = set()
        video = self.sp.style == 'video'
        q, t0 = deque([(start, 0, None, 0, self.deep(start))]), time.monotonic()
        self.nodes, ks = 0, (k, -k, 0.0)
        while q and self.nodes < max_nodes and time.monotonic() - t0 < timeout:
            node = q.popleft()
            self.nodes += 1
            for d in (1, -1):
                ch = node[3] + (node[1] != 0 and d != node[1])
                if (not video and d == node[1]) or (video and ch > sp.max_changes):
                    continue
                deep0 = node[4] if d == node[1] else self.deep(node[0])
                kn = first if first and node[2] is None else ks
                for kk, (pts, fo) in zip(
                    kn, self.strokes(node[0], d, kn), strict=False
                ):
                    i = done(pts, fo, d, kk, (node[0], d, node[2], ch, deep0))
                    if i is not None:
                        return self.chain((pts[: i + 1], d, node))
                    pts = pts[:fo]
                    more = (len(pts) // 4,) if video else ()
                    more += tuple(extra(pts, d, kk, node[0])) if extra else ()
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


def neighbors(kind, length):
    """Return the front / rear neighbor Pinky boxes (world): slot center, 1.3 / 2 mm
    from the line, or tilted 3 deg.
    """
    gaps, dy, a = {
        'center': ((length / 2 - HL,) * 2, 0.0, 0.0),
        'near': ((0.0013, 0.0020), 0.002, 0.0),
        'tilt': ((0.004, 0.006), -0.003, math.radians(3.0)),
    }[kind]  # 선 -> 차 끝 (앞, 뒤)
    return [
        Obb(*SLOT.to_world((s * (length / 2 + g + HL), dy, a)), HL, OP.body_w)
        for s, g in zip((1, -1), gaps, strict=False)
    ]


CASES = [
    (1, 0.230, 0.120, 'center'),
    (1, 0.221, 0.119, 'near'),
    (1, 0.229, 0.121, 'tilt'),
    (-1, 0.221, 0.119, 'tilt'),
]


@pytest.mark.parametrize('gear, length, width, kind', CASES)
def test_same_paths_as_per_node(gear, length, width, kind):
    sp = SlotParams(
        length=length, width=width, keep_lines=True, line_margin=0.006, entry_gear=gear
    )
    nbs = neighbors(kind, length)
    new, ref = InSlot(SLOT, nbs, OP, sp), Ref(SLOT, nbs, OP, sp)
    got, want = new.park(), ref.park()
    assert (
        want is not None and got == want and new.nodes == ref.nodes
    )  # 점 하나까지, 노드 수까지
    for dx, dy, deg in ((0.004, 0.003, 1.5), (-0.010, -0.002, -2.0), (0.0, 0.005, 0.0)):
        pose = SLOT.to_world((new.goal[0] + dx, dy, math.radians(deg)))
        assert InSlot(SLOT, nbs, OP, sp).align(pose) == Ref(SLOT, nbs, OP, sp).align(
            pose
        )


@pytest.mark.parametrize('gear', [1, -1])
def test_same_paths_video_style(gear):
    sp = SlotParams(
        length=0.230, style='video', entry_gear=gear
    )  # 같은 기어 안 조향 바꿈
    new, ref = InSlot(SLOT, [], OP, sp), Ref(SLOT, [], OP, sp)
    got, want = new.park(), ref.park()
    assert want is not None and got == want and new.nodes == ref.nodes


def test_poses_behave_like_a_list():
    x, y, t = np.arange(5.0), np.arange(5.0) * 2, np.arange(5.0) * 3
    pts = Poses(x, y, t, 1, 4)
    ref = list(zip(x.tolist(), y.tolist(), t.tolist(), strict=False))[1:4]
    assert (
        len(pts) == 3
        and pts[0] == ref[0]
        and pts[-1] == ref[-1]
        and pts.tolist() == ref
    )
    assert (
        pts[:2].tolist() == ref[:2] and pts[:None].tolist() == ref and len(pts[:0]) == 0
    )
    with pytest.raises(IndexError):
        pts[3]
