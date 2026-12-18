"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/stroke_batch.py

칸 안 움직임을 여러 노드 묶어 계산

역할: slot_search.InSlot 의 한 번 움직임 (조향별, ds 마다 충돌 직전까지) 을 여러 탐색 노드 몫을 한 번에 만든다. ROS 미사용.
배경: 칸 안 계획 시간의 87 % 가 충돌 검사 (12-04 클라우드, 후진 진입 9.2 s). 노드마다 numpy 를 부르고,
      움직임 최대 길이 (reach / ds = 250 점) 전부를 검사하고, 점 목록을 다 만드는 것이 대부분.
방법: 결과 (점 값, 끝, 처음 빠져나온 점) 는 노드 하나씩 계산한 것과 비트 단위로 같고 순서만 바뀜:
      1. 묶음: 큐 앞쪽 노드 여러 개의 움직임 자세를 한 배열로 만듦 (행마다 같은 연산 순서 = 같은 값)
      2. 충돌 검사는 처음 닿는 점까지만: CHUNKS 점 단위로 늘려 가며, 이미 닿은 움직임은 그 뒤를 검사하지 않음
         (점마다 같은 SAT 식이라 검사한 점의 값은 같고, 첫 닿는 점 뒤는 원래도 버림)
      3. 점 목록 (Poses) 은 배열을 들고 있다가 실제로 쓰는 점만 파이썬 수로 바꿈 (값은 tolist 와 같음)
      4. 닿을 수 있는 상자만 검사 (InSlot.hits): 한 번에 검사하는 자세들의 차체 중심 범위에서 둘레 반지름 (차체 + 상자)
         보다 먼 상자는 어느 자세와도 겹칠 수 없으므로 뺌 (뺀 상자는 원래도 "안 닿음" 이라 결과가 같음).
         12-09 실물: 벽이 1 cm 격자 상자 67 개로 들어와 자세마다 상자 73 개를 검사, 계획 38 s (벽 없을 때의 7 배).
         같은 입력에서 검사하는 상자가 평균 4.5 개로 줄고 경로는 같음 (12 기어, 노드 21,497)
      검사: test_stroke_batch (기존 방식과 경로 전체 비교), test_slot_search (스칼라 계산과 비교, 먼 상자가 많을 때
            포함)
실행: 라이브러리 (slot_search.InSlot 에서 호출)
"""

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 자세 배열

CHUNKS = (8, 24, 64, 128)  # 충돌 검사를 늘려 가는 점 수 (끝 = 움직임 끝)


class Poses:
    """Lazy list of poses (x, y, yaw) from rows of arrays: same values as
    list(zip(x.tolist(), ...)).
    """

    __slots__ = ('x', 'y', 't', 'a', 'b')

    def __init__(self, x, y, t, a, b):
        # 배열 행, 쓰는 범위 [a, b)
        self.x = x
        self.y = y
        self.t = t
        self.a = a
        self.b = b

    def __len__(self):
        return self.b - self.a

    def __getitem__(self, i):
        if isinstance(i, slice):  # 앞부분 자르기 (pts[:n])
            s, e, step = i.indices(self.b - self.a)
            assert step == 1
            return Poses(self.x, self.y, self.t, self.a + s, self.a + max(s, e))
        j = self.a + (i + len(self) if i < 0 else i)
        if not self.a <= j < self.b:
            raise IndexError(i)
        return (float(self.x[j]), float(self.y[j]), float(self.t[j]))

    def tolist(self):
        """Return the poses as a list of float tuples."""
        a, b = self.a, self.b
        return list(
            zip(
                self.x[a:b].tolist(),
                self.y[a:b].tolist(),
                self.t[a:b].tolist(),
                strict=False,
            )
        )


def batch_strokes(ins, reqs):
    """Return [[(Poses, first out index or None), ...] per request] for reqs [(pose,
    gear, curvatures)].
    """
    ds, n, nk = ins.sp.ds, ins.n, len(reqs[0][2])  # 간격, 움직임 점 수, 조향 수
    p = np.repeat(
        np.array([r[0] for r in reqs], dtype=float), nk, axis=0
    )  # 출발 자세 (R x K, 3)
    d = np.repeat(np.array([r[1] for r in reqs], dtype=float), nk)[
        :, None
    ]  # 기어 (R x K, 1)
    kv = np.array([r[2] for r in reqs], dtype=float).reshape(-1, 1)  # 곡률 (R x K, 1)
    dth = np.repeat(d * kv * ds, n, axis=1)  # 점마다 방향 변화
    th = np.cumsum(np.hstack((p[:, 2:3], dth)), axis=1)  # 방향 (차례로 더함)
    # 직진 행은 나눗셈 피함
    sn = np.sin(th)
    cs = np.cos(th)
    kz = np.where(kv == 0, 1.0, kv)
    ix = np.where(kv == 0, d * ds * cs[:, :-1], (sn[:, 1:] - sn[:, :-1]) / kz)
    iy = np.where(kv == 0, d * ds * sn[:, :-1], (cs[:, :-1] - cs[:, 1:]) / kz)
    x = np.cumsum(np.hstack((p[:, 0:1], ix)), axis=1)[:, 1:]  # 자세 (R x K, n)
    y = np.cumsum(np.hstack((p[:, 1:2], iy)), axis=1)[:, 1:]
    th, c, s = th[:, 1:], cs[:, 1:], sn[:, 1:]
    cx, cy = x + ins.off * c, y + ins.off * s  # 차체 중심
    # 처음 닿는 점 (없으면 n), 검사할 행
    end = np.full(len(th), n)
    live = np.arange(len(th))
    a = 0
    for b in CHUNKS + (n,):  # 처음 닿는 점까지만 검사
        b = min(b, n)
        if b <= a or not len(live):
            continue
        h = ins.hits(*(v[live, a:b].ravel() for v in (cx, cy, c, s, th))).reshape(
            len(live), b - a
        )
        hit = h.any(axis=1)
        end[live[hit]] = a + h[hit].argmax(axis=1)
        live, a = live[~hit], b
    o = (
        cy - ins.hl * np.abs(s) - ins.op.body_w * np.abs(c) > ins.top
    )  # 차체 전체가 차선 쪽 선 + 여유 위 (빠져나옴)
    out = []  # 요청별 [(자세, 처음 빠져나온 점)]
    for r in range(len(reqs)):
        row = []
        for i in range(r * nk, (r + 1) * nk):
            m = int(end[i])
            fo = int(o[i, :m].argmax()) if o[i, :m].any() else None
            row.append((Poses(x[i], y[i], th[i], 0, m), fo))
        out.append(row)
    return out
