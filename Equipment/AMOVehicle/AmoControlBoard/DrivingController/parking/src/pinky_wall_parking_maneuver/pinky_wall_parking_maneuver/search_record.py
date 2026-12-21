"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/search_record.py

탐색 판단 근거 기록 (학습 데이터용)

역할: slot_search_node 가 영상 한 장을 처리할 때마다 (그리고 상태가 바뀔 때) 그 순간의 판단 근거를 기계가 읽을 수 있는
      dict 로 만든다. 노드는 이것을 JSON 문자열로 slot_search/debug 에 발행하고, bag 에 같이 녹화한다.
      - 쓰임: 학습 1단계 (PPO 상위 판단) 의 관측·행동 예시, 룰베이스 따라하기, 탐색 실패 재분석
      - 로그 글 (skip / candidate / lane keep) 과 같은 내용. 주행 동작은 바꾸지 않음
내용 (좌표는 모두 출발 기준 m, 각도 rad. 출발 = 원점, 진행 = +x):
  t (영상 처리 시각 s), img (영상 header 시각 s), event (image / CRUISE / STOP / DONE / FAIL),
  phase, pose (x, y, yaw), cmd (v, w: 마지막 속도 명령), lines (지도 선 (theta, d, s0, s1)),
  lane (차선 쪽 선 양 끝 [[x, y], [x, y]] 또는 None), occ (라이다 물체 칸 수),
  cands (같은 쪽 후보: cx, cy, yaw, length, width, side, src), wrong_side (반대쪽 후보 수),
  best (확정에 쓰는 후보 번호 (cands 안) 또는 None), hits (연속 후보 수), spread (평균에서 가장 먼 후보 m),
  diag (fuse 이유), end (줄 끝·max_dist 글 또는 None), goal (DONE 때 칸 중심·크기)
  상태 기록 (event = CRUISE / STOP / DONE / FAIL) 에는 lines, lane 이 비어 있음 (바로 앞 image 기록을 봄)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import json  # 문자열로
import math  # 유한 값 확인

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 선 끝

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lane_frame import frame  # 차선 쪽 선

VERSION = 2  # 형식 바꾸면 올림 (2: cars = 원통 이웃 차 중심 없앰, 12-13)


def rnd(v, k=4):
    """Return v rounded to k digits (float), or None for None / non-finite values."""
    if v is None:
        return None
    v = float(v)
    return round(v, k) if math.isfinite(v) else None


def slot_dict(c):
    """Return a FusedSlot as a plain dict."""
    return {
        'cx': rnd(c.cx),
        'cy': rnd(c.cy),
        'yaw': rnd(c.yaw),
        'length': rnd(c.length),
        'width': rnd(c.width),
        'side': int(c.side),
        'src': {k: str(v) for k, v in c.src.items()},
    }


def lane_ends(lines, pose, fp):
    """Return the two ends [[x, y], [x, y]] of the lane-side line near pose, or None."""
    fr = frame(lines, pose, fp)  # 선이 없어도 지킨 차선 (LaneRef)
    if fr is None:
        return None
    e, n, t0, (s0, s1) = fr
    return [[rnd(v) for v in e * s + n * t0] for s in (s0, s1)]


def record(
    t,
    event,
    phase,
    pose,
    cmd=(0.0, 0.0),
    img=None,
    lines=(),
    cands=(),
    wrong_side=0,
    best=None,
    hits=0,
    spread=None,
    diag=None,
    occ=0,
    fp=None,
    end=None,
    goal=None,
):
    """Build one JSON-ready search record; best is the chosen FusedSlot (or None), found
    by identity in cands.
    """
    cands = list(cands)
    idx = next((i for i, c in enumerate(cands) if c is best), None)
    return {
        'v': VERSION,
        't': rnd(t, 3),
        'img': rnd(img, 3),
        'event': event,
        'phase': phase,
        'pose': [rnd(v) for v in pose],
        'cmd': [rnd(v) for v in cmd],
        'lines': [[rnd(v) for v in ln] for ln in lines],
        'lane': lane_ends(lines, pose, fp) if fp is not None else None,
        'occ': int(occ),
        'cands': [slot_dict(c) for c in cands],
        'wrong_side': int(wrong_side),
        'best': idx,
        'hits': int(hits),
        'spread': rnd(spread),
        'diag': {k: str(v) for k, v in (diag or {}).items()},
        'end': end,
        'goal': goal,
    }


def to_json(rec):
    """Return rec as a compact JSON string (one line)."""
    return json.dumps(
        rec,
        separators=(',', ':'),
        ensure_ascii=False,
        default=lambda o: np.asarray(o).tolist(),
    )
