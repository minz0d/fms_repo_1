"""tools/learn/slot/test_label_map.py - 도면 정답 만들기 (label_map) 를 bag 없이 끝까지 실행해 시험

방법: 녹화 재생 (replay) 자리에 v28 합성 주행 (test_map_fit) 을 넣고 main 이 시작값 고르기 -> 맞춤 -> 물체 가림
      -> 정답 파일 저장 -> 진행 줄까지 끝나는지 본다. odom 이 크게 틀려도 차선 시작값으로 맞추는지, 두 자리가
      같게 맞으면 AMBIG 인지, 맞춤이 나쁘면 FIT_BAD 인지, 라이다 물체 뒤 바닥이 정답 없음인지 본다.
실행: python3 -m pytest tools/learn/slot/test_label_map.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import copy  # 설정 바꾼 사본
import math  # 각도
import re  # 진행 줄 읽기

# --- 외부 라이브러리 ---------------------------------------------------------------
import label_map as lmap  # 시험 대상
import map_pick  # 시작값 고르기
import numpy as np  # 배열
import test_map_fit as tm  # v28 합성 주행 (맞춤 시험과 같은 자료)
from pinky_wall_parking_maneuver.lot_map import slot_center
from pinky_wall_parking_maneuver.pose_math import compose, relative

B = slot_center(tm.LOT.rows['PAR'], tm.LOT.start[2], 'B')  # 도면 칸 B 가운데
FAR = (0.45, -0.2, 0.7)  # odom 시작값이 크게 틀린 녹화 (첫 odom 이 출발 자리 아님)
OBJ = (0.35, -0.12)  # 라이다가 본 물체 칸 (탐색 시작 기준, 로봇 오른쪽 앞)


class Track:
    """Lidar track stand-in: one occupied cell (occupancy.occluders boxes)."""

    def occluders(self, pose):
        x, y, _ = relative(pose, (*OBJ, 0.0))
        return [(x, y, -pose[2], 0.01, 0.01, 1.0)] if x > 0 else []


class Core:
    """Search core stand-in: the drive's LineMap, one hit at slot B, one object."""

    def __init__(self):
        self.map, self.hits, self.track = tm.LM, [None], Track()

    def goal(self):
        return relative(tm.TRUE, B), (0.24, 0.13), [], []  # 칸 B 가운데 (지도 좌표)


def fake(offset):
    """Return a replay stand-in whose recording starts off the true pose by offset."""
    init = compose(tm.TRUE, offset)
    first = relative(relative(tm.LOT.start, init), (0.0, 0.0, 0.0))  # 시작 odom = 0

    def replay(bag, cfg):
        seen = [
            (p, p, g, h, r) for p, h, _, _, g, r in tm.SEEN
        ]  # 지도 = odom (보정 없음)
        ev = {'odom': [(0.0, *first)]}
        return ev, {'result': 'DONE', 'start': (0.0, 0.0, 0.0)}, Core(), seen

    return replay


def run(tmp_path, monkeypatch, offset, cfg):
    monkeypatch.setattr(lmap, 'replay', fake(offset))
    monkeypatch.setattr(lmap, 'load_cfg', lambda: {**cfg, 'out': str(tmp_path)})
    lmap.main([str(tmp_path / 'bag_1')])
    return np.load(tmp_path / 'real_map' / 'bag_1.npz')


def test_main_saves_labels_with_the_label_real_keys(tmp_path, monkeypatch, capsys):
    d = run(tmp_path, monkeypatch, tm.OFF, tm.CFG)
    assert {'gray', 'hidden', 'rule', 'label', 'result', 'fit'} <= set(d.files)
    assert len(d['label']) == len(tm.SEEN) and d['label'].dtype == np.uint8
    assert d['fit'][3] < tm.MC['fit_max']
    gap = re.search(r'확정 칸 = 도면 B \((\d+) mm\)', capsys.readouterr().out)
    assert gap and int(gap.group(1)) <= 3


def test_lane_start_fits_when_odom_is_far_off(tmp_path, monkeypatch, capsys):
    d = run(tmp_path, monkeypatch, FAR, tm.CFG)
    assert 'label' in d.files and d['fit'][3] < tm.MC['fit_max']
    assert math.dist(d['fit'][:2], tm.TRUE[:2]) < 0.004
    assert (
        '시작값 lane' in capsys.readouterr().out
        or '시작값 curb' in capsys.readouterr().out
    )


def test_cells_behind_a_lidar_object_are_ignored(tmp_path, monkeypatch):
    d = run(tmp_path, monkeypatch, tm.OFF, tm.CFG)
    lp, checked = tm.LM.lp, 0
    for (odom, *_), y in zip(fake(tm.OFF)(0, 0)[3], d['label'], strict=True):
        x, side, _ = relative(odom, (*OBJ, 0.0))
        u, v = round(x * 1.3 / lp.res), round((side * 1.3 + lp.side) / lp.res)
        if x > lp.near and u < y.shape[1]:  # 카메라에서 물체 너머 바닥이 격자 안
            assert y[v, u] == tm.LAB['ignore']
            checked += 1
    assert checked >= 3


def test_two_places_alike_without_odom_is_ambig():
    a = ('odom', (0.0, 0.0, 0.0), 0.003, 0.95)
    b = ('PAR.lane', (0.24, 0.0, 0.0), 0.003, 0.95)
    assert map_pick.choose([a, b], (0.0, 0.0, 0.0), tm.MC)[0] == a  # odom 쪽 자리
    assert map_pick.choose([a, b], (0.12, 0.0, 0.0), tm.MC)[0] is None  # 가운데 = 모름
    c = ('PAR.lane', (0.24, 0.0, 0.0), 0.003, 0.80)
    assert map_pick.choose([a, c], (0.12, 0.0, 0.0), tm.MC)[0] == a  # 비율로 갈림


def test_smooth_takes_neighbor_medians_and_marks_jumps():
    d = [(0.004, 0.0, 0.0)] * 3 + [(0.020, 0.0, 0.0)] + [None] + [(0.004, 0.0, 0.0)] * 2
    out, odd = map_pick.smooth(d, 5, 0.003)
    assert np.allclose(out[:, 0], 0.004) and odd == [3]  # 튄 장은 이웃 값, 빈 장도 채움
    assert np.allclose(map_pick.smooth([None, None], 5, 0.003)[0], 0.0)
    # 창 밖 빈 장 = 앞뒤 맞춘 장 값을 이어 채움
    gap = [(0.008, 0.0, 0.0)] + [None] * 8 + [(0.0, 0.0, 0.0)]
    x = map_pick.smooth(gap, 3, 0.003)[0][:, 0]
    assert np.all(np.diff(x) <= 0) and 0.0 < x[5] < 0.008 and x[0] == 0.008


def test_main_saves_frame_poses(tmp_path, monkeypatch):
    d = run(tmp_path, monkeypatch, tm.OFF, tm.CFG)
    assert d['pose'].shape == (len(tm.SEEN), 3)
    assert math.dist(d['pose'][0][:2], tm.TRUE[:2]) < 0.004  # 첫 장 = 탐색 시작 자리


def test_bad_fit_keeps_no_labels(tmp_path, monkeypatch):
    cfg = copy.deepcopy(tm.CFG)
    cfg['map']['fit_max'] = 0.0  # 어떤 잔차도 넘음
    d = run(tmp_path, monkeypatch, tm.OFF, cfg)
    assert str(d['result']).startswith('FIT_BAD') and 'label' not in d.files


def test_near_fit_settles_from_the_chosen_pose_with_near_lines():
    off = compose(tm.TRUE, (0.006, -0.004, 0.0))  # 고른 자세가 앞뒤 6 mm 어긋남
    pose, note = lmap.near_fit(tm.PLAN, tm.LM, off, tm.MC)
    assert math.dist(pose[:2], tm.TRUE[:2]) < 0.003 and '마무리' in note
    few = {**tm.MC, 'fit_min': 10**9}  # 가까운 선 점이 모자람 = 그대로
    pose, note = lmap.near_fit(tm.PLAN, tm.LM, off, few)
    assert pose == off and '안 함' in note
