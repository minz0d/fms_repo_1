"""tools/learn/slot/test_map_fit.py - 도면 맞춤·도면 정답 (map_fit) 을 v28 합성 주행으로 시험

방법: v28 도면 선 (화살표 포함) 을 합성 영상으로 그려 평행 줄 차선을 따라 지나가며 LineMap 에 쌓고 (탐색과
      같은 길), 일부러 어긋난 시작값에서 맞춤이 참 자세를 다시 찾는지, 영상마다 그린 정답이 참 선과 맞는지 본다.
실행: python3 -m pytest tools/learn/slot/test_map_fit.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도
import os  # 경로

# --- 외부 라이브러리 ---------------------------------------------------------------
import label_core as lc  # 바닥 그림·가림 (탐색과 같은 계산)
import map_fit as mf  # 시험 대상
import numpy as np  # 배열
import synth_data as sd  # 합성 영상
from pinky_wall_parking_maneuver.lot_map import load_lot
from pinky_wall_parking_vision.map_math import compose
from synth_scene import Scene

CFG = sd.load_cfg()
MC, LAB = CFG['map'], CFG['label']
LOT = load_lot(os.path.join(sd.REPO, MC['lot']))
SCENE = os.path.join(sd.REPO, os.path.dirname(MC['lot']), LOT.scene)
HARD, WEAK, NAMES = mf.segments(SCENE, MC['soft'])
PLAN = mf.Plan(HARD, WEAK, MC['res'], MC['pad'])
TRUE = (1.15, 1.241, math.pi)  # 탐색 시작 = 평행 줄 차선 따라 -x (판 좌표)
OFF = (0.03, -0.02, math.radians(1.5))  # 시작값 어긋남 (출발 자리·odom 차이 몫)
STEP, FRAMES = 0.03, 24


def top(lm, mask):
    """Return the ground-grid cells of an image mask (like the search top view)."""
    img = np.repeat((mask * 255).astype(np.uint8)[:, :, None], 3, axis=2)
    return sd.top_gray(img, np.zeros(mask.shape, np.uint8), lm.cam, lm.lp)[0] > 0


def drive():
    """Return (LineMap, frames [(map pose, hidden, truth line cells, arrow cells,
    gray, rule line cells)]).
    """
    segs = [((s[0], s[1]), (s[2], s[3])) for s in np.concatenate([HARD, WEAK])]
    sc = Scene(segs, LAB['line_w'], 250.0, 60.0, (0.0, 0.0), [])
    weak = [((s[0], s[1]), (s[2], s[3])) for s in WEAK]
    arrows = Scene(weak, LAB['line_w'], 250.0, 60.0, (0.0, 0.0), [])
    true, path = sd.cameras()
    lm = sd.LineMap.with_camera(path, sd.DEFAULTS['confirm_tol'])
    os.unlink(path)
    out = []
    for k in range(FRAMES):
        board = mf.move(TRUE, np.array([[k * STEP, 0.0]]))[0]
        robot = (float(board[0]), float(board[1]), TRUE[2])
        img, line, _ = sd.render(sc, true, robot, CFG['synth'])
        rgb = np.repeat(np.clip(img, 0, 255).astype(np.uint8)[:, :, None], 3, axis=2)
        pose = lm.add(rgb, (k * STEP, 0.0, 0.0))
        gray, hidden, rule = lc.frame_input(lm, rgb, [])
        arrow = sd.render(arrows, true, robot, CFG['synth'])[1]
        out.append((pose, hidden, top(lm, line), top(lm, arrow), gray, rule))
    return lm, out


LM, SEEN = drive()
INIT = (TRUE[0] + OFF[0], TRUE[1] + OFF[1], TRUE[2] + OFF[2])
POSE, ERR, SHARE = mf.fit(
    PLAN,
    mf.points(LM.lines(), MC['step'], LM.lp.min_len),
    INIT,
    MC['gates'],
    MC['iters'],
    MC['tol'],
)


def test_lines_take_the_scene_width():
    wide = np.array([[0.0, 0.0, 0.1, 0.0, 0.02]])  # 폭 20 mm 선 하나
    plan = mf.Plan(wide, wide, MC['res'], MC['pad'])
    y0 = round((0.0 - plan.org[1]) / plan.res)  # 선이 있는 줄
    x = round((0.05 - plan.org[0]) / plan.res)  # 선 가운데 칸
    row = plan.hard[y0:, x]  # 선 가운데에서 옆으로
    on = round(0.009 / plan.res)  # 가운데에서 9 mm = 선 안, 12 mm = 선 밖
    assert row[on] == 0.0 and row[round(0.012 / plan.res)] > 0.0
    assert HARD.shape[1] == 5 and np.allclose(HARD[:, 4], 0.01)  # v28 = 모두 10 mm


def test_segments_split_arrows_from_parking_lines():
    assert len(HARD) + len(WEAK) == 49 and len(WEAK) == 14
    assert len(NAMES) == len(HARD) and 'lane' in NAMES and 'MN_back_0' in NAMES
    assert np.allclose(LOT.start, (1.7, 1.135, math.pi))  # 입구 화살표 꼬리


def test_fit_finds_the_true_pose_from_an_offset_start():
    assert math.hypot(POSE[0] - TRUE[0], POSE[1] - TRUE[1]) < 0.004
    assert abs(math.remainder(POSE[2] - TRUE[2], 2 * math.pi)) < math.radians(0.3)
    assert ERR < MC['fit_max'] and SHARE > MC['inlier_min']


def test_frame_labels_match_the_true_lines():
    shape = SEEN[0][1].shape
    band = mf.bands(LM.lp, LM.cam, shape, MC['band'], MC['tilt_err'])
    hit = wrong = miss = 0
    for pose, hidden, truth, arrow, _, _ in SEEN:
        y = mf.label(
            PLAN,
            compose(POSE, pose),
            hidden.shape,
            LM.lp,
            band,
            hidden,
            LAB['ignore'],
        )
        assert np.all(y[hidden] == LAB['ignore'])
        assert np.all(y[arrow & ~truth] != 1)  # 화살표 = 선 정답 아님
        hit += np.sum((y == 1) & truth)
        wrong += np.sum((y == 1) & ~truth)
        miss += np.sum((y == 0) & truth & ~arrow)
    assert hit > 0
    assert wrong <= 0.1 * hit and miss <= 0.02 * hit


def test_bands_grow_with_floor_distance_from_the_camera():
    band = mf.bands(LM.lp, LM.cam, SEEN[0][1].shape, MC['band'], MC['tilt_err'])
    mid = round(LM.lp.side / LM.lp.res)  # 로봇 가운데 줄
    assert band.min() < MC['band'] + 0.001
    cam = round(LM.cam.pos[0] / LM.lp.res)  # 카메라 앞뒤 자리 칸
    assert np.all(np.diff(band[mid, cam:]) >= 0)  # 카메라 앞으로 갈수록 넓어짐
    assert band[0, -1] > band[mid, -1] > 3 * MC['band']  # 옆 끝이 가운데보다 넓음


def test_dark_lines_finds_hidden_line_cells_with_the_floor_median():
    y = np.zeros((20, 20), np.uint8)
    y[:, 10] = 1  # 세로 선
    gray = np.full(y.shape, 60, np.uint8)  # 어두운 판
    gray[:, 10] = 110  # 흐린 흰 선 (판보다 밝음)
    gray[:, 12:14] = 255  # 선 옆 밝은 걸레받이: 평균 (125) 이면 선이 어둡다고 나옴
    gray[5:10, 8:12] = 20  # 선을 가린 검은 물체 (창 반 넘게 덮으면 바닥 = 물체라 못 봄)
    gray[12:, 10] = 61  # 바닥보다 조금 밝은 선 가장자리: 남김 (중앙값 내림)
    dark = mf.dark_lines(y, gray, 7, MC['median_step'])
    assert np.all(dark[5:10, 10]) and np.sum(dark) == 5


def test_refine_takes_back_a_frame_drift():
    drift = (
        0.006,
        -0.005,
        math.radians(0.3),
    )  # odom 밀림 (주행 자세에서 이 장만 어긋남)
    hits = 0
    for pose, *_, rule in SEEN[::4]:
        true = compose(POSE, pose)
        got = mf.refine(PLAN, rule, LM.lp, compose(true, drift), MC, LM.sure)
        if got is not None:  # 이 장에 맞출 선이 충분함
            hits += 1
            assert math.dist(got[:2], true[:2]) < 0.003
    assert hits >= 3


def test_refine_takes_back_a_long_slip_where_a_divider_shows():
    slip = (0.025, 0.0, 0.0)  # 앞뒤 25 mm 밀림 (12-11 녹화 최대 27 mm)
    back = []
    for pose, *_, rule in SEEN:
        true = compose(POSE, pose)
        got = mf.refine(PLAN, rule, LM.lp, compose(true, slip), MC, LM.sure)
        back.append(got is not None and math.dist(got[:2], true[:2]) < 0.003)
    assert sum(back) >= 3  # 나눔 선이 보이는 장 (차선만 보이면 앞뒤는 못 고침)


def test_refine_gives_up_without_lines_or_past_the_turn_limit():
    empty = np.zeros_like(SEEN[0][5])
    start = compose(POSE, SEEN[0][0])
    assert mf.refine(PLAN, empty, LM.lp, start, MC, LM.sure) is None
    turned = (*start[:2], start[2] + math.radians(3 * MC['frame_turn']))
    tight = {**MC, 'frame_turn': 0.1 * MC['frame_turn']}
    assert mf.refine(PLAN, SEEN[8][5], LM.lp, turned, tight, LM.sure) is None


def test_cell_points_match_the_grid_convention():
    mask = np.zeros_like(SEEN[0][5])
    mask[300, 100] = True  # 가운데 줄 (옆 0), 앞 100 칸
    x, y = mf.cell_points(mask, LM.lp)[0]
    assert abs(x - 100 * LM.lp.res) < 1e-6  # 앞 = 열 x 칸 크기
    assert abs(y - (300 * LM.lp.res - LM.lp.side)) < 1e-6  # 옆 = 행 x 칸 크기 - side
