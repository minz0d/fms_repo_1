"""tools/learn/slot/test_label_core.py - 실물 정답 입히기 (label_core) 를 합성 주행으로 시험

방법: 선만 있는 합성 판을 차선 따라 지나가며 LineMap 에 쌓고 (탐색과 같은 길), 가운데 칸을 확정 칸으로 두어 만든
      정답을 합성 판의 참 선과 견준다.
실행: python3 -m pytest tools/learn/slot/test_label_core.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import os  # 임시 파일 지우기

# --- 로컬 ---------------------------------------------------------------------
import label_core as lc  # 시험 대상

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 배열
import synth_data as sd  # 합성 영상
from synth_scene import Scene

CFG = sd.load_cfg()
LAB, IGNORE = CFG['label'], CFG['label']['ignore']
LEN, WID, SLOTS = 0.24, 0.13, 3  # 합성 칸 길이, 폭, 칸 수
START, STEP, FRAMES = (-0.30, 0.09), 0.03, 22  # 출발 자리 (판 좌표), 장 간격, 장 수
SLOT = ((1.5 * LEN - START[0], -WID / 2 - START[1], 0.0), (LEN, WID))  # 가운데 칸


def drive():
    """Return (LineMap, frames) of a straight synthetic search drive; a frame =
    (pose, gray, hidden, rule, truth).
    """
    lines = [((0.0, y), (SLOTS * LEN, y)) for y in (0.0, -WID)]
    lines += [((k * LEN, -WID), (k * LEN, 0.0)) for k in range(SLOTS + 1)]
    sc = Scene(lines, LAB['line_w'], 250.0, 60.0, (0.0, 0.0), [])
    true, path = sd.cameras()
    lm = sd.LineMap.with_camera(path, sd.DEFAULTS['confirm_tol'])
    os.unlink(path)
    frames = []
    for k in range(FRAMES):
        img, line, _ = sd.render(
            sc, true, (START[0] + k * STEP, START[1], 0.0), CFG['synth']
        )
        rgb = np.repeat(np.clip(img, 0, 255).astype(np.uint8)[:, :, None], 3, axis=2)
        pose = lm.add(rgb, (k * STEP, 0.0, 0.0))
        gray, hidden, rule = lc.frame_input(lm, rgb, [])
        mask = np.repeat((line * 255).astype(np.uint8)[:, :, None], 3, axis=2)
        truth = sd.top_gray(mask, np.zeros(line.shape, np.uint8), lm.cam, lm.lp)[0] > 0
        frames.append((pose, gray, hidden, rule, truth))
    return lm, frames


LM, FRAMES_OUT = drive()
KEPT = lc.structure(LM.lines(), *SLOT, LAB)
CLASSES = lc.class_map(LM, KEPT, *SLOT, LAB)


def test_structure_keeps_row_lines_and_drops_others():
    assert len(KEPT) >= SLOTS  # 차선 쪽 선 + 본 나눔 선들 (연석 쪽은 화각 밖)
    far = (0.0, SLOT[0][1] + WID / 2 + 0.2, 0.0, 0.5)  # 차로 가운데의 나란한 가짜 선
    skew = (np.pi / 4, 0.0, 0.0, 0.3)  # 비스듬한 선
    assert lc.structure([far, skew], *SLOT, LAB) == []


def test_class_map_zones():
    def cell(x, y):
        x0, _, y0, _ = LM.mp.bounds
        return CLASSES[round((y - y0) / LM.lp.res), round((x - x0) / LM.lp.res)]

    (cx, cy, _), _ = SLOT
    assert cell(cx, cy) == lc.CLEAR  # 확정 칸 안
    assert cell(cx, cy + WID / 2 + 0.05) == lc.CLEAR  # 차로 쪽
    assert cell(cx, cy + WID / 2) == lc.NEAR  # 차선 쪽 선
    assert cell(cx + LEN, cy) == lc.CLEAR  # 옆 칸 안 (같은 줄)
    assert cell(cx, cy - WID / 2 - 0.05) == lc.CLEAR  # 연석 바깥 curb_out 안
    assert cell(cx, cy - WID / 2 - 0.2) == lc.UNKNOWN  # 연석 바깥 먼 곳
    assert cell(cx + 3 * LEN, cy) == lc.UNKNOWN  # 줄 끝 너머


def test_frame_labels_match_the_true_lines():
    hit = miss = wrong = 0
    for pose, _, hidden, rule, truth in FRAMES_OUT:
        label = lc.frame_label(LM, CLASSES, pose, hidden, rule, IGNORE)
        assert np.all(label[hidden] == IGNORE)
        hit += np.sum((label == 1) & truth)
        wrong += np.sum((label == 1) & ~truth)
        miss += np.sum((label == 0) & truth)
    assert wrong <= 0.1 * hit  # 선 정답은 거의 모두 참 선 위
    assert miss <= 0.1 * hit  # 참 선이 "선 아님" 으로 들어간 칸은 드묾
