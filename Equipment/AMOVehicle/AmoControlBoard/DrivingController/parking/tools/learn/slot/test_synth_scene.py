"""tools/learn/slot/test_synth_scene.py - 합성 장면과 시뮬 자료 한 장 (synth_data.one) 시험

실행: python3 -m pytest tools/learn/slot/test_synth_scene.py
"""

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 배열

# --- 로컬 ---------------------------------------------------------------------
import synth_data as sd  # 시험 대상
from synth_scene import Scene, object_gray, sample, see_object, shade

CFG = sd.load_cfg()
IGNORE = CFG['label']['ignore']
BOX = {'box': (0.2, 0.3, -0.1, 0.0), 'h': 0.05, 'gray': 200.0, 'mortar': None}
CAM = (0.0, 0.1, 0.064)  # 카메라 자리 (판 좌표 x, y, 높이)


def plain(**kw):
    """Return a scene with one lane line on a flat floor."""
    line = ((0.0, 0.0), (1.0, 0.0))
    return Scene([line], 0.01, 250.0, 50.0, (0.0, 0.0), [], **kw)


def test_sample_is_repeatable_and_in_range():
    a = sample(np.random.default_rng(3), CFG['synth'])
    b = sample(np.random.default_rng(3), CFG['synth'])
    row = CFG['synth']['row']
    assert a == b
    assert row['line_w'][0] <= a.line_w <= row['line_w'][1]
    assert row['slots'][0] + 3 <= len(a.lines) <= row['slots'][1] + 3


def test_shade_marks_only_the_line():
    x = np.array([0.5, 0.5, 0.5])
    y = np.array([0.0, 0.004, 0.02])  # 선 가운데, 선 안, 선 밖
    gray, line = shade(plain(), x, y)
    assert line.tolist() == [True, True, False]
    assert gray[0] == 250.0 and gray[2] == 50.0


def test_outside_of_board_is_not_floor_or_line():
    sc = plain(board=(0.0, 0.6, -0.2, 0.3), outside=120.0)
    gray, line = shade(sc, np.array([0.8, 0.5]), np.array([0.0, 0.1]))
    assert gray.tolist() == [120.0, 50.0]
    assert not line[0]


def test_standing_box_hides_floor_behind_it():
    sc = plain(objects=[dict(BOX, hidden=False)])
    x = np.array([0.25, 0.32, 3.0, 0.1])  # 상자 안, 바로 뒤, 멀리 뒤, 앞
    y = np.array([-0.05, -0.07, -0.9, 0.05])
    idx, hx, hy = see_object(sc, CAM, x, y)
    assert idx.tolist() == [0, 0, -1, -1]  # 멀리 뒤는 시선이 상자 위로 지나감
    assert 0.2 - 1e-9 <= hx[1] <= 0.3 and -0.1 <= hy[1] <= 1e-9
    assert object_gray(sc, idx, hx, hy)[0] == 200.0


def test_one_sample_labels():
    gray, hidden, label, rule = sd.one(np.random.default_rng(11), CFG, IGNORE)
    assert rule.shape == gray.shape and rule.dtype == bool
    assert gray.shape == hidden.shape == label.shape and gray.dtype == np.uint8
    assert set(np.unique(label)) <= {0, 1, IGNORE}
    assert np.all(label[hidden] == IGNORE) and not np.any(label[~hidden] == IGNORE)
