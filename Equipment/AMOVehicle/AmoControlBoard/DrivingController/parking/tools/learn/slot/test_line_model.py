"""tools/learn/slot/test_line_model.py - 실행용 선 픽셀 모델 (vision line_model) 시험

방법: 학습 안 한 작은 모델을 ONNX 로 내보내 LineModel 로 읽고, 합성 영상 한 장에서 룰 (line_top) 과 같은 모양의
      마스크가 나오는지, 가려진 칸은 선이 아닌지, LineMap 에 끼워 쌓을 수 있는지 본다.
실행: python3 -m pytest tools/learn/slot/test_line_model.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import json  # 모델 옆 설정
import os  # 임시 파일 지우기

# --- 로컬 ---------------------------------------------------------------------
import label_core as lc  # 룰 쪽 입력 (같은 영상의 가림)

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 배열
import pytest  # 건너뛰기
import seg_model as sm
import synth_data as sd  # 합성 영상, LineModel
from synth_scene import Scene

WIDTHS = [4, 8, 8]  # 시험용 작은 모델
THR = 0.5  # 시험용 기준값


def test_line_model_matches_rule_shape_and_stacks(tmp_path):
    pytest.importorskip('onnx')
    import seg_train

    cfg = sd.load_cfg()
    sc = Scene(
        [((0.0, 0.0), (0.6, 0.0))], cfg['label']['line_w'], 250.0, 60.0, (0, 0), []
    )
    true, cam_path = sd.cameras()
    rule_map = sd.LineMap.with_camera(cam_path, sd.DEFAULTS['confirm_tol'])
    img, _, _ = sd.render(sc, true, (0.0, 0.09, 0.0), cfg['synth'])
    rgb = np.repeat(np.clip(img, 0, 255).astype(np.uint8)[:, :, None], 3, axis=2)
    _, hidden, rule = lc.frame_input(rule_map, rgb, [])
    mult = sm.multiple(WIDTHS)
    h, w = hidden.shape
    path = str(tmp_path / 'm.onnx')
    seg_train.export(sm.SegNet(WIDTHS), path, (2, h + -h % mult, w + -w % mult), 13)
    with open(sd.side_file(path), 'w') as f:
        json.dump({'thr': THR, 'mult': mult}, f)
    model = sd.LineModel(path)
    occ = np.zeros(rgb.shape[:2], np.uint8)
    mask = model(rgb, occ, rule_map.cam, rule_map.lp)
    assert mask.shape == rule.shape and mask.dtype == np.uint8
    assert set(np.unique(mask)) <= {0, 255} and not np.any(mask[hidden])
    lm = sd.LineMap.with_camera(cam_path, sd.DEFAULTS['confirm_tol'], extract=model)
    os.unlink(cam_path)
    assert len(lm.add(rgb, (0.0, 0.0, 0.0))) == 3  # 모델을 끼운 채 지도에 쌓임


def test_line_model_fits_a_larger_grid(tmp_path):
    pytest.importorskip('onnx')
    import seg_train

    mult, cam = sm.multiple(WIDTHS), sd.cameras()
    lm = sd.LineMap.with_camera(cam[1], sd.DEFAULTS['confirm_tol'])
    os.unlink(cam[1])
    rgb = np.full((480, 640, 3), 200, np.uint8)  # 밝은 바닥 한 장
    h, w = lc.frame_input(lm, rgb, [])[1].shape
    shape = (
        h + -h % mult,
        w - w % mult - mult,
    )  # 모델이 먼 쪽 열을 덜 봄 (실물 카메라)
    path = str(tmp_path / 'm.onnx')
    seg_train.export(sm.SegNet(WIDTHS), path, (2, *shape), 13)
    with open(sd.side_file(path), 'w') as f:
        json.dump({'thr': 1e-6, 'mult': mult, 'shape': shape}, f)  # 거의 모두 선
    occ = np.zeros(rgb.shape[:2], np.uint8)
    mask = sd.LineModel(path)(rgb, occ, lm.cam, lm.lp)
    assert mask.shape == (h, w) and not np.any(mask[:, shape[1] :])
